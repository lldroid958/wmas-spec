"""Bands 1-3 leak-free 2nd-order backward-adaptive ADPCM (spec C §5.2-5.3 / v6.3 §7.3).

Items marked ASSUMPTION are not yet fixed across spec and simulation:
  - GAP-1: rounding tie rule (half_away_from_zero chosen, matching band0_bfp.py).
  - GAP-3: TPDF PRNG/seed unspecified; dither is an explicit input (0.0 default).
  - GAP-9: ADPCM dither scale (+-1.0 * Delta in C §5.2 vs +-0.5 * Delta in m1_codec_sim.py);
           caller supplies raw additive residual dither until resolved.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
from typing import Sequence

DELTA_MIN = 1.0
A2_MAX = 0.75
A1_MARGIN = 0.05
LMS_A1_STEP = 1.0 / 1024.0
LMS_A2_STEP = 1.0 / 2048.0

JAYANT_B_LE_4: dict[int, tuple[float, ...]] = {
    1: (0.90, 1.10),
    2: (0.85, 1.00, 1.20),
    3: (0.90, 0.95, 1.05, 1.15),
    4: (0.92, 0.94, 0.96, 0.98, 1.02, 1.04, 1.06, 1.08),
}

JAYANT_GT4_BY_ELL: tuple[tuple[int, int, float], ...] = (
    (0, 0, 0.95),
    (1, 1, 0.98),
    (2, 3, 1.02),
    (4, 7, 1.05),
    (8, 15, 1.10),
    (16, 63, 1.15),
)


def _sign(x: float) -> int:
    if x > 0:
        return 1
    if x < 0:
        return -1
    return 0


def _round_half_away(x: float) -> int:
    # ASSUMPTION GAP-1: half away from zero
    return int(math.floor(x + 0.5)) if x >= 0 else -int(math.floor(-x + 0.5))


def delta_max(bits: int) -> float:
    """Delta_max = 2^(24 - B_b + 1) LSB."""
    return float(1 << (24 - bits + 1))


def jayant_multiplier(bits: int, q: int) -> float:
    """Return M_b(q) from normative Jayant tables (GAP-7 closed)."""
    aq = abs(int(q))
    if bits in JAYANT_B_LE_4:
        tbl = JAYANT_B_LE_4[bits]
        return tbl[min(aq, len(tbl) - 1)]
    if bits > 4:
        ell = min(63, int(math.floor(math.log2(aq + 1))))
        for lo, hi, mult in JAYANT_GT4_BY_ELL:
            if lo <= ell <= hi:
                return mult
    raise ValueError(f"unsupported bit allocation B={bits}")


def clamp_stability_triangle(a1: float, a2: float) -> tuple[float, float]:
    """Clamp a2 in [-0.75, +0.75] and a1 in [-(1 - a2 - 0.05), +(1 - a2 - 0.05)]."""
    a2_c = max(-A2_MAX, min(A2_MAX, a2))
    a1_bound = 1.0 - a2_c - A1_MARGIN
    a1_c = max(-a1_bound, min(a1_bound, a1))
    return a1_c, a2_c


@dataclass
class AdpcmState:
    bits: int
    delta: float = DELTA_MIN
    a1: float = 0.0
    a2: float = 0.0
    s_hat_1: float = 0.0
    s_hat_2: float = 0.0

    def relock_reset(self, anchor_delta: float | None = None) -> None:
        """Zero-on-relock reset (C §5.3 / v6.3 §7.3)."""
        self.a1 = 0.0
        self.a2 = 0.0
        self.s_hat_1 = 0.0
        self.s_hat_2 = 0.0
        if anchor_delta is not None:
            self.delta = max(DELTA_MIN, min(delta_max(self.bits), float(anchor_delta)))


def encode_step(state: AdpcmState, x: float, dither: float = 0.0) -> tuple[int, float]:
    """Encode one subband sample, updating `state` identically to decode_step."""
    s_tilde = state.a1 * state.s_hat_1 + state.a2 * state.s_hat_2
    r_prime = (x - s_tilde) + dither
    q_min = -(1 << (state.bits - 1))
    q_max = (1 << (state.bits - 1)) - 1
    q = max(q_min, min(q_max, _round_half_away(r_prime / state.delta)))
    s_hat = decode_step(state, q)
    return q, s_hat


def decode_step(state: AdpcmState, q: int) -> float:
    """Decode one quantized residual `q` and advance `state` (alpha = 1 leak-free)."""
    s_tilde = state.a1 * state.s_hat_1 + state.a2 * state.s_hat_2
    r_hat = q * state.delta
    s_hat = s_tilde + r_hat
    a1_new = state.a1 + LMS_A1_STEP * _sign(q) * _sign(state.s_hat_1)
    a2_new = state.a2 + LMS_A2_STEP * _sign(q) * _sign(state.s_hat_2)
    state.a1, state.a2 = clamp_stability_triangle(a1_new, a2_new)
    dmax = delta_max(state.bits)
    state.delta = max(DELTA_MIN, min(dmax, state.delta * jayant_multiplier(state.bits, q)))
    state.s_hat_2 = state.s_hat_1
    state.s_hat_1 = s_hat
    return s_hat


def encode_frame(state: AdpcmState, samples: Sequence[float], dither: Sequence[float] | None = None) -> list[int]:
    if dither is None:
        dither = [0.0] * len(samples)
    if len(dither) != len(samples):
        raise ValueError("dither length mismatch")
    return [encode_step(state, x, d)[0] for x, d in zip(samples, dither)]


def decode_frame(state: AdpcmState, qs: Sequence[int]) -> list[float]:
    return [decode_step(state, q) for q in qs]
