"""Bands 1-3 leak-free 2nd-order backward-adaptive ADPCM (spec C §5.2-5.3 / v6.3 §7.3).

Normative rules closed in ECO v6.3-rev1.5 / v6.3-rev1.6:
  - GAP-1 (CLOSED): round half-away-from-zero (matching band0_bfp.py).
  - GAP-9 (CLOSED): +-1.0 * Delta_b[n] full-LSB TPDF dither (DITHER_SCALE_DELTA = 1.0).
  - GAP-3 (CLOSED): `wmas_ref.tpdf_prng.TpdfPrng` (xorshift32, upper 16 bits Q16,
    SplitMix32 per-stream seed from 0x12345678, 16-draw warm-up, never reseeded on C3 reset).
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
DITHER_SCALE_DELTA = 1.0  # GAP-9 closed: +-1.0 * Delta_b[n] full-LSB TPDF

JAYANT_B_LE_4: dict[int, tuple[float, ...]] = {
    1: (0.90, 1.10),  # Mode 1 symmetric mid-rise: 0 -> sign changed (shrink), 1 -> sign agreed (grow)
    2: (0.85, 1.00, 1.20),
    3: (0.90, 0.95, 1.05, 1.15, 1.25),
    4: (0.92, 0.94, 0.96, 0.98, 1.02, 1.04, 1.06, 1.08, 1.12),
}

ADPCM_SYNC_RESET_FRAMES = 100  # C3: synchronized periodic reset every 100 frames (50 ms) keeping alpha = 1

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
    # GAP-1 CLOSED (ECO v6.3-rev1.6): round half-away-from-zero
    return int(math.floor(x + 0.5)) if x >= 0 else -int(math.floor(-x + 0.5))


def delta_max(bits: int) -> float:
    """Delta_max = 2^(24 - B_b + 1) LSB."""
    return float(1 << (24 - bits + 1))


def jayant_multiplier(bits: int, q: int, prev_q: int = 0) -> float:
    """Return M_b(q) from normative Jayant tables (GAP-7 / C1 / C2).

    For B = 1 symmetric mid-rise (q in {-1, +1}), [0.90, 1.10] is indexed by consecutive sign
    agreement (0 if prev_q == 0 or q != prev_q, 1 if q == prev_q).
    For B in {2, 3, 4}, |q| spans {0..2^(B-1)} without clipping table bounds (C1 fix).
    """
    if bits == 1:
        tbl = JAYANT_B_LE_4[1]
        return tbl[1] if (prev_q != 0 and int(q) == int(prev_q)) else tbl[0]
    aq = abs(int(q))
    if bits in JAYANT_B_LE_4:
        tbl = JAYANT_B_LE_4[bits]
        return tbl[aq]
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
    prev_q: int = 0

    def relock_reset(self, anchor_delta: float | None = None) -> None:
        """Zero-on-relock or synchronized periodic reset (C §5.3 / C3)."""
        self.a1 = 0.0
        self.a2 = 0.0
        self.s_hat_1 = 0.0
        self.s_hat_2 = 0.0
        self.prev_q = 0
        if anchor_delta is not None:
            self.delta = max(DELTA_MIN, min(delta_max(self.bits), float(anchor_delta)))


def encode_step(state: AdpcmState, x: float, dither: float = 0.0) -> tuple[int, float]:
    """Encode one subband sample, updating `state` identically to decode_step."""
    s_tilde = state.a1 * state.s_hat_1 + state.a2 * state.s_hat_2
    r_prime = (x - s_tilde) + dither
    if state.bits == 1:
        # C2: symmetric 1-bit mid-rise quantizer q in {-1, +1} -> r_hat = +-0.5 * Delta
        q = 1 if r_prime >= 0 else -1
    else:
        q_min = -(1 << (state.bits - 1))
        q_max = (1 << (state.bits - 1)) - 1
        q = max(q_min, min(q_max, _round_half_away(r_prime / state.delta)))
    s_hat = decode_step(state, q)
    return q, s_hat


def decode_step(state: AdpcmState, q: int) -> float:
    """Decode one quantized residual `q` and advance `state` (alpha = 1)."""
    s_tilde = state.a1 * state.s_hat_1 + state.a2 * state.s_hat_2
    r_hat = (0.5 * q * state.delta) if state.bits == 1 else (q * state.delta)
    s_hat = s_tilde + r_hat
    a1_new = state.a1 + LMS_A1_STEP * _sign(q) * _sign(state.s_hat_1)
    a2_new = state.a2 + LMS_A2_STEP * _sign(q) * _sign(state.s_hat_2)
    state.a1, state.a2 = clamp_stability_triangle(a1_new, a2_new)
    dmax = delta_max(state.bits)
    mult = jayant_multiplier(state.bits, q, state.prev_q)
    state.delta = max(DELTA_MIN, min(dmax, state.delta * mult))
    state.prev_q = int(q)
    state.s_hat_2 = state.s_hat_1
    state.s_hat_1 = s_hat
    return s_hat


def sync_reset_if_due(state: AdpcmState, frame_idx: int, anchor_delta: float | None = None) -> bool:
    """Apply C3 synchronized periodic reset when frame_idx % ADPCM_SYNC_RESET_FRAMES == 0."""
    if frame_idx % ADPCM_SYNC_RESET_FRAMES == 0:
        state.relock_reset(anchor_delta=anchor_delta)
        return True
    return False


def encode_frame(state: AdpcmState, samples: Sequence[float], dither: Sequence[float] | None = None) -> list[int]:
    if dither is None:
        dither = [0.0] * len(samples)
    if len(dither) != len(samples):
        raise ValueError("dither length mismatch")
    return [encode_step(state, x, d)[0] for x, d in zip(samples, dither)]


def decode_frame(state: AdpcmState, qs: Sequence[int]) -> list[float]:
    return [decode_step(state, q) for q in qs]
