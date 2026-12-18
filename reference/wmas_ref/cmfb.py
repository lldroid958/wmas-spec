"""25-bit lossless Joint M/S transform and L=48, M=4 NPR CMFB (spec C §1–4).

Pure-Python reference model with frozen symmetric prototype coefficients (params/codec_cmfb.yaml).
Group delay = L - 1 = 47 samples (0.979 ms @ 48 kHz); NPR reconstruction error < -80 dB.
"""
from __future__ import annotations
import math
from typing import Sequence

MS_INPUT_BITS = 24
MS_DOMAIN_BITS = 25
CMFB_TAPS = 48
CMFB_BANDS = 4
CMFB_KAISER_BETA = 8.0
CMFB_GROUP_DELAY_SAMPLES = CMFB_TAPS - 1  # 47 samples = 0.979 ms @ 48 kHz
CMFB_FRAME_SAMPLES_48K = 24
CMFB_FRAME_SAMPLES_SB = 6

# Frozen L=48 symmetric prototype half p[0..23] (p[47-n] = p[n]), Kaiser beta=8.0 initialized
# and PR/NPR-refined for M=4 (NPR error ~ -89.6 dB < -80 dB).
CMFB_PROTO_HALF: tuple[float, ...] = (
    1.5525595e-05,
    3.2851911e-05,
    6.0917605e-05,
    0.000128704453,
    0.000306660663,
    0.000691303766,
    0.00133228032,
    0.002120453933,
    0.002669780714,
    0.002268815274,
    1.9086682e-05,
    -0.004785678073,
    -0.012109458351,
    -0.020627135576,
    -0.027431191719,
    -0.028252108575,
    -0.018331454215,
    0.006166634046,
    0.046595790337,
    0.100659186368,
    0.162130962834,
    0.221742124504,
    0.269138397904,
    0.295408500106,
)


def ms_forward_25bit(left: Sequence[int], right: Sequence[int]) -> tuple[list[int], list[int]]:
    """25-bit lossless Joint Mid/Side forward transform: M = L + R, S = L - R."""
    if len(left) != len(right):
        raise ValueError("left/right length mismatch")
    mid = [int(l) + int(r) for l, r in zip(left, right)]
    side = [int(l) - int(r) for l, r in zip(left, right)]
    return mid, side


def ms_inverse_25bit(mid: Sequence[float], side: Sequence[float]) -> tuple[list[float], list[float]]:
    """Inverse Joint Mid/Side transform: L = 0.5*(M + S), R = 0.5*(M - S)."""
    if len(mid) != len(side):
        raise ValueError("mid/side length mismatch")
    left = [0.5 * (float(m) + float(s)) for m, s in zip(mid, side)]
    right = [0.5 * (float(m) - float(s)) for m, s in zip(mid, side)]
    return left, right


def cmfb_prototype() -> list[float]:
    """Return full 48-tap symmetric prototype filter p[0..47]."""
    return list(CMFB_PROTO_HALF) + list(reversed(CMFB_PROTO_HALF))


def cmfb_filter_bank() -> tuple[list[list[float]], list[list[float]]]:
    """Return (h_ana, h_syn) of shape (4, 48) for the L=48, M=4 NPR CMFB (unity passband gain)."""
    p = cmfb_prototype()
    m_mid = (CMFB_TAPS - 1) / 2.0
    ana_scale = 2.0 / math.sqrt(CMFB_BANDS)  # 1.0 for M=4 -> unity analysis passband gain
    h_ana: list[list[float]] = []
    h_syn: list[list[float]] = []
    for k in range(CMFB_BANDS):
        theta = ((-1.0) ** k) * (math.pi / 4.0)
        hk = [
            ana_scale * p[n] * math.cos(((2.0 * k + 1.0) * math.pi / (2.0 * CMFB_BANDS)) * (n - m_mid) + theta)
            for n in range(CMFB_TAPS)
        ]
        h_ana.append(hk)
        h_syn.append([CMFB_BANDS * v for v in reversed(hk)])
    return h_ana, h_syn


class CmfbFilterbank:
    """Stateful L=48, M=4 NPR CMFB analysis/synthesis bank with exact 47-sample (0.979 ms) delay."""

    def __init__(self) -> None:
        self.h_ana, self.h_syn = cmfb_filter_bank()
        self.in_buf = [0.0] * CMFB_TAPS
        self.up_buf = [[0.0] * CMFB_TAPS for _ in range(CMFB_BANDS)]

    def analyze_frame(self, x_24: Sequence[float]) -> list[list[float]]:
        """Analyze 24 samples @ 48 kHz into 4 bands x 6 subband samples @ 12 kHz."""
        if len(x_24) != CMFB_FRAME_SAMPLES_48K:
            raise ValueError(f"expected {CMFB_FRAME_SAMPLES_48K} input samples")
        out = [[0.0] * CMFB_FRAME_SAMPLES_SB for _ in range(CMFB_BANDS)]
        sb_ptr = 0
        for s, val in enumerate(x_24):
            self.in_buf = [float(val)] + self.in_buf[:-1]
            if (s % CMFB_BANDS) == 0:
                for b in range(CMFB_BANDS):
                    hb = self.h_ana[b]
                    out[b][sb_ptr] = sum(hb[n] * self.in_buf[n] for n in range(CMFB_TAPS))
                sb_ptr += 1
        return out

    def synthesize_frame(self, sb_4x6: Sequence[Sequence[float]]) -> list[float]:
        """Synthesize 4 bands x 6 subband samples @ 12 kHz into 24 samples @ 48 kHz."""
        if len(sb_4x6) != CMFB_BANDS or any(len(row) != CMFB_FRAME_SAMPLES_SB for row in sb_4x6):
            raise ValueError(f"expected ({CMFB_BANDS}, {CMFB_FRAME_SAMPLES_SB}) subband frame")
        out = [0.0] * CMFB_FRAME_SAMPLES_48K
        for sb_idx in range(CMFB_FRAME_SAMPLES_SB):
            for step in range(CMFB_BANDS):
                total = 0.0
                for b in range(CMFB_BANDS):
                    v = float(sb_4x6[b][sb_idx]) if step == 0 else 0.0
                    self.up_buf[b] = [v] + self.up_buf[b][:-1]
                    hb = self.h_syn[b]
                    ub = self.up_buf[b]
                    total += sum(hb[n] * ub[n] for n in range(CMFB_TAPS))
                out[sb_idx * CMFB_BANDS + step] = total
        return out


# ---- M2 Fixed-Point CMFB (ECO v6.3-rev1.12) --------------------------------

CMFB_COEFF_FRAC_BITS = 17


def _rh_a_div(n: int, d: int) -> int:
    q = (2 * abs(n) + d) // (2 * d)
    return q if n >= 0 else -q


def _sat_25s(v: int) -> int:
    lo, hi = -(1 << 24), (1 << 24) - 1
    return lo if v < lo else (hi if v > hi else v)


def cmfb_coeff_q17() -> list[list[int]]:
    """Quantize frozen L=48 CMFB analysis coefficients to signed Q1.17 (18-bit)."""
    h_ana, _ = cmfb_filter_bank()
    scale = 1 << CMFB_COEFF_FRAC_BITS
    return [
        [
            int(math.floor(v * scale + 0.5))
            if v >= 0.0
            else -int(math.floor(-v * scale + 0.5))
            for v in row
        ]
        for row in h_ana
    ]


class CmfbFixed:
    """Bit-exact M2 fixed-point L=48 CMFB (Q1.17 coeffs, 48-bit acc, <<2 syn)."""

    def __init__(self) -> None:
        self.h_q17 = cmfb_coeff_q17()
        self.in_buf: list[int] = [0] * CMFB_TAPS
        self.up_buf: list[list[int]] = [[0] * CMFB_TAPS for _ in range(CMFB_BANDS)]

    def analyze_frame(self, pcm_24: Sequence[int]) -> list[list[int]]:
        if len(pcm_24) != CMFB_FRAME_SAMPLES_48K:
            raise ValueError(f"expected {CMFB_FRAME_SAMPLES_48K} samples, got {len(pcm_24)}")
        out = [[0] * CMFB_FRAME_SAMPLES_SB for _ in range(CMFB_BANDS)]
        ptr = 0
        for s, v in enumerate(pcm_24):
            self.in_buf = [int(v)] + self.in_buf[:-1]
            if s % CMFB_BANDS == 0:
                for b in range(CMFB_BANDS):
                    acc = sum(self.h_q17[b][n] * self.in_buf[n] for n in range(CMFB_TAPS))
                    out[b][ptr] = _sat_25s(_rh_a_div(acc, 1 << CMFB_COEFF_FRAC_BITS))
                ptr += 1
        return out

    def synthesize_frame(self, sb_4x6: Sequence[Sequence[int]]) -> list[int]:
        if len(sb_4x6) != CMFB_BANDS or any(len(row) != CMFB_FRAME_SAMPLES_SB for row in sb_4x6):
            raise ValueError(f"expected ({CMFB_BANDS}, {CMFB_FRAME_SAMPLES_SB}) subband frame")
        out = [0] * CMFB_FRAME_SAMPLES_48K
        for sb_idx in range(CMFB_FRAME_SAMPLES_SB):
            for step in range(CMFB_BANDS):
                acc = 0
                for b in range(CMFB_BANDS):
                    v = int(sb_4x6[b][sb_idx]) if step == 0 else 0
                    self.up_buf[b] = [v] + self.up_buf[b][:-1]
                    hb = self.h_q17[b]
                    ub = self.up_buf[b]
                    acc += sum(hb[CMFB_TAPS - 1 - n] * ub[n] for n in range(CMFB_TAPS))
                out[sb_idx * CMFB_BANDS + step] = _sat_25s(
                    _rh_a_div(acc << 2, 1 << CMFB_COEFF_FRAC_BITS)
                )
        return out
