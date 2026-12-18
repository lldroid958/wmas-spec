"""Decoder-side CRC, D5 partial-decode gating, tiered PLC, and C4 safety limiter.

Normative text: C §8-12 / v6.3 §7.5, closed by ECO v6.3-rev1.8.
All constants mirror params/codec_decode.yaml; tests assert the mirror.
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

HDR_CRC_BITS = 12
HDR_CRC_POLY = 0x80F
HDR_CRC_INIT = 0
HDR_CRC_XOROUT = 0
HDR_CRC_REFIN = False

BAND0_CRC_BITS = 10
BAND0_CRC_POLY = 0x233
BAND0_CRC_INIT = 0
BAND0_CRC_XOROUT = 0
BAND0_CRC_REFIN = False
BAND0_CRC_PAYLOAD_BITS = 200
BAND0_CRC_MID_BITS = 100
BAND0_CRC_SIDE_BITS = 100

BAND4_CRC_BITS = 4
BAND4_CRC_POLY = 0x3
BAND4_CRC_INIT = 0
BAND4_CRC_XOROUT = 0
BAND4_CRC_REFIN = False

UL_CRC_BITS = 12
UL_CRC_POLY = 0x80F
UL_CRC_INIT = 0
UL_CRC_XOROUT = 0
UL_CRC_REFIN = False

D5_THRESHOLDS = (0.90, 0.80, 0.60)

PLC_TIER1_MAX_FRAMES = 2
PLC_TIER2_MAX_FRAMES = 10
PLC_FRAME_SAMPLES = 6
PLC_SAMPLE_RATE_HZ = 12000
MICROFADE_MIN_MS = 1.0
MICROFADE_MAX_MS = 1.5

LIMITER_THRESHOLD_DBFS = -6.0
LIMITER_THRESHOLD_LSB = 4194304
LIMITER_ATTACK_MS = 0.5
LIMITER_RELEASE_MS = 50.0
CLIP_CEILING_LSB = 4194304

AUDIO_FS_HZ = 48000
LBRR_ENABLED = False


def crc_bits(
    bits: Sequence[int],
    width: int,
    poly: int,
    init: int = 0,
    xorout: int = 0,
) -> int:
    """MSB-first CRC over ``bits`` with the frozen polynomial."""
    if width <= 0:
        raise ValueError("CRC width must be positive")
    mask = (1 << width) - 1
    reg = init & mask
    top = 1 << (width - 1)
    for bit in bits:
        msb = (reg & top) != 0
        reg = (reg << 1) & mask
        if msb ^ bool(bit & 1):
            reg ^= poly & mask
    return (reg ^ xorout) & mask


def crc_check(
    bits: Sequence[int],
    expected: int,
    width: int,
    poly: int,
    init: int = 0,
    xorout: int = 0,
) -> bool:
    return crc_bits(bits, width, poly, init, xorout) == (expected & ((1 << width) - 1))


def partial_decode_gate(
    band0_crc_ok: bool,
    band_qual: Sequence[float],
    header_crc_ok: bool = True,
    thresholds: Sequence[float] = D5_THRESHOLDS,
) -> Tuple[bool, List[bool]]:
    """D5 per-band partial decode gate.

    ``band0_crc_ok`` is the Band 0 CRC result; ``header_crc_ok`` is the
    Header CRC result.  Upper bands decode only when both pass and the
    band confidence meets its threshold.
    """
    if not (header_crc_ok and band0_crc_ok):
        return False, [False, False, False]
    return True, [float(q) >= float(thr) for q, thr in zip(band_qual, thresholds)]


class PlcStateMachine:
    """Tiered Band 0 PLC and relock crossfade.

    Tier 1: 1..tier1_max_frames -> linear extrapolation from last two valid frames.
    Tier 2: tier1_max_frames+1..tier2_max_frames -> linear fade to silence.
    Tier 3: > tier2_max_frames -> hard silence until relock.
    """

    def __init__(
        self,
        frame_samples: int = PLC_FRAME_SAMPLES,
        sample_rate_hz: int = PLC_SAMPLE_RATE_HZ,
        tier1_max_frames: int = PLC_TIER1_MAX_FRAMES,
        tier2_max_frames: int = PLC_TIER2_MAX_FRAMES,
        microfade_ms: float = MICROFADE_MIN_MS,
    ) -> None:
        self.frame_samples = int(frame_samples)
        self.sample_rate_hz = int(sample_rate_hz)
        self.tier1_max_frames = int(tier1_max_frames)
        self.tier2_max_frames = int(tier2_max_frames)
        self.microfade_samples = max(1, int(round(microfade_ms * sample_rate_hz / 1000.0)))
        self.lost_frames = 0
        self.tier = 0
        self.last_frame: List[float] = [0.0] * self.frame_samples
        self.prev_frame: List[float] = [0.0] * self.frame_samples
        self._relock_remaining = 0
        self._relock_total = self.microfade_samples
        self._relock_plc_frame: List[float] = [0.0] * self.frame_samples

    def reset(self) -> None:
        self.lost_frames = 0
        self.tier = 0
        self.last_frame = [0.0] * self.frame_samples
        self.prev_frame = [0.0] * self.frame_samples
        self._relock_remaining = 0
        self._relock_plc_frame = [0.0] * self.frame_samples

    def _plc_frame(self) -> List[float]:
        if self.lost_frames <= self.tier1_max_frames:
            out: List[float] = []
            for i in range(self.frame_samples):
                pred = 2.0 * self.last_frame[i] - self.prev_frame[i]
                out.append(max(-float(CLIP_CEILING_LSB), min(float(CLIP_CEILING_LSB), pred)))
            return out
        if self.lost_frames <= self.tier2_max_frames:
            k = self.lost_frames - self.tier1_max_frames
            denom = max(1, self.tier2_max_frames - self.tier1_max_frames + 1)
            gain = max(0.0, 1.0 - k / float(denom))
            return [gain * self.last_frame[i] for i in range(self.frame_samples)]
        return [0.0] * self.frame_samples

    def update(self, valid: bool, frame: Optional[Sequence[float]] = None) -> List[float]:
        if valid and frame is not None:
            out = [float(x) for x in frame]
            if self.lost_frames > 0:
                self._relock_plc_frame = self._plc_frame()
                self._relock_remaining = self._relock_total
            if self._relock_remaining > 0:
                n = min(self.frame_samples, self._relock_remaining)
                for i in range(n):
                    alpha = (
                        self._relock_total - self._relock_remaining + i + 1
                    ) / float(self._relock_total)
                    out[i] = alpha * out[i] + (1.0 - alpha) * self._relock_plc_frame[i]
                self._relock_remaining -= n
            self.lost_frames = 0
            self.tier = 0
            self.prev_frame = self.last_frame
            self.last_frame = [float(x) for x in frame]
            return out

        self.lost_frames += 1
        if self.lost_frames <= self.tier1_max_frames:
            self.tier = 1
        elif self.lost_frames <= self.tier2_max_frames:
            self.tier = 2
        else:
            self.tier = 3
        return self._plc_frame()


def _time_coeff(ms: float, fs_hz: int) -> float:
    if ms <= 0.0:
        return 0.0
    return math.exp(-1.0 / (float(fs_hz) * ms / 1000.0))


def safety_limiter_clip(
    samples: Sequence[float],
    threshold_lsb: float = LIMITER_THRESHOLD_LSB,
    clip_ceiling_lsb: float = CLIP_CEILING_LSB,
    attack_ms: float = LIMITER_ATTACK_MS,
    release_ms: float = LIMITER_RELEASE_MS,
    fs_hz: int = AUDIO_FS_HZ,
) -> List[float]:
    """Feedback limiter followed by a zero-lookahead hard clipper."""
    attack = _time_coeff(attack_ms, fs_hz)
    release = _time_coeff(release_ms, fs_hz)
    gain = 1.0
    out: List[float] = []
    for x in samples:
        ax = abs(float(x))
        desired = threshold_lsb / ax if ax > threshold_lsb else 1.0
        if desired < gain:
            gain = attack * gain + (1.0 - attack) * desired
        else:
            gain = release * gain + (1.0 - release) * desired
        y = float(x) * gain
        if y > clip_ceiling_lsb:
            y = float(clip_ceiling_lsb)
        elif y < -clip_ceiling_lsb:
            y = -float(clip_ceiling_lsb)
        out.append(y)
    return out


# ---- M2 Fixed-Point C4 Limiter (ECO v6.3-rev1.13) --------------------------

LIMITER_GAIN_FRAC_BITS = 23
LIMITER_COEFF_FRAC_BITS = 31
LIMITER_ATTACK_COEFF_Q31 = 2059843674
LIMITER_RELEASE_COEFF_Q31 = 2146589050


def _rh_a_div_lim(n: int, d: int) -> int:
    q = (2 * abs(n) + d) // (2 * d)
    return q if n >= 0 else -q


class LimiterFixed:
    """Bit-exact M2 fixed-point C4 limiter + hard clipper (gain Q1.23, x2 = 2*L)."""

    def __init__(
        self,
        threshold_lsb: int = int(LIMITER_THRESHOLD_LSB),
        clip_ceiling_lsb: int = int(CLIP_CEILING_LSB),
    ) -> None:
        self.thr2 = int(threshold_lsb) * 2
        self.clip2 = int(clip_ceiling_lsb) * 2
        self.gain_q23 = 1 << LIMITER_GAIN_FRAC_BITS

    def step(self, x2: int) -> int:
        ax = abs(int(x2))
        unity = 1 << LIMITER_GAIN_FRAC_BITS
        desired = unity if ax <= self.thr2 else min(unity, (self.thr2 << LIMITER_GAIN_FRAC_BITS) // ax)
        coeff = LIMITER_ATTACK_COEFF_Q31 if desired < self.gain_q23 else LIMITER_RELEASE_COEFF_Q31
        self.gain_q23 = _rh_a_div_lim(
            coeff * self.gain_q23 + ((1 << LIMITER_COEFF_FRAC_BITS) - coeff) * desired,
            1 << LIMITER_COEFF_FRAC_BITS,
        )
        y2 = _rh_a_div_lim(int(x2) * self.gain_q23, unity)
        if y2 > self.clip2:
            y2 = self.clip2
        elif y2 < -self.clip2:
            y2 = -self.clip2
        return _rh_a_div_lim(y2, 2)
