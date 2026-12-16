#!/usr/bin/env python3
"""
WMAS M1/M2 DSP Reference Codec Simulation (aligned with WMAS-SPEC-v6.3-REV1.4-C & -E).

Configurable options:
  - GAP-9 (CLOSED): normative Bands 1-3 ADPCM dither is 'full' (+-1.0*Delta); 'half'/'zero' retained for trade sweeps
  - GAP-3 (CLOSED): normative TPDF PRNG is xorshift32 (13,17,5), upper 16 bits Q16, SplitMix32 per-stream seed from 0x12345678, 16-draw warm-up, never reseeded in operation (`wmas_ref.tpdf_prng.TpdfPrng`)
  - GAP-1 (CLOSED): normative rounding is half-away-from-zero (`round_half_away`) matching `band0_bfp.py` and `adpcm.py`
  - Subband filterbank: 'cmfb' (L=48 Kaiser beta=8.0, M=4 bands) or 'dct' (M1 block-DCT)

Includes ECO v6.3-rev1.4 updates:
  - C1: Full |q| Jayant tables for B=3 (5 entries) and B=4 (9 entries)
  - C2: Symmetric 1-bit mid-rise quantization (+-0.5*Delta) and sign-agreement step for B=1
  - C3: Synchronized periodic ADPCM reset every 100 frames (50 ms) keeping alpha=1
  - Group-delay-aligned (47-sample) CMFB evaluation plus direct Band 0 BFP M1-COD-1 SQNR
"""

import argparse
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple
import numpy as np

from wmas_ref.cmfb import ms_forward_25bit as _ref_ms_fwd, ms_inverse_25bit as _ref_ms_inv
from wmas_ref.tpdf_prng import TpdfPrng as DeterministicTPDF

FS = 48000
FRAME_SAMPLES_48K = 24       # 0.50 ms @ 48 kHz
SUBBAND_FS = 12000           # 4 bands -> 12 kHz subband rate
FRAME_SAMPLES_SB = 6         # 6 samples per 0.50 ms frame
NUM_BANDS = 4
CMFB_TAPS = 48
CMFB_DELAY_SAMPLES = 44  # L - 1 - (M - 1) = 44 samples for s%4==3 decimation + step==0 upsampling
ADPCM_SYNC_RESET_FRAMES = 100       # C3: 100 frames (50 ms)

# Mode 0 baseline bit allocations: (B0, B1, B2, B3)
MODE0_MID_BITS = (16, 10, 3, 0)
MODE0_SIDE_BITS = (16, 6, 2, 0)

# Jayant step-size multipliers (v6.3-REV1.4-C §5.2 / GAP-7 / C1 / C2)
JAYANT_B1 = [0.90, 1.10]  # consecutive-sign rule: 0 -> sign changed, 1 -> sign agreed
JAYANT_B2 = [0.85, 1.00, 1.20]
JAYANT_B3 = [0.90, 0.95, 1.05, 1.15, 1.25]
JAYANT_B4 = [0.92, 0.94, 0.96, 0.98, 1.02, 1.04, 1.06, 1.08, 1.12]
JAYANT_BGT4_BINS = [
    (0, 0, 0.95),
    (1, 1, 0.98),
    (2, 3, 1.02),
    (4, 7, 1.05),
    (8, 15, 1.10),
    (16, 63, 1.15),
]


@dataclass
class SimConfig:
    adpcm_dither: str = "full"       # 'full' (+-1.0*Delta), 'half' (+-0.5*Delta), 'zero'
    bfp_dither: str = "zero"         # 'zero' (conformance baseline), 'tpdf' (seeded PRNG)
    splitter: str = "cmfb"           # 'cmfb' (L=48 Kaiser beta=8.0) or 'dct' (M1 block-DCT)
    prng_seed: int = 0x12345678
    prng_bits: int = 16


def round_half_away_scalar(x: float) -> int:
    """GAP-1 normative round half-away-from-zero matching band0_bfp.py and adpcm.py."""
    return int(math.floor(x + 0.5)) if x >= 0.0 else -int(math.floor(-x + 0.5))


def round_half_away_array(x: np.ndarray) -> np.ndarray:
    """Vectorized GAP-1 normative round half-away-from-zero (avoids IEEE ties-to-even bias)."""
    return np.where(x >= 0.0, np.floor(x + 0.5), -np.floor(-x + 0.5))


def ms_forward_25bit(left_24: np.ndarray, right_24: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """25-bit lossless Mid/Side transform prior to quantization: M = L + R, S = L - R."""
    m_list, s_list = _ref_ms_fwd(left_24.tolist(), right_24.tolist())
    return np.asarray(m_list, dtype=np.int64), np.asarray(s_list, dtype=np.int64)


def ms_inverse_25bit(mid_25: np.ndarray, side_25: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Inverse M/S transform: L = (M + S) / 2, R = (M - S) / 2."""
    l_list, r_list = _ref_ms_inv(mid_25.tolist(), side_25.tolist())
    return np.asarray(l_list, dtype=np.float64), np.asarray(r_list, dtype=np.float64)


def design_l48_kaiser_cmfb(
    num_taps: int = 48, num_bands: int = 4, beta: float = 8.0
) -> Tuple[np.ndarray, np.ndarray]:
    """Design L=48 Kaiser-windowed (beta=8.0) cosine-modulated prototype & M=4 analysis/synthesis bank."""
    n = np.arange(num_taps, dtype=np.float64)
    m_mid = (num_taps - 1) / 2.0
    wc = math.pi / (2.0 * num_bands)
    idx = n - m_mid
    h_lp = np.where(np.isclose(idx, 0.0), wc / math.pi, np.sin(wc * idx) / (math.pi * idx))
    win = np.i0(beta * np.sqrt(np.maximum(0.0, 1.0 - ((n - m_mid) / m_mid) ** 2))) / np.i0(beta)
    proto = h_lp * win

    k_idx = np.arange(num_bands, dtype=np.float64)[:, None]
    n_row = n[None, :]
    theta = ((-1.0) ** k_idx) * (math.pi / 4.0)
    mod = (
        2.0
        * math.sqrt(1.0 / num_bands)
        * np.cos(((2.0 * k_idx + 1.0) * math.pi / (2.0 * num_bands)) * (n_row - m_mid) + theta)
    )
    h_ana = proto[None, :] * mod
    h_syn = h_ana[:, ::-1].copy()
    return h_ana, h_syn


class SubbandFilterbank:
    """Supports M=4 subband splitting/synthesis via L=48 CMFB or M1 block-DCT prototype."""

    def __init__(self, mode: str = "cmfb"):
        self.mode = mode
        if mode == "cmfb":
            self.h_ana, self.h_syn = design_l48_kaiser_cmfb(num_taps=CMFB_TAPS, num_bands=NUM_BANDS, beta=8.0)
            self.tap_len = self.h_ana.shape[1]
            self.in_buf = np.zeros(self.tap_len, dtype=np.float64)
            self.up_buf = np.zeros((NUM_BANDS, self.tap_len), dtype=np.float64)
            self._gain = 1.0
            self._gain = self._calibrate_gain()
        elif mode == "dct":
            k = np.arange(4)[:, None]
            n = np.arange(4)[None, :]
            scale = np.where(k == 0, math.sqrt(1.0 / 4.0), math.sqrt(2.0 / 4.0))
            self.dct4 = scale * np.cos(math.pi * (2 * n + 1) * k / 8.0)
        else:
            raise ValueError(f"Unsupported splitter mode: {mode}")

    def _calibrate_gain(self) -> float:
        saved_in = self.in_buf.copy()
        saved_up = self.up_buf.copy()
        self.in_buf.fill(0.0)
        self.up_buf.fill(0.0)
        fsig = np.arange(960, dtype=np.float64)
        tone = 10000.0 * np.sin(2.0 * math.pi * 1000.0 * fsig / FS)
        outs = []
        for i in range(0, len(tone), FRAME_SAMPLES_48K):
            sb = self.analyze_frame(tone[i : i + FRAME_SAMPLES_48K])
            outs.append(self.synthesize_frame(sb))
        rec = np.concatenate(outs)
        self.in_buf = saved_in
        self.up_buf = saved_up
        rms_in = np.sqrt(np.mean(tone[240:720] ** 2))
        rms_out = np.sqrt(np.mean(rec[240 + CMFB_DELAY_SAMPLES : 720 + CMFB_DELAY_SAMPLES] ** 2))
        return (rms_out / rms_in) if rms_out > 0 else 1.0

    def analyze_frame(self, x_24: np.ndarray) -> np.ndarray:
        """Convert 24 input samples (0.50 ms @ 48 kHz) into shape (4, 6) subband samples @ 12 kHz."""
        if self.mode == "dct":
            blocks = x_24.reshape(FRAME_SAMPLES_SB, NUM_BANDS).astype(np.float64)
            return self.dct4 @ blocks.T

        out = np.zeros((NUM_BANDS, FRAME_SAMPLES_SB), dtype=np.float64)
        sb_ptr = 0
        for s in range(FRAME_SAMPLES_48K):
            self.in_buf = np.roll(self.in_buf, 1)
            self.in_buf[0] = float(x_24[s])
            if (s % NUM_BANDS) == (NUM_BANDS - 1):
                out[:, sb_ptr] = self.h_ana @ self.in_buf
                sb_ptr += 1
        return out

    def synthesize_frame(self, sb_4x6: np.ndarray) -> np.ndarray:
        """Reconstruct 24 samples @ 48 kHz from shape (4, 6) subband samples @ 12 kHz."""
        if self.mode == "dct":
            rec_blocks = (self.dct4.T @ sb_4x6).T
            return rec_blocks.reshape(FRAME_SAMPLES_48K)

        out = np.zeros(FRAME_SAMPLES_48K, dtype=np.float64)
        for sb_idx in range(FRAME_SAMPLES_SB):
            for step in range(NUM_BANDS):
                sample_in = sb_4x6[:, sb_idx] if step == 0 else np.zeros(NUM_BANDS, dtype=np.float64)
                for b in range(NUM_BANDS):
                    self.up_buf[b] = np.roll(self.up_buf[b], 1)
                    self.up_buf[b, 0] = sample_in[b]
                out[sb_idx * NUM_BANDS + step] = float(np.sum(self.h_syn * self.up_buf)) / self._gain
        return out


def band0_bfp_encode_decode(
    x_b0: np.ndarray,
    bits_per_sample: int,
    cfg: SimConfig,
    rng: DeterministicTPDF,
) -> Tuple[np.ndarray, int]:
    """Stateless 16-bit (or mode-allocated) Band 0 BFP PCM per v6.3-REV1.4-C §5.1."""
    if bits_per_sample <= 0:
        return np.zeros_like(x_b0, dtype=np.float64), 0

    peak = float(np.max(np.abs(x_b0))) if x_b0.size > 0 else 0.0
    p_clamped = max(peak, 1.0)
    e_b = int(np.clip(math.floor(9.0 + math.log2(32767.0 / p_clamped)), 0, 15))

    scale = 2.0 ** (e_b - 9)
    q_max = (1 << (bits_per_sample - 1)) - 1
    q_min = -(1 << (bits_per_sample - 1))

    if cfg.bfp_dither == "zero":
        dither = np.zeros_like(x_b0, dtype=np.float64)
    elif cfg.bfp_dither == "tpdf":
        dither = np.array([rng.tpdf_unit_span() for _ in range(len(x_b0))], dtype=np.float64)
    else:
        raise ValueError(f"Unsupported bfp_dither: {cfg.bfp_dither}")

    scaled = x_b0 * scale + dither
    q = np.clip(round_half_away_array(scaled), q_min, q_max)
    inv_scale = 1.0 / scale if scale > 0.0 else 0.0
    return q * inv_scale, e_b


def jayant_multiplier(q: int, bits: int, prev_q: int = 0) -> float:
    """Return Jayant step-size multiplier M_b(q) per v6.3-REV1.4-C §5.2 (C1 & C2)."""
    if bits == 1:
        return JAYANT_B1[1] if (prev_q != 0 and q == prev_q) else JAYANT_B1[0]
    abs_q = abs(int(q))
    if bits == 2:
        return JAYANT_B2[abs_q]
    if bits == 3:
        return JAYANT_B3[abs_q]
    if bits == 4:
        return JAYANT_B4[abs_q]
    ell = min(63, int(math.floor(math.log2(max(abs_q, 0) + 1))))
    for lo, hi, mult in JAYANT_BGT4_BINS:
        if lo <= ell <= hi:
            return mult
    return 1.15


class LeakFreeADPCMChannel:
    """2nd-order leak-free (alpha=1) backward-adaptive ADPCM with stability triangle & C3 sync reset."""

    def __init__(self, bits: int, cfg: SimConfig, rng: DeterministicTPDF):
        self.bits = bits
        self.cfg = cfg
        self.rng = rng
        self.delta_min = 1.0
        self.delta_max = float(1 << max(1, (24 - bits + 1))) if bits > 0 else 1.0
        self.delta = self.delta_min
        self.a1 = 0.0
        self.a2 = 0.0
        self.s_hat_m1 = 0.0
        self.s_hat_m2 = 0.0
        self.prev_q = 0

    def reset_on_relock(self):
        self.a1 = 0.0
        self.a2 = 0.0
        self.s_hat_m1 = 0.0
        self.s_hat_m2 = 0.0
        self.prev_q = 0
        self.delta = self.delta_min

    def sync_reset_if_due(self, frame_idx: int) -> bool:
        """C3 synchronized periodic reset every 100 frames (50 ms). PRNG is NEVER reseeded."""
        if frame_idx % ADPCM_SYNC_RESET_FRAMES == 0:
            self.reset_on_relock()
            return True
        return False

    def _dither_value(self) -> float:
        if self.cfg.adpcm_dither == "zero":
            return 0.0
        tpdf_val = self.rng.tpdf_unit_span()
        if self.cfg.adpcm_dither == "full":
            return tpdf_val * self.delta
        if self.cfg.adpcm_dither == "half":
            return 0.5 * tpdf_val * self.delta
        raise ValueError(f"Unsupported adpcm_dither: {self.cfg.adpcm_dither}")

    def step_frame(self, x_sb: np.ndarray) -> np.ndarray:
        if self.bits <= 0:
            return np.zeros_like(x_sb, dtype=np.float64)

        q_max = (1 << (self.bits - 1)) - 1
        q_min = -(1 << (self.bits - 1))
        out = np.zeros_like(x_sb, dtype=np.float64)

        for n in range(len(x_sb)):
            s_pred = self.a1 * self.s_hat_m1 + self.a2 * self.s_hat_m2
            r = float(x_sb[n]) - s_pred
            r_dithered = r + self._dither_value()

            if self.bits == 1:
                q = 1 if r_dithered >= 0.0 else -1
                r_hat = 0.5 * q * self.delta
            else:
                q = int(np.clip(round_half_away_scalar(r_dithered / max(self.delta, 1e-12)), q_min, q_max))
                r_hat = q * self.delta

            s_hat = s_pred + r_hat
            out[n] = s_hat

            sign_q = 1.0 if q > 0 else (-1.0 if q < 0 else 0.0)
            sign_s1 = 1.0 if self.s_hat_m1 > 0 else (-1.0 if self.s_hat_m1 < 0 else 0.0)
            sign_s2 = 1.0 if self.s_hat_m2 > 0 else (-1.0 if self.s_hat_m2 < 0 else 0.0)

            self.a1 = self.a1 + (1.0 / 1024.0) * sign_q * sign_s1
            self.a2 = self.a2 + (1.0 / 2048.0) * sign_q * sign_s2

            self.a2 = float(np.clip(self.a2, -0.75, 0.75))
            bound_a1 = max(0.0, (1.0 - self.a2 - 0.05))
            self.a1 = float(np.clip(self.a1, -bound_a1, bound_a1))

            mult = jayant_multiplier(q, self.bits, self.prev_q)
            self.delta = float(np.clip(self.delta * mult, self.delta_min, self.delta_max))
            self.prev_q = q
            self.s_hat_m2 = self.s_hat_m1
            self.s_hat_m1 = s_hat

        return out


def partial_decode_gate(band0_crc_ok: bool, band_qual: Tuple[float, float, float]) -> Tuple[bool, List[bool]]:
    """D5 per-band partial decode gating per v6.3-REV1.4-C §8 & §11 (thresholds 0.90 / 0.80 / 0.60)."""
    thresholds = (0.90, 0.80, 0.60)
    if not band0_crc_ok:
        return False, [False, False, False]
    upper_ok = [q >= thr for q, thr in zip(band_qual, thresholds)]
    return True, upper_ok


def run_simulation(cfg: SimConfig, duration_sec: float = 0.05) -> Dict[str, float]:
    """Run Mode 0 stereo simulation and report group-delay-aligned SQNR + direct Band 0 BFP SQNR."""
    # Independent per-quantizer-stream PRNGs (stream_id = 4 * ch + band; ch 0=Mid, 1=Side; band 0..3).
    # rng_bfp_direct is measurement-only (raw 48 kHz M1-COD-1 check, not in the CMFB audio output) and
    # intentionally reuses stream_id=0 so ADD2 Band-0 direct figures match the stream-0 golden vectors.
    rng_bfp_direct = DeterministicTPDF(seed=cfg.prng_seed, stream_id=0, width_bits=cfg.prng_bits)
    rng_mid_b0 = DeterministicTPDF(seed=cfg.prng_seed, stream_id=0, width_bits=cfg.prng_bits)
    rng_side_b0 = DeterministicTPDF(seed=cfg.prng_seed, stream_id=4, width_bits=cfg.prng_bits)
    fb_mid = SubbandFilterbank(mode=cfg.splitter)
    fb_side = SubbandFilterbank(mode=cfg.splitter)

    adpcm_mid = [
        LeakFreeADPCMChannel(b, cfg, DeterministicTPDF(seed=cfg.prng_seed, stream_id=1 + i, width_bits=cfg.prng_bits))
        for i, b in enumerate(MODE0_MID_BITS[1:])
    ]
    adpcm_side = [
        LeakFreeADPCMChannel(b, cfg, DeterministicTPDF(seed=cfg.prng_seed, stream_id=5 + i, width_bits=cfg.prng_bits))
        for i, b in enumerate(MODE0_SIDE_BITS[1:])
    ]

    total_samples = int(FS * duration_sec)
    total_samples -= (total_samples % FRAME_SAMPLES_48K)
    t = np.arange(total_samples, dtype=np.float64) / FS

    amp_24 = float((1 << 23) - 1)
    l_in = np.rint(amp_24 * np.sin(2.0 * math.pi * 1000.0 * t)).astype(np.int64)
    r_in = np.rint(amp_24 * np.sin(2.0 * math.pi * 1000.0 * t + 0.25)).astype(np.int64)

    m_in, s_in = ms_forward_25bit(l_in, r_in)
    l_rec_all = np.zeros(total_samples, dtype=np.float64)
    r_rec_all = np.zeros(total_samples, dtype=np.float64)
    m_bfp_direct = np.zeros(total_samples, dtype=np.float64)

    num_frames = total_samples // FRAME_SAMPLES_48K
    for f in range(num_frames):
        sl = slice(f * FRAME_SAMPLES_48K, (f + 1) * FRAME_SAMPLES_48K)
        # Direct Band 0 BFP check on 6-sample chunks (M1-COD-1)
        for sb in range(0, FRAME_SAMPLES_48K, FRAME_SAMPLES_SB):
            s_idx = f * FRAME_SAMPLES_48K + sb
            m_bfp_direct[s_idx : s_idx + FRAME_SAMPLES_SB], _ = band0_bfp_encode_decode(
                m_in[s_idx : s_idx + FRAME_SAMPLES_SB].astype(np.float64), MODE0_MID_BITS[0], cfg, rng_bfp_direct
            )

        m_sb = fb_mid.analyze_frame(m_in[sl])
        s_sb = fb_side.analyze_frame(s_in[sl])

        m_dec = np.zeros_like(m_sb)
        s_dec = np.zeros_like(s_sb)

        m_dec[0], _ = band0_bfp_encode_decode(m_sb[0], MODE0_MID_BITS[0], cfg, rng_mid_b0)
        s_dec[0], _ = band0_bfp_encode_decode(s_sb[0], MODE0_SIDE_BITS[0], cfg, rng_side_b0)

        for idx in range(3):
            adpcm_mid[idx].sync_reset_if_due(f)
            adpcm_side[idx].sync_reset_if_due(f)
            m_dec[idx + 1] = adpcm_mid[idx].step_frame(m_sb[idx + 1])
            s_dec[idx + 1] = adpcm_side[idx].step_frame(s_sb[idx + 1])

        m_out_24 = fb_mid.synthesize_frame(m_dec)
        s_out_24 = fb_side.synthesize_frame(s_dec)
        l_hat, r_hat = ms_inverse_25bit(m_out_24, s_out_24)
        l_rec_all[sl] = l_hat
        r_rec_all[sl] = r_hat

    delay = CMFB_DELAY_SAMPLES if cfg.splitter == "cmfb" else 0
    skip = int(0.004 * FS)
    ref_l = l_in[skip : total_samples - delay].astype(np.float64)
    rec_l = l_rec_all[skip + delay : total_samples]
    err = ref_l - rec_l
    sig_pow = float(np.mean(ref_l ** 2))
    noise_pow = max(float(np.mean(err ** 2)), 1e-30)
    sqnr_rms_db = 10.0 * math.log10(sig_pow / noise_pow)
    peak_pow = amp_24 ** 2  # C §4.5 peak-to-noise convention (+3.01 dB above sine RMS)
    sqnr_peak_db = 10.0 * math.log10(peak_pow / noise_pow)

    bfp_err = m_in.astype(np.float64) - m_bfp_direct
    bfp_sig_pow = float(np.mean(m_in.astype(np.float64) ** 2))
    bfp_noise_pow = max(float(np.mean(bfp_err ** 2)), 1e-30)
    bfp_peak_sqnr_db = 10.0 * math.log10((float(np.max(np.abs(m_in))) ** 2) / bfp_noise_pow)
    bfp_rms_sqnr_db = 10.0 * math.log10(bfp_sig_pow / bfp_noise_pow)

    return {
        "sqnr_peak_db": sqnr_peak_db,
        "sqnr_rms_db": sqnr_rms_db,
        "bfp_peak_sqnr_db": bfp_peak_sqnr_db,
        "bfp_rms_sqnr_db": bfp_rms_sqnr_db,
        "frames_simulated": float(num_frames),
    }


def run_add2_benchmark() -> None:
    """Reproduce every table in reports/WMAS-RPT-M1-FULL-001-ADD2.adoc."""
    import os
    import sys

    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)
    from wmas_ref import adpcm

    print("=== ADD2 §2.1: M1-COD-1 & End-to-End L=48 CMFB ===")
    for bfp_d, adpcm_d in (("tpdf", "half"), ("tpdf", "full"), ("zero", "full")):
        cfg = SimConfig(adpcm_dither=adpcm_d, bfp_dither=bfp_d, splitter="cmfb")
        res = run_simulation(cfg, duration_sec=0.05)
        print(
            f"cmfb bfp={bfp_d:4s} adpcm={adpcm_d:4s} | "
            f"e2e peak={res['sqnr_peak_db']:.2f} dB / rms={res['sqnr_rms_db']:.2f} dB | "
            f"Band0_BFP peak={res['bfp_peak_sqnr_db']:.2f} dB / rms={res['bfp_rms_sqnr_db']:.2f} dB"
        )

    print("\n=== ADD2 §2.2: M1-COD-2 Multi-Tone Relock (Band 1 B=10, Frame 20 Reset) ===")
    n_frames = 120
    t = np.arange(n_frames * FRAME_SAMPLES_48K, dtype=np.float64) / FS
    amp = float(1 << 21)
    x_48k = (
        0.40 * amp * np.sin(2.0 * math.pi * 1000.0 * t)
        + 0.25 * amp * np.sin(2.0 * math.pi * 8500.0 * t)
        + 0.20 * amp * np.sin(2.0 * math.pi * 14500.0 * t)
        + 0.15 * amp * np.sin(2.0 * math.pi * 20500.0 * t)
    )
    relock_sample = 20 * FRAME_SAMPLES_SB
    for splitter in ("cmfb", "dct"):
        fb = SubbandFilterbank(mode=splitter)
        b1_all: List[float] = []
        for f in range(n_frames):
            sb = fb.analyze_frame(x_48k[f * FRAME_SAMPLES_48K : (f + 1) * FRAME_SAMPLES_48K])
            b1_all.extend(float(v) for v in sb[1])
        for scale in (0.5, 1.0):
            st = adpcm.AdpcmState(bits=10, delta=adpcm.DELTA_MIN)
            rng = DeterministicTPDF(seed=0x12345678, stream_id=1, width_bits=16)
            e5, r5, ess, rss = [], [], [], []
            for idx, x in enumerate(b1_all):
                if idx == relock_sample:
                    st.relock_reset(anchor_delta=st.delta)
                d = rng.tpdf_unit_span() * st.delta * scale
                _, s_hat = adpcm.encode_step(st, x, dither=d)
                if relock_sample <= idx < relock_sample + 60:
                    e5.append((x - s_hat) ** 2)
                    r5.append(x ** 2)
                if idx >= relock_sample + 516:
                    ess.append((x - s_hat) ** 2)
                    rss.append(x ** 2)
            print(
                f"splitter={splitter:4s} scale={scale:.1f} | "
                f"5ms_NMSE={sum(e5)/max(sum(r5),1e-30):.5f} | "
                f"ss_NMSE={sum(ess)/max(sum(rss),1e-30):.5f}"
            )

    print("\n=== ADD2 §2.3: M1-COD-2 Boundary-Clamp Stress (4800 samples: 3 kHz resonant + swept chirp+step) ===")
    stress: List[float] = []
    for n in range(4800):
        if n < 3000:
            stress.append(1200000.0 * math.sin(0.5 * math.pi * n + 0.3) + (400000.0 if 800 <= n < 1600 else 0.0))
        else:
            k = n - 3000
            freq = 200.0 + (5000.0 * k / 1800.0)
            stress.append(250000.0 * math.sin(2.0 * math.pi * freq * k / SUBBAND_FS) + (400000.0 if 400 <= k < 1000 else 0.0))
    for bits, sid in ((10, 1), (6, 5), (3, 2)):
        for scale in (0.5, 1.0):
            st = adpcm.AdpcmState(bits=bits, delta=adpcm.DELTA_MIN)
            rng = DeterministicTPDF(seed=0x12345678, stream_id=sid, width_bits=16)
            a2_clamps = a1_clamps = 0
            max_a1 = max_a2 = 0.0
            min_tri = 10.0
            sq_err = sq_sig = 0.0
            for x in stress:
                d = rng.tpdf_unit_span() * st.delta * scale
                _, s_hat = adpcm.encode_step(st, x, dither=d)
                if abs(st.a2) >= adpcm.A2_MAX - 1e-12:
                    a2_clamps += 1
                tri = (1.0 - st.a2 - adpcm.A1_MARGIN) - abs(st.a1)
                if tri <= 1e-12:
                    a1_clamps += 1
                max_a1 = max(max_a1, abs(st.a1))
                max_a2 = max(max_a2, abs(st.a2))
                min_tri = min(min_tri, tri)
                sq_err += (x - s_hat) ** 2
                sq_sig += x ** 2
            sqnr_db = 10.0 * math.log10(sq_sig / max(sq_err, 1e-30))
            print(
                f"B={bits:2d} scale={scale:.1f} | SQNR={sqnr_db:5.2f} dB | "
                f"a2_clamps={a2_clamps:4d} | a1_clamps={a1_clamps:2d} | "
                f"max|a1|={max_a1:.4f} | max|a2|={max_a2:.4f} | min_tri={min_tri:.4f}"
            )


def run_gap9_sweep() -> None:
    """Reproduce the GAP-9 comparative dither sweep in reports/WMAS-NOTE-GAP9-DITHER.adoc."""
    import os
    import sys

    here = os.path.dirname(os.path.abspath(__file__))
    if here not in sys.path:
        sys.path.insert(0, here)
    from wmas_ref import adpcm

    amp_fs = float(1 << 22)
    stimuli: Dict[str, List[float]] = {
        "fs_sine": [amp_fs * math.sin(2.0 * math.pi * 1500.0 * n / SUBBAND_FS) for n in range(600)],
        "low_40dbfs": [amp_fs * (10.0 ** (-40.0 / 20.0)) * math.sin(2.0 * math.pi * 1500.0 * n / SUBBAND_FS) for n in range(600)],
        "low_60dbfs": [amp_fs * (10.0 ** (-60.0 / 20.0)) * math.sin(2.0 * math.pi * 1500.0 * n / SUBBAND_FS) for n in range(600)],
        "chirp_step": [
            250000.0 * math.sin(2.0 * math.pi * (200.0 + 5000.0 * n / 1200.0) * n / SUBBAND_FS)
            + (400000.0 if 400 <= n < 800 else 0.0)
            for n in range(1200)
        ],
        "idle": [0.0] * 600,
    }

    for bits in (10, 6, 3, 2, 1):
        print(f"\n=== B = {bits} ===")
        for sname, xs in stimuli.items():
            base_d = None
            for scale in (0.0, 0.5, 1.0):
                st = adpcm.AdpcmState(bits=bits, delta=adpcm.DELTA_MIN)
                rng = DeterministicTPDF(seed=0x12345678, width_bits=16)
                errs: List[float] = []
                deltas: List[float] = []
                max_a2 = 0.0
                min_tri = 10.0
                flips = nonzero_r = 0
                for x in xs:
                    s_tilde = st.a1 * st.s_hat_1 + st.a2 * st.s_hat_2
                    r = x - s_tilde
                    d = (rng.tpdf_unit_span() * st.delta * scale) if scale > 0.0 else 0.0
                    q, s_hat = adpcm.encode_step(st, x, dither=d)
                    if r != 0.0:
                        nonzero_r += 1
                        if (q > 0 and r < 0) or (q < 0 and r > 0):
                            flips += 1
                    max_a2 = max(max_a2, abs(st.a2))
                    min_tri = min(min_tri, (1.0 - st.a2 - adpcm.A1_MARGIN) - abs(st.a1))
                    errs.append(x - s_hat)
                    deltas.append(st.delta)
                skip = 60 if len(xs) >= 600 else 0
                x_s, e_s, d_s = xs[skip:], errs[skip:], deltas[skip:]
                sig_p = sum(v * v for v in x_s) / len(x_s)
                err_p = sum(v * v for v in e_s) / len(e_s)
                sqnr_str = f"{10.0 * math.log10(sig_p / max(err_p, 1e-30)):6.2f}" if sig_p > 0 else "   N/A"
                mx, me = sum(x_s) / len(x_s), sum(e_s) / len(e_s)
                vx, ve = sum((v - mx) ** 2 for v in x_s), sum((v - me) ** 2 for v in e_s)
                rho = abs(sum((a - mx) * (b - me) for a, b in zip(x_s, e_s))) / math.sqrt(vx * ve) if vx > 0 and ve > 0 else 0.0
                pos_blk = [
                    math.sqrt(sum(v * v for v in e_s[i : i + 24]) / 24)
                    for i in range(0, len(e_s) - 23, 24)
                ]
                pos_blk = [v for v in pos_blk if v > 1e-12]
                nmod = (20.0 * math.log10(max(pos_blk) / min(pos_blk))) if len(pos_blk) >= 2 else 0.0
                mean_d = sum(d_s) / len(d_s)
                if scale == 0.0:
                    base_d = mean_d
                infl = mean_d / base_d if base_d else 1.0
                flip_pct = (100.0 * flips / nonzero_r) if nonzero_r else 0.0
                print(
                    f"  {sname:10s} s={scale:.1f} | SQNR={sqnr_str} dB | rms_e={math.sqrt(err_p):9.1f} | "
                    f"rho={rho:.3f} | nmod={nmod:5.1f} dB | mean_D={mean_d:10.1f} ({infl:4.2f}x) | "
                    f"max|a2|={max_a2:.4f} | tri_m={min_tri:.4f} | flip={flip_pct:4.1f}%"
                )


def main():
    parser = argparse.ArgumentParser(description="WMAS M1/M2 Codec Reference Simulation")
    parser.add_argument("--adpcm-dither", choices=["full", "half", "zero"], default="full")
    parser.add_argument("--bfp-dither", choices=["zero", "tpdf"], default="zero")
    parser.add_argument("--splitter", choices=["cmfb", "dct"], default="cmfb")
    parser.add_argument("--prng-seed", type=lambda v: int(v, 0), default=0x12345678)
    parser.add_argument("--prng-bits", type=int, default=16)
    parser.add_argument("--duration", type=float, default=0.05)
    parser.add_argument("--benchmark", choices=["single", "add2", "gap9"], default="single")
    args = parser.parse_args()

    if args.benchmark == "add2":
        run_add2_benchmark()
        return
    if args.benchmark == "gap9":
        run_gap9_sweep()
        return

    cfg = SimConfig(
        adpcm_dither=args.adpcm_dither,
        bfp_dither=args.bfp_dither,
        splitter=args.splitter,
        prng_seed=args.prng_seed,
        prng_bits=args.prng_bits,
    )
    res = run_simulation(cfg, duration_sec=args.duration)
    print(
        f"splitter={cfg.splitter} bfp_dither={cfg.bfp_dither} adpcm_dither={cfg.adpcm_dither} | "
        f"end2end SQNR_peak={res['sqnr_peak_db']:.2f} dB, SQNR_rms={res['sqnr_rms_db']:.2f} dB | "
        f"M1-COD-1 Band0_BFP_peak={res['bfp_peak_sqnr_db']:.2f} dB (rms={res['bfp_rms_sqnr_db']:.2f} dB)"
    )


if __name__ == "__main__":
    main()
