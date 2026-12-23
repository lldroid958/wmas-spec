#!/usr/bin/env python3
"""Bands 1-3 ADPCM stress + C3 sync-reset transient + D5 partial-decode quality harness.

Task 9 objective audio-quality harness (M1-COD-2 / M1-COD-3 / M2-COD-1 / M2-COD-2
pre-listening checks).  Pure stdlib + numpy.  Reuses the normative reference modules
verbatim -- nothing in the codec datapath is re-implemented here:

  * reference/wmas_ref/cmfb.py         L=48 M=4 NPR CMFB (CmfbFilterbank)
  * reference/wmas_ref/adpcm.py        alpha=1 Bands 1-3 ADPCM (AdpcmState, encode_step,
                                       decode_step, sync_reset_if_due, relock_reset)
  * reference/wmas_ref/codec_decode.py D5 partial_decode_gate (0.90/0.80/0.60)
  * reference/wmas_ref/tpdf_prng.py    GAP-3 xorshift32 TPDF dither (TpdfPrng)

Experiments
  A reset : C3 100-frame sync reset ON vs OFF, no erasures.  Per-band subband SQNR,
            peak/RMS reconstruction error in +/-20-sample windows around each reset
            boundary, and exact encoder/decoder lock drift (must be 0).
  B relock: 1/2/5/10-frame Bands 1-3 erasure bursts (Band 0 transparent/survives).
            Decoder freezes state during the burst, then zero-on-relock with the
            header Delta anchor on the first valid frame (C section 10).  Tracking
            error (decoder s_hat - encoder s_hat) over 0 ms / 5 ms (60 smp) / 43 ms
            (516 smp) windows @ 12 kHz, for C3 OFF (LMS-only) and C3 ON (normative).
  C d5    : link-quality sweep [0.50..0.95] with a 5-frame burst.  D5 per-band
            gating vs a conservative hard-mute baseline; per-band subband NMSE and
            SNR gain of D5 over mute.

ASSUMPTIONS (measurement-convention choices; no normative datapath changes):
  # ASSUMPTION: mono single-channel harness (no M/S).  Default bit allocation is the
  #   frozen Mode 3 "Bright/Air" Mid row (B1,B2,B3)=(9,4,2) from C section 6 -- the only
  #   frozen mode with all three upper bands active on one channel (Mode 0 has B3=0).
  #   Override with --bits (e.g. "10,3,0" = Mode 0 Mid).
  # ASSUMPTION: Band 0 is transparent (unquantized passthrough, no BFP/PLC).  Erasures
  #   hit Bands 1-3 only ("Band 0 survives"), so all measured error is attributable to
  #   Bands 1-3 ADPCM + CMFB NPR, not Band 0 BFP (~-90 dB) or PLC.
  # ASSUMPTION: TPDF stream_id = band (DL Mid namespace 4*ch+band with ch=0), base seed
  #   = --seed (default 0x12345678).  PRNG free-runs, never reseeded on C3 (GAP-3).
  # ASSUMPTION: the 14-bit header log-Delta anchor (C section 8.1 LUT, codec_pack.py) is
  #   modeled at infinite precision: anchor = encoder Delta at the boundary frame.
  #   LUT quantization would add at most one LUT step of Delta mismatch.
  # ASSUMPTION: Experiment B reports both C3 OFF (isolates section 5.3/10 LMS
  #   re-convergence; residual coefficient-offset floor persists) and C3 ON (normative:
  #   exact encoder re-alignment at the next boundary <= 600 samples).  Summary uses
  #   the conservative C3-OFF worst-case burst (10 frames).
  # ASSUMPTION: hard-mute baseline = single conservative gate at max(D5_THRESHOLDS):
  #   any frame with q < 0.90 (or erased) mutes ALL of Bands 1-3 together.  D5 decodes
  #   each band whose own threshold passes.  Both policies share identical relock rules.
  # ASSUMPTION: error windows -- reset: +/-20 subband samples around f*6 for f=100,200,..
  #   (f=0 startup excluded); SQNR/NMSE skip the first 120 subband samples (10 ms startup);
  #   relock: 0 ms = first 6 samples, 5 ms = samples [0,60), 43 ms = samples [516,end)
  #   after the first valid frame (ADD2 convention); peak = max over first 60 samples.
  # ASSUMPTION: dBFS reference = 2^23 (mono 24-bit full scale); dB values floored at
  #   -200 dB.  C4 limiter is a hearing-safety stage and is excluded from the objective
  #   measurement path (it would clip the near-full-scale multitone and pollute NMSE).
  # ASSUMPTION: WAV error files are aligned by the CMFB group delay (47 samples).
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import re
import sys
import wave

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
_REF = os.path.join(ROOT, "reference")
if _REF not in sys.path:
    sys.path.insert(0, _REF)

from wmas_ref import adpcm
from wmas_ref.cmfb import (
    CMFB_BANDS,
    CMFB_FRAME_SAMPLES_48K,
    CMFB_FRAME_SAMPLES_SB,
    CMFB_GROUP_DELAY_SAMPLES,
    CmfbFilterbank,
)
from wmas_ref.codec_decode import D5_THRESHOLDS, partial_decode_gate
from wmas_ref.tpdf_prng import TPDF_BASE_SEED, TpdfPrng

FS = 48000
SB_FS = 12000
FULL_SCALE = float(1 << 23)          # mono 24-bit signed full scale
DB_FLOOR = -200.0
DEFAULT_BITS = (9, 4, 2)             # Mode 3 Mid (B1,B2,B3); see ASSUMPTION above
BURST_LENS = (1, 2, 5, 10)           # frames (0.5..5.0 ms)
QUALITIES = (0.50, 0.60, 0.70, 0.80, 0.90, 0.95)
C_BURST = 5                          # fixed burst for the D5 quality sweep
SUMMARY_BURST = 10                   # worst-case burst shown in the summary table
SUMMARY_QUALITY = 0.80               # representative degraded link for summary gain
SKIP_SB = 120                        # 10 ms startup skipped in SQNR/NMSE
RESET_WIN = 20                       # +/- samples around C3 boundary
RELOCK_PARTIAL = 60                  # 5 ms @ 12 kHz
RELOCK_FULL = 516                    # 43 ms @ 12 kHz
SIGNAL_NAMES = (
    "hf_chirp", "transient_burst", "pink_noise", "multitone", "silence_low_level",
)

CSV_FIELDS = (
    "experiment", "signal", "band", "variant", "burst_frames", "quality",
    "sqnr_db", "sqnr_noreset_db", "c3_peak_err_dbfs", "c3_rms_err_dbfs",
    "lock_drift_lsb", "relock_0ms_err_db", "relock_5ms_err_db", "relock_43ms_err_db",
    "relock_peak_err_db", "relock_5ms_nmse", "relock_43ms_nmse",
    "nmse_d5", "nmse_mute", "d5_gain_vs_mute_db",
)


# ---------------------------------------------------------------- params (stdlib only)
def load_codec_adpcm_params(path: str | None = None) -> dict:
    """Read the needed scalars from params/codec_adpcm.yaml without PyYAML.

    # ASSUMPTION: minimal regex reader for the flat inline-mapping subset
    #   `name: {value: <number>, ...}` used by params/codec_adpcm.yaml.  This is NOT a
    #   general YAML parser; it exists only to keep the harness stdlib+numpy-only.
    """
    path = path or os.path.join(ROOT, "params", "codec_adpcm.yaml")
    with open(path, encoding="utf-8") as f:
        text = f.read()
    keys = (
        "adpcm_sync_reset_frames", "adpcm_relock_partial_samples",
        "adpcm_relock_full_samples", "adpcm_dither_scale_lsb",
        "d5_q1_threshold", "d5_q2_threshold", "d5_q3_threshold",
    )
    out = {}
    for k in keys:
        m = re.search(r"^%s:\s*\{[^}]*?value:\s*([0-9.eE+-]+)" % re.escape(k), text, re.M)
        if m is None:
            raise ValueError(f"param '{k}' not found in {path}")
        out[k] = float(m.group(1))
    return out


# ---------------------------------------------------------------- stimulus generators
def _peak_scale(x: np.ndarray, peak_frac: float) -> np.ndarray:
    """Scale so max|x| = peak_frac * full scale (never clips)."""
    mx = float(np.max(np.abs(x))) if x.size else 0.0
    if mx > 0.0:
        x = x * (peak_frac * FULL_SCALE / mx)
    return x


def gen_hf_chirp(n: int, seed: int) -> np.ndarray:
    """Phase-continuous linear sweep 6 -> 22 kHz at -6 dBFS peak."""
    t = np.arange(n, dtype=np.float64) / FS
    T = max(n, 1) / FS
    f0, f1 = 6000.0, 22000.0
    phase = 2.0 * math.pi * (f0 * t + 0.5 * (f1 - f0) * t * t / T)
    x = 0.5 * FULL_SCALE * np.sin(phase)
    return np.rint(x).astype(np.int64)


def gen_transient_burst(n: int, seed: int) -> np.ndarray:
    """Sparse snare-like attacks: 1-sample attack, ~4 ms exp decay, high crest factor.

    # ASSUMPTION: burst spacing 15..35 ms (rng), decay tau 4 ms, background -46 dBFS
    #   white noise; peak normalized to -0.9 dBFS (0.9 * FS).
    """
    rng = np.random.default_rng(seed)
    x = rng.standard_normal(n) * (FULL_SCALE * 10.0 ** (-46.0 / 20.0))
    tau = 0.004 * FS
    pos = int(0.005 * FS)
    while pos < n:
        length = min(n - pos, int(10.0 * tau))
        k = np.arange(length, dtype=np.float64)
        env = np.exp(-k / tau)
        env[0] = 1.0
        x[pos:pos + length] += rng.standard_normal(length) * env * FULL_SCALE
        pos += int(rng.integers(int(0.015 * FS), int(0.035 * FS)))
    x = _peak_scale(x, 0.9)
    return np.rint(x).astype(np.int64)


def gen_pink_noise(n: int, seed: int) -> np.ndarray:
    """-3 dB/oct (power ~ 1/f) noise, -12 dBFS RMS, peak-guarded below full scale.

    # ASSUMPTION: FFT shaping 1/sqrt(f) of white noise (exact -3 dB/oct power slope);
    #   if the crest factor would clip, the whole signal is backed off to 0.95 FS peak
    #   (RMS then slightly below -12 dBFS).
    """
    rng = np.random.default_rng(seed)
    w = rng.standard_normal(n)
    spec = np.fft.rfft(w)
    f = np.arange(spec.size, dtype=np.float64)
    f[0] = 1.0
    spec = spec / np.sqrt(f)
    spec[0] = 0.0
    x = np.fft.irfft(spec, n=n)
    rms = float(np.sqrt(np.mean(x * x)))
    if rms > 0.0:
        x = x * (FULL_SCALE * 10.0 ** (-12.0 / 20.0) / rms)
    mx = float(np.max(np.abs(x))) if x.size else 0.0
    if mx > 0.95 * FULL_SCALE:
        x = x * (0.95 * FULL_SCALE / mx)
    return np.rint(x).astype(np.int64)


def gen_multitone(n: int, seed: int) -> np.ndarray:
    """Dense harmonic bank 200 Hz..20 kHz (200 Hz spacing), random phases, ~-0.4 dBFS peak."""
    rng = np.random.default_rng(seed)
    t = np.arange(n, dtype=np.float64) / FS
    freqs = np.arange(200.0, 20000.0 + 1.0, 200.0)
    phases = rng.uniform(0.0, 2.0 * math.pi, size=freqs.size)
    x = np.sum(np.sin(2.0 * math.pi * freqs[:, None] * t[None, :] + phases[:, None]), axis=0)
    x = _peak_scale(x, 0.95)
    return np.rint(x).astype(np.int64)


def gen_silence_low_level(n: int, seed: int) -> np.ndarray:
    """-60 dBFS peak 1 kHz sine (idle-tone / limit-cycle check under GAP-9 dither).

    # ASSUMPTION: -60 dBFS is peak-referenced (amplitude = FS * 10^(-60/20) ~ 8389 LSB).
    """
    t = np.arange(n, dtype=np.float64) / FS
    x = FULL_SCALE * 10.0 ** (-60.0 / 20.0) * np.sin(2.0 * math.pi * 1000.0 * t)
    return np.rint(x).astype(np.int64)


SIGNAL_GENERATORS = {
    "hf_chirp": gen_hf_chirp,
    "transient_burst": gen_transient_burst,
    "pink_noise": gen_pink_noise,
    "multitone": gen_multitone,
    "silence_low_level": gen_silence_low_level,
}


# ---------------------------------------------------------------- metric helpers
def _db(v: float) -> float:
    return max(DB_FLOOR, 10.0 * math.log10(max(v, 1e-30)))


def sqnr_db(x: np.ndarray, e: np.ndarray) -> float:
    return _db(float(np.mean(x * x)) / max(float(np.mean(e * e)), 1e-30))


def rms_dbfs(e: np.ndarray) -> float:
    if e.size == 0:
        return DB_FLOOR
    return max(DB_FLOOR, 20.0 * math.log10(max(float(np.sqrt(np.mean(e * e))), 1e-30) / FULL_SCALE))


def peak_dbfs(e: np.ndarray) -> float:
    if e.size == 0:
        return DB_FLOOR
    return max(DB_FLOOR, 20.0 * math.log10(max(float(np.max(np.abs(e))), 1e-30) / FULL_SCALE))


def nmse(x: np.ndarray, y: np.ndarray) -> float:
    e = x - y
    return float(np.mean(e * e)) / max(float(np.mean(x * x)), 1e-30)


def burst_start_frame(n_frames: int) -> int:
    return max(20, n_frames // 2 - 10)


# ---------------------------------------------------------------- pipeline passes
def analyze_signal(x48: np.ndarray) -> np.ndarray:
    """Normative L=48 CMFB analysis -> (n_frames, 4, 6) float64 subband samples."""
    n_frames = len(x48) // CMFB_FRAME_SAMPLES_48K
    fb = CmfbFilterbank()
    sb = np.zeros((n_frames, CMFB_BANDS, CMFB_FRAME_SAMPLES_SB), dtype=np.float64)
    for f in range(n_frames):
        sl = x48[f * CMFB_FRAME_SAMPLES_48K:(f + 1) * CMFB_FRAME_SAMPLES_48K]
        sb[f] = np.asarray(fb.analyze_frame(sl.tolist()), dtype=np.float64)
    return sb


def encode_pass(sb: np.ndarray, bits: tuple, seed: int, c3_enabled: bool):
    """Encoder-side ADPCM for Bands 1-3 with GAP-9 full-LSB TPDF dither.

    Returns (qs, shat, deltas, states): per-frame codewords, encoder reconstruction,
    per-frame-start Delta (the ideal header anchor), and final AdpcmState per band.
    """
    n_frames = sb.shape[0]
    active = [b for b in (1, 2, 3) if bits[b - 1] > 0]
    states = {b: adpcm.AdpcmState(bits=bits[b - 1]) for b in active}
    rngs = {b: TpdfPrng(seed=seed, stream_id=b) for b in active}
    qs = np.zeros((n_frames, CMFB_BANDS, CMFB_FRAME_SAMPLES_SB), dtype=np.int64)
    shat = np.zeros_like(sb)
    deltas = np.zeros((n_frames, CMFB_BANDS), dtype=np.float64)
    for f in range(n_frames):
        for b in active:
            st = states[b]
            if c3_enabled:
                adpcm.sync_reset_if_due(st, f, anchor_delta=st.delta)
            deltas[f, b] = st.delta
            for n in range(CMFB_FRAME_SAMPLES_SB):
                d = rngs[b].tpdf_unit_span() * adpcm.DITHER_SCALE_DELTA * st.delta
                q, s = adpcm.encode_step(st, float(sb[f, b, n]), dither=d)
                qs[f, b, n] = q
                shat[f, b, n] = s
    return qs, shat, deltas, states


def decode_pass(qs: np.ndarray, deltas: np.ndarray, bits: tuple, c3_enabled: bool,
                erased=frozenset(), gate=None):
    """Decoder-side ADPCM with D5 gating, erasures, C3 reset and zero-on-relock.

    gate: None (all bands trusted) or a 3-bool sequence from partial_decode_gate.
    Erased/gated-off frames mute the band to zero and freeze its state; the first
    valid+gated frame afterwards executes relock_reset anchored to the header Delta
    (C section 10).  C3 boundaries reset both sides with the same anchor (C section 5.3).
    """
    n_frames = qs.shape[0]
    active = [b for b in (1, 2, 3) if bits[b - 1] > 0]
    states = {b: adpcm.AdpcmState(bits=bits[b - 1]) for b in active}
    pending = {b: False for b in active}
    out = np.zeros((n_frames, CMFB_BANDS, CMFB_FRAME_SAMPLES_SB), dtype=np.float64)
    for f in range(n_frames):
        for b in active:
            st = states[b]
            if c3_enabled:
                adpcm.sync_reset_if_due(st, f, anchor_delta=float(deltas[f, b]))
            ok = (f not in erased) and (gate is None or gate[b - 1])
            if ok:
                if pending[b]:
                    st.relock_reset(anchor_delta=float(deltas[f, b]))
                    pending[b] = False
                for n in range(CMFB_FRAME_SAMPLES_SB):
                    out[f, b, n] = adpcm.decode_step(st, int(qs[f, b, n]))
            else:
                pending[b] = True  # mute to zero, freeze state until relock
    return out, states


def synthesize_output(sb: np.ndarray, dec: np.ndarray) -> np.ndarray:
    """CMFB synthesis with transparent Band 0 + decoded Bands 1-3 -> 48 kHz float."""
    fb = CmfbFilterbank()
    n_frames = sb.shape[0]
    y = np.zeros(n_frames * CMFB_FRAME_SAMPLES_48K, dtype=np.float64)
    for f in range(n_frames):
        frame = [sb[f, 0].tolist(), dec[f, 1].tolist(), dec[f, 2].tolist(), dec[f, 3].tolist()]
        y[f * CMFB_FRAME_SAMPLES_48K:(f + 1) * CMFB_FRAME_SAMPLES_48K] = fb.synthesize_frame(frame)
    return y


# ---------------------------------------------------------------- experiments
def experiment_reset(name, sb, bits, enc_on, enc_off, rows):
    """A: C3 ON vs OFF, no erasures; SQNR + reset-boundary error + exact lock check."""
    qs_on, sh_on, dl_on, st_enc = enc_on
    dec_on, st_dec = decode_pass(qs_on, dl_on, bits, c3_enabled=True)
    sh_off = enc_off[1]
    n_frames = sb.shape[0]
    n_sb = n_frames * CMFB_FRAME_SAMPLES_SB
    drift = float(np.max(np.abs(dec_on - sh_on))) if sh_on.size else 0.0
    centers = [f * CMFB_FRAME_SAMPLES_SB
               for f in range(adpcm.ADPCM_SYNC_RESET_FRAMES, n_frames, adpcm.ADPCM_SYNC_RESET_FRAMES)]
    win_idx = (np.concatenate([np.arange(max(0, c - RESET_WIN), min(n_sb, c + RESET_WIN))
                               for c in centers]) if centers else np.array([], dtype=int))
    for b in (1, 2, 3):
        if bits[b - 1] <= 0:
            continue
        x = sb[:, b, :].reshape(-1)[SKIP_SB:]
        e_on = x - sh_on[:, b, :].reshape(-1)[SKIP_SB:]
        e_off = x - sh_off[:, b, :].reshape(-1)[SKIP_SB:]
        err_flat = (sb[:, b, :] - sh_on[:, b, :]).reshape(-1)
        win_err = err_flat[win_idx]
        rows.append({
            "experiment": "reset", "signal": name, "band": b,
            "sqnr_db": sqnr_db(x, e_on), "sqnr_noreset_db": sqnr_db(x, e_off),
            "c3_peak_err_dbfs": peak_dbfs(win_err), "c3_rms_err_dbfs": rms_dbfs(win_err),
            "lock_drift_lsb": drift,
        })


def experiment_relock(name, sb, bits, enc_on, enc_off, rows):
    """B: erasure bursts + zero-on-relock convergence (C3 OFF and C3 ON variants).

    Tracking error = decoder s_hat - encoder s_hat.  Also reports prediction-gain
    NMSE (decoder output vs analyzed input) in the 5 ms / 43 ms windows -- the
    quantity the spec's ~5 ms / ~43 ms convergence figures refer to (ADD2).
    """
    n_frames = sb.shape[0]
    start = burst_start_frame(n_frames)
    if n_frames < start + max(BURST_LENS) + math.ceil((RELOCK_FULL + 60) / CMFB_FRAME_SAMPLES_SB):
        raise ValueError(
            f"duration too short for relock windows: need >= "
            f"{(start + max(BURST_LENS)) * 0.5 + (RELOCK_FULL + 60) / 12.0:.0f} ms")
    n_sb = n_frames * CMFB_FRAME_SAMPLES_SB
    for variant, enc in (("c3_off", enc_off), ("c3_on", enc_on)):
        qs, sh_enc, deltas, _ = enc
        c3 = variant == "c3_on"
        for L in BURST_LENS:
            erased = frozenset(range(start, start + L))
            dec, _ = decode_pass(qs, deltas, bits, c3_enabled=c3, erased=erased)
            r0 = (start + L) * CMFB_FRAME_SAMPLES_SB  # first valid subband sample after burst
            for b in (1, 2, 3):
                if bits[b - 1] <= 0:
                    continue
                e = (dec[:, b, :] - sh_enc[:, b, :]).reshape(-1)
                x = sb[:, b, :].reshape(-1)
                y = dec[:, b, :].reshape(-1)
                rows.append({
                    "experiment": "relock", "signal": name, "band": b, "variant": variant,
                    "burst_frames": L,
                    "relock_0ms_err_db": rms_dbfs(e[r0:r0 + CMFB_FRAME_SAMPLES_SB]),
                    "relock_5ms_err_db": rms_dbfs(e[r0:r0 + RELOCK_PARTIAL]),
                    "relock_43ms_err_db": rms_dbfs(e[r0 + RELOCK_FULL:n_sb]),
                    "relock_peak_err_db": peak_dbfs(e[r0:r0 + RELOCK_PARTIAL]),
                    "relock_5ms_nmse": nmse(x[r0:r0 + RELOCK_PARTIAL], y[r0:r0 + RELOCK_PARTIAL]),
                    "relock_43ms_nmse": nmse(x[r0 + RELOCK_FULL:n_sb], y[r0 + RELOCK_FULL:n_sb]),
                })


def experiment_d5(name, sb, bits, enc_on, rows):
    """C: D5 per-band partial decode vs conservative hard mute across link quality."""
    qs_on, sh_on, dl_on, _ = enc_on
    n_frames = sb.shape[0]
    start = burst_start_frame(n_frames)
    erased = frozenset(range(start, start + C_BURST))
    mute_thr = max(D5_THRESHOLDS)
    for q in QUALITIES:
        _, gate_d5 = partial_decode_gate(True, [q, q, q], header_crc_ok=True)
        gate_mute = [q >= mute_thr] * 3
        dec_d5, _ = decode_pass(qs_on, dl_on, bits, c3_enabled=True, erased=erased, gate=gate_d5)
        dec_mu, _ = decode_pass(qs_on, dl_on, bits, c3_enabled=True, erased=erased, gate=gate_mute)
        for b in (1, 2, 3):
            if bits[b - 1] <= 0:
                continue
            x = sb[:, b, :].reshape(-1)[SKIP_SB:]
            n_d5 = nmse(x, dec_d5[:, b, :].reshape(-1)[SKIP_SB:])
            n_mu = nmse(x, dec_mu[:, b, :].reshape(-1)[SKIP_SB:])
            rows.append({
                "experiment": "d5", "signal": name, "band": b,
                "burst_frames": C_BURST, "quality": q,
                "nmse_d5": n_d5, "nmse_mute": n_mu,
                "d5_gain_vs_mute_db": _db(n_mu / max(n_d5, 1e-30)),
            })


# ---------------------------------------------------------------- suite / export
def run_suite(signal_names, experiments, duration_ms, seed, bits=DEFAULT_BITS, wav_dir=None):
    n_frames = max(1, int(round(duration_ms / 0.5)))
    n_samples = n_frames * CMFB_FRAME_SAMPLES_48K
    rows, summary = [], []
    for name in signal_names:
        x48 = SIGNAL_GENERATORS[name](n_samples, seed)
        sb = analyze_signal(x48)
        base = len(rows)
        enc_on = encode_pass(sb, bits, seed, c3_enabled=True)
        enc_off = (encode_pass(sb, bits, seed, c3_enabled=False)
                   if ("reset" in experiments or "relock" in experiments) else None)
        if "reset" in experiments:
            experiment_reset(name, sb, bits, enc_on, enc_off, rows)
        if "relock" in experiments:
            experiment_relock(name, sb, bits, enc_on, enc_off, rows)
        if "d5" in experiments:
            experiment_d5(name, sb, bits, enc_on, rows)
        sig_rows = rows[base:]
        for b in (1, 2, 3):
            if bits[b - 1] <= 0:
                continue
            srow = {"signal": name, "band": b}
            for r in sig_rows:
                if r["band"] != b:
                    continue
                if r["experiment"] == "reset":
                    srow["sqnr_db"] = r["sqnr_db"]
                    srow["c3_peak_err_dbfs"] = r["c3_peak_err_dbfs"]
                elif (r["experiment"] == "relock" and r.get("burst_frames") == SUMMARY_BURST
                      and r.get("variant") == "c3_off"):
                    srow["relock_5ms_err_db"] = r["relock_5ms_err_db"]
                    srow["relock_43ms_err_db"] = r["relock_43ms_err_db"]
                elif r["experiment"] == "d5" and r.get("quality") == SUMMARY_QUALITY:
                    srow["d5_gain_vs_mute_db"] = r["d5_gain_vs_mute_db"]
            summary.append(srow)
        if wav_dir:
            _export_wavs(wav_dir, name, x48, sb, bits, seed, enc_on)
    return rows, summary


def _write_wav24(path: str, x: np.ndarray) -> None:
    """stdlib wave export: mono 48 kHz, 24-bit signed little-endian (3-byte samples)."""
    v = np.clip(np.rint(x), -(1 << 23), (1 << 23) - 1).astype(np.int64)
    packed = b"".join(int(s).to_bytes(3, "little", signed=True) for s in v)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(3)
        w.setframerate(FS)
        w.writeframes(packed)


def _export_wavs(wav_dir, name, x48, sb, bits, seed, enc_on):
    os.makedirs(wav_dir, exist_ok=True)
    qs_on, sh_on, dl_on, _ = enc_on
    dec_clean, _ = decode_pass(qs_on, dl_on, bits, c3_enabled=True)
    y_clean = synthesize_output(sb, dec_clean)
    delay = CMFB_GROUP_DELAY_SAMPLES
    err = x48[:len(x48) - delay].astype(np.float64) - y_clean[delay:]
    _write_wav24(os.path.join(wav_dir, f"{name}_ref.wav"), x48.astype(np.float64))
    _write_wav24(os.path.join(wav_dir, f"{name}_dec_clean.wav"), y_clean)
    _write_wav24(os.path.join(wav_dir, f"{name}_err_clean.wav"), err)
    start = burst_start_frame(sb.shape[0])
    erased = frozenset(range(start, start + C_BURST))
    q = SUMMARY_QUALITY
    _, gate_d5 = partial_decode_gate(True, [q, q, q], header_crc_ok=True)
    gate_mute = [q >= max(D5_THRESHOLDS)] * 3
    dec_d5, _ = decode_pass(qs_on, dl_on, bits, c3_enabled=True, erased=erased, gate=gate_d5)
    dec_mu, _ = decode_pass(qs_on, dl_on, bits, c3_enabled=True, erased=erased, gate=gate_mute)
    _write_wav24(os.path.join(wav_dir, f"{name}_dec_d5_q080_burst{C_BURST}.wav"),
                 synthesize_output(sb, dec_d5))
    _write_wav24(os.path.join(wav_dir, f"{name}_dec_mute_q080_burst{C_BURST}.wav"),
                 synthesize_output(sb, dec_mu))


# ---------------------------------------------------------------- CLI
def _fmt(v):
    return f"{v:9.2f}" if isinstance(v, (int, float)) else "      n/a"


def print_summary(summary):
    cols = ("sqnr_db", "c3_peak_err_dbfs", "relock_5ms_err_db", "relock_43ms_err_db",
            "d5_gain_vs_mute_db")
    hdr = f"{'signal':<18} {'band':>4} " + " ".join(f"{c:>18}" for c in cols)
    print(hdr)
    print("-" * len(hdr))
    for r in summary:
        print(f"{r['signal']:<18} {r['band']:>4} " + " ".join(f"{_fmt(r.get(c)):>18}" for c in cols))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--signal", choices=[*SIGNAL_NAMES, "all"], default="all")
    p.add_argument("--experiment", choices=["reset", "relock", "d5", "all"], default="all")
    p.add_argument("--duration-ms", type=float, default=250.0)
    p.add_argument("--seed", type=lambda v: int(v, 0), default=TPDF_BASE_SEED)
    p.add_argument("--out-csv", default=None)
    p.add_argument("--wav-dir", default=None)
    p.add_argument("--quick", action="store_true", help="120 ms runs (< 10 s total)")
    p.add_argument("--bits", default="9,4,2",
                   help="Bands 1-3 bit allocation (default Mode 3 Mid 9,4,2; Mode 0 Mid = 10,3,0)")
    args = p.parse_args(argv)

    bits = tuple(int(v) for v in args.bits.split(","))
    if len(bits) != 3 or any(b < 0 or b > 16 for b in bits):
        p.error("--bits must be three integers in 0..16")
    duration = 120.0 if args.quick else args.duration_ms
    signals = list(SIGNAL_NAMES) if args.signal == "all" else [args.signal]
    experiments = ["reset", "relock", "d5"] if args.experiment == "all" else [args.experiment]

    prm = load_codec_adpcm_params()
    assert int(prm["adpcm_sync_reset_frames"]) == adpcm.ADPCM_SYNC_RESET_FRAMES
    assert (prm["d5_q1_threshold"], prm["d5_q2_threshold"], prm["d5_q3_threshold"]) == D5_THRESHOLDS

    rows, summary = run_suite(signals, experiments, duration, args.seed, bits, args.wav_dir)
    print(f"# stress_adpcm_d5: duration={duration:g} ms seed={args.seed:#x} bits={bits} "
          f"signals={len(signals)} experiments={experiments}")
    print_summary(summary)
    if args.out_csv:
        with open(args.out_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow({k: r.get(k, "") for k in CSV_FIELDS})
        print(f"# wrote {len(rows)} rows -> {args.out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
