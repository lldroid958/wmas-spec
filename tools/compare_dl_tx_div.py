#!/usr/bin/env python3
"""Area-2 DL transmit-diversity comparison on the exact WMAS DL OFDM grid.

Compares, at EQUAL TOTAL TX EIRP (IMDA +19.15 dBm EIRP / +17 dBm ERP total kept
constant; every 2-TX mode radiates -3 dB per antenna):

  siso        1 TX x 1 RX                         (baseline)
  switched_d1 1 TX x 2 RX, best-antenna / frame   (current D=1 beltpack)
  cdd_2x1     2 TX (P/2 each) x 1 RX, cyclic delay delta samples
  cdd_2x2     2 TX (P/2 each) x 2 RX, per-SC MRC
  sfbc_2x1    2 TX (P/2 each) x 1 RX, Alamouti on (sc0,sc1),(sc2,sc3) per cluster
  sfbc_2x2    2 TX (P/2 each) x 2 RX, per-RX Alamouti + coherent sum

Grid is taken live from reference/wmas_ref/phy_alloc.py (dl_partition for all 8
DL data symbols, incl. the +2-bin pilot stagger; dl_assign_10pair/dl_assign_8pair
verify the cluster->pair rotation is a bijection each symbol, which justifies
pooling metrics uniformly over all 40 clusters).

Metrics: post-combining per-SC SINR percentiles, outage at threshold, required
Es/N0 for 1% outage, exact uncoded Gray-16-QAM BER/SER (analytic AWGN formula
conditioned on per-SC SINR -- zero FEC confounding), empirical high-SNR log-BER
diversity slope (d_eff proxy) plus a robust outage-slope order (d_out), SFBC
non-orthogonality penalty vs tau_rms, and the CDD CP-margin check
tau_max + delta <= cp_samples.

stdlib + numpy only.  All modelling assumptions are tagged `# ASSUMPTION:`.
Run `python tools/compare_dl_tx_div.py --quick` for a <10 s smoke test.
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
import time
from pathlib import Path

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[1]
_REFERENCE_DIR = _REPO_ROOT / "reference"
if str(_REFERENCE_DIR) not in sys.path:
    sys.path.insert(0, str(_REFERENCE_DIR))

from wmas_ref.phy_alloc import (  # noqa: E402
    dl_partition,
    dl_assign_10pair,
    dl_assign_8pair,
)

# ---------------------------------------------------------------------------
# Parameter intake.
# ASSUMPTION: params/*.yaml rows are flat `key: {value: X, unit: ..., spec: ...}`
# scalars, so a regex reader replaces a PyYAML dependency (stdlib+numpy only).
# Fallbacks mirror the repo at task time; a stderr warning is emitted whenever a
# file/key is missing so results are never silently based on stale numbers.
_NUM_FALLBACK = {
    "f_s": 9600000.0, "fft_n": 256.0, "scs": 37500.0, "cp_samples": 20.0,
    "active_sc_dl": 184.0, "pilots_dl": 14.0, "control_sc": 10.0,
    "data_sc_dl": 160.0, "cluster_size_dl": 4.0, "clusters_dl": 40.0,
    "n_sym_dl_data": 8.0,
}
_LB_FALLBACK = {
    "dl_req_esn0_deff5_db": 27.4, "dl_req_esn0_deff6_db": 24.1,
    "dl_rx_div_gain_db": 1.5, "ul_rx_div_gain_db": 4.5,
    "dl_est_tau_rms_max_ns": 200.0, "dl_snr_nominal_db": 42.4,
    "dl_sinr_dft_ceiling_db": 33.3,
}


def _yaml_value(path: Path, key: str, default: float) -> float:
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        print(f"[warn] {path} not found; fallback {key}={default}", file=sys.stderr)
        return float(default)
    m = re.search(rf"^{re.escape(key)}:\s*\{{\s*value:\s*([^,}}]+)", text, re.M)
    if m is None:
        m = re.search(rf"^{re.escape(key)}:\s*([^#\n]+)", text, re.M)
    if m is None:
        print(f"[warn] key {key} missing in {path}; fallback {default}", file=sys.stderr)
        return float(default)
    return float(m.group(1).strip().strip('"'))


def load_params() -> dict:
    num_path = _REPO_ROOT / "params" / "phy_numerology.yaml"
    lb_path = _REPO_ROOT / "params" / "link_budget.yaml"
    p = {k: _yaml_value(num_path, k, v) for k, v in _NUM_FALLBACK.items()}
    p.update({k: _yaml_value(lb_path, k, v) for k, v in _LB_FALLBACK.items()})
    p["ts_ns"] = 1.0e9 / p["f_s"]
    return p


# ---------------------------------------------------------------------------
# Exact grid (reuses the repo allocator; fails loudly on any mismatch).
def build_grid(p: dict) -> tuple[np.ndarray, float]:
    """Return (sym_bins[n_sym,160] cluster-major FFT bins, straddle fraction).

    NOTE: WMAS clusters are 4 *consecutive data bins*; pilots/control puncture
    the band, so some Alamouti pairs straddle a puncture (bin gap 2..3) or the
    DC gap.  Pairing is still exact (160 = 40x4, 2 pairs/cluster, no orphans);
    the true bin indices are used everywhere, so the extra frequency offset of
    straddling pairs is modelled, not approximated away.
    """
    n_sym = int(p["n_sym_dl_data"])
    sym_bins = []
    for s in range(n_sym):
        pilots, ctrl, clusters = dl_partition(s)
        if (len(pilots) != int(p["pilots_dl"]) or len(ctrl) != int(p["control_sc"])
                or len(clusters) != int(p["clusters_dl"])):
            raise RuntimeError("phy_alloc/numerology mismatch (pilot/ctrl/cluster count)")
        if any(len(c) != int(p["cluster_size_dl"]) for c in clusters):
            raise RuntimeError("cluster_size_dl mismatch")
        # Reuse the repo pair-rotation allocators: each must cover all 40
        # clusters exactly once per symbol (bijection => uniform pooling is fair).
        for fn in (dl_assign_10pair, dl_assign_8pair):
            amap = fn(s)
            flat = sorted(j for js in amap.values() for j in js)
            if flat != list(range(int(p["clusters_dl"]))):
                raise RuntimeError(f"{fn.__name__} rotation is not a bijection at s={s}")
        flat_bins = [b for c in clusters for b in c]
        if len(set(flat_bins)) != int(p["data_sc_dl"]):
            raise RuntimeError("data SC count/uniqueness mismatch")
        sym_bins.append(flat_bins)
    arr = np.asarray(sym_bins, dtype=np.int64)
    gaps = np.diff(arr.reshape(n_sym, -1, 2, 2), axis=-1)[..., 0]
    return arr, float(np.mean(gaps != 1))


# ---------------------------------------------------------------------------
# Channel model.
# ASSUMPTION: sample-spaced exponential PDP p_k ~ exp(-k*Ts/tau_rms), truncated
# at 6*tau_rms (-26 dB tail); tau_rms=0 => single tap (flat).  Achieved discrete
# RMS is reported (differs slightly from the nominal continuous RMS).
def exp_pdp(tau_rms_ns: float, ts_ns: float, trunc: float = 6.0) -> np.ndarray:
    tau_samp = tau_rms_ns / ts_ns
    if tau_samp <= 0.0:
        return np.ones(1)
    k = np.arange(int(math.floor(trunc * tau_samp)) + 1, dtype=np.float64)
    w = np.exp(-k / tau_samp)
    return w / w.sum()


def pdp_rms_ns(pdp: np.ndarray, ts_ns: float) -> float:
    k = np.arange(len(pdp), dtype=np.float64)
    m1 = float(np.dot(pdp, k))
    m2 = float(np.dot(pdp, k * k))
    return math.sqrt(max(m2 - m1 * m1, 0.0)) * ts_ns


def cdd_cp_ok(pdp: np.ndarray, delay_samples: int, cp_samples: int) -> bool:
    """CP-margin design rule: tau_max + delta <= CP.

    # ASSUMPTION: pure cyclic delay is circular by construction and cannot
    # itself create ISI; the rule checked here is the standard linear-
    # convolution / channel-estimator-window design rule so that the composite
    # impulse response (multipath + CDD delay) fits inside the CP.
    """
    return (len(pdp) - 1) + int(delay_samples) <= int(cp_samples)


# ASSUMPTION: block fading, constant over the 8-symbol DL burst (0.23 ms <<
# coherence time ~0.4/fD ~ 180 ms at 1 m/s, 650 MHz).  TX antennas uncorrelated
# (base-station spacing).  RX correlation: Kronecker per-tap complex-field
# correlation rho_rx (h1 = rho*h0 + sqrt(1-rho^2)*w); power correlation is
# rho_rx^2.  Each TX-RX branch is unit-mean-power (PDP normalised), so Es/N0 is
# total-TX-energy per data SC over N0 and E[SNR_branch] = Es/N0 in every mode.
def draw_taps(rng, frames: int, pdp: np.ndarray, n_tx: int, n_rx: int,
              rho_rx: float) -> np.ndarray:
    L = len(pdp)
    amp = np.sqrt(0.5 * pdp)
    h = (rng.standard_normal((frames, n_tx, n_rx, L))
         + 1j * rng.standard_normal((frames, n_tx, n_rx, L))) * amp
    if n_rx == 2 and rho_rx > 0.0:
        w = (rng.standard_normal((frames, n_tx, L))
             + 1j * rng.standard_normal((frames, n_tx, L))) * amp
        h[:, :, 1, :] = rho_rx * h[:, :, 0, :] + math.sqrt(1.0 - rho_rx ** 2) * w
    return h


def freq_response(h: np.ndarray, bins: np.ndarray, fft_n: int) -> np.ndarray:
    """h (...,L) taps -> H (...,F) at the given signed FFT bins."""
    k = np.arange(h.shape[-1])
    E = np.exp(-2j * np.pi * np.outer(bins, k) / fft_n)
    return h @ E.T


# Equal-total-power TX amplitude scales (sum of squares == 1 for every mode).
_INV_SQRT2 = 1.0 / math.sqrt(2.0)
TX_SCALES = {
    "siso": (1.0,),
    "switched_d1": (1.0,),
    "cdd": (_INV_SQRT2, _INV_SQRT2),
    "sfbc": (_INV_SQRT2, _INV_SQRT2),
}


def tx_total_power(mode: str) -> float:
    return float(sum(a * a for a in TX_SCALES[mode]))


# ---------------------------------------------------------------------------
# Per-mode per-SC combining.  Every mode returns per-SC (D, I, W) such that
#   SINR(gamma) = gamma * D / (gamma * I + W),  gamma = Es/N0 (total TX).
# Non-SFBC modes have I=0, W=1 (D is the post-combining channel gain).
def combine_siso(H: np.ndarray):
    return np.abs(H[:, 0, 0, :]) ** 2, None, None, None


def combine_cdd(H: np.ndarray, bins: np.ndarray, delay: int, fft_n: int, rx: int):
    ph = np.exp(-2j * np.pi * bins * delay / fft_n)
    g = (H[:, 0, :rx, :] + H[:, 1, :rx, :] * ph) * _INV_SQRT2
    return np.sum(np.abs(g) ** 2, axis=1), None, None, None


# ASSUMPTION: ideal per-SC CSI at the receiver, but the Alamouti combiner uses
# the pair-average channel h_bar=(H[sc0]+H[sc1])/2 per TX (models one interpolated
# estimate per pair).  Frequency selectivity within the pair then breaks
# orthogonality; residual cross-talk is treated as Gaussian noise for the BER
# mapping (exact for flat pairs; mildly pessimistic for 16-QAM interferers).
def combine_sfbc(H: np.ndarray, rx: int):
    fr = H.shape[0]
    Hp = H.reshape(fr, 2, H.shape[2], -1, 2)   # (fr, tx, rx, pair, 2)
    a0, a1 = Hp[:, 0, :rx, :, 0], Hp[:, 0, :rx, :, 1]
    b0, b1 = Hp[:, 1, :rx, :, 0], Hp[:, 1, :rx, :, 1]
    ha, hb = 0.5 * (a0 + a1), 0.5 * (b0 + b1)
    # TX0 sends (s0, s1); TX1 sends (-s1*, s0*) on (sc0, sc1), each at P/2.
    c0 = (np.conj(ha) * a0 + hb * np.conj(b1)) * _INV_SQRT2   # desired s0
    i0 = (hb * np.conj(a1) - np.conj(ha) * b0) * _INV_SQRT2   # leak from s1*
    c1 = (np.conj(ha) * a1 + hb * np.conj(b0)) * _INV_SQRT2   # desired s1
    i1 = (np.conj(ha) * b1 - hb * np.conj(a0)) * _INV_SQRT2   # leak from s0*
    w = np.abs(ha) ** 2 + np.abs(hb) ** 2                     # noise weight
    # Per-RX Alamouti outputs add coherently (desired AND leakage AND noise).
    D0 = np.abs(c0.sum(axis=1)) ** 2
    D1 = np.abs(c1.sum(axis=1)) ** 2
    I0 = np.abs(i0.sum(axis=1)) ** 2
    I1 = np.abs(i1.sum(axis=1)) ** 2
    W = w.sum(axis=1)
    D = np.stack((D0, D1), axis=-1).reshape(fr, -1)
    I = np.stack((I0, I1), axis=-1).reshape(fr, -1)
    Wf = np.repeat(W, 2, axis=1)
    # Ideal-flat reference gain with the same mean pair energy (for penalty dB).
    gf = 0.25 * (np.abs(a0) ** 2 + np.abs(a1) ** 2
                 + np.abs(b0) ** 2 + np.abs(b1) ** 2).sum(axis=1)
    return D, I, Wf, np.repeat(gf, 2, axis=1)


def eval_mode(mode: str, rx: int, Hs: list, sym_bins: np.ndarray,
              fft_n: int, delay: int = 0):
    """Return per-SC arrays (D, I, W, Gflat) shaped (frames, n_sym, 160).

    Hs[s] is the cached (frames, 2, 2, 160) frequency response of symbol s.
    """
    fr, n_sym, F = Hs[0].shape[0], len(Hs), sym_bins.shape[1]
    D = np.empty((fr, n_sym, F))
    I = np.zeros((fr, n_sym, F)) if mode == "sfbc" else None
    W = np.ones((fr, n_sym, F)) if mode == "sfbc" else None
    Gf = np.zeros((fr, n_sym, F)) if mode == "sfbc" else None
    if mode == "switched_d1":
        # ASSUMPTION: selection is wideband per frame (mean |H|^2 over all data
        # SCs of the 8-symbol burst), matching slow RF-switch beltpack diversity.
        en = np.zeros((fr, 2))
        for s in range(n_sym):
            en += (np.abs(Hs[s][:, 0]) ** 2).sum(axis=2)
        sel = en.argmax(axis=1)
        for s in range(n_sym):
            e = np.abs(Hs[s][:, 0]) ** 2
            D[:, s, :] = np.take_along_axis(e, sel[:, None, None], axis=1)[:, 0, :]
        return D, None, None, None
    for s in range(n_sym):
        if mode == "siso":
            d, i, w, gf = combine_siso(Hs[s])
        elif mode == "cdd":
            d, i, w, gf = combine_cdd(Hs[s], sym_bins[s], delay, fft_n, rx)
        elif mode == "sfbc":
            d, i, w, gf = combine_sfbc(Hs[s], rx)
        else:
            raise ValueError(mode)
        D[:, s, :] = d
        if mode == "sfbc":
            I[:, s, :], W[:, s, :], Gf[:, s, :] = i, w, gf
    return D, I, W, Gf


def sfbc_selectivity_metric(frames: int, seed: int, tau_rms_ns: float,
                            rho_rx: float, p: dict) -> float:
    """Mean |H[sc1]-H[sc0]|^2 over Alamouti pairs (both TX, both RX), symbol 0.

    Deterministic frequency-selectivity indicator used by the monotonicity test.
    """
    pdp = exp_pdp(tau_rms_ns, p["ts_ns"])
    rng = np.random.default_rng(seed)
    h = draw_taps(rng, frames, pdp, 2, 2, rho_rx)
    bins, _ = build_grid(p)
    H = freq_response(h, bins[0], int(p["fft_n"]))
    Hp = H.reshape(frames, 2, 2, -1, 2)
    da = np.abs(Hp[:, 0, :, :, 1] - Hp[:, 0, :, :, 0]) ** 2
    db = np.abs(Hp[:, 1, :, :, 1] - Hp[:, 1, :, :, 0]) ** 2
    return float(np.mean(da + db))


# ---------------------------------------------------------------------------
# Exact uncoded Gray-coded 16-QAM error rates in AWGN (unit mean symbol energy).
# Pb(g) = 3/8 erfc(sqrt(g/10)) + 1/4 erfc(3 sqrt(g/10)) - 1/8 erfc(5 sqrt(g/10))
# Ps(g) = 3q - 9/4 q^2,  q = 1/2 erfc(sqrt(g/10)).
# erfc: Numerical Recipes Chebyshev fit, first 20 coefficients (verified vs
# math.erfc: max fractional error < 1e-12 on [0,26]; unit-tested at rtol 1e-10).
# NOTE: for x=sqrt(g/10) >= 2 the 2nd/3rd BER terms are < 1e-14 relative and are
# skipped; for x >= 26 erfc underflows and the error rate is set to 0.
_ERFC_COF = (
    -1.3026537197817094, 6.4196979235649026e-1,
    1.9476473204185836e-2, -9.561514786808631e-3, -9.46595344482036e-4,
    3.66839497852761e-4, 4.2523324806907e-5, -2.0278578112534e-5,
    -1.624290004647e-6, 1.303655835580e-6, 1.5626441722e-8, -8.5238095915e-8,
    6.529054439e-9, 5.059343495e-9, -9.91364156e-10, -2.27365122e-10,
    9.6467911e-11, 2.394038e-12, -6.886027e-12, 8.94487e-13,
)


def erfc_pos(x: np.ndarray) -> np.ndarray:
    """Vectorised erfc for x >= 0 (fractional error < 1e-12 vs math.erfc)."""
    z = np.abs(x)
    t = 2.0 / (2.0 + z)
    ty = 4.0 * t - 2.0
    d = np.zeros_like(z)
    dd = np.zeros_like(z)
    for c in _ERFC_COF[:0:-1]:
        d, dd = ty * d - dd + c, d
    return t * np.exp(-z * z + 0.5 * (_ERFC_COF[0] + ty * d) - dd)


def _err16(g: np.ndarray):
    """Fused exact (BER, SER) for Gray-16-QAM at linear Es/N0 array g."""
    x = np.sqrt(np.maximum(g, 0.0) * 0.1)
    b = np.zeros_like(x)
    s = np.zeros_like(x)
    m = x < 26.0
    xm = x[m]
    e = erfc_pos(xm)
    bb = 0.375 * e
    m2 = xm < 2.0
    if np.any(m2):
        x2 = xm[m2]
        bb[m2] += 0.25 * erfc_pos(3.0 * x2) - 0.125 * erfc_pos(5.0 * x2)
    b[m] = np.maximum(bb, 0.0)
    q = 0.5 * e
    s[m] = np.clip(3.0 * q - 2.25 * q * q, 0.0, 1.0)
    return b, s


def ber16(g: np.ndarray) -> np.ndarray:
    return _err16(g)[0]


def ser16(g: np.ndarray) -> np.ndarray:
    return _err16(g)[1]


# ---------------------------------------------------------------------------
# Metrics.  Outage is exact via a per-SC critical Es/N0:
#   SINR(g) < thr  <=>  g < g_crit = thr*W/(D - thr*I)   (D > thr*I, else inf).
# So outage(g) is the empirical CDF of g_crit, and the Es/N0 needed for 1%
# outage is the 99th percentile of g_crit (no bisection, no binning).
def _collapse(D, I, W, Gf):
    """Exact compression: on a flat channel every SC of a frame is identical,
    so metrics can be computed on one column (uniform repetition preserves
    means and percentiles exactly)."""
    fr = D.shape[0]
    Df = D.reshape(fr, -1)
    if not np.all(Df == Df[:, :1]):
        return D, I, W, Gf
    if I is not None and not np.all(I.reshape(fr, -1) == 0.0):
        return D, I, W, Gf
    out = [Df[:, :1]]
    for A in (I, W, Gf):
        out.append(None if A is None else A.reshape(fr, -1)[:, :1])
    return tuple(out)


def summarize(D, I, W, Gf, snr_db: np.ndarray, thr_db: float, ref_db: float,
              is_sfbc: bool):
    D, I, W, Gf = _collapse(D, I, W, Gf)
    thr = 10.0 ** (thr_db / 10.0)
    ref = 10.0 ** (ref_db / 10.0)
    if I is None:
        sinr_ref = ref * D
        gcrit = np.where(D > 0.0, thr / np.maximum(D, 1e-300), np.inf)
    else:
        sinr_ref = ref * D / (ref * I + W)
        den = D - thr * I
        gcrit = np.where(den > 0.0, thr * W / np.maximum(den, 1e-300), np.inf)
    p10, p50, p90 = (10.0 * math.log10(max(v, 1e-300))
                     for v in np.percentile(sinr_ref, [10, 50, 90]))
    outage_ref = float(np.mean(gcrit > ref))
    # outage(g) = P(g_crit > g)  =>  Es/N0 for 1% outage is the 99th percentile.
    req1_lin = float(np.percentile(gcrit, 99))
    req1_db = 10.0 * math.log10(req1_lin) if np.isfinite(req1_lin) else float("inf")
    bers, sers, outs = [], [], []
    for sdb in snr_db:
        g = 10.0 ** (float(sdb) / 10.0)
        sinr = g * D if I is None else g * D / (g * I + W)
        b, s = _err16(sinr)
        bers.append(float(np.mean(b)))
        sers.append(float(np.mean(s)))
        outs.append(float(np.mean(gcrit > g)))
    # d_eff proxy: -d log10(BER) / d log10(Es/N0) over the high-SNR window.
    # NOTE: below BER ~ 1e-6 the mean is dominated by rare deep fades that a
    # finite frame count under-samples (esp. flat channels), so the BER slope
    # is a finite-SNR proxy only; d_out (outage slope) is the robust order.
    b = np.asarray(bers)
    win = (b >= 1e-7) & (b <= 1e-2)
    if win.sum() < 2:
        win = (b >= 1e-10) & (b <= 5e-2)
    if win.sum() >= 2:
        x = snr_db[win] / 10.0
        y = np.log10(b[win])
        d_eff = float(-np.polyfit(x, y, 1)[0])
    else:
        d_eff = float("nan")
    # Robust diversity order from the outage slope: outage(g) ~ g^-d.
    o = np.asarray(outs)
    wo = (o >= 5e-4) & (o <= 0.2)
    if wo.sum() >= 2:
        d_out = float(-np.polyfit(snr_db[wo] / 10.0, np.log10(o[wo]), 1)[0])
    else:
        d_out = float("nan")
    pen_db = leak_dbc = float("nan")
    if is_sfbc:
        # Total mismatch penalty vs an ideal flat pair of equal mean energy,
        # at the reference Es/N0 (includes desired-gain loss + leakage).
        pen = 10.0 * np.log10(np.maximum(ref * Gf, 1e-300)
                              / np.maximum(sinr_ref, 1e-300))
        pen_db = float(np.mean(pen))
        leak_dbc = 10.0 * math.log10(max(float(np.mean(I)), 1e-300)
                                     / max(float(np.mean(D)), 1e-300))
    return {
        "p10_db": p10, "p50_db": p50, "p90_db": p90,
        "outage_ref": outage_ref, "req1_db": req1_db,
        "ber": b, "ser": np.asarray(sers), "outage": np.asarray(outs),
        "d_eff": d_eff, "d_out": d_out, "pen_db": pen_db, "leak_dbc": leak_dbc,
    }


# ---------------------------------------------------------------------------
def _mode_list(mode: str, rx_ant: int) -> list[tuple[str, int]]:
    if mode == "all":
        return [("siso", 1), ("switched_d1", 2), ("cdd", 1), ("cdd", 2),
                ("sfbc", 1), ("sfbc", 2)]
    if mode == "siso":
        return [("siso", 1)]
    if mode == "switched_d1":
        return [("switched_d1", 2)]
    return [(mode, rx_ant)]


def _label(mode: str, rx: int) -> str:
    return mode if mode in ("siso", "switched_d1") else f"{mode}_2x{rx}"


def run_comparison(args, p: dict, out) -> list[dict]:
    sym_bins, straddle = build_grid(p)
    fft_n, cp = int(p["fft_n"]), int(p["cp_samples"])
    snr_db = np.arange(args.snr_min, args.snr_max + 0.5 * args.snr_step,
                       args.snr_step)
    modes = _mode_list(args.mode, args.rx_ant)
    # SFBC pilot-overhead accounting (FDM doubling of the 14 DL pilots).
    # ASSUMPTION: the 160-SC data grid is held fixed for the PHY comparison;
    # 2x orthogonal FDM pilots (28) would leave 184-28-10 = 146 data SC (not a
    # multiple of 4!), so the overhead is reported as a rate/Eb-N0 penalty
    # instead of silently re-gridding.  CDM (Walsh over 2 symbols) keeps 14
    # pilots at 0% rate cost but needs the channel static over 2 symbols.
    sfbc_data_sc = int(p["active_sc_dl"]) - 2 * int(p["pilots_dl"]) - int(p["control_sc"])
    oh_db = 10.0 * math.log10(p["data_sc_dl"] / sfbc_data_sc)

    print("WMAS DL TX-diversity comparison (Area 2, M3-RF-1 support)", file=out)
    print(f"grid: fft_n={fft_n} cp={cp} scs={p['scs']/1e3:.1f} kHz "
          f"active={int(p['active_sc_dl'])} pilots={int(p['pilots_dl'])} "
          f"ctrl={int(p['control_sc'])} data={int(p['data_sc_dl'])} "
          f"= {int(p['clusters_dl'])} x {int(p['cluster_size_dl'])} SC, "
          f"{int(p['n_sym_dl_data'])} symbols (+2-bin stagger)", file=out)
    print(f"Alamouti pairs straddling pilot/ctrl/DC punctures (bin gap>1): "
          f"{100*straddle:.2f}%  (pairing still exact, true bins used)", file=out)
    print(f"equal total EIRP: +19.15 dBm EIRP / +17 dBm ERP; 2-TX modes at "
          f"-3 dB/antenna; rho_rx={args.rho_rx:.2f} (field corr; power corr "
          f"rho^2={args.rho_rx**2:.2f})", file=out)
    print(f"outage threshold={args.outage_thresh_db:.1f} dB (uncoded 16-QAM "
          f"reference), SNR percentiles at Es/N0={args.ref_snr_db:.1f} dB; "
          f"coded reqs from link_budget.yaml: d_eff5={p['dl_req_esn0_deff5_db']:.1f} "
          f"dB, d_eff6={p['dl_req_esn0_deff6_db']:.1f} dB (context only)", file=out)
    print(f"SFBC 2x-pilot FDM overhead: {int(p['data_sc_dl'])}->{sfbc_data_sc} data SC "
          f"(-{100*(1-sfbc_data_sc/p['data_sc_dl']):.2f}% rate = +{oh_db:.2f} dB Eb/N0); "
          f"CDM alternative: 0 dB (needs 2-symbol static channel)", file=out)
    print(f"frames={args.frames} seed={args.seed} "
          f"Es/N0 grid={snr_db[0]:g}..{snr_db[-1]:g} dB step {args.snr_step:g}",
          file=out)

    rows = []
    for tau in args.taus:
        pdp = exp_pdp(tau, p["ts_ns"])
        rms = pdp_rms_ns(pdp, p["ts_ns"])
        print(f"\nchannel tau_rms={tau:g} ns (achieved discrete RMS {rms:.1f} ns), "
              f"taps={len(pdp)}, tau_max={len(pdp)-1} samples", file=out)
        hdr = (f"{'mode':<12}{'dly':>4}{'p10dB':>8}{'p50dB':>8}{'p90dB':>8}"
               f"{'Pout%':>8}{'req1%dB':>9}{'BER@ref':>10}{'d_eff':>7}{'d_out':>7}"
               f"{'pen dB':>8}{'leak dBc':>9}{'CPok':>6}")
        print(hdr, file=out)
        print("-" * len(hdr), file=out)
        # Common random channels per tau across modes (paired comparison);
        # frequency response cached once per symbol and shared by all modes.
        rng = np.random.default_rng(args.seed)
        h = draw_taps(rng, args.frames, pdp, 2, 2, args.rho_rx)
        Hs = [freq_response(h, sym_bins[s], fft_n)
              for s in range(int(p["n_sym_dl_data"]))]
        del h
        for mode, rx in modes:
            for delay in (args.delays if mode == "cdd" else [0]):
                D, I, W, Gf = eval_mode(mode, rx, Hs, sym_bins, fft_n, delay)
                m = summarize(D, I, W, Gf, snr_db, args.outage_thresh_db,
                              args.ref_snr_db, mode == "sfbc")
                cp_ok = cdd_cp_ok(pdp, delay, cp) if mode == "cdd" else True
                lab = _label(mode, rx)
                idx_ref = int(np.argmin(np.abs(snr_db - args.ref_snr_db)))
                print(f"{lab:<12}{delay if mode=='cdd' else '-':>4}"
                      f"{m['p10_db']:>8.2f}{m['p50_db']:>8.2f}{m['p90_db']:>8.2f}"
                      f"{100*m['outage_ref']:>8.3f}{m['req1_db']:>9.2f}"
                      f"{m['ber'][idx_ref]:>10.2e}{m['d_eff']:>7.2f}{m['d_out']:>7.2f}"
                      f"{m['pen_db']:>8.3f}{m['leak_dbc']:>9.2f}"
                      f"{('yes' if cp_ok else 'NO'):>6}", file=out)
                for k, sdb in enumerate(snr_db):
                    rows.append({
                        "mode": lab, "tau_rms_ns": tau, "cdd_delay": delay,
                        "rx_ant": rx, "rho_rx": args.rho_rx, "frames": args.frames,
                        "seed": args.seed, "snr_db": float(sdb),
                        "ber": float(m["ber"][k]), "ser": float(m["ser"][k]),
                        "outage": float(m["outage"][k]),
                        "p10_db": m["p10_db"], "p50_db": m["p50_db"],
                        "p90_db": m["p90_db"], "req1_db": m["req1_db"],
                        "d_eff": m["d_eff"], "d_out": m["d_out"],
                        "sfbc_pen_db": m["pen_db"], "sfbc_leak_dbc": m["leak_dbc"],
                        "pilot_oh_db": oh_db if mode == "sfbc" else 0.0,
                        "cp_ok": int(cp_ok),
                    })
        del Hs
        if any(mode == "cdd" for mode, _ in modes):
            print(f"CDD CP-margin (tau_max + delta <= cp_samples = {cp}):",
                  file=out)
            for delay in args.delays:
                need = (len(pdp) - 1) + delay
                print(f"  delta={delay:>2} samples ({delay*p['ts_ns']:.0f} ns): "
                      f"tau_max+delta={need:>2} -> "
                      f"{'OK' if need <= cp else 'VIOLATION'} "
                      f"(margin {cp-need} samples)", file=out)

    # BER vs Es/N0 matrix (uncoded, exact conditional AWGN formula).
    print("\nUncoded 16-QAM BER vs total-TX Es/N0 (dB):", file=out)
    print("mode@tau/dly".ljust(20) + "".join(f"{s:>10.1f}" for s in snr_db),
          file=out)
    seen = []
    for r in rows:
        key = (r["mode"], r["tau_rms_ns"], r["cdd_delay"])
        if key not in seen:
            seen.append(key)
    for key in seen:
        rr = [r for r in rows
              if (r["mode"], r["tau_rms_ns"], r["cdd_delay"]) == key]
        lab = f"{key[0]}@{key[1]:g}" + (f"/{key[2]}" if key[0].startswith("cdd") else "")
        print(lab.ljust(20) + "".join(f"{r['ber']:>10.1e}" for r in rr), file=out)
    print("\nNOTE: d_eff is a finite-SNR log-BER slope proxy (uncoded, no FEC; "
          "under-samples rare deep fades below BER~1e-6); d_out is the robust "
          "outage-slope diversity order.  CDD gains require FEC/interleaving "
          "across SCs and do not appear in per-SC uncoded BER.  SFBC penalty is "
          "vs an ideal flat pair at the reference Es/N0.  Numbers are simulation "
          "outputs, not spec claims.", file=out)
    return rows


def _parse_int_list(s: str) -> list[int]:
    return [int(x) for x in s.split(",") if x.strip() != ""]


def _parse_float_list(s: str) -> list[float]:
    return [float(x) for x in s.split(",") if x.strip() != ""]


def main(argv=None) -> int:
    argv = list(sys.argv[1:]) if argv is None else list(argv)
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["siso", "switched_d1", "cdd", "sfbc", "all"],
                    default="all")
    ap.add_argument("--rx-ant", type=int, choices=[1, 2], default=2,
                    help="RX antennas for cdd/sfbc (ignored by siso/switched/all)")
    ap.add_argument("--tau-rms-ns", type=float, default=100.0)
    ap.add_argument("--tau-sweep", type=str, default=None,
                    help="comma list, e.g. 0,50,100,200 (overrides --tau-rms-ns)")
    ap.add_argument("--cdd-delay-samples", type=str, default="2",
                    help="int or comma list, e.g. 1,2,4")
    ap.add_argument("--rho-rx", type=float, default=0.3,
                    help="RX complex-field correlation 0..1 (power corr = rho^2)")
    ap.add_argument("--snr-min", type=float, default=0.0)
    ap.add_argument("--snr-max", type=float, default=30.0)
    ap.add_argument("--snr-step", type=float, default=2.5)
    ap.add_argument("--frames", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=12345)
    ap.add_argument("--out-csv", type=str, default=None)
    ap.add_argument("--outage-thresh-db", type=float, default=10.0,
                    help="per-SC post-SINR outage threshold (uncoded reference)")
    ap.add_argument("--ref-snr-db", type=float, default=20.0,
                    help="Es/N0 at which SNR percentiles / penalty are reported")
    ap.add_argument("--quick", action="store_true",
                    help="<10 s smoke preset (240 frames, 0..24 dB step 8)")
    args = ap.parse_args(argv)
    if not (0.0 <= args.rho_rx <= 1.0):
        ap.error("--rho-rx must be in [0,1]")
    if args.snr_step <= 0 or args.snr_max < args.snr_min or args.frames < 1:
        ap.error("invalid SNR grid / frames")
    if args.quick:
        args.frames = min(args.frames, 240)
        if not any(a.startswith("--snr-") for a in argv):
            args.snr_min, args.snr_max, args.snr_step = 0.0, 24.0, 8.0
    args.taus = (_parse_float_list(args.tau_sweep) if args.tau_sweep
                 else [args.tau_rms_ns])
    args.delays = _parse_int_list(args.cdd_delay_samples)
    if any(d < 0 for d in args.delays):
        ap.error("--cdd-delay-samples must be >= 0")
    p = load_params()
    t0 = time.perf_counter()
    rows = run_comparison(args, p, sys.stdout)
    if args.out_csv:
        with open(args.out_csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"[csv] {len(rows)} rows -> {args.out_csv}", file=sys.stderr)
    print(f"[time] {time.perf_counter()-t0:.2f} s", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
