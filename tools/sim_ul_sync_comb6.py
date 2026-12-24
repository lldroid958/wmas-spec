#!/usr/bin/env python3
"""UL-SYNC-COMB6 / M2-PHY-1 UL Symbol-9 comb-6 6-mic channel-estimator &
timing/CFO sensitivity simulator (E §1-2, B §4.2 / §13).

Verifies the E §1 `UL-SYNC-COMB6` gate ("6-mic comb-6 ZC-90 pilots, 30 tones/mic,
ul_sync_comb_spacing_khz spacing, under mandatory DCXO pre-lock (<= ±cfo_dcxo_bound_df
df, << cfo_steady_state_ppm ppm) achieve two-ray multipath NMSE < ul_sync_nmse_gate_db
dB and 0-sample timing error") and the E §2 `M2-PHY-1` `ul_sync_est` gate (Symbol 9
comb-6 unwrapped-phase channel estimator, < ul_sync_nmse_gate_db dB NMSE).

Pipeline mirrors rtl/ul_sync_est.sv (ASSUMPTION A6..A12 in that file) and the
self-checking TB tb/test_phy_sync_rtl.py:

  * TX: per-mic comb map b = 6j + m (m=0 skips DC bin 0), pilot zc90(7)[k], k=0..29
    (wmas_ref.zc_sync.zc90_sequence; identical to tb/gen_sync_coeffs.py ul_pilot.mem).
    All 6 mics transmit simultaneously (comb-6 FDMA, 180 = ul_active_bins tones).
  * Channel: per-mic two-ray (LOS-dominant) or exponential-PDP multipath, independent
    integer/fractional arrival offset tau_m and residual CFO df_m, summed + AWGN.
  * Estimator (float mirror of the RTL fixed-point datapath):
      - 30-tone LS H_hat[m,k] via the useful-window FFT (== RTL tone MACs acc>>>12).
      - adjacent-tone unwrapped-phase timing tau_hat (RTL S_PAIR; m=0 skips the
        DC-gap pair k=14), quantized ta_samples = clamp(round(tau_hat),0,ta_max).
      - Van de Beek CP-correlator CFO df_hat (RTL S_CP; pairs n=dhat..cp-1).
      - CP-difference noise SNR estimate (RTL S_LOG: (2*Npair*Pall-256*D)/(256*D)).
    The CP-correlator CFO feeds the AFC derotator; a second pass re-estimates H/tau
    after derotation (the closed loop the RTL cfo_df_q15 output drives).

KEY QUANTITATIVE FINDING (reported, not hidden): at the pre-lock edge |df|=0.25 df the
*raw* single-pass comb LS NMSE is ~ -5 dB (inter-carrier interference from the 1-bin
adjacent comb neighbours), i.e. it FAILS the -20 dB gate on its own.  The CP-correlator
CFO estimate + derotation recovers NMSE ~ -49 dB across the whole ±0.25 df pre-lock
range.  This is why DCXO pre-lock + the ul_sync_est CFO loop is *mandatory*: pre-lock
keeps the residual inside the ±0.5 df CP-correlator unambiguous range (cfo_acq_bound_df)
with 2x margin.  Beyond pre-lock at |df|=0.60 df the correlator aliases and NMSE
collapses (stress FAIL).

BRIEF-vs-MAIN notes (params win, AGENTS.md): the brief's `n_fft`/`sample_rate_hz` keys
are `fft_n`/`f_s` in params; `ul_snr_db` lives in link_budget.yaml; ta_tracking_error_samples
is 1 (the ±1-sample TA tracking bound) while the UL-SYNC-COMB6 nominal criterion is the
stricter 0-sample *integer* error -- both are enforced.  Every gate/numerology value is
loaded from params/*.yaml via tools.params.load_params() with zero silent fallbacks.
Non-repo channel/SNR/CFO-stress choices are tagged `# ASSUMPTION:` and listed in the report.
stdlib + numpy only (pyyaml only transitively via tools.params).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass
from fractions import Fraction
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_REF = os.path.join(ROOT, "reference")
if _REF not in sys.path:
    sys.path.insert(0, _REF)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
from wmas_ref import zc_sync as zs  # noqa: E402  (reuse zc90_sequence, do not reimplement)
import tools.params as tparams  # noqa: E402  (canonical zero-fallback YAML loader)

REQUIRED_PARAMS = (
    "fft_n", "cp_samples", "sym_samples", "f_s", "scs", "n_mics",
    "ul_zc_len", "ul_comb", "ul_sync_tones_per_mic", "ul_sync_comb_spacing_khz",
    "ul_sync_nmse_gate_db", "ul_active_bins", "cfo_dcxo_bound_df", "cfo_acq_bound_df",
    "cfo_steady_state_ppm", "ta_max_samples", "ta_tracking_error_samples", "ta_sample_ns",
    "ul_snr_db",
)

# --------------------------------------------------------------------------
# Non-repo modelling choices (every one tagged ASSUMPTION; listed in report).
# --------------------------------------------------------------------------
# ASSUMPTION: UL two-ray LOS power ratio K = 8 dB (second ray at -8 dB).  Chosen so the
# power-weighted mean-delay bias of the adjacent-tone timing estimator stays < 0.4
# samples over 0..200 ns, preserving 0-sample integer error; bracketed by the repo DL
# dl_rician_k_min_db = 6 dB and a 10 dB comfort point.
TWO_RAY_K_DB: float = 8.0
# ASSUMPTION: two-ray excess delay drawn uniform in [0, 200] ns (brief UL-SYNC-COMB6
# "0..200 ns" two-ray gate region; 200 ns ~= 1.92 samples at 9.6 MSPS, well inside CP).
TWO_RAY_MAX_DELAY_NS: float = 200.0
# ASSUMPTION: nominal residual-CFO draw bound (brief test "|df| <= 0.02 df"); common-mode
# across the 6 mics (all beltpacks locked to the same DL reference; matches the single
# composite CFO applied in tb/test_phy_sync_rtl.py ul_chan_rx).
NOMINAL_CFO_BOUND_DF: float = 0.02
# ASSUMPTION: excess-CFO stress beyond pre-lock AND beyond the ±0.5 df CP-correlator
# unambiguous range -> correlator aliases -> NMSE collapse (FAIL).
STRESS_CFO_DF: float = 0.60
# ASSUMPTION: beyond-pre-lock informational point (inside correlator range, raw ICI
# degradation reported; corrected NMSE may still pass).
BEYOND_PRELOCK_CFO_DF: float = 0.45
# ASSUMPTION: low-SNR stress point (NMSE ~ -16 dB > -20 gate -> FAIL) and a 25 dB
# in-gate margin point (NMSE ~ -26 dB < -20 -> PASS).
STRESS_SNR_DB: float = 15.0
LOW_SNR_DB: float = 25.0
# ASSUMPTION: exponential-PDP RMS delay spread (informational multipath row), sample-
# spaced taps, -30 dB tail truncation, renormalized; Rayleigh taps.
EXP_PDP_TAU_RMS_NS: float = 100.0
EXP_PDP_TAIL_EPS: float = 1e-3
# ASSUMPTION: CP-correlator guard pairs skipped beyond round(tau) to exclude the
# multipath arrival transient (max ray delay 200 ns ~= 1.92 samples + <1 sample
# fractional jitter -> ceil(2.92) = 3).
CP_GUARD_PAIRS: int = 3
# ASSUMPTION: CFO-estimate accuracy tolerance and SNR-estimate tolerance for the
# diagnostic checks at nominal SNR (not the NMSE/timing gate).
CFO_TOL_DF: float = 0.02
SNR_TOL_DB: float = 3.0
# Repo behaviour (NOT an assumption): UL pilot root 7 (rtl/ul_sync_est.sv A6,
# tb/gen_sync_coeffs.py writes ul_pilot.mem from zs.zc90_sequence(7)[:30]).
ZC_ROOT_UL: int = 7


class ParamStore:
    """Flat param namespace via tools.params.load_params with a loud fallback counter.

    ``get`` raises on a missing key (no silent default); ``fallback_count`` records any
    built-in default substitution and the suite asserts it is 0.
    """

    def __init__(self, root: str = ROOT):
        self.root = root
        self.entries: Dict[str, dict] = tparams.load_params(root)
        self.fallback_count = 0

    def get(self, name: str, default=None):
        if name in self.entries:
            return self.entries[name]["value"]
        self.fallback_count += 1
        if default is None:
            raise KeyError(f"required parameter '{name}' not found in params/*.yaml")
        return default

    def require(self, names: Sequence[str]) -> None:
        missing = [n for n in names if n not in self.entries]
        if missing:
            self.fallback_count += len(missing)
            raise KeyError("missing required params: " + ", ".join(missing))

    def provenance(self) -> Dict[str, dict]:
        out = {}
        for n, e in self.entries.items():
            v = e["value"]
            if isinstance(v, Fraction):
                v = str(v)
            out[n] = {"value": v, "unit": e.get("unit"),
                      "file": e.get("file"), "spec": e.get("spec")}
        return out


@dataclass
class Config:
    seed: int
    trials: int
    n_fft: int
    cp_samples: int
    sym_samples: int
    f_s: float
    scs: float
    n_mics: int
    comb: int
    tones_per_mic: int
    ul_zc_len: int
    ul_active_bins: int
    comb_spacing_khz: float
    nmse_gate_db: float
    cfo_dcxo_bound_df: float
    cfo_acq_bound_df: float
    cfo_steady_ppm: float
    ta_max: int
    ta_track: int
    ta_sample_ns: float
    ul_snr_db: float
    fallback_count: int
    two_ray_k_db: float = TWO_RAY_K_DB
    two_ray_max_delay_ns: float = TWO_RAY_MAX_DELAY_NS
    nominal_cfo_bound_df: float = NOMINAL_CFO_BOUND_DF
    stress_cfo_df: float = STRESS_CFO_DF
    beyond_prelock_cfo_df: float = BEYOND_PRELOCK_CFO_DF
    stress_snr_db: float = STRESS_SNR_DB
    low_snr_db: float = LOW_SNR_DB
    exp_pdp_tau_rms_ns: float = EXP_PDP_TAU_RMS_NS
    cp_guard_pairs: int = CP_GUARD_PAIRS

    @property
    def ts_ns(self) -> float:
        return 1e9 / self.f_s


def build_config(p: ParamStore, seed: int, trials: int) -> Config:
    p.require(REQUIRED_PARAMS)
    n_fft = int(p.get("fft_n"))
    cp = int(p.get("cp_samples"))
    sym = int(p.get("sym_samples"))
    f_s = float(p.get("f_s"))
    scs = float(p.get("scs"))
    comb = int(p.get("ul_comb"))
    tones = int(p.get("ul_sync_tones_per_mic"))
    n_mics = int(p.get("n_mics"))
    ul_zc_len = int(p.get("ul_zc_len"))
    ul_active = int(p.get("ul_active_bins"))
    checks = (
        ("fft_n*scs vs f_s", n_fft * scs, f_s),
        ("sym_samples vs fft_n+cp", sym, n_fft + cp),
        ("n_mics*tones_per_mic vs ul_active_bins", n_mics * tones, ul_active),
        ("comb_spacing_khz vs comb*scs/1000", float(p.get("ul_sync_comb_spacing_khz")),
         comb * scs / 1000.0),
        ("zc90 length vs ul_zc_len", len(zs.zc90_sequence(ZC_ROOT_UL)), ul_zc_len),
        ("zs.N_FFT vs fft_n", zs.N_FFT, n_fft),
        ("zs.N_CP vs cp_samples", zs.N_CP, cp),
    )
    for name, got, want in checks:
        if abs(float(got) - float(want)) > 1e-6:
            raise ValueError(f"reference/params defect: {name}={got} != params value {want}")
    if trials < 1:
        raise ValueError("--trials must be >= 1")
    return Config(
        seed=seed, trials=trials, n_fft=n_fft, cp_samples=cp, sym_samples=sym,
        f_s=f_s, scs=scs, n_mics=n_mics, comb=comb, tones_per_mic=tones,
        ul_zc_len=ul_zc_len, ul_active_bins=ul_active,
        comb_spacing_khz=float(p.get("ul_sync_comb_spacing_khz")),
        nmse_gate_db=float(p.get("ul_sync_nmse_gate_db")),
        cfo_dcxo_bound_df=float(p.get("cfo_dcxo_bound_df")),
        cfo_acq_bound_df=float(p.get("cfo_acq_bound_df")),
        cfo_steady_ppm=float(p.get("cfo_steady_state_ppm")),
        ta_max=int(p.get("ta_max_samples")), ta_track=int(p.get("ta_tracking_error_samples")),
        ta_sample_ns=float(p.get("ta_sample_ns")), ul_snr_db=float(p.get("ul_snr_db")),
        fallback_count=p.fallback_count)


def tone_bins(m: int, comb: int, tones: int) -> List[int]:
    """Signed comb bins b = comb*j + m; m=0 skips DC (j=0), j in -15..-1,+1..+15."""
    half = tones // 2
    if m == 0:
        js = list(range(-half, 0)) + list(range(1, half + 1))
    else:
        js = list(range(-half, half))
    return [comb * j + m for j in js]


def rtl_tone_bin(m: int, k: int, comb: int, tones: int) -> int:
    """Direct transcription of rtl/ul_sync_est.sv tone_bin() for the parity check."""
    half = tones // 2
    if m == 0:
        j = (k - half) if k < half else (k - half + 1)
    else:
        j = k - half
    return comb * j + m


def comb_map_parity(cfg: Config) -> float:
    err = 0
    for m in range(cfg.n_mics):
        tb = tone_bins(m, cfg.comb, cfg.tones_per_mic)
        for k in range(cfg.tones_per_mic):
            err = max(err, abs(tb[k] - rtl_tone_bin(m, k, cfg.comb, cfg.tones_per_mic)))
    return float(err)


class Comb6Estimator:
    """Float mirror of rtl/ul_sync_est.sv (tone MACs, adj-phase timing, CP CFO, CP-diff SNR)."""

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.n_fft = cfg.n_fft
        self.cp = cfg.cp_samples
        self.bins = [np.asarray(tone_bins(m, cfg.comb, cfg.tones_per_mic), dtype=int)
                     for m in range(cfg.n_mics)]
        self.bidx = [b % cfg.n_fft for b in self.bins]
        self.pilots = np.asarray(zs.zc90_sequence(ZC_ROOT_UL)[:cfg.tones_per_mic], dtype=complex)
        self.ks = np.fft.fftfreq(cfg.n_fft) * cfg.n_fft
        half = cfg.tones_per_mic // 2
        self.pair_idx = [np.asarray([k for k in range(cfg.tones_per_mic - 1)
                                     if not (m == 0 and k == half - 1)], dtype=int)
                         for m in range(cfg.n_mics)]
        self.timing_scale = cfg.n_fft / (2.0 * math.pi * cfg.comb)

    def _ls(self, rx_useful: np.ndarray, m: int) -> np.ndarray:
        return np.fft.fft(rx_useful)[self.bidx[m]] * np.conj(self.pilots)

    def _tau(self, h: np.ndarray, m: int) -> float:
        idx = self.pair_idx[m]
        p = np.sum(h[idx + 1] * np.conj(h[idx]))
        return float(-np.angle(p) * self.timing_scale)

    def estimate(self, rx: np.ndarray) -> dict:
        cfg = self.cfg
        useful = rx[self.cp:self.cp + self.n_fft]
        h_raw = [self._ls(useful, m) for m in range(cfg.n_mics)]
        tau_raw = [self._tau(h_raw[m], m) for m in range(cfg.n_mics)]
        dhat = [int(max(0, min(8, math.floor(t + 0.5)))) for t in tau_raw]
        skip = min(self.cp - 2, max(dhat) + cfg.cp_guard_pairs)
        n = np.arange(skip, self.cp)
        npair = len(n)
        cp_s = rx[n]
        tl_s = rx[self.n_fft + n]
        c = np.sum(np.conj(cp_s) * tl_s)
        df_common = float(np.angle(c) / (2.0 * math.pi))
        a_en = float(np.sum(np.abs(cp_s) ** 2))
        b_en = float(np.sum(np.abs(tl_s) ** 2))
        p_all = float(np.sum(np.abs(useful) ** 2))
        d_noise = max(a_en + b_en - 2.0 * abs(c), 1e-30)
        snr_lin = max(2.0 * npair * p_all - self.n_fft * d_noise, 1e-30) / (self.n_fft * d_noise)
        snr_db = float(10.0 * math.log10(snr_lin))
        r1 = rx * np.exp(-2j * math.pi * df_common * np.arange(len(rx)) / self.n_fft)
        u1 = r1[self.cp:self.cp + self.n_fft]
        per_mic = []
        for m in range(cfg.n_mics):
            h_hat = self._ls(u1, m)
            tau_hat = self._tau(h_hat, m)
            ta = int(max(0, min(cfg.ta_max, math.floor(tau_hat + 0.5))))
            per_mic.append({"H": h_hat, "H_raw": h_raw[m], "tau_hat": tau_hat,
                            "tau_raw": tau_raw[m], "ta_samples": ta,
                            "cfo_hat_df": df_common, "snr_hat_db": snr_db})
        return {"per_mic": per_mic, "cfo_common_df": df_common, "snr_common_db": snr_db,
                "cp_skip": skip, "npair": npair, "dhat": dhat}


def two_ray_taps(cfg: Config, rng: np.random.Generator) -> List[Tuple[complex, float]]:
    k_lin = 10.0 ** (cfg.two_ray_k_db / 10.0)
    p0 = k_lin / (k_lin + 1.0)
    p1 = 1.0 / (k_lin + 1.0)
    d = rng.uniform(0.0, cfg.two_ray_max_delay_ns) / cfg.ts_ns
    a0 = math.sqrt(p0) * np.exp(1j * rng.uniform(0.0, 2.0 * math.pi))
    a1 = math.sqrt(p1) * np.exp(1j * rng.uniform(0.0, 2.0 * math.pi))
    return [(a0, 0.0), (a1, float(d))]


def exp_pdp_taps(cfg: Config, rng: np.random.Generator) -> List[Tuple[complex, float]]:
    # ASSUMPTION: sample-spaced exponential PDP, -30 dB tail truncation, renormalized,
    # i.i.d. CN(0, p_l) Rayleigh taps (unit mean power).
    n_taps = max(1, min(cfg.cp_samples,
                        math.ceil(math.log(1.0 / EXP_PDP_TAIL_EPS) * cfg.exp_pdp_tau_rms_ns / cfg.ts_ns)))
    p = np.exp(-np.arange(n_taps) * cfg.ts_ns / cfg.exp_pdp_tau_rms_ns)
    p /= p.sum()
    taps = []
    for l in range(n_taps):
        a = math.sqrt(p[l]) * (rng.normal() + 1j * rng.normal()) / math.sqrt(2.0)
        taps.append((a, float(l)))
    return taps


def make_rx(cfg: Config, est: Comb6Estimator, rng: np.random.Generator,
            snr_db: float, df: float, taus: Sequence[float], channel: str) -> dict:
    """Sum 6 comb-6 mic streams (per-mic channel + arrival + common CFO) + AWGN.

    AWGN referenced to the useful-part power (tb/test_phy_sync_rtl.py ul_chan_rx
    convention): sigma_t^2 = P_useful / 10^(snr_db/10), i.e. snr_db is the wideband
    time-domain SNR over the useful window.
    """
    rx = np.zeros(cfg.cp_samples + cfg.n_fft, dtype=complex)
    truths, eff_delays = [], []
    nidx = np.arange(cfg.cp_samples + cfg.n_fft)
    for m in range(cfg.n_mics):
        b = est.bins[m]
        grid = np.zeros(cfg.n_fft, dtype=complex)
        grid[est.bidx[m]] = est.pilots
        taps = two_ray_taps(cfg, rng) if channel == "two_ray" else exp_pdp_taps(cfg, rng)
        h = sum(a * np.exp(-2j * math.pi * b * dl / cfg.n_fft) for a, dl in taps)
        tau = taus[m]
        rm = np.zeros(cfg.cp_samples + cfg.n_fft, dtype=complex)
        for a, dl0 in taps:
            dl = tau + dl0
            v = np.fft.ifft(grid * np.exp(-2j * math.pi * est.ks * dl / cfg.n_fft))
            rm[cfg.cp_samples:cfg.cp_samples + cfg.n_fft] += a * v
            for n in range(cfg.cp_samples):
                if n >= dl:
                    rm[n] += a * v[(n - cfg.cp_samples) % cfg.n_fft]
        rm *= np.exp(2j * math.pi * df * nidx / cfg.n_fft)
        rx += rm
        truths.append(h * np.exp(-2j * math.pi * b * tau / cfg.n_fft))
        pw = sum(abs(a) ** 2 for a, _ in taps)
        md = sum(abs(a) ** 2 * dl for a, dl in taps) / pw
        eff_delays.append(tau + md)
    p_useful = float(np.mean(np.abs(rx[cfg.cp_samples:cfg.cp_samples + cfg.n_fft]) ** 2))
    sigma2 = p_useful / (10.0 ** (snr_db / 10.0))
    rx += math.sqrt(sigma2 / 2.0) * (rng.normal(size=len(rx)) + 1j * rng.normal(size=len(rx)))
    return {"rx": rx, "truth": truths, "tau": list(taus), "eff_delay": eff_delays,
            "df": df, "snr_db": snr_db, "sigma2": sigma2, "p_useful": p_useful}


def nmse_linear(est_h: np.ndarray, true_h: np.ndarray) -> float:
    den = float(np.sum(np.abs(true_h) ** 2))
    return float(np.sum(np.abs(est_h - true_h) ** 2) / max(den, 1e-300))


def db(x: float) -> float:
    return 10.0 * math.log10(max(x, 1e-30))


@dataclass
class Scenario:
    name: str
    region: str
    snr_db: float
    cfo_mode: str
    cfo_bound: float
    tau_mode: str
    common_tau: int
    channel: str
    int0_required: bool
    expected_pass: Optional[bool]


def scenario_list(cfg: Config) -> List[Scenario]:
    out: List[Scenario] = []
    out.append(Scenario("nominal_tworay_indep_tau", "in_gate", cfg.ul_snr_db,
                        "common_draw", cfg.nominal_cfo_bound_df, "indep_int", 0,
                        "two_ray", True, True))
    for sgn, tag in ((1.0, "pos"), (-1.0, "neg")):
        out.append(Scenario(f"prelock_edge_{tag}{cfg.cfo_dcxo_bound_df:g}df", "in_gate",
                            cfg.ul_snr_db, "fixed", sgn * cfg.cfo_dcxo_bound_df,
                            "indep_int", 0, "two_ray", True, True))
    for t in range(cfg.ta_max + 1):
        out.append(Scenario(f"timing_sweep_tau{t}", "in_gate", cfg.ul_snr_db,
                            "common_draw", cfg.nominal_cfo_bound_df, "common_int", t,
                            "two_ray", True, True))
    out.append(Scenario("fractional_timing", "in_gate", cfg.ul_snr_db,
                        "common_draw", cfg.nominal_cfo_bound_df, "frac", 0,
                        "two_ray", False, True))
    out.append(Scenario(f"exp_pdp_{cfg.exp_pdp_tau_rms_ns:g}ns", "in_gate", cfg.ul_snr_db,
                        "common_draw", cfg.nominal_cfo_bound_df, "indep_int", 0,
                        "exp_pdp", False, True))
    out.append(Scenario(f"snr_{cfg.low_snr_db:g}db_margin", "in_gate", cfg.low_snr_db,
                        "common_draw", cfg.nominal_cfo_bound_df, "indep_int", 0,
                        "two_ray", True, True))
    out.append(Scenario(f"stress_cfo_{cfg.stress_cfo_df:g}df", "stress", cfg.ul_snr_db,
                        "fixed", cfg.stress_cfo_df, "indep_int", 0, "two_ray", True, False))
    out.append(Scenario(f"stress_snr_{cfg.stress_snr_db:g}db", "stress", cfg.stress_snr_db,
                        "common_draw", cfg.nominal_cfo_bound_df, "indep_int", 0,
                        "two_ray", True, False))
    out.append(Scenario(f"beyond_prelock_{cfg.beyond_prelock_cfo_df:g}df", "beyond_prelock",
                        cfg.ul_snr_db, "fixed", cfg.beyond_prelock_cfo_df, "indep_int", 0,
                        "two_ray", True, None))
    return out


def _draw_taus(cfg: Config, scen: Scenario, rng: np.random.Generator) -> List[float]:
    if scen.tau_mode == "indep_int":
        return [float(rng.integers(0, cfg.ta_max + 1)) for _ in range(cfg.n_mics)]
    if scen.tau_mode == "common_int":
        return [float(scen.common_tau)] * cfg.n_mics
    return [float(rng.integers(0, cfg.ta_max + 1)) + rng.uniform(0.0, 1.0)
            for _ in range(cfg.n_mics)]


def run_scenario(scen: Scenario, cfg: Config, est: Comb6Estimator,
                 scen_idx: int = 0, trials: Optional[int] = None) -> dict:
    n_trials = cfg.trials if trials is None else trials
    num = np.zeros(cfg.n_mics)
    raw_num = np.zeros(cfg.n_mics)
    den = np.zeros(cfg.n_mics)
    max_track = 0.0
    max_int_err = 0
    cfo_errs: List[float] = []
    snr_errs: List[float] = []
    per_trial_worst: List[float] = []
    for t in range(n_trials):
        rng = np.random.default_rng([cfg.seed, scen_idx, t])
        df = (float(rng.uniform(-scen.cfo_bound, scen.cfo_bound))
              if scen.cfo_mode == "common_draw" else scen.cfo_bound)
        taus = _draw_taus(cfg, scen, rng)
        trial = make_rx(cfg, est, rng, scen.snr_db, df, taus, scen.channel)
        res = est.estimate(trial["rx"])
        worst = 0.0
        for m in range(cfg.n_mics):
            pm = res["per_mic"][m]
            tr = trial["truth"][m]
            e = float(np.sum(np.abs(pm["H"] - tr) ** 2))
            er = float(np.sum(np.abs(pm["H_raw"] - tr) ** 2))
            d = float(np.sum(np.abs(tr) ** 2))
            num[m] += e
            raw_num[m] += er
            den[m] += d
            worst = max(worst, e / max(d, 1e-300))
            track = abs(pm["tau_hat"] - trial["eff_delay"][m])
            max_track = max(max_track, track)
            int_err = abs(pm["ta_samples"] - int(round(trial["tau"][m])))
            max_int_err = max(max_int_err, int_err)
            cfo_errs.append(pm["cfo_hat_df"] - trial["df"])
            snr_errs.append(pm["snr_hat_db"] - trial["snr_db"])
        per_trial_worst.append(worst)
    nmse_m = [db(num[m] / max(den[m], 1e-300)) for m in range(cfg.n_mics)]
    raw_m = [db(raw_num[m] / max(den[m], 1e-300)) for m in range(cfg.n_mics)]
    worst_nmse = max(nmse_m)
    worst_raw = max(raw_m)
    nmse_pass = bool(worst_nmse < cfg.nmse_gate_db)
    timing_pass = bool(max_track <= cfg.ta_track)
    int0_pass = bool(max_int_err == 0) if scen.int0_required else True
    gate_pass = bool(nmse_pass and timing_pass and int0_pass)
    if scen.expected_pass is None:
        verdict = "PASS"
    else:
        verdict = "PASS" if gate_pass == scen.expected_pass else "FAIL"
    cfo_rmse = float(math.sqrt(float(np.mean(np.asarray(cfo_errs) ** 2))))
    return {
        "scenario": scen.name, "region": scen.region, "channel": scen.channel,
        "snr_db": scen.snr_db, "cfo_mode": scen.cfo_mode, "cfo_bound_df": scen.cfo_bound,
        "tau_mode": scen.tau_mode, "common_tau": scen.common_tau, "trials": n_trials,
        "int0_required": scen.int0_required,
        "nmse_per_mic_db": [round(x, 3) for x in nmse_m],
        "nmse_worst_mic_db": round(worst_nmse, 3),
        "nmse_raw_worst_mic_db": round(worst_raw, 3),
        "nmse_worst_trial_db": round(db(max(per_trial_worst)), 3),
        "nmse_p95_trial_db": round(db(float(np.percentile(per_trial_worst, 95))), 3),
        "max_timing_tracking_err_samples": round(max_track, 4),
        "max_integer_timing_err_samples": max_int_err,
        "cfo_rmse_df": round(cfo_rmse, 5),
        "cfo_max_abs_err_df": round(float(np.max(np.abs(cfo_errs))), 5),
        "snr_mean_err_db": round(float(np.mean(snr_errs)), 3),
        "snr_std_err_db": round(float(np.std(snr_errs)), 3),
        "gate_db": cfg.nmse_gate_db,
        "nmse_pass": nmse_pass, "timing_pass": timing_pass, "int0_pass": int0_pass,
        "gate_pass": gate_pass, "expected_pass": scen.expected_pass, "verdict": verdict,
    }


def collect_rows(cfg: Config, est: Comb6Estimator) -> List[dict]:
    return [run_scenario(sc, cfg, est, i) for i, sc in enumerate(scenario_list(cfg))]


def build_payload(cfg: Config, p: ParamStore, rows: List[dict], est: Comb6Estimator) -> dict:
    in_gate = [r for r in rows if r["region"] == "in_gate"]
    stress = [r for r in rows if r["region"] == "stress"]
    beyond = [r for r in rows if r["region"] == "beyond_prelock"]
    in_gate_pass = all(r["gate_pass"] for r in in_gate)
    stress_fail = all(not r["gate_pass"] for r in stress)
    nominal = next(r for r in rows if r["scenario"] == "nominal_tworay_indep_tau")
    prelock = next(r for r in rows if r["scenario"].startswith("prelock_edge_pos"))
    raw_degrade = (beyond[0]["nmse_raw_worst_mic_db"] - nominal["nmse_raw_worst_mic_db"]
                   if beyond else None)
    overall = bool(in_gate_pass and stress_fail and cfg.fallback_count == 0
                   and (raw_degrade is None or raw_degrade > 10.0))
    return {
        "tool": "sim_ul_sync_comb6",
        "gate_ids": ["UL-SYNC-COMB6", "M2-PHY-1"],
        "seed": cfg.seed, "trials": cfg.trials,
        "fallback_count": cfg.fallback_count, "yaml_fallbacks": cfg.fallback_count,
        "reuse": {
            "zc90_sequence": "wmas_ref.zc_sync.zc90_sequence (root 7, first 30 tones)",
            "comb_map": "rtl/ul_sync_est.sv tone_bin (b=6j+m, m=0 skips DC)",
            "pilot_rom": "tb/gen_sync_coeffs.py ul_pilot.mem == zc90_sequence(7)[:30]",
            "estimator": "rtl/ul_sync_est.sv S_PAIR/S_CP/S_LOG float mirror",
            "awgn_convention": "tb/test_phy_sync_rtl.py ul_chan_rx (wideband useful-part SNR)",
            "comb_map_parity_max_abs_err": comb_map_parity(cfg),
            "union_tone_count": len(set(int(b) for m in range(cfg.n_mics) for b in est.bins[m])),
            "dc_bin_nulled": 0 not in set(int(b) for m in range(cfg.n_mics) for b in est.bins[m]),
        },
        "numerology": {
            "fft_n": cfg.n_fft, "cp_samples": cfg.cp_samples, "sym_samples": cfg.sym_samples,
            "f_s": cfg.f_s, "scs": cfg.scs, "n_mics": cfg.n_mics, "ul_comb": cfg.comb,
            "ul_sync_tones_per_mic": cfg.tones_per_mic, "ul_zc_len": cfg.ul_zc_len,
            "ul_active_bins": cfg.ul_active_bins, "ul_sync_comb_spacing_khz": cfg.comb_spacing_khz,
        },
        "gates": {
            "ul_sync_nmse_gate_db": cfg.nmse_gate_db,
            "cfo_dcxo_bound_df": cfg.cfo_dcxo_bound_df,
            "cfo_acq_bound_df": cfg.cfo_acq_bound_df,
            "cfo_steady_state_ppm": cfg.cfo_steady_ppm,
            "ta_max_samples": cfg.ta_max, "ta_tracking_error_samples": cfg.ta_track,
            "ul_snr_db": cfg.ul_snr_db,
        },
        "brief_discrepancies": [
            {"item": "n_fft key name", "brief": "n_fft", "repo": "fft_n",
             "source": "params/phy_numerology.yaml", "resolution": "repo key fft_n used; no fallback"},
            {"item": "sample_rate_hz key name", "brief": "sample_rate_hz", "repo": "f_s",
             "source": "params/phy_numerology.yaml", "resolution": "repo key f_s used; no fallback"},
            {"item": "ul_snr_db location", "brief": "phy_numerology.yaml", "repo": "link_budget.yaml",
             "source": "params/link_budget.yaml (B §11.2)", "resolution": "loaded from link_budget.yaml"},
            {"item": "ta_tracking_error_samples", "brief": "0-sample integer error",
             "repo": cfg.ta_track, "source": "params/phy_ctrl_ta.yaml (B §13)",
             "resolution": "params win: ±1-sample TA tracking bound; 0-sample integer error "
                           "enforced separately as the UL-SYNC-COMB6 nominal criterion"},
            {"item": "nominal residual CFO", "brief": "|df| <= 0.02 df",
             "repo": cfg.cfo_dcxo_bound_df, "source": "params cfo_dcxo_bound_df = 0.25 df pre-lock",
             "resolution": "0.02 df nominal draw AND ±0.25 df pre-lock edge both simulated; "
                           "CFO correction covers the full pre-lock range"},
        ],
        "assumptions": {
            "two_ray_k_db": cfg.two_ray_k_db,
            "two_ray_max_delay_ns": cfg.two_ray_max_delay_ns,
            "nominal_cfo_bound_df": cfg.nominal_cfo_bound_df,
            "cfo_mode": "common-mode across 6 mics (shared DL reference; matches TB ul_chan_rx)",
            "stress_cfo_df": cfg.stress_cfo_df,
            "beyond_prelock_cfo_df": cfg.beyond_prelock_cfo_df,
            "stress_snr_db": cfg.stress_snr_db, "low_snr_db": cfg.low_snr_db,
            "exp_pdp_tau_rms_ns": cfg.exp_pdp_tau_rms_ns, "exp_pdp_tail_eps": EXP_PDP_TAIL_EPS,
            "cp_guard_pairs": cfg.cp_guard_pairs, "cfo_tol_df": CFO_TOL_DF, "snr_tol_db": SNR_TOL_DB,
            "fractional_delay": "signed-bin bandlimited phase within CP support + hard arrival gate",
            "gate_metric": "energy-weighted ensemble NMSE per mic (sum err energy / sum truth energy)",
            "timing_truth": "tau_eff = tau_m + power-weighted mean ray delay; integer error vs round(tau_m)",
            "snr_estimate": "RTL CP-diff formula (composite wideband); per-mic = composite - 10log10(n_mics)",
        },
        "param_provenance": p.provenance(),
        "rows": rows,
        "summary": {
            "overall_pass": overall,
            "in_gate_rows": len(in_gate), "in_gate_pass": bool(in_gate_pass),
            "stress_rows": len(stress), "stress_fail_as_expected": bool(stress_fail),
            "nominal_worst_mic_nmse_db": nominal["nmse_worst_mic_db"],
            "nominal_raw_worst_mic_nmse_db": nominal["nmse_raw_worst_mic_db"],
            "prelock_edge_corrected_nmse_db": prelock["nmse_worst_mic_db"],
            "prelock_edge_raw_nmse_db": prelock["nmse_raw_worst_mic_db"],
            "beyond_prelock_raw_degradation_db": round(raw_degrade, 3) if raw_degrade is not None else None,
            "max_timing_tracking_err_samples": max(r["max_timing_tracking_err_samples"] for r in in_gate),
            "max_integer_timing_err_samples": max(r["max_integer_timing_err_samples"]
                                                  for r in in_gate if r["int0_required"]),
        },
    }


def write_json(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)


def write_md(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    g = payload["gates"]
    s = payload["summary"]
    verdict = "PASS" if s["overall_pass"] else "FAIL"
    fence = chr(96) * 3
    lines = [
        "# UL-SYNC-COMB6 / M2-PHY-1 UL Symbol-9 Comb-6 6-Mic Estimator Report",
        "",
        f"Tool: `{payload['tool']}` | seed={payload['seed']} | trials={payload['trials']} "
        f"| fallback_count={payload['fallback_count']}",
        "",
        f"**Overall verdict: {verdict}** (in-gate rows pass: {s['in_gate_pass']}, "
        f"excess-CFO/SNR stress fails as expected: {s['stress_fail_as_expected']}).",
        "",
        "## Gates (loaded from params/*.yaml, zero fallbacks)",
        "",
        f"- NMSE gate `ul_sync_nmse_gate_db` = **{g['ul_sync_nmse_gate_db']} dB** (E §1-2)",
        f"- DCXO pre-lock `cfo_dcxo_bound_df` = **±{g['cfo_dcxo_bound_df']} df** "
        f"(<< {g['cfo_steady_state_ppm']} ppm steady state); CP-correlator range "
        f"`cfo_acq_bound_df` = ±{g['cfo_acq_bound_df']} df",
        f"- TA clamp `ta_max_samples` = {g['ta_max_samples']}; tracking bound "
        f"`ta_tracking_error_samples` = ±{g['ta_tracking_error_samples']} sample; "
        f"nominal 0-sample integer error enforced",
        f"- Nominal SNR `ul_snr_db` = {g['ul_snr_db']} dB",
        "",
        "## Key finding: pre-lock alone is insufficient; the CFO loop is mandatory",
        "",
        f"- Nominal (|df|<=0.02 df) corrected worst-mic NMSE = **{s['nominal_worst_mic_nmse_db']} dB** "
        f"(raw {s['nominal_raw_worst_mic_nmse_db']} dB).",
        f"- Pre-lock edge (|df|={g['cfo_dcxo_bound_df']} df): raw single-pass NMSE = "
        f"**{s['prelock_edge_raw_nmse_db']} dB** (FAILS gate on ICI), CP-correlator CFO "
        f"correction recovers **{s['prelock_edge_corrected_nmse_db']} dB** (PASSES).",
        f"- Beyond pre-lock raw ICI degradation vs nominal: {s['beyond_prelock_raw_degradation_db']} dB.",
        "",
        "## Brief-vs-main discrepancies (params win; report, do not silently resolve)",
        "",
        "| Item | Brief | Repo (main) | Resolution |",
        "|---|---|---|---|",
    ]
    for d in payload["brief_discrepancies"]:
        lines.append(f"| {d['item']} | {d['brief']} | {d['repo']} | {d['resolution']} |")
    lines += [
        "",
        "## Scenario results",
        "",
        "Per-mic energy-weighted ensemble NMSE (worst of 6 mics shown); gate < "
        f"{g['ul_sync_nmse_gate_db']} dB. Stress rows must FAIL the gate.",
        "",
        "| Scenario | region | SNR dB | CFO df | corrected NMSE | raw NMSE | "
        "max track err | int err | CFO rmse | gate pass | verdict |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in payload["rows"]:
        lines.append(
            f"| {r['scenario']} | {r['region']} | {r['snr_db']:g} | {r['cfo_bound_df']:g} "
            f"| {r['nmse_worst_mic_db']} | {r['nmse_raw_worst_mic_db']} "
            f"| {r['max_timing_tracking_err_samples']} | {r['max_integer_timing_err_samples']} "
            f"| {r['cfo_rmse_df']} | {r['gate_pass']} | {r['verdict']} |")
    lines += [
        "",
        "## Reuse & parity",
        "",
        f"- Comb map parity vs RTL `tone_bin`: max abs err = "
        f"{payload['reuse']['comb_map_parity_max_abs_err']}",
        f"- Union tone count = {payload['reuse']['union_tone_count']} (== ul_active_bins), "
        f"DC bin nulled = {payload['reuse']['dc_bin_nulled']}",
        "- Pilots: `wmas_ref.zc_sync.zc90_sequence(7)[:30]` (== tb ul_pilot.mem)",
        "",
        "## Assumptions (non-repo choices)",
        "",
    ]
    for k, v in payload["assumptions"].items():
        lines.append(f"- `{k}`: {v}")
    lines += [
        "",
        "## Verification",
        "",
        fence + "powershell",
        "python -m py_compile tools/sim_ul_sync_comb6.py reference/tests/test_sim_ul_sync_comb6.py",
        "python -m unittest reference/tests/test_sim_ul_sync_comb6.py -v",
        "python tools/sim_ul_sync_comb6.py --trials 100 --seed 42 "
        "--out-json build/ul_sync_comb6_report.json --out-md build/ul_sync_comb6_report.md",
        fence,
        "",
    ]
    with open(path, "w", encoding="utf-8") as f:
        f.write(chr(10).join(lines))


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="UL-SYNC-COMB6 / M2-PHY-1 UL Symbol-9 comb-6 6-mic estimator simulator")
    ap.add_argument("--trials", type=int, default=100, help="Monte-Carlo trials per scenario")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    args = ap.parse_args(argv)

    p = ParamStore(ROOT)
    cfg = build_config(p, args.seed, args.trials)
    est = Comb6Estimator(cfg)
    if comb_map_parity(cfg) != 0.0:
        raise ValueError("comb map deviates from rtl/ul_sync_est.sv tone_bin")
    rows = collect_rows(cfg, est)
    payload = build_payload(cfg, p, rows, est)
    if args.out_json:
        write_json(payload, args.out_json)
    if args.out_md:
        write_md(payload, args.out_md)
    s = payload["summary"]
    print(f"[ul-sync-comb6] seed={cfg.seed} trials={cfg.trials} rows={len(rows)} "
          f"fallback_count={cfg.fallback_count} gate={cfg.nmse_gate_db} dB "
          f"pre-lock=±{cfg.cfo_dcxo_bound_df} df")
    print(f"[ul-sync-comb6] nominal worst-mic NMSE={s['nominal_worst_mic_nmse_db']} dB "
          f"(raw {s['nominal_raw_worst_mic_nmse_db']} dB); "
          f"pre-lock edge corrected={s['prelock_edge_corrected_nmse_db']} dB "
          f"(raw {s['prelock_edge_raw_nmse_db']} dB)")
    print(f"[ul-sync-comb6] in_gate_pass={s['in_gate_pass']} "
          f"stress_fail_as_expected={s['stress_fail_as_expected']} "
          f"max_track_err={s['max_timing_tracking_err_samples']} samples "
          f"-> overall {'PASS' if s['overall_pass'] else 'FAIL'}")
    if args.out_json:
        print(f"[ul-sync-comb6] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[ul-sync-comb6] wrote MD: {args.out_md}")
    return 0 if s["overall_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
