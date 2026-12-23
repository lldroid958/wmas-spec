#!/usr/bin/env python3
"""M2-PHY-1 / SR-1 beltpack DL channel-estimation & DFT CP-windowed smoother sim.

Verifies the E §2 M2-PHY-1 gate "beltpack DFT CP-windowed channel smoother
([0..cp_samples-1] support + Symbol 0 init + staggered pilot refinement, NMSE
<= dl_nmse_gate_db up to dl_est_tau_rms_max_ns at K=0 dB)" and the M3-RF-1
SR-1 DL NMSE gate, using:

  * Stage 1 (Symbol 0 init): full-band ZC-184 LS across active bins +-1..+-92
    (wmas_ref.zc_sync.zc_sequence / dl_sync_time_symbol) followed by DFT
    CP-windowed smoothing (time support restricted to [0..cp_samples-1]).
  * Stage 2 (staggered pilot refinement): Symbols 1..8 tracked on the
    +dl_pilot_stagger_step-bin staggered pilot schedule
    (wmas_ref.phy_alloc.dl_pilots_for_symbol / dl_partition), EMA-blended into
    the CP-windowed estimate and re-projected every symbol.

BRIEF-vs-MAIN DISCREPANCY (reported, not silently resolved -- AGENTS.md):
the task brief quotes "+3-bin stagger / NMSE <= -24.0 dB / up to 250 ns",
but main (ECO v6.3-rev1.4) carries dl_pilot_stagger_step=+2,
dl_nmse_gate_db=-33 dB and dl_est_tau_rms_max_ns=200 ns.  Params win on
values, so every gate here is loaded from params/*.yaml with zero silent
fallbacks; the brief's 250 ns / 500 ns points are still simulated as
beyond-gate stress rows and the mismatch is emitted in the report.

SMOOTHER CONVERGENCE NOTE: wmas_ref.zc_sync.dl_dft_cp_smooth is an iterative
CP-window projection (default iters=8).  With 72 nulled DC/guard bins the
band-limited extrapolation converges slowly (~1/iters): iters=8 leaves a
~-24 dB bias floor and iters=20 ~-35 dB (the repo's noiseless M1 test).  The
gate-grade estimator used here is the iters->infinity fixed point of that
exact iteration -- the least-squares fit of a cp_samples-tap CIR to the 184
active-bin observations -- solved in closed form with a precomputed
pseudo-inverse.  An iters=8 parity check against the reference runs on every
invocation and is reported in the JSON.

Channel model, SNR grid and blending constants not stated in the repo are
tagged `# ASSUMPTION:` inline and listed in the report.  stdlib + numpy only.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_REF = os.path.join(ROOT, "reference")
if _REF not in sys.path:
    sys.path.insert(0, _REF)
from wmas_ref import phy_alloc as pa  # noqa: E402  (reuse, do not reimplement)
from wmas_ref import zc_sync as zs  # noqa: E402

_PARAM_FILES = ("phy_numerology.yaml", "link_budget.yaml", "verif_gates.yaml")

REQUIRED_PARAMS = (
    "fft_n", "f_s", "scs", "cp_samples", "sym_samples", "guard_samples",
    "n_sym_dl_sync", "n_sym_dl_data", "active_sc_dl", "zc_len", "zc_roots",
    "pilots_dl", "dl_pilot_stagger_step", "dl_pilot_unique_per_frame",
    "dl_nmse_gate_db", "dl_est_tau_rms_max_ns", "dl_snr_nominal_db",
    "dl_est_nmse_200ns_k0_db", "dl_rician_k_min_db",
)

# --------------------------------------------------------------------------
# Stdlib-only flow-dict YAML loader (pattern of tools/sim_c6_outage_hopping.py).
# --------------------------------------------------------------------------
def _split_top(s: str, sep: str = ",") -> List[str]:
    parts: List[str] = []
    depth = 0
    quote = None
    cur = ""
    for ch in s:
        if quote:
            cur += ch
            if ch == quote:
                quote = None
            continue
        if ch in "\"'":
            quote = ch
            cur += ch
            continue
        if ch in "[{":
            depth += 1
        elif ch in "]}":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    if cur.strip():
        parts.append(cur)
    return parts


def _parse_scalar(tok: str):
    tok = tok.strip()
    if tok in ("true", "false"):
        return tok == "true"
    if tok in ("null", "~", ""):
        return None
    if len(tok) >= 2 and tok[0] == tok[-1] and tok[0] in "\"'":
        return tok[1:-1]
    if tok.startswith("[") and tok.endswith("]"):
        inner = tok[1:-1].strip()
        return [_parse_scalar(x) for x in _split_top(inner)] if inner else []
    if tok.lower().startswith("0x"):
        return int(tok, 16)
    try:
        return int(tok)
    except ValueError:
        pass
    try:
        return float(tok)
    except ValueError:
        pass
    return tok


def _parse_flow_line(line: str) -> Optional[Tuple[str, dict]]:
    m = re.match(r"^\s*([A-Za-z0-9_]+)\s*:\s*(\{.*\})\s*(?:#.*)?$", line)
    if not m:
        return None
    name = m.group(1)
    body = m.group(2)[1:-1]
    d: dict = {}
    for kv in _split_top(body):
        if ":" not in kv:
            continue
        k, v = kv.split(":", 1)
        d[k.strip()] = _parse_scalar(v)
    return name, d


class ParamStore:
    """Flat param namespace with provenance and a loud fallback counter.

    ``get`` raises on a missing key (no silent default).  ``fallback_count``
    records any built-in default substitution; the suite asserts it is 0.
    """

    def __init__(self, root: str = ROOT):
        self.root = root
        self.entries: Dict[str, dict] = {}
        self.fallback_count = 0
        for fn in _PARAM_FILES:
            path = os.path.join(root, "params", fn)
            with open(path, encoding="utf-8") as f:
                for line in f:
                    if not line.strip() or line.strip().startswith("#"):
                        continue
                    parsed = _parse_flow_line(line)
                    if parsed is None:
                        continue
                    name, d = parsed
                    if "value" not in d:
                        raise ValueError(f"{fn}: '{name}' has no 'value' key")
                    if name in self.entries:
                        raise ValueError(f"duplicate parameter '{name}' in {fn}")
                    d["file"] = fn
                    self.entries[name] = d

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
        return {n: {"value": e["value"], "unit": e.get("unit"),
                    "file": e["file"], "spec": e.get("spec")}
                for n, e in self.entries.items()}


# --------------------------------------------------------------------------
# Configuration (all gate/numerology values from params; assumptions tagged).
# --------------------------------------------------------------------------
# ASSUMPTION: RMS delay-spread evaluation grid (ns) requested by the task brief;
# 25/100 ns are inside the repo gate region, 250/500 ns are beyond-gate stress.
TAU_GRID_NS: Tuple[float, ...] = (25.0, 100.0, 250.0, 500.0)
# ASSUMPTION: excess-delay stress beyond CP support (brief hint "> 1000 ns");
# 1200 ns ~= 11.5 samples puts ~17% of PDP power past the 20-sample CP.
STRESS_TAU_NS: float = 1200.0
# ASSUMPTION: lower "high SNR" evaluation point (brief range 30..42 dB); the
# upper point is dl_snr_nominal_db from params.
SNR_LOW_DB: float = 30.0
# ASSUMPTION: exponential PDP truncated at -30 dB relative tail power and
# renormalized; sample-spaced taps at T_s = 1/f_s.
PDP_TAIL_EPS: float = 1e-3
# ASSUMPTION: hard cap on CIR length (samples); 64 ~= 6.67 us at 9.6 MSPS.
PDP_MAX_TAPS: int = 64
# ASSUMPTION: Stage-2 EMA blend weight for fresh pilot LS observations
# (0 < alpha <= 1; 0.5 trades noise averaging against tracking).
PILOT_EMA_ALPHA: float = 0.5
# Reference default iteration count of wmas_ref.zc_sync.dl_dft_cp_smooth
# (repo behavior; used only for the parity anchor, not for the gate estimate).
REF_SMOOTHER_ITERS: int = 8
# K = 0 dB gate condition is spec prose (E §2 M2-PHY-1 / B §10 SR-1), not an
# assumption; dl_rician_k_min_db supplies the nominal-K informational row.
K_GATE_DB: float = 0.0


@dataclass
class Config:
    seed: int
    trials: int
    quick: bool
    n_fft: int
    cp_samples: int
    sym_samples: int
    guard_samples: int
    f_s: float
    scs: float
    zc_len: int
    zc_roots: Tuple[int, ...]
    n_sync_sym: int
    n_data_sym: int
    active_bins: List[int]
    stagger_step: int
    gate_nmse_db: float
    gate_tau_max_ns: float
    snr_nominal_db: float
    k_nominal_db: float
    nmse_claim_200ns_db: float
    fallback_count: int
    tau_grid_ns: Tuple[float, ...] = TAU_GRID_NS
    stress_tau_ns: float = STRESS_TAU_NS
    snr_low_db: float = SNR_LOW_DB
    pdp_tail_eps: float = PDP_TAIL_EPS
    pdp_max_taps: int = PDP_MAX_TAPS
    ema_alpha: float = PILOT_EMA_ALPHA

    @property
    def ts_ns(self) -> float:
        return 1e9 / self.f_s

    @property
    def n_symbols(self) -> int:
        return self.n_sync_sym + self.n_data_sym


def build_config(p: ParamStore, seed: int, trials: int, quick: bool = False) -> Config:
    p.require(REQUIRED_PARAMS)
    n_fft = int(p.get("fft_n"))
    cp = int(p.get("cp_samples"))
    sym = int(p.get("sym_samples"))
    zc_len = int(p.get("zc_len"))
    roots = tuple(int(r) for r in p.get("zc_roots"))
    stagger = int(p.get("dl_pilot_stagger_step"))
    active = pa.dl_active_bins()
    # Cross-layer reconciliation: reference constants MUST match params.
    # A mismatch is a defect -> raise loudly (never silently fall back).
    checks = (
        ("zc_sync.N_ZC", zs.N_ZC, zc_len),
        ("zc_sync.N_FFT", zs.N_FFT, n_fft),
        ("zc_sync.N_CP", zs.N_CP, cp),
        ("phy_alloc.DL_PILOT_STAGGER_STEP", pa.DL_PILOT_STAGGER_STEP, stagger),
        ("len(dl_active_bins)", len(active), int(p.get("active_sc_dl"))),
        ("len(DL_PILOTS)", len(pa.DL_PILOTS), int(p.get("pilots_dl"))),
        ("zc_len vs active_sc_dl", zc_len, int(p.get("active_sc_dl"))),
        ("fft_n*scs vs f_s", n_fft * int(p.get("scs")), int(p.get("f_s"))),
        ("sym_samples vs fft_n+cp", sym, n_fft + cp),
    )
    for name, got, want in checks:
        if got != want:
            raise ValueError(f"reference/params defect: {name}={got} != params value {want}")
    uniq = set()
    for s in range(int(p.get("n_sym_dl_data"))):
        uniq.update(pa.dl_pilots_for_symbol(s))
    if len(uniq) != int(p.get("dl_pilot_unique_per_frame")):
        raise ValueError("reference/params defect: unique staggered pilot bins "
                         f"{len(uniq)} != dl_pilot_unique_per_frame")
    if trials < 1:
        raise ValueError("--trials must be >= 1")
    return Config(
        seed=seed, trials=trials, quick=quick, n_fft=n_fft, cp_samples=cp,
        sym_samples=sym, guard_samples=int(p.get("guard_samples")),
        f_s=float(p.get("f_s")), scs=float(p.get("scs")), zc_len=zc_len,
        zc_roots=roots, n_sync_sym=int(p.get("n_sym_dl_sync")),
        n_data_sym=int(p.get("n_sym_dl_data")), active_bins=active,
        stagger_step=stagger, gate_nmse_db=float(p.get("dl_nmse_gate_db")),
        gate_tau_max_ns=float(p.get("dl_est_tau_rms_max_ns")),
        snr_nominal_db=float(p.get("dl_snr_nominal_db")),
        k_nominal_db=float(p.get("dl_rician_k_min_db")),
        nmse_claim_200ns_db=float(p.get("dl_est_nmse_200ns_k0_db")),
        fallback_count=p.fallback_count)


# --------------------------------------------------------------------------
# Channel model (exponential PDP, Rician K; choices tagged ASSUMPTION).
# --------------------------------------------------------------------------
def make_pdp(tau_rms_ns: float, ts_ns: float, cp_samples: int,
             eps: float = PDP_TAIL_EPS, max_taps: int = PDP_MAX_TAPS
             ) -> Tuple[np.ndarray, dict]:
    """Sample-spaced exponential PDP p_l ~ exp(-l*Ts/tau), eps-truncated.

    # ASSUMPTION: sample-spaced taps, -30 dB tail truncation (PDP_TAIL_EPS),
    # renormalized to unit total power; realized RMS spread is reported so the
    # discretization is visible (tau=25 ns < Ts realizes ~13 ns).
    """
    if tau_rms_ns <= 0:
        raise ValueError("tau_rms_ns must be > 0")
    n_taps = max(1, min(max_taps, math.ceil(math.log(1.0 / eps) * tau_rms_ns / ts_ns)))
    l = np.arange(n_taps, dtype=float)
    p = np.exp(-l * ts_ns / tau_rms_ns)
    p /= p.sum()
    mean = float((l * p).sum())
    rms_ns = float(math.sqrt(float(((l - mean) ** 2 * p).sum())) * ts_ns)
    info = {"n_taps": n_taps, "tau_rms_ns_realized": rms_ns,
            "pdp_power_beyond_cp": float(p[cp_samples:].sum())}
    return p, info


def draw_channel(pdp: np.ndarray, k_db: Optional[float],
                 rng: np.random.Generator) -> np.ndarray:
    """Rician tap draw; k_db=None -> pure Rayleigh; k_db=0 dB -> equal LOS/diffuse.

    # ASSUMPTION: specular (LOS) component sits at tap 0 with uniform random
    # phase; diffuse taps are i.i.d. CN(0, p_l/(K+1)); total mean power = 1.
    """
    n = len(pdp)
    diffuse = (rng.normal(size=n) + 1j * rng.normal(size=n)) / math.sqrt(2.0)
    if k_db is None:
        return diffuse * np.sqrt(pdp)
    k_lin = 10.0 ** (k_db / 10.0)
    h = diffuse * np.sqrt(pdp / (k_lin + 1.0))
    h[0] += math.sqrt(k_lin / (k_lin + 1.0)) * np.exp(1j * rng.uniform(0.0, 2.0 * math.pi))
    return h


# --------------------------------------------------------------------------
# TX frame: Symbol 0 ZC-184 (reference) + Symbols 1..8 staggered pilots.
# --------------------------------------------------------------------------
_SYNC_CACHE: Dict[int, np.ndarray] = {}


def sync_time_symbol(root: int) -> np.ndarray:
    """Cached CP+FFT time symbol from wmas_ref.zc_sync.dl_sync_time_symbol."""
    if root not in _SYNC_CACHE:
        _SYNC_CACHE[root] = np.asarray(zs.dl_sync_time_symbol(root), dtype=complex)
    return _SYNC_CACHE[root]


def sync_grid(root: int, cfg: Config) -> np.ndarray:
    g = np.zeros(cfg.n_fft, dtype=complex)
    g[np.asarray(cfg.active_bins) % cfg.n_fft] = zs.zc_sequence(root, cfg.zc_len)
    return g


def build_frame(rng: np.random.Generator, cfg: Config, root: int
                ) -> Tuple[np.ndarray, List[np.ndarray], List[np.ndarray]]:
    """Return (tx_stream, per-symbol FFT grids, per-symbol pilot FFT indices).

    # ASSUMPTION: pilots transmit unit-power BPSK (+1); control/data SCs carry
    # random unit-power QPSK.  Only pilot values matter for estimation; data
    # loading sets the ISI power in the excess-delay stress.
    # ASSUMPTION: frame starts after guard_samples of silence (Guard 1), so
    # Symbol 0 sees no previous-frame ISI; data symbols are CP-protected only.
    """
    grids = [sync_grid(root, cfg)]
    pilot_idx = [np.asarray([], dtype=int)]
    for s in range(1, cfg.n_data_sym + 1):
        pilots, ctrl, clusters = pa.dl_partition(s)
        g = np.zeros(cfg.n_fft, dtype=complex)
        pidx = np.asarray(pilots, dtype=int) % cfg.n_fft
        g[pidx] = 1.0 + 0j
        rest = np.asarray(ctrl + [b for c in clusters for b in c], dtype=int) % cfg.n_fft
        q = rng.integers(0, 4, size=len(rest))
        g[rest] = np.exp(1j * (np.pi / 4.0 + q * (np.pi / 2.0)))
        grids.append(g)
        pilot_idx.append(pidx)
    parts = [np.zeros(cfg.guard_samples, dtype=complex)]
    parts.append(sync_time_symbol(root))
    for g in grids[1:]:
        td = np.fft.ifft(g)  # normalized IFFT, matches zc_sync convention
        parts.append(np.concatenate([td[-cfg.cp_samples:], td]))
    return np.concatenate(parts), grids, pilot_idx


def receive_frame(tx: np.ndarray, h: np.ndarray, snr_db: float,
                  rng: np.random.Generator, cfg: Config) -> np.ndarray:
    """Linear convolution + AWGN + per-symbol CP-removed FFTs (9 x n_fft).

    # ASSUMPTION: ideal 0-sample timing and zero residual CFO (dl_sync_corr
    # acquisition/AFC verified separately under M1-PHY-2 / M2-PHY-1); channel
    # static over the DL slot (block fading; coherence >> 258.75 us).
    # AWGN is referenced to unit-mean channel power so per-active-bin Es/N0
    # equals snr_db for white noise across the occupied band.
    """
    rx = np.convolve(tx, h)[:len(tx)]
    sigma_t2 = 1.0 / (cfg.n_fft * 10.0 ** (snr_db / 10.0))
    w = math.sqrt(sigma_t2 / 2.0) * (rng.normal(size=len(rx)) + 1j * rng.normal(size=len(rx)))
    rx = rx + w
    out = np.empty((cfg.n_symbols, cfg.n_fft), dtype=complex)
    for s in range(cfg.n_symbols):
        start = cfg.guard_samples + s * cfg.sym_samples + cfg.cp_samples
        out[s] = np.fft.fft(rx[start:start + cfg.n_fft])
    return out


# --------------------------------------------------------------------------
# DFT CP-windowed smoother: iterative reference parity + converged fixed point.
# --------------------------------------------------------------------------
def dft_cp_smooth_iterative(active_bins: Sequence[int], h_obs: Sequence[complex],
                            n_fft: int, n_cp: int, iters: int = REF_SMOOTHER_ITERS
                            ) -> np.ndarray:
    """Vectorized port of wmas_ref.zc_sync.dl_dft_cp_smooth (same iteration).

    Returned in the same order as ``active_bins``.  Used as the behavior
    parity anchor; the gate estimator uses the converged fixed point below.
    """
    aidx = np.asarray([b % n_fft for b in active_bins], dtype=int)
    obs = np.zeros(n_fft, dtype=complex)
    obs[aidx] = np.asarray(h_obs, dtype=complex)
    mask = np.zeros(n_fft, dtype=bool)
    mask[aidx] = True
    g = obs.copy()
    h_all = g
    for it in range(iters):
        ht = np.fft.ifft(g)
        ht[n_cp:] = 0.0
        h_all = np.fft.fft(ht)
        if it < iters - 1:
            g = np.where(mask, obs, h_all)
    return h_all[aidx]


class CpSmoother:
    """Converged CP-windowed smoother: LS fit of n_cp taps to active bins.

    This is the iters->infinity fixed point of dft_cp_smooth_iterative (the
    alternating projection converges to min_{supp(h) in [0..n_cp-1]}
    sum_active |H_obs - H|^2).  Solved in closed form via a precomputed
    pseudo-inverse because the 72 nulled DC/guard bins make the iteration
    converge as ~1/iters (iters=8 leaves ~-24 dB bias; see module docstring).
    """

    def __init__(self, active_bins: Sequence[int], n_fft: int, n_cp: int):
        self.n_fft = n_fft
        self.n_cp = n_cp
        self.active_fft = np.asarray(sorted(b % n_fft for b in active_bins), dtype=int)
        fmat = np.exp(-2j * np.pi * np.outer(np.arange(n_fft), np.arange(n_fft)) / n_fft)
        a = fmat[np.ix_(self.active_fft, np.arange(n_cp))]
        self.pinv = np.linalg.pinv(a)          # n_cp x n_active
        self.synth = fmat[:, :n_cp]            # n_fft x n_cp
        self.cond = float(np.linalg.cond(a))

    def smooth(self, obs_active: np.ndarray) -> np.ndarray:
        """obs_active ordered like self.active_fft -> full n_fft-bin estimate."""
        taps = self.pinv @ np.asarray(obs_active, dtype=complex)
        return self.synth @ taps

    def positions(self, fft_bins: Sequence[int]) -> np.ndarray:
        return np.searchsorted(self.active_fft, np.asarray(fft_bins, dtype=int))


def estimate_frame(y: np.ndarray, grids: List[np.ndarray], pilot_idx: List[np.ndarray],
                   smoother: CpSmoother, cfg: Config, alpha: float = PILOT_EMA_ALPHA
                   ) -> Dict[str, np.ndarray]:
    """Two-stage beltpack estimator over one frame.

    Stage 1: Symbol 0 full-band ZC LS -> converged CP-windowed smoothing.
    Stage 2: per data symbol, EMA-blend fresh pilot LS into the active-bin
    observation vector and re-solve the CP-windowed fit (blend weight alpha
    is an ASSUMPTION; the stagger schedule itself is repo behavior).
    """
    aidx = smoother.active_fft
    ls0 = y[0][aidx] * np.conj(grids[0][aidx])  # |ZC|=1 -> conj multiply
    h0 = smoother.smooth(ls0)
    obs = h0[aidx].copy()
    traj = [h0]
    for s in range(1, cfg.n_symbols):
        pidx = pilot_idx[s]
        z = y[s][pidx] / grids[s][pidx]
        pos = smoother.positions(pidx)
        obs[pos] = (1.0 - alpha) * obs[pos] + alpha * z
        hs = smoother.smooth(obs)
        obs = hs[aidx].copy()
        traj.append(hs)
    return {"raw_ls0": ls0, "sym0": h0, "refined": traj[-1],
            "trajectory": np.stack(traj)}


def nmse_linear(est: np.ndarray, true: np.ndarray) -> float:
    den = float(np.sum(np.abs(true) ** 2))
    return float(np.sum(np.abs(est - true) ** 2) / max(den, 1e-300))


def nmse_db(est: np.ndarray, true: np.ndarray) -> float:
    return 10.0 * math.log10(max(nmse_linear(est, true), 1e-30))


def _energy_nmse_db(num: float, den: float) -> float:
    return 10.0 * math.log10(max(num / max(den, 1e-300), 1e-30))


# --------------------------------------------------------------------------
# Scenarios.
# --------------------------------------------------------------------------
@dataclass
class Scenario:
    name: str
    tau_ns: float
    snr_db: float
    k_db: Optional[float]
    region: str          # in_gate | beyond_gate | stress
    expected_pass: Optional[bool]


def scenario_list(cfg: Config) -> List[Scenario]:
    taus = sorted(set(tuple(cfg.tau_grid_ns) + (cfg.gate_tau_max_ns,)))
    snrs = [cfg.snr_low_db] if cfg.quick else [cfg.snr_low_db, cfg.snr_nominal_db]
    out: List[Scenario] = []
    for tau in taus:
        region = "in_gate" if tau <= cfg.gate_tau_max_ns else "beyond_gate"
        for snr in snrs:
            out.append(Scenario(f"tau{tau:g}ns_snr{snr:g}dB_K0", tau, snr, K_GATE_DB,
                                region, True if region == "in_gate" else None))
    out.append(Scenario(f"tau{cfg.stress_tau_ns:g}ns_snr{cfg.snr_nominal_db:g}dB_K0_stress",
                        cfg.stress_tau_ns, cfg.snr_nominal_db, K_GATE_DB, "stress", False))
    if not cfg.quick:
        out.append(Scenario(f"tau{cfg.gate_tau_max_ns:g}ns_snr{cfg.snr_nominal_db:g}dB_Knom",
                            cfg.gate_tau_max_ns, cfg.snr_nominal_db, cfg.k_nominal_db,
                            "in_gate", True))
        out.append(Scenario(f"tau{cfg.gate_tau_max_ns:g}ns_snr{cfg.snr_nominal_db:g}dB_rayleigh",
                            cfg.gate_tau_max_ns, cfg.snr_nominal_db, None, "in_gate", True))
    return out


def run_scenario(scen: Scenario, cfg: Config, smoother: CpSmoother,
                 scen_idx: int = 0, trials: Optional[int] = None) -> dict:
    n_trials = cfg.trials if trials is None else trials
    pdp, info = make_pdp(scen.tau_ns, cfg.ts_ns, cfg.cp_samples,
                         cfg.pdp_tail_eps, cfg.pdp_max_taps)
    # ASSUMPTION: gate metric = energy-weighted ensemble NMSE (total error
    # energy / total channel energy over trials x active bins).  Per-trial
    # ratios are kept only for worst/p95 diagnostics: at tau=25 ns (near-flat
    # fading) per-trial ratios have deep-fade heavy tails that would make a
    # mean-of-ratios ensemble seed-sensitive.
    raw_num = s0_num = ref_num = den_total = 0.0
    traj_num = np.zeros(cfg.n_symbols)
    ref_trials: List[float] = []
    aidx = smoother.active_fft
    for t in range(n_trials):
        rng = np.random.default_rng([cfg.seed, scen_idx, t])
        h = draw_channel(pdp, scen.k_db, rng)
        h_true = np.fft.fft(h, cfg.n_fft)[aidx]
        den_total += float(np.sum(np.abs(h_true) ** 2))
        root = cfg.zc_roots[t % len(cfg.zc_roots)]
        tx, grids, pilot_idx = build_frame(rng, cfg, root)
        y = receive_frame(tx, h, scen.snr_db, rng, cfg)
        est = estimate_frame(y, grids, pilot_idx, smoother, cfg, cfg.ema_alpha)
        raw_num += float(np.sum(np.abs(est["raw_ls0"] - h_true) ** 2))
        s0_num += float(np.sum(np.abs(est["sym0"][aidx] - h_true) ** 2))
        ref_num += float(np.sum(np.abs(est["refined"][aidx] - h_true) ** 2))
        ref_trials.append(nmse_linear(est["refined"][aidx], h_true))
        for i in range(cfg.n_symbols):
            traj_num[i] += float(np.sum(np.abs(est["trajectory"][i][aidx] - h_true) ** 2))
    raw_db = _energy_nmse_db(raw_num, den_total)
    s0_db = _energy_nmse_db(s0_num, den_total)
    refined_db = _energy_nmse_db(ref_num, den_total)
    gate_pass = bool(refined_db <= cfg.gate_nmse_db)
    if scen.expected_pass is None:
        verdict = "PASS" if gate_pass else "FAIL"
    else:
        verdict = "PASS" if gate_pass == scen.expected_pass else "FAIL"
    return {
        "scenario": scen.name,
        "tau_rms_ns_nominal": scen.tau_ns,
        "tau_rms_ns_realized": round(info["tau_rms_ns_realized"], 2),
        "n_taps": info["n_taps"],
        "pdp_power_beyond_cp": round(info["pdp_power_beyond_cp"], 6),
        "k_db": "rayleigh" if scen.k_db is None else scen.k_db,
        "snr_db": scen.snr_db,
        "region": scen.region,
        "trials": n_trials,
        "nmse_raw_ls_db": round(raw_db, 3),
        "nmse_sym0_db": round(s0_db, 3),
        "nmse_refined_db": round(refined_db, 3),
        "nmse_refined_p95_db": round(10.0 * math.log10(max(float(np.percentile(ref_trials, 95)), 1e-30)), 3),
        "nmse_refined_worst_db": round(10.0 * math.log10(max(ref_trials)), 3),
        "smoothing_gain_db": round(raw_db - s0_db, 3),
        "refinement_gain_db": round(s0_db - refined_db, 3),
        "gate_db": cfg.gate_nmse_db,
        "gate_pass": gate_pass,
        "expected_pass": scen.expected_pass,
        "verdict": verdict,
        "nmse_trajectory_db": [round(_energy_nmse_db(x, den_total), 3) for x in traj_num],
    }


def collect_rows(cfg: Config, smoother: CpSmoother) -> List[dict]:
    return [run_scenario(sc, cfg, smoother, i)
            for i, sc in enumerate(scenario_list(cfg))]


def reference_parity_err(cfg: Config) -> float:
    """Max abs deviation of the vectorized iteration vs the frozen reference."""
    rng = np.random.default_rng([cfg.seed, 900001])
    obs = (rng.normal(size=len(cfg.active_bins)) + 1j * rng.normal(size=len(cfg.active_bins)))
    ref = zs.dl_dft_cp_smooth(cfg.active_bins, list(obs), iters=REF_SMOOTHER_ITERS)
    mine = dft_cp_smooth_iterative(cfg.active_bins, obs, cfg.n_fft, cfg.cp_samples,
                                   REF_SMOOTHER_ITERS)
    return float(np.max(np.abs(np.asarray(ref) - mine)))


def build_payload(cfg: Config, p: ParamStore, rows: List[dict],
                  smoother: CpSmoother, parity_err: float) -> dict:
    in_gate = [r for r in rows if r["region"] == "in_gate"]
    stress = [r for r in rows if r["region"] == "stress"]
    brief250 = [r for r in rows if r["tau_rms_ns_nominal"] == 250.0
                and r["k_db"] == K_GATE_DB and r["snr_db"] == cfg.snr_nominal_db]
    gate_tau_row = [r for r in rows if r["tau_rms_ns_nominal"] == cfg.gate_tau_max_ns
                    and r["k_db"] == K_GATE_DB and r["snr_db"] == cfg.snr_nominal_db]
    in_gate_pass = all(r["gate_pass"] for r in in_gate)
    stress_fail = all(not r["gate_pass"] for r in stress)
    gain_ok = all(r["smoothing_gain_db"] > 0.0 for r in in_gate)
    overall = bool(in_gate_pass and stress_fail and gain_ok and cfg.fallback_count == 0)
    claim_delta = (gate_tau_row[0]["nmse_refined_db"] - cfg.nmse_claim_200ns_db
                   if gate_tau_row else None)
    return {
        "tool": "sim_dl_ch_est_cp_smoother",
        "gate_ids": ["M2-PHY-1", "SR-1"],
        "seed": cfg.seed, "trials": cfg.trials, "quick": cfg.quick,
        "fallback_count": cfg.fallback_count,
        "yaml_fallbacks": cfg.fallback_count,
        "reuse": {
            "zc_sequence": "wmas_ref.zc_sync.zc_sequence",
            "dl_sync_time_symbol": "wmas_ref.zc_sync.dl_sync_time_symbol",
            "dl_dft_cp_smooth_parity": "wmas_ref.zc_sync.dl_dft_cp_smooth",
            "dl_pilots_for_symbol": "wmas_ref.phy_alloc.dl_pilots_for_symbol",
            "dl_partition": "wmas_ref.phy_alloc.dl_partition",
            "iterative_parity_iters": REF_SMOOTHER_ITERS,
            "iterative_parity_max_abs_err": parity_err,
            "smoother_ls_condition_number": round(smoother.cond, 6),
        },
        "numerology": {
            "fft_n": cfg.n_fft, "cp_samples": cfg.cp_samples,
            "sym_samples": cfg.sym_samples, "guard_samples": cfg.guard_samples,
            "f_s": cfg.f_s, "scs": cfg.scs, "zc_len": cfg.zc_len,
            "zc_roots": list(cfg.zc_roots), "n_sym_dl_data": cfg.n_data_sym,
            "dl_pilot_stagger_step": cfg.stagger_step,
            "active_bins": [cfg.active_bins[0], cfg.active_bins[-1]],
        },
        "gates": {
            "dl_nmse_gate_db": cfg.gate_nmse_db,
            "dl_est_tau_rms_max_ns": cfg.gate_tau_max_ns,
            "k_gate_db": K_GATE_DB,
            "snr_nominal_db": cfg.snr_nominal_db,
            "dl_est_nmse_200ns_k0_db_claim": cfg.nmse_claim_200ns_db,
        },
        "brief_discrepancies": [
            {"item": "dl_pilot_stagger_step", "brief": 3, "repo": cfg.stagger_step,
             "source": "params/phy_numerology.yaml (ECO v6.3-rev1.4)",
             "resolution": "params win (AGENTS.md); brief value is stale; ECO required to change"},
            {"item": "dl_nmse_gate_db", "brief": -24.0, "repo": cfg.gate_nmse_db,
             "source": "params/link_budget.yaml (B §10 SR-1)",
             "resolution": "params win (AGENTS.md); brief value is stale; ECO required to change"},
            {"item": "dl_est_tau_rms_max_ns", "brief": 250.0, "repo": cfg.gate_tau_max_ns,
             "source": "params/link_budget.yaml (B §10 / E M3-RF-1)",
             "resolution": "params win (AGENTS.md); 250 ns kept as beyond-gate stress row"},
            {"item": "n_fft key name", "brief": "n_fft", "repo": "fft_n",
             "source": "params/phy_numerology.yaml",
             "resolution": "repo key fft_n used; no fallback"},
        ],
        "assumptions": {
            "pdp": "sample-spaced exponential PDP, -30 dB tail truncation, renormalized",
            "pdp_tail_eps": cfg.pdp_tail_eps,
            "pdp_max_taps": cfg.pdp_max_taps,
            "rician_specular": "LOS at tap 0, uniform random phase; K=0 dB gate per E §2",
            "tau_grid_ns": list(cfg.tau_grid_ns),
            "stress_tau_ns": cfg.stress_tau_ns,
            "snr_low_db": cfg.snr_low_db,
            "pilot_values": "unit-power BPSK (+1)",
            "data_loading": "random unit-power QPSK on control/data SCs",
            "pilot_ema_alpha": cfg.ema_alpha,
            "timing_cfo": "ideal 0-sample timing, zero residual CFO (verified under M1-PHY-2)",
            "fading": "block-static channel over the DL slot",
            "gate_metric": "energy-weighted ensemble NMSE (sum error energy / sum channel energy over trials x active bins); per-trial worst/p95 are diagnostics",
            "frame_guard": "guard_samples of silence before Symbol 0 (Guard 1)",
            "smoother": "converged fixed point of zc_sync.dl_dft_cp_smooth (closed-form LS)",
        },
        "param_provenance": p.provenance(),
        "rows": rows,
        "summary": {
            "overall_pass": overall,
            "in_gate_rows": len(in_gate),
            "in_gate_pass": bool(in_gate_pass),
            "stress_rows": len(stress),
            "stress_fail_as_expected": bool(stress_fail),
            "smoothing_gain_positive_in_gate": bool(gain_ok),
            "min_smoothing_gain_db_in_gate": min((r["smoothing_gain_db"] for r in in_gate),
                                                 default=None),
            "brief_tau_250ns_k0_nominal_pass": bool(brief250[0]["gate_pass"]) if brief250 else None,
            "nmse_at_gate_tau_nominal_db": gate_tau_row[0]["nmse_refined_db"] if gate_tau_row else None,
            "nmse_claim_delta_db": round(claim_delta, 3) if claim_delta is not None else None,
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
        "# M2-PHY-1 / SR-1 DL Channel-Estimation & DFT CP-Windowed Smoother Report",
        "",
        f"Tool: `{payload['tool']}` | seed={payload['seed']} | trials={payload['trials']} "
        f"| quick={payload['quick']} | fallback_count={payload['fallback_count']}",
        "",
        f"**Overall verdict: {verdict}** "
        f"(in-gate rows pass: {s['in_gate_pass']}, excess-delay stress fails as expected: "
        f"{s['stress_fail_as_expected']}, CP smoothing gain positive: "
        f"{s['smoothing_gain_positive_in_gate']}).",
        "",
        "## Gates (loaded from params/*.yaml, zero fallbacks)",
        "",
        f"- NMSE gate `dl_nmse_gate_db` = **{g['dl_nmse_gate_db']} dB** (B §10 SR-1 / E §2 M2-PHY-1)",
        f"- Delay-spread gate `dl_est_tau_rms_max_ns` = **{g['dl_est_tau_rms_max_ns']} ns** at K = {g['k_gate_db']} dB",
        f"- Nominal SNR `dl_snr_nominal_db` = {g['snr_nominal_db']} dB; repo NMSE claim "
        f"`dl_est_nmse_200ns_k0_db` = {g['dl_est_nmse_200ns_k0_db_claim']} dB",
        f"- Measured refined NMSE at gate tau / nominal SNR: **{s['nmse_at_gate_tau_nominal_db']} dB** "
        f"(delta vs repo claim: {s['nmse_claim_delta_db']} dB)",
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
        "NMSE in dB over active bins +-1..+-92, energy-weighted ensemble over trials; gate "
        "applies to in-gate rows (tau <= gate max). Stress rows must FAIL the gate.",
        "",
        "| Scenario | tau nom/real (ns) | K | SNR dB | raw LS | Sym0 CP | refined | worst | "
        "gain dB | region | gate pass | verdict |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in payload["rows"]:
        lines.append(
            f"| {r['scenario']} | {r['tau_rms_ns_nominal']:g}/{r['tau_rms_ns_realized']:g} "
            f"| {r['k_db']} | {r['snr_db']:g} | {r['nmse_raw_ls_db']} | {r['nmse_sym0_db']} "
            f"| {r['nmse_refined_db']} | {r['nmse_refined_worst_db']} | {r['smoothing_gain_db']} "
            f"| {r['region']} | {r['gate_pass']} | {r['verdict']} |")
    lines += [
        "",
        "## Reuse & parity",
        "",
        f"- Iterative smoother parity vs `wmas_ref.zc_sync.dl_dft_cp_smooth` "
        f"(iters={payload['reuse']['iterative_parity_iters']}): max abs err = "
        f"{payload['reuse']['iterative_parity_max_abs_err']:.3e}",
        f"- CP-tap LS condition number: {payload['reuse']['smoother_ls_condition_number']}",
        "- Gate estimator = converged (iters->inf) fixed point of the reference iteration, "
        "solved in closed form; iters=8 leaves a ~-24 dB extrapolation bias floor.",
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
        "python -m py_compile tools/sim_dl_ch_est_cp_smoother.py reference/tests/test_sim_dl_ch_est_cp_smoother.py",
        "python -m unittest reference/tests/test_sim_dl_ch_est_cp_smoother.py -v",
        "python tools/sim_dl_ch_est_cp_smoother.py --trials 200 --seed 42 "
        "--out-json build/dl_ch_est_cp_smoother_report.json --out-md build/dl_ch_est_cp_smoother_report.md",
        fence,
        "",
    ]
    with open(path, "w", encoding="utf-8") as f:
        f.write(chr(10).join(lines))


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="M2-PHY-1 / SR-1 DL channel-estimation & DFT CP-windowed smoother simulator")
    ap.add_argument("--trials", type=int, default=200, help="Monte-Carlo trials per scenario")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--quick", action="store_true",
                    help="reduced tau/SNR grid and K=0-only rows (fast smoke runs)")
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    args = ap.parse_args(argv)

    p = ParamStore(ROOT)
    cfg = build_config(p, args.seed, args.trials, args.quick)
    smoother = CpSmoother(cfg.active_bins, cfg.n_fft, cfg.cp_samples)
    parity = reference_parity_err(cfg)
    if parity > 1e-9:
        raise ValueError(f"iterative smoother deviates from reference: {parity}")
    rows = collect_rows(cfg, smoother)
    payload = build_payload(cfg, p, rows, smoother, parity)
    if args.out_json:
        write_json(payload, args.out_json)
    if args.out_md:
        write_md(payload, args.out_md)
    s = payload["summary"]
    print(f"[dl-ch-est] seed={cfg.seed} trials={cfg.trials} quick={cfg.quick} "
          f"rows={len(rows)} fallback_count={cfg.fallback_count} "
          f"gate={cfg.gate_nmse_db} dB up to {cfg.gate_tau_max_ns:g} ns K=0 dB")
    print(f"[dl-ch-est] in_gate_pass={s['in_gate_pass']} "
          f"stress_fail_as_expected={s['stress_fail_as_expected']} "
          f"min_smoothing_gain_db={s['min_smoothing_gain_db_in_gate']} "
          f"nmse@gate_tau={s['nmse_at_gate_tau_nominal_db']} dB "
          f"(repo claim {cfg.nmse_claim_200ns_db} dB, delta {s['nmse_claim_delta_db']} dB)")
    print(f"[dl-ch-est] reference parity max abs err={parity:.3e} "
          f"-> overall {'PASS' if s['overall_pass'] else 'FAIL'}")
    if args.out_json:
        print(f"[dl-ch-est] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[dl-ch-est] wrote MD: {args.out_md}")
    return 0 if s["overall_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
