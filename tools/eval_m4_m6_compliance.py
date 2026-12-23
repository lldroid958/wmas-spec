#!/usr/bin/env python3
"""M4 / M6 live link-matrix, D2 venue B_c sounding & regulatory compliance evaluator.

Covers the M4 hardware bring-up and M6 WMAS Workbench verification intent of
``spec/sections/e-verification.adoc`` §5-6 against the normative anchors in
``spec/sections/a-system.adoc`` (RQ-14/15/16, D2, D4, RK-7, A §5/§7):

* **D2 venue sounding** - per-link RMS delay spread ``tau_rms`` gated against
  ``dl_est_tau_rms_max_ns`` and coherence bandwidth ``B_c ~= 1 / (5 tau_rms)``.
* **M4 closed-loop control** - D4 UL power-control slew (``>= ul_pc_slew_db_per_s``)
  and static error (``< ul_pc_deadband_db``), UL timing-advance tracking
  (``<= +/- ta_tracking_error_samples``), and Regime-1 TDD turnaround relock
  (``<= turnaround_relock_us`` inside the ``guard_us`` guard).  A directed
  Regime 1/2/3 sweep exercises the A §7 three-regime TDD policy.
* **Regulatory / RK-7** - UHF EIRP (``<= uhf_eirp_dbm``, IMDA TS SRD 27d),
  2.4 GHz mesh EIRP (``<= ctrl_24ghz_eirp_dbm``, RQ-16), UHF band-edge compliance
  (RQ-14), and the RK-7 4th-harmonic advisory for 614-620.875 MHz carriers whose
  4th harmonic (2456-2483.5 MHz) lands in the 2.4 GHz ISM band.
* **M6 live link matrix** - per-link PASS/FAIL aggregation across a simulated
  multi-beltpack/mic show plus a working-set spectrum scan.

Every numeric anchor is read from ``params/*.yaml`` by a strict flow-dict loader
with **zero silent fallbacks** (``fallback_count == 0``); a missing key or an
unparseable line raises.  Anything the spec does not state is tagged
``# ASSUMPTION:`` at its definition and echoed into the JSON / Markdown reports.
stdlib + numpy only.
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

_PARAM_FILES = ("system_requirements.yaml", "link_budget.yaml", "phy_ctrl_ta.yaml",
                "phy_numerology.yaml", "latency_budget.yaml")

REQUIRED_PARAMS = (
    # regulatory / frequency bounds (system_requirements.yaml)
    "uhf_low_mhz", "uhf_high_mhz", "uhf_erp_dbm", "uhf_eirp_dbm", "dipole_gain_dbi",
    "ctrl_band_ghz", "ctrl_24ghz_eirp_dbm", "n_mic_channels",
    # link / estimator gates (link_budget.yaml)
    "dl_est_tau_rms_max_ns", "dl_nmse_gate_db", "ul_erp_dbm", "ul_eirp_dbm",
    # D4 power control + TA (phy_ctrl_ta.yaml)
    "ul_pc_slew_db_per_s", "ul_pc_target_dbm", "ul_pc_deadband_db", "ul_pc_range_db",
    "ul_pc_min_erp_dbm", "ta_tracking_error_samples", "ta_sample_ns",
    # TDD timing / numerology (phy_numerology.yaml)
    "turnaround_relock_us", "guard_us", "occupied_bw_mhz", "tv_channel_mhz",
    "scs", "cluster_size_dl", "n_pairs_nominal", "n_mics", "frames_per_s",
    # A §7 regime concealment bounds (latency_budget.yaml)
    "microfade_min_ms", "microfade_max_ms", "emergency_mute_min_ms",
    "emergency_mute_max_ms",
)

# ===========================================================================
# Strict params/*.yaml flow-dict loader (no silent fallbacks).
# ===========================================================================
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
            raise ValueError(f"malformed flow-dict field {kv!r}")
        k, v = kv.split(":", 1)
        d[k.strip()] = _parse_scalar(v)
    return name, d

class ParamStore:
    """Flat param namespace with provenance and a loud fallback counter.

    ``get`` raises ``KeyError`` on a missing key; there is no default path.
    Any non-comment line that is not a ``name: {value: ...}`` entry raises
    ``ValueError`` instead of being skipped, so ``fallback_count`` can only
    ever be 0 in a successful run.
    """

    def __init__(self, root: str = ROOT):
        self.root = root
        self.entries: Dict[str, dict] = {}
        self.fallback_count = 0
        self.files: Tuple[str, ...] = _PARAM_FILES
        for fn in _PARAM_FILES:
            path = os.path.join(root, "params", fn)
            with open(path, encoding="utf-8") as f:
                for lineno, line in enumerate(f, 1):
                    s = line.strip()
                    if not s or s.startswith("#") or s in ("---", "..."):
                        continue
                    parsed = _parse_flow_line(line)
                    if parsed is None:
                        raise ValueError(
                            f"{fn}:{lineno}: unparseable parameter line (no silent "
                            f"fallback allowed): {s!r}")
                    name, d = parsed
                    if "value" not in d:
                        raise ValueError(f"{fn}:{lineno}: '{name}' has no 'value' key")
                    if name in self.entries:
                        raise ValueError(f"duplicate parameter '{name}' in {fn}")
                    d["file"] = fn
                    self.entries[name] = d

    def get(self, name: str):
        if name in self.entries:
            return self.entries[name]["value"]
        self.fallback_count += 1
        raise KeyError(f"required parameter '{name}' not found in params/*.yaml")

    def require(self, names: Sequence[str]) -> None:
        missing = [n for n in names if n not in self.entries]
        if missing:
            self.fallback_count += len(missing)
            raise KeyError("missing required params: " + ", ".join(missing))

    def provenance(self) -> Dict[str, dict]:
        return {n: {"value": e["value"], "unit": e.get("unit"),
                    "file": e["file"], "spec": e.get("spec")}
                for n, e in sorted(self.entries.items())}

# ===========================================================================
# Repo-derived configuration (params win on values; cross-checks catch defects).
# ===========================================================================
@dataclass(frozen=True)
class ComplianceConfig:
    uhf_low_mhz: float
    uhf_high_mhz: float
    occupied_bw_mhz: float
    tv_channel_mhz: float
    uhf_erp_dbm: float
    uhf_eirp_dbm: float
    dipole_gain_dbi: float
    ul_erp_dbm: float
    ul_eirp_dbm: float
    ctrl_band_ghz: float
    ctrl_24ghz_eirp_dbm: float
    dl_est_tau_rms_max_ns: float
    dl_nmse_gate_db: float
    ul_pc_slew_db_per_s: float
    ul_pc_target_dbm: float
    ul_pc_deadband_db: float
    ul_pc_range_db: float
    ul_pc_min_erp_dbm: float
    ta_tracking_error_samples: float
    ta_sample_ns: float
    turnaround_relock_us: float
    guard_us: float
    microfade_min_ms: float
    microfade_max_ms: float
    emergency_mute_min_ms: float
    emergency_mute_max_ms: float
    scs_hz: float
    cluster_size_dl: int
    n_pairs_nominal: int
    n_mics: int
    frames_per_s: int
    fallback_count: int = 0

    @property
    def cluster_bw_khz(self) -> float:
        return self.scs_hz * self.cluster_size_dl / 1000.0

def build_config(p: ParamStore) -> ComplianceConfig:
    g = p.get
    uhf_erp = float(g("uhf_erp_dbm"))
    uhf_eirp = float(g("uhf_eirp_dbm"))
    gain = float(g("dipole_gain_dbi"))
    ul_erp = float(g("ul_erp_dbm"))
    ul_eirp = float(g("ul_eirp_dbm"))
    pc_range = float(g("ul_pc_range_db"))
    pc_min_erp = float(g("ul_pc_min_erp_dbm"))
    relock = float(g("turnaround_relock_us"))
    guard = float(g("guard_us"))
    # Params-defect guards (AGENTS.md: layers must agree; never resolve silently).
    if abs(uhf_eirp - (uhf_erp + gain)) > 1e-6:
        raise ValueError("uhf_eirp_dbm != uhf_erp_dbm + dipole_gain_dbi (params defect)")
    if abs(ul_eirp - (ul_erp + gain)) > 1e-6:
        raise ValueError("ul_eirp_dbm != ul_erp_dbm + dipole_gain_dbi (params defect)")
    if abs(pc_min_erp - (ul_erp - pc_range)) > 1e-6:
        raise ValueError("ul_pc_min_erp_dbm != ul_erp_dbm - ul_pc_range_db (params defect)")
    if not relock < guard:
        raise ValueError("turnaround_relock_us must fit inside guard_us (A §5 defect)")
    if float(g("dl_est_tau_rms_max_ns")) <= 0:
        raise ValueError("dl_est_tau_rms_max_ns must be positive")
    return ComplianceConfig(
        uhf_low_mhz=float(g("uhf_low_mhz")), uhf_high_mhz=float(g("uhf_high_mhz")),
        occupied_bw_mhz=float(g("occupied_bw_mhz")), tv_channel_mhz=float(g("tv_channel_mhz")),
        uhf_erp_dbm=uhf_erp, uhf_eirp_dbm=uhf_eirp, dipole_gain_dbi=gain,
        ul_erp_dbm=ul_erp, ul_eirp_dbm=ul_eirp,
        ctrl_band_ghz=float(g("ctrl_band_ghz")),
        ctrl_24ghz_eirp_dbm=float(g("ctrl_24ghz_eirp_dbm")),
        dl_est_tau_rms_max_ns=float(g("dl_est_tau_rms_max_ns")),
        dl_nmse_gate_db=float(g("dl_nmse_gate_db")),
        ul_pc_slew_db_per_s=float(g("ul_pc_slew_db_per_s")),
        ul_pc_target_dbm=float(g("ul_pc_target_dbm")),
        ul_pc_deadband_db=float(g("ul_pc_deadband_db")),
        ul_pc_range_db=pc_range, ul_pc_min_erp_dbm=pc_min_erp,
        ta_tracking_error_samples=float(g("ta_tracking_error_samples")),
        ta_sample_ns=float(g("ta_sample_ns")),
        turnaround_relock_us=relock, guard_us=guard,
        microfade_min_ms=float(g("microfade_min_ms")),
        microfade_max_ms=float(g("microfade_max_ms")),
        emergency_mute_min_ms=float(g("emergency_mute_min_ms")),
        emergency_mute_max_ms=float(g("emergency_mute_max_ms")),
        scs_hz=float(g("scs")), cluster_size_dl=int(g("cluster_size_dl")),
        n_pairs_nominal=int(g("n_pairs_nominal")), n_mics=int(g("n_mics")),
        frames_per_s=int(g("frames_per_s")), fallback_count=p.fallback_count)

# ===========================================================================
# RK-7 4th-harmonic advisory and the UHF working-set spectrum scan.
# ===========================================================================
# ASSUMPTION: 2.4 GHz ISM band edges = 2400.0-2483.5 MHz (global ISM allocation;
# params/ fixes no ISM-edge numbers).  RK-7 (A §12) cites the 614-620.875 MHz
# UHF span whose 4th harmonic (2456-2483.5 MHz) lands in this band.
ISM_LOW_MHZ = 2400.0
ISM_HIGH_MHZ = 2483.5
# ASSUMPTION: RK-7 harmonic order = 4 (A §12 risk register: "4th harmonic").
HARMONIC_ORDER = 4

def rk7_fourth_harmonic_overlap(f_mhz: float,
                                ism_low_mhz: float = ISM_LOW_MHZ,
                                ism_high_mhz: float = ISM_HIGH_MHZ,
                                order: int = HARMONIC_ORDER) -> bool:
    """True iff the ``order``-th harmonic of ``f_mhz`` falls inside the ISM band."""
    h = order * float(f_mhz)
    return ism_low_mhz <= h <= ism_high_mhz

def rk7_affected_range(cfg: ComplianceConfig) -> Tuple[float, float]:
    """UHF carrier range whose 4th harmonic overlaps 2.4 GHz ISM, clipped to band."""
    lo = max(cfg.uhf_low_mhz, ISM_LOW_MHZ / HARMONIC_ORDER)
    hi = min(cfg.uhf_high_mhz, ISM_HIGH_MHZ / HARMONIC_ORDER)
    return lo, hi

def working_set_carriers(cfg: ComplianceConfig) -> List[float]:
    """Candidate UHF carrier centres on the TV raster that fit the occupied BW.

    # ASSUMPTION: working-set carriers sit on the ``tv_channel_mhz`` (8 MHz) TV
    # raster aligned to ``uhf_low_mhz``; params/ fixes the band and the 6.90 MHz
    # occupied BW but not the carrier raster.  Each centre keeps the full
    # occupied bandwidth inside [uhf_low_mhz, uhf_high_mhz] (RQ-14 band edges).
    """
    half = cfg.occupied_bw_mhz / 2.0
    carriers: List[float] = []
    k = 0
    while True:
        c = cfg.uhf_low_mhz + cfg.tv_channel_mhz / 2.0 + k * cfg.tv_channel_mhz
        if c - half < cfg.uhf_low_mhz - 1e-9:
            k += 1
            continue
        if c + half > cfg.uhf_high_mhz + 1e-9:
            break
        carriers.append(round(c, 6))
        k += 1
        if k > 10000:
            break
    return carriers

# ===========================================================================
# Synthetic bench telemetry (nominal show) and the per-link gate evaluator.
# ===========================================================================
GATE_NAMES = ("D2_TAU_RMS", "D4_PC_SLEW", "D4_PC_STATIC_ERR", "TA_TRACK",
              "TDD_RELOCK", "UHF_BAND", "UHF_EIRP", "MESH_EIRP", "DL_NMSE")

def generate_show(n_links: int, seed: int, cfg: ComplianceConfig) -> List[dict]:
    """Deterministic nominal multi-beltpack/mic show telemetry.

    # ASSUMPTION: the workbench distributes links round-robin across the
    # working-set carriers (the normative single-carrier TDD mode is the
    # one-carrier special case).  Fleet = n_pairs_nominal beltpack links +
    # n_mics mic links when n_links == n_pairs_nominal + n_mics (default 16).
    # ASSUMPTION: nominal synthetic bench margins below - venue tau_rms uniform
    # 30..160 ns (< 200 ns gate); PC slew 1.2..2.0x the 20 dB/s floor; static PC
    # error +/-0.5 dB (< 1 dB deadband); TA error +/-0.6 sample (< 1 sample);
    # Regime-1 turnaround 0.3..0.8x the 25 us relock ceiling; UHF EIRP 1..4 dB
    # and mesh EIRP 1..5 dB below their limits; DL estimator NMSE -45..-36 dB
    # (< -33 dB SR-1 gate).  All links start in Regime 1 (steady-state TDD).
    """
    if n_links < 1:
        raise ValueError("n_links must be >= 1")
    carriers = working_set_carriers(cfg)
    if not carriers:
        raise ValueError("no working-set carriers fit the UHF band (params defect)")
    rng = np.random.default_rng(seed)
    n_mic = min(cfg.n_mics, n_links)
    n_bp = n_links - n_mic
    tau_max = cfg.dl_est_tau_rms_max_ns
    show: List[dict] = []
    for i in range(n_links):
        link_type = "beltpack" if i < n_bp else "mic"
        tau = float(rng.uniform(30.0, 0.8 * tau_max))
        slew = float(rng.uniform(1.2 * cfg.ul_pc_slew_db_per_s,
                                 2.0 * cfg.ul_pc_slew_db_per_s))
        err = float(rng.uniform(-0.5 * cfg.ul_pc_deadband_db,
                                0.5 * cfg.ul_pc_deadband_db))
        ta = float(rng.uniform(-0.6 * cfg.ta_tracking_error_samples,
                               0.6 * cfg.ta_tracking_error_samples))
        turn = float(rng.uniform(0.3 * cfg.turnaround_relock_us,
                                 0.8 * cfg.turnaround_relock_us))
        uhf_eirp = cfg.uhf_eirp_dbm - float(rng.uniform(1.0, 4.0))
        mesh_eirp = cfg.ctrl_24ghz_eirp_dbm - float(rng.uniform(1.0, 5.0))
        nmse = float(rng.uniform(-45.0, -36.0))
        show.append({
            "link_id": i,
            "link_type": link_type,
            "regime": 1,
            "uhf_channel_mhz": carriers[i % len(carriers)],
            "tau_rms_ns": round(tau, 4),
            "pc_slew_db_per_s": round(slew, 4),
            "pc_static_err_db": round(err, 4),
            "ta_error_samples": round(ta, 4),
            "turnaround_us": round(turn, 4),
            "uhf_eirp_dbm": round(uhf_eirp, 4),
            "mesh_eirp_dbm": round(mesh_eirp, 4),
            "dl_nmse_db": round(nmse, 4),
        })
    return show

def coherence_bandwidth_khz(tau_rms_ns: float) -> float:
    """B_c ~= 1 / (5 tau_rms), the classical 0.5-correlation approximation.

    # ASSUMPTION: B_c = 1 / (5 * tau_rms) (0.5-correlation rule of thumb); the
    # spec gates tau_rms directly (dl_est_tau_rms_max_ns) and fixes no B_c formula.
    """
    if tau_rms_ns <= 0:
        raise ValueError("tau_rms_ns must be positive")
    return 2.0e5 / tau_rms_ns  # 1/(5*tau_ns*1e-9) Hz -> /1e3 kHz

def _verdict(ok: bool) -> str:
    return "PASS" if ok else "FAIL"

def evaluate_link(link: dict, cfg: ComplianceConfig) -> dict:
    f = float(link["uhf_channel_mhz"])
    tau = float(link["tau_rms_ns"])
    half = cfg.occupied_bw_mhz / 2.0
    regime = int(link.get("regime", 1))
    gates = {
        "D2_TAU_RMS": _verdict(tau <= cfg.dl_est_tau_rms_max_ns),
        "D4_PC_SLEW": _verdict(float(link["pc_slew_db_per_s"]) >= cfg.ul_pc_slew_db_per_s),
        "D4_PC_STATIC_ERR": _verdict(abs(float(link["pc_static_err_db"])) < cfg.ul_pc_deadband_db),
        "TA_TRACK": _verdict(abs(float(link["ta_error_samples"])) <= cfg.ta_tracking_error_samples),
        "UHF_BAND": _verdict(f - half >= cfg.uhf_low_mhz - 1e-6
                             and f + half <= cfg.uhf_high_mhz + 1e-6),
        "UHF_EIRP": _verdict(float(link["uhf_eirp_dbm"]) <= cfg.uhf_eirp_dbm),
        "MESH_EIRP": _verdict(float(link["mesh_eirp_dbm"]) <= cfg.ctrl_24ghz_eirp_dbm),
        "DL_NMSE": _verdict(float(link["dl_nmse_db"]) <= cfg.dl_nmse_gate_db),
    }
    # Regime-1 TDD turnaround is the only gated regime (A §5/§7); Regimes 2/3
    # are frame-level hops masked by micro-fade / emergency mute (not gated here).
    if regime == 1:
        gates["TDD_RELOCK"] = _verdict(float(link["turnaround_us"]) <= cfg.turnaround_relock_us)
    else:
        gates["TDD_RELOCK"] = "N/A"
    rk7 = rk7_fourth_harmonic_overlap(f)
    overall = "FAIL" if any(v == "FAIL" for v in gates.values()) else "PASS"
    bc = coherence_bandwidth_khz(tau)
    return {
        **link,
        "b_c_khz": round(bc, 4),
        "cluster_bw_khz": round(cfg.cluster_bw_khz, 4),
        "flat_per_cluster": bool(bc >= cfg.cluster_bw_khz),
        "turnaround_margin_us": round(cfg.guard_us - float(link["turnaround_us"]), 4),
        "gates": gates,
        "rk7_advisory": rk7,
        "harmonic_mhz": round(HARMONIC_ORDER * f, 4),
        "overall": overall,
    }

def evaluate_show(show: List[dict], cfg: ComplianceConfig) -> dict:
    rows = [evaluate_link(l, cfg) for l in show]
    fail_counts = {g: 0 for g in GATE_NAMES}
    pass_links = 0
    rk7_links = []
    for r in rows:
        if r["overall"] == "PASS":
            pass_links += 1
        for g in GATE_NAMES:
            if r["gates"][g] == "FAIL":
                fail_counts[g] += 1
        if r["rk7_advisory"]:
            rk7_links.append({"link_id": r["link_id"], "uhf_channel_mhz": r["uhf_channel_mhz"]})
    fail_links = len(rows) - pass_links
    return {
        "rows": rows,
        "summary": {
            "total_links": len(rows),
            "pass_links": pass_links,
            "fail_links": fail_links,
            "gate_fail_counts": fail_counts,
            "rk7_advisory_links": len(rk7_links),
            "rk7_advisory_channels": sorted({x["uhf_channel_mhz"] for x in rk7_links}),
            "show_verdict": "PASS" if fail_links == 0 else "FAIL",
        },
    }

# ===========================================================================
# M4 three-regime TDD sweep (A §7) and the regulatory / working-set section.
# ===========================================================================
def regime_sweep(cfg: ComplianceConfig, seed: int) -> dict:
    """Directed Regime 1/2/3 rows exercising the A §7 three-regime TDD policy.

    # ASSUMPTION: Regime-2 Fast-Lock profile recall ~100 us and Regime-3
    # unstored end-to-end tune ~500 us (A §7 prose approximations; params/ fixes
    # only the Regime-1 25 us relock ceiling and the concealment bounds).
    # ASSUMPTION: nominal concealment durations are drawn uniformly inside their
    # repo bounds (micro-fade 1.0-1.5 ms, emergency mute 2.0-5.0 ms).
    """
    rng = np.random.default_rng([seed, 777])
    rows = []
    # Regime 1: steady-state TDD, same LO, relock <= 25 us inside the 34.375 us guard.
    turn = float(rng.uniform(0.3 * cfg.turnaround_relock_us, 0.8 * cfg.turnaround_relock_us))
    margin = cfg.guard_us - turn
    r1_ok = turn <= cfg.turnaround_relock_us and margin >= 0.0
    rows.append({
        "regime": 1, "name": "steady_state_tdd",
        "event_us": round(turn, 4), "event_gate_us": cfg.turnaround_relock_us,
        "guard_us": cfg.guard_us, "margin_us": round(margin, 4),
        "concealment_ms": None, "concealment_bounds_ms": None,
        "gate": "TDD_RELOCK", "verdict": _verdict(r1_ok),
    })
    # Regime 2: planned hop, ~100 us profile recall (frame-level), 1.0-1.5 ms micro-fade.
    recall = 100.0
    fade = float(rng.uniform(cfg.microfade_min_ms, cfg.microfade_max_ms))
    r2_ok = cfg.microfade_min_ms <= fade <= cfg.microfade_max_ms
    rows.append({
        "regime": 2, "name": "planned_hop",
        "event_us": recall, "event_gate_us": None,
        "guard_us": cfg.guard_us, "margin_us": round(cfg.guard_us - recall, 4),
        "concealment_ms": round(fade, 4),
        "concealment_bounds_ms": [cfg.microfade_min_ms, cfg.microfade_max_ms],
        "gate": "MICROFADE_BOUNDS", "verdict": _verdict(r2_ok),
    })
    # Regime 3: emergency hop, ~500 us unstored tune, 2-5 ms deliberate mute.
    tune = 500.0
    mute = float(rng.uniform(cfg.emergency_mute_min_ms, cfg.emergency_mute_max_ms))
    r3_ok = cfg.emergency_mute_min_ms <= mute <= cfg.emergency_mute_max_ms
    rows.append({
        "regime": 3, "name": "emergency_hop",
        "event_us": tune, "event_gate_us": None,
        "guard_us": cfg.guard_us, "margin_us": round(cfg.guard_us - tune, 4),
        "concealment_ms": round(mute, 4),
        "concealment_bounds_ms": [cfg.emergency_mute_min_ms, cfg.emergency_mute_max_ms],
        "gate": "EMERGENCY_MUTE_BOUNDS", "verdict": _verdict(r3_ok),
    })
    return {"rows": rows, "verdict": "PASS" if all(r["verdict"] == "PASS" for r in rows) else "FAIL"}

def regulatory_section(cfg: ComplianceConfig) -> dict:
    carriers = working_set_carriers(cfg)
    lo, hi = rk7_affected_range(cfg)
    scan = []
    for c in carriers:
        half = cfg.occupied_bw_mhz / 2.0
        scan.append({
            "carrier_mhz": c,
            "band_edge_ok": bool(c - half >= cfg.uhf_low_mhz - 1e-6
                                 and c + half <= cfg.uhf_high_mhz + 1e-6),
            "rk7_advisory": rk7_fourth_harmonic_overlap(c),
            "harmonic_mhz": round(HARMONIC_ORDER * c, 4),
        })
    return {
        "uhf_band_mhz": [cfg.uhf_low_mhz, cfg.uhf_high_mhz],
        "occupied_bw_mhz": cfg.occupied_bw_mhz,
        "uhf_erp_limit_dbm": cfg.uhf_erp_dbm,
        "uhf_eirp_limit_dbm": cfg.uhf_eirp_dbm,
        "ul_erp_dbm": cfg.ul_erp_dbm,
        "ul_eirp_dbm": cfg.ul_eirp_dbm,
        "mesh_band_ghz": cfg.ctrl_band_ghz,
        "mesh_eirp_limit_dbm": cfg.ctrl_24ghz_eirp_dbm,
        "rk7": {
            "harmonic_order": HARMONIC_ORDER,
            "ism_low_mhz": ISM_LOW_MHZ,
            "ism_high_mhz": ISM_HIGH_MHZ,
            "affected_channel_range_mhz": [round(lo, 6), round(hi, 6)],
            "harmonic_span_mhz": [round(HARMONIC_ORDER * lo, 4), round(HARMONIC_ORDER * hi, 4)],
            "advisory_carriers_mhz": [s["carrier_mhz"] for s in scan if s["rk7_advisory"]],
            "note": "RK-7 (A §12): 4th harmonic of 614-620.875 MHz lands in 2.4 GHz; "
                    "gating mitigates, measured in M3. Advisory only (not a FAIL gate).",
        },
        "working_set_scan": scan,
        "working_set_band_ok": all(s["band_edge_ok"] for s in scan),
    }

# ===========================================================================
# Report assembly / export / CLI.
# ===========================================================================
ASSUMPTIONS = (
    "ASSUMPTION: B_c = 1 / (5 * tau_rms) (classical 0.5-correlation approximation); "
    "the spec gates tau_rms directly via dl_est_tau_rms_max_ns and fixes no B_c formula.",
    "ASSUMPTION: 2.4 GHz ISM band edges = 2400.0-2483.5 MHz; RK-7 harmonic order = 4 "
    "(A §12). params/ stores no ISM-edge numbers.",
    "ASSUMPTION: working-set carriers sit on the tv_channel_mhz (8 MHz) TV raster aligned "
    "to uhf_low_mhz, each keeping the 6.90 MHz occupied BW inside the RQ-14 band edges.",
    "ASSUMPTION: the workbench distributes links round-robin across working-set carriers; "
    "the normative single-carrier TDD mode is the one-carrier special case.",
    "ASSUMPTION: nominal synthetic bench margins - tau_rms 30..160 ns; PC slew 1.2..2.0x "
    "the 20 dB/s floor; static PC error +/-0.5 dB; TA error +/-0.6 sample; Regime-1 "
    "turnaround 0.3..0.8x the 25 us ceiling; UHF EIRP 1..4 dB and mesh EIRP 1..5 dB below "
    "limit; DL NMSE -45..-36 dB. All links start in Regime 1.",
    "ASSUMPTION: Regime-2 Fast-Lock profile recall ~100 us and Regime-3 unstored tune "
    "~500 us (A §7 prose); nominal concealment drawn uniformly inside repo bounds.",
    "ASSUMPTION: the DL estimator NMSE gate (dl_nmse_gate_db, SR-1) is applied to every "
    "link including mic DL-control estimators; D4 static-error gate uses the strict "
    "< ul_pc_deadband_db criterion from the A §11 D4 '< 1 dB static error' pass text.",
    "ASSUMPTION: D2 cluster coherence is reported informationally (B_c vs cluster BW); "
    "the normative D2 0.99 coherence criterion is M3-gated/OPEN and not asserted here.",
)

def _gate_anchors(cfg: ComplianceConfig) -> dict:
    return {
        "dl_est_tau_rms_max_ns": cfg.dl_est_tau_rms_max_ns,
        "dl_nmse_gate_db": cfg.dl_nmse_gate_db,
        "ul_pc_slew_db_per_s": cfg.ul_pc_slew_db_per_s,
        "ul_pc_deadband_db": cfg.ul_pc_deadband_db,
        "ul_pc_target_dbm": cfg.ul_pc_target_dbm,
        "ta_tracking_error_samples": cfg.ta_tracking_error_samples,
        "turnaround_relock_us": cfg.turnaround_relock_us,
        "guard_us": cfg.guard_us,
        "uhf_eirp_dbm": cfg.uhf_eirp_dbm,
        "uhf_erp_dbm": cfg.uhf_erp_dbm,
        "ctrl_24ghz_eirp_dbm": cfg.ctrl_24ghz_eirp_dbm,
        "uhf_low_mhz": cfg.uhf_low_mhz,
        "uhf_high_mhz": cfg.uhf_high_mhz,
        "occupied_bw_mhz": cfg.occupied_bw_mhz,
        "microfade_min_ms": cfg.microfade_min_ms,
        "microfade_max_ms": cfg.microfade_max_ms,
        "emergency_mute_min_ms": cfg.emergency_mute_min_ms,
        "emergency_mute_max_ms": cfg.emergency_mute_max_ms,
    }

def build_report(p: ParamStore, cfg: ComplianceConfig, show: List[dict],
                 links: int, seed: int) -> dict:
    matrix = evaluate_show(show, cfg)
    sweep = regime_sweep(cfg, seed)
    reg = regulatory_section(cfg)
    taus = [float(l["tau_rms_ns"]) for l in show]
    bcs = [coherence_bandwidth_khz(t) for t in taus]
    d2_venue = {
        "tau_gate_ns": cfg.dl_est_tau_rms_max_ns,
        "max_tau_rms_ns": round(max(taus), 4),
        "min_b_c_khz": round(min(bcs), 4),
        "cluster_bw_khz": round(cfg.cluster_bw_khz, 4),
        "venue_tau_ok": bool(max(taus) <= cfg.dl_est_tau_rms_max_ns),
    }
    verdicts = {
        "link_matrix": matrix["summary"]["show_verdict"],
        "regime_sweep": sweep["verdict"],
        "working_set_band": "PASS" if reg["working_set_band_ok"] else "FAIL",
    }
    overall = "PASS" if all(v == "PASS" for v in verdicts.values()) else "FAIL"
    return {
        "tool": "eval_m4_m6_compliance",
        "seed": seed,
        "links": links,
        "fallback_count": p.fallback_count,
        "yaml_files": list(p.files),
        "gates": _gate_anchors(cfg),
        "fleet": {
            "n_pairs_nominal": cfg.n_pairs_nominal,
            "n_mics": cfg.n_mics,
            "beltpack_links": sum(1 for l in show if l["link_type"] == "beltpack"),
            "mic_links": sum(1 for l in show if l["link_type"] == "mic"),
        },
        "d2_venue": d2_venue,
        "link_matrix": matrix["rows"],
        "summary": matrix["summary"],
        "regime_sweep": sweep,
        "regulatory": reg,
        "verdicts": verdicts,
        "overall_verdict": overall,
        "assumptions": list(ASSUMPTIONS),
        "param_provenance": p.provenance(),
    }

def run_all(links: int = 16, seed: int = 42, root: str = ROOT) -> dict:
    p = ParamStore(root)
    p.require(REQUIRED_PARAMS)
    cfg = build_config(p)
    show = generate_show(links, seed, cfg)
    return build_report(p, cfg, show, links, seed)

def write_json(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)

def _md_table(headers: Sequence[str], rows: Sequence[Sequence]) -> List[str]:
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join(["---"] * len(headers)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return out

def render_markdown(payload: dict) -> str:
    g = payload["gates"]
    s = payload["summary"]
    reg = payload["regulatory"]
    rk = reg["rk7"]
    L: List[str] = []
    L.append("# M4 / M6 Live Link Matrix, D2 Venue Sounding & Regulatory Compliance Report")
    L.append("")
    L.append(f"* tool: `{payload['tool']}`  seed: `{payload['seed']}`  links: `{payload['links']}`")
    L.append(f"* **fallback_count: {payload['fallback_count']}** (zero silent YAML fallbacks)")
    L.append(f"* overall verdict: **{payload['overall_verdict']}**")
    L.append(f"* show verdict: **{s['show_verdict']}**  "
             f"({s['pass_links']}/{s['total_links']} links PASS, {s['fail_links']} FAIL)")
    L.append("")
    L.append("## Gates (params/*.yaml)")
    L += _md_table(["gate", "value"], sorted(g.items()))
    L.append("")
    L.append("## D2 venue sounding")
    dv = payload["d2_venue"]
    L += _md_table(["metric", "value"], [
        ("tau_rms gate [ns]", dv["tau_gate_ns"]),
        ("max venue tau_rms [ns]", dv["max_tau_rms_ns"]),
        ("min B_c [kHz]", dv["min_b_c_khz"]),
        ("DL cluster BW [kHz]", dv["cluster_bw_khz"]),
        ("venue tau within gate", dv["venue_tau_ok"]),
    ])
    L.append("")
    L.append("## M6 live link matrix")
    L += _md_table(
        ["id", "type", "reg", "UHF ch [MHz]", "tau [ns]", "B_c [kHz]", "slew [dB/s]",
         "TA [samp]", "turn [us]", "UHF EIRP [dBm]", "mesh EIRP [dBm]", "NMSE [dB]",
         "RK-7", "verdict"],
        [[r["link_id"], r["link_type"], r["regime"], r["uhf_channel_mhz"], r["tau_rms_ns"],
          r["b_c_khz"], r["pc_slew_db_per_s"], r["ta_error_samples"], r["turnaround_us"],
          r["uhf_eirp_dbm"], r["mesh_eirp_dbm"], r["dl_nmse_db"],
          "ADV" if r["rk7_advisory"] else "-", r["overall"]] for r in payload["link_matrix"]])
    L.append("")
    L.append("### Per-gate FAIL counts")
    L += _md_table(["gate", "FAIL count"], sorted(s["gate_fail_counts"].items()))
    L.append("")
    L.append("## M4 three-regime TDD sweep (A §7)")
    L += _md_table(["regime", "name", "event [us]", "relock gate [us]", "margin [us]",
                    "concealment [ms]", "bounds [ms]", "gate", "verdict"],
                   [[r["regime"], r["name"], r["event_us"], r["event_gate_us"], r["margin_us"],
                     r["concealment_ms"], r["concealment_bounds_ms"], r["gate"], r["verdict"]]
                    for r in payload["regime_sweep"]["rows"]])
    L.append("")
    L.append("## Regulatory compliance & RK-7 harmonic guard")
    L += _md_table(["item", "value"], [
        ("UHF band [MHz]", reg["uhf_band_mhz"]),
        ("occupied BW [MHz]", reg["occupied_bw_mhz"]),
        ("UHF ERP / EIRP limit [dBm]", f"{reg['uhf_erp_limit_dbm']} / {reg['uhf_eirp_limit_dbm']}"),
        ("UL ERP / EIRP [dBm]", f"{reg['ul_erp_dbm']} / {reg['ul_eirp_dbm']}"),
        ("mesh band [GHz] / EIRP limit [dBm]", f"{reg['mesh_band_ghz']} / {reg['mesh_eirp_limit_dbm']}"),
        ("RK-7 harmonic order", rk["harmonic_order"]),
        ("2.4 GHz ISM [MHz]", [rk["ism_low_mhz"], rk["ism_high_mhz"]]),
        ("RK-7 affected UHF range [MHz]", rk["affected_channel_range_mhz"]),
        ("RK-7 harmonic span [MHz]", rk["harmonic_span_mhz"]),
        ("RK-7 advisory carriers [MHz]", rk["advisory_carriers_mhz"]),
        ("RK-7 advisory links", s["rk7_advisory_links"]),
    ])
    L.append("")
    L.append(f"RK-7 note: {rk['note']}")
    L.append("")
    L.append("### Working-set spectrum scan")
    L += _md_table(["carrier [MHz]", "band-edge ok", "RK-7 advisory", "4th harmonic [MHz]"],
                   [[x["carrier_mhz"], x["band_edge_ok"], x["rk7_advisory"], x["harmonic_mhz"]]
                    for x in reg["working_set_scan"]])
    L.append("")
    L.append("## Verdicts")
    L += _md_table(["check", "verdict"], sorted(payload["verdicts"].items()))
    L.append("")
    L.append("## Assumptions (non-repo estimates)")
    for x in payload["assumptions"]:
        L.append(f"* {x}")
    L.append("")
    return "\n".join(L)

def write_md(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(render_markdown(payload))

def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="M4/M6 live link-matrix, D2 venue B_c sounding & regulatory compliance evaluator")
    ap.add_argument("--links", type=int, default=16, help="number of RF links in the show")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    args = ap.parse_args(argv)
    if args.links < 1:
        ap.error("--links must be >= 1")
    payload = run_all(args.links, args.seed)
    if args.out_json:
        write_json(payload, args.out_json)
    if args.out_md:
        write_md(payload, args.out_md)
    s = payload["summary"]
    print(f"[m4m6] seed={args.seed} links={args.links} fallback_count={payload['fallback_count']} "
          f"overall={payload['overall_verdict']}")
    print(f"[m4m6] show={s['show_verdict']} pass={s['pass_links']}/{s['total_links']} "
          f"fail={s['fail_links']} rk7_advisory={s['rk7_advisory_links']}")
    print("[m4m6] regime_sweep=%s working_set_band=%s" % (
        payload["regime_sweep"]["verdict"], payload["verdicts"]["working_set_band"]))
    fails = {k: v for k, v in s["gate_fail_counts"].items() if v}
    if fails:
        print(f"[m4m6] gate FAIL counts: {fails}")
    if args.out_json:
        print(f"[m4m6] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[m4m6] wrote MD:   {args.out_md}")
    return 0

if __name__ == "__main__":
    sys.exit(main())
