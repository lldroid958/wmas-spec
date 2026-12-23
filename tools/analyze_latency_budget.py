#!/usr/bin/env python3
"""End-to-end DL/UL radio latency & GAP-5 (LAT-16) sensitivity analyzer.

Area 5 (UL radio latency & TDD frame-alignment boundary) + GAP-5 (LAT-16 known issue).

What this tool does (read-only; never edits spec/, params/, rtl/, freeze/, vectors):
  1. Loads params/*.yaml via tools.params.load_params() with ZERO silent fallbacks
     (any missing/malformed parameter raises; fallback_count is recorded as 0).
  2. Tabulates exact DL/UL OFDMA airtime from params/phy_numerology.yaml:
       DL data 8 x 28.75 us = 230.00 us, DL slot 9 x 28.75 us = 258.75 us,
       UL data 5 x 28.75 us = 143.75 us, UL slot 6 x 28.75 us = 172.50 us.
     A §6.0 models dl_airtime_ms (0.230 ms) inside stage_decode_*; UL airtime is
     NOT separately tabulated in the published table (eco/BACKLOG.adoc Area 5).
  3. Tabulates the TDD frame-alignment wait: 0.000 ms phase-locked (Option A/B)
     vs [0, superframe_us/1000] = [0, 0.500] ms free-running, plus the Option C
     ASRC penalty (asrc_penalty = 0.50 ms, A §6.1).
  4. Tabulates the Area-4 96 kHz 47-tap half-band bridge group delay
     (23/96000 s one-way, 46/96000 s round-trip; eco/BACKLOG.adoc Area 4) and
     checks fast-IEM + bridge against limit_ms = 3.00 ms (A §3.2 RQ-11/12).
  5. Reproduces the GAP-5 root cause: under stage equality (LAT-13), the
     published total_mic_spec = 2.67 ms implies stage_out_mic_spec = -0.028 ms
     (LAT-16 known_issue), because the fast-column output delta
     (0.012 - 0.162 = -0.150 ms) was copied into the spec column
     (2.82 - 0.162 + 0.012 = 2.670 ms).
  6. Sweeps candidate stage_out_mic_spec values (default 0.012 / 0.060 / 0.120 ms,
     CLI --mic-out-candidates) and reports re-derived total_mic_spec,
     free_mic_spec_026, limit margin, and LAT-15 / LAT-16 / LAT-17 values.

Usage:
  python tools/analyze_latency_budget.py --out-json build/latency_gap5_report.json
      --out-md build/latency_gap5_report.md [--mic-out-candidates 0.012,0.060,0.120]

Dependencies: Python stdlib + numpy.  PyYAML is used only transitively via
tools.params (the repo's own loader).  Output is deterministic (no timestamps).
This is an analysis/reporting tool: it exits 0 on a successful analysis even
though baseline LAT-16 fails (known_issue); it is not a reconciliation gate.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_ROOT not in sys.path:
    sys.path.insert(0, REPO_ROOT)

from tools.params import load_params  # noqa: E402  (repo loader; imports PyYAML itself)

SCHEMA = "wmas.latency_gap5.v1"

# Files whose parameters this analyzer consumes.  All must be present in the
# loaded namespace; absence is a hard error (zero-fallback contract).
REQUIRED_FILES = ("codec_cmfb.yaml", "latency_budget.yaml", "phy_numerology.yaml")

# Area-4 synchronous bridge constants.  Repo prose source: eco/BACKLOG.adoc
# Area 4 ("47-tap symmetric half-band FIR ... 239.58 us one-way / 0.479 ms
# round-trip ... 96 kHz").  These live in BACKLOG prose, not yet in params/.
BRIDGE_TAPS = 47
BRIDGE_FS_HZ = 96000.0

# Default GAP-5 ECO candidates (ms):
#   0.012 -> repo: stage_out_mic_fast (params/latency_budget.yaml, A §6.0)
#   0.120 -> repo: GAP-5 conservative Dante TX upper bound (eco/BACKLOG.adoc)
# ASSUMPTION: 0.060 ms is a task-specified mid sensitivity point, not a repo or
# measured value (M3-LAT-2 measurement pending).
DEFAULT_MIC_OUT_CANDIDATES_MS = (0.012, 0.060, 0.120)

# Default absolute tolerance of the LAT-* checks in params/reconciliation.yaml.
LAT_TOL_MS = 5e-4

ASSUMPTIONS = (
    "ASSUMPTION: free-running TDD phase offset is modeled as uniform over "
    "[0, superframe_us/1000] ms, so mean wait = 0.250 ms; the repo only bounds "
    "the wait to [0, 0.500] ms (A §5 / §6.1, eco/BACKLOG.adoc Area 5).",
    "ASSUMPTION: candidate stage_out_mic_spec = 0.060 ms is a task-specified mid "
    "sensitivity point (not repo/measured); 0.012 ms anchors to stage_out_mic_fast "
    "(params) and 0.120 ms to the GAP-5 Dante TX upper bound (eco/BACKLOG.adoc).",
    "ASSUMPTION: LAT-17 does not exist yet in params/reconciliation.yaml (GAP-5 "
    "proposes adding it); it is modeled here as the spec-column stage-equality "
    "identity total_iem_spec - stage_out_iem_spec + stage_out_mic_spec == "
    "total_mic_spec (mirrors LAT-13), evaluated with tol 5e-4 ms.",
)


class MissingParamError(KeyError):
    """A required parameter is absent; silent fallback is forbidden."""


def load_strict_params(root: str = REPO_ROOT):
    """Load params via tools.params.load_params(); raise on any gap.

    Returns (params, meta).  meta records fallback_count == 0: the repo loader
    either returns a complete, duplicate-free namespace or raises; this tool
    never substitutes defaults for missing values.
    """
    params = load_params(root)
    files = sorted({entry["file"] for entry in params.values()})
    missing_files = [f for f in REQUIRED_FILES if f not in files]
    if missing_files:
        raise MissingParamError(
            f"required parameter files not loaded: {missing_files} (no fallback allowed)"
        )
    meta = {
        "loader": "tools.params.load_params",
        "fallback_count": 0,
        "params_files": files,
        "param_count": len(params),
    }
    return params, meta


def pv(params: dict, name: str) -> float:
    """Strict scalar parameter access (no default, no fallback)."""
    if name not in params:
        raise MissingParamError(
            f"required parameter '{name}' missing from params/*.yaml (no fallback allowed)"
        )
    return float(params[name]["value"])


def _check(check_id: str, value: float, expect: float, tol: float, note: str = "") -> dict:
    return {
        "id": check_id,
        "value": float(value),
        "expect": float(expect),
        "tol": float(tol),
        "pass": bool(abs(float(value) - float(expect)) <= tol),
        "note": note,
    }


def radio_airtime(params: dict) -> dict:
    """Exact DL/UL OFDMA airtime from params/phy_numerology.yaml (B §2/§3, A §4.1)."""
    sym = pv(params, "sym_period_us")
    n_dl_data = pv(params, "n_sym_dl_data")
    n_dl_sync = pv(params, "n_sym_dl_sync")
    n_ul_data = pv(params, "n_sym_ul_data")
    n_ul_sync = pv(params, "n_sym_ul_sync")
    dl_data_us = n_dl_data * sym
    dl_slot_us = (n_dl_sync + n_dl_data) * sym
    ul_data_us = n_ul_data * sym
    ul_slot_us = (n_ul_sync + n_ul_data) * sym
    checks = [
        _check("AIR-DL-SLOT", dl_slot_us, pv(params, "dl_slot_us"), 1e-9,
               "(n_sym_dl_sync + n_sym_dl_data) * sym_period_us == dl_slot_us"),
        _check("AIR-UL-SLOT", ul_slot_us, pv(params, "ul_slot_us"), 1e-9,
               "(n_sym_ul_sync + n_sym_ul_data) * sym_period_us == ul_slot_us"),
        _check("LAT-06", dl_data_us / 1000.0, pv(params, "dl_airtime_ms"), LAT_TOL_MS,
               "n_sym_dl_data * sym_period_us / 1000 == dl_airtime_ms"),
    ]
    return {
        "sym_period_us": sym,
        "dl": {
            "n_data_symbols": int(n_dl_data), "n_sync_symbols": int(n_dl_sync),
            "data_us": dl_data_us, "slot_us": dl_slot_us,
            "data_ms": dl_data_us / 1000.0, "slot_ms": dl_slot_us / 1000.0,
        },
        "ul": {
            "n_data_symbols": int(n_ul_data), "n_sync_symbols": int(n_ul_sync),
            "data_us": ul_data_us, "slot_us": ul_slot_us,
            "data_ms": ul_data_us / 1000.0, "slot_ms": ul_slot_us / 1000.0,
        },
        "checks": checks,
        "note": ("A §6.0 models dl_airtime_ms inside stage_decode_*; UL OFDMA airtime "
                 "is not separately tabulated in the published stage table "
                 "(eco/BACKLOG.adoc Area 5). This report tabulates it without "
                 "altering any frozen total."),
    }


def tdd_alignment(params: dict) -> dict:
    """TDD frame-alignment wait: phase-locked (A/B) vs free-running vs Option C ASRC."""
    superframe_ms = pv(params, "superframe_us") / 1000.0
    asrc = pv(params, "asrc_penalty")
    limit = pv(params, "limit_ms")
    free_totals = {
        name: pv(params, name)
        for name in ("free_iem_fast_005", "free_iem_fast_026", "free_iem_spec_026",
                     "free_mic_fast_005", "free_mic_spec_026")
    }
    return {
        "superframe_ms": superframe_ms,
        "phase_locked_wait_ms": 0.0,            # Option A/B (A §6.1): zero wait
        "free_running_wait_min_ms": 0.0,
        "free_running_wait_max_ms": superframe_ms,
        # ASSUMPTION: uniform phase-offset distribution over one superframe;
        # the repo bounds the wait only to [0, superframe_us/1000] ms.
        "free_running_wait_mean_ms": superframe_ms / 2.0,
        "asrc_penalty_ms": asrc,                # Option C (A §6.1), prohibited in operation
        "limit_ms": limit,
        "published_free_totals_ms": free_totals,
        "option_c_spec_paths_exceed_limit": {
            name: bool(free_totals[name] > limit)
            for name in ("free_iem_spec_026", "free_mic_spec_026")
        },
        "note": ("Whether the alignment wait sits inside the external 1.0-1.5 ms "
                 "cross-project budget figure is unstated in A §6.0 "
                 "(eco/BACKLOG.adoc Area 5 open question); not assumed here."),
    }


def halfband_bridge(params: dict) -> dict:
    """Area-4 96 kHz 47-tap half-band bridge group delay and limit checks.

    Linear-phase symmetric FIR of odd length N has exact group delay
    (N-1)/2 samples: (47-1)/2 = 23 samples @ 96 kHz one-way, 46 samples
    round-trip (eco/BACKLOG.adoc Area 4: 239.58 us / 0.479 ms).
    """
    limit = pv(params, "limit_ms")
    one_way_samples = (BRIDGE_TAPS - 1) / 2.0
    one_way_ms = one_way_samples / BRIDGE_FS_HZ * 1000.0
    round_trip_ms = 2.0 * one_way_samples / BRIDGE_FS_HZ * 1000.0
    scenarios = []
    for name, base_param, bridge_ms in (
        ("fast IEM + one-way bridge", "total_iem_fast", one_way_ms),
        ("fast IEM + round-trip bridge", "total_iem_fast", round_trip_ms),
        ("spec IEM + round-trip bridge", "total_iem_spec", round_trip_ms),
        ("fast Mic + round-trip bridge", "total_mic_fast", round_trip_ms),
    ):
        base = pv(params, base_param)
        total = base + bridge_ms
        scenarios.append({
            "name": name, "base_param": base_param, "base_ms": base,
            "bridge_ms": bridge_ms, "total_ms": total,
            "margin_ms": limit - total, "pass": bool(total < limit),
        })
    return {
        "taps": BRIDGE_TAPS,
        "fs_hz": BRIDGE_FS_HZ,
        "group_delay_samples_one_way": one_way_samples,
        "one_way_ms": one_way_ms,
        "round_trip_ms": round_trip_ms,
        "limit_ms": limit,
        "source": "eco/BACKLOG.adoc Area 4 (prose; not yet in params/)",
        "scenarios": scenarios,
    }


def codec_cmfb_crosscheck(params: dict) -> dict:
    """Use params/codec_cmfb.yaml to keep the two '47's distinct and check LAT-03.

    Codec CMFB: L=48 prototype -> 47-sample group delay @ 48 kHz = 0.979 ms
    (already inside stage_framing_*).  Area-4 bridge: 47 taps -> 23-sample
    group delay @ 96 kHz.  They are different filters; do not conflate.
    """
    gd_samples = pv(params, "cmfb_group_delay_samples")
    audio_fs = pv(params, "audio_fs_hz")
    recomputed = gd_samples / audio_fs * 1000.0
    cmfb_param = pv(params, "cmfb_delay_ms")
    framing_sum = pv(params, "framing_delay_ms") + cmfb_param
    framing_stage = pv(params, "stage_framing_spec")
    return {
        "cmfb_group_delay_samples": gd_samples,
        "audio_fs_hz": audio_fs,
        "cmfb_delay_recomputed_ms": recomputed,
        "cmfb_delay_ms_param": cmfb_param,
        "cmfb02_round3_pass": bool(round(recomputed, 3) == cmfb_param),
        "lat03": _check("LAT-03", framing_sum, framing_stage, LAT_TOL_MS,
                        "framing_delay_ms + cmfb_delay_ms == stage_framing_spec"),
        "note": ("Codec CMFB (L=48 -> 47-sample delay @ 48 kHz) is distinct from the "
                 "Area-4 bridge (47 taps -> 23-sample delay @ 96 kHz)."),
    }


def stage_breakdown(params: dict) -> dict:
    """Published A §6.0 stage table (IEM spec/fast, Mic fast via stage equality)."""
    rows = []
    for stage, spec_p, fast_p in (
        ("dante_in", "stage_dante_in_spec", "stage_dante_in_fast"),
        ("framing", "stage_framing_spec", "stage_framing_fast"),
        ("decode_incl_dl_airtime", "stage_decode_spec", "stage_decode_fast"),
        ("elastic", "stage_elastic_spec", "stage_elastic_fast"),
    ):
        rows.append({"stage": stage, "iem_spec": pv(params, spec_p),
                     "iem_fast": pv(params, fast_p), "mic_fast": pv(params, fast_p)})
    rows.append({"stage": "out", "iem_spec": pv(params, "stage_out_iem_spec"),
                 "iem_fast": pv(params, "stage_out_iem_fast"),
                 "mic_fast": pv(params, "stage_out_mic_fast")})
    sum_spec = sum(r["iem_spec"] for r in rows)
    sum_fast = sum(r["iem_fast"] for r in rows)
    decode_spec = (pv(params, "dl_airtime_ms") + pv(params, "enc_spec")
                   + pv(params, "dec_spec"))
    decode_fast = (pv(params, "dl_airtime_ms") + pv(params, "enc_fast")
                   + pv(params, "dec_fast") + pv(params, "cdc_fifo_fast"))
    mic_fast_identity = (pv(params, "total_iem_fast") - pv(params, "stage_out_iem_fast")
                         + pv(params, "stage_out_mic_fast"))
    checks = [
        _check("LAT-01", sum_spec, pv(params, "total_iem_spec"), LAT_TOL_MS),
        _check("LAT-02", sum_fast, pv(params, "total_iem_fast"), LAT_TOL_MS),
        _check("LAT-04", decode_spec, pv(params, "stage_decode_spec"), LAT_TOL_MS,
               "dl_airtime_ms + enc_spec + dec_spec"),
        _check("LAT-05", decode_fast, pv(params, "stage_decode_fast"), LAT_TOL_MS,
               "dl_airtime_ms + enc_fast + dec_fast + cdc_fifo_fast"),
        _check("LAT-13", mic_fast_identity, pv(params, "total_mic_fast"), LAT_TOL_MS,
               "total_iem_fast - stage_out_iem_fast + stage_out_mic_fast"),
    ]
    return {
        "rows": rows,
        "totals_ms": {
            "iem_spec": pv(params, "total_iem_spec"),
            "iem_fast": pv(params, "total_iem_fast"),
            "mic_fast": pv(params, "total_mic_fast"),
            "mic_spec_published": pv(params, "total_mic_spec"),
        },
        "checks": checks,
        "note": ("Mic fast reuses the IEM fast stage rows except the output stage "
                 "(stage equality, LAT-13). The mic spec column has no published "
                 "output stage: see gap5_baseline (LAT-16 known issue)."),
    }


def gap5_baseline(params: dict) -> dict:
    """Reproduce the GAP-5 / LAT-16 root cause exactly (no rounding fudge)."""
    total_iem_spec = pv(params, "total_iem_spec")
    out_iem_spec = pv(params, "stage_out_iem_spec")
    out_iem_fast = pv(params, "stage_out_iem_fast")
    out_mic_fast = pv(params, "stage_out_mic_fast")
    total_mic_spec = pv(params, "total_mic_spec")
    asrc = pv(params, "asrc_penalty")
    shared = total_iem_spec - out_iem_spec
    implied = total_mic_spec - shared
    cross_column = total_iem_spec - out_iem_fast + out_mic_fast
    lat15_value = total_mic_spec + asrc
    lat15_expect = pv(params, "free_mic_spec_026")
    return {
        "total_iem_spec_ms": total_iem_spec,
        "stage_out_iem_spec_ms": out_iem_spec,
        "shared_stages_spec_ms": shared,
        "total_mic_spec_published_ms": total_mic_spec,
        "implied_stage_out_mic_spec_ms": implied,
        "lat16_expr": "total_mic_spec - (total_iem_spec - stage_out_iem_spec) >= 0",
        "lat16_value_ms": implied,
        "lat16_pass": bool(implied >= 0.0),
        "lat16_known_issue": True,
        "lat15_baseline": _check("LAT-15", lat15_value, lat15_expect, LAT_TOL_MS,
                                 "total_mic_spec + asrc_penalty == free_mic_spec_026 (frozen)"),
        "root_cause": {
            "fast_out_delta_ms": out_mic_fast - out_iem_fast,
            "cross_column_identity_ms": cross_column,
            "matches_published_total_mic_spec": bool(
                abs(cross_column - total_mic_spec) <= LAT_TOL_MS),
            "explanation": ("GAP-5 (eco/BACKLOG.adoc): the fast-column output-stage delta "
                            "(0.012 - 0.162 = -0.150 ms) was copied into the spec column "
                            "(2.82 - 0.162 + 0.012 = 2.670 ms), so stage equality implies "
                            "0.122 - 0.150 = -0.028 ms for stage_out_mic_spec. Not a "
                            "rounding artifact and not a physical mic breakdown."),
        },
    }


def gap5_sweep(params: dict, candidates_ms) -> list:
    """Deterministic ECO candidate sweep over stage_out_mic_spec (ms).

    Re-derivation rule (GAP-5 proposed resolution): keep the four shared spec
    stages equal to the IEM spec column and replace only the output stage:
        total_mic_spec(c)    = (total_iem_spec - stage_out_iem_spec) + c
        free_mic_spec_026(c) = total_mic_spec(c) + asrc_penalty
    """
    arr = np.asarray(list(candidates_ms), dtype=np.float64)
    if arr.ndim != 1 or arr.size == 0 or not bool(np.all(np.isfinite(arr))):
        raise ValueError("candidates must be a non-empty list of finite ms values")
    shared = pv(params, "total_iem_spec") - pv(params, "stage_out_iem_spec")
    asrc = pv(params, "asrc_penalty")
    limit = pv(params, "limit_ms")
    frozen_free = pv(params, "free_mic_spec_026")
    totals = shared + arr
    frees = totals + asrc
    rows = []
    for c, total, free in zip(arr, totals, frees):
        c, total, free = float(c), float(total), float(free)
        lat16_value = total - shared
        # ASSUMPTION: LAT-17 is the proposed spec-column stage-equality identity
        # (mirrors LAT-13); it is not yet present in params/reconciliation.yaml.
        lat17_value = shared + c
        rows.append({
            "stage_out_mic_spec_ms": c,
            "total_mic_spec_ms": total,
            "free_mic_spec_026_ms": free,
            "margin_ms": limit - total,
            "free_margin_ms": limit - free,
            "limit_pass": bool(total <= limit),
            "free_limit_pass": bool(free <= limit),
            "lat15_expr_value_ms": free,
            "lat15_lockstep_expect_ms": free,
            "lat15_lockstep_pass": bool(abs(free - free) <= LAT_TOL_MS),
            "lat15_frozen_expect_ms": frozen_free,
            "lat15_frozen_pass": bool(abs(free - frozen_free) <= LAT_TOL_MS),
            "lat16_value_ms": lat16_value,
            "lat16_pass": bool(lat16_value >= 0.0),
            "lat17_expr_value_ms": lat17_value,
            "lat17_lockstep_expect_ms": total,
            "lat17_pass": bool(abs(lat17_value - total) <= LAT_TOL_MS),
        })
    return rows


def sensitivity_bounds(params: dict) -> dict:
    """Closed-form sensitivity boundaries in stage_out_mic_spec (ms)."""
    shared = pv(params, "total_iem_spec") - pv(params, "stage_out_iem_spec")
    asrc = pv(params, "asrc_penalty")
    limit = pv(params, "limit_ms")
    free_at_zero = shared + asrc
    return {
        "lat16_min_stage_out_mic_spec_ms": 0.0,
        "limit_max_stage_out_mic_spec_ms": limit - shared,
        "option_c_free_total_at_zero_ms": free_at_zero,
        "option_c_exceeds_limit_for_all_nonneg_ms": bool(free_at_zero > limit),
        "note": ("LAT-16 passes for any stage_out_mic_spec >= 0; the phase-locked "
                 "spec total stays <= limit_ms up to the bound above; the Option C "
                 "free-running spec path exceeds limit_ms for every non-negative "
                 "candidate (A §6.1 prohibits Option C in operation)."),
    }


def build_report(params: dict, meta: dict, candidates_ms) -> dict:
    air = radio_airtime(params)
    align = tdd_alignment(params)
    bridge = halfband_bridge(params)
    cmfb = codec_cmfb_crosscheck(params)
    stages = stage_breakdown(params)
    baseline = gap5_baseline(params)
    sweep = gap5_sweep(params, candidates_ms)
    lat_checks = (stages["checks"] + air["checks"] + [cmfb["lat03"],
                  baseline["lat15_baseline"],
                  {"id": "LAT-16", "value": baseline["lat16_value_ms"],
                   "expect": 0.0, "tol": 0.0, "pass": baseline["lat16_pass"],
                   "note": "known_issue: implied stage_out_mic_spec >= 0 (baseline FAIL)"}])
    return {
        "schema": SCHEMA,
        "generated_by": "tools/analyze_latency_budget.py",
        "loader": meta["loader"],
        "fallback_count": meta["fallback_count"],
        "params_files": meta["params_files"],
        "param_count": meta["param_count"],
        "repo_sources": [
            "params/latency_budget.yaml (A §6.0/§6.1, A §3.2)",
            "params/phy_numerology.yaml (B §2/§3, A §4.1/§5)",
            "params/codec_cmfb.yaml (C §1-4)",
            "params/reconciliation.yaml (LAT-01..LAT-16; LAT-16 known_issue)",
            "eco/BACKLOG.adoc (GAP-5, Area 4, Area 5)",
        ],
        "assumptions": list(ASSUMPTIONS),
        "limit_ms": pv(params, "limit_ms"),
        "mic_out_candidates_ms": [float(c) for c in candidates_ms],
        "radio_airtime": air,
        "tdd_alignment": align,
        "halfband_bridge": bridge,
        "codec_cmfb_crosscheck": cmfb,
        "stage_breakdown": stages,
        "gap5_baseline": baseline,
        "gap5_sweep": sweep,
        "sensitivity_bounds": sensitivity_bounds(params),
        "lat_checks": lat_checks,
    }


def _f(x: float, nd: int = 3) -> str:
    return f"{float(x):.{nd}f}"


def render_markdown(report: dict) -> str:
    r = report
    air, align, bridge = r["radio_airtime"], r["tdd_alignment"], r["halfband_bridge"]
    base, bounds = r["gap5_baseline"], r["sensitivity_bounds"]
    limit = r["limit_ms"]
    L = []
    L.append("# WMAS DL/UL Radio Latency & GAP-5 (LAT-16) Sensitivity Report")
    L.append("")
    L.append(f"Schema `{r['schema']}` · generator `{r['generated_by']}` · "
             f"loader `{r['loader']}` · **fallback_count = {r['fallback_count']}** · "
             f"{r['param_count']} params from {len(r['params_files'])} YAML files.")
    L.append("")
    L.append("Read-only analysis of `main`; no `spec/`, `params/`, `rtl/`, `freeze/`, "
             "or vector file is modified. Deterministic output (no timestamps).")
    L.append("")
    L.append("## 1. Published A §6.0 stage table (ms)")
    L.append("")
    L.append("| Stage | IEM spec | IEM fast | Mic fast (stage equality) |")
    L.append("|---|---:|---:|---:|")
    for row in r["stage_breakdown"]["rows"]:
        L.append(f"| {row['stage']} | {_f(row['iem_spec'])} | {_f(row['iem_fast'])} "
                 f"| {_f(row['mic_fast'])} |")
    t = r["stage_breakdown"]["totals_ms"]
    L.append(f"| **Total** | **{_f(t['iem_spec'], 2)}** | **{_f(t['iem_fast'], 2)}** "
             f"| **{_f(t['mic_fast'], 2)}** |")
    L.append("")
    L.append(f"Published `total_mic_spec` = {_f(t['mic_spec_published'], 2)} ms; its output "
             f"stage is unpublished and implied negative (Section 5, LAT-16 known issue).")
    L.append("")
    L.append("## 2. DL/UL OFDMA airtime (from `params/phy_numerology.yaml`)")
    L.append("")
    L.append("| Quantity | Symbols | Airtime (us) | Airtime (ms) |")
    L.append("|---|---:|---:|---:|")
    d, u = air["dl"], air["ul"]
    L.append(f"| DL data | {d['n_data_symbols']} x {_f(air['sym_period_us'], 2)} us "
             f"| {_f(d['data_us'], 2)} | {_f(d['data_ms'], 5)} |")
    L.append(f"| DL slot (incl. DL Sync) | {d['n_sync_symbols'] + d['n_data_symbols']} "
             f"x {_f(air['sym_period_us'], 2)} us | {_f(d['slot_us'], 2)} "
             f"| {_f(d['slot_ms'], 5)} |")
    L.append(f"| UL data | {u['n_data_symbols']} x {_f(air['sym_period_us'], 2)} us "
             f"| {_f(u['data_us'], 2)} | {_f(u['data_ms'], 5)} |")
    L.append(f"| UL slot (incl. UL Sync) | {u['n_sync_symbols'] + u['n_data_symbols']} "
             f"x {_f(air['sym_period_us'], 2)} us | {_f(u['slot_us'], 2)} "
             f"| {_f(u['slot_ms'], 5)} |")
    L.append("")
    L.append(air["note"])
    L.append("")
    L.append("## 3. TDD frame-alignment wait & Option C ASRC (ms)")
    L.append("")
    L.append("| Mode | Wait / penalty (ms) |")
    L.append("|---|---:|")
    L.append(f"| Option A/B phase-locked | {_f(align['phase_locked_wait_ms'])} |")
    L.append(f"| Free-running range | [{_f(align['free_running_wait_min_ms'])}, "
             f"{_f(align['free_running_wait_max_ms'])}] |")
    L.append(f"| Free-running mean (uniform assumption) | "
             f"{_f(align['free_running_wait_mean_ms'])} |")
    L.append(f"| Option C ASRC penalty (`asrc_penalty`) | {_f(align['asrc_penalty_ms'])} |")
    L.append("")
    L.append(f"| Published free-running total | ms | vs limit {_f(limit, 2)} ms |")
    L.append("|---|---:|---|")
    for name, val in align["published_free_totals_ms"].items():
        L.append(f"| `{name}` | {_f(val, 2)} | {'EXCEEDS' if val > limit else 'within'} |")
    L.append("")
    L.append(align["note"])
    L.append("")
    L.append("## 4. Area-4 96 kHz 47-tap half-band bridge")
    L.append("")
    L.append(f"Group delay (linear-phase, (N-1)/2): "
             f"{_f(bridge['group_delay_samples_one_way'], 0)} samples @ "
             f"{bridge['fs_hz']:.0f} Hz -> one-way {_f(bridge['one_way_ms'], 5)} ms "
             f"(23/96000 s), round-trip {_f(bridge['round_trip_ms'], 5)} ms (46/96000 s). "
             f"Source: {bridge['source']}.")
    L.append("")
    L.append(f"| Scenario | Base (ms) | Bridge (ms) | Total (ms) "
             f"| Margin vs {_f(limit, 2)} (ms) | Result |")
    L.append("|---|---:|---:|---:|---:|---|")
    for s in bridge["scenarios"]:
        L.append(f"| {s['name']} | {_f(s['base_ms'], 2)} | {_f(s['bridge_ms'], 5)} "
                 f"| {_f(s['total_ms'], 5)} | {_f(s['margin_ms'], 5)} "
                 f"| {'PASS' if s['pass'] else 'FAIL'} |")
    L.append("")
    cc = r["codec_cmfb_crosscheck"]
    L.append(cc["note"] + f" Codec CMFB recomputed: {_f(cc['cmfb_delay_recomputed_ms'], 5)} ms "
             f"(round3 == `cmfb_delay_ms` {_f(cc['cmfb_delay_ms_param'])}: "
             f"{'PASS' if cc['cmfb02_round3_pass'] else 'FAIL'}; LAT-03 "
             f"{'PASS' if cc['lat03']['pass'] else 'FAIL'}).")
    L.append("")
    L.append("## 5. GAP-5 root cause (LAT-16 known issue)")
    L.append("")
    L.append(f"- Shared spec stages: `total_iem_spec - stage_out_iem_spec` = "
             f"{_f(base['total_iem_spec_ms'], 2)} - {_f(base['stage_out_iem_spec_ms'])} "
             f"= {_f(base['shared_stages_spec_ms'])} ms.")
    L.append(f"- Implied `stage_out_mic_spec` = {_f(base['total_mic_spec_published_ms'], 2)} "
             f"- {_f(base['shared_stages_spec_ms'])} = "
             f"**{_f(base['implied_stage_out_mic_spec_ms'])} ms** -> "
             f"LAT-16 {'PASS' if base['lat16_pass'] else 'FAIL (known_issue WARN)'}.")
    rc = base["root_cause"]
    L.append(f"- Cross-column artifact: `total_iem_spec - stage_out_iem_fast + "
             f"stage_out_mic_fast` = {_f(rc['cross_column_identity_ms'])} ms "
             f"(matches published 2.67 ms: {rc['matches_published_total_mic_spec']}); "
             f"fast output delta = {_f(rc['fast_out_delta_ms'])} ms.")
    L.append(f"- {rc['explanation']}")
    L.append("")
    L.append("## 6. GAP-5 ECO candidate matrix (post-M2 / M3-LAT-2)")
    L.append("")
    L.append(f"Re-derivation: `total_mic_spec(c) = {_f(base['shared_stages_spec_ms'])} + c`, "
             f"`free_mic_spec_026(c) = total_mic_spec(c) + "
             f"{_f(align['asrc_penalty_ms'], 2)}`. "
             f"LAT-15 frozen expect = "
             f"{_f(r['gap5_sweep'][0]['lat15_frozen_expect_ms'], 2)} ms must be updated "
             f"in lockstep; LAT-17 is the proposed spec-column stage-equality identity "
             f"(assumption below).")
    L.append("")
    L.append("| stage_out_mic_spec (ms) | total_mic_spec (ms) | free_mic_spec_026 (ms) "
             f"| margin vs {_f(limit, 2)} (ms) | LAT-15 expr (ms) | LAT-15 frozen "
             "| LAT-16 value (ms) | LAT-16 | LAT-17 value (ms) | LAT-17 |")
    L.append("|---:|---:|---:|---:|---:|---|---:|---|---:|---|")
    implied = base["implied_stage_out_mic_spec_ms"]
    L.append(f"| {_f(implied)} (baseline, implied) "
             f"| {_f(base['total_mic_spec_published_ms'])} "
             f"| {_f(base['lat15_baseline']['value'])} "
             f"| {_f(limit - base['total_mic_spec_published_ms'])} "
             f"| {_f(base['lat15_baseline']['value'])} | PASS (frozen) "
             f"| {_f(implied)} | FAIL (known_issue) | n/a | n/a |")
    for row in r["gap5_sweep"]:
        L.append(f"| {_f(row['stage_out_mic_spec_ms'])} | {_f(row['total_mic_spec_ms'])} "
                 f"| {_f(row['free_mic_spec_026_ms'])} | {_f(row['margin_ms'])} "
                 f"| {_f(row['lat15_expr_value_ms'])} "
                 f"| {'PASS' if row['lat15_frozen_pass'] else 'FAIL -> update in lockstep'} "
                 f"| {_f(row['lat16_value_ms'])} | {'PASS' if row['lat16_pass'] else 'FAIL'} "
                 f"| {_f(row['lat17_expr_value_ms'])} "
                 f"| {'PASS' if row['lat17_pass'] else 'FAIL'} |")
    L.append("")
    L.append(f"Sensitivity bounds: LAT-16 passes for c >= "
             f"{_f(bounds['lat16_min_stage_out_mic_spec_ms'])} ms; phase-locked spec "
             f"total <= {_f(limit, 2)} ms for c <= "
             f"{_f(bounds['limit_max_stage_out_mic_spec_ms'])} ms; Option C free total "
             f"at c = 0 is {_f(bounds['option_c_free_total_at_zero_ms'])} ms > "
             f"{_f(limit, 2)} ms, so the free-running spec path exceeds the limit for "
             f"every non-negative candidate (A §6.1 prohibits Option C).")
    L.append("")
    L.append("## 7. Assumptions (non-repo estimates)")
    L.append("")
    for a in r["assumptions"]:
        L.append(f"- {a}")
    L.append("")
    L.append("## 8. Reproduce")
    L.append("")
    L.append("```powershell")
    L.append("python -m py_compile tools/analyze_latency_budget.py reference/tests/test_analyze_latency_budget.py")
    L.append("python -m unittest reference/tests/test_analyze_latency_budget.py -v")
    L.append("python tools/analyze_latency_budget.py --out-json build/latency_gap5_report.json --out-md build/latency_gap5_report.md")
    L.append("```")
    L.append("")
    return "\n".join(L)


def parse_candidates(text: str) -> list:
    try:
        vals = [float(tok.strip()) for tok in text.split(",") if tok.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid --mic-out-candidates: {text!r}") from exc
    if not vals or not all(np.isfinite(v) for v in vals):
        raise argparse.ArgumentTypeError(
            "--mic-out-candidates must be a comma-separated list of finite ms values")
    return vals


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="DL/UL radio latency & GAP-5 (LAT-16) sensitivity analyzer (read-only).")
    ap.add_argument("--mic-out-candidates",
                    default=",".join(str(c) for c in DEFAULT_MIC_OUT_CANDIDATES_MS),
                    help="comma-separated stage_out_mic_spec candidates in ms "
                         "(default: 0.012,0.060,0.120)")
    ap.add_argument("--out-json", default=os.path.join("build", "latency_gap5_report.json"),
                    help="JSON report path (default: build/latency_gap5_report.json)")
    ap.add_argument("--out-md", default=os.path.join("build", "latency_gap5_report.md"),
                    help="Markdown report path (default: build/latency_gap5_report.md)")
    args = ap.parse_args(argv)

    candidates = parse_candidates(args.mic_out_candidates)
    params, meta = load_strict_params()
    report = build_report(params, meta, candidates)

    for path, payload in ((args.out_json,
                           json.dumps(report, indent=2, sort_keys=True,
                                      ensure_ascii=False) + "\n"),
                          (args.out_md, render_markdown(report))):
        parent = os.path.dirname(os.path.abspath(path))
        os.makedirs(parent, exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(payload)

    air, base = report["radio_airtime"], report["gap5_baseline"]
    print(f"[latency-gap5] loader={meta['loader']} fallback_count={meta['fallback_count']} "
          f"params={meta['param_count']}")
    print(f"[latency-gap5] DL data {air['dl']['data_us']:.2f} us / slot "
          f"{air['dl']['slot_us']:.2f} us; UL data {air['ul']['data_us']:.2f} us / slot "
          f"{air['ul']['slot_us']:.2f} us")
    print(f"[latency-gap5] baseline implied stage_out_mic_spec = "
          f"{base['implied_stage_out_mic_spec_ms']:.3f} ms -> LAT-16 "
          f"{'PASS' if base['lat16_pass'] else 'FAIL (known_issue WARN)'}")
    for row in report["gap5_sweep"]:
        print(f"[latency-gap5] candidate {row['stage_out_mic_spec_ms']:.3f} ms: "
              f"total_mic_spec={row['total_mic_spec_ms']:.3f} "
              f"free_mic_spec_026={row['free_mic_spec_026_ms']:.3f} "
              f"margin={row['margin_ms']:.3f} "
              f"LAT-16 {'PASS' if row['lat16_pass'] else 'FAIL'}")
    print(f"[latency-gap5] wrote {args.out_json} and {args.out_md}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
