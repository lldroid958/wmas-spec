#!/usr/bin/env python3
"""Automated M3 Bench Lab Trace Ingest & Pass/Fail Grader (spec E §2, §4, A §6/§11).

Ingests raw bench CSV exports and outputs a deterministic PASS/FAIL/INCOMPLETE
JSON + Markdown compliance report for:

* **M3-RF-1**
  - ``--per-csv``        : Three-condition PER vs. physical RF input SNR
                           (``awgn``, ``multipath``, ``multipath_shadow``),
                           SR-1 DL NMSE check, and SR-3 ``d_eff`` slope / 95% UCB
                           extrapolation against ``frame_loss_target`` (1e-7).
  - ``--venue-csv``      : D1/D2 venue ``tau_rms`` (<= ``dl_est_tau_rms_max_ns``),
                           coherence bandwidth ``B_c`` (>= DL cluster BW),
                           90th-percentile cluster coherence (>= 0.99 prose gate),
                           and RK-7 advisory flagging.
  - ``--aclr-csv``       : D6 PA ACLR vs. ETSI EN 300 422-1 mask (>= 3 dB margin,
                           plus IMDA 27d ERP/EIRP check).
  - ``--turnaround-csv`` : Regime 1 TDD turnaround relock
                           (<= ``turnaround_relock_us`` inside ``guard_us``).
  - ``--coex-csv``       : 2.4 GHz coexistence desense (< ``m3_desense_max_db``
                           strictly, blanking ON) + mesh EIRP check.
  - ``--outage-csv``     : (Optional) C6 show-hour outage metric (> 2 ms events
                           per show-hour at ``d1_nominal_radius_m``).
* **M3-CLK-1**
  - ``--clk-csv``        : 40.000 MHz vs. Dante PTP drift, Option A/B/D discipline
                           (Option C prohibited and FAILs), exact 2500/3 PLL ratio,
                           elastic-buffer excursion vs. ``stage_elastic_fast``,
                           zero slip events, and AD9361 jitter cleaner ceiling.
* **M3-LAT-2**
  - ``--lat-csv``        : Empirical Dante/CMFB/AD9361/ES9038Q2M group-delay totals
                           vs. ``<= limit_ms`` (3.00 ms) plus GAP-5 (``LAT-16``)
                           mic spec-allowance calculation.

Layer rules (AGENTS.md):
- Every numeric threshold that lives in ``params/*.yaml`` is loaded with **zero
  silent fallbacks** (``fallback_count == 0``) via ``StrictParamStore``.
- Prose/placeholder thresholds not in ``params/*.yaml`` (e.g. D2 0.99 coherence,
  D6 3.0 dB margin & 45.0 dBc placeholder ACLR mask, disciplined clock lock ppm,
  AD9361 RMS jitter ceiling, summation tolerance) are explicitly tagged
  ``# ASSUMPTION:`` and listed in every output report.

Exit codes:
  0 = overall PASS
  1 = overall FAIL or INCOMPLETE
  2 = malformed CSV, missing required param, or invalid CLI args
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import sys
from fractions import Fraction
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from tools import eval_m4_m6_compliance as ev  # noqa: E402
from tools.params import load_params as _repo_load_params  # noqa: E402

SCHEMA = "wmas.m3.lab_grader.v1"

REQUIRED_FILES = (
    "system_requirements.yaml",
    "link_budget.yaml",
    "phy_ctrl_ta.yaml",
    "phy_numerology.yaml",
    "latency_budget.yaml",
    "coex_windows.yaml",
    "verif_gates.yaml",
    "codec_cmfb.yaml",
)

REQUIRED_PARAMS = (
    # system_requirements.yaml
    "uhf_low_mhz", "uhf_high_mhz", "uhf_erp_dbm", "uhf_eirp_dbm", "dipole_gain_dbi",
    "ctrl_band_ghz", "ctrl_24ghz_eirp_dbm", "frame_loss_target",
    "outage_event_duration_ms", "outage_events_max_per_show_hour",
    # link_budget.yaml
    "dl_est_tau_rms_max_ns", "dl_nmse_gate_db", "dl_snr_nominal_db",
    "dl_sinr_dft_ceiling_db", "dl_req_esn0_deff5_db", "dl_body_loss_db",
    # phy_numerology.yaml
    "scs", "cluster_size_dl", "tv_channel_mhz", "occupied_bw_mhz",
    "turnaround_relock_us", "guard_us",
    # verif_gates.yaml
    "m3_desense_max_db", "m2_encode_max_us", "m2_decode_max_us",
    # coex_windows.yaml
    "d1_nominal_radius_m",
    # latency_budget.yaml
    "limit_ms", "dl_airtime_ms", "cmfb_delay_ms",
    "stage_elastic_fast", "stage_elastic_spec",
    "total_iem_spec", "stage_out_iem_spec", "total_mic_spec",
    "asrc_penalty", "clock_ref_hz", "audio_fs_hz", "pll_ratio", "clock_ppm",
    # codec_cmfb.yaml
    "cmfb_group_delay_samples",
)

# Exact CSV schemas (must match docs/M3-lab-outsourcing-sow.md column-for-column).
PER_CSV_COLS = (
    "regime", "mode", "rf_snr_db", "eff_sinr_db", "est_nmse_db",
    "ber", "per", "frames_run", "frame_errors",
)
VENUE_CSV_COLS = (
    "venue_id", "link_id", "carrier_mhz", "tau_rms_ns", "b_c_khz", "coherence_corr_90pct",
)
ACLR_CSV_COLS = (
    "carrier_mhz", "tx_power_erp_dbm", "tx_power_eirp_dbm", "offset_mhz",
    "channel_bw_mhz", "measured_aclr_dbc", "mask_limit_dbc", "cfr_enabled",
)
TURNAROUND_CSV_COLS = (
    "trial_id", "regime", "tx_to_rx_us", "rx_to_tx_us", "lo_freq_mhz", "cal_retained",
)
COEX_CSV_COLS = (
    "case_id", "device_class", "blanking_enabled", "uhf_carrier_mhz",
    "quadlink_ch", "mesh_eirp_dbm", "desense_db", "noise_floor_dbm",
)
OUTAGE_CSV_COLS = (
    "trial_id", "distance_m", "outage_duration_ms", "show_hours", "cause",
)
CLK_CSV_COLS = (
    "sample_idx", "elapsed_s", "clock_option", "clk_ref_hz", "ptp_offset_ns",
    "drift_ppm", "elastic_fill_samples", "slip_events", "ad9361_jitter_fs_rms",
)
LAT_CSV_COLS = (
    "path", "mode", "dante_in_ms", "framing_cmfb_ms", "airtime_ms",
    "enc_ms", "dec_ms", "cdc_fifo_ms", "elastic_ms", "out_stage_ms",
    "measured_total_ms",
)

# ===========================================================================
# Non-repo / prose assumptions (tagged # ASSUMPTION:).
# ===========================================================================
# ASSUMPTION: D2 90th-percentile cluster coherence >= 0.99 (A §11 D2 prose; not in params/).
D2_COHERENCE_CORR_MIN = 0.99
# ASSUMPTION: D6 margin >= 3.0 dB over ETSI EN 300 422-1 mask (A §11 D6 prose; not in params/).
D6_MIN_MARGIN_DB = 3.0
# ASSUMPTION: Adjacent-channel (+/- tv_channel_mhz) ACLR mask floor = 45.0 dBc placeholder
# matching tools/budget_rf_linearity.py pending ETSI EN 300 422-1 test-house mask table.
ACLR_ADJ_MASK_PLACEHOLDER_DBC = 45.0
# ASSUMPTION: PER column self-consistency tolerance vs. frame_errors / frames_run.
PER_CONSISTENCY_TOL = 1e-6
# ASSUMPTION: Disciplined Option A/B/D clock lock tolerance <= 0.5 ppm (params/ only stores
# free-running clock_ppm = 20 and RF DCXO cfo_steady_state_ppm = 0.01).
CLK_DISCIPLINED_MAX_PPM = 0.5
# ASSUMPTION: AD9361 CLKIN RMS phase-jitter ceiling placeholder = 500 fs RMS for Option B/D
# jitter-cleaner qualification (verify against Analog Devices AD9361 phase-noise datasheet in M3).
AD9361_JITTER_MAX_FS_RMS = 500.0
# ASSUMPTION: Empirical latency stage-sum vs. measured_total_ms tolerance = 0.010 ms
# (covers bench oscilloscope / audio analyzer timestamp quantization).
LAT_SUM_TOL_MS = 0.010
# ASSUMPTION: GAP-5 LAT-17 proposed spec-column stage-equality check tolerance = 5e-4 ms
# matching tools/analyze_latency_budget.py.
LAT_EQ_TOL_MS = 5e-4

ASSUMPTIONS = (
    "ASSUMPTION: D2 90th-percentile cluster coherence >= 0.99 comes from A §11 D2 prose "
    "(not stored in params/*.yaml).",
    "ASSUMPTION: D6 PA ACLR >= 3.0 dB margin comes from A §11 D6 prose; adjacent-channel "
    "45.0 dBc mask value is a placeholder matching tools/budget_rf_linearity.py until "
    "ETSI EN 300 422-1 test-house limits are pinned.",
    "ASSUMPTION: PER self-consistency tolerance = 1e-6 against frame_errors / frames_run; "
    "exact one-sided 95% Clopper-Pearson upper bound is computed via binomial log-gamma sum.",
    "ASSUMPTION: SR-3 d_eff slope fit uses OLS on log10(PER) = a - (d_eff / 10) * eff_sinr_db "
    "over points with 0 < PER < 0.5 and extrapolates to dl_sinr_dft_ceiling_db.",
    "ASSUMPTION: Option A/B/D disciplined clock lock tolerance = 0.5 ppm and AD9361 CLKIN "
    "jitter-cleaner placeholder = 500 fs RMS (params/ only specifies free-running clock_ppm = 20).",
    "ASSUMPTION: Empirical latency stage-sum tolerance = 0.010 ms; proposed GAP-5 LAT-17 "
    "stage-equality tolerance = 5e-4 ms (matching tools/analyze_latency_budget.py).",
)


class TraceFormatError(ValueError):
    """Raised when an input CSV trace violates the required schema or numeric rules."""


# ===========================================================================
# Strict zero-fallback parameter store.
# ===========================================================================
class StrictParamStore:
    def __init__(self, root: str = ROOT, required_files: Sequence[str] = REQUIRED_FILES):
        self.root = root
        self.fallback_count = 0
        raw = _repo_load_params(root)
        loaded_files = sorted({entry["file"] for entry in raw.values()})
        missing_files = [fn for fn in required_files if fn not in loaded_files]
        if missing_files:
            self.fallback_count += len(missing_files)
            raise KeyError(
                "missing required parameter files (no silent fallback): "
                + ", ".join(missing_files)
            )
        self.entries = raw
        self.files = tuple(loaded_files)

    def get(self, name: str):
        if name in self.entries:
            return self.entries[name]["value"]
        self.fallback_count += 1
        raise KeyError(f"required parameter '{name}' not found in params/*.yaml")

    def require(self, names: Sequence[str]) -> None:
        missing = [n for n in names if n not in self.entries]
        if missing:
            self.fallback_count += len(missing)
            raise KeyError("missing required params (no silent fallback): " + ", ".join(missing))

    def provenance(self) -> Dict[str, dict]:
        out: Dict[str, dict] = {}
        for name, entry in sorted(self.entries.items()):
            val = entry["value"]
            if not isinstance(val, (bool, int, float, str, list, type(None))):
                val = str(val)
            out[name] = {
                "value": val,
                "unit": entry.get("unit"),
                "file": entry["file"],
                "spec": entry.get("spec"),
            }
        return out


# ===========================================================================
# Strict CSV parsing + statistical helpers.
# ===========================================================================
def _sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _read_csv_strict(path: str, expected_cols: Sequence[str]) -> List[dict]:
    if not os.path.isfile(path):
        raise TraceFormatError(f"trace CSV not found: {path}")
    try:
        with open(path, encoding="utf-8", newline="") as fh:
            reader = csv.DictReader(fh)
            if reader.fieldnames is None:
                raise TraceFormatError(f"{path}: empty CSV (missing header)")
            header = [c.strip() if c is not None else "" for c in reader.fieldnames]
            if header != list(expected_cols):
                raise TraceFormatError(
                    f"{path}: header mismatch; expected {list(expected_cols)}, got {header}"
                )
            rows: List[dict] = []
            for idx, row in enumerate(reader, 2):
                if None in row or any(v is None for v in row.values()):
                    raise TraceFormatError(f"{path}: row {idx} has wrong column count")
                rows.append({k.strip(): v for k, v in row.items()})
    except csv.Error as exc:
        raise TraceFormatError(f"{path}: CSV syntax error: {exc}") from exc
    if not rows:
        raise TraceFormatError(f"{path}: CSV contains header only (no data rows)")
    return rows


def _f(val: str, field: str, row_idx: int, allow_neg_inf: bool = False) -> float:
    s = val.strip()
    if s == "":
        raise TraceFormatError(f"row {row_idx}: empty value for '{field}'")
    if allow_neg_inf and s.lower() in ("-inf", "na", "n/a"):
        return float("-inf")
    try:
        x = float(s)
    except ValueError as exc:
        raise TraceFormatError(f"row {row_idx}: invalid float for '{field}': {val!r}") from exc
    if not math.isfinite(x):
        raise TraceFormatError(f"row {row_idx}: non-finite float for '{field}': {val!r}")
    return x


def _i(val: str, field: str, row_idx: int) -> int:
    s = val.strip()
    if s == "":
        raise TraceFormatError(f"row {row_idx}: empty value for '{field}'")
    try:
        return int(s, 10)
    except ValueError as exc:
        raise TraceFormatError(f"row {row_idx}: invalid integer for '{field}': {val!r}") from exc


def _b(val: str, field: str, row_idx: int) -> bool:
    s = val.strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    raise TraceFormatError(f"row {row_idx}: invalid boolean for '{field}': {val!r}")


def _rollup(statuses: Sequence[str]) -> str:
    """FAIL dominates; else INCOMPLETE if any incomplete; else PASS."""
    if any(s == "FAIL" for s in statuses):
        return "FAIL"
    if any(s == "INCOMPLETE" for s in statuses):
        return "INCOMPLETE"
    return "PASS"


def clopper_pearson_upper_95(k: int, n: int, alpha: float = 0.05) -> float:
    """Exact one-sided (1 - alpha) binomial upper confidence bound (stdlib math only)."""
    if n <= 0 or k < 0 or k > n:
        raise ValueError(f"invalid binomial counts k={k}, n={n}")
    if k == n:
        return 1.0
    if k == 0:
        return 1.0 - (alpha ** (1.0 / n))

    def cdf(p: float) -> float:
        log_q = math.log1p(-p)
        log_p = math.log(p)
        log_nf = math.lgamma(n + 1)
        total = 0.0
        for i in range(k + 1):
            lp = log_nf - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * log_p + (n - i) * log_q
            total += math.exp(lp)
        return total

    lo, hi = k / n, 1.0
    for _ in range(64):
        mid = 0.5 * (lo + hi)
        if cdf(mid) > alpha:
            lo = mid
        else:
            hi = mid
    return hi


# ===========================================================================
# M3-RF-1 Sub-graders.
# ===========================================================================
def grade_per_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, PER_CSV_COLS)
    rows: List[dict] = []
    regimes_seen = set()
    for idx, r in enumerate(raw, 2):
        regime = r["regime"].strip()
        if regime not in ("awgn", "multipath", "multipath_shadow"):
            raise TraceFormatError(f"row {idx}: invalid regime {regime!r}")
        mode = r["mode"].strip()
        if mode not in ("10pair", "8pair"):
            raise TraceFormatError(f"row {idx}: invalid mode {mode!r}")
        rf_snr = _f(r["rf_snr_db"], "rf_snr_db", idx)
        eff_sinr = _f(r["eff_sinr_db"], "eff_sinr_db", idx)
        est_nmse = _f(r["est_nmse_db"], "est_nmse_db", idx, allow_neg_inf=True)
        ber = _f(r["ber"], "ber", idx)
        per = _f(r["per"], "per", idx)
        frames = _i(r["frames_run"], "frames_run", idx)
        errs = _i(r["frame_errors"], "frame_errors", idx)
        if frames <= 0:
            raise TraceFormatError(f"row {idx}: frames_run must be > 0, got {frames}")
        if not 0 <= errs <= frames:
            raise TraceFormatError(f"row {idx}: frame_errors ({errs}) outside [0, {frames}]")
        if not 0.0 <= ber <= 1.0:
            raise TraceFormatError(f"row {idx}: ber ({ber}) outside [0, 1]")
        if not 0.0 <= per <= 1.0:
            raise TraceFormatError(f"row {idx}: per ({per}) outside [0, 1]")
        emp_per = errs / frames
        if abs(per - emp_per) > PER_CONSISTENCY_TOL:
            raise TraceFormatError(
                f"row {idx}: per ({per}) inconsistent with frame_errors/frames_run ({emp_per})"
            )
        regimes_seen.add(regime)
        rows.append({
            "regime": regime,
            "mode": mode,
            "rf_snr_db": rf_snr,
            "eff_sinr_db": eff_sinr,
            "est_nmse_db": est_nmse if math.isfinite(est_nmse) else None,
            "ber": ber,
            "per": per,
            "frames_run": frames,
            "frame_errors": errs,
            "ub95_per": clopper_pearson_upper_95(errs, frames),
        })

    required_regimes = ("awgn", "multipath", "multipath_shadow")
    missing_regimes = [rg for rg in required_regimes if rg not in regimes_seen]
    nmse_gate = float(p.get("dl_nmse_gate_db"))
    target_per = float(p.get("frame_loss_target"))
    sinr_ceil = float(p.get("dl_sinr_dft_ceiling_db"))

    failures: List[str] = []
    incompletes: List[str] = []
    if missing_regimes:
        incompletes.append(f"missing required regimes: {missing_regimes}")

    # SR-1 estimator NMSE gate on finite non-AWGN rows.
    nmse_vals = [
        r["est_nmse_db"] for r in rows
        if r["regime"] in ("multipath", "multipath_shadow") and r["est_nmse_db"] is not None
    ]
    max_nmse = max(nmse_vals) if nmse_vals else None
    if max_nmse is None:
        incompletes.append("no finite est_nmse_db rows for multipath/multipath_shadow")
    elif max_nmse > nmse_gate:
        failures.append(f"SR-1 est_nmse_db max {max_nmse:.3f} > gate {nmse_gate:.3f} dB")

    # SR-3 per-regime d_eff slope extraction + target PER evaluation.
    regime_stats: Dict[str, dict] = {}
    for rg in required_regimes:
        sub = [r for r in rows if r["regime"] == rg]
        if not sub:
            continue
        fit_pts = [r for r in sub if 0.0 < r["per"] < 0.5]
        best_zero = max((r for r in sub if r["frame_errors"] == 0), key=lambda x: x["frames_run"], default=None)
        direct_ub_pass = bool(best_zero is not None and best_zero["ub95_per"] <= target_per)
        d_eff = None
        extrap_per = None
        slope_ok = None
        if len(fit_pts) >= 2:
            xs = np.array([r["eff_sinr_db"] for r in fit_pts], dtype=np.float64)
            ys = np.log10(np.array([r["per"] for r in fit_pts], dtype=np.float64))
            if float(np.ptp(xs)) > 0.0:
                slope, intercept = np.polyfit(xs, ys, 1)
                d_eff = float(-10.0 * slope)
                extrap_per = float(10.0 ** (intercept + slope * sinr_ceil))
                slope_ok = bool(extrap_per <= target_per)
        if rg in ("multipath", "multipath_shadow"):
            if direct_ub_pass:
                pass
            elif slope_ok is True:
                pass
            elif slope_ok is False:
                failures.append(
                    f"{rg}: extrapolated PER {extrap_per:.3e} at {sinr_ceil} dB SINR "
                    f"> target {target_per:.1e} (d_eff={d_eff:.2f})"
                )
            else:
                incompletes.append(
                    f"{rg}: insufficient anchor points (need >= 2 points with 0 < PER < 0.5 "
                    f"or 0-error frames meeting 95% UCB <= {target_per:.1e})"
                )
        regime_stats[rg] = {
            "row_count": len(sub),
            "anchor_points": len(fit_pts),
            "extracted_d_eff": round(d_eff, 4) if d_eff is not None else None,
            "extrapolated_per_at_sinr_ceil": extrap_per,
            "direct_ub95_pass": direct_ub_pass,
            "min_ub95_per": min(r["ub95_per"] for r in sub),
            "sinr_ceil_db": sinr_ceil,
        }

    verdict = "FAIL" if failures else ("INCOMPLETE" if incompletes else "PASS")
    return {
        "verdict": verdict,
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(rows),
        "missing_regimes": missing_regimes,
        "max_est_nmse_db": round(max_nmse, 4) if max_nmse is not None else None,
        "nmse_gate_db": nmse_gate,
        "frame_loss_target": target_per,
        "regime_stats": regime_stats,
        "failures": failures,
        "incompletes": incompletes,
    }


def grade_venue_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, VENUE_CSV_COLS)
    tau_max = float(p.get("dl_est_tau_rms_max_ns"))
    cluster_bw_khz = float(p.get("scs")) * int(p.get("cluster_size_dl")) / 1000.0
    uhf_lo = float(p.get("uhf_low_mhz"))
    uhf_hi = float(p.get("uhf_high_mhz"))

    failures: List[str] = []
    rk7_rows: List[dict] = []
    rows_out: List[dict] = []
    for idx, r in enumerate(raw, 2):
        carrier = _f(r["carrier_mhz"], "carrier_mhz", idx)
        tau = _f(r["tau_rms_ns"], "tau_rms_ns", idx)
        bc = _f(r["b_c_khz"], "b_c_khz", idx)
        corr = _f(r["coherence_corr_90pct"], "coherence_corr_90pct", idx)
        if tau <= 0.0 or bc <= 0.0:
            raise TraceFormatError(f"row {idx}: tau_rms_ns and b_c_khz must be > 0")
        if not 0.0 <= corr <= 1.0:
            raise TraceFormatError(f"row {idx}: coherence_corr_90pct must be in [0, 1]")
        rk7 = bool(ev.rk7_fourth_harmonic_overlap(carrier))
        if rk7:
            rk7_rows.append({"venue_id": r["venue_id"].strip(), "carrier_mhz": carrier})
        row_fails: List[str] = []
        if not (uhf_lo <= carrier <= uhf_hi):
            row_fails.append(f"carrier {carrier} outside [{uhf_lo}, {uhf_hi}] MHz")
        if tau > tau_max:
            row_fails.append(f"tau_rms_ns {tau} > {tau_max}")
        if bc < cluster_bw_khz:
            row_fails.append(f"b_c_khz {bc} < cluster_bw_khz {cluster_bw_khz}")
        if corr < D2_COHERENCE_CORR_MIN:
            row_fails.append(f"coherence_corr_90pct {corr} < {D2_COHERENCE_CORR_MIN}")
        if row_fails:
            failures.append(f"row {idx} ({r['venue_id'].strip()}/{r['link_id'].strip()}): " + "; ".join(row_fails))
        rows_out.append({
            "venue_id": r["venue_id"].strip(),
            "link_id": r["link_id"].strip(),
            "carrier_mhz": carrier,
            "tau_rms_ns": tau,
            "b_c_khz": bc,
            "coherence_corr_90pct": corr,
            "rk7_advisory": rk7,
            "verdict": "PASS" if not row_fails else "FAIL",
        })

    return {
        "verdict": "FAIL" if failures else "PASS",
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(rows_out),
        "gates": {
            "dl_est_tau_rms_max_ns": tau_max,
            "cluster_bw_khz": cluster_bw_khz,
            "coherence_corr_min": D2_COHERENCE_CORR_MIN,
        },
        "rk7_advisory_count": len(rk7_rows),
        "rk7_advisory_rows": rk7_rows,
        "failures": failures,
        "incompletes": [],
    }


def grade_aclr_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, ACLR_CSV_COLS)
    uhf_lo = float(p.get("uhf_low_mhz"))
    uhf_hi = float(p.get("uhf_high_mhz"))
    erp_lim = float(p.get("uhf_erp_dbm"))
    eirp_lim = float(p.get("uhf_eirp_dbm"))
    tv_ch = float(p.get("tv_channel_mhz"))

    failures: List[str] = []
    warnings: List[str] = []
    min_margin = None
    for idx, r in enumerate(raw, 2):
        carrier = _f(r["carrier_mhz"], "carrier_mhz", idx)
        erp = _f(r["tx_power_erp_dbm"], "tx_power_erp_dbm", idx)
        eirp = _f(r["tx_power_eirp_dbm"], "tx_power_eirp_dbm", idx)
        offset = _f(r["offset_mhz"], "offset_mhz", idx)
        cbw = _f(r["channel_bw_mhz"], "channel_bw_mhz", idx)
        aclr = _f(r["measured_aclr_dbc"], "measured_aclr_dbc", idx)
        limit = _f(r["mask_limit_dbc"], "mask_limit_dbc", idx)
        _b(r["cfr_enabled"], "cfr_enabled", idx)
        if cbw <= 0.0 or limit <= 0.0:
            raise TraceFormatError(f"row {idx}: channel_bw_mhz and mask_limit_dbc must be > 0")
        margin = aclr - limit
        min_margin = margin if min_margin is None else min(min_margin, margin)
        if abs(abs(offset) - tv_ch) < 1e-6 and limit < ACLR_ADJ_MASK_PLACEHOLDER_DBC:
            warnings.append(
                f"row {idx}: adjacent-channel mask_limit_dbc {limit} < placeholder "
                f"{ACLR_ADJ_MASK_PLACEHOLDER_DBC} dBc"
            )
        row_fails: List[str] = []
        if not (uhf_lo <= carrier <= uhf_hi):
            row_fails.append(f"carrier {carrier} outside [{uhf_lo}, {uhf_hi}] MHz")
        if erp > erp_lim:
            row_fails.append(f"tx_power_erp_dbm {erp} > {erp_lim}")
        if eirp > eirp_lim:
            row_fails.append(f"tx_power_eirp_dbm {eirp} > {eirp_lim}")
        if margin < D6_MIN_MARGIN_DB:
            row_fails.append(f"ACLR margin {margin:.3f} dB < {D6_MIN_MARGIN_DB} dB")
        if row_fails:
            failures.append(f"row {idx}: " + "; ".join(row_fails))

    return {
        "verdict": "FAIL" if failures else "PASS",
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(raw),
        "min_margin_db": round(min_margin, 4) if min_margin is not None else None,
        "gates": {
            "uhf_erp_dbm": erp_lim,
            "uhf_eirp_dbm": eirp_lim,
            "d6_min_margin_db": D6_MIN_MARGIN_DB,
            "aclr_adj_placeholder_dbc": ACLR_ADJ_MASK_PLACEHOLDER_DBC,
        },
        "warnings": warnings,
        "failures": failures,
        "incompletes": [],
    }


def grade_turnaround_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, TURNAROUND_CSV_COLS)
    relock_lim = float(p.get("turnaround_relock_us"))
    guard_us = float(p.get("guard_us"))

    failures: List[str] = []
    r1_count = 0
    max_turn = None
    for idx, r in enumerate(raw, 2):
        regime = _i(r["regime"], "regime", idx)
        if regime not in (1, 2, 3):
            raise TraceFormatError(f"row {idx}: regime must be 1, 2, or 3")
        tx_rx = _f(r["tx_to_rx_us"], "tx_to_rx_us", idx)
        rx_tx = _f(r["rx_to_tx_us"], "rx_to_tx_us", idx)
        _f(r["lo_freq_mhz"], "lo_freq_mhz", idx)
        cal_retained = _b(r["cal_retained"], "cal_retained", idx)
        if tx_rx < 0.0 or rx_tx < 0.0:
            raise TraceFormatError(f"row {idx}: turnaround times must be >= 0")
        if regime == 1:
            r1_count += 1
            worst = max(tx_rx, rx_tx)
            max_turn = worst if max_turn is None else max(max_turn, worst)
            if not cal_retained:
                failures.append(f"row {idx}: Regime 1 requires cal_retained=true")
            if worst > relock_lim:
                failures.append(f"row {idx}: Regime 1 turnaround {worst} us > {relock_lim} us")
            if worst >= guard_us:
                failures.append(f"row {idx}: Regime 1 turnaround {worst} us >= guard {guard_us} us")

    incompletes: List[str] = []
    if r1_count == 0:
        incompletes.append("no Regime 1 rows present")
    verdict = "FAIL" if failures else ("INCOMPLETE" if incompletes else "PASS")
    return {
        "verdict": verdict,
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(raw),
        "regime1_rows": r1_count,
        "max_regime1_turnaround_us": max_turn,
        "min_guard_margin_us": round(guard_us - max_turn, 4) if max_turn is not None else None,
        "gates": {"turnaround_relock_us": relock_lim, "guard_us": guard_us},
        "failures": failures,
        "incompletes": incompletes,
    }


def grade_coex_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, COEX_CSV_COLS)
    desense_lim = float(p.get("m3_desense_max_db"))
    mesh_eirp_lim = float(p.get("ctrl_24ghz_eirp_dbm"))

    failures: List[str] = []
    blank_on = 0
    max_desense_on = None
    rk7_cases: List[str] = []
    for idx, r in enumerate(raw, 2):
        dev = r["device_class"].strip()
        if dev not in ("base", "beltpack", "mic"):
            raise TraceFormatError(f"row {idx}: invalid device_class {dev!r}")
        blanking = _b(r["blanking_enabled"], "blanking_enabled", idx)
        uhf = _f(r["uhf_carrier_mhz"], "uhf_carrier_mhz", idx)
        mesh_eirp = _f(r["mesh_eirp_dbm"], "mesh_eirp_dbm", idx)
        desense = _f(r["desense_db"], "desense_db", idx)
        _f(r["noise_floor_dbm"], "noise_floor_dbm", idx)
        if desense < 0.0:
            raise TraceFormatError(f"row {idx}: desense_db must be >= 0")
        if ev.rk7_fourth_harmonic_overlap(uhf):
            rk7_cases.append(r["case_id"].strip())
        if mesh_eirp > mesh_eirp_lim:
            failures.append(f"row {idx}: mesh_eirp_dbm {mesh_eirp} > {mesh_eirp_lim}")
        if blanking:
            blank_on += 1
            max_desense_on = desense if max_desense_on is None else max(max_desense_on, desense)
            # Spec E §2/§4: strictly '< 1 dB' (m3_desense_max_db).
            if not (desense < desense_lim):
                failures.append(
                    f"row {idx} ({r['case_id'].strip()}): blanked desense {desense} dB "
                    f"not < {desense_lim} dB"
                )

    incompletes: List[str] = []
    if blank_on == 0:
        incompletes.append("no blanking_enabled=true rows present")
    verdict = "FAIL" if failures else ("INCOMPLETE" if incompletes else "PASS")
    return {
        "verdict": verdict,
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(raw),
        "blanking_on_rows": blank_on,
        "max_blanked_desense_db": max_desense_on,
        "rk7_overlap_cases": rk7_cases,
        "gates": {"m3_desense_max_db_strict_lt": desense_lim, "ctrl_24ghz_eirp_dbm": mesh_eirp_lim},
        "failures": failures,
        "incompletes": incompletes,
    }


def grade_outage_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, OUTAGE_CSV_COLS)
    dur_thresh = float(p.get("outage_event_duration_ms"))
    max_per_hr = float(p.get("outage_events_max_per_show_hour"))
    nom_radius = float(p.get("d1_nominal_radius_m"))

    total_hours = 0.0
    events_gt = 0
    hours_by_trial: Dict[str, float] = {}
    for idx, r in enumerate(raw, 2):
        trial = r["trial_id"].strip()
        dist = _f(r["distance_m"], "distance_m", idx)
        dur = _f(r["outage_duration_ms"], "outage_duration_ms", idx)
        hrs = _f(r["show_hours"], "show_hours", idx)
        if dist <= 0.0 or dur < 0.0 or hrs <= 0.0:
            raise TraceFormatError(f"row {idx}: invalid distance/duration/show_hours")
        if trial not in hours_by_trial:
            hours_by_trial[trial] = hrs
        elif abs(hours_by_trial[trial] - hrs) > 1e-9:
            raise TraceFormatError(f"row {idx}: inconsistent show_hours for trial {trial!r}")
        if dist >= nom_radius - 1e-6 and dur > dur_thresh:
            events_gt += 1

    total_hours = sum(hours_by_trial.values())
    rate = events_gt / total_hours
    failures: List[str] = []
    if rate > max_per_hr:
        failures.append(f"C6 outage rate {rate:.4f}/h > gate {max_per_hr}/h at >= {nom_radius} m")
    return {
        "verdict": "FAIL" if failures else "PASS",
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(raw),
        "total_show_hours": round(total_hours, 4),
        "events_gt_threshold": events_gt,
        "events_per_show_hour": round(rate, 6),
        "gates": {
            "outage_event_duration_ms": dur_thresh,
            "outage_events_max_per_show_hour": max_per_hr,
            "d1_nominal_radius_m": nom_radius,
        },
        "failures": failures,
        "incompletes": [],
    }


# ===========================================================================
# M3-CLK-1 Grader.
# ===========================================================================
def grade_clk_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, CLK_CSV_COLS)
    ref_hz = float(p.get("clock_ref_hz"))
    audio_fs = float(p.get("audio_fs_hz"))
    pll_raw = p.get("pll_ratio")
    pll_frac = pll_raw if isinstance(pll_raw, Fraction) else Fraction(str(pll_raw))
    free_ppm = float(p.get("clock_ppm"))
    buf_fast_samples = float(p.get("stage_elastic_fast")) * audio_fs / 1000.0
    buf_spec_samples = float(p.get("stage_elastic_spec")) * audio_fs / 1000.0

    # Verify exact rational PLL relationship from params.
    pll_exact_ok = (Fraction(int(round(audio_fs))) * pll_frac == Fraction(int(round(ref_hz))))
    failures: List[str] = []
    if not pll_exact_ok:
        failures.append("params defect: audio_fs_hz * pll_ratio != clock_ref_hz")

    prev_t = -1.0
    fills: List[float] = []
    options_seen = set()
    max_abs_drift = 0.0
    max_jitter = None
    total_slips = 0
    for idx, r in enumerate(raw, 2):
        _i(r["sample_idx"], "sample_idx", idx)
        t = _f(r["elapsed_s"], "elapsed_s", idx)
        if t < 0.0 or t < prev_t:
            raise TraceFormatError(f"row {idx}: elapsed_s must be non-negative and non-decreasing")
        prev_t = t
        opt = r["clock_option"].strip().upper()
        if opt not in ("A", "B", "C", "D"):
            raise TraceFormatError(f"row {idx}: invalid clock_option {opt!r}")
        options_seen.add(opt)
        clk_meas = _f(r["clk_ref_hz"], "clk_ref_hz", idx)
        _f(r["ptp_offset_ns"], "ptp_offset_ns", idx)
        drift = _f(r["drift_ppm"], "drift_ppm", idx)
        fill = _f(r["elastic_fill_samples"], "elastic_fill_samples", idx)
        slips = _i(r["slip_events"], "slip_events", idx)
        jitter = _f(r["ad9361_jitter_fs_rms"], "ad9361_jitter_fs_rms", idx)
        if clk_meas <= 0.0 or fill < 0.0 or slips < 0 or jitter < 0.0:
            raise TraceFormatError(f"row {idx}: negative/invalid clock metric")
        fills.append(fill)
        max_abs_drift = max(max_abs_drift, abs(drift))
        max_jitter = jitter if max_jitter is None else max(max_jitter, jitter)
        total_slips += slips
        if opt == "C":
            failures.append(f"row {idx}: clock_option C (free-running ASRC) is PROHIBITED (A §6.1)")
        freq_ppm = abs(clk_meas - ref_hz) / ref_hz * 1e6
        if freq_ppm > free_ppm:
            failures.append(f"row {idx}: clk_ref_hz error {freq_ppm:.3f} ppm > {free_ppm} ppm")
        if opt in ("A", "B", "D") and abs(drift) > CLK_DISCIPLINED_MAX_PPM:
            failures.append(
                f"row {idx}: disciplined drift {drift:.4f} ppm exceeds {CLK_DISCIPLINED_MAX_PPM} ppm"
            )
        if slips > 0:
            failures.append(f"row {idx}: slip_events={slips} (must be 0)")
        if opt in ("B", "D") and jitter > AD9361_JITTER_MAX_FS_RMS:
            failures.append(
                f"row {idx}: Option {opt} AD9361 jitter {jitter:.1f} fs RMS "
                f"> {AD9361_JITTER_MAX_FS_RMS} fs RMS"
            )

    excursion = max(fills) - min(fills)
    if excursion > buf_fast_samples:
        failures.append(
            f"elastic buffer excursion {excursion:.3f} samples > fast target "
            f"{buf_fast_samples:.3f} samples ({p.get('stage_elastic_fast')} ms)"
        )
    if max(fills) > buf_fast_samples:
        failures.append(
            f"elastic buffer peak {max(fills):.3f} samples > fast target "
            f"{buf_fast_samples:.3f} samples"
        )

    return {
        "verdict": "FAIL" if failures else "PASS",
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(raw),
        "clock_options_seen": sorted(options_seen),
        "pll_ratio_exact": f"{pll_frac.numerator}/{pll_frac.denominator}",
        "pll_exact_ok": pll_exact_ok,
        "max_abs_drift_ppm": round(max_abs_drift, 6),
        "elastic_min_samples": round(min(fills), 4),
        "elastic_max_samples": round(max(fills), 4),
        "elastic_excursion_samples": round(excursion, 4),
        "total_slip_events": total_slips,
        "max_jitter_fs_rms": max_jitter,
        "gates": {
            "clock_ref_hz": ref_hz,
            "audio_fs_hz": audio_fs,
            "clock_ppm_free": free_ppm,
            "disciplined_max_ppm": CLK_DISCIPLINED_MAX_PPM,
            "elastic_fast_target_samples": round(buf_fast_samples, 4),
            "elastic_spec_samples": round(buf_spec_samples, 4),
            "ad9361_jitter_max_fs_rms": AD9361_JITTER_MAX_FS_RMS,
        },
        "failures": failures,
        "incompletes": [],
    }


# ===========================================================================
# M3-LAT-2 Grader + GAP-5 (LAT-16) empirical mic spec-allowance closure.
# ===========================================================================
def grade_lat_csv(path: str, p: StrictParamStore) -> dict:
    raw = _read_csv_strict(path, LAT_CSV_COLS)
    limit_ms = float(p.get("limit_ms"))
    total_iem_spec = float(p.get("total_iem_spec"))
    out_iem_spec = float(p.get("stage_out_iem_spec"))
    total_mic_spec_pub = float(p.get("total_mic_spec"))
    asrc_penalty = float(p.get("asrc_penalty"))
    shared_spec_ms = total_iem_spec - out_iem_spec
    implied_baseline = total_mic_spec_pub - shared_spec_ms

    rows: List[dict] = []
    failures: List[str] = []
    paths_seen = set()
    for idx, r in enumerate(raw, 2):
        pth = r["path"].strip().lower()
        if pth not in ("iem", "mic"):
            raise TraceFormatError(f"row {idx}: path must be 'iem' or 'mic', got {pth!r}")
        mode = r["mode"].strip().lower()
        if mode not in ("fast", "spec", "free_running"):
            raise TraceFormatError(
                f"row {idx}: mode must be 'fast', 'spec', or 'free_running', got {mode!r}"
            )
        stages = {
            k: _f(r[k], k, idx)
            for k in (
                "dante_in_ms", "framing_cmfb_ms", "airtime_ms",
                "enc_ms", "dec_ms", "cdc_fifo_ms", "elastic_ms", "out_stage_ms",
            )
        }
        meas_total = _f(r["measured_total_ms"], "measured_total_ms", idx)
        if any(v < 0.0 for v in stages.values()) or meas_total < 0.0:
            raise TraceFormatError(f"row {idx}: latency stage values must be >= 0")
        stage_sum = sum(stages.values())
        sum_err = abs(stage_sum - meas_total)
        if sum_err > LAT_SUM_TOL_MS:
            failures.append(
                f"row {idx} ({pth}/{mode}): stage sum {stage_sum:.4f} ms != "
                f"measured_total_ms {meas_total:.4f} ms (tol {LAT_SUM_TOL_MS} ms)"
            )
        if meas_total > limit_ms:
            failures.append(
                f"row {idx} ({pth}/{mode}): measured_total_ms {meas_total:.4f} > limit {limit_ms:.2f} ms"
            )
        paths_seen.add(pth)
        rows.append({
            "path": pth,
            "mode": mode,
            **stages,
            "stage_sum_ms": round(stage_sum, 6),
            "measured_total_ms": round(meas_total, 6),
            "margin_vs_limit_ms": round(limit_ms - meas_total, 6),
            "limit_pass": bool(meas_total <= limit_ms),
        })

    incompletes: List[str] = []
    for req_p in ("iem", "mic"):
        if req_p not in paths_seen:
            incompletes.append(f"missing required path '{req_p}'")

    # GAP-5 (LAT-16) mic spec-allowance calculation.
    mic_spec_rows = [r for r in rows if r["path"] == "mic" and r["mode"] == "spec"]
    mic_ref = mic_spec_rows[0] if mic_spec_rows else next(
        (r for r in rows if r["path"] == "mic"), None
    )
    iem_spec_rows = [r for r in rows if r["path"] == "iem" and r["mode"] == "spec"]
    gap5: dict = {
        "shared_stages_spec_ms": round(shared_spec_ms, 6),
        "published_total_mic_spec_ms": total_mic_spec_pub,
        "published_implied_stage_out_mic_spec_ms": round(implied_baseline, 6),
        "baseline_lat16_pass": bool(implied_baseline >= 0.0),
        "source_mode": mic_ref["mode"] if mic_ref else None,
    }
    if mic_ref is not None:
        emp_out = mic_ref["out_stage_ms"]
        recomp_total = shared_spec_ms + emp_out
        recomp_free = recomp_total + asrc_penalty
        if iem_spec_rows:
            emp_shared = iem_spec_rows[0]["measured_total_ms"] - iem_spec_rows[0]["out_stage_ms"]
            lat17_residual = abs((emp_shared + emp_out) - mic_ref["measured_total_ms"])
        else:
            emp_shared = None
            lat17_residual = abs((shared_spec_ms + emp_out) - recomp_total)
        gap5.update({
            "empirical_stage_out_mic_spec_ms": round(emp_out, 6),
            "recomputed_total_mic_spec_ms": round(recomp_total, 6),
            "recomputed_free_mic_spec_026_ms": round(recomp_free, 6),
            "recomputed_margin_vs_limit_ms": round(limit_ms - recomp_total, 6),
            "recomputed_lat16_pass": bool(emp_out >= 0.0),
            "recomputed_limit_pass": bool(recomp_total <= limit_ms),
            "empirical_shared_spec_ms": round(emp_shared, 6) if emp_shared is not None else None,
            "lat17_residual_ms": round(lat17_residual, 6),
            "lat17_pass": bool(lat17_residual <= LAT_EQ_TOL_MS),
        })
        if recomp_total > limit_ms and mic_ref["mode"] == "spec":
            failures.append(
                f"GAP-5 recomputed total_mic_spec {recomp_total:.4f} ms > limit {limit_ms:.2f} ms"
            )

    verdict = "FAIL" if failures else ("INCOMPLETE" if incompletes else "PASS")
    return {
        "verdict": verdict,
        "csv_path": path,
        "sha256": _sha256_file(path),
        "rows_parsed": len(rows),
        "rows": rows,
        "gap5_mic_spec_allowance": gap5,
        "gates": {
            "limit_ms": limit_ms,
            "cmfb_delay_ms": float(p.get("cmfb_delay_ms")),
            "dl_airtime_ms": float(p.get("dl_airtime_ms")),
            "stage_elastic_fast_ms": float(p.get("stage_elastic_fast")),
            "stage_elastic_spec_ms": float(p.get("stage_elastic_spec")),
            "m2_encode_max_us": float(p.get("m2_encode_max_us")),
            "m2_decode_max_us": float(p.get("m2_decode_max_us")),
            "lat_sum_tol_ms": LAT_SUM_TOL_MS,
        },
        "failures": failures,
        "incompletes": incompletes,
    }


def _missing_subgate(name: str, flag: str) -> dict:
    return {
        "verdict": "INCOMPLETE",
        "csv_path": None,
        "sha256": None,
        "rows_parsed": 0,
        "failures": [],
        "incompletes": [f"{name}: supply {flag}"],
    }


# ===========================================================================
# Full report orchestration & rendering.
# ===========================================================================
def grade_all(
    root: str = ROOT,
    per_csv: Optional[str] = None,
    venue_csv: Optional[str] = None,
    aclr_csv: Optional[str] = None,
    turnaround_csv: Optional[str] = None,
    coex_csv: Optional[str] = None,
    outage_csv: Optional[str] = None,
    clk_csv: Optional[str] = None,
    lat_csv: Optional[str] = None,
    require_c6: bool = False,
) -> dict:
    p = StrictParamStore(root)
    p.require(REQUIRED_PARAMS)

    rf_subgates = {
        "per_vs_snr": grade_per_csv(per_csv, p) if per_csv else _missing_subgate("per_vs_snr", "--per-csv"),
        "d2_venue": grade_venue_csv(venue_csv, p) if venue_csv else _missing_subgate("d2_venue", "--venue-csv"),
        "d6_pa_aclr": grade_aclr_csv(aclr_csv, p) if aclr_csv else _missing_subgate("d6_pa_aclr", "--aclr-csv"),
        "regime1_turnaround": (
            grade_turnaround_csv(turnaround_csv, p)
            if turnaround_csv
            else _missing_subgate("regime1_turnaround", "--turnaround-csv")
        ),
        "coex_2p4ghz_desense": (
            grade_coex_csv(coex_csv, p)
            if coex_csv
            else _missing_subgate("coex_2p4ghz_desense", "--coex-csv")
        ),
    }
    if outage_csv:
        rf_subgates["c6_outage"] = grade_outage_csv(outage_csv, p)
    elif require_c6:
        rf_subgates["c6_outage"] = _missing_subgate("c6_outage", "--outage-csv")
    else:
        rf_subgates["c6_outage"] = {
            "verdict": "NOT_PROVIDED",
            "csv_path": None,
            "sha256": None,
            "rows_parsed": 0,
            "failures": [],
            "incompletes": [],
        }

    rf_req = [
        v["verdict"] for k, v in rf_subgates.items()
        if k != "c6_outage" or outage_csv or require_c6
    ]
    rf_verdict = _rollup(rf_req)

    clk_gate = grade_clk_csv(clk_csv, p) if clk_csv else _missing_subgate("M3-CLK-1", "--clk-csv")
    lat_gate = grade_lat_csv(lat_csv, p) if lat_csv else _missing_subgate("M3-LAT-2", "--lat-csv")

    overall = _rollup([rf_verdict, clk_gate["verdict"], lat_gate["verdict"]])
    return {
        "schema": SCHEMA,
        "tool": "grade_m3_lab_traces",
        "fallback_count": p.fallback_count,
        "yaml_files": list(p.files),
        "overall_verdict": overall,
        "gates": {
            "M3-RF-1": {"verdict": rf_verdict, "subgates": rf_subgates},
            "M3-CLK-1": clk_gate,
            "M3-LAT-2": lat_gate,
        },
        "assumptions": list(ASSUMPTIONS),
        "param_provenance": p.provenance(),
    }


def _md_table(headers: Sequence[str], rows: Sequence[Sequence]) -> List[str]:
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join(["---"] * len(headers)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return out


def render_markdown(report: dict) -> str:
    rf = report["gates"]["M3-RF-1"]
    clk = report["gates"]["M3-CLK-1"]
    lat = report["gates"]["M3-LAT-2"]
    L: List[str] = [
        "# M3 Bench Lab Trace Compliance Report",
        "",
        f"* tool: `{report['tool']}`  schema: `{report['schema']}`",
        f"* **fallback_count: {report['fallback_count']}** (zero silent YAML fallbacks)",
        f"* overall verdict: **{report['overall_verdict']}**",
        "",
        "## Gate Summary",
    ]
    L += _md_table(
        ["gate", "verdict"],
        [
            ("M3-RF-1", rf["verdict"]),
            ("M3-CLK-1", clk["verdict"]),
            ("M3-LAT-2", lat["verdict"]),
            ("OVERALL", report["overall_verdict"]),
        ],
    )
    L += ["", "## M3-RF-1 Sub-gates"]
    L += _md_table(
        ["sub-gate", "verdict", "rows", "details"],
        [
            [
                name,
                sg["verdict"],
                sg["rows_parsed"],
                "; ".join(sg.get("failures", []) + sg.get("incompletes", [])) or "OK",
            ]
            for name, sg in rf["subgates"].items()
        ],
    )
    L += ["", "## M3-CLK-1 Clock & Elastic Buffer"]
    L.append(
        f"* verdict: **{clk['verdict']}**  rows: `{clk['rows_parsed']}`  "
        f"options: `{clk.get('clock_options_seen')}`  "
        f"excursion: `{clk.get('elastic_excursion_samples')}` samples  "
        f"slips: `{clk.get('total_slip_events')}`"
    )
    if clk.get("failures") or clk.get("incompletes"):
        L.append("* notes: " + "; ".join(clk.get("failures", []) + clk.get("incompletes", [])))

    L += ["", "## M3-LAT-2 Group Delay & GAP-5 Mic Spec-Allowance"]
    L.append(f"* verdict: **{lat['verdict']}**  rows: `{lat['rows_parsed']}`")
    g5 = lat.get("gap5_mic_spec_allowance")
    if g5:
        L.append(
            f"* GAP-5 baseline implied `stage_out_mic_spec`: "
            f"`{g5['published_implied_stage_out_mic_spec_ms']} ms` "
            f"(LAT-16 pass={g5['baseline_lat16_pass']})"
        )
        if "recomputed_total_mic_spec_ms" in g5:
            L.append(
                f"* GAP-5 empirical: `out={g5['empirical_stage_out_mic_spec_ms']} ms` -> "
                f"`total_mic_spec={g5['recomputed_total_mic_spec_ms']} ms` "
                f"(margin={g5['recomputed_margin_vs_limit_ms']} ms, "
                f"LAT-16={g5['recomputed_lat16_pass']}, limit={g5['recomputed_limit_pass']})"
            )
    if lat.get("failures") or lat.get("incompletes"):
        L.append("* notes: " + "; ".join(lat.get("failures", []) + lat.get("incompletes", [])))

    L += ["", "## Assumptions (non-repo estimates)", ""]
    for a in report["assumptions"]:
        L.append(f"* {a}")
    L.append("")
    return "\n".join(L)


def write_outputs(report: dict, out_json: Optional[str], out_md: Optional[str]) -> None:
    if out_json:
        os.makedirs(os.path.dirname(os.path.abspath(out_json)), exist_ok=True)
        with open(out_json, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(report, fh, indent=2, sort_keys=True)
            fh.write("\n")
    if out_md:
        os.makedirs(os.path.dirname(os.path.abspath(out_md)), exist_ok=True)
        with open(out_md, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(render_markdown(report))


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Automated M3-RF-1 / M3-CLK-1 / M3-LAT-2 bench lab CSV trace grader."
    )
    ap.add_argument("--per-csv", default=None)
    ap.add_argument("--venue-csv", default=None)
    ap.add_argument("--aclr-csv", default=None)
    ap.add_argument("--turnaround-csv", default=None)
    ap.add_argument("--coex-csv", default=None)
    ap.add_argument("--outage-csv", default=None, help="optional C6 show-hour outage CSV")
    ap.add_argument("--require-c6", action="store_true", help="treat missing --outage-csv as INCOMPLETE")
    ap.add_argument("--clk-csv", default=None)
    ap.add_argument("--lat-csv", default=None)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        report = grade_all(
            per_csv=args.per_csv,
            venue_csv=args.venue_csv,
            aclr_csv=args.aclr_csv,
            turnaround_csv=args.turnaround_csv,
            coex_csv=args.coex_csv,
            outage_csv=args.outage_csv,
            clk_csv=args.clk_csv,
            lat_csv=args.lat_csv,
            require_c6=args.require_c6,
        )
        write_outputs(report, args.out_json, args.out_md)
    except (TraceFormatError, KeyError, ValueError, OSError) as exc:
        print(f"[m3-grader] error: {exc}", file=sys.stderr)
        return 2

    print(
        f"[m3-grader] fallback_count={report['fallback_count']} "
        f"overall={report['overall_verdict']} "
        f"M3-RF-1={report['gates']['M3-RF-1']['verdict']} "
        f"M3-CLK-1={report['gates']['M3-CLK-1']['verdict']} "
        f"M3-LAT-2={report['gates']['M3-LAT-2']['verdict']}"
    )
    if args.out_json:
        print(f"[m3-grader] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[m3-grader] wrote MD:   {args.out_md}")
    return 0 if report["overall_verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
