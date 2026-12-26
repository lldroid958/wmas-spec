#!/usr/bin/env python3
"""Milestone M6 WMAS Workbench orchestration CLI (spec E §6, D §1-10, A §13).

Builds on ``tools/eval_m4_m6_compliance.py``, ``reference/wmas_ref/ctrl_plane.py``,
and ``reference/wmas_ref/coex_gating.py`` to drive the end-to-end M6 show workflow:

1. ``scan``   - Spectrum scan ingestion & candidate channel scoring, flagging RK-7
                4th-harmonic UHF overlap into the 2.4 GHz ISM band and Quad-Link
                2.4-A/B FHSS channels.
2. ``deploy`` - Working-set + standby-slot deployment enforcing
                ``remap_standby_min_sep_mhz`` from ``params/ctrl_plane.yaml``
                (16.0 MHz; NOT hardcoded 12 MHz -- see layer note below),
                deterministic ``Map 0`` split-brain fallback, RQ-18 TDD density,
                and CRC-16-verified 80-bit DL Control SC packing.
3. ``hop``    - Hop orchestration, D7 100-frame (50 ms) mesh preload scheduling,
                coexistence blanking duty reporting, split-brain fallback check,
                and autonomous frame-level ``RemapStateMachine`` / ``RemapFixed``
                swap/dwell/return/cooldown simulation.
4. ``audit``  - Live link matrix state tracking and deterministic IMDA regulatory
                compliance audit log export (JSON + Markdown + SHA-256 digest).
5. ``show``   - Full end-to-end workflow (scan -> deploy -> hop -> audit).

Layer rules (AGENTS.md):
- Every numeric limit/threshold is loaded from ``params/*.yaml`` via
  ``StrictParamStore`` (``tools/params.py``) with **zero silent fallbacks**
  (``fallback_count == 0``).  Missing files/keys raise ``KeyError`` / ``ValueError``.
- Non-repo scoring weights and Quad-Link FHSS raster constants are tagged
  ``# ASSUMPTION:`` at their definitions and echoed into reports.
- ``remap_standby_min_sep_mhz`` is 16.0 MHz per ``params/ctrl_plane.yaml``
  (``CTRL-12: >= 2 * tv_channel_mhz``), ``spec/sections/d-control-plane.adoc`` §3.3/§5,
  and ``reference/wmas_ref/ctrl_plane.py``.

Exit codes:
  0 = PASS
  1 = FAIL (compliance / deployment / hop gate failure)
  2 = input, CSV schema, CLI, or missing-parameter error
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
_REF = os.path.join(ROOT, "reference")
if _REF not in sys.path:
    sys.path.insert(0, _REF)

from tools import eval_m4_m6_compliance as ev  # noqa: E402
from tools.params import load_params as _repo_load_params  # noqa: E402
from wmas_ref import coex_gating as cg  # noqa: E402
from wmas_ref import ctrl_plane as cp  # noqa: E402

SCHEMA = "wmas.m6.workbench.v1"

REQUIRED_FILES = (
    "system_requirements.yaml",
    "link_budget.yaml",
    "phy_ctrl_ta.yaml",
    "phy_numerology.yaml",
    "latency_budget.yaml",
    "ctrl_plane.yaml",
    "coex_windows.yaml",
    "verif_gates.yaml",
)

REQUIRED_PARAMS = ev.REQUIRED_PARAMS + (
    # Link budget nominal RX port for synthetic scan headroom scoring
    "dl_rx_port_nominal_dbm",
    "dl_noise_floor_dbm",
    # Capacity / RQ-18
    "n_pairs_fallback",
    "tdd_channel_density_min",
    "tdd_total_channels_fallback",
    "digital_guard_total_mhz",
    "frame_loss_target",
    "n_iem_channels",
    "n_iem_channels_fallback",
    # Control plane (params/ctrl_plane.yaml)
    "ctrl_epoch_bits",
    "ctrl_next_epoch_bits",
    "ctrl_activation_delta_bits",
    "ctrl_map_id_bits",
    "ctrl_crc_bits",
    "ctrl_reserved_bits",
    "ctrl_payload_bits",
    "ctrl_crc_poly",
    "ctrl_crc_init",
    "ctrl_crc_xorout",
    "ctrl_crc_check",
    "ctrl_default_map_id",
    "ifmap_bins",
    "ifmap_bin_width_mhz",
    "remap_ema_lambda",
    "remap_swap_offset_db",
    "remap_return_offset_db",
    "remap_dwell_frames",
    "remap_dwell_ms",
    "remap_cooldown_frames",
    "remap_cooldown_ms",
    "remap_standby_min_sep_mhz",
    "d7_mesh_preload_lead_frames",
    # Coexistence / D7 (params/coex_windows.yaml)
    "superframe_samples",
    "superframe_us",
    "coex_setup_samples",
    "coex_setup_ns",
    "coex_mic_duty_pct",
    "coex_mic_ext_duty_pct",
    "coex_beltpack_rx_samples",
    "coex_mic_rx_samples",
    "coex_base_rx_samples",
    "d7_mesh_preload_lead_ms",
    "d1_nominal_radius_m",
    # Verification gates (params/verif_gates.yaml)
    "m3_desense_max_db",
    "m5_hop_delivery_pct",
)

SCAN_CSV_COLUMNS = (
    "carrier_mhz",
    "noise_floor_dbm",
    "peak_interf_dbm",
    "occupancy_pct",
    "in_use",
)

TELEMETRY_CSV_COLUMNS = (
    "link_id",
    "link_type",
    "regime",
    "uhf_channel_mhz",
    "tau_rms_ns",
    "pc_slew_db_per_s",
    "pc_static_err_db",
    "ta_error_samples",
    "turnaround_us",
    "uhf_eirp_dbm",
    "mesh_eirp_dbm",
    "dl_nmse_db",
)

# ===========================================================================
# Non-repo assumptions (tagged # ASSUMPTION: and echoed into every report).
# ===========================================================================
# ASSUMPTION: Quad-Link 2.4-A/B FHSS channel plan mirrors eco/BACKLOG.adoc Area 5
# and tools/validate_m3_m5_coex_clk.py (5.40 MHz OBW, 7+8 channels, 5.5 MHz pitch,
# 0.55 MHz band-edge margin inside 2400.0-2483.5 MHz ISM). params/ has no Quad-Link plan.
QUAD_OBW_MHZ = 5.40
QUAD_N_A = 7
QUAD_N_B = 8
QUAD_PITCH_MHZ = 5.5
QUAD_EDGE_MARGIN_MHZ = 0.55

# ASSUMPTION: Composite channel-scoring weights (no scoring formula in spec/params):
#   score = headroom_db - OCCUPANCY_PENALTY_WEIGHT * occupancy_pct - rk7_penalty
# where headroom_db = dl_rx_port_nominal_dbm - max(noise_floor_dbm, peak_interf_dbm).
# RK7_CENTER_PENALTY_DB = 20.0 ensures clean equal-RF channels outrank RK-7 channels;
# RK7_EDGE_PENALTY_DB = 10.0 penalizes occupied-BW harmonic edge overlap.
OCCUPANCY_PENALTY_WEIGHT = 0.25
RK7_CENTER_PENALTY_DB = 20.0
RK7_EDGE_PENALTY_DB = 10.0

# ASSUMPTION: Synthetic default spectrum scan noise/interference profiles (used only
# when --scan-csv is omitted; explicitly labeled scan_source='synthetic_nominal').
SYNTH_INTERF_MARGIN_DB = 6.0
SYNTH_OCCUPANCY_BASE_PCT = 2.0

ASSUMPTIONS = (
    "ASSUMPTION: Quad-Link 2.4-A/B FHSS plan = 7+8 channels, 5.40 MHz OBW, 5.5 MHz pitch, "
    "0.55 MHz edge margin in 2400.0-2483.5 MHz ISM (eco/BACKLOG.adoc Area 5; "
    "tools/validate_m3_m5_coex_clk.py). params/ stores no Quad-Link raster.",
    "ASSUMPTION: Candidate channel score = (dl_rx_port_nominal_dbm - "
    "max(noise_floor_dbm, peak_interf_dbm)) - 0.25 * occupancy_pct - rk7_penalty "
    "(20.0 dB center overlap, 10.0 dB edge-only overlap). Spec fixes no ranking formula.",
    "ASSUMPTION: Synthetic spectrum scan (when --scan-csv is omitted) adds 6.0 dB margin "
    "above dl_noise_floor_dbm with 2.0% base occupancy plus deterministic variation.",
    "ASSUMPTION: Working-set carrier raster sits on tv_channel_mhz (8 MHz) aligned to "
    "uhf_low_mhz (same convention as tools/eval_m4_m6_compliance.py).",
    "ASSUMPTION: IMDA regulatory items 2 (TDD density convention), 3 (ETSI EN 300 422-1 / "
    "D6 mask), and 4 (2.4 GHz EIRP) remain UNVERIFIED pending M3/regulatory closure per A §3.3.",
    "ASSUMPTION: Standby separation is loaded strictly from params/ctrl_plane.yaml "
    "remap_standby_min_sep_mhz (16.0 MHz, CTRL-12), superseding any informal 12 MHz estimate.",
)


class WorkbenchInputError(ValueError):
    """Raised on malformed CSV, invalid CLI values, or missing/invalid params."""


# ===========================================================================
# Strict zero-fallback parameter store (wraps repo tools/params.py).
# ===========================================================================
class StrictParamStore:
    """Flat params/*.yaml namespace with zero silent fallbacks (fallback_count == 0)."""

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
        self.entries: Dict[str, dict] = raw
        self.files: Tuple[str, ...] = tuple(loaded_files)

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


def verify_layer_agreement(p: StrictParamStore) -> None:
    """Cross-check params/*.yaml against wmas_ref constants (AGENTS.md: detect drift)."""
    fps = int(p.get("frames_per_s"))
    lead_frames = int(p.get("d7_mesh_preload_lead_frames"))
    lead_ms = float(p.get("d7_mesh_preload_lead_ms"))
    if abs(lead_frames * 1000.0 / fps - lead_ms) > 1e-9:
        raise ValueError("d7_mesh_preload_lead_frames/ms disagree with frames_per_s")
    dwell_frames = int(p.get("remap_dwell_frames"))
    dwell_ms = float(p.get("remap_dwell_ms"))
    if abs(dwell_frames * 1000.0 / fps - dwell_ms) > 1e-9:
        raise ValueError("remap_dwell_frames/ms disagree with frames_per_s")
    cool_frames = int(p.get("remap_cooldown_frames"))
    cool_ms = float(p.get("remap_cooldown_ms"))
    if abs(cool_frames * 1000.0 / fps - cool_ms) > 1e-9:
        raise ValueError("remap_cooldown_frames/ms disagree with frames_per_s")
    if float(p.get("remap_standby_min_sep_mhz")) != float(cp.REMAP_STANDBY_MIN_SEP_MHZ):
        raise ValueError(
            "layer defect: params remap_standby_min_sep_mhz != ctrl_plane.REMAP_STANDBY_MIN_SEP_MHZ"
        )
    if int(p.get("ctrl_default_map_id")) != int(cp.CTRL_DEFAULT_MAP_ID):
        raise ValueError("layer defect: ctrl_default_map_id != ctrl_plane.CTRL_DEFAULT_MAP_ID")
    if int(p.get("d7_mesh_preload_lead_frames")) != int(cp.D7_MESH_PRELOAD_LEAD_FRAMES):
        raise ValueError(
            "layer defect: d7_mesh_preload_lead_frames != ctrl_plane.D7_MESH_PRELOAD_LEAD_FRAMES"
        )
    if int(p.get("ctrl_payload_bits")) != int(cp.CTRL_PAYLOAD_BITS):
        raise ValueError("layer defect: ctrl_payload_bits != ctrl_plane.CTRL_PAYLOAD_BITS")
    if int(p.get("superframe_samples")) != int(cg.SUPERFRAME_SAMPLES):
        raise ValueError("layer defect: superframe_samples != coex_gating.SUPERFRAME_SAMPLES")
    if int(p.get("coex_setup_samples")) != int(cg.SETUP_MARGIN_SAMPLES):
        raise ValueError("layer defect: coex_setup_samples != coex_gating.SETUP_MARGIN_SAMPLES")
    if float(p.get("remap_standby_min_sep_mhz")) < 2.0 * float(p.get("tv_channel_mhz")):
        raise ValueError("layer defect: remap_standby_min_sep_mhz < 2 * tv_channel_mhz (CTRL-12)")


def load_context(root: str = ROOT) -> Tuple[StrictParamStore, ev.ComplianceConfig]:
    p = StrictParamStore(root)
    p.require(REQUIRED_PARAMS)
    verify_layer_agreement(p)
    cfg = ev.build_config(p)
    return p, cfg


# ===========================================================================
# Strict CSV helpers.
# ===========================================================================
def _sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _parse_finite_float(val: str, field: str, row_idx: int) -> float:
    if val is None or val.strip() == "":
        raise WorkbenchInputError(f"row {row_idx}: empty value for '{field}'")
    try:
        x = float(val.strip())
    except ValueError as exc:
        raise WorkbenchInputError(f"row {row_idx}: invalid float for '{field}': {val!r}") from exc
    if not math.isfinite(x):
        raise WorkbenchInputError(f"row {row_idx}: non-finite float for '{field}': {val!r}")
    return x


def _parse_strict_int(val: str, field: str, row_idx: int) -> int:
    if val is None or val.strip() == "":
        raise WorkbenchInputError(f"row {row_idx}: empty value for '{field}'")
    s = val.strip()
    try:
        return int(s, 10)
    except ValueError as exc:
        raise WorkbenchInputError(f"row {row_idx}: invalid integer for '{field}': {val!r}") from exc


def _parse_strict_bool(val: str, field: str, row_idx: int) -> bool:
    if val is None:
        raise WorkbenchInputError(f"row {row_idx}: empty value for '{field}'")
    s = val.strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    raise WorkbenchInputError(f"row {row_idx}: invalid bool for '{field}': {val!r}")


def _read_csv_strict(path: str, expected_cols: Sequence[str]) -> List[dict]:
    if not os.path.isfile(path):
        raise WorkbenchInputError(f"CSV file not found: {path}")
    with open(path, encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames is None:
            raise WorkbenchInputError(f"{path}: empty CSV (missing header)")
        if [c.strip() for c in reader.fieldnames] != list(expected_cols):
            raise WorkbenchInputError(
                f"{path}: header mismatch; expected {list(expected_cols)}, "
                f"got {reader.fieldnames}"
            )
        rows = []
        for idx, row in enumerate(reader, 2):
            if None in row or any(v is None for v in row.values()):
                raise WorkbenchInputError(f"{path}: row {idx} has wrong column count")
            rows.append(row)
    if not rows:
        raise WorkbenchInputError(f"{path}: CSV contains header only (no data rows)")
    return rows


# ===========================================================================
# Stage 1: Spectrum scan ingestion & candidate scoring (RK-7 + Quad-Link FHSS).
# ===========================================================================
def quadlink_channels() -> List[dict]:
    """Return the Quad-Link 2.4-A/B FHSS channel plan (eco/BACKLOG.adoc Area 5)."""
    c0 = ev.ISM_LOW_MHZ + QUAD_EDGE_MARGIN_MHZ + QUAD_OBW_MHZ / 2.0
    out: List[dict] = []
    for link, count, off in (("2.4-A", QUAD_N_A, 0), ("2.4-B", QUAD_N_B, QUAD_N_A)):
        for i in range(count):
            c = c0 + (off + i) * QUAD_PITCH_MHZ
            out.append({
                "ch_id": f"{link}/ch{i + 1}",
                "link": link,
                "center_mhz": round(c, 6),
                "lo_mhz": round(c - QUAD_OBW_MHZ / 2.0, 6),
                "hi_mhz": round(c + QUAD_OBW_MHZ / 2.0, 6),
            })
    return out


def rk7_harmonic_assessment(carrier_mhz: float, occupied_bw_mhz: float) -> dict:
    """Assess RK-7 4th-harmonic overlap into 2.4 GHz ISM and Quad-Link 2.4-A/B FHSS."""
    h_order = ev.HARMONIC_ORDER
    c_harm = h_order * float(carrier_mhz)
    half = float(occupied_bw_mhz) / 2.0
    h_lo = h_order * (float(carrier_mhz) - half)
    h_hi = h_order * (float(carrier_mhz) + half)
    center_overlap = bool(ev.rk7_fourth_harmonic_overlap(carrier_mhz))
    band_overlap = bool(h_hi >= ev.ISM_LOW_MHZ and h_lo <= ev.ISM_HIGH_MHZ)
    hits: List[str] = []
    for q in quadlink_channels():
        if h_hi >= q["lo_mhz"] and h_lo <= q["hi_mhz"]:
            hits.append(q["ch_id"])
    return {
        "harmonic_order": h_order,
        "center_harmonic_mhz": round(c_harm, 4),
        "band_harmonic_mhz": [round(h_lo, 4), round(h_hi, 4)],
        "rk7_center_overlap": center_overlap,
        "rk7_band_overlap": band_overlap,
        "rk7_any_overlap": bool(center_overlap or band_overlap),
        "rk7_quadlink_channels": hits,
    }


def load_scan_csv(path: str) -> List[dict]:
    raw_rows = _read_csv_strict(path, SCAN_CSV_COLUMNS)
    out: List[dict] = []
    seen = set()
    for idx, r in enumerate(raw_rows, 2):
        carrier = _parse_finite_float(r["carrier_mhz"], "carrier_mhz", idx)
        if carrier <= 0.0:
            raise WorkbenchInputError(f"row {idx}: carrier_mhz must be > 0")
        if carrier in seen:
            raise WorkbenchInputError(f"row {idx}: duplicate carrier_mhz {carrier}")
        seen.add(carrier)
        nf = _parse_finite_float(r["noise_floor_dbm"], "noise_floor_dbm", idx)
        peak = _parse_finite_float(r["peak_interf_dbm"], "peak_interf_dbm", idx)
        occ = _parse_finite_float(r["occupancy_pct"], "occupancy_pct", idx)
        if not 0.0 <= occ <= 100.0:
            raise WorkbenchInputError(f"row {idx}: occupancy_pct must be in [0, 100], got {occ}")
        in_use = _parse_strict_bool(r["in_use"], "in_use", idx)
        out.append({
            "carrier_mhz": round(carrier, 6),
            "noise_floor_dbm": nf,
            "peak_interf_dbm": peak,
            "occupancy_pct": occ,
            "in_use": in_use,
        })
    return out


def generate_synthetic_scan(
    p: StrictParamStore,
    cfg: ev.ComplianceConfig,
    seed: int = 42,
) -> List[dict]:
    """Deterministic nominal spectrum scan over the working-set TV raster."""
    rng = np.random.default_rng(seed)
    base_nf = float(p.get("dl_noise_floor_dbm"))
    rows: List[dict] = []
    for c in ev.working_set_carriers(cfg):
        nf = base_nf + float(rng.uniform(-0.5, 1.0))
        peak = nf + SYNTH_INTERF_MARGIN_DB + float(rng.uniform(0.0, 4.0))
        occ = SYNTH_OCCUPANCY_BASE_PCT + float(rng.uniform(0.0, 6.0))
        rows.append({
            "carrier_mhz": float(c),
            "noise_floor_dbm": round(nf, 3),
            "peak_interf_dbm": round(peak, 3),
            "occupancy_pct": round(occ, 3),
            "in_use": False,
        })
    return rows


def run_scan(
    p: StrictParamStore,
    cfg: ev.ComplianceConfig,
    scan_csv: Optional[str] = None,
    seed: int = 42,
) -> dict:
    if scan_csv is not None:
        raw = load_scan_csv(scan_csv)
        source = "csv"
        source_sha = _sha256_file(scan_csv)
    else:
        raw = generate_synthetic_scan(p, cfg, seed)
        source = "synthetic_nominal"
        source_sha = None

    rx_nom = float(p.get("dl_rx_port_nominal_dbm"))
    half = cfg.occupied_bw_mhz / 2.0
    scored: List[dict] = []
    for entry in raw:
        c = float(entry["carrier_mhz"])
        band_edge_ok = bool(
            c - half >= cfg.uhf_low_mhz - 1e-6 and c + half <= cfg.uhf_high_mhz + 1e-6
        )
        rk = rk7_harmonic_assessment(c, cfg.occupied_bw_mhz)
        eff_floor = max(float(entry["noise_floor_dbm"]), float(entry["peak_interf_dbm"]))
        headroom_db = rx_nom - eff_floor
        if rk["rk7_center_overlap"]:
            penalty = RK7_CENTER_PENALTY_DB
        elif rk["rk7_band_overlap"]:
            penalty = RK7_EDGE_PENALTY_DB
        else:
            penalty = 0.0
        score = headroom_db - OCCUPANCY_PENALTY_WEIGHT * float(entry["occupancy_pct"]) - penalty
        eligible = bool(band_edge_ok and not entry["in_use"])
        reasons: List[str] = []
        if not band_edge_ok:
            reasons.append("OUT_OF_BAND_RQ14")
        if entry["in_use"]:
            reasons.append("CHANNEL_IN_USE")
        if rk["rk7_any_overlap"]:
            reasons.append("RK7_4TH_HARMONIC_OVERLAP")
        scored.append({
            **entry,
            "band_edge_ok": band_edge_ok,
            "eligible": eligible,
            "headroom_db": round(headroom_db, 4),
            "rk7_penalty_db": penalty,
            "score": round(score, 4),
            **rk,
            "flags": reasons,
        })

    scored.sort(key=lambda r: (not r["eligible"], -r["score"], r["carrier_mhz"]))
    ranked_eligible = [r["carrier_mhz"] for r in scored if r["eligible"]]
    rk7_flagged = [r["carrier_mhz"] for r in scored if r["rk7_any_overlap"]]
    return {
        "scan_source": source,
        "scan_csv": scan_csv,
        "scan_sha256": source_sha,
        "uhf_band_mhz": [cfg.uhf_low_mhz, cfg.uhf_high_mhz],
        "occupied_bw_mhz": cfg.occupied_bw_mhz,
        "ifmap_bins": int(p.get("ifmap_bins")),
        "ifmap_bin_width_mhz": float(p.get("ifmap_bin_width_mhz")),
        "rk7_affected_uhf_range_mhz": list(ev.rk7_affected_range(cfg)),
        "total_candidates": len(scored),
        "eligible_count": len(ranked_eligible),
        "rk7_flagged_count": len(rk7_flagged),
        "rk7_flagged_carriers_mhz": sorted(rk7_flagged),
        "ranked_eligible_mhz": ranked_eligible,
        "candidates": scored,
        "verdict": "PASS" if ranked_eligible else "FAIL",
    }


# ===========================================================================
# Stage 2: Working-set + standby-slot deployment.
# ===========================================================================
def run_deploy(
    p: StrictParamStore,
    cfg: ev.ComplianceConfig,
    scan: dict,
    primary_mhz: Optional[float] = None,
    standby_mhz: Optional[float] = None,
    mode: str = "10pair",
    epoch: int = 1,
    next_epoch: int = 2,
    working_map_id: int = 1,
    standby_map_id: int = 2,
    activation_delta: Optional[int] = None,
) -> dict:
    min_sep = float(p.get("remap_standby_min_sep_mhz"))
    default_map_id = int(p.get("ctrl_default_map_id"))
    epoch_mod = 1 << int(p.get("ctrl_epoch_bits"))
    map_mod = 1 << int(p.get("ctrl_map_id_bits"))
    delta_max = (1 << int(p.get("ctrl_activation_delta_bits"))) - 1
    lead_frames = int(p.get("d7_mesh_preload_lead_frames"))
    if activation_delta is None:
        activation_delta = lead_frames

    for name, val, mod in (
        ("epoch", epoch, epoch_mod),
        ("next_epoch", next_epoch, epoch_mod),
        ("working_map_id", working_map_id, map_mod),
        ("standby_map_id", standby_map_id, map_mod),
    ):
        if not 0 <= int(val) < mod:
            raise WorkbenchInputError(f"{name}={val} out of range [0, {mod - 1}]")
    if not 0 <= int(activation_delta) <= delta_max:
        raise WorkbenchInputError(
            f"activation_delta={activation_delta} out of range [0, {delta_max}]"
        )
    if working_map_id == default_map_id or standby_map_id == default_map_id:
        raise WorkbenchInputError(
            f"Map {default_map_id} is reserved for deterministic split-brain fallback (D §6)"
        )
    if mode not in ("10pair", "8pair"):
        raise WorkbenchInputError(f"mode must be '10pair' or '8pair', got {mode!r}")

    cand_map = {r["carrier_mhz"]: r for r in scan["candidates"]}
    eligible = list(scan["ranked_eligible_mhz"])
    errors: List[str] = []

    if primary_mhz is None:
        if not eligible:
            return {
                "verdict": "FAIL",
                "errors": ["no eligible primary carrier in spectrum scan"],
                "min_standby_sep_mhz": min_sep,
                "default_map_id": default_map_id,
            }
        chosen_primary = float(eligible[0])
    else:
        chosen_primary = float(primary_mhz)
        half = cfg.occupied_bw_mhz / 2.0
        if not (
            chosen_primary - half >= cfg.uhf_low_mhz - 1e-6
            and chosen_primary + half <= cfg.uhf_high_mhz + 1e-6
        ):
            errors.append(
                f"primary {chosen_primary} MHz violates RQ-14 UHF band "
                f"[{cfg.uhf_low_mhz}, {cfg.uhf_high_mhz}] MHz"
            )

    chosen_standby: Optional[float] = None
    sep_mhz: Optional[float] = None
    if standby_mhz is None:
        remaining = [c for c in eligible if c != chosen_primary]
        try:
            chosen_standby = float(
                cp.select_standby_slot(chosen_primary, remaining, min_sep_mhz=min_sep)
            )
        except ValueError as exc:
            errors.append(str(exc))
    else:
        chosen_standby = float(standby_mhz)
        half = cfg.occupied_bw_mhz / 2.0
        if not (
            chosen_standby - half >= cfg.uhf_low_mhz - 1e-6
            and chosen_standby + half <= cfg.uhf_high_mhz + 1e-6
        ):
            errors.append(
                f"standby {chosen_standby} MHz violates RQ-14 UHF band "
                f"[{cfg.uhf_low_mhz}, {cfg.uhf_high_mhz}] MHz"
            )
        try:
            cp.select_standby_slot(chosen_primary, [chosen_standby], min_sep_mhz=min_sep)
        except ValueError as exc:
            errors.append(str(exc))

    if chosen_standby is not None:
        sep_mhz = round(abs(chosen_standby - chosen_primary), 6)

    # RQ-18 TDD channel-count density over active occupied BW (excludes ETSI mask guard).
    n_pairs = int(p.get("n_pairs_nominal")) if mode == "10pair" else int(p.get("n_pairs_fallback"))
    n_mics = int(p.get("n_mics"))
    total_ch = 2 * n_pairs + n_mics
    density = total_ch / cfg.occupied_bw_mhz
    density_min = float(p.get("tdd_channel_density_min"))
    density_ok = bool(density >= density_min)
    if not density_ok:
        errors.append(f"RQ-18 density {density:.2f} < {density_min:.2f} ch/MHz")

    # Pack & CRC-16 verify the 80-bit DL Control SC deployment frame via ctrl_plane.py.
    ctrl_bits = cp.pack_dl_control(epoch, next_epoch, int(activation_delta), working_map_id)
    unpacked = cp.unpack_dl_control(ctrl_bits)
    ctrl_ok = bool(
        unpacked["crc_ok"]
        and len(ctrl_bits) == int(p.get("ctrl_payload_bits"))
        and unpacked["epoch"] == epoch
        and unpacked["next_epoch"] == next_epoch
        and unpacked["activation_delta"] == int(activation_delta)
        and unpacked["map_id"] == working_map_id
    )
    if not ctrl_ok:
        errors.append("DL Control SC pack/unpack CRC-16 verification failed")

    primary_rk7 = rk7_harmonic_assessment(chosen_primary, cfg.occupied_bw_mhz)
    standby_rk7 = (
        rk7_harmonic_assessment(chosen_standby, cfg.occupied_bw_mhz)
        if chosen_standby is not None
        else None
    )

    # Deterministic Map 0 slot = clean highest-ranked channel, else working primary.
    clean_cands = [
        r["carrier_mhz"] for r in scan["candidates"]
        if r["eligible"] and not r["rk7_any_overlap"]
    ]
    map0_carrier = clean_cands[0] if clean_cands else chosen_primary

    return {
        "mode": mode,
        "n_pairs": n_pairs,
        "n_mics": n_mics,
        "total_tdd_channels": total_ch,
        "occupied_bw_mhz": cfg.occupied_bw_mhz,
        "tdd_channel_density_ch_per_mhz": round(density, 4),
        "tdd_channel_density_min": density_min,
        "tdd_density_ok": density_ok,
        "min_standby_sep_mhz": min_sep,
        "primary_mhz": chosen_primary,
        "standby_mhz": chosen_standby,
        "standby_separation_mhz": sep_mhz,
        "standby_separation_ok": bool(sep_mhz is not None and sep_mhz >= min_sep - 1e-9),
        "standby_in_scan": bool(chosen_standby in cand_map) if chosen_standby is not None else False,
        "default_map_id": default_map_id,
        "default_map0_carrier_mhz": map0_carrier,
        "working_map_id": working_map_id,
        "standby_map_id": standby_map_id,
        "epoch": epoch,
        "next_epoch": next_epoch,
        "activation_delta": int(activation_delta),
        "dl_ctrl_sc": {
            "payload_bits": len(ctrl_bits),
            "bitstring": "".join(str(b) for b in ctrl_bits),
            "crc_hex": f"0x{unpacked['crc']:04X}",
            "crc_ok": bool(unpacked["crc_ok"]),
        },
        "primary_rk7": primary_rk7,
        "standby_rk7": standby_rk7,
        "errors": errors,
        "verdict": "PASS" if not errors else "FAIL",
    }


# ===========================================================================
# Stage 3: Hop orchestration & D7 100-frame (50 ms) preload scheduling.
# ===========================================================================
def _simulate_autonomous_remap(
    p: StrictParamStore,
    primary_snr_db: float = 30.0,
    fade_db: float = 8.0,
) -> dict:
    """Exercise frame-level RK-2 RemapStateMachine + RemapFixed (mesh NOT in loop)."""
    lam = float(p.get("remap_ema_lambda"))
    swap_off = float(p.get("remap_swap_offset_db"))
    ret_off = float(p.get("remap_return_offset_db"))
    dwell = int(p.get("remap_dwell_frames"))
    cool = int(p.get("remap_cooldown_frames"))
    sm = cp.RemapStateMachine(
        snr_primary_db=primary_snr_db,
        lam=lam,
        swap_offset_db=swap_off,
        return_offset_db=ret_off,
        dwell_frames=dwell,
        cooldown_frames=cool,
    )
    sm_fx = cp.RemapFixed(
        primary_snr_db=primary_snr_db,
        dwell_frames=dwell,
        cooldown_frames=cool,
    )
    # ASSUMPTION: deterministic synthetic fade/recovery trace (150 faded frames,
    # then 300 recovered frames) exercising swap, dwell, return, and cooldown.
    snr_seq = (
        [primary_snr_db - fade_db] * 150
        + [primary_snr_db + 2.0] * 300
    )
    states_fl: List[str] = []
    states_fx: List[str] = []
    swap_frame: Optional[int] = None
    return_frame: Optional[int] = None
    for f, x in enumerate(snr_seq):
        prev = sm.state
        s_fl = sm.update(x)
        s_fx = sm_fx.update(x)
        states_fl.append(s_fl)
        states_fx.append(s_fx)
        if prev == "primary" and s_fl == "standby" and swap_frame is None:
            swap_frame = f
        if prev == "standby" and s_fl == "primary" and return_frame is None:
            return_frame = f
    dwell_observed = (
        (return_frame - swap_frame) if (swap_frame is not None and return_frame is not None) else None
    )
    exact_match = (states_fl == states_fx)
    return {
        "primary_snr_db": primary_snr_db,
        "t_swap_db": sm.t_swap_db,
        "t_return_db": sm.t_return_db,
        "dwell_gate_frames": dwell,
        "cooldown_gate_frames": cool,
        "swap_frame": swap_frame,
        "return_frame": return_frame,
        "dwell_observed_frames": dwell_observed,
        "swaps": sm.swaps,
        "returns": sm.returns,
        "float_vs_fixed_exact_match": exact_match,
        "ok": bool(
            sm.swaps == 1
            and sm.returns == 1
            and dwell_observed is not None
            and dwell_observed >= dwell
            and exact_match
        ),
    }


def _coex_window_summary(p: StrictParamStore, device_mode: str) -> dict:
    sf = int(p.get("superframe_samples"))
    mode_norm = "extended_rx" if device_mode == "extended_rx" else "baseline"
    mic_en = [cg.mesh_tx_enable(s, mode_norm, "mic") for s in range(sf)]
    base_en = [cg.mesh_tx_enable(s, "baseline", "base") for s in range(sf)]
    bp_en = [cg.mesh_tx_enable(s, "baseline", "beltpack") for s in range(sf)]
    return {
        "device_mode": mode_norm,
        "superframe_samples": sf,
        "setup_margin_samples": int(p.get("coex_setup_samples")),
        "setup_margin_ns": float(p.get("coex_setup_ns")),
        "mic_rx_duty_pct": (
            float(p.get("coex_mic_ext_duty_pct"))
            if mode_norm == "extended_rx"
            else float(p.get("coex_mic_duty_pct"))
        ),
        "mic_tx_enable_samples": sum(mic_en),
        "base_tx_enable_samples": sum(base_en),
        "beltpack_tx_enable_samples": sum(bp_en),
        "first_mic_tx_sample": mic_en.index(True) if any(mic_en) else None,
        "first_base_tx_sample": base_en.index(True) if any(base_en) else None,
    }


def run_hop(
    p: StrictParamStore,
    cfg: ev.ComplianceConfig,
    deploy: dict,
    current_frame: int = 1000,
    target_frame: int = 1200,
    ack_frame: Optional[int] = None,
    target_map_id: Optional[int] = None,
    device_mode: str = "baseline",
    simulated_loss: bool = False,
    run_remap_demo: bool = True,
) -> dict:
    fps = int(p.get("frames_per_s"))
    lead_frames_req = int(p.get("d7_mesh_preload_lead_frames"))
    lead_ms_req = float(p.get("d7_mesh_preload_lead_ms"))
    delta_max = (1 << int(p.get("ctrl_activation_delta_bits"))) - 1
    default_map_id = int(p.get("ctrl_default_map_id"))

    if target_map_id is None:
        target_map_id = int(deploy.get("standby_map_id", 2))
    epoch = int(deploy.get("epoch", 1))
    next_epoch = int(deploy.get("next_epoch", 2))

    preload_deadline_frame = target_frame - lead_frames_req
    activation_delta = target_frame - current_frame
    actual_ack_frame = (
        preload_deadline_frame if (ack_frame is None and not simulated_loss) else ack_frame
    )

    errors: List[str] = []
    if activation_delta < 0 or activation_delta > delta_max:
        errors.append(
            f"activation_delta={activation_delta} outside [0, {delta_max}]"
        )
    if target_frame <= current_frame:
        errors.append(f"target_frame ({target_frame}) must exceed current_frame ({current_frame})")

    if simulated_loss or actual_ack_frame is None:
        actual_lead_frames = None
        actual_lead_ms = None
        d7_lead_ok = False
        fallback_active = True
        effective_map_id = default_map_id
        fallback_reason = "MESH_LOSS_SPLIT_BRAIN"
        errors.append(f"D7 preload lost; fell back to Map {default_map_id}")
    else:
        actual_lead_frames = target_frame - int(actual_ack_frame)
        actual_lead_ms = actual_lead_frames * 1000.0 / fps
        d7_lead_ok = bool(actual_lead_frames >= lead_frames_req)
        if not d7_lead_ok:
            fallback_active = True
            effective_map_id = default_map_id
            fallback_reason = "D7_PRELOAD_LEAD_VIOLATION"
            errors.append(
                f"D7 preload lead {actual_lead_frames} frames ({actual_lead_ms:.2f} ms) "
                f"< required {lead_frames_req} frames ({lead_ms_req:.2f} ms); "
                f"fell back to Map {default_map_id}"
            )
        else:
            fallback_active = False
            effective_map_id = int(target_map_id)
            fallback_reason = None

    clamped_delta = max(0, min(delta_max, activation_delta))
    ctrl_bits = cp.pack_dl_control(epoch, next_epoch, clamped_delta, effective_map_id)
    unpacked = cp.unpack_dl_control(ctrl_bits)
    if not unpacked["crc_ok"]:
        errors.append("hop DL Control SC CRC-16 check failed")

    coex = _coex_window_summary(p, device_mode)
    remap = _simulate_autonomous_remap(p) if run_remap_demo else None
    if remap is not None and not remap["ok"]:
        errors.append("autonomous RK-2 remap verification failed")

    return {
        "current_frame": current_frame,
        "target_frame": target_frame,
        "preload_deadline_frame": preload_deadline_frame,
        "ack_frame": actual_ack_frame,
        "activation_delta": activation_delta,
        "required_lead_frames": lead_frames_req,
        "required_lead_ms": lead_ms_req,
        "actual_lead_frames": actual_lead_frames,
        "actual_lead_ms": actual_lead_ms,
        "d7_lead_ok": d7_lead_ok,
        "m5_hop_delivery_gate_pct": float(p.get("m5_hop_delivery_pct")),
        "simulated_loss": bool(simulated_loss),
        "split_brain_fallback_active": fallback_active,
        "fallback_reason": fallback_reason,
        "effective_map_id": effective_map_id,
        "default_map_id": default_map_id,
        "dl_ctrl_sc": {
            "payload_bits": len(ctrl_bits),
            "crc_hex": f"0x{unpacked['crc']:04X}",
            "crc_ok": bool(unpacked["crc_ok"]),
        },
        "coex_gating": coex,
        "autonomous_remap": remap,
        "errors": errors,
        "verdict": "PASS" if not errors else "FAIL",
    }


# ===========================================================================
# Stage 4: Live link matrix tracking & IMDA regulatory compliance audit log.
# ===========================================================================
def load_telemetry_csv(path: str) -> List[dict]:
    raw_rows = _read_csv_strict(path, TELEMETRY_CSV_COLUMNS)
    out: List[dict] = []
    seen = set()
    for idx, r in enumerate(raw_rows, 2):
        link_id = _parse_strict_int(r["link_id"], "link_id", idx)
        if link_id in seen:
            raise WorkbenchInputError(f"row {idx}: duplicate link_id {link_id}")
        seen.add(link_id)
        link_type = r["link_type"].strip()
        if link_type not in ("beltpack", "mic"):
            raise WorkbenchInputError(f"row {idx}: link_type must be 'beltpack' or 'mic'")
        regime = _parse_strict_int(r["regime"], "regime", idx)
        if regime not in (1, 2, 3):
            raise WorkbenchInputError(f"row {idx}: regime must be 1, 2, or 3")
        tau = _parse_finite_float(r["tau_rms_ns"], "tau_rms_ns", idx)
        if tau <= 0.0:
            raise WorkbenchInputError(f"row {idx}: tau_rms_ns must be > 0")
        out.append({
            "link_id": link_id,
            "link_type": link_type,
            "regime": regime,
            "uhf_channel_mhz": _parse_finite_float(r["uhf_channel_mhz"], "uhf_channel_mhz", idx),
            "tau_rms_ns": tau,
            "pc_slew_db_per_s": _parse_finite_float(r["pc_slew_db_per_s"], "pc_slew_db_per_s", idx),
            "pc_static_err_db": _parse_finite_float(r["pc_static_err_db"], "pc_static_err_db", idx),
            "ta_error_samples": _parse_finite_float(r["ta_error_samples"], "ta_error_samples", idx),
            "turnaround_us": _parse_finite_float(r["turnaround_us"], "turnaround_us", idx),
            "uhf_eirp_dbm": _parse_finite_float(r["uhf_eirp_dbm"], "uhf_eirp_dbm", idx),
            "mesh_eirp_dbm": _parse_finite_float(r["mesh_eirp_dbm"], "mesh_eirp_dbm", idx),
            "dl_nmse_db": _parse_finite_float(r["dl_nmse_db"], "dl_nmse_db", idx),
        })
    return out


def run_audit(
    p: StrictParamStore,
    cfg: ev.ComplianceConfig,
    deploy: dict,
    hop: dict,
    telemetry_csv: Optional[str] = None,
    links: int = 16,
    seed: int = 42,
    m3_report_json: Optional[str] = None,
    audit_timestamp: Optional[str] = None,
) -> dict:
    if telemetry_csv is not None:
        show = load_telemetry_csv(telemetry_csv)
        telem_source = "csv"
        telem_sha = _sha256_file(telemetry_csv)
    else:
        show = ev.generate_show(links, seed, cfg)
        primary = deploy.get("primary_mhz")
        if primary is not None:
            for row in show:
                row["uhf_channel_mhz"] = float(primary)
        telem_source = "synthetic_nominal"
        telem_sha = None

    matrix = ev.evaluate_show(show, cfg)
    sweep = ev.regime_sweep(cfg, seed)
    reg = ev.regulatory_section(cfg)

    fallback_active = bool(hop.get("split_brain_fallback_active", False))
    tracked_links: List[dict] = []
    state_counts = {"ACTIVE_PRIMARY": 0, "STANDBY_READY": 0, "MAP0_FALLBACK": 0, "DEGRADED_FAIL": 0}
    for row in matrix["rows"]:
        if row["overall"] != "PASS":
            op_state = "DEGRADED_FAIL"
        elif fallback_active:
            op_state = "MAP0_FALLBACK"
        elif (
            deploy.get("standby_mhz") is not None
            and abs(float(row["uhf_channel_mhz"]) - float(deploy["standby_mhz"])) < 1e-6
        ):
            op_state = "STANDBY_READY"
        else:
            op_state = "ACTIVE_PRIMARY"
        state_counts[op_state] += 1
        rk_q = rk7_harmonic_assessment(float(row["uhf_channel_mhz"]), cfg.occupied_bw_mhz)
        tracked_links.append({
            **row,
            "operational_state": op_state,
            "rk7_quadlink_channels": rk_q["rk7_quadlink_channels"],
            "rk7_band_overlap": rk_q["rk7_band_overlap"],
        })

    # Optional cross-reference to a graded M3 lab report for IMDA item 3 (D6).
    d6_status = "PENDING_M3_D6"
    m3_ref_verdict = None
    if m3_report_json is not None:
        if not os.path.isfile(m3_report_json):
            raise WorkbenchInputError(f"M3 report JSON not found: {m3_report_json}")
        with open(m3_report_json, encoding="utf-8") as fh:
            m3_doc = json.load(fh)
        m3_ref_verdict = m3_doc.get("gates", {}).get("M3-RF-1", {}).get("subgates", {}).get(
            "d6_pa_aclr", {}
        ).get("verdict")
        if m3_ref_verdict == "PASS":
            d6_status = "M3_D6_GRADED_PASS"
        elif m3_ref_verdict == "FAIL":
            d6_status = "M3_D6_GRADED_FAIL"
        else:
            d6_status = "M3_D6_INCOMPLETE"

    uhf_band_fail = matrix["summary"]["gate_fail_counts"]["UHF_BAND"]
    uhf_eirp_fail = matrix["summary"]["gate_fail_counts"]["UHF_EIRP"]
    mesh_eirp_fail = matrix["summary"]["gate_fail_counts"]["MESH_EIRP"]
    item1_ok = (uhf_band_fail == 0 and uhf_eirp_fail == 0)
    item2_ok = bool(deploy.get("tdd_density_ok", False))
    item4_ok = (mesh_eirp_fail == 0)

    audit_entries = [
        {
            "id": "IMDA-ITEM-1",
            "requirement": "RQ-14/RQ-15 (IMDA TS SRD Issue 1 Rev 3 Table 1 sub-band 27d)",
            "limit": (
                f"{cfg.uhf_low_mhz}-{cfg.uhf_high_mhz} MHz, "
                f"<= {cfg.uhf_erp_dbm} dBm ERP / {cfg.uhf_eirp_dbm} dBm EIRP"
            ),
            "measured_fail_links": uhf_band_fail + uhf_eirp_fail,
            "regulatory_status": "ALIGNED" if item1_ok else "NON_COMPLIANT",
            "verdict": "PASS" if item1_ok else "FAIL",
        },
        {
            "id": "IMDA-ITEM-2",
            "requirement": "RQ-18 (TDD channel count / active occupied BW)",
            "limit": f">= {deploy.get('tdd_channel_density_min')} ch/MHz",
            "measured_value": deploy.get("tdd_channel_density_ch_per_mhz"),
            "regulatory_status": "UNVERIFIED_REGULATORY_ITEM_2",
            "verdict": "PASS" if item2_ok else "FAIL",
        },
        {
            "id": "IMDA-ITEM-3",
            "requirement": "RQ-17 / D6 (ETSI EN 300 422-1 spectral mask)",
            "limit": "ETSI EN 300 422-1 mask, >= 3 dB margin (M3-RF-1 D6)",
            "measured_value": m3_ref_verdict,
            "regulatory_status": d6_status,
            "verdict": "FAIL" if m3_ref_verdict == "FAIL" else (
                "PASS" if m3_ref_verdict == "PASS" else "PENDING"
            ),
        },
        {
            "id": "IMDA-ITEM-4",
            "requirement": f"RQ-16 ({cfg.ctrl_band_ghz} GHz mesh EIRP)",
            "limit": f"<= {cfg.ctrl_24ghz_eirp_dbm} dBm EIRP",
            "measured_fail_links": mesh_eirp_fail,
            "regulatory_status": "UNVERIFIED_REGULATORY_ITEM_4" if item4_ok else "NON_COMPLIANT",
            "verdict": "PASS" if item4_ok else "FAIL",
        },
        {
            "id": "RK-7-HARMONIC-GUARD",
            "requirement": "RK-7 (A §12 4th harmonic of UHF into 2.4 GHz ISM / Quad-Link FHSS)",
            "limit": f"advisory only (affected UHF {ev.rk7_affected_range(cfg)} MHz)",
            "measured_value": {
                "primary_rk7_overlap": bool(deploy.get("primary_rk7", {}).get("rk7_any_overlap")),
                "standby_rk7_overlap": bool(
                    (deploy.get("standby_rk7") or {}).get("rk7_any_overlap")
                ),
                "advisory_links": matrix["summary"]["rk7_advisory_links"],
            },
            "regulatory_status": (
                "ADVISORY_FLAGGED"
                if (
                    matrix["summary"]["rk7_advisory_links"] > 0
                    or bool(deploy.get("primary_rk7", {}).get("rk7_any_overlap"))
                    or bool((deploy.get("standby_rk7") or {}).get("rk7_any_overlap"))
                )
                else "CLEAR"
            ),
            "verdict": "PASS",
        },
    ]

    canonical_entries = json.dumps(audit_entries, sort_keys=True, separators=(",", ":")).encode(
        "utf-8"
    )
    audit_sha256 = hashlib.sha256(canonical_entries).hexdigest()

    overall_fail = (
        matrix["summary"]["show_verdict"] != "PASS"
        or sweep["verdict"] != "PASS"
        or not item1_ok
        or not item2_ok
        or not item4_ok
        or m3_ref_verdict == "FAIL"
    )
    return {
        "telemetry_source": telem_source,
        "telemetry_csv": telemetry_csv,
        "telemetry_sha256": telem_sha,
        "audit_timestamp": audit_timestamp,
        "link_matrix": tracked_links,
        "operational_state_counts": state_counts,
        "summary": matrix["summary"],
        "regime_sweep": sweep,
        "regulatory": reg,
        "imda_audit_log": audit_entries,
        "audit_log_sha256": audit_sha256,
        "verdict": "FAIL" if overall_fail else "PASS",
    }


# ===========================================================================
# Full workflow orchestration & report rendering.
# ===========================================================================
def run_workflow(
    command: str = "show",
    root: str = ROOT,
    scan_csv: Optional[str] = None,
    telemetry_csv: Optional[str] = None,
    m3_report_json: Optional[str] = None,
    links: int = 16,
    seed: int = 42,
    mode: str = "10pair",
    primary_mhz: Optional[float] = None,
    standby_mhz: Optional[float] = None,
    current_frame: int = 1000,
    target_frame: int = 1200,
    ack_frame: Optional[int] = None,
    device_mode: str = "baseline",
    simulated_loss: bool = False,
    audit_timestamp: Optional[str] = None,
) -> dict:
    p, cfg = load_context(root)
    scan = run_scan(p, cfg, scan_csv=scan_csv, seed=seed)
    deploy = None
    hop = None
    audit = None
    verdicts: Dict[str, str] = {"scan": scan["verdict"]}

    if command in ("deploy", "hop", "audit", "show"):
        deploy = run_deploy(
            p, cfg, scan,
            primary_mhz=primary_mhz,
            standby_mhz=standby_mhz,
            mode=mode,
        )
        verdicts["deploy"] = deploy["verdict"]
    if command in ("hop", "audit", "show"):
        hop = run_hop(
            p, cfg, deploy,
            current_frame=current_frame,
            target_frame=target_frame,
            ack_frame=ack_frame,
            device_mode=device_mode,
            simulated_loss=simulated_loss,
        )
        verdicts["hop"] = hop["verdict"]
    if command in ("audit", "show"):
        audit = run_audit(
            p, cfg, deploy, hop,
            telemetry_csv=telemetry_csv,
            links=links,
            seed=seed,
            m3_report_json=m3_report_json,
            audit_timestamp=audit_timestamp,
        )
        verdicts["audit"] = audit["verdict"]

    overall = "PASS" if all(v == "PASS" for v in verdicts.values()) else "FAIL"
    return {
        "schema": SCHEMA,
        "tool": "wmas_workbench",
        "command": command,
        "seed": seed,
        "fallback_count": p.fallback_count,
        "yaml_files": list(p.files),
        "param_anchors": {
            "uhf_low_mhz": cfg.uhf_low_mhz,
            "uhf_high_mhz": cfg.uhf_high_mhz,
            "occupied_bw_mhz": cfg.occupied_bw_mhz,
            "tv_channel_mhz": cfg.tv_channel_mhz,
            "uhf_erp_dbm": cfg.uhf_erp_dbm,
            "uhf_eirp_dbm": cfg.uhf_eirp_dbm,
            "ctrl_24ghz_eirp_dbm": cfg.ctrl_24ghz_eirp_dbm,
            "remap_standby_min_sep_mhz": float(p.get("remap_standby_min_sep_mhz")),
            "ctrl_default_map_id": int(p.get("ctrl_default_map_id")),
            "d7_mesh_preload_lead_frames": int(p.get("d7_mesh_preload_lead_frames")),
            "d7_mesh_preload_lead_ms": float(p.get("d7_mesh_preload_lead_ms")),
            "frames_per_s": int(p.get("frames_per_s")),
            "m5_hop_delivery_pct": float(p.get("m5_hop_delivery_pct")),
        },
        "scan": scan,
        "deploy": deploy,
        "hop": hop,
        "audit": audit,
        "verdicts": verdicts,
        "overall_verdict": overall,
        "assumptions": list(ASSUMPTIONS),
        "param_provenance": p.provenance(),
    }


def _md_table(headers: Sequence[str], rows: Sequence[Sequence]) -> List[str]:
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join(["---"] * len(headers)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return out


def render_markdown(payload: dict) -> str:
    L: List[str] = [
        "# M6 WMAS Workbench Orchestration Report",
        "",
        f"* tool: `{payload['tool']}`  schema: `{payload['schema']}`  "
        f"command: `{payload['command']}`  seed: `{payload['seed']}`",
        f"* **fallback_count: {payload['fallback_count']}** (zero silent YAML fallbacks)",
        f"* overall verdict: **{payload['overall_verdict']}**",
        "",
        "## Verdicts",
    ]
    L += _md_table(["stage", "verdict"], sorted(payload["verdicts"].items()))
    L.append("")

    sc = payload["scan"]
    L += [
        "## 1. Spectrum Scan & Candidate Scoring",
        "",
        f"* source: `{sc['scan_source']}`  candidates: `{sc['total_candidates']}`  "
        f"eligible: `{sc['eligible_count']}`  RK-7 flagged: `{sc['rk7_flagged_count']}`",
        "",
    ]
    L += _md_table(
        ["carrier [MHz]", "eligible", "score", "headroom [dB]", "occ [%]",
         "RK-7", "4th harm [MHz]", "Quad-Link hits", "flags"],
        [[
            c["carrier_mhz"], c["eligible"], c["score"], c["headroom_db"], c["occupancy_pct"],
            "YES" if c["rk7_any_overlap"] else "-",
            c["center_harmonic_mhz"],
            ",".join(c["rk7_quadlink_channels"]) or "-",
            ",".join(c["flags"]) or "-",
        ] for c in sc["candidates"]],
    )
    L.append("")

    dep = payload.get("deploy")
    if dep is not None:
        L += ["## 2. Working-Set & Standby-Slot Deployment", ""]
        L += _md_table(["item", "value"], [
            ("mode / total ch", f"{dep.get('mode')} / {dep.get('total_tdd_channels')}"),
            ("primary [MHz]", dep.get("primary_mhz")),
            ("standby [MHz]", dep.get("standby_mhz")),
            ("separation [MHz] (gate)", f"{dep.get('standby_separation_mhz')} (>= {dep.get('min_standby_sep_mhz')})"),
            ("default Map 0 fallback", f"Map {dep.get('default_map_id')} @ {dep.get('default_map0_carrier_mhz')} MHz"),
            ("RQ-18 density [ch/MHz]", f"{dep.get('tdd_channel_density_ch_per_mhz')} (>= {dep.get('tdd_channel_density_min')})"),
            ("DL Ctrl SC CRC", f"{dep.get('dl_ctrl_sc', {}).get('crc_hex')} ok={dep.get('dl_ctrl_sc', {}).get('crc_ok')}"),
            ("verdict", dep["verdict"]),
        ])
        if dep.get("errors"):
            L += ["", "Errors: " + "; ".join(dep["errors"])]
        L.append("")

    hop = payload.get("hop")
    if hop is not None:
        L += ["## 3. Hop Orchestration & D7 Preload Scheduling", ""]
        L += _md_table(["item", "value"], [
            ("current -> target frame", f"{hop['current_frame']} -> {hop['target_frame']}"),
            ("D7 preload deadline frame", hop["preload_deadline_frame"]),
            ("ACK frame", hop["ack_frame"]),
            ("lead [frames / ms]", f"{hop['actual_lead_frames']} / {hop['actual_lead_ms']} (req >= {hop['required_lead_frames']} / {hop['required_lead_ms']})"),
            ("split-brain Map 0 active", hop["split_brain_fallback_active"]),
            ("effective map_id", hop["effective_map_id"]),
            ("coex mic duty [%]", hop["coex_gating"]["mic_rx_duty_pct"]),
            ("verdict", hop["verdict"]),
        ])
        if hop.get("autonomous_remap"):
            rm = hop["autonomous_remap"]
            L.append("")
            L.append(
                f"RK-2 autonomous remap: swap@{rm['swap_frame']} return@{rm['return_frame']} "
                f"dwell={rm['dwell_observed_frames']}f float==fixed:{rm['float_vs_fixed_exact_match']}"
            )
        if hop.get("errors"):
            L += ["", "Errors: " + "; ".join(hop["errors"])]
        L.append("")

    aud = payload.get("audit")
    if aud is not None:
        s = aud["summary"]
        L += [
            "## 4. Live Link Matrix & IMDA Regulatory Compliance Audit Log",
            "",
            f"* telemetry source: `{aud['telemetry_source']}`  links: `{s['pass_links']}/{s['total_links']}` PASS",
            f"* operational states: `{aud['operational_state_counts']}`",
            f"* audit log SHA-256: `{aud['audit_log_sha256']}`",
            "",
        ]
        L += _md_table(
            ["audit id", "requirement", "limit", "status", "verdict"],
            [[e["id"], e["requirement"], e["limit"], e["regulatory_status"], e["verdict"]]
             for e in aud["imda_audit_log"]],
        )
        L.append("")

    L += ["## Assumptions (non-repo estimates)", ""]
    for a in payload["assumptions"]:
        L.append(f"* {a}")
    L.append("")
    return "\n".join(L)


def write_outputs(payload: dict, out_json: Optional[str], out_md: Optional[str]) -> None:
    if out_json:
        os.makedirs(os.path.dirname(os.path.abspath(out_json)), exist_ok=True)
        with open(out_json, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(payload, fh, indent=2, sort_keys=True)
            fh.write("\n")
    if out_md:
        os.makedirs(os.path.dirname(os.path.abspath(out_md)), exist_ok=True)
        with open(out_md, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(render_markdown(payload))


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="Milestone M6 WMAS Workbench orchestration CLI (zero YAML fallbacks)."
    )
    ap.add_argument(
        "command",
        nargs="?",
        default="show",
        choices=("scan", "deploy", "hop", "audit", "show"),
        help="workflow stage to run (default: show = full end-to-end workflow)",
    )
    ap.add_argument("--scan-csv", default=None, help="spectrum scan CSV input")
    ap.add_argument("--telemetry-csv", default=None, help="live link telemetry CSV input")
    ap.add_argument("--m3-report-json", default=None, help="optional graded M3 JSON for IMDA item 3")
    ap.add_argument("--links", type=int, default=16, help="synthetic link count (default: 16)")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--mode", choices=("10pair", "8pair"), default="10pair")
    ap.add_argument("--primary-mhz", type=float, default=None)
    ap.add_argument("--standby-mhz", type=float, default=None)
    ap.add_argument("--current-frame", type=int, default=1000)
    ap.add_argument("--target-frame", type=int, default=1200)
    ap.add_argument("--ack-frame", type=int, default=None)
    ap.add_argument("--device-mode", choices=("baseline", "extended_rx"), default="baseline")
    ap.add_argument("--simulated-loss", action="store_true")
    ap.add_argument("--audit-timestamp", default=None, help="optional ISO timestamp (omitted=deterministic)")
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    return ap


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if args.links < 1:
        print("[workbench] error: --links must be >= 1", file=sys.stderr)
        return 2
    try:
        payload = run_workflow(
            command=args.command,
            scan_csv=args.scan_csv,
            telemetry_csv=args.telemetry_csv,
            m3_report_json=args.m3_report_json,
            links=args.links,
            seed=args.seed,
            mode=args.mode,
            primary_mhz=args.primary_mhz,
            standby_mhz=args.standby_mhz,
            current_frame=args.current_frame,
            target_frame=args.target_frame,
            ack_frame=args.ack_frame,
            device_mode=args.device_mode,
            simulated_loss=args.simulated_loss,
            audit_timestamp=args.audit_timestamp,
        )
        write_outputs(payload, args.out_json, args.out_md)
    except (WorkbenchInputError, KeyError, ValueError, OSError) as exc:
        print(f"[workbench] error: {exc}", file=sys.stderr)
        return 2

    print(
        f"[workbench] cmd={payload['command']} fallback_count={payload['fallback_count']} "
        f"overall={payload['overall_verdict']} verdicts={payload['verdicts']}"
    )
    if args.out_json:
        print(f"[workbench] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[workbench] wrote MD:   {args.out_md}")
    return 0 if payload["overall_verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
