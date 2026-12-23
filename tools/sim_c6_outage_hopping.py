#!/usr/bin/env python3
"""C6 correlated-outage, burst-error & standby-slot hopping simulator (Area 2).

Evaluates how burst errors that exceed the interleaver depth, correlated
band-wide fades / body shadowing, and finite D7 hop-preload lead / delivery
reliability interact with the RK-1/RK-2 autonomous remap state machine
(``reference/wmas_ref/ctrl_plane.py``) against the C6 show-hour outage gate
(``<= 1`` outage event ``> 2 ms`` per show-hour) and ``frame_loss_target``.

REUSES ``wmas_ref.ctrl_plane.RemapStateMachine`` and ``select_standby_slot``
directly (no reimplementation) and reads every numeric anchor from
``params/*.yaml`` through a stdlib-only flow-dict loader with zero silent
fallbacks.

Three distinct quantities are tracked (eco/BACKLOG.adoc Area 3):
  * physical RF SNR  -- thermal input SNR (``dl_snr_nominal_db``), reduced by
    interferer bursts / body shadowing; drives the remap state machine.
  * effective SINR   -- thermal SNR combined with the EVM floor and estimation
    NMSE (``1/SINR = 1/SNR + EVM^2 + NMSE``); caps at the DFT ceiling.
  * frame-loss prob  -- analytic logistic waterfall of effective SINR.

Method: importance-sampled / event-driven.  Representative disruption events
are stepped frame-by-frame through the real state machine; outage probability
per event and loss fraction are scaled to a show-hour by an assumed event
arrival rate.  Deterministic under a fixed ``--seed``.  stdlib + numpy only.
"""
from __future__ import annotations

import argparse
import csv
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
from wmas_ref import ctrl_plane as cp  # noqa: E402  (reuse, do not reimplement)

_PARAM_FILES = (
    "ctrl_plane.yaml", "system_requirements.yaml", "link_budget.yaml",
    "phy_numerology.yaml", "verif_gates.yaml",
)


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


# ---- analytic channel / frame-loss model (choices tagged ASSUMPTION) -------
# ASSUMPTION: effective SINR combines thermal SNR, EVM floor and estimation
# NMSE as 1/SINR = 1/SNR_thermal + EVM^2 + NMSE_est (B §10-11 / M3-RF-1).  The
# DFT CP-windowed smoother NMSE (dl_est_nmse_200ns_k0_db) is the nominal
# estimation quality, giving the dl_sinr_dft_ceiling_db ceiling at nominal SNR.
def effective_sinr_db(snr_thermal_db, evm_db: float, nmse_db: float):
    snr = np.asarray(snr_thermal_db, dtype=float)
    inv = (np.power(10.0, -snr / 10.0) + 10.0 ** (evm_db / 10.0)
           + 10.0 ** (nmse_db / 10.0))
    return -10.0 * np.log10(inv)


@dataclass
class FerModel:
    """Logistic FER waterfall anchored to the spec frame_loss_target.

    ASSUMPTION: FER = 1/(1+exp((SINR-SINR50)/slope)); SINR50 =
    dl_req_esn0_deff5_db + fer50_offset_db; slope chosen so FER at the nominal
    DFT-ceiling effective SINR equals frame_loss_target.  Analytic surrogate for
    the ~K=7 short-block waterfall, not a bit-level FEC sim (M3-RF-1 replaces it
    with measured PER).
    """
    req_esn0_db: float
    sinr50_db: float
    slope_db: float
    floor_fer: float

    @classmethod
    def from_params(cls, p: ParamStore, fer50_offset_db: float = 2.0) -> "FerModel":
        req = float(p.get("dl_req_esn0_deff5_db"))
        target = float(p.get("frame_loss_target"))
        evm = float(p.get("dl_evm_floor_db"))
        nmse = float(p.get("dl_est_nmse_200ns_k0_db"))
        snr_nom = float(p.get("dl_snr_nominal_db"))
        ceiling = float(effective_sinr_db(snr_nom, evm, nmse))
        sinr50 = req + fer50_offset_db
        slope = (ceiling - sinr50) / math.log(1.0 / target - 1.0)
        return cls(req, sinr50, slope, target)

    def prob(self, sinr_db):
        z = np.clip((np.asarray(sinr_db, dtype=float) - self.sinr50_db) / self.slope_db,
                    -700.0, 700.0)
        return 1.0 / (1.0 + np.exp(z))


def outage_run_lengths(lost: Sequence[int], threshold_frames: int) -> List[int]:
    """Contiguous lost-frame run lengths strictly greater than threshold.

    A run of exactly ``threshold_frames`` (= outage_event_duration_ms) is NOT an
    outage; only runs ``> threshold_frames`` count (C6 uses ``> 2 ms``).
    """
    arr = np.asarray(lost, dtype=bool)
    if arr.size == 0:
        return []
    d = np.diff(np.concatenate(([0], arr.view(np.int8), [0])))
    starts = np.where(d == 1)[0]
    ends = np.where(d == -1)[0]
    return [int(e - s) for s, e in zip(starts, ends) if (e - s) > threshold_frames]


@dataclass
class SimConfig:
    seed: int = 20261222
    hours: float = 1.0
    quick: bool = False
    evm_db: float = -34.0
    nmse_db: float = -51.5
    snr_nominal_db: float = 42.4
    body_loss_db: float = 15.0
    # ASSUMPTION: frame-to-frame reported-SNR measurement noise (dB, gaussian).
    meas_noise_db: float = 1.0
    # ASSUMPTION: benign-fluctuation stress noise for the false-swap study (dB).
    benign_stress_db: float = 1.5
    # ASSUMPTION: interleaver / cross-frame-rotation burst-correction depth
    # (frames).  Contiguous disrupted runs <= depth are corrected by K=7 FEC +
    # PREREQ-1 cross-frame rotation; longer runs exceed it.
    interleaver_depth_frames: int = 8
    # ASSUMPTION: mean primary-slot interferer-burst arrival rate (events/hour)
    # used to scale importance-sampled outage probability to a show-hour.
    burst_rate_per_hour: float = 60.0
    # ASSUMPTION: Gilbert-Elliott band-wide shadow.  mean_bad_ms = tau_corr_ms;
    # bad_duty = fraction of time blocked; depth = excess band-wide loss (dB).
    ge_mean_bad_ms: float = 50.0
    ge_bad_duty: float = 0.02
    ge_depth_db: float = 15.0
    pre_frames: int = 50
    post_frames: int = 400
    n_events_full: int = 200
    n_events_quick: int = 40
    sweep_lambdas: Tuple[float, ...] = (0.90, 0.95, 0.98, 0.99)
    sweep_swaps: Tuple[float, ...] = (-1.5, -3.0, -5.0)
    frame_ms: float = 0.5
    frames_per_s: int = 2000
    outage_threshold_frames: int = 4
    outage_max_per_hour: float = 1.0
    frame_loss_target: float = 1e-7
    primary_mhz: float = 650.0
    standby_mhz: float = 666.0
    fallback_count: int = 0

    @property
    def n_events(self) -> int:
        return self.n_events_quick if self.quick else self.n_events_full

    @property
    def show_hour_frames(self) -> int:
        return int(round(self.frames_per_s * 3600 * self.hours))


def build_config(p: ParamStore, seed: int, hours: float, quick: bool) -> SimConfig:
    fps = int(p.get("frames_per_s"))
    frame_ms = float(p.get("superframe_us")) / 1000.0
    outage_ms = float(p.get("outage_event_duration_ms"))
    thr = int(math.ceil(outage_ms / frame_ms))
    primary = 650.0
    standby = cp.select_standby_slot(
        primary, [primary + 8.0, primary + 16.0, primary - 16.0],
        min_sep_mhz=float(p.get("remap_standby_min_sep_mhz")))
    return SimConfig(
        seed=seed, hours=hours, quick=quick,
        evm_db=float(p.get("dl_evm_floor_db")),
        nmse_db=float(p.get("dl_est_nmse_200ns_k0_db")),
        snr_nominal_db=float(p.get("dl_snr_nominal_db")),
        body_loss_db=float(p.get("dl_body_loss_db")),
        frame_ms=frame_ms, frames_per_s=fps, outage_threshold_frames=thr,
        outage_max_per_hour=float(p.get("outage_events_max_per_show_hour")),
        frame_loss_target=float(p.get("frame_loss_target")),
        primary_mhz=primary, standby_mhz=standby, fallback_count=p.fallback_count)


@dataclass
class WindowResult:
    outage_runs: List[int]
    lost_frames: int
    total_frames: int
    swap_latency_frames: Optional[int]
    standby_frames: int
    n_swaps: int
    n_returns: int
    false_swap: bool


def simulate_window(primary_thermal, standby_thermal, noise, onset: int,
                    cfg: SimConfig, fer: FerModel, hopping: bool,
                    preload_ok: bool, lam: float, swap_offset: float,
                    rng: np.random.Generator, hop_delay_frames: int = 0) -> WindowResult:
    """Step one disruption window through the real RemapStateMachine.

    The FSM observes the *physical RF SNR* of the active slot plus measurement
    noise (ASSUMPTION: RK-1 reported DL SNR aggregate = thermal RF SNR estimate;
    reference latched to dl_snr_nominal_db).  Frame loss is drawn from the
    effective-SINR FER of the active slot.  A 1-frame detection/activation
    overhead applies.  ``hop_delay_frames`` models the D7 mesh preload lead.
    If hopping is disabled or the preload missed, the device falls back to
    deterministic Map 0 (primary) even when the FSM says standby (split-brain).
    """
    W = len(primary_thermal)
    primary_disrupted = primary_thermal < (cfg.snr_nominal_db - 0.5)
    # Fast path: device stays on primary (no hopping, or D7 preload missed ->
    # deterministic Map 0 fallback).  No FSM transitions are possible.
    if not hopping or not preload_ok:
        active = np.zeros(W, dtype=np.int8)
        n_swaps = n_returns = 0
        activation_frame = None
    else:
        sm = cp.RemapStateMachine(cfg.snr_nominal_db, lam=lam, swap_offset_db=swap_offset,
                                  return_offset_db=float(cp.REMAP_RETURN_OFFSET_DB),
                                  dwell_frames=int(cp.REMAP_DWELL_FRAMES),
                                  cooldown_frames=int(cp.REMAP_COOLDOWN_FRAMES))
        pt_l = primary_thermal.tolist(); st_l = standby_thermal.tolist(); nz_l = noise.tolist()
        active_l = [0] * W
        state = "primary"; standby_since = None; activation_frame = None
        for t in range(W):
            if state == "standby":
                if standby_since is None:
                    standby_since = t
                a = 1 if (t - standby_since) >= hop_delay_frames else 0
                if a == 1 and activation_frame is None:
                    activation_frame = t
            else:
                a = 0; standby_since = None
            active_l[t] = a
            obs = (pt_l[t] if a == 0 else st_l[t]) + nz_l[t]
            state = sm.update(obs)
        active = np.asarray(active_l, dtype=np.int8)
        n_swaps = sm.swaps; n_returns = sm.returns
    therm = np.where(active == 0, primary_thermal, standby_thermal)
    sinr = effective_sinr_db(therm, cfg.evm_db, cfg.nmse_db)
    disrupted = sinr < fer.sinr50_db
    prob = fer.prob(sinr)
    depth = cfg.interleaver_depth_frames
    if depth > 0:
        d = np.diff(np.concatenate(([0], disrupted.view(np.int8), [0])))
        s = np.where(d == 1)[0]
        e = np.where(d == -1)[0]
        for a, b in zip(s, e):
            if (b - a) <= depth:
                prob[a:b] = fer.floor_fer
    lost = rng.random(W) < prob
    runs = outage_run_lengths(lost, cfg.outage_threshold_frames)
    false_swap = False
    if activation_frame is not None:
        false_swap = not bool(primary_disrupted[min(activation_frame, W - 1)])
    return WindowResult(
        outage_runs=runs, lost_frames=int(lost.sum()), total_frames=W,
        swap_latency_frames=(activation_frame - onset) if activation_frame is not None else None,
        standby_frames=int(active.sum()), n_swaps=n_swaps, n_returns=n_returns,
        false_swap=false_swap)


def _burst_window(cfg: SimConfig, depth_db: float, dur_frames: int,
                  bandwide: bool, rng: np.random.Generator):
    pre, post = cfg.pre_frames, cfg.post_frames
    W = pre + dur_frames + post
    pt = np.full(W, cfg.snr_nominal_db)
    st = np.full(W, cfg.snr_nominal_db)
    pt[pre:pre + dur_frames] -= depth_db
    if bandwide:
        st[pre:pre + dur_frames] -= depth_db
    noise = rng.normal(0.0, cfg.meas_noise_db, W)
    return pt, st, noise, pre


# ===========================================================================
# Regime runners.
# ===========================================================================
def _aggregate(cfg: SimConfig, fer: FerModel, results: List[WindowResult],
               events_per_hour: float, base_row: dict) -> dict:
    n = len(results)
    runs = [L for r in results for L in r.outage_runs]
    outage_total = len(runs)
    outage_prob = outage_total / n if n else 0.0
    runs_ms = [L * cfg.frame_ms for L in runs]
    p99 = float(np.percentile(runs_ms, 99)) if runs_ms else 0.0
    mx = float(max(runs_ms)) if runs_ms else 0.0
    lats = [r.swap_latency_frames for r in results if r.swap_latency_frames is not None]
    mean_lat_frames = float(np.mean(lats)) if lats else None
    mean_lat_ms = mean_lat_frames * cfg.frame_ms if mean_lat_frames is not None else None
    false_swaps = sum(1 for r in results if r.false_swap)
    standby = sum(r.standby_frames for r in results)
    total_frames = sum(r.total_frames for r in results)
    lost = sum(r.lost_frames for r in results)
    lost_per_event = lost / n if n else 0.0
    win_per_event = total_frames / n if n else 0.0
    clean_frames = max(0.0, cfg.show_hour_frames - win_per_event * events_per_hour)
    lost_ph = lost_per_event * events_per_hour + fer.floor_fer * clean_frames
    total_fer = lost_ph / cfg.show_hour_frames if cfg.show_hour_frames else 0.0
    out_per_hour = outage_prob * events_per_hour
    row = dict(base_row)
    row.update({
        "n_events": n,
        "outage_events_total": outage_total,
        "outage_prob_per_event": round(outage_prob, 6),
        "events_per_hour": round(events_per_hour, 3),
        "outage_events_per_show_hour": round(out_per_hour, 6),
        "p99_outage_ms": round(p99, 4),
        "max_outage_ms": round(mx, 4),
        "mean_swap_latency_frames": round(mean_lat_frames, 3) if mean_lat_frames is not None else "",
        "mean_swap_latency_ms": round(mean_lat_ms, 4) if mean_lat_ms is not None else "",
        "false_swaps_per_hour": round(false_swaps / n * events_per_hour, 6) if n else 0.0,
        "standby_dwell_fraction": round(standby / total_frames, 6) if total_frames else 0.0,
        "total_fer": float(f"{total_fer:.6e}"),
        "c6_pass": bool(out_per_hour <= cfg.outage_max_per_hour),
        "fer_pass": bool(total_fer <= cfg.frame_loss_target),
        "yaml_fallbacks": cfg.fallback_count,
    })
    return row


def _event_rng(cfg: SimConfig, scen: int, i: int) -> np.random.Generator:
    return np.random.default_rng([cfg.seed, scen, i])


def run_regime_a(cfg: SimConfig, fer: FerModel, p: ParamStore) -> List[dict]:
    """Regime A: primary-slot interferer bursts, standby clean (>= 16 MHz)."""
    durations_ms = [0.5, 1, 2, 5, 10, 50, 200, 500]
    depths_db = [5, 10, 15, 25]
    if cfg.quick:
        durations_ms = [1, 5, 50, 200]
        depths_db = [10, 15, 25]
    rows = []
    scen = 0
    ev_ph = cfg.burst_rate_per_hour * cfg.hours
    for dur_ms in durations_ms:
        dur = max(1, int(round(dur_ms / cfg.frame_ms)))
        for depth in depths_db:
            for hopping in (False, True):
                scen += 1
                results = []
                for i in range(cfg.n_events):
                    rng = _event_rng(cfg, scen, i)
                    pt, st, noise, onset = _burst_window(cfg, depth, dur, False, rng)
                    results.append(simulate_window(
                        pt, st, noise, onset, cfg, fer, hopping, True,
                        cp.REMAP_EMA_LAMBDA, cp.REMAP_SWAP_OFFSET_DB, rng))
                rows.append(_aggregate(cfg, fer, results, ev_ph, {
                    "regime": "A_burst", "scenario": f"dur{dur_ms}ms_depth{depth}dB",
                    "hopping": "on" if hopping else "off",
                    "ema_lambda": cp.REMAP_EMA_LAMBDA,
                    "swap_offset_db": cp.REMAP_SWAP_OFFSET_DB,
                    "dwell_frames": cp.REMAP_DWELL_FRAMES,
                    "cooldown_frames": cp.REMAP_COOLDOWN_FRAMES,
                    "burst_duration_ms": dur_ms, "burst_depth_db": depth,
                    "bandwide": False, "preload_delivery_pct": ""}))
    return rows


def run_regime_b(cfg: SimConfig, fer: FerModel, p: ParamStore) -> List[dict]:
    """Regime B: correlated band-wide shadowing (Gilbert-Elliott), both slots."""
    rows = []
    scen = 1000
    for tau_ms in ([20.0, 50.0, 100.0] if not cfg.quick else [50.0]):
        mbf = max(1.0, tau_ms / cfg.frame_ms)
        ev_ph = cfg.ge_bad_duty * cfg.frames_per_s * 3600 * cfg.hours / mbf
        for hopping in (False, True):
            scen += 1
            results = []
            for i in range(cfg.n_events):
                rng = _event_rng(cfg, scen, i)
                dur = max(1, min(int(rng.geometric(1.0 / mbf)), 4000))
                pt, st, noise, onset = _burst_window(cfg, cfg.ge_depth_db, dur, True, rng)
                results.append(simulate_window(
                    pt, st, noise, onset, cfg, fer, hopping, True,
                    cp.REMAP_EMA_LAMBDA, cp.REMAP_SWAP_OFFSET_DB, rng))
            rows.append(_aggregate(cfg, fer, results, ev_ph, {
                "regime": "B_shadow", "scenario": f"GE_tau{tau_ms}ms_depth{cfg.ge_depth_db}dB",
                "hopping": "on" if hopping else "off",
                "ema_lambda": cp.REMAP_EMA_LAMBDA,
                "swap_offset_db": cp.REMAP_SWAP_OFFSET_DB,
                "dwell_frames": cp.REMAP_DWELL_FRAMES,
                "cooldown_frames": cp.REMAP_COOLDOWN_FRAMES,
                "burst_duration_ms": tau_ms, "burst_depth_db": cfg.ge_depth_db,
                "bandwide": True, "preload_delivery_pct": ""}))
    return rows


def run_regime_c(cfg: SimConfig, fer: FerModel, p: ParamStore) -> List[dict]:
    """Regime C: interferer burst + imperfect D7 preload / Map 0 split-brain."""
    rows = []
    m5 = float(p.get("m5_hop_delivery_pct"))
    lead = int(p.get("d7_mesh_preload_lead_frames"))
    depth, dur_ms = 25.0, 50.0
    dur = int(dur_ms / cfg.frame_ms)
    ev_ph = cfg.burst_rate_per_hour * cfg.hours
    deliveries = [m5, 99.0, 95.0] if not cfg.quick else [m5, 95.0]
    leads = [0, lead] if not cfg.quick else [0, lead]
    scen = 2000
    for deliv in deliveries:
        for lead_frames in leads:
            scen += 1
            results = []
            fallbacks = 0
            for i in range(cfg.n_events):
                rng = _event_rng(cfg, scen, i)
                pt, st, noise, onset = _burst_window(cfg, depth, dur, False, rng)
                preload_ok = bool(rng.random() < deliv / 100.0)
                if not preload_ok:
                    fallbacks += 1
                results.append(simulate_window(
                    pt, st, noise, onset, cfg, fer, True, preload_ok,
                    cp.REMAP_EMA_LAMBDA, cp.REMAP_SWAP_OFFSET_DB, rng,
                    hop_delay_frames=lead_frames))
            row = _aggregate(cfg, fer, results, ev_ph, {
                "regime": "C_preload", "scenario": f"deliv{deliv}pct_lead{lead_frames}f",
                "hopping": "on", "ema_lambda": cp.REMAP_EMA_LAMBDA,
                "swap_offset_db": cp.REMAP_SWAP_OFFSET_DB,
                "dwell_frames": cp.REMAP_DWELL_FRAMES,
                "cooldown_frames": cp.REMAP_COOLDOWN_FRAMES,
                "burst_duration_ms": dur_ms, "burst_depth_db": depth,
                "bandwide": False, "preload_delivery_pct": deliv})
            row["map0_fallbacks"] = fallbacks
            row["preload_lead_frames"] = lead_frames
            rows.append(row)
    return rows


def _benign_false_swap_run(cfg: SimConfig, lam: float, swap: float,
                           n_frames: int, scen: int) -> dict:
    rng = np.random.default_rng([cfg.seed, scen, 777])
    sm = cp.RemapStateMachine(cfg.snr_nominal_db, lam=lam, swap_offset_db=swap)
    noise = rng.normal(0.0, cfg.benign_stress_db, n_frames)
    false_swaps = 0
    pingpong = 0
    last_return = -10 ** 9
    state = "primary"
    for t in range(n_frames):
        prev = state
        state = sm.update(cfg.snr_nominal_db + noise[t])
        if prev == "primary" and state == "standby":
            false_swaps += 1
            if t - last_return <= cfg.post_frames:
                pingpong += 1
        if prev == "standby" and state == "primary":
            last_return = t
    scale = cfg.frames_per_s * 3600 * cfg.hours / n_frames
    return {"false_swaps_per_hour": false_swaps * scale,
            "pingpong_per_hour": pingpong * scale,
            "returns_per_hour": sm.returns * scale}


def run_regime_d(cfg: SimConfig, fer: FerModel, p: ParamStore) -> List[dict]:
    """Regime D: hopping-policy sensitivity (read-only trade study)."""
    rows = []
    depth, dur_ms = 15.0, 50.0
    dur = int(dur_ms / cfg.frame_ms)
    ev_ph = cfg.burst_rate_per_hour * cfg.hours
    benign_frames = 20000 if not cfg.quick else 4000
    scen = 3000
    for lam in cfg.sweep_lambdas:
        for swap in cfg.sweep_swaps:
            scen += 1
            results = []
            for i in range(cfg.n_events):
                rng = _event_rng(cfg, scen, i)
                pt, st, noise, onset = _burst_window(cfg, depth, dur, False, rng)
                results.append(simulate_window(
                    pt, st, noise, onset, cfg, fer, True, True, lam, swap, rng))
            row = _aggregate(cfg, fer, results, ev_ph, {
                "regime": "D_sweep", "scenario": f"lam{lam}_swap{swap}",
                "hopping": "on", "ema_lambda": lam, "swap_offset_db": swap,
                "dwell_frames": cp.REMAP_DWELL_FRAMES,
                "cooldown_frames": cp.REMAP_COOLDOWN_FRAMES,
                "burst_duration_ms": dur_ms, "burst_depth_db": depth,
                "bandwide": False, "preload_delivery_pct": ""})
            benign = _benign_false_swap_run(cfg, lam, swap, benign_frames, scen)
            row["false_swaps_per_hour"] = round(benign["false_swaps_per_hour"], 6)
            row["pingpong_per_hour"] = round(benign["pingpong_per_hour"], 6)
            rows.append(row)
    return rows


# ===========================================================================
# Clean-channel sanity, aggregation dispatch, export, CLI.
# ===========================================================================
REQUIRED_PARAMS = (
    "remap_ema_lambda", "remap_swap_offset_db", "remap_return_offset_db",
    "remap_dwell_frames", "remap_cooldown_frames", "remap_standby_min_sep_mhz",
    "d7_mesh_preload_lead_frames", "frame_loss_target", "outage_event_duration_ms",
    "outage_events_max_per_show_hour", "dl_snr_nominal_db", "dl_body_loss_db",
    "dl_evm_floor_db", "dl_est_nmse_200ns_k0_db", "dl_req_esn0_deff5_db",
    "dl_req_esn0_deff6_db", "dl_sinr_dft_ceiling_db", "dl_sinr_sr1_gate_db",
    "frames_per_s", "superframe_us", "m5_hop_delivery_pct",
)


def clean_sanity(cfg: SimConfig, fer: FerModel, n_frames: int = 20000,
                 seed: int = 0) -> dict:
    """Benign nominal-SNR trace: expect 0 outage events and 0 false swaps."""
    rng = np.random.default_rng([cfg.seed, 99999, seed])
    pt = np.full(n_frames, cfg.snr_nominal_db)
    st = np.full(n_frames, cfg.snr_nominal_db)
    noise = rng.normal(0.0, cfg.meas_noise_db, n_frames)
    r = simulate_window(pt, st, noise, 0, cfg, fer, True, True,
                        cp.REMAP_EMA_LAMBDA, cp.REMAP_SWAP_OFFSET_DB, rng)
    return {"outage_events": len(r.outage_runs), "false_swaps": r.n_swaps,
            "lost_frames": r.lost_frames,
            "total_fer": r.lost_frames / n_frames if n_frames else 0.0}


def collect_rows(mode: str, cfg: SimConfig, fer: FerModel, p: ParamStore) -> List[dict]:
    rows: List[dict] = []
    if mode in ("all", "burst"):
        rows += run_regime_a(cfg, fer, p)
    if mode in ("all", "shadow"):
        rows += run_regime_b(cfg, fer, p)
    if mode in ("all", "preload"):
        rows += run_regime_c(cfg, fer, p)
    if mode in ("all", "sweep"):
        rows += run_regime_d(cfg, fer, p)
    return rows


_BASE_COLS = [
    "regime", "scenario", "hopping", "ema_lambda", "swap_offset_db",
    "dwell_frames", "cooldown_frames", "burst_duration_ms", "burst_depth_db",
    "bandwide", "preload_delivery_pct", "n_events", "outage_events_total",
    "outage_prob_per_event", "events_per_hour", "outage_events_per_show_hour",
    "p99_outage_ms", "max_outage_ms", "mean_swap_latency_frames",
    "mean_swap_latency_ms", "false_swaps_per_hour", "standby_dwell_fraction",
    "total_fer", "c6_pass", "fer_pass", "yaml_fallbacks",
]
_EXTRA_COLS = ["map0_fallbacks", "preload_lead_frames", "pingpong_per_hour"]


def _csv_columns(rows: List[dict]) -> List[str]:
    cols = list(_BASE_COLS)
    for c in _EXTRA_COLS:
        if any(c in r for r in rows):
            cols.append(c)
    return cols


def write_csv(rows: List[dict], path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    cols = _csv_columns(rows)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols, restval="")
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})


def build_payload(mode: str, cfg: SimConfig, p: ParamStore,
                  rows: List[dict]) -> dict:
    return {
        "tool": "sim_c6_outage_hopping",
        "mode": mode, "seed": cfg.seed, "hours": cfg.hours, "quick": cfg.quick,
        "yaml_fallbacks": p.fallback_count,
        "reuse": {
            "RemapStateMachine": "wmas_ref.ctrl_plane.RemapStateMachine",
            "select_standby_slot": "wmas_ref.ctrl_plane.select_standby_slot",
            "primary_mhz": cfg.primary_mhz, "standby_mhz": cfg.standby_mhz,
            "standby_sep_mhz": abs(cfg.standby_mhz - cfg.primary_mhz),
        },
        "gates": {
            "outage_event_duration_ms": float(p.get("outage_event_duration_ms")),
            "outage_events_max_per_show_hour": cfg.outage_max_per_hour,
            "outage_threshold_frames": cfg.outage_threshold_frames,
            "frame_loss_target": cfg.frame_loss_target,
            "m5_hop_delivery_pct": float(p.get("m5_hop_delivery_pct")),
        },
        "assumptions": {
            "fer_model": "logistic waterfall anchored to frame_loss_target at DFT ceiling",
            "fer_sinr50_db": FerModel.from_params(p).sinr50_db,
            "fer_slope_db": FerModel.from_params(p).slope_db,
            "meas_noise_db": cfg.meas_noise_db,
            "benign_stress_db": cfg.benign_stress_db,
            "interleaver_depth_frames": cfg.interleaver_depth_frames,
            "burst_rate_per_hour": cfg.burst_rate_per_hour,
            "ge_mean_bad_ms": cfg.ge_mean_bad_ms, "ge_bad_duty": cfg.ge_bad_duty,
            "ge_depth_db": cfg.ge_depth_db,
            "method": "importance-sampled event-driven; per-event outage prob x arrival rate",
        },
        "param_provenance": p.provenance(),
        "rows": rows,
    }


def write_json(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, sort_keys=True)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="C6 correlated-outage & standby-slot hopping simulator")
    ap.add_argument("--mode", choices=["all", "burst", "shadow", "preload", "sweep"], default="all")
    ap.add_argument("--quick", action="store_true", help="reduced event counts / grid (<5 s)")
    ap.add_argument("--seed", type=int, default=20261222)
    ap.add_argument("--hours", type=float, default=1.0, help="show-hour equivalents")
    ap.add_argument("--out-csv", default=None)
    ap.add_argument("--out-json", default=None)
    args = ap.parse_args(argv)

    p = ParamStore(ROOT)
    p.require(REQUIRED_PARAMS)
    cfg = build_config(p, args.seed, args.hours, args.quick)
    fer = FerModel.from_params(p)
    rows = collect_rows(args.mode, cfg, fer, p)
    payload = build_payload(args.mode, cfg, p, rows)

    if args.out_csv:
        write_csv(rows, args.out_csv)
    if args.out_json:
        write_json(payload, args.out_json)

    n_c6_fail = sum(1 for r in rows if not r["c6_pass"])
    n_fer_fail = sum(1 for r in rows if not r["fer_pass"])
    print(f"[c6] mode={args.mode} quick={args.quick} seed={args.seed} hours={args.hours} "
          f"rows={len(rows)} yaml_fallbacks={p.fallback_count} "
          f"c6_fail={n_c6_fail} fer_fail={n_fer_fail}")
    print(f"[c6] standby={cfg.standby_mhz} MHz (sep {abs(cfg.standby_mhz-cfg.primary_mhz)} MHz), "
          f"FER50={fer.sinr50_db:.3f} dB slope={fer.slope_db:.4f} dB "
          f"outage_threshold={cfg.outage_threshold_frames} frames")
    if args.out_csv:
        print(f"[c6] wrote CSV: {args.out_csv}")
    if args.out_json:
        print(f"[c6] wrote JSON: {args.out_json}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
