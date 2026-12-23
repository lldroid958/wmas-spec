#!/usr/bin/env python3
"""2.4 GHz cross-project coexistence simulator + Coexistence Matrix generator.

Backlog driver : eco/BACKLOG.adoc "Area 5: Cross-Project Coexistence & System-Wide
                 Integration" (Quad-Link 2.4-A/B FHSS injection gap, RK-7 4th-harmonic
                 venue-planning gap).
Gates addressed: M3-RF-1 (E section 2/4, 2.4 GHz desense exposure) and M5 (E section 6,
                 `m5_hop_delivery_pct` hop-delivery reliability + D7 mesh preload lead).

What this tool IS
-----------------
A pure-Python (stdlib + numpy) discrete-event, sample-exact time/frequency geometry
simulator.  It answers, for the frozen WMAS TDD schedule:
  * when the 2.4 GHz mesh may transmit at all (`mesh_tx_enable`, reused from
    reference/wmas_ref/coex_gating.py, 2-sample / 208.3 ns setup lead),
  * how often a Quad-Link 2.4-A/B FHSS burst overlaps a mesh PDU in BOTH time and
    frequency, per mesh channel and per FHSS channel,
  * the resulting D7 50 ms preload delivery probability for 0/1/2/3 retransmissions,
  * worst-case consecutive-frame burst loss, and
  * exactly which ISM / mesh / FHSS / Wi-Fi channels the RK-7 UHF 4th harmonic hits.

What this tool IS NOT
---------------------
It produces NO desense, PER, SINR or dB numbers.  `m3_desense_max_db` (< 1 dB) is a
*measured* M3-RF-1 gate; this simulator only supplies the collision-exposure statistics
that the bench must convert into desense.  Any dB claim from this file would be
fabricated, so none is made.

Layer discipline (AGENTS.md): params win on values, the reference model wins on
bit-exact gating behavior.  Everything the repo does not state is tagged
`# ASSUMPTION:` inline and echoed into the JSON `provenance.assumptions` list.

Usage
-----
  python3 tools/sim_coex_2p4ghz.py --quick
  python3 tools/sim_coex_2p4ghz.py --uhf-ch-start-mhz 614 --retries 2 --frames 200000 \
      --quadlink-duty 0.1,0.25,0.5,0.75,1.0 --seed 20261222 \
      --out-json build/coex_2p4_matrix.json --out-csv build/coex_2p4_matrix.csv
  python3 tools/sim_coex_2p4ghz.py --uhf-ch-start-mhz 650 --quadlink-duty 0.5 --quick
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import math
import os
import re
import sys

import numpy as np

TOOL_VERSION = "1.0"

# --------------------------------------------------------------------------------------
# Repo-sourced constants (fallback values only; params/*.yaml wins whenever present).
# --------------------------------------------------------------------------------------
FALLBACK_PARAMS = {
    # name: (value, provenance)
    "f_s": (9600000, "params/phy_numerology.yaml B section 2"),
    "superframe_samples": (4800, "params/phy_numerology.yaml B section 2"),
    "superframe_us": (500.0, "params/phy_numerology.yaml A section 5 / B section 2"),
    "frames_per_s": (2000, "params/phy_numerology.yaml A section 2"),
    "coex_setup_samples": (2, "params/phy_numerology.yaml v6.3 section 3.1"),
    "coex_setup_ns": (208.3, "params/phy_numerology.yaml v6.3 section 3.1"),
    "tv_channel_mhz": (8.0, "params/phy_numerology.yaml A section 3.1 RQ-4"),
    "dl_sync_start_sample": (0, "params/coex_windows.yaml"),
    "dl_sync_end_sample": (275, "params/coex_windows.yaml"),
    "dl_data_end_sample": (2483, "params/coex_windows.yaml"),
    "guard1_start_sample": (2484, "params/coex_windows.yaml"),
    "guard1_end_sample": (2813, "params/coex_windows.yaml"),
    "ul_sync_start_sample": (2814, "params/coex_windows.yaml"),
    "ul_data_end_sample": (4469, "params/coex_windows.yaml"),
    "guard2_start_sample": (4470, "params/coex_windows.yaml"),
    "guard2_end_sample": (4799, "params/coex_windows.yaml"),
    "d7_mesh_preload_lead_frames": (100, "params/ctrl_plane.yaml D section 4"),
    "d7_mesh_preload_lead_ms": (50, "params/coex_windows.yaml D section 4-10"),
    "m5_hop_delivery_pct": (99.9, "params/verif_gates.yaml E section 6 / A section 13"),
    "m3_desense_max_db": (1.0, "params/verif_gates.yaml E section 2/4"),
    "ctrl_band_ghz": (2.4, "params/system_requirements.yaml A section 1.1"),
    "uhf_low_mhz": (614.0, "params/system_requirements.yaml A section 3.3 RQ-14"),
    "uhf_high_mhz": (698.0, "params/system_requirements.yaml A section 3.3 RQ-14"),
    "outage_event_duration_ms": (2, "params/system_requirements.yaml C6"),
}

# ISM edges and Quad-Link FHSS facts are stated in eco/BACKLOG.adoc Area 5 (prose, not params).
ISM_LO_MHZ = 2400.0
ISM_HI_MHZ = 2483.5
QUAD_OBW_MHZ = 5.40          # eco/BACKLOG.adoc Area 5: "5.40 MHz OBW"
QUAD_N_A = 7                 # eco/BACKLOG.adoc Area 5: "7+8 ch FHSS"
QUAD_N_B = 8

# ASSUMPTION: Quad-Link channel raster.  Area 5 fixes only OBW (5.40 MHz) and counts (7+8).
# ASSUMPTION: uniform 5.5 MHz pitch (0.10 MHz inter-channel guard), 0.55 MHz band-edge margin,
# ASSUMPTION: link "2.4-A" owns the lower 7 channels, link "2.4-B" the upper 8.
QUAD_PITCH_MHZ = 5.5
QUAD_EDGE_MARGIN_MHZ = 0.55

# ASSUMPTION: Quad-Link hop dwell 2000 us (500 hops/s) and uniform i.i.d. channel selection
# ASSUMPTION: (no adaptive blacklisting).  Area 5 states no hop rate.
QUAD_DWELL_US = 2000.0

# ASSUMPTION: WMAS mesh channel plan = nRF52840 BLE-mesh advertising bearer (A section 2 BOM:
# ASSUMPTION: nRF52840 + nRF21540), adv channels 37/38/39 = 2402/2426/2480 MHz, 2.0 MHz raster
# ASSUMPTION: used as a conservative OBW.  No mesh channel plan exists in params/.
MESH_ADV_CENTERS_MHZ = (2402.0, 2426.0, 2480.0)
MESH_OBW_MHZ = 2.0
# ASSUMPTION: mesh PDU airtime 200 us = BLE 1 Mbps, 8 us/byte * (1 preamble + 4 AA + 2 PDU
# ASSUMPTION: header + 15 payload + 3 CRC) = 200 us -> 1920 samples at 9.6 MSPS.
MESH_PKT_US = 200.0
# ASSUMPTION: one copy per mesh channel per attempt (advertising-bearer frequency diversity);
# ASSUMPTION: ARQ retry slots pre-allocated 4 frames (2 ms) after the previous attempt ends;
# ASSUMPTION: one preload/telemetry transaction every 50 frames (25 ms) per mic.
RETRY_GAP_FRAMES = 4
PRELOAD_PERIOD_FRAMES = 50

PARAM_FILES = (
    "coex_windows.yaml",
    "phy_numerology.yaml",
    "ctrl_plane.yaml",
    "verif_gates.yaml",
    "system_requirements.yaml",
)


# --------------------------------------------------------------------------------------
# Minimal params/*.yaml reader (stdlib only; PyYAML used opportunistically if installed).
# --------------------------------------------------------------------------------------
def _split_top_level(text):
    out, buf, depth, quote = [], [], 0, None
    for ch in text:
        if quote:
            buf.append(ch)
            if ch == quote:
                quote = None
            continue
        if ch in "\"'":
            quote = ch
            buf.append(ch)
        elif ch in "[{":
            depth += 1
            buf.append(ch)
        elif ch in "]}":
            depth -= 1
            buf.append(ch)
        elif ch == "," and depth == 0:
            out.append("".join(buf).strip())
            buf = []
        else:
            buf.append(ch)
    if buf:
        out.append("".join(buf).strip())
    return out


def _scalar(tok):
    tok = tok.strip()
    if tok.startswith("[") and tok.endswith("]"):
        return [_scalar(t) for t in _split_top_level(tok[1:-1]) if t.strip()]
    if len(tok) >= 2 and tok[0] == tok[-1] and tok[0] in "\"'":
        return tok[1:-1]
    low = tok.lower()
    if low in ("true", "yes"):
        return True
    if low in ("false", "no"):
        return False
    if low in ("null", "~", ""):
        return None
    if tok.lower().startswith(("0x", "0o", "0b", "-0x", "-0o", "-0b", "+0x", "+0o", "+0b")):
        try:
            return int(tok, 0)
        except ValueError:
            pass
    try:
        return int(tok, 10)
    except ValueError:
        pass
    try:
        return float(tok)
    except ValueError:
        return tok


def _mini_yaml_params(text):
    """Parse the repo flat params dialect: name: {value: X, unit: ..., spec: ...}."""
    out = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip() if not raw.lstrip().startswith("#") else ""
        if not line:
            continue
        m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*\{(.*)\}\s*$", line)
        if not m:
            continue
        name, body = m.group(1), m.group(2)
        entry = {}
        for field in _split_top_level(body):
            if ":" not in field:
                continue
            k, v = field.split(":", 1)
            entry[k.strip()] = _scalar(v)
        if "value" in entry:
            out[name] = entry
    return out


def load_repo_params(repo_root):
    """Return (values, provenance, loader_info)."""
    values, prov = {}, {}
    pdir = os.path.join(repo_root, "params")
    try:
        import yaml  # type: ignore
        loader = lambda txt: yaml.safe_load(txt) or {}
        engine = "pyyaml"
    except Exception:
        loader, engine = _mini_yaml_params, "stdlib-mini-parser"
    for fn in PARAM_FILES:
        path = os.path.join(pdir, fn)
        if not os.path.isfile(path):
            continue
        with open(path, encoding="utf-8") as fh:
            doc = loader(fh.read())
        for name, entry in doc.items():
            if isinstance(entry, dict) and "value" in entry:
                values[name] = entry["value"]
                prov[name] = {"file": "params/" + fn, "spec": entry.get("spec", ""),
                              "unit": entry.get("unit", "")}
    missing = [k for k in FALLBACK_PARAMS if k not in values]
    for k in missing:
        values[k], src = FALLBACK_PARAMS[k]
        prov[k] = {"file": "FALLBACK (file not found)", "spec": src, "unit": ""}
    return values, prov, {"engine": engine, "fallback_params": missing,
                          "repo_root": repo_root}


# --------------------------------------------------------------------------------------
# Gating: reuse reference/wmas_ref/coex_gating.py (bit-exact authority).
# --------------------------------------------------------------------------------------
class _FallbackGating:
    """ASSUMPTION: semantic clone of coex_gating.mesh_tx_enable, used only when the
    reference module is absent.  Windows are derived from params/coex_windows.yaml."""

    def __init__(self, p):
        self.SUPERFRAME_SAMPLES = int(p["superframe_samples"])
        self.SETUP_MARGIN_SAMPLES = int(p["coex_setup_samples"])
        dl = (int(p["dl_sync_start_sample"]), int(p["dl_data_end_sample"]))
        sync = (int(p["dl_sync_start_sample"]), int(p["dl_sync_end_sample"]))
        ul = (int(p["ul_sync_start_sample"]), int(p["ul_data_end_sample"]))
        self.UHF_RX_WINDOWS = {
            ("beltpack", "baseline"): dl, ("beltpack", "extended_rx"): dl,
            ("mic", "baseline"): sync, ("mic", "extended_rx"): dl,
            ("base", "baseline"): ul, ("base", "extended_rx"): ul,
        }

    @staticmethod
    def _normalize_mode(mode):
        if mode in ("baseline", "d7_baseline", "10pair", "8pair"):
            return "baseline"
        if mode in ("extended_rx", "d7_extended"):
            return "extended_rx"
        raise ValueError("unsupported mode %r" % mode)

    def _win(self, mode, device):
        key = (device, self._normalize_mode(mode))
        if key not in self.UHF_RX_WINDOWS:
            raise ValueError("unsupported device %r" % device)
        return self.UHF_RX_WINDOWS[key]

    def is_uhf_rx_active(self, phase, mode, device):
        lo, hi = self._win(mode, device)
        return lo <= phase <= hi

    def mesh_tx_enable(self, phase, mode, device):
        lo, hi = self._win(mode, device)
        n = self.SUPERFRAME_SAMPLES
        for off in range(self.SETUP_MARGIN_SAMPLES + 1):
            probe = (phase + off) % n
            if lo <= probe <= hi:
                return False
        return True


def load_gating(repo_root, params, allow_fallback=False):
    path = os.path.join(repo_root, "reference", "wmas_ref", "coex_gating.py")
    if os.path.isfile(path):
        spec = importlib.util.spec_from_file_location("_wmas_coex_gating", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        src = "reference/wmas_ref/coex_gating.py"
    elif allow_fallback:
        mod, src = _FallbackGating(params), "builtin fallback (--allow-fallback-gating)"
    else:
        raise SystemExit("coex_gating.py not found under %r; pass --repo-root or "
                         "--allow-fallback-gating" % repo_root)
    # Layer-agreement check (AGENTS.md: a disagreement between layers is a defect).
    if int(mod.SUPERFRAME_SAMPLES) != int(params["superframe_samples"]):
        raise SystemExit("DEFECT: coex_gating.SUPERFRAME_SAMPLES != params superframe_samples")
    if int(mod.SETUP_MARGIN_SAMPLES) != int(params["coex_setup_samples"]):
        raise SystemExit("DEFECT: coex_gating.SETUP_MARGIN_SAMPLES != params coex_setup_samples")
    return mod, src


# --------------------------------------------------------------------------------------
# Interval algebra (half-open integer sample intervals [lo, hi)).
# --------------------------------------------------------------------------------------
def circular_true_runs(mask):
    n = len(mask)
    if all(mask):
        return [(0, n)]
    if not any(mask):
        return []
    z = mask.index(False)
    seq = [mask[(z + i) % n] for i in range(n)]
    runs, i = [], 0
    while i < n:
        if seq[i]:
            j = i
            while j < n and seq[j]:
                j += 1
            runs.append((i, j - i))
            i = j
        else:
            i += 1
    out = []
    for off, ln in runs:
        s = (z + off) % n
        e = s + ln
        if e <= n:
            out.append((s, e))
        else:
            out.append((s, n))
            out.append((0, e - n))
    return sorted(out)


def intersect_windows(a, b):
    out, i, j = [], 0, 0
    while i < len(a) and j < len(b):
        lo = max(a[i][0], b[j][0])
        hi = min(a[i][1], b[j][1])
        if hi > lo:
            out.append((lo, hi))
        if a[i][1] < b[j][1]:
            i += 1
        else:
            j += 1
    return out


def merge_intervals(starts, ends):
    """Vectorised union of intervals -> disjoint, sorted (starts, ends) int64 arrays."""
    s = np.asarray(starts, dtype=np.int64)
    e = np.asarray(ends, dtype=np.int64)
    keep = e > s
    s, e = s[keep], e[keep]
    if s.size == 0:
        return (np.empty(0, dtype=np.int64), np.empty(0, dtype=np.int64))
    order = np.argsort(s, kind="stable")
    s, e = s[order], e[order]
    runmax = np.maximum.accumulate(e)
    head = np.empty(s.size, dtype=bool)
    head[0] = True
    head[1:] = s[1:] > runmax[:-1]
    idx = np.flatnonzero(head)
    tail = np.append(idx[1:] - 1, s.size - 1)
    return s[idx], runmax[tail]


class Coverage:
    """Cumulative-covered-length oracle over a disjoint sorted interval union.

    F(t) = total covered samples in [0, t); overlap([s,e)) = F(e) - F(s).  O(log n),
    fully vectorised, which is what makes 10^5-frame runs finish in seconds.
    """

    def __init__(self, starts, ends):
        self.s, self.e = merge_intervals(starts, ends)
        self.lengths = self.e - self.s
        self.pref = np.concatenate((np.zeros(1, dtype=np.int64), np.cumsum(self.lengths)))
        self.total = int(self.pref[-1]) if self.pref.size else 0

    def F(self, t):
        t = np.asarray(t, dtype=np.int64)
        if self.s.size == 0:
            return np.zeros_like(t)
        k = np.searchsorted(self.e, t, side="right")
        base = self.pref[k]
        idx = np.minimum(k, self.s.size - 1)
        extra = np.clip(t - self.s[idx], 0, self.lengths[idx])
        return base + np.where(k < self.s.size, extra, 0)

    def overlap(self, s, e):
        return self.F(e) - self.F(s)


def windows_over_horizon(per_frame, sf, horizon):
    out = []
    f = 0
    while f * sf < horizon:
        base = f * sf
        for lo, hi in per_frame:
            s, e = base + lo, min(base + hi, horizon)
            if s < horizon and e > s:
                out.append((s, e))
        f += 1
    return out


def intervals_to_arrays(iv):
    if not iv:
        return (np.empty(0, dtype=np.int64), np.empty(0, dtype=np.int64))
    a = np.asarray(iv, dtype=np.int64)
    return a[:, 0].copy(), a[:, 1].copy()


# --------------------------------------------------------------------------------------
# Frequency plan.
# --------------------------------------------------------------------------------------
def band(center, obw):
    return (center - obw / 2.0, center + obw / 2.0)


def overlap_mhz(a, b):
    return max(0.0, min(a[1], b[1]) - max(a[0], b[0]))


def freq_collide(a, b, guard_mhz=0.0):
    """True iff the two bands overlap (or come within `guard_mhz` of each other)."""
    return (min(a[1], b[1]) - max(a[0], b[0])) > -guard_mhz


def quadlink_plan(obw=QUAD_OBW_MHZ, pitch=QUAD_PITCH_MHZ, n_a=QUAD_N_A, n_b=QUAD_N_B,
                  edge=QUAD_EDGE_MARGIN_MHZ, centers_a=None, centers_b=None):
    """ASSUMPTION: channel raster is not specified by Area 5 (only OBW + 7/8 counts)."""
    chans = []
    c0 = ISM_LO_MHZ + edge + obw / 2.0
    if centers_a is None:
        centers_a = [c0 + k * pitch for k in range(n_a)]
    if centers_b is None:
        centers_b = [c0 + (n_a + k) * pitch for k in range(n_b)]
    for link, centers in (("2.4-A", centers_a), ("2.4-B", centers_b)):
        for i, c in enumerate(centers):
            lo, hi = band(c, obw)
            chans.append({"link": link, "idx": i, "ch_id": "%s/ch%d" % (link, i + 1),
                          "center_mhz": round(float(c), 6), "obw_mhz": float(obw),
                          "lo_mhz": round(lo, 6), "hi_mhz": round(hi, 6),
                          "in_ism": bool(lo >= ISM_LO_MHZ - 1e-9 and hi <= ISM_HI_MHZ + 1e-9)})
    return chans


def mesh_plan(centers, obw):
    out = []
    for i, c in enumerate(centers):
        lo, hi = band(c, obw)
        out.append({"ch_id": "mesh%d" % i, "idx": i, "center_mhz": float(c),
                    "obw_mhz": float(obw), "lo_mhz": round(lo, 6), "hi_mhz": round(hi, 6)})
    return out


def wifi_reference_plan(obw=20.0):
    """ASSUMPTION: IEEE 802.11 2.4 GHz raster (public standard) as a venue-planning
    reference for 'which ISM channels does RK-7 hit'.  Not a WMAS/Quad-Link parameter."""
    out = []
    for k in range(1, 14):
        c = 2412.0 + 5.0 * (k - 1)
        lo, hi = band(c, obw)
        out.append({"ch_id": "wifi%d" % k, "center_mhz": c, "obw_mhz": obw,
                    "lo_mhz": lo, "hi_mhz": hi})
    lo, hi = band(2484.0, obw)
    out.append({"ch_id": "wifi14", "center_mhz": 2484.0, "obw_mhz": obw,
                "lo_mhz": lo, "hi_mhz": hi})
    return out


def harmonic_report(uhf_start_mhz, uhf_width_mhz, mesh_chs, quad_chs, wifi_chs, order=4):
    """RK-7: exact `order`-th harmonic overlap with ISM / mesh / FHSS / Wi-Fi channels."""
    lo, hi = float(uhf_start_mhz), float(uhf_start_mhz) + float(uhf_width_mhz)
    h_lo, h_hi = order * lo, order * hi
    ism = (ISM_LO_MHZ, ISM_HI_MHZ)
    ov = overlap_mhz((h_lo, h_hi), ism)
    clip_lo, clip_hi = max(h_lo, ISM_LO_MHZ), min(h_hi, ISM_HI_MHZ)
    rep = {
        "uhf_ch_start_mhz": lo, "uhf_ch_end_mhz": hi, "uhf_width_mhz": float(uhf_width_mhz),
        "harmonic_order": order,
        "harmonic_lo_mhz": h_lo, "harmonic_hi_mhz": h_hi,
        "harmonic_width_mhz": h_hi - h_lo,
        "ism_band_mhz": [ISM_LO_MHZ, ISM_HI_MHZ],
        "ism_overlap_mhz": ov,
        "ism_overlap_pct_of_ism": 100.0 * ov / (ISM_HI_MHZ - ISM_LO_MHZ),
        "in_ism_harmonic_mhz": [clip_lo, clip_hi] if ov > 0 else [],
        "rk7_equivalent_uhf_range_mhz": [clip_lo / order, clip_hi / order] if ov > 0 else [],
        "rk7_flag": bool(ov > 0),
        "mesh_channels_hit": [], "quad_channels_hit": [], "wifi_channels_hit": [],
    }
    for group, key in ((mesh_chs, "mesh_channels_hit"), (quad_chs, "quad_channels_hit"),
                       (wifi_chs, "wifi_channels_hit")):
        for ch in group:
            o = overlap_mhz((h_lo, h_hi), (ch["lo_mhz"], ch["hi_mhz"]))
            if o > 0:
                rep[key].append({
                    "ch_id": ch["ch_id"], "overlap_mhz": round(o, 6),
                    "pct_of_channel": round(100.0 * o / ch["obw_mhz"], 4),
                    "fully_covered": bool(o >= ch["obw_mhz"] - 1e-9),
                })
    return rep


def rk7_safe_start_mhz(order=4):
    """Any UHF channel whose low edge is >= ISM_HI/order has a clean 4th harmonic."""
    return ISM_HI_MHZ / order


# --------------------------------------------------------------------------------------
# Quad-Link FHSS traffic generator (nested-burst construction).
# --------------------------------------------------------------------------------------
class QuadTraffic:
    """Two independent FHSS links, one burst per dwell.

    ASSUMPTION: dwell `D`, video load `duty`, burst length L = duty*D.  Per dwell we draw
    one channel (uniform i.i.d.) and one uniform u, and place the burst at
        start = dwell_start + u*(D - L),  end = start + L.
    Both endpoints are monotone in L, so bursts are NESTED across duty values: for a fixed
    seed, duty1 < duty2 implies burst(duty1) subset-of burst(duty2).  Collision counts are
    therefore exactly (not just statistically) monotone in duty, and the realised airtime
    duty is exactly `duty` with no edge truncation.
    """

    def __init__(self, channels, dwell_samples, horizon, duty, seed, links=("2.4-A", "2.4-B")):
        self.channels = channels
        self.dwell = int(dwell_samples)
        self.horizon = int(horizon)
        self.duty = float(duty)
        self.links = [l for l in ("2.4-A", "2.4-B") if l in links]
        self.n_dwells = self.horizon // self.dwell
        self.horizon = self.n_dwells * self.dwell        # discard the partial tail dwell
        self.per_channel = {}
        self.per_link = {}
        self.measured_duty = {}
        L = int(round(self.duty * self.dwell))
        self.burst_samples = L
        for li, link in enumerate(self.links):
            idxs = [i for i, c in enumerate(channels) if c["link"] == link]
            # Independent, duty-independent RNG streams (fixed seed derivation).
            rng_ch = np.random.default_rng(np.random.SeedSequence([int(seed), li, 1]))
            rng_u = np.random.default_rng(np.random.SeedSequence([int(seed), li, 2]))
            ch_draw = rng_ch.integers(0, len(idxs), size=self.n_dwells)
            u_draw = rng_u.random(self.n_dwells)
            d0 = np.arange(self.n_dwells, dtype=np.int64) * self.dwell
            starts = d0 + np.floor(u_draw * (self.dwell - L)).astype(np.int64)
            ends = starts + L
            self.per_link[link] = (starts, ends, ch_draw, idxs)
            self.measured_duty[link] = float((ends - starts).sum()) / max(1, self.horizon)
            for k, gi in enumerate(idxs):
                sel = ch_draw == k
                self.per_channel[channels[gi]["ch_id"]] = (starts[sel], ends[sel])
        for c in channels:
            self.per_channel.setdefault(c["ch_id"],
                                        (np.empty(0, np.int64), np.empty(0, np.int64)))

    def channel_coverage(self, ch_id):
        s, e = self.per_channel[ch_id]
        return Coverage(s, e)

    def union_coverage(self, ch_ids):
        ss = [self.per_channel[c][0] for c in ch_ids]
        ee = [self.per_channel[c][1] for c in ch_ids]
        if not ss:
            return Coverage([], [])
        return Coverage(np.concatenate(ss), np.concatenate(ee))

    def n_bursts(self):
        return int(sum(int((e > s).sum()) for s, e in self.per_channel.values()))


def analytic_copy_collision_prob(copy_start, copy_len, traffic, overlap_ch_by_link):
    """Exact P(time AND frequency collision) for one mesh copy, no Monte Carlo.

    Within a dwell the burst start S is uniform on [0, D-L]; the copy overlaps it iff
    S in (tau - L, tau + P).  Bursts in different dwells are independent, and the channel
    draw multiplies the time term by (number of freq-overlapping channels / hop-set size).
    """
    D, L = traffic.dwell, traffic.burst_samples
    s, e = int(copy_start), int(copy_start) + int(copy_len)
    p_surv = 1.0
    d = s // D
    while d * D < e:
        d_lo, d_hi = d * D, (d + 1) * D
        tau = max(s, d_lo) - d_lo
        P = min(e, d_hi) - max(s, d_lo)
        if P > 0 and L > 0:
            p_time = 1.0 if L >= D else max(
                0.0, min(tau + P, D - L) - max(tau - L, 0)) / float(D - L)
            p_hit = 0.0
            for link, (n_hit, n_set) in overlap_ch_by_link.items():
                if link in traffic.per_link and n_set:
                    p_hit += (n_hit / float(n_set)) * p_time
            p_surv *= (1.0 - min(1.0, p_hit))
        d += 1
    return 1.0 - p_surv


# --------------------------------------------------------------------------------------
# Mesh schedule templates (frame-periodic -> shift-invariant across transactions).
# --------------------------------------------------------------------------------------
def place_attempt_chain(per_frame_windows, sf, pkt_samples, n_attempts, n_copies,
                        gap_frames, max_frames):
    """Place n_attempts x n_copies PDUs back-to-back inside allowed windows.

    A PDU SHALL fit entirely inside one contiguous `mesh_tx_enable` window (it may not
    straddle a blanking gap).  Retry slots are pre-allocated irrespective of outcome, so
    delivery(r) is nested in r -> retries can only help (exact monotonicity).
    """
    wins = windows_over_horizon(per_frame_windows, sf, max_frames * sf)
    copies, attempts = [], []
    cursor, wi = 0, 0
    for k in range(n_attempts):
        a_start = None
        for j in range(n_copies):
            while wi < len(wins) and wins[wi][1] - max(wins[wi][0], cursor) < pkt_samples:
                wi += 1
            if wi >= len(wins):
                return copies, attempts, False
            lo = max(wins[wi][0], cursor)
            hi = lo + pkt_samples
            copies.append({"start": lo, "end": hi, "attempt": k, "slot": j})
            if a_start is None:
                a_start = lo
            cursor = hi
        attempts.append({"attempt": k, "start": a_start, "end": cursor})
        cursor += gap_frames * sf
    return copies, attempts, True


def first_fit_offset(per_frame_windows, sf, pkt_samples):
    for lo, hi in per_frame_windows:
        if hi - lo >= pkt_samples:
            return lo
    for f in range(1, 64):
        for lo, hi in per_frame_windows:
            if hi - lo >= pkt_samples:
                return f * sf + lo
    return None


# --------------------------------------------------------------------------------------
# Statistics helpers.
# --------------------------------------------------------------------------------------
def runs_of_true(flags):
    f = np.asarray(flags, dtype=bool)
    if f.size == 0:
        return np.empty(0, dtype=np.int64)
    d = np.diff(np.concatenate(([0], f.view(np.int8), [0])))
    starts = np.flatnonzero(d == 1)
    ends = np.flatnonzero(d == -1)
    return (ends - starts).astype(np.int64)


def pct(x, q):
    if len(x) == 0:
        return None
    return float(np.percentile(np.asarray(x, dtype=float), q))


def uncertainty(failures, n):
    """Stdlib-only uncertainty statement (no scipy).

    0 failures -> one-sided ~95% upper bound 3/n ('rule of three').
    Otherwise normal-approximation 95% CI on the failure fraction (labelled as such).
    """
    if n == 0:
        return {"method": "none", "fail_upper_pct": None}
    if failures == 0:
        return {"method": "rule_of_three_95pct_upper", "fail_upper_pct": 100.0 * 3.0 / n}
    p = failures / float(n)
    se = math.sqrt(max(p * (1 - p), 0.0) / n)
    return {"method": "normal_approx_95pct_ci",
            "fail_pct": 100.0 * p,
            "fail_ci95_pct": [100.0 * max(0.0, p - 1.96 * se), 100.0 * min(1.0, p + 1.96 * se)]}


def _jsonable(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError("not JSON serialisable: %r" % type(o))


# --------------------------------------------------------------------------------------
# Simulation context (everything that does not depend on Quad-Link duty).
# --------------------------------------------------------------------------------------
class Context:
    def __init__(self, cfg):
        self.cfg = cfg
        p, prov, pinfo = load_repo_params(cfg["repo_root"])
        self.p, self.prov, self.pinfo = p, prov, pinfo
        self.gating, self.gating_src = load_gating(cfg["repo_root"], p,
                                                  cfg["allow_fallback_gating"])
        self.sf = int(p["superframe_samples"])
        self.fs = float(p["f_s"])
        self.frames = int(cfg["frames"])
        self.setup = int(p["coex_setup_samples"])
        self.lead_frames = int(cfg["lead_frames"] if cfg["lead_frames"] is not None
                               else p["d7_mesh_preload_lead_frames"])
        self.mode = cfg["mesh_mode"]
        self.tx_device = cfg["mesh_tx_device"]
        self.peer_device = cfg["mesh_peer_device"]
        self.norm_mode = ("baseline" if self.mode in ("baseline", "d7_baseline",
                                                      "10pair", "8pair") else "extended_rx")

        # --- mesh TX windows straight from the reference gating model -------------------
        self.device_windows, self.device_masks = {}, {}
        for dev in ("base", "mic", "beltpack"):
            mask = [bool(self.gating.mesh_tx_enable(s, self.mode, dev)) for s in range(self.sf)]
            self.device_masks[dev] = mask
            self.device_windows[dev] = circular_true_runs(mask)
        tx_w = self.device_windows[self.tx_device]
        if cfg["peer_rx_gating"] and self.peer_device != "none":
            # ASSUMPTION: the peer mesh RX is blanked by its own UHF RX window with the
            # ASSUMPTION: same setup lead (the spec normatively gates mesh TX only).
            self.link_windows = intersect_windows(tx_w, self.device_windows[self.peer_device])
        else:
            self.link_windows = list(tx_w)
        self.link_samples = sum(hi - lo for lo, hi in self.link_windows)

        # --- UHF TX (PA on) windows: base = DL slot, mic = UL slot, beltpack = RX only ----
        dl = (int(p["dl_sync_start_sample"]), int(p["dl_data_end_sample"]) + 1)
        ul = (int(p["ul_sync_start_sample"]), int(p["ul_data_end_sample"]) + 1)
        self.uhf_tx_windows = {"base": [dl], "mic": [ul], "beltpack": []}

        # --- setup-lead audit -----------------------------------------------------------
        self.setup_audit = {}
        for dev in ("base", "mic", "beltpack"):
            lo, hi = self.gating.UHF_RX_WINDOWS[(dev, self.norm_mode)]
            lead = 0
            while lead < self.sf and not self.device_masks[dev][(lo - 1 - lead) % self.sf]:
                lead += 1
            self.setup_audit[dev] = {"uhf_rx_start_sample": lo,
                                     "blanked_samples_before_rx_start": lead,
                                     "expected": self.setup,
                                     "ok": bool(lead == self.setup)}

        # --- frequency plans ------------------------------------------------------------
        self.mesh = mesh_plan(cfg["mesh_centers"], cfg["mesh_obw_mhz"])
        self.quad = quadlink_plan(cfg["quad_obw_mhz"], cfg["quad_pitch_mhz"],
                                  QUAD_N_A, QUAD_N_B, cfg["quad_edge_mhz"],
                                  cfg["quad_centers_a"], cfg["quad_centers_b"])
        self.wifi = wifi_reference_plan(cfg["wifi_obw_mhz"])
        self.harm = harmonic_report(cfg["uhf_ch_start_mhz"], cfg["uhf_ch_width_mhz"],
                                    self.mesh, self.quad, self.wifi, order=4)
        self.uhf_scan = []
        step = cfg["uhf_scan_step_mhz"]
        if step > 0:
            start = float(p["uhf_low_mhz"])
            stop = float(p["uhf_high_mhz"]) - cfg["uhf_ch_width_mhz"]
            k = 0
            while start + k * step <= stop + 1e-9:
                s = start + k * step
                r = harmonic_report(s, cfg["uhf_ch_width_mhz"], self.mesh, self.quad,
                                    self.wifi, order=4)
                self.uhf_scan.append({
                    "uhf_ch_start_mhz": round(s, 6),
                    "uhf_ch_end_mhz": round(s + cfg["uhf_ch_width_mhz"], 6),
                    "harmonic_mhz": [r["harmonic_lo_mhz"], r["harmonic_hi_mhz"]],
                    "ism_overlap_mhz": r["ism_overlap_mhz"], "rk7_flag": r["rk7_flag"],
                    "mesh_hit": [c["ch_id"] for c in r["mesh_channels_hit"]],
                    "quad_hit": [c["ch_id"] for c in r["quad_channels_hit"]],
                })
                k += 1

        # --- time base ------------------------------------------------------------------
        self.dwell = int(round(cfg["quad_dwell_us"] * self.fs / 1e6))
        if self.dwell <= 0:
            raise SystemExit("--quadlink-dwell-us must be >= 1 sample")
        raw_horizon = self.frames * self.sf
        self.n_dwells = raw_horizon // self.dwell
        if self.n_dwells < 1:
            raise SystemExit("--frames too small for one FHSS dwell (%d samples)" % self.dwell)
        self.horizon = self.n_dwells * self.dwell
        self.frames_eff = self.horizon // self.sf

        # --- mesh PDU / template --------------------------------------------------------
        self.pkt = int(math.ceil(cfg["mesh_pkt_us"] * self.fs / 1e6))
        self.n_ch = len(self.mesh)
        self.n_copies = int(cfg["mesh_copies"] or self.n_ch)
        self.max_retries = max(int(cfg["retries"]), 3)
        self.n_attempts = self.max_retries + 1
        self.gap_frames = int(cfg["retry_gap_frames"])
        self.period_frames = int(cfg["preload_period_frames"])
        max_frames = self.lead_frames + self.n_attempts * (self.n_copies + self.gap_frames + 2) + 8
        self.template, self.attempt_template, ok = place_attempt_chain(
            self.link_windows, self.sf, self.pkt, self.n_attempts, self.n_copies,
            self.gap_frames, max_frames)
        if not ok or not self.template:
            raise SystemExit("mesh PDU (%d samples) does not fit any mesh_tx_enable window "
                             "(%s); reduce --mesh-pkt-us" % (self.pkt, self.link_windows))
        self.chain_span_samples = self.attempt_template[-1]["end"]
        self.probe_offset = first_fit_offset(self.link_windows, self.sf, self.pkt)
        self.slot_ch = np.array([c["slot"] % self.n_ch for c in self.template], dtype=np.int64)
        self.t_starts = np.array([c["start"] for c in self.template], dtype=np.int64)
        self.t_attempt = np.array([c["attempt"] for c in self.template], dtype=np.int64)

        # --- mesh-allowed timeline & harmonic-active timeline ---------------------------
        aw = windows_over_horizon(self.link_windows, self.sf, self.horizon)
        self.a_s, self.a_e = intervals_to_arrays(aw)
        self.allowed_samples = int((self.a_e - self.a_s).sum())
        harm_w = []
        for dev in {self.tx_device, self.peer_device}:
            harm_w += self.uhf_tx_windows.get(dev, [])
        harm_w = sorted(set(harm_w))
        hw = windows_over_horizon(harm_w, self.sf, self.horizon)
        h_s, h_e = intervals_to_arrays(hw)
        self.harm_cov = Coverage(h_s, h_e)
        self.harm_allowed_s, self.harm_allowed_e = intervals_to_arrays(intersect_windows(aw, hw))
        self.harm_active_in_mesh_samples = int((self.harm_allowed_e - self.harm_allowed_s).sum())
        # RK-7 geometry: mesh TX concurrent with the endpoint own UHF PA activity.
        per_frame_harm = intersect_windows(self.link_windows, harm_w)
        self.harm_mesh_overlap_per_frame = sum(hi - lo for lo, hi in per_frame_harm)

        self.threshold_samples = float(cfg["loss_overlap_frac"]) * self.pkt
        self.c6_frames = int(round(float(p["outage_event_duration_ms"]) *
                                   float(p["frames_per_s"]) / 1000.0))

    # -- per-mesh-channel frequency relationships -------------------------------------
    def overlap_sets(self):
        sets, by_link, harm_hit = {}, {}, {}
        for m in self.mesh:
            mb = (m["lo_mhz"], m["hi_mhz"])
            ids = [q["ch_id"] for q in self.quad
                   if q["link"] in self.cfg["quad_links"]
                   and freq_collide(mb, (q["lo_mhz"], q["hi_mhz"]), self.cfg["freq_guard_mhz"])]
            sets[m["ch_id"]] = ids
            counts = {}
            for link in ("2.4-A", "2.4-B"):
                n_set = sum(1 for q in self.quad if q["link"] == link)
                n_hit = sum(1 for q in self.quad if q["link"] == link and q["ch_id"] in ids)
                counts[link] = (n_hit, n_set)
            by_link[m["ch_id"]] = counts
            harm_hit[m["ch_id"]] = freq_collide(
                mb, (self.harm["harmonic_lo_mhz"], self.harm["harmonic_hi_mhz"]),
                self.cfg["freq_guard_mhz"])
        return sets, by_link, harm_hit

    def timing_report(self):
        devs = {}
        for dev in ("base", "mic", "beltpack"):
            n = sum(self.device_masks[dev])
            devs[dev] = {
                "uhf_rx_window_samples": list(self.gating.UHF_RX_WINDOWS[(dev, self.norm_mode)]),
                "mesh_tx_windows_samples": [list(w) for w in self.device_windows[dev]],
                "mesh_tx_samples_per_frame": int(n),
                "mesh_tx_duty_pct": 100.0 * n / self.sf,
                "mesh_tx_us_per_frame": n * 1e6 / self.fs,
            }
        return {
            "superframe_samples": self.sf, "superframe_us": self.sf * 1e6 / self.fs,
            "f_s_hz": self.fs, "coex_setup_samples": self.setup,
            "coex_setup_ns": float(self.p["coex_setup_ns"]),
            "gating_source": self.gating_src, "mode": self.mode,
            "devices": devs, "setup_margin_audit": self.setup_audit,
            "link": {
                "tx_device": self.tx_device, "peer_device": self.peer_device,
                "peer_rx_gating": bool(self.cfg["peer_rx_gating"]),
                "mesh_tx_windows_samples": [list(w) for w in self.link_windows],
                "mesh_tx_samples_per_frame": self.link_samples,
                "mesh_tx_duty_pct": 100.0 * self.link_samples / self.sf,
                "mesh_pdu_samples": self.pkt, "mesh_pdu_us": self.pkt * 1e6 / self.fs,
                "copies_per_attempt": self.n_copies,
                "attempt_chain_span_frames": self.chain_span_samples / float(self.sf),
                "attempt_chain_span_ms": self.chain_span_samples * 1e3 / self.fs,
                "template_copies": self.template,
            },
            "rk7_self_exposure_geometry": {
                "note": "mesh TX is gated against UHF RX only; it is NOT gated against the "
                        "endpoint own UHF TX, whose 4th harmonic (RK-7) can land in-band.",
                "uhf_tx_windows_samples": {d: [list(w) for w in v]
                                           for d, v in self.uhf_tx_windows.items()},
                "mesh_tx_concurrent_with_uhf_tx_samples_per_frame":
                    self.harm_mesh_overlap_per_frame,
                "pct_of_link_mesh_tx_time": (100.0 * self.harm_mesh_overlap_per_frame /
                                             self.link_samples) if self.link_samples else 0.0,
            },
            "d7_preload_lead_frames": self.lead_frames,
            "d7_preload_lead_ms": self.lead_frames * 1e3 / float(self.p["frames_per_s"]),
            "preload_period_frames": self.period_frames,
            "retry_gap_frames": self.gap_frames,
        }


# --------------------------------------------------------------------------------------
# One duty point.
# --------------------------------------------------------------------------------------
def run_case(ctx, duty):
    cfg = ctx.cfg
    traffic = QuadTraffic(ctx.quad, ctx.dwell, ctx.frames * ctx.sf, duty, cfg["seed"],
                          cfg["quad_links"])
    horizon = traffic.horizon
    sets, by_link, harm_hit = ctx.overlap_sets()
    cov_quad = {m["ch_id"]: traffic.union_coverage(sets[m["ch_id"]]) for m in ctx.mesh}
    cov_loss = {}
    for m in ctx.mesh:
        cid = m["ch_id"]
        if cfg["rk7_mode"] == "co-channel" and harm_hit[cid]:
            cov_loss[cid] = Coverage(np.concatenate([cov_quad[cid].s, ctx.harm_cov.s]),
                                     np.concatenate([cov_quad[cid].e, ctx.harm_cov.e]))
        else:
            cov_loss[cid] = cov_quad[cid]

    # ---- transaction grid -------------------------------------------------------------
    offsets = np.arange(0, horizon, ctx.period_frames * ctx.sf, dtype=np.int64)
    starts = offsets[:, None] + ctx.t_starts[None, :]
    ends = starts + ctx.pkt
    deadline = offsets[:, None] + ctx.lead_frames * ctx.sf
    in_horizon = ends <= horizon
    complete = in_horizon.all(axis=1)
    valid = in_horizon & (ends <= deadline)
    T_all = int(offsets.size)
    keep = complete & valid[:, :ctx.n_copies].any(axis=1)
    offsets, starts, ends, valid = offsets[keep], starts[keep], ends[keep], valid[keep]
    T = int(offsets.size)
    K = ctx.t_starts.size
    n_c, n_a = ctx.n_copies, ctx.n_attempts

    collided = np.zeros((T, K), dtype=bool)
    for m in ctx.mesh:
        sel = ctx.slot_ch == m["idx"]
        if not sel.any():
            continue
        collided[:, sel] = (cov_loss[m["ch_id"]].overlap(starts[:, sel], ends[:, sel])
                            > ctx.threshold_samples)

    ok_copies = (valid & ~collided).reshape(T, n_a, n_c)
    attempt_ok = ok_copies.any(axis=2)
    retries_list = sorted(set([0, 1, 2, 3, int(cfg["retries"])]))
    delivery = {r: attempt_ok[:, :r + 1].any(axis=1) for r in retries_list}

    # ---- per-channel & per-pair collision matrix --------------------------------------
    pair_rows, mesh_rows = [], []
    analytic_cache = {}
    for m in ctx.mesh:
        cid = m["ch_id"]
        sel = ctx.slot_ch == m["idx"]
        n_att = int(valid[:, sel].sum())
        n_col = int((collided & valid)[:, sel].sum())
        tf_overlap = int(cov_quad[cid].overlap(ctx.a_s, ctx.a_e).sum())
        tf_loss = int(cov_loss[cid].overlap(ctx.a_s, ctx.a_e).sum())
        tot, cnt = 0.0, 0
        for j in np.flatnonzero(sel):
            v = valid[:, j]
            if not v.any():
                continue
            for st in starts[v, j]:
                key = (m["idx"], int(st) % ctx.dwell)
                if key not in analytic_cache:
                    analytic_cache[key] = analytic_copy_collision_prob(
                        int(st), ctx.pkt, traffic, by_link[cid])
                tot += analytic_cache[key]
                cnt += 1
        a_p = (tot / cnt) if cnt else None
        mesh_rows.append({
            "mesh_ch_id": cid, "mesh_center_mhz": m["center_mhz"],
            "mesh_lo_mhz": m["lo_mhz"], "mesh_hi_mhz": m["hi_mhz"],
            "mesh_obw_mhz": m["obw_mhz"],
            "quad_channels_overlapping": sets[cid],
            "n_quad_channels_overlapping": len(sets[cid]),
            "rk7_harmonic_freq_overlap_mhz": round(overlap_mhz(
                (m["lo_mhz"], m["hi_mhz"]),
                (ctx.harm["harmonic_lo_mhz"], ctx.harm["harmonic_hi_mhz"])), 6),
            "rk7_flag": bool(harm_hit[cid]),
            "tf_collision_prob": tf_overlap / ctx.allowed_samples if ctx.allowed_samples else 0.0,
            "tf_collision_prob_incl_rk7": (tf_loss / ctx.allowed_samples
                                           if ctx.allowed_samples else 0.0),
            "pkt_attempts": n_att, "pkt_collided": n_col,
            "pkt_collision_prob": (n_col / n_att) if n_att else None,
            "analytic_pkt_collision_prob": a_p,
            "rk7_time_exposure_frac": (ctx.harm_active_in_mesh_samples / ctx.allowed_samples
                                       if (harm_hit[cid] and ctx.allowed_samples) else 0.0),
        })
        for q in ctx.quad:
            hit = q["ch_id"] in sets[cid]
            fo = overlap_mhz((m["lo_mhz"], m["hi_mhz"]), (q["lo_mhz"], q["hi_mhz"])) if hit else 0.0
            if hit:
                cq = traffic.channel_coverage(q["ch_id"])
                po = int(((cq.overlap(starts[:, sel], ends[:, sel]) > 0)
                          & valid[:, sel]).sum()) if n_att else 0
                tfq = int(cq.overlap(ctx.a_s, ctx.a_e).sum())
                tfq_p = tfq / ctx.allowed_samples if ctx.allowed_samples else 0.0
                pq = po / n_att if n_att else None
            else:
                po, tfq_p, pq = 0, 0.0, (0.0 if n_att else None)
            pair_rows.append({
                "mesh_ch_id": cid, "mesh_center_mhz": m["center_mhz"],
                "mesh_lo_mhz": m["lo_mhz"], "mesh_hi_mhz": m["hi_mhz"],
                "mesh_obw_mhz": m["obw_mhz"],
                "interferer": "quadlink", "interferer_ch_id": q["ch_id"],
                "interferer_link": q["link"], "interferer_center_mhz": q["center_mhz"],
                "interferer_lo_mhz": q["lo_mhz"], "interferer_hi_mhz": q["hi_mhz"],
                "interferer_obw_mhz": q["obw_mhz"],
                "freq_overlap_mhz": round(fo, 6),
                "freq_overlap_pct_of_mesh": round(100.0 * fo / m["obw_mhz"], 4),
                "freq_collide": bool(hit),
                "tf_collision_prob": tfq_p, "pkt_attempts": n_att,
                "pkt_collided": po, "pkt_collision_prob": pq,
            })
        fo = overlap_mhz((m["lo_mhz"], m["hi_mhz"]),
                         (ctx.harm["harmonic_lo_mhz"], ctx.harm["harmonic_hi_mhz"]))
        hc = ctx.harm_cov
        hp = int(((hc.overlap(starts[:, sel], ends[:, sel]) > 0)
                  & valid[:, sel]).sum()) if (fo > 0 and n_att) else 0
        pair_rows.append({
            "mesh_ch_id": cid, "mesh_center_mhz": m["center_mhz"],
            "mesh_lo_mhz": m["lo_mhz"], "mesh_hi_mhz": m["hi_mhz"], "mesh_obw_mhz": m["obw_mhz"],
            "interferer": "rk7_harmonic",
            "interferer_ch_id": "4x%.3f-%.3f MHz" % (ctx.harm["uhf_ch_start_mhz"],
                                                     ctx.harm["uhf_ch_end_mhz"]),
            "interferer_link": "uhf_pa",
            "interferer_center_mhz": (ctx.harm["harmonic_lo_mhz"] +
                                      ctx.harm["harmonic_hi_mhz"]) / 2.0,
            "interferer_lo_mhz": ctx.harm["harmonic_lo_mhz"],
            "interferer_hi_mhz": ctx.harm["harmonic_hi_mhz"],
            "interferer_obw_mhz": ctx.harm["harmonic_width_mhz"],
            "freq_overlap_mhz": round(fo, 6),
            "freq_overlap_pct_of_mesh": round(100.0 * fo / m["obw_mhz"], 4),
            "freq_collide": bool(fo > 0),
            "tf_collision_prob": (ctx.harm_active_in_mesh_samples / ctx.allowed_samples
                                  if (fo > 0 and ctx.allowed_samples) else 0.0),
            "pkt_attempts": n_att, "pkt_collided": hp,
            "pkt_collision_prob": (hp / n_att) if n_att else None,
        })

    # ---- D7 preload delivery ----------------------------------------------------------
    d7 = {"transactions_simulated": T, "transactions_censored": T_all - T,
          "lead_frames": ctx.lead_frames,
          "lead_ms": ctx.lead_frames * 1e3 / float(ctx.p["frames_per_s"]),
          "attempts_per_transaction": n_a, "copies_per_attempt": n_c,
          "by_retries": {}}
    ok_nodl = (in_horizon & ~collided).reshape(T, n_a, n_c).any(axis=2)
    dl_nodl = ok_nodl[:, :int(cfg["retries"]) + 1].any(axis=1)
    d7["deadline_miss_only"] = int((dl_nodl & ~delivery[int(cfg["retries"])]).sum())
    for r in retries_list:
        dv = delivery[r]
        fails = int((~dv).sum())
        stats = uncertainty(fails, T)
        lat = np.array([], dtype=np.int64)
        if dv.any():
            ao = attempt_ok[:, :r + 1]
            kstar = np.argmax(ao, axis=1)
            rows = np.flatnonzero(dv)
            oc = ok_copies[rows, kstar[rows], :]
            jstar = np.argmax(oc, axis=1)
            col = kstar[rows] * n_c + jstar
            lat = ends[rows, col] - offsets[rows]
        entry = {
            "retries": r, "delivered": int(dv.sum()), "failed": fails,
            "delivery_pct": 100.0 * float(dv.sum()) / T if T else 0.0,
            "uncertainty": stats,
            "latency_frames_p50": (pct(lat, 50) / ctx.sf) if lat.size else None,
            "latency_ms_p50": (pct(lat, 50) * 1e3 / ctx.fs) if lat.size else None,
            "latency_ms_p99": (pct(lat, 99) * 1e3 / ctx.fs) if lat.size else None,
            "latency_ms_p99_9": (pct(lat, 99.9) * 1e3 / ctx.fs) if lat.size else None,
            "latency_ms_max": (float(lat.max()) * 1e3 / ctx.fs) if lat.size else None,
        }
        gate = float(ctx.p["m5_hop_delivery_pct"])
        entry["m5_gate_pct"] = gate
        entry["m5_gate_pass"] = bool(entry["delivery_pct"] >= gate)
        entry["gate_resolvable_at_95pct"] = bool(T >= 3.0 / (max(1e-9, (100.0 - gate) / 100.0)))
        d7["by_retries"][str(r)] = entry
    d7["hop_delivery_no_arq_pct"] = 100.0 * float(attempt_ok[:, 0].mean()) if T else 0.0
    d7["attempt_success_pct_all_slots"] = 100.0 * float(attempt_ok.mean()) if T else 0.0
    d7["configured_retries"] = int(cfg["retries"])
    d7["configured_delivery_pct"] = d7["by_retries"][str(int(cfg["retries"]))]["delivery_pct"]
    p_fail_att = 1.0 - float(attempt_ok.mean()) if T else 1.0
    d7["iid_approx_delivery_pct"] = {
        str(r): 100.0 * (1.0 - p_fail_att ** (r + 1)) for r in retries_list}
    d7["iid_approx_note"] = ("assumes independent attempts; real attempts share FHSS dwells, "
                             "so treat only as a sanity cross-check")

    # ---- worst-case burst loss (per-frame single-PDU probe) ---------------------------
    nf = horizon // ctx.sf
    ps = np.arange(nf, dtype=np.int64) * ctx.sf + ctx.probe_offset
    pe = ps + ctx.pkt
    blocked = np.zeros((ctx.n_ch, nf), dtype=bool)
    for m in ctx.mesh:
        blocked[m["idx"]] = (cov_loss[m["ch_id"]].overlap(ps, pe) > ctx.threshold_samples)
    link_blocked = blocked.all(axis=0)
    burst = {"probe": "one PDU per mesh channel at the first fitting mesh_tx_enable window "
                      "of every superframe",
             "frames_evaluated": int(nf),
             "blocked_frame_frac_per_channel": {
                 m["ch_id"]: float(blocked[m["idx"]].mean()) if nf else 0.0 for m in ctx.mesh},
             "link_blocked_frame_frac": float(link_blocked.mean()) if nf else 0.0,
             "per_channel": {}}
    for m in ctx.mesh:
        rr = runs_of_true(blocked[m["idx"]])
        burst["per_channel"][m["ch_id"]] = {
            "worst_burst_frames": int(rr.max()) if rr.size else 0,
            "worst_burst_ms": ((int(rr.max()) * 1e3 / float(ctx.p["frames_per_s"]))
                               if rr.size else 0.0),
            "burst_p99_9_frames": pct(rr, 99.9), "n_bursts": int(rr.size),
            "bursts_gt_c6_frames": int((rr > ctx.c6_frames).sum()),
        }
    rr = runs_of_true(link_blocked)
    secs = horizon / ctx.fs
    burst["link_all_channels"] = {
        "worst_burst_frames": int(rr.max()) if rr.size else 0,
        "worst_burst_ms": ((int(rr.max()) * 1e3 / float(ctx.p["frames_per_s"]))
                           if rr.size else 0.0),
        "burst_p99_9_frames": pct(rr, 99.9), "n_bursts": int(rr.size),
        "c6_threshold_frames": ctx.c6_frames,
        "bursts_gt_c6_frames": int((rr > ctx.c6_frames).sum()),
        "bursts_gt_c6_per_show_hour_extrapolated":
            (float((rr > ctx.c6_frames).sum()) / secs * 3600.0) if secs > 0 else 0.0,
    }
    fr = runs_of_true(~delivery[int(cfg["retries"])])
    burst["max_consecutive_failed_transactions"] = int(fr.max()) if fr.size else 0

    # ---- gates & notes ---------------------------------------------------------------
    gate = float(ctx.p["m5_hop_delivery_pct"])
    gates = {
        "m5_hop_delivery_gate_pct": gate,
        "m5_configured_retries": int(cfg["retries"]),
        "m5_delivery_pct": d7["configured_delivery_pct"],
        "m5_pass": bool(d7["configured_delivery_pct"] >= gate),
        "m5_no_arq_pass": bool(d7["hop_delivery_no_arq_pct"] >= gate),
        "m3_desense_gate_db": float(ctx.p["m3_desense_max_db"]),
        "m3_desense_computed": False,
        "m3_note": "desense is a measured M3-RF-1 quantity; this tool reports collision "
                   "exposure only and deliberately produces no dB value",
        "c6_outage_duration_frames": ctx.c6_frames,
    }
    return {
        "quadlink_duty": float(duty),
        "quadlink": {"dwell_samples": ctx.dwell, "dwell_us": ctx.dwell * 1e6 / ctx.fs,
                     "hop_rate_per_s": ctx.fs / ctx.dwell,
                     "n_dwells_per_link": traffic.n_dwells, "bursts_total": traffic.n_bursts(),
                     "burst_samples": traffic.burst_samples,
                     "measured_duty_per_link": traffic.measured_duty,
                     "links_active": traffic.links,
                     "independent_realizations_per_link": traffic.n_dwells},
        "horizon_samples": horizon, "horizon_s": horizon / ctx.fs,
        "mesh_allowed_samples": ctx.allowed_samples,
        "mesh_channel_summary": mesh_rows,
        "pair_matrix": pair_rows,
        "d7_preload": d7, "burst_loss": burst, "gates": gates,
    }


# --------------------------------------------------------------------------------------
# Export: machine-readable 2.4 GHz Coexistence Matrix (CSV long form + JSON report).
# --------------------------------------------------------------------------------------
CSV_FIELDS = [
    "row_type", "duty", "seed", "frames", "uhf_ch_start_mhz", "uhf_ch_end_mhz",
    "harm_lo_mhz", "harm_hi_mhz", "rk7_ism_overlap_mhz", "rk7_flag",
    "mesh_ch_id", "mesh_center_mhz", "mesh_lo_mhz", "mesh_hi_mhz", "mesh_obw_mhz",
    "interferer", "interferer_ch_id", "interferer_center_mhz", "interferer_lo_mhz",
    "interferer_hi_mhz", "interferer_obw_mhz", "freq_overlap_mhz",
    "freq_overlap_pct_of_mesh", "freq_collide",
    "tf_collision_prob", "pkt_attempts", "pkt_collided", "pkt_collision_prob",
    "analytic_pkt_collision_prob", "retries", "delivery_pct", "gate_pct", "gate_pass",
    "worst_burst_frames", "worst_burst_ms", "mesh_tx_samples_per_frame", "coex_setup_samples",
]


def matrix_csv_rows(ctx, case):
    h = ctx.harm
    common = {
        "duty": case["quadlink_duty"], "seed": ctx.cfg["seed"], "frames": ctx.frames,
        "uhf_ch_start_mhz": h["uhf_ch_start_mhz"], "uhf_ch_end_mhz": h["uhf_ch_end_mhz"],
        "harm_lo_mhz": h["harmonic_lo_mhz"], "harm_hi_mhz": h["harmonic_hi_mhz"],
        "rk7_ism_overlap_mhz": h["ism_overlap_mhz"], "rk7_flag": h["rk7_flag"],
        "mesh_tx_samples_per_frame": ctx.link_samples, "coex_setup_samples": ctx.setup,
    }
    rows = []
    for r in case["pair_matrix"]:
        row = dict(common)
        row.update({k: r[k] for k in CSV_FIELDS if k in r})
        row["row_type"] = "pair"
        rows.append(row)
    for m in case["mesh_channel_summary"]:
        row = dict(common)
        row.update({
            "row_type": "mesh_summary", "mesh_ch_id": m["mesh_ch_id"],
            "mesh_center_mhz": m["mesh_center_mhz"], "mesh_lo_mhz": m["mesh_lo_mhz"],
            "mesh_hi_mhz": m["mesh_hi_mhz"], "mesh_obw_mhz": m["mesh_obw_mhz"],
            "interferer": "quadlink_all", "interferer_ch_id": "ALL",
            "freq_collide": bool(m["n_quad_channels_overlapping"] > 0),
            "tf_collision_prob": m["tf_collision_prob"],
            "pkt_attempts": m["pkt_attempts"], "pkt_collided": m["pkt_collided"],
            "pkt_collision_prob": m["pkt_collision_prob"],
            "analytic_pkt_collision_prob": m["analytic_pkt_collision_prob"],
            "rk7_flag": m["rk7_flag"],
        })
        rows.append(row)
    for r_str, entry in case["d7_preload"]["by_retries"].items():
        row = dict(common)
        row.update({
            "row_type": "d7_delivery", "mesh_ch_id": "ALL", "interferer": "quadlink_all",
            "interferer_ch_id": "ALL", "retries": int(r_str),
            "delivery_pct": entry["delivery_pct"], "gate_pct": entry["m5_gate_pct"],
            "gate_pass": entry["m5_gate_pass"],
            "pkt_attempts": case["d7_preload"]["transactions_simulated"],
            "pkt_collided": entry["failed"],
        })
        rows.append(row)
    lb = case["burst_loss"]["link_all_channels"]
    row = dict(common)
    row.update({"row_type": "burst_loss", "mesh_ch_id": "ALL", "interferer": "quadlink_all",
                "interferer_ch_id": "ALL", "worst_burst_frames": lb["worst_burst_frames"],
                "worst_burst_ms": lb["worst_burst_ms"]})
    rows.append(row)
    for cid, b in case["burst_loss"]["per_channel"].items():
        row = dict(common)
        row.update({"row_type": "burst_loss", "mesh_ch_id": cid, "interferer": "quadlink_all",
                    "interferer_ch_id": "ALL", "worst_burst_frames": b["worst_burst_frames"],
                    "worst_burst_ms": b["worst_burst_ms"]})
        rows.append(row)
    return rows


def write_csv(path, rows):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in CSV_FIELDS})


def write_json(path, doc):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, indent=2, sort_keys=True, default=_jsonable)
        fh.write("\n")


ASSUMPTIONS = [
    "Quad-Link channel raster: uniform %.2f MHz pitch, %.2f MHz band-edge margin, "
    "2.4-A = lower %d channels, 2.4-B = upper %d (Area 5 fixes only 5.40 MHz OBW and 7+8 counts)."
    % (QUAD_PITCH_MHZ, QUAD_EDGE_MARGIN_MHZ, QUAD_N_A, QUAD_N_B),
    "Quad-Link hop dwell %.0f us (%.0f hops/s), uniform i.i.d. channel selection, no blacklisting."
    % (QUAD_DWELL_US, 1e6 / QUAD_DWELL_US),
    "Quad-Link video load modelled as one contiguous burst per dwell of length duty*dwell, "
    "start = u*(dwell-burst) with u~U[0,1] drawn once per dwell (nested across duty values).",
    "Both 2.4-A and 2.4-B transmit simultaneously and independently.",
    "WMAS mesh plan = nRF52840 BLE-mesh advertising bearer, adv channels 2402/2426/2480 MHz, "
    "2.0 MHz OBW; no mesh channel plan exists in params/.",
    "Mesh PDU airtime %.0f us (BLE 1 Mbps, 15-byte payload); one copy per mesh channel per attempt."
    % MESH_PKT_US,
    "ARQ retry slots pre-allocated %d frames after the previous attempt ends, outcome-independent "
    "(makes delivery(r) nested in r)." % RETRY_GAP_FRAMES,
    "One D7 preload/telemetry transaction every %d frames (%.1f ms) per mic."
    % (PRELOAD_PERIOD_FRAMES, PRELOAD_PERIOD_FRAMES / 2.0),
    "Peer mesh RX is blanked by the peer own UHF RX window with the same setup lead "
    "(spec normatively gates mesh TX only); disable with --no-peer-rx-gating.",
    "Any time+frequency overlap destroys the PDU (no FEC/interleaving/capture credit); "
    "tune with --loss-overlap-frac and --freq-guard-mhz.",
    "RK-7 4th harmonic is a frequency-plan flag by default (--rk7-mode plan-only); "
    "co-channel mode adds it as an interferer during the endpoints UHF TX windows, "
    "with no path-loss or dB modelling.",
    "IEEE 802.11 2.4 GHz channel raster included only as a public venue-planning reference.",
    "No desense, PER, SINR or any dB quantity is computed anywhere in this tool.",
]


def build_document(ctx, cases):
    doc = {
        "tool": "tools/sim_coex_2p4ghz.py", "tool_version": TOOL_VERSION,
        "schema": "wmas-2p4-coex-matrix/1",
        "config": ctx.cfg,
        "provenance": {
            "params": ctx.prov, "params_loader": ctx.pinfo,
            "gating_model": ctx.gating_src,
            "repo_sourced_facts": {
                "quadlink_obw_mhz": QUAD_OBW_MHZ, "quadlink_channels": [QUAD_N_A, QUAD_N_B],
                "source": "eco/BACKLOG.adoc Area 5 (branch docs/cross-project-coex-backlog)",
                "ism_band_mhz": [ISM_LO_MHZ, ISM_HI_MHZ],
                "rk7_source": "spec/sections/a-system.adoc section 12 RK-7 + Area 5",
                "m5_hop_delivery_pct": ctx.p["m5_hop_delivery_pct"],
                "m3_desense_max_db": ctx.p["m3_desense_max_db"],
                "d7_mesh_preload_lead_frames": ctx.p["d7_mesh_preload_lead_frames"],
                "coex_setup_samples": ctx.p["coex_setup_samples"],
            },
            "assumptions": ASSUMPTIONS,
        },
        "timing": ctx.timing_report(),
        "frequency_plan": {
            "ism_band_mhz": [ISM_LO_MHZ, ISM_HI_MHZ],
            "mesh_channels": ctx.mesh, "quadlink_channels": ctx.quad,
            "wifi_reference_channels": ctx.wifi,
            "rk7": ctx.harm,
            "rk7_safe_uhf_start_mhz_min": rk7_safe_start_mhz(4),
            "uhf_tv_raster_scan": ctx.uhf_scan,
        },
        "cases": cases,
    }
    if len(cases) > 1:
        mono_coll, mono_del = True, True
        for i in range(1, len(cases)):
            a, b = cases[i - 1], cases[i]
            for ma, mb in zip(a["mesh_channel_summary"], b["mesh_channel_summary"]):
                pa, pb = ma["pkt_collision_prob"], mb["pkt_collision_prob"]
                if pa is not None and pb is not None and pb < pa - 1e-12:
                    mono_coll = False
                if mb["tf_collision_prob"] < ma["tf_collision_prob"] - 1e-12:
                    mono_coll = False
            for r in a["d7_preload"]["by_retries"]:
                if b["d7_preload"]["by_retries"][r]["delivery_pct"] > \
                        a["d7_preload"]["by_retries"][r]["delivery_pct"] + 1e-12:
                    mono_del = False
        doc["sweep_monotonicity"] = {
            "duty_order": [c["quadlink_duty"] for c in cases],
            "collision_nondecreasing_in_duty": bool(mono_coll),
            "delivery_nonincreasing_in_duty": bool(mono_del),
        }
    for c in cases:
        rr = sorted(int(k) for k in c["d7_preload"]["by_retries"])
        vals = [c["d7_preload"]["by_retries"][str(r)]["delivery_pct"] for r in rr]
        c["d7_preload"]["retries_monotone"] = all(vals[i] <= vals[i + 1] + 1e-12
                                                  for i in range(len(vals) - 1))
    return doc


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------
def _find_repo_root(explicit=None):
    if explicit:
        return os.path.abspath(explicit)
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (os.path.dirname(here), here, os.getcwd()):
        if os.path.isfile(os.path.join(cand, "params", "coex_windows.yaml")):
            return cand
    return os.path.dirname(here)


def _float_list(text):
    return [float(x) for x in str(text).replace(" ", "").split(",") if x != ""]


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description="WMAS 2.4 GHz mesh vs Quad-Link 2.4-A/B FHSS coexistence simulator "
                    "(Area 5 / M3-RF-1 / M5).  Stdlib + numpy only; no dB claims.")
    ap.add_argument("--uhf-ch-start-mhz", type=float, default=614.0)
    ap.add_argument("--uhf-ch-width-mhz", type=float, default=None,
                    help="default: params tv_channel_mhz (8.0); use 6.875 for the exact RK-7 span")
    ap.add_argument("--quadlink-duty", type=str, default="0.5",
                    help="single value or comma sweep, e.g. 0.1,0.25,0.5,0.75,1.0")
    ap.add_argument("--retries", type=int, default=2)
    ap.add_argument("--frames", type=int, default=200000, help="500 us superframes")
    ap.add_argument("--seed", type=int, default=20261222)
    ap.add_argument("--out-json", type=str, default=None)
    ap.add_argument("--out-csv", type=str, default=None)
    ap.add_argument("--quick", action="store_true", help="short run (< 10 s)")
    ap.add_argument("--repo-root", type=str, default=None)
    ap.add_argument("--allow-fallback-gating", action="store_true")
    ap.add_argument("--mesh-channels", type=str, default=None,
                    help="comma MHz centers (default BLE adv 2402,2426,2480)")
    ap.add_argument("--mesh-obw-mhz", type=float, default=MESH_OBW_MHZ)
    ap.add_argument("--mesh-pkt-us", type=float, default=MESH_PKT_US)
    ap.add_argument("--mesh-copies", type=int, default=0, help="0 = one copy per mesh channel")
    ap.add_argument("--mesh-tx-device", choices=("base", "mic", "beltpack"), default="base")
    ap.add_argument("--mesh-peer-device", choices=("mic", "beltpack", "base", "none"), default="mic")
    ap.add_argument("--mesh-mode", choices=("baseline", "extended_rx"), default="baseline")
    ap.add_argument("--peer-rx-gating", dest="peer_rx_gating", action="store_true", default=True)
    ap.add_argument("--no-peer-rx-gating", dest="peer_rx_gating", action="store_false")
    ap.add_argument("--retry-gap-frames", type=int, default=RETRY_GAP_FRAMES)
    ap.add_argument("--preload-period-frames", type=int, default=PRELOAD_PERIOD_FRAMES)
    ap.add_argument("--lead-frames", type=int, default=None,
                    help="default: params d7_mesh_preload_lead_frames (100)")
    ap.add_argument("--quadlink-dwell-us", type=float, default=QUAD_DWELL_US)
    ap.add_argument("--quadlink-links", type=str, default="2.4-A,2.4-B")
    ap.add_argument("--quad-obw-mhz", type=float, default=QUAD_OBW_MHZ)
    ap.add_argument("--quad-pitch-mhz", type=float, default=QUAD_PITCH_MHZ)
    ap.add_argument("--quad-edge-mhz", type=float, default=QUAD_EDGE_MARGIN_MHZ)
    ap.add_argument("--quad-centers-a", type=str, default=None)
    ap.add_argument("--quad-centers-b", type=str, default=None)
    ap.add_argument("--freq-guard-mhz", type=float, default=0.0)
    ap.add_argument("--loss-overlap-frac", type=float, default=0.0)
    ap.add_argument("--rk7-mode", choices=("plan-only", "co-channel"), default="plan-only")
    ap.add_argument("--wifi-obw-mhz", type=float, default=20.0)
    ap.add_argument("--uhf-scan-step-mhz", type=float, default=8.0,
                    help="0 disables the UHF TV-raster harmonic scan")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)
    if a.quick:
        a.frames = min(a.frames, 2000)
    if a.frames < 1:
        ap.error("--frames must be >= 1")
    if a.retries < 0:
        ap.error("--retries must be >= 0")
    if not 0.0 <= a.loss_overlap_frac <= 1.0:
        ap.error("--loss-overlap-frac must be in [0,1]")
    return a


def cfg_from_args(a):
    repo_root = _find_repo_root(a.repo_root)
    p, _, _ = load_repo_params(repo_root)
    width = a.uhf_ch_width_mhz if a.uhf_ch_width_mhz is not None else float(p["tv_channel_mhz"])
    duties = _float_list(a.quadlink_duty)
    for d in duties:
        if not 0.0 <= d <= 1.0:
            raise SystemExit("--quadlink-duty values must be in [0,1]")
    centers = _float_list(a.mesh_channels) if a.mesh_channels else list(MESH_ADV_CENTERS_MHZ)
    links = tuple(x for x in a.quadlink_links.split(",") if x)
    for l in links:
        if l not in ("2.4-A", "2.4-B"):
            raise SystemExit("--quadlink-links must be 2.4-A and/or 2.4-B")
    return {
        "repo_root": repo_root, "frames": int(a.frames), "seed": int(a.seed),
        "retries": int(a.retries), "duties": duties,
        "uhf_ch_start_mhz": float(a.uhf_ch_start_mhz), "uhf_ch_width_mhz": float(width),
        "uhf_scan_step_mhz": float(a.uhf_scan_step_mhz),
        "mesh_centers": centers, "mesh_obw_mhz": float(a.mesh_obw_mhz),
        "mesh_pkt_us": float(a.mesh_pkt_us), "mesh_copies": int(a.mesh_copies),
        "mesh_tx_device": a.mesh_tx_device, "mesh_peer_device": a.mesh_peer_device,
        "mesh_mode": a.mesh_mode, "peer_rx_gating": bool(a.peer_rx_gating),
        "retry_gap_frames": int(a.retry_gap_frames),
        "preload_period_frames": int(a.preload_period_frames),
        "lead_frames": a.lead_frames,
        "quad_dwell_us": float(a.quadlink_dwell_us), "quad_links": links,
        "quad_obw_mhz": float(a.quad_obw_mhz), "quad_pitch_mhz": float(a.quad_pitch_mhz),
        "quad_edge_mhz": float(a.quad_edge_mhz),
        "quad_centers_a": _float_list(a.quad_centers_a) if a.quad_centers_a else None,
        "quad_centers_b": _float_list(a.quad_centers_b) if a.quad_centers_b else None,
        "freq_guard_mhz": float(a.freq_guard_mhz),
        "loss_overlap_frac": float(a.loss_overlap_frac),
        "rk7_mode": a.rk7_mode, "wifi_obw_mhz": float(a.wifi_obw_mhz),
        "allow_fallback_gating": bool(a.allow_fallback_gating),
    }


def print_summary(ctx, cases, quiet=False):
    if quiet:
        return
    h = ctx.harm
    print("WMAS 2.4 GHz coexistence simulator v%s  (stdlib+numpy, no dB claims)" % TOOL_VERSION)
    print("gating: %s   params: %s" % (ctx.gating_src, ctx.pinfo["engine"]))
    print("UHF %.3f-%.3f MHz -> 4th harmonic %.3f-%.3f MHz : ISM overlap %.3f MHz  RK-7=%s"
          % (h["uhf_ch_start_mhz"], h["uhf_ch_end_mhz"], h["harmonic_lo_mhz"], h["harmonic_hi_mhz"],
             h["ism_overlap_mhz"], h["rk7_flag"]))
    if h["rk7_flag"]:
        print("  RK-7 equivalent UHF span: %s MHz" % h["rk7_equivalent_uhf_range_mhz"])
        print("  mesh hit : %s" % [c["ch_id"] for c in h["mesh_channels_hit"]])
        print("  quad hit : %s" % [c["ch_id"] for c in h["quad_channels_hit"]])
        print("  wifi hit : %s" % [c["ch_id"] for c in h["wifi_channels_hit"]])
    print("link %s->%s (%s, peer gating=%s): mesh TX %d/%d samples/frame (%.2f%%), PDU %.1f us"
          % (ctx.tx_device, ctx.peer_device, ctx.mode, ctx.cfg["peer_rx_gating"],
             ctx.link_samples, ctx.sf, 100.0 * ctx.link_samples / ctx.sf, ctx.pkt * 1e6 / ctx.fs))
    print("setup-lead audit (blanked samples before UHF RX start): %s"
          % {d: v["blanked_samples_before_rx_start"] for d, v in ctx.setup_audit.items()})
    print("mesh TX concurrent with own UHF PA (RK-7 geometry): %.2f%% of mesh TX time"
          % ctx.timing_report()["rk7_self_exposure_geometry"]["pct_of_link_mesh_tx_time"])
    for c in cases:
        d7 = c["d7_preload"]
        print("")
        print("--- Quad-Link duty %.0f%%  (%.2f s, %d transactions, %d dwells/link) ---"
              % (100 * c["quadlink_duty"], c["horizon_s"], d7["transactions_simulated"],
                 c["quadlink"]["n_dwells_per_link"]))
        print("  mesh ch   f(MHz)   #quad-ovl   P_tf     P_pkt(sim)  P_pkt(exact)  RK7   worst-burst(fr)")
        for m in c["mesh_channel_summary"]:
            wb = c["burst_loss"]["per_channel"][m["mesh_ch_id"]]["worst_burst_frames"]
            ps = ("n/a" if m["pkt_collision_prob"] is None
                  else "%.5f" % m["pkt_collision_prob"])
            pa = ("n/a" if m["analytic_pkt_collision_prob"] is None
                  else "%.5f" % m["analytic_pkt_collision_prob"])
            print("  %-8s %8.2f   %9d   %8.5f   %9s   %11s   %-5s %6d"
                  % (m["mesh_ch_id"], m["mesh_center_mhz"], m["n_quad_channels_overlapping"],
                     m["tf_collision_prob"], ps, pa, m["rk7_flag"], wb))
        for r in sorted(int(k) for k in d7["by_retries"]):
            e = d7["by_retries"][str(r)]
            print("  D7 preload r=%d: delivery %.4f%% (%d/%d)  M5 gate %.1f%% -> %s%s"
                  % (r, e["delivery_pct"], e["delivered"], d7["transactions_simulated"],
                     e["m5_gate_pct"], "PASS" if e["m5_gate_pass"] else "FAIL",
                     "" if e["gate_resolvable_at_95pct"] else "  [N too small to resolve gate]"))
        lb = c["burst_loss"]["link_all_channels"]
        print("  worst burst (all mesh channels blocked): %d frames (%.2f ms); "
              "bursts > %d frames: %d"
              % (lb["worst_burst_frames"], lb["worst_burst_ms"], lb["c6_threshold_frames"],
                 lb["bursts_gt_c6_frames"]))


def main(argv=None):
    a = parse_args(argv)
    cfg = cfg_from_args(a)
    ctx = Context(cfg)
    cases = [run_case(ctx, d) for d in cfg["duties"]]
    doc = build_document(ctx, cases)
    print_summary(ctx, cases, a.quiet)
    if a.out_json:
        write_json(a.out_json, doc)
        if not a.quiet:
            print("")
            print("wrote JSON: %s" % a.out_json)
    if a.out_csv:
        rows = []
        for c in cases:
            rows += matrix_csv_rows(ctx, c)
        write_csv(a.out_csv, rows)
        if not a.quiet:
            print("wrote CSV : %s (%d rows)" % (a.out_csv, len(rows)))
    return doc


if __name__ == "__main__":
    main()
