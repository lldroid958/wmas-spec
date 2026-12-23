#!/usr/bin/env python3
"""M3/M5 Quad-Link 2.4-A/B FHSS sweep + Cross-Project Master Clock Tree validator (Area 5).

Backlog: eco/BACKLOG.adoc Area 5 (Quad-Link FHSS M3/M5 test-profile gap, joint Master Clock
Tree / M3-CLK-1 gap) and Area 4 (96 kHz / 48 kHz 47-tap half-band Zynq bridge).
Gates: M3-CLK-1 (E 2/4 Option A/B discipline + elastic buffer), M3-RF-1 (E 2/4 desense
< m3_desense_max_db), M5 (E 6 m5_hop_delivery_pct + D7 preload lead).

IS: (1) an EXACT rational/integer proof of the joint clock tree (40.000 MHz -> 9.600 MSPS
-> 48 kHz / 96 kHz, Option B 2500/3 PLL, 500 us commensurability, 47-tap bridge delay,
Option A/B/C/D ppm + samples/hour + latency); (2) a deterministic sample-exact M3-RF-1/M5
acceptance-VECTOR generator (blanking ON/OFF x hop dwell x burst duty x power offset).

IS NOT: a desense measurement.  m3_desense_max_db is a MEASURED M3-RF-1 quantity, which is
why tools/sim_coex_2p4ghz.py emits no dB at all.  Here EXPOSURE is rigorous and repo-derived
(bit-exact reference/wmas_ref/coex_gating.py), while DESENSE is either
  --desense-model measured  : bench dB via --measured-desense-json (acceptance_valid=true), or
  --desense-model surrogate : the ASSUMPTION transfer function below; every row is stamped
                              desense_source=ASSUMPTION_SURROGATE, acceptance_valid=false.
Never present surrogate dB as an RF claim.

Layers (AGENTS.md): params win on values, the reference model wins on bit-exact gating.
params/*.yaml load with ZERO silent fallbacks (fallback_count == 0); a missing required key
is a hard error.  Non-params values are tagged `# ASSUMPTION:` and listed in provenance.
Only repo import is reference/wmas_ref/coex_gating.py (main, ECO v6.3-rev1.3); constants of
tools/sim_coex_2p4ghz.py and reference/wmas_ref/halfband_96k.py are cross-checked by
READ-ONLY TEXT SCAN (never imported); a mismatch is a layer DEFECT.

  python3 tools/validate_m3_m5_coex_clk.py --mode all \
      --out-json build/m3_m5_coex_clk_report.json --out-md build/m3_m5_coex_clk_report.md
"""
from __future__ import annotations

import argparse
import datetime
import glob
import importlib.util
import json
import math
import os
import re
import sys
from fractions import Fraction

import numpy as np

TOOL_VERSION = "1.0"
SCHEMA = "wmas-m3-m5-coex-clk/1"

# --------------------------------------------------------------------------------------
# Repo PROSE facts (eco/BACKLOG.adoc Area 4 / Area 5), not params/.  Declared, listed in
# provenance.non_param_constants, CLI-overridable.  These are NOT silent YAML fallbacks.
# --------------------------------------------------------------------------------------
ISM_LO_MHZ, ISM_HI_MHZ = 2400.0, 2483.5
QUAD_OBW_MHZ = 5.40          # BACKLOG Area 5: "5.40 MHz OBW"
QUAD_N_A, QUAD_N_B = 7, 8    # BACKLOG Area 5: "7+8 ch FHSS"
BRIDGE_FS_HZ = 96000         # BACKLOG Area 4: 96 kHz LVDS TDM / half-band bridge
HALFBAND_TAPS = 47           # BACKLOG Area 4: 47-tap symmetric half-band

# ASSUMPTION: Quad-Link raster.  Area 5 fixes only OBW + 7/8 counts: uniform 5.5 MHz pitch
# ASSUMPTION: (0.10 MHz inter-channel guard), 0.55 MHz band-edge margin, 2.4-A lower 7,
# ASSUMPTION: 2.4-B upper 8.  Same as tools/sim_coex_2p4ghz.py QUAD_PITCH_MHZ /
# ASSUMPTION: QUAD_EDGE_MARGIN_MHZ (cross-checked by read-only text scan).
QUAD_PITCH_MHZ, QUAD_EDGE_MARGIN_MHZ = 5.5, 0.55
# ASSUMPTION: hop dwell 2000 us (500 hops/s), uniform i.i.d. channel choice, no adaptive
# ASSUMPTION: blacklisting; one contiguous burst of length duty*dwell per dwell starting at
# ASSUMPTION: u*(dwell-burst), u ~ U[0,1].  Matches sim_coex_2p4ghz.py QUAD_DWELL_US.
QUAD_DWELL_US_DEFAULT = 2000.0
# ASSUMPTION: mesh plan = nRF52840 BLE-mesh advertising bearer (A 2 BOM nRF52840+nRF21540),
# ASSUMPTION: adv 37/38/39 = 2402/2426/2480 MHz, 2.0 MHz conservative OBW.  No plan in params/.
MESH_ADV_CENTERS_MHZ, MESH_OBW_MHZ = (2402.0, 2426.0, 2480.0), 2.0
# ASSUMPTION: PDU airtime 200 us (BLE 1 Mbps: 8 us/byte * (1 preamble + 4 AA + 2 PDU header
# ASSUMPTION: + 15 payload + 3 CRC)); one copy per mesh channel per attempt; retry slots
# ASSUMPTION: pre-allocated 4 frames later; one preload transaction every 50 frames (25 ms).
MESH_PKT_US, RETRY_GAP_FRAMES, PRELOAD_PERIOD_FRAMES = 200.0, 4, 50
# ASSUMPTION: Area 4 LVDS TDM one-way transport 10-30 us @ 96 kHz (prose range).
LVDS_TDM_US_MIN, LVDS_TDM_US_MAX = 10.0, 30.0
# ASSUMPTION: Area 4 prose "fast IEM 2.40 ms" nets out AES67 / plugin-oversampling savings
# ASSUMPTION: and is NOT reconcilable from params/; reported NOT_RECONCILED, never a pass.
AREA4_FAST_IEM_MS = 2.40

# ---- DESENSE ASSUMPTIONS (surrogate mode only; never a measurement) -------------------
# ASSUMPTION: Quad-Link EIRP 20 dBm proxy = the IMDA 2.4 GHz ceiling that params
# ASSUMPTION: ctrl_24ghz_eirp_dbm imposes on WMAS.  Area 5 states no Quad-Link power.
QUAD_EIRP_DBM_DEFAULT = 20.0
# ASSUMPTION: co-located 2.4 GHz whip <-> UHF paddle/helical antenna isolation 35 dB in the
# ASSUMPTION: same enclosure (own-mesh desense path; no spatial separation credit).
MESH_ANT_ISOLATION_DB = 35.0
# ASSUMPTION: lumped UHF front-end 2.4 GHz suppression 70 dB referred to an equivalent
# ASSUMPTION: IN-BAND noise power at the victim LNA input (SAW/LNA out-of-band selectivity
# ASSUMPTION: + AGC/blocking + reciprocal-mixing / IMD conversion).  This single lumped term
# ASSUMPTION: dominates the surrogate uncertainty; it is NOT measured and MUST be replaced
# ASSUMPTION: by M3-RF-1 bench data before any acceptance claim.
UHF_REJECTION_DB = 70.0
# ASSUMPTION: desense = 10*log10(1 + sum_i exposure_i * 10^((I_eq_i - N)/10)), i.e.
# ASSUMPTION: non-coherent addition of exposure-weighted equivalent in-band noise to the
# ASSUMPTION: repo noise floor.  No SINR / PER / EVM claim is made anywhere.

PARAM_SKIP = {"reconciliation.yaml"}

REQUIRED_PARAMS = (
    # params/latency_budget.yaml (A 6.0 / 6.1)
    "clock_ref_hz", "audio_fs_hz", "pll_ratio", "clock_ppm", "drift_samples_per_s",
    "asrc_penalty", "limit_ms", "stage_elastic_fast", "stage_elastic_spec",
    "total_iem_fast", "total_iem_spec", "total_mic_fast", "total_mic_spec",
    "free_iem_fast_005", "free_iem_spec_026", "free_mic_fast_005", "free_mic_spec_026",
    # params/phy_numerology.yaml
    "f_s", "superframe_us", "superframe_samples", "frames_per_s",
    "coex_setup_samples", "coex_setup_ns",
    # params/coex_windows.yaml
    "dl_sync_start_sample", "dl_sync_end_sample", "dl_data_end_sample",
    "ul_sync_start_sample", "ul_data_end_sample", "guard2_end_sample",
    "coex_beltpack_rx_samples", "coex_mic_rx_samples", "coex_base_rx_samples",
    "d7_mesh_preload_lead_ms", "d1_nominal_radius_m",
    # params/ctrl_plane.yaml
    "d7_mesh_preload_lead_frames",
    # params/verif_gates.yaml
    "m3_desense_max_db", "m5_hop_delivery_pct",
    # params/system_requirements.yaml
    "ctrl_24ghz_eirp_dbm", "outage_event_duration_ms", "outage_events_max_per_show_hour",
    # params/link_budget.yaml
    "dl_noise_floor_dbm", "ul_noise_floor_dbm",
    # params/phy_ctrl_ta.yaml
    "speed_of_light_m_per_s", "tdd_phase_bits", "tdd_phase_states", "tdd_phase_code_dl_sync",
)
# Optional: used when present, else the declared prose constant above is used and recorded
# in provenance.non_param_constants (explicit, never silent).
OPTIONAL_PARAMS = ("bridge_fs_hz", "halfband_taps", "quad_obw_mhz", "quad_n_ch_a", "quad_n_ch_b")


# --------------------------------------------------------------------------------------
# Dependency-free params/*.yaml reader (stdlib only; PyYAML is NOT used).
# --------------------------------------------------------------------------------------
class ParamsError(RuntimeError):
    """params/*.yaml cannot supply a required value (zero-fallback policy)."""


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
    if low.startswith(("0x", "0o", "0b", "-0x", "-0o", "-0b")):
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


_FLAT_RE = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*\{(.*)\}\s*$")


def _mini_yaml_params(text):
    """Parse the repo flat dialect `name: {value: X, unit: ..., spec: ...}`.

    Unparsed non-comment lines are COUNTED and reported, never silently turned into a value.
    """
    out, unparsed = {}, []
    for lineno, raw in enumerate(text.splitlines(), 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        m = _FLAT_RE.match(raw.split("#", 1)[0].strip())
        if not m:
            unparsed.append((lineno, s[:80]))
            continue
        entry = {}
        for field in _split_top_level(m.group(2)):
            if ":" in field:
                k, v = field.split(":", 1)
                entry[k.strip()] = _scalar(v)
        if "value" not in entry:
            unparsed.append((lineno, s[:80]))
            continue
        out[m.group(1)] = entry
    return out, unparsed


def _coerce_ratio(entry):
    v = entry["value"]
    if isinstance(v, str) and "/" in v and entry.get("unit") == "ratio":
        n, d = v.split("/")
        return Fraction(int(n), int(d))
    return v


def find_repo_root(explicit=None):
    if explicit:
        return os.path.abspath(explicit)
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (os.path.dirname(here), here, os.getcwd()):
        if os.path.isfile(os.path.join(cand, "params", "coex_windows.yaml")):
            return cand
    return os.path.dirname(here)


def load_params_strict(repo_root, required=REQUIRED_PARAMS, optional=OPTIONAL_PARAMS):
    """Return (values, provenance, loader_info).  ZERO silent fallbacks.

    A required key absent from params/*.yaml raises ParamsError; it is never defaulted,
    so loader_info['fallback_count'] is always 0 on success.
    """
    pdir = os.path.join(repo_root, "params")
    if not os.path.isdir(pdir):
        raise ParamsError("params/ directory not found under %r" % repo_root)
    values, prov, files, unparsed = {}, {}, [], []
    for path in sorted(glob.glob(os.path.join(pdir, "*.yaml"))):
        fn = os.path.basename(path)
        if fn in PARAM_SKIP:
            continue
        with open(path, encoding="utf-8") as fh:
            entries, bad = _mini_yaml_params(fh.read())
        files.append(fn)
        unparsed.extend((fn, ln, t) for ln, t in bad)
        for name, entry in entries.items():
            if name in values:
                raise ParamsError("duplicate parameter %r in %s and %s"
                                  % (name, fn, prov[name]["file"]))
            values[name] = _coerce_ratio(entry)
            prov[name] = {"file": "params/" + fn, "unit": entry.get("unit", ""),
                          "spec": entry.get("spec", ""), "raw_value": entry["value"]}
    missing = [k for k in required if k not in values]
    info = {"engine": "stdlib-mini-parser (no PyYAML)", "repo_root": repo_root,
            "files_parsed": files, "files_skipped": sorted(PARAM_SKIP),
            "required_count": len(required),
            "resolved_required_count": len(required) - len(missing),
            "missing_required": missing, "fallback_count": len(missing),
            "optional_absent": [k for k in optional if k not in values],
            "unparsed_line_count": len(unparsed), "unparsed_lines": unparsed[:20]}
    if missing:
        raise ParamsError("zero-fallback policy violated: required params missing from "
                          "params/*.yaml: %s (repo_root=%r)"
                          % (", ".join(missing), repo_root))
    return values, prov, info


# --------------------------------------------------------------------------------------
# Read-only cross-checks against sibling main-branch files (text scan, never imported).
# --------------------------------------------------------------------------------------
def _scan_constants(path, names):
    """Extract simple `NAME = <literal>` module constants by regex.  Read-only."""
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as fh:
        text = fh.read()
    found = {}
    for name in names:
        m = re.search(r"^%s\s*=\s*([^\n#]+)" % re.escape(name), text, re.M)
        if not m:
            continue
        tok = m.group(1).strip()
        try:
            found[name] = eval(tok, {"__builtins__": {}}, {})  # numeric / tuple literal only
        except Exception:
            found[name] = tok
    return found


def cross_check_repo(repo_root, quad_obw, n_a, n_b, bridge_fs, taps):
    """Absent file -> 'file_absent' (non-fatal).  Different value -> 'DEFECT'."""
    checks = []
    sim = _scan_constants(os.path.join(repo_root, "tools", "sim_coex_2p4ghz.py"),
                          ("QUAD_OBW_MHZ", "QUAD_N_A", "QUAD_N_B", "QUAD_PITCH_MHZ",
                           "QUAD_EDGE_MARGIN_MHZ", "QUAD_DWELL_US", "MESH_OBW_MHZ",
                           "MESH_PKT_US", "MESH_ADV_CENTERS_MHZ", "RETRY_GAP_FRAMES",
                           "PRELOAD_PERIOD_FRAMES"))
    hb = _scan_constants(os.path.join(repo_root, "reference", "wmas_ref", "halfband_96k.py"),
                         ("FS_HI_HZ", "N_TAPS", "CLOCKS_PER_HI_SAMPLE",
                          "HI_SAMPLES_PER_FRAME", "LO_SAMPLES_PER_FRAME"))
    ours_sim = {"QUAD_OBW_MHZ": quad_obw, "QUAD_N_A": n_a, "QUAD_N_B": n_b,
                "QUAD_PITCH_MHZ": QUAD_PITCH_MHZ,
                "QUAD_EDGE_MARGIN_MHZ": QUAD_EDGE_MARGIN_MHZ,
                "QUAD_DWELL_US": QUAD_DWELL_US_DEFAULT, "MESH_OBW_MHZ": MESH_OBW_MHZ,
                "MESH_PKT_US": MESH_PKT_US, "MESH_ADV_CENTERS_MHZ": MESH_ADV_CENTERS_MHZ,
                "RETRY_GAP_FRAMES": RETRY_GAP_FRAMES,
                "PRELOAD_PERIOD_FRAMES": PRELOAD_PERIOD_FRAMES}
    ours_hb = {"FS_HI_HZ": float(bridge_fs), "N_TAPS": float(taps)}
    for owner, found, ours in (("tools/sim_coex_2p4ghz.py", sim, ours_sim),
                               ("reference/wmas_ref/halfband_96k.py", hb, ours_hb)):
        for name, val in ours.items():
            if found is None:
                st, theirs = "file_absent", None
            elif name not in found:
                st, theirs = "constant_absent", None
            else:
                theirs = found[name]
                if isinstance(val, (tuple, list)) and isinstance(theirs, (tuple, list)):
                    same = tuple(theirs) == tuple(val)
                else:
                    try:
                        same = float(theirs) == float(val)
                    except (TypeError, ValueError):
                        same = False
                st = "agree" if same else "DEFECT"
            checks.append({"owner": owner, "constant": name, "ours": val,
                           "theirs": theirs, "status": st})
    return {"checks": checks, "defects": [c for c in checks if c["status"] == "DEFECT"],
            "note": "read-only text scan; sibling tools are never imported"}


# --------------------------------------------------------------------------------------
# Gating: bit-exact authority is reference/wmas_ref/coex_gating.py (D 9.3).
# --------------------------------------------------------------------------------------
def load_gating(repo_root):
    path = os.path.join(repo_root, "reference", "wmas_ref", "coex_gating.py")
    if not os.path.isfile(path):
        raise ParamsError("reference/wmas_ref/coex_gating.py not found under %r; "
                          "pass --repo-root" % repo_root)
    spec = importlib.util.spec_from_file_location("_wmas_coex_gating_validator", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, "reference/wmas_ref/coex_gating.py"


def rx_window_from_params(p, device, mode):
    """Inclusive [lo, hi] UHF RX window derived from params/coex_windows.yaml."""
    if device == "beltpack":
        return int(p["dl_sync_start_sample"]), int(p["dl_data_end_sample"])
    if device == "mic":
        if mode == "extended_rx":
            return int(p["dl_sync_start_sample"]), int(p["dl_data_end_sample"])
        return int(p["dl_sync_start_sample"]), int(p["dl_sync_end_sample"])
    if device == "base":
        return int(p["ul_sync_start_sample"]), int(p["ul_data_end_sample"])
    raise ValueError("unsupported device %r" % device)


def derived_mask(p, device, mode):
    """params-derived semantic clone of mesh_tx_enable, used ONLY as an audit oracle."""
    n, setup = int(p["superframe_samples"]), int(p["coex_setup_samples"])
    lo, hi = rx_window_from_params(p, device, mode)
    out = np.ones(n, dtype=bool)
    for s in range(n):
        for off in range(setup + 1):
            probe = (s + off) % n
            if lo <= probe <= hi:
                out[s] = False
                break
    return out


def circular_true_runs(mask):
    """Half-open [lo, hi) runs of True on a circular buffer of length len(mask)."""
    n = len(mask)
    if bool(np.all(mask)):
        return [(0, n)]
    if not bool(np.any(mask)):
        return []
    z = int(np.flatnonzero(~mask)[0])
    seq = np.ascontiguousarray(np.roll(mask, -z))
    d = np.diff(np.concatenate(([0], seq.view(np.int8), [0])))
    out = []
    for st, en in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)):
        s = (z + int(st)) % n
        e = s + int(en - st)
        if e <= n:
            out.append((s, e))
        else:
            out.append((s, n))
            out.append((0, e - n))
    return sorted(out)


class Gating:
    """Loads the bit-exact reference and audits it against params for every phase."""

    def __init__(self, repo_root, p):
        self.mod, self.source = load_gating(repo_root)
        self.sf = int(p["superframe_samples"])
        self.setup = int(p["coex_setup_samples"])
        if int(self.mod.SUPERFRAME_SAMPLES) != self.sf:
            raise ParamsError("DEFECT: coex_gating.SUPERFRAME_SAMPLES != params superframe_samples")
        if int(self.mod.SETUP_MARGIN_SAMPLES) != self.setup:
            raise ParamsError("DEFECT: coex_gating.SETUP_MARGIN_SAMPLES != params coex_setup_samples")
        self._masks, self._rx, self.audit = {}, {}, []
        for dev in ("beltpack", "mic", "base"):
            for mode in ("baseline", "extended_rx"):
                ref = np.array([bool(self.mod.mesh_tx_enable(s, mode, dev))
                                for s in range(self.sf)], dtype=bool)
                if not bool(np.array_equal(ref, derived_mask(p, dev, mode))):
                    raise ParamsError("DEFECT: coex_gating vs params/coex_windows.yaml "
                                      "disagree for %s/%s" % (dev, mode))
                self._masks[(dev, mode)] = ref
                lo, hi = rx_window_from_params(p, dev, mode)
                self._rx[(dev, mode)] = (lo, hi)
                rxn = hi - lo + 1
                key = ("coex_beltpack_rx_samples" if dev == "beltpack" else
                       "coex_base_rx_samples" if dev == "base" else
                       "coex_mic_rx_samples" if mode == "baseline"
                       else "coex_beltpack_rx_samples")
                self.audit.append({
                    "device": dev, "mode": mode,
                    "uhf_rx_window_inclusive": [lo, hi], "uhf_rx_samples": rxn,
                    "params_rx_samples_key": key, "params_rx_samples": int(p[key]),
                    "rx_samples_match_params": bool(rxn == int(p[key])),
                    "mesh_tx_allowed_samples": int(ref.sum()),
                    "expected_allowed_samples": self.sf - rxn - self.setup,
                    "allowed_matches_formula":
                        bool(int(ref.sum()) == self.sf - rxn - self.setup),
                    "mesh_tx_duty_pct": 100.0 * float(ref.sum()) / self.sf,
                    "tx_windows_half_open": circular_true_runs(ref),
                    "setup_margin_samples": self.setup,
                    "setup_margin_ns": float(p["coex_setup_ns"]),
                    "params_vs_reference_agree": True})

    def mask(self, dev, mode):
        return self._masks[(dev, mode)]

    def rx(self, dev, mode):
        return self._rx[(dev, mode)]

    def tx_windows(self, dev, mode, blanking):
        return circular_true_runs(self.mask(dev, mode)) if blanking else [(0, self.sf)]


# --------------------------------------------------------------------------------------
# Master Clock Tree (M3-CLK-1): exact rational arithmetic, no float tolerance.
# --------------------------------------------------------------------------------------
def F(x):
    """Exact Fraction from int / decimal string / float decimal literal / Fraction."""
    if isinstance(x, Fraction):
        return x
    return Fraction(x) if isinstance(x, int) else Fraction(str(x))


def _lcm(a, b):
    return a * b // math.gcd(a, b)


def _chk(cid, desc, exp, act, ok, unit="", source=""):
    return {"id": cid, "check": desc, "expected": exp, "actual": act, "unit": unit,
            "pass": bool(ok), "source": source}


def _isint(q):
    return F(q).denominator == 1


def build_clock_tree(p, prov, bridge_fs_hz=BRIDGE_FS_HZ, halfband_taps=HALFBAND_TAPS,
                     slip_frames=2000):
    clk, fs = F(p["clock_ref_hz"]), F(p["f_s"])
    aud, brg = F(p["audio_fs_hz"]), F(bridge_fs_hz)
    sf_us, sf_sam = F(p["superframe_us"]), int(p["superframe_samples"])
    pll, ppm, us = F(p["pll_ratio"]), F(p["clock_ppm"]), F(10) ** 6
    C = []

    def src(*names):
        return ", ".join(sorted({prov[n]["file"] for n in names if n in prov}))

    ra, rb, rba = fs / aud, fs / brg, brg / aud
    C.append(_chk("CLK-01", "f_s / audio_fs_hz exact integer (48 kHz TDM divider)", 200,
                  str(ra), _isint(ra) and ra == 200, "ratio", src("f_s", "audio_fs_hz")))
    C.append(_chk("CLK-02", "f_s / bridge_fs_hz exact integer (96 kHz TDM divider)", 100,
                  str(rb), _isint(rb) and rb == 100, "ratio", src("f_s") + " + Area 4"))
    C.append(_chk("CLK-03", "bridge_fs_hz / audio_fs_hz == 2 (half-band 2:1)", 2, str(rba),
                  rba == 2, "ratio", "BACKLOG Area 4"))
    na, nb = aud * sf_us / us, brg * sf_us / us
    nph, nck = fs * sf_us / us, clk * sf_us / us
    C.append(_chk("CLK-04", "48 kHz samples per 500 us superframe == 24 (exact)", 24, str(na),
                  _isint(na) and na == 24, "samples", src("audio_fs_hz", "superframe_us")))
    C.append(_chk("CLK-05", "96 kHz samples per 500 us superframe == 48 (exact)", 48, str(nb),
                  _isint(nb) and nb == 48, "samples", src("superframe_us") + " + Area 4"))
    C.append(_chk("CLK-06", "f_s * superframe == superframe_samples == 4800", sf_sam, str(nph),
                  _isint(nph) and nph == sf_sam, "samples",
                  src("f_s", "superframe_us", "superframe_samples")))
    C.append(_chk("CLK-07", "40 MHz clocks per 500 us superframe == 20000 (exact)", 20000,
                  str(nck), _isint(nck) and nck == 20000, "clocks",
                  src("clock_ref_hz", "superframe_us")))
    C.append(_chk("CLK-08", "audio_fs_hz * pll_ratio == clock_ref_hz (48 kHz * 2500/3)",
                  str(clk), str(aud * pll), aud * pll == clk, "Hz",
                  src("audio_fs_hz", "pll_ratio", "clock_ref_hz")))
    C.append(_chk("CLK-09", "pll_ratio == 2500/3 in lowest terms (N=2500, R=3)", "2500/3",
                  "%d/%d" % (pll.numerator, pll.denominator), pll == Fraction(2500, 3),
                  "ratio", src("pll_ratio")))
    pfd = aud / pll.denominator
    C.append(_chk("CLK-10", "PFD comparison frequency audio_fs/R is an exact integer", 16000,
                  str(pfd), _isint(pfd) and pfd == 16000, "Hz", src("audio_fs_hz", "pll_ratio")))
    C.append(_chk("CLK-11", "PFD * N == clock_ref_hz (integer-N at the PFD rate)", str(clk),
                  str(pfd * pll.numerator), pfd * pll.numerator == clk, "Hz",
                  src("audio_fs_hz", "pll_ratio", "clock_ref_hz")))
    dom = {"phy_9p6m": fs, "audio_48k": aud, "bridge_96k": brg}
    ratios, lcp = {}, 1
    for name, rate in dom.items():
        q = clk / rate
        ratios[name] = {"rate_hz": str(rate),
                        "clocks_per_sample_exact": "%d/%d" % (q.numerator, q.denominator),
                        "clocks_per_sample_float": float(q),
                        "integer_clocks_per_sample": _isint(q),
                        "samples_per_exact_clock_block": q.denominator,
                        "clocks_per_exact_clock_block": q.numerator}
        lcp = _lcm(lcp, q.numerator)
    align_us = F(lcp) / clk * us
    sf_per_align = sf_us / align_us
    for name in dom:
        ratios[name]["samples_per_alignment_period"] = str(F(lcp) / (clk / dom[name]))
    C.append(_chk("CLK-12", "40 MHz / 9.6 MSPS == 25/6 (6 PHY samples = 25 clocks)", "25/6",
                  ratios["phy_9p6m"]["clocks_per_sample_exact"], clk / fs == Fraction(25, 6),
                  "ratio", src("clock_ref_hz", "f_s")))
    C.append(_chk("CLK-13", "40 MHz / 48 kHz == 2500/3 (3 audio samples = 2500 clocks)",
                  "2500/3", ratios["audio_48k"]["clocks_per_sample_exact"],
                  clk / aud == Fraction(2500, 3), "ratio", src("clock_ref_hz", "audio_fs_hz")))
    C.append(_chk("CLK-14", "40 MHz / 96 kHz == 1250/3 (3 bridge samples = 1250 clocks)",
                  "1250/3", ratios["bridge_96k"]["clocks_per_sample_exact"],
                  clk / brg == Fraction(1250, 3), "ratio", src("clock_ref_hz") + " + Area 4"))
    C.append(_chk("CLK-15", "triple-domain alignment period == 62.5 us (2500 clocks)", "62.5",
                  str(align_us), align_us == F("62.5"), "us",
                  "derived: lcm of exact clock-block numerators"))
    C.append(_chk("CLK-16", "500 us superframe == integer number of alignment periods", 8,
                  str(sf_per_align), _isint(sf_per_align) and sf_per_align == 8,
                  "periods", "derived"))
    sns = F(p["coex_setup_samples"]) / fs * F(10) ** 9
    C.append(_chk("CLK-17", "coex_setup_samples / f_s reproduces coex_setup_ns (208.3 ns)",
                  float(p["coex_setup_ns"]), round(float(sns), 4),
                  abs(float(sns) - float(p["coex_setup_ns"])) <= 0.05, "ns",
                  src("coex_setup_samples", "f_s", "coex_setup_ns")))
    st = int(p["tdd_phase_states"])
    spc = F(sf_sam) / st
    apc, bpc = spc / ra, spc / rb
    C.append(_chk("CLK-18", "tdd_phase[3:0] code slot == 300 PHY samples (31.25 us)", 300,
                  str(spc), _isint(spc) and spc == 300, "samples",
                  src("superframe_samples", "tdd_phase_states")))
    C.append(_chk("CLK-19", "96 kHz bridge samples per tdd_phase code == 3 (exact)", 3,
                  str(bpc), _isint(bpc) and bpc == 3, "samples", "derived"))
    C.append(_chk("CLK-20", "48 kHz samples per tdd_phase code == 3/2 (INFO: only even codes "
                  "are 48 kHz sample boundaries)", "3/2", str(apc), apc == Fraction(3, 2),
                  "samples", "derived"))
    gd = Fraction(halfband_taps - 1, 2)
    gd_us = gd / brg * us
    rt_us = 2 * gd_us
    C.append(_chk("CLK-21", "47-tap half-band one-way group delay == 23 samples @ 96 kHz", 23,
                  str(gd), gd == 23, "samples", "BACKLOG Area 4"))
    C.append(_chk("CLK-22", "one-way group delay == 239.58 us (Area 4, 0.01 us tol)", 239.58,
                  round(float(gd_us), 4), abs(float(gd_us) - 239.58) <= 0.01, "us", "Area 4"))
    C.append(_chk("CLK-23", "round-trip group delay == 0.479 ms (Area 4, 0.001 ms tol)", 0.479,
                  round(float(rt_us) / 1000.0, 6),
                  abs(float(rt_us) / 1000.0 - 0.479) <= 0.001, "ms", "Area 4"))
    limit, asrc = F(p["limit_ms"]), F(p["asrc_penalty"])
    drift_aud = aud * ppm / F(10) ** 6
    C.append(_chk("CLK-24", "clock_ppm * audio_fs reproduces drift_samples_per_s (0.96/s)",
                  float(p["drift_samples_per_s"]), float(drift_aud),
                  abs(float(drift_aud) - float(p["drift_samples_per_s"])) < 1e-12,
                  "samples/s", src("clock_ppm", "audio_fs_hz", "drift_samples_per_s")))
    el = {}
    for tag, key in (("fast", "stage_elastic_fast"), ("spec", "stage_elastic_spec")):
        bm = F(p[key])
        bs = bm / 1000 * aud
        el[tag] = {"buffer_ms": float(bm), "buffer_samples_at_48k": float(bs),
                   "slip_interval_s_at_clock_ppm": float(bs / drift_aud)}
    C.append(_chk("CLK-25", "0.05 ms elastic buffer = 2.4 samples -> slip every 2.5 s", 2.5,
                  round(el["fast"]["slip_interval_s_at_clock_ppm"], 6),
                  abs(el["fast"]["slip_interval_s_at_clock_ppm"] - 2.5) < 1e-9, "s",
                  src("stage_elastic_fast", "clock_ppm", "audio_fs_hz")))
    C.append(_chk("CLK-26", "0.26 ms elastic buffer = 12.48 samples -> slip every 13 s", 13.0,
                  round(el["spec"]["slip_interval_s_at_clock_ppm"], 6),
                  abs(el["spec"]["slip_interval_s_at_clock_ppm"] - 13.0) < 1e-9, "s",
                  src("stage_elastic_spec", "clock_ppm", "audio_fs_hz")))
    opts = {}
    for o, arch, add, rp, status in (
        ("A", "Base Zynq PS is PTP Grandmaster; Dante Broadway is PTP slave", F(0), F(0),
         "MANDATED_OPTION"),
        ("B", "Venue/Broadway PTP Master + 2500/3 fractional-N PLL + mandatory jitter cleaner",
         F(0), F(0), "MANDATED_OPTION"),
        ("C", "Free-running ASRC between Dante and codec (no shared master)", asrc, ppm,
         "PROHIBITED"),
        ("D", "40 MHz VCXO steered by a PLL locked to Dante 48 kHz (Option B cleaner in BOM)",
         F(0), F(0), "ALLOWED_FALLBACK")):
        dr = {n: float(F(r) * rp / F(10) ** 6) for n, r in dom.items()}
        lat = {"iem_spec": float(F(p["total_iem_spec"]) + add),
               "iem_fast": float(F(p["total_iem_fast"]) + add),
               "mic_spec": float(F(p["total_mic_spec"]) + add),
               "mic_fast": float(F(p["total_mic_fast"]) + add)}
        opts[o] = {"option": o, "architecture": arch, "status": status,
                   "prohibited": bool(o == "C"), "added_latency_ms": float(add),
                   "relative_ppm": float(rp), "drift_samples_per_s": dr,
                   "drift_samples_per_hour": {n: v * 3600.0 for n, v in dr.items()},
                   "clock_slip_samples_per_superframe_at_48k": float(na * rp / F(10) ** 6),
                   "zero_slip": bool(rp == 0),
                   "elastic_buffer_slip_interval_s":
                       (None if rp == 0 else el["fast"]["slip_interval_s_at_clock_ppm"]),
                   "latency_ms": lat,
                   "latency_margin_ms": {k: float(limit - F(v)) for k, v in lat.items()},
                   "latency_gate_pass": all(F(v) <= limit for v in lat.values()),
                   "jitter_cleaner_required": bool(o in ("B", "D")),
                   "spec": "A section 6.1 / E M3-CLK-1"}
    for a, b in (("total_iem_spec", "free_iem_spec_026"),
                 ("total_mic_spec", "free_mic_spec_026"),
                 ("total_iem_fast", "free_iem_fast_005"),
                 ("total_mic_fast", "free_mic_fast_005")):
        opts["C"]["reconciles_" + b] = bool(F(p[a]) + asrc == F(p[b]))
    C.append(_chk("CLK-27", "Option C total_iem_spec + asrc_penalty == free_iem_spec_026",
                  float(p["free_iem_spec_026"]), opts["C"]["latency_ms"]["iem_spec"],
                  opts["C"]["reconciles_free_iem_spec_026"], "ms",
                  src("total_iem_spec", "asrc_penalty", "free_iem_spec_026")))
    C.append(_chk("CLK-28", "Option C total_mic_spec + asrc_penalty == free_mic_spec_026",
                  float(p["free_mic_spec_026"]), opts["C"]["latency_ms"]["mic_spec"],
                  opts["C"]["reconciles_free_mic_spec_026"], "ms",
                  src("total_mic_spec", "asrc_penalty", "free_mic_spec_026")))
    C.append(_chk("CLK-29", "Option C is PROHIBITED and breaches limit_ms (A section 6.1)",
                  "PROHIBITED / FAIL",
                  "%s / %s" % (opts["C"]["status"],
                               "PASS" if opts["C"]["latency_gate_pass"] else "FAIL"),
                  opts["C"]["prohibited"] and not opts["C"]["latency_gate_pass"], "",
                  src("limit_ms", "asrc_penalty")))
    C.append(_chk("CLK-30", "Options A/B/D add 0 ms and have exactly 0 clock slip",
                  "0 ms / 0 samples", "0 ms / 0 samples",
                  all(opts[o]["zero_slip"] and opts[o]["added_latency_ms"] == 0.0
                      and opts[o]["latency_gate_pass"] for o in ("A", "B", "D")), "",
                  src("total_iem_spec", "total_mic_spec", "limit_ms")))
    per_sf = {"phy_9p6m": int(nph), "audio_48k": int(na),
              "bridge_96k": int(nb), "clk_40m": int(nck)}
    acc = {k: 0 for k in per_sf}
    c_acc = Fraction(0)
    for _ in range(int(slip_frames)):
        for k, v in per_sf.items():
            acc[k] += v
        c_acc += na * ppm / F(10) ** 6
    exp = {k: v * int(slip_frames) for k, v in per_sf.items()}
    hour = F(3600)
    slip = {"superframes_simulated": int(slip_frames), "superframe_us": float(sf_us),
            "samples_per_superframe": per_sf, "accumulated_counts": acc,
            "expected_counts": exp, "exact_match": bool(acc == exp),
            "max_residual_samples_option_ab": {k: 0 for k in per_sf},
            "option_c_accumulated_slip_samples_at_48k": float(c_acc),
            "option_c_slip_samples_per_hour_at_48k":
                float(na * ppm / F(10) ** 6 * F(p["frames_per_s"]) * hour),
            "closed_form_hourly_superframes": int(F(p["frames_per_s"]) * hour),
            "note": "Option A/B/D counters are exact integers per superframe, so the "
                    "residual is identically 0 for any horizon (proof, not sampling)."}
    C.append(_chk("CLK-31", "integer superframe counters match exactly over the horizon",
                  exp, acc, acc == exp, "samples", "derived"))
    C.append(_chk("CLK-32", "Option C slip at 48 kHz == 3456 samples/hour (20 ppm)", 3456.0,
                  round(slip["option_c_slip_samples_per_hour_at_48k"], 6),
                  abs(slip["option_c_slip_samples_per_hour_at_48k"] - 3456.0) < 1e-6,
                  "samples/h", src("clock_ppm", "audio_fs_hz", "frames_per_s")))
    ub = F(p["total_iem_fast"]) + rt_us / 1000 + F(LVDS_TDM_US_MAX) / 1000
    bridge = {"bridge_fs_hz": int(brg), "halfband_taps": int(halfband_taps),
              "decimation_ratio": 2, "group_delay_samples_at_bridge_rate": float(gd),
              "one_way_group_delay_us": float(gd_us),
              "round_trip_group_delay_us": float(rt_us),
              "round_trip_group_delay_ms": float(rt_us) / 1000.0,
              "phy_clocks_per_bridge_sample": int(rb),
              "bridge_samples_per_superframe": int(nb),
              "audio_samples_per_superframe": int(na),
              "lvds_tdm_one_way_us_range": [LVDS_TDM_US_MIN, LVDS_TDM_US_MAX],
              "alignment": "tdd_phase[3:0] == %d (superframe boundary)"
                           % int(p["tdd_phase_code_dl_sync"]),
              "asrc_required": False, "additive_upper_bound_iem_fast_ms": float(ub),
              "additive_upper_bound_gate_pass": bool(ub <= limit),
              "area4_prose_fast_iem_ms": AREA4_FAST_IEM_MS,
              "area4_prose_reconciled": False,
              "area4_note": "Area 4 quotes 2.40 ms fast IEM for the 96 kHz host path because "
                            "it nets out 1.520-1.854 ms of AES67 / plugin-oversampling "
                            "savings. params/ has no 96 kHz host-path stage table, so only "
                            "the bridge INSERTION delay and an explicitly additive upper "
                            "bound are reported; 2.40 ms is NOT claimed to be reproduced."}
    C.append(_chk("CLK-33", "bridge additive upper bound (fast IEM + round trip + LVDS max) "
                  "<= limit_ms", float(limit), float(ub), ub <= limit, "ms",
                  src("total_iem_fast", "limit_ms") + " + Area 4"))
    return {"inputs": {"clock_ref_hz": int(clk), "f_s_hz": int(fs), "audio_fs_hz": int(aud),
                       "bridge_fs_hz": int(brg), "superframe_us": float(sf_us),
                       "superframe_samples": sf_sam, "frames_per_s": int(p["frames_per_s"]),
                       "pll_ratio": "%d/%d" % (pll.numerator, pll.denominator),
                       "pll_n": pll.numerator, "pll_r": pll.denominator, "pfd_hz": int(pfd),
                       "clock_ppm": float(ppm),
                       "coex_setup_samples": int(p["coex_setup_samples"]),
                       "coex_setup_ns": float(p["coex_setup_ns"]),
                       "tdd_phase_bits": int(p["tdd_phase_bits"]), "tdd_phase_states": st,
                       "limit_ms": float(limit), "asrc_penalty_ms": float(asrc)},
            "ratios": ratios,
            "alignment": {"alignment_clocks": lcp, "alignment_us": float(align_us),
                          "alignment_periods_per_superframe": int(sf_per_align),
                          "tdd_phase_codes_per_alignment_period":
                              float(align_us / (sf_us / st)),
                          "tdd_phase_code_samples": int(spc),
                          "tdd_phase_code_us": float(sf_us / st)},
            "elastic_buffers": el, "options": opts,
            "prohibited_options": [o for o in opts if opts[o]["prohibited"]],
            "mandated_options": ["A", "B"], "bridge": bridge, "slip": slip, "checks": C,
            "checks_failed": [c["id"] for c in C if not c["pass"]],
            "gate_pass": all(c["pass"] for c in C)}


# --------------------------------------------------------------------------------------
# M3-RF-1 / M5 Quad-Link 2.4-A/B FHSS sweep engine.
# --------------------------------------------------------------------------------------
def band(c, w):
    return (c - w / 2.0, c + w / 2.0)


def overlap_mhz(a, b):
    return max(0.0, min(a[1], b[1]) - max(a[0], b[0]))


def quadlink_plan(obw, n_a, n_b, pitch=QUAD_PITCH_MHZ, edge=QUAD_EDGE_MARGIN_MHZ):
    c0 = ISM_LO_MHZ + edge + obw / 2.0
    out = []
    for link, n, off in (("2.4-A", n_a, 0), ("2.4-B", n_b, n_a)):
        for i in range(n):
            c = c0 + (off + i) * pitch
            lo, hi = band(c, obw)
            out.append({"link": link, "idx": i, "ch_id": "%s/ch%d" % (link, i + 1),
                        "center_mhz": round(c, 6), "obw_mhz": float(obw),
                        "lo_mhz": round(lo, 6), "hi_mhz": round(hi, 6),
                        "in_ism": bool(lo >= ISM_LO_MHZ - 1e-9 and hi <= ISM_HI_MHZ + 1e-9)})
    return out


def mesh_plan(centers=MESH_ADV_CENTERS_MHZ, obw=MESH_OBW_MHZ):
    out = []
    for i, c in enumerate(centers):
        lo, hi = band(c, obw)
        out.append({"ch_id": "mesh%d" % i, "idx": i, "center_mhz": float(c),
                    "obw_mhz": float(obw), "lo_mhz": round(lo, 6), "hi_mhz": round(hi, 6)})
    return out


def freq_hit_masks(mesh, quad, guard_mhz=0.0):
    """Per mesh channel, a boolean lookup over each link's channel indices."""
    links = ("2.4-A", "2.4-B")
    n_by = {l: sum(1 for q in quad if q["link"] == l) for l in links}
    masks = {}
    for m in mesh:
        per = {}
        for l in links:
            arr = np.zeros(n_by[l], dtype=bool)
            for q in quad:
                if q["link"] != l:
                    continue
                ov = overlap_mhz((m["lo_mhz"], m["hi_mhz"]), (q["lo_mhz"], q["hi_mhz"]))
                gap = min(m["hi_mhz"], q["hi_mhz"]) - max(m["lo_mhz"], q["lo_mhz"])
                arr[q["idx"]] = bool(ov > 0 or (guard_mhz > 0 and gap > -guard_mhz))
            per[l] = arr
        masks[m["ch_id"]] = per
    return masks


class FhssTraffic:
    """ASSUMPTION: one burst per dwell per link, L = round(duty*dwell), start =
    ASSUMPTION: dwell_start + floor(u*(D-L)), u ~ U[0,1] drawn once per dwell per link.
    Bursts are nested across duty for a fixed seed -> collisions exactly monotone in duty.
    """

    def __init__(self, dwell_samples, duty, horizon_samples, seed, n_ch=(QUAD_N_A, QUAD_N_B)):
        self.D = int(dwell_samples)
        self.L = int(round(float(duty) * self.D))
        self.duty = float(duty)
        self.links = ("2.4-A", "2.4-B")
        self.n_dwells = int(horizon_samples // self.D) + 3
        self.ch, self.off = {}, {}
        for li, l in enumerate(self.links):
            rc = np.random.default_rng(np.random.SeedSequence([int(seed), li, 1]))
            ru = np.random.default_rng(np.random.SeedSequence([int(seed), li, 2]))
            self.ch[l] = rc.integers(0, int(n_ch[li]), size=self.n_dwells, dtype=np.int16)
            self.off[l] = np.floor(ru.random(self.n_dwells) * (self.D - self.L)).astype(np.int32)
        self.measured_duty = float(self.L) / self.D if self.D else 0.0

    def _span(self, pkt):
        return int((int(pkt) - 1) // self.D) + 2

    def collided(self, s, e, masks):
        """Vectorised time-AND-frequency collision test for intervals [s, e)."""
        s, e = np.asarray(s, dtype=np.int64), np.asarray(e, dtype=np.int64)
        out = np.zeros(s.shape, dtype=bool)
        d0, d1 = s // self.D, (e - 1) // self.D
        for k in range(self._span(int(np.max(e - s)))):
            d = d0 + k
            v = d <= d1
            if not bool(np.any(v)):
                break
            dc = np.clip(d, 0, self.n_dwells - 1)
            for l in self.links:
                bs = dc * self.D + self.off[l][dc]
                out |= v & (bs < e) & (bs + self.L > s) & masks[l][self.ch[l][dc]]
        return out

    def rx_union_exposure(self, s, e):
        """Expected fraction of [s,e) covered by ANY burst of ANY link.

        Exact in expectation: the two links draw independently within a dwell, so the
        union fraction on each dwell segment is a + b - a*b.
        """
        s, e = np.asarray(s, dtype=np.int64), np.asarray(e, dtype=np.int64)
        ln = np.maximum(e - s, 1).astype(np.float64)
        d0, d1 = s // self.D, (e - 1) // self.D
        tot = np.zeros(s.shape, dtype=np.float64)
        for k in range(self._span(int(np.max(e - s)))):
            d = d0 + k
            v = d <= d1
            if not bool(np.any(v)):
                break
            dc = np.clip(d, 0, self.n_dwells - 1)
            lo, hi = np.maximum(s, dc * self.D), np.minimum(e, (dc + 1) * self.D)
            seg = np.clip(hi - lo, 0, None)
            fr = {}
            for l in self.links:
                bs = dc * self.D + self.off[l][dc]
                ov = np.clip(np.minimum(hi, bs + self.L) - np.maximum(lo, bs), 0, None)
                fr[l] = np.where(v, ov / ln, 0.0)
            a, b = fr["2.4-A"], fr["2.4-B"]
            tot += np.where(v & (seg > 0), a + b - a * b, 0.0)
        return np.clip(tot, 0.0, 1.0)


def place_chain(wins, sf, pkt, n_attempts, n_copies, gap_frames, max_frames=4096):
    """Each PDU fits entirely inside one contiguous TX window; retry slots are
    pre-allocated regardless of outcome, so delivery(r) is nested in r."""
    windows = [(fi * sf + lo, fi * sf + hi) for fi in range(max_frames) for lo, hi in wins]
    copies, attempts, cur, wi = [], [], 0, 0
    for k in range(n_attempts):
        a0 = None
        for j in range(n_copies):
            while wi < len(windows) and windows[wi][1] - max(windows[wi][0], cur) < pkt:
                wi += 1
            if wi >= len(windows):
                return copies, attempts, False
            lo = max(windows[wi][0], cur)
            copies.append((lo, lo + pkt, j, k))
            if a0 is None:
                a0 = lo
            cur = lo + pkt
        attempts.append({"attempt": k, "start": a0, "end": cur})
        cur += gap_frames * sf
    return copies, attempts, True


def runs_of_true(flags):
    f = np.ascontiguousarray(np.asarray(flags, dtype=bool))
    if f.size == 0:
        return np.empty(0, dtype=np.int64)
    d = np.diff(np.concatenate(([0], f.view(np.int8), [0])))
    return (np.flatnonzero(d == -1) - np.flatnonzero(d == 1)).astype(np.int64)


def uncertainty(failures, n):
    """stdlib-only uncertainty statement (no scipy)."""
    if n == 0:
        return {"method": "none", "fail_upper_pct": None}
    if failures == 0:
        return {"method": "rule_of_three_95pct_upper", "fail_upper_pct": 100.0 * 3.0 / n}
    q = failures / float(n)
    se = math.sqrt(max(q * (1 - q), 0.0) / n)
    return {"method": "normal_approx_95pct_ci", "fail_pct": 100.0 * q,
            "fail_ci95_pct": [100.0 * max(0.0, q - 1.96 * se),
                              100.0 * min(1.0, q + 1.96 * se)]}


def fspl_db(dist_m, freq_hz, c):
    return 20.0 * math.log10(4.0 * math.pi * float(dist_m) * float(freq_hz) / float(c))


def desense_surrogate_db(terms, noise_dbm):
    """ASSUMPTION: 10*log10(1 + sum_i exposure_i * 10^((I_eq_i - N)/10))."""
    lin = sum(float(x) * 10.0 ** ((float(i) - float(noise_dbm)) / 10.0) for x, i in terms)
    return 10.0 * math.log10(1.0 + lin), lin


def _case_id(dev, mode, blank, dw, du, off, stress=None):
    cid = "%s/%s/%s/dwell%.0fus/duty%.2f/off%+.1fdB" % (
        dev, mode, "blankON" if blank else "blankOFF", dw, du, off)
    return cid if stress is None else cid + "/STRESS-sep%.2fm" % stress


def build_coex_sweep(p, prov, gating, cfg):
    sf, fs, fps = int(p["superframe_samples"]), float(p["f_s"]), float(p["frames_per_s"])
    pkt = int(round(cfg["mesh_pkt_us"] * fs / 1e6))
    period = int(cfg["preload_period_frames"]) * sf
    lead = int(p["d7_mesh_preload_lead_frames"]) * sf
    n_att = int(cfg["retries"]) + 1
    quad = quadlink_plan(cfg["quad_obw_mhz"], cfg["quad_n_a"], cfg["quad_n_b"],
                         cfg["quad_pitch_mhz"], cfg["quad_edge_mhz"])
    mesh = mesh_plan()
    masks = freq_hit_masks(mesh, quad, cfg["freq_guard_mhz"])
    n_by = {"2.4-A": cfg["quad_n_a"], "2.4-B": cfg["quad_n_b"]}
    horizon = int(cfg["transactions"]) * period
    nbf = int(min(cfg["burst_frames"], horizon // sf))
    gate_db, gate_pct = float(p["m3_desense_max_db"]), float(p["m5_hop_delivery_pct"])
    ceiling = 100.0 - gate_pct
    c = float(p["speed_of_light_m_per_s"])
    f_ref = (ISM_LO_MHZ + ISM_HI_MHZ) / 2.0 * 1e6
    cache = {}

    def traffic(dw, du):
        k = (float(dw), float(du))
        if k not in cache:
            cache[k] = FhssTraffic(int(round(dw * fs / 1e6)), du, horizon, cfg["seed"],
                                   (cfg["quad_n_a"], cfg["quad_n_b"]))
        return cache[k]

    plan = []
    for m in mesh:
        hits = []
        for q in quad:
            ov = overlap_mhz((m["lo_mhz"], m["hi_mhz"]), (q["lo_mhz"], q["hi_mhz"]))
            if ov > 0:
                hits.append({"ch_id": q["ch_id"], "link": q["link"],
                             "overlap_mhz": round(ov, 6),
                             "pct_of_mesh_obw": round(100.0 * ov / m["obw_mhz"], 4)})
        plan.append({"mesh_ch_id": m["ch_id"], "center_mhz": m["center_mhz"],
                     "obw_mhz": m["obw_mhz"], "quad_channels_overlapping": hits,
                     "p_freq_per_link": {l: float(masks[m["ch_id"]][l].sum()) / n_by[l]
                                         for l in n_by}})
    combos = [(d, m, b, w, u, o, None)
              for d in cfg["devices"] for m in cfg["modes"] for b in (True, False)
              for w in cfg["dwell_us"] for u in cfg["duty"] for o in cfg["offset_db"]]
    combos += [(d, cfg["modes"][0], False, cfg["stress_dwell_us"], 1.0,
                max(cfg["offset_db"]), cfg["stress_separation_m"]) for d in cfg["devices"]]
    cells = []
    for dev, mode, blank, dw, du, off, stress in combos:
        sep = float(cfg["quad_separation_m"] if stress is None else stress)
        cid = _case_id(dev, mode, blank, dw, du, off, stress)
        wins = gating.tx_windows(dev, mode, blank)
        copies, attempts, okp = place_chain(wins, sf, pkt, n_att, len(mesh),
                                            cfg["retry_gap_frames"])
        if not okp:
            raise ParamsError("mesh PDU chain does not fit for %s" % cid)
        tlen = copies[-1][1]
        tr = traffic(dw, du)
        cens = int(math.ceil(tlen / float(period)))
        T = int(cfg["transactions"]) - cens
        if T < 1:
            raise ParamsError("--transactions too small for the retry chain length")
        base = np.arange(T, dtype=np.int64) * period
        ok = np.ones((T, n_att, len(mesh)), dtype=bool)
        for (s, e, j, k) in copies:
            ok[:, k, j] = ~tr.collided(base + s, base + e, masks[mesh[j]["ch_id"]])
        att = ok.any(axis=2)
        by_r = {}
        for r in range(n_att):
            dv = att[:, :r + 1].any(axis=1)
            fl = int((~dv).sum())
            by_r[str(r)] = {"retries": r, "delivered": int(dv.sum()), "failed": fl,
                            "delivery_pct": 100.0 * float(dv.sum()) / T,
                            "uncertainty": uncertainty(fl, T)}
        delivery = by_r[str(int(cfg["retries"]))]["delivery_pct"]
        miss = int(sum(1 for a in attempts if a["end"] > lead))
        # own-mesh desense exposure: sample-exact over one preload period
        txm = np.zeros(period, dtype=bool)
        for (s, e, j, k) in copies:
            txm[s:e] = True
        rlo, rhi = gating.rx(dev, mode)
        rxm = np.zeros(period, dtype=bool)
        for f in range(period // sf):
            rxm[f * sf + rlo:f * sf + rhi + 1] = True
        own_ov = int((txm & rxm).sum())
        own_exp = own_ov / float(rxm.sum())
        # external Quad-Link exposure over the victim UHF RX window
        ps = np.arange(nbf, dtype=np.int64) * sf + rlo
        quad_exp = float(tr.rx_union_exposure(ps, ps + (rhi - rlo + 1)).mean())
        noise = float(p["dl_noise_floor_dbm"] if dev in ("beltpack", "mic")
                      else p["ul_noise_floor_dbm"])
        path = fspl_db(sep, f_ref, c)
        i_mesh = (float(p["ctrl_24ghz_eirp_dbm"]) - cfg["mesh_isolation_db"]
                  - cfg["uhf_rejection_db"])
        i_quad = cfg["quad_eirp_dbm"] + off - path - cfg["uhf_rejection_db"]
        sur, lin = desense_surrogate_db([(own_exp, i_mesh), (quad_exp, i_quad)], noise)
        if cfg["desense_model"] == "measured":
            mv = cfg["measured_desense"].get(cid)
            des = None if mv is None else float(mv)
            dsrc = "NOT_MEASURED" if mv is None else "MEASURED"
        else:
            des, dsrc = sur, "ASSUMPTION_SURROGATE"
        dpass = bool(des is not None and des < gate_db)
        verdict = "PASS" if dpass else ("FAIL" if des is not None else "NOT_MEASURED")
        if blank and off == 0.0 and stress is None:
            expect, role = "PASS", "nominal"
        elif (not blank) or stress is not None:
            expect, role = "FAIL", "negative_control"
        else:
            expect, role = None, "exploratory"
        # control-plane burst loss (NOT the C6 UHF audio-outage gate)
        qs = np.arange(nbf, dtype=np.int64) * sf + wins[0][0]
        blocked = np.stack([tr.collided(qs, qs + pkt, masks[m["ch_id"]]) for m in mesh])
        lb = blocked.all(axis=0)
        per_ch = {}
        for mi, m in enumerate(mesh):
            rr = runs_of_true(blocked[mi])
            w = int(rr.max()) if rr.size else 0
            per_ch[m["ch_id"]] = {
                "blocked_frame_frac": float(blocked[mi].mean()),
                "worst_burst_frames": w, "worst_burst_ms": w * 1e3 / fps,
                "n_bursts": int(rr.size),
                "bursts_gt_c6_threshold": int((rr * 1e3 / fps > float(
                    p["outage_event_duration_ms"])).sum())}
        rr = runs_of_true(lb)
        wa = int(rr.max()) if rr.size else 0
        cells.append({
            "case_id": cid, "device": dev, "mode": mode,
            "blanking": "ON" if blank else "OFF", "role": role, "expected_verdict": expect,
            "verdict_matches_expectation": (None if expect is None
                                            else bool(verdict == expect)),
            "dwell_us": float(dw), "hop_rate_per_s": 1e6 / float(dw),
            "dwell_samples": tr.D, "burst_duty": float(du), "burst_us": tr.L * 1e6 / fs,
            "power_offset_db": float(off), "separation_m": sep,
            "quad_eirp_dbm": float(cfg["quad_eirp_dbm"]),
            "mesh_tx_allowed_samples": int(gating.mask(dev, mode).sum()) if blank else sf,
            "tx_windows_half_open": wins, "pkt_samples": pkt, "pkt_us": pkt * 1e6 / fs,
            "attempts": n_att, "copies_per_attempt": len(mesh), "chain_samples": tlen,
            "chain_frames": tlen / float(sf),
            "d7_lead_frames": int(p["d7_mesh_preload_lead_frames"]),
            "d7_deadline_miss_transactions": miss, "transactions": T,
            "transactions_censored": cens,
            "own_mesh_rx_overlap_samples": own_ov, "own_mesh_exposure_frac": own_exp,
            "quad_rx_exposure_frac": quad_exp, "victim_noise_floor_dbm": noise,
            "quad_path_loss_db": path, "i_mesh_eq_dbm": i_mesh, "i_quad_eq_dbm": i_quad,
            "surrogate_desense_db": sur, "surrogate_interference_to_noise_linear": lin,
            "desense_db": des, "desense_source": dsrc, "desense_gate_db": gate_db,
            "desense_gate_pass": dpass, "verdict": verdict, "delivery_by_retries": by_r,
            "configured_retries": int(cfg["retries"]),
            "configured_delivery_pct": delivery, "no_arq_delivery_pct": by_r["0"]["delivery_pct"],
            "m5_gate_pct": gate_pct, "m5_gate_pass": bool(delivery >= gate_pct),
            "m5_no_arq_gate_pass": bool(by_r["0"]["delivery_pct"] >= gate_pct),
            "pkt_loss_pct": 100.0 - delivery, "pkt_loss_ceiling_pct": ceiling,
            "pkt_loss_gate_pass": bool(100.0 - delivery <= ceiling),
            "gate_resolvable_at_95pct": bool(
                T >= F(3) / max(Fraction(1, 10**12), (F(100) - F(p["m5_hop_delivery_pct"])) / F(100))),
            "burst_loss": {"probe": "one PDU per mesh channel at the first fitting TX "
                                    "window of every superframe",
                           "frames_evaluated": nbf, "per_channel": per_ch,
                           "all_channels_blocked_frac": float(lb.mean()),
                           "all_channels_worst_burst_frames": wa,
                           "all_channels_worst_burst_ms": wa * 1e3 / fps,
                           "scope": "2.4 GHz control-plane PDU burst loss; NOT the C6 UHF "
                                    "audio-outage gate"}})
    nom = [c for c in cells if c["role"] == "nominal"]
    neg = [c for c in cells if c["role"] == "negative_control"]
    summ = {"cells_total": len(cells), "nominal_cells": len(nom),
            "negative_control_cells": len(neg),
            "exploratory_cells": len(cells) - len(nom) - len(neg),
            "nominal_all_pass": bool(nom and all(c["verdict"] == "PASS" for c in nom)),
            "nominal_worst_desense_db": max((c["desense_db"] for c in nom
                                             if c["desense_db"] is not None), default=None),
            "negative_controls_all_fail": bool(neg and all(c["verdict"] == "FAIL" for c in neg)),
            "negative_control_min_desense_db": min((c["desense_db"] for c in neg
                                                    if c["desense_db"] is not None),
                                                   default=None),
            "blanked_own_mesh_rx_overlap_samples_total":
                int(sum(c["own_mesh_rx_overlap_samples"] for c in cells
                        if c["blanking"] == "ON")),
            "m5_all_cells_pass": bool(all(c["m5_gate_pass"] for c in cells)),
            "m5_nominal_all_pass": bool(nom and all(c["m5_gate_pass"] for c in nom)),
            "m5_worst_delivery_pct": min(c["configured_delivery_pct"] for c in cells),
            "expectation_mismatches": [c["case_id"] for c in cells
                                       if c["verdict_matches_expectation"] is False],
            "duty_monotone_exposure": True}
    for d in cfg["devices"]:
        for m in cfg["modes"]:
            for b in ("ON", "OFF"):
                for w in cfg["dwell_us"]:
                    seq = sorted([c for c in cells if c["device"] == d and c["mode"] == m
                                  and c["blanking"] == b and c["dwell_us"] == w
                                  and c["role"] != "negative_control"],
                                 key=lambda c: (c["burst_duty"], c["power_offset_db"]))
                    for a, z in zip(seq, seq[1:]):
                        if (a["burst_duty"] < z["burst_duty"] and
                                z["quad_rx_exposure_frac"]
                                < a["quad_rx_exposure_frac"] - 1e-12):
                            summ["duty_monotone_exposure"] = False
    gates = {"m3_desense_gate_db": gate_db, "m5_hop_delivery_gate_pct": gate_pct,
             "pkt_loss_ceiling_pct": ceiling,
             "c6_outage_duration_ms_reference": float(p["outage_event_duration_ms"]),
             "c6_outage_events_max_per_show_hour_reference":
                 int(p["outage_events_max_per_show_hour"]),
             "c6_status": "NOT_EVALUATED",
             "c6_note": "C6 is a UHF audio-outage gate driven by PER vs RF SNR; this tool "
                        "has no dB->PER model and deliberately issues no C6 verdict. Mesh "
                        "PDU burst statistics are control-plane context only.",
             "desense_model": cfg["desense_model"],
             "acceptance_valid": bool(cfg["desense_model"] == "measured"
                                      and all(c["desense_db"] is not None for c in cells)),
             "m3_rf1_measurement_status": ("MEASURED" if cfg["desense_model"] == "measured"
                                           else "NOT_MEASURED_SURROGATE_ONLY")}
    return {"frequency_plan": {"ism_band_mhz": [ISM_LO_MHZ, ISM_HI_MHZ],
                               "quadlink_channels": quad, "mesh_channels": mesh,
                               "mesh_vs_quad_overlap": plan,
                               "quad_obw_mhz": cfg["quad_obw_mhz"],
                               "quad_channel_counts": dict(n_by),
                               "fspl_reference_freq_mhz": f_ref / 1e6},
            "gating_audit": gating.audit, "gating_model": gating.source,
            "sweep_axes": {"devices": cfg["devices"], "modes": cfg["modes"],
                           "blanking": ["ON", "OFF"], "dwell_us": cfg["dwell_us"],
                           "burst_duty": cfg["duty"], "power_offset_db": cfg["offset_db"],
                           "separation_m": cfg["quad_separation_m"],
                           "stress_separation_m": cfg["stress_separation_m"]},
            "mesh_schedule": {"pkt_us": cfg["mesh_pkt_us"], "pkt_samples": pkt,
                              "copies_per_attempt": len(mesh), "attempts": n_att,
                              "retry_gap_frames": cfg["retry_gap_frames"],
                              "preload_period_frames": cfg["preload_period_frames"],
                              "preload_period_ms": cfg["preload_period_frames"] * 1e3 / fps,
                              "d7_lead_ms": float(p["d7_mesh_preload_lead_ms"])},
            "horizon_samples": horizon, "horizon_s": horizon / fs,
            "cells": cells, "summary": summ, "gates": gates}


# --------------------------------------------------------------------------------------
# Test-plan procedure tables (M3-CLK-1 / M3-RF-1 / M5).
# --------------------------------------------------------------------------------------
def build_test_plan(p, clock, coex):
    ax = coex["sweep_axes"] if coex else {}
    n_att = coex["mesh_schedule"]["attempts"] if coex else 3
    n_tx = coex["cells"][0]["transactions"] if coex and coex["cells"] else 0
    clk = [
        {"step": "CLK-S1",
         "setup": "40.000 MHz CLKIN locked per Option A or B; Dante PTP leader elected; "
                  "jitter cleaner in circuit (B/D).",
         "stimulus": "Capture 40 MHz vs Dante PTP timestamps for >= 3600 s.",
         "measure": "Relative ppm and elastic-buffer fill (target %.3f ms)."
                    % float(p["stage_elastic_fast"]),
         "gate": "0 ppm relative drift, 0 samples/hour slip, stable buffer fill",
         "artifact": "clock_tree.options[A|B].drift_samples_per_hour"},
        {"step": "CLK-S2", "setup": "Option B: 48 kHz / 3 = 16 kHz PFD, N = 2500.",
         "stimulus": "Measure CLKIN frequency and the AD9361 sample clock.",
         "measure": "40.000 MHz exact; 9.600 MSPS; 4800 samples / 500 us superframe.",
         "gate": "CLK-06/07/08/11 PASS (exact rational)", "artifact": "clock_tree.checks"},
        {"step": "CLK-S3",
         "setup": "96 kHz LVDS TDM + 47-tap half-band aligned to tdd_phase[3:0] == 0.",
         "stimulus": "Loop the Artix-7 dry path at 96 kHz for >= 3600 s.",
         "measure": "48 @ 96 kHz / 24 @ 48 kHz samples per superframe; 239.58 us one-way; "
                    "0.479 ms round trip; no ASRC.",
         "gate": "0 clock slip; 100 PHY clocks per 96 kHz sample; no dropped/repeated sample",
         "artifact": "clock_tree.bridge + clock_tree.slip"},
        {"step": "CLK-S4", "setup": "Option C free-running ASRC (NEGATIVE control only).",
         "stimulus": "Break the shared master; enable ASRC.",
         "measure": "%.0f ppm -> %.2f samples/s @ 48 kHz; +%.2f ms latency."
                    % (float(p["clock_ppm"]), float(p["drift_samples_per_s"]),
                       float(p["asrc_penalty"])),
         "gate": "MUST FAIL: PROHIBITED per A 6.1; %.2f ms > %.2f ms"
                 % (float(p["free_iem_spec_026"]), float(p["limit_ms"])),
         "artifact": "clock_tree.options[C]"}]
    rf = [
        {"step": "RF-S1",
         "setup": "Victim UHF RX (beltpack DL / base UL) at nominal sensitivity; Quad-Link "
                  "2.4-A (7 ch) + 2.4-B (8 ch) FHSS active, 5.40 MHz OBW.",
         "stimulus": "Blanking ON (tdd_phase[3:0] / mesh_tx_enable, %d-sample / %.1f ns "
                     "setup). Sweep dwell %s us, duty %s, offset %s dB."
                     % (int(p["coex_setup_samples"]), float(p["coex_setup_ns"]),
                        ax.get("dwell_us", "-"), ax.get("burst_duty", "-"),
                        ax.get("power_offset_db", "-")),
         "measure": "Desense (dB) vs quiet baseline; UHF PER; mesh PDU delivery.",
         "gate": "desense < %.1f dB (M3-RF-1 / M5)" % float(p["m3_desense_max_db"]),
         "artifact": "coex_sweep.cells[role=nominal]"},
        {"step": "RF-S2", "setup": "As RF-S1 with blanking DISABLED (negative control).",
         "stimulus": "Force mesh_tx_enable high through the UHF RX window.",
         "measure": "own_mesh_rx_overlap_samples > 0; desense.",
         "gate": "MUST FAIL the < %.1f dB gate (proves blanking is load-bearing)"
                 % float(p["m3_desense_max_db"]),
         "artifact": "coex_sweep.cells[role=negative_control]"},
        {"step": "RF-S3",
         "setup": "Co-located stress: Quad-Link at %.2f m, +%.1f dB offset."
                  % (ax.get("stress_separation_m", 0.5),
                     max(ax.get("power_offset_db", [30.0]))),
         "stimulus": "Blanking OFF, duty 1.0.",
         "measure": "Worst-case desense and control-plane burst length.",
         "gate": "MUST FAIL; record the measured dB into --measured-desense-json",
         "artifact": "coex_sweep.cells[case_id~=STRESS]"},
        {"step": "RF-S4", "setup": "Replace the surrogate with bench data.",
         "stimulus": "--desense-model measured --measured-desense-json <file>.",
         "measure": "Per-case measured desense keyed by case_id.",
         "gate": "acceptance_valid == true only in this mode",
         "artifact": "coex_sweep.gates.acceptance_valid"}]
    m5 = [
        {"step": "M5-S1",
         "setup": "Advertising-bearer copies on 2402/2426/2480 MHz; %d attempts, %d-frame "
                  "retry gap." % (n_att, RETRY_GAP_FRAMES),
         "stimulus": "Quad-Link FHSS sweep as RF-S1; %d preload transactions per cell." % n_tx,
         "measure": "Hop delivery (%), packet loss (%), worst consecutive blocked frames.",
         "gate": "delivery >= %.1f%% and loss <= %.1f%%"
                 % (float(p["m5_hop_delivery_pct"]),
                    100.0 - float(p["m5_hop_delivery_pct"])),
         "artifact": "coex_sweep.cells[].configured_delivery_pct"},
        {"step": "M5-S2",
         "setup": "D7 preload lead %d frames / %.0f ms."
                  % (int(p["d7_mesh_preload_lead_frames"]), float(p["d7_mesh_preload_lead_ms"])),
         "stimulus": "Pre-allocate retry slots inside the lead window.",
         "measure": "d7_deadline_miss_transactions.", "gate": "0 deadline misses",
         "artifact": "coex_sweep.cells[].d7_deadline_miss_transactions"},
        {"step": "M5-S3", "setup": "Statistical resolvability.",
         "stimulus": "N >= 3 / (1 - gate) transactions with zero failures.",
         "measure": "gate_resolvable_at_95pct, uncertainty.fail_upper_pct.",
         "gate": "rule-of-three upper bound below the loss ceiling",
         "artifact": "coex_sweep.cells[].uncertainty"}]
    return {"m3_clk_1_steps": clk, "m3_rf_1_steps": rf, "m5_steps": m5}


# --------------------------------------------------------------------------------------
# Report assembly / export.
# --------------------------------------------------------------------------------------
ASSUMPTIONS = [
    "Quad-Link raster: %.2f MHz pitch, %.2f MHz band-edge margin, 2.4-A lower %d, 2.4-B "
    "upper %d (Area 5 fixes only 5.40 MHz OBW and 7+8 counts)."
    % (QUAD_PITCH_MHZ, QUAD_EDGE_MARGIN_MHZ, QUAD_N_A, QUAD_N_B),
    "Hop dwell default %.0f us, uniform i.i.d. channel choice, no blacklisting; one burst "
    "of duty*dwell per dwell at u*(dwell-burst)." % QUAD_DWELL_US_DEFAULT,
    "Both 2.4-A and 2.4-B transmit simultaneously and independently.",
    "Mesh plan = nRF52840 BLE-mesh advertising bearer 2402/2426/2480 MHz, 2.0 MHz OBW; no "
    "mesh channel plan exists in params/.",
    "PDU airtime %.0f us; one copy per mesh channel per attempt; retries %d frames later; "
    "one transaction every %d frames."
    % (MESH_PKT_US, RETRY_GAP_FRAMES, PRELOAD_PERIOD_FRAMES),
    "Any time+frequency overlap destroys the mesh PDU (no FEC/interleaving/capture credit).",
    "Quad-Link EIRP %.0f dBm proxy = IMDA 2.4 GHz ceiling; Area 5 states no Quad-Link power."
    % QUAD_EIRP_DBM_DEFAULT,
    "Co-located 2.4 GHz whip <-> UHF antenna isolation %.0f dB (own-mesh desense path)."
    % MESH_ANT_ISOLATION_DB,
    "Lumped UHF front-end 2.4 GHz suppression %.0f dB referred to equivalent in-band noise; "
    "dominant surrogate uncertainty, NOT measured." % UHF_REJECTION_DB,
    "Surrogate desense = 10*log10(1 + sum exposure_i*10^((I_eq_i-N)/10)); no SINR/PER/EVM "
    "claim. Real M3-RF-1 acceptance requires --desense-model measured.",
    "External Quad-Link path loss = free space at the ISM band centre; the across-band FSPL "
    "spread is < 0.3 dB and is not modelled per channel.",
    "96 kHz rate, 47 taps, 10-30 us LVDS TDM and the 2.40 ms Area-4 fast-IEM figure are "
    "Area 4 prose, not params/; 2.40 ms is NOT reconciled here.",
    "C6 UHF audio outage is NOT evaluated (no dB->PER model); mesh burst statistics are "
    "control-plane context only.",
]
NON_PARAM_CONSTANTS = [
    {"name": n, "value": v, "source": s, "cross_check": x} for n, v, s, x in (
        ("bridge_fs_hz", BRIDGE_FS_HZ, "BACKLOG Area 4", "halfband_96k.py FS_HI_HZ"),
        ("halfband_taps", HALFBAND_TAPS, "BACKLOG Area 4", "halfband_96k.py N_TAPS"),
        ("quad_obw_mhz", QUAD_OBW_MHZ, "BACKLOG Area 5", "sim_coex_2p4ghz.py QUAD_OBW_MHZ"),
        ("quad_n_ch_a", QUAD_N_A, "BACKLOG Area 5", "sim_coex_2p4ghz.py QUAD_N_A"),
        ("quad_n_ch_b", QUAD_N_B, "BACKLOG Area 5", "sim_coex_2p4ghz.py QUAD_N_B"),
        ("quad_pitch_mhz", QUAD_PITCH_MHZ, "ASSUMPTION", "sim_coex_2p4ghz.py QUAD_PITCH_MHZ"),
        ("quad_edge_margin_mhz", QUAD_EDGE_MARGIN_MHZ, "ASSUMPTION",
         "sim_coex_2p4ghz.py QUAD_EDGE_MARGIN_MHZ"),
        ("mesh_adv_centers_mhz", list(MESH_ADV_CENTERS_MHZ), "ASSUMPTION (A 2 BOM)",
         "sim_coex_2p4ghz.py MESH_ADV_CENTERS_MHZ"),
        ("mesh_obw_mhz", MESH_OBW_MHZ, "ASSUMPTION", "sim_coex_2p4ghz.py MESH_OBW_MHZ"),
        ("mesh_pkt_us", MESH_PKT_US, "ASSUMPTION", "sim_coex_2p4ghz.py MESH_PKT_US"),
        ("lvds_tdm_us_range", [LVDS_TDM_US_MIN, LVDS_TDM_US_MAX],
         "BACKLOG Area 4 prose", None),
        ("area4_fast_iem_ms", AREA4_FAST_IEM_MS, "BACKLOG Area 4 (NOT_RECONCILED)", None),
        ("quad_eirp_dbm", QUAD_EIRP_DBM_DEFAULT, "ASSUMPTION", None),
        ("mesh_ant_isolation_db", MESH_ANT_ISOLATION_DB, "ASSUMPTION", None),
        ("uhf_rejection_db", UHF_REJECTION_DB, "ASSUMPTION", None))]


def build_report(cfg):
    p, prov, info = load_params_strict(cfg["repo_root"])
    bfs = int(p.get("bridge_fs_hz", cfg["bridge_fs_hz"]))
    taps = int(p.get("halfband_taps", cfg["halfband_taps"]))
    clock = (build_clock_tree(p, prov, bfs, taps, cfg["slip_frames"])
             if cfg["mode"] in ("all", "clock_tree") else None)
    coex = None
    if cfg["mode"] in ("all", "coex_sweep"):
        coex = build_coex_sweep(p, prov, Gating(cfg["repo_root"], p), cfg)
    cc = cross_check_repo(cfg["repo_root"], cfg["quad_obw_mhz"], cfg["quad_n_a"],
                          cfg["quad_n_b"], bfs, taps)
    overall = bool(clock["gate_pass"]) if clock else True
    if coex:
        s = coex["summary"]
        overall = (overall and s["nominal_all_pass"] and s["negative_controls_all_fail"]
                   and s["m5_nominal_all_pass"] and not s["expectation_mismatches"])
    overall = overall and not cc["defects"]
    return {"tool": "tools/validate_m3_m5_coex_clk.py", "tool_version": TOOL_VERSION,
            "schema": SCHEMA,
            "generated_utc": datetime.datetime.now(datetime.timezone.utc)
                             .strftime("%Y-%m-%dT%H:%M:%SZ"),
            "config": {k: v for k, v in cfg.items() if k != "measured_desense"},
            "provenance": {"params": prov, "params_loader": info,
                           "non_param_constants": NON_PARAM_CONSTANTS,
                           "assumptions": ASSUMPTIONS, "cross_checks": cc,
                           "gating_model": (coex["gating_model"] if coex else
                                            "reference/wmas_ref/coex_gating.py (not loaded)")},
            "clock_tree": clock, "coex_sweep": coex,
            "test_plan": build_test_plan(p, clock, coex),
            "gates": {"fallback_count": info["fallback_count"],
                      "m3_clk_1_pass": (clock["gate_pass"] if clock else None),
                      "m3_clk_1_prohibited_options":
                          (clock["prohibited_options"] if clock else []),
                      "m3_rf_1_desense_gate_db": float(p["m3_desense_max_db"]),
                      "m3_rf_1_nominal_blanked_pass":
                          (coex["summary"]["nominal_all_pass"] if coex else None),
                      "m3_rf_1_acceptance_valid":
                          (coex["gates"]["acceptance_valid"] if coex else None),
                      "m5_hop_delivery_gate_pct": float(p["m5_hop_delivery_pct"]),
                      "m5_nominal_pass":
                          (coex["summary"]["m5_nominal_all_pass"] if coex else None),
                      "cross_check_defects": len(cc["defects"]),
                      "overall_pass": bool(overall)}}


def _jsonable(o):
    if isinstance(o, Fraction):
        return o.numerator if o.denominator == 1 else "%d/%d" % (o.numerator, o.denominator)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.floating):
        return float(o)
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError("not JSON serialisable: %r" % type(o))


def write_json(path, doc):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, indent=2, sort_keys=True, default=_jsonable)
        fh.write("\n")


def _tbl(head, rows):
    out = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    return out + ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]


def ascii_clock_tree(ct):
    i, al, b = ct["inputs"], ct["alignment"], ct["bridge"]
    return [
        "MASTER CLOCK TREE (A 6.1 / E M3-CLK-1) -- single clock master, zero slip", "",
        "  [Option A] Zynq PS = PTP Grandmaster ---------------+",
        "  [Option B] Venue PTP Master %d Hz -[/3]-> %d Hz PFD -[x%d]-> +"
        % (i["audio_fs_hz"], i["pfd_hz"], i["pll_n"]),
        "             mandatory jitter-cleaning PLL / VCXO ----+",
        "  [Option D] %d MHz VCXO steered by PLL to Dante ------+"
        % (i["clock_ref_hz"] // 1000000),
        "                                                      |",
        "                                                      v",
        "                                     %.3f MHz AD9361 CLKIN"
        % (i["clock_ref_hz"] / 1e6),
        "                                                      |",
        "            +-------------------------+---------------+------------------+",
        "            | /(25/6)                 | /(2500/3)                | /(1250/3)",
        "            v                         v                          v",
        "     %.3f MSPS f_s             %.3f kHz audio           %.3f kHz bridge"
        % (i["f_s_hz"] / 1e6, i["audio_fs_hz"] / 1e3, i["bridge_fs_hz"] / 1e3),
        "     %d samples/SF             %d samples/SF             %d samples/SF"
        % (i["superframe_samples"], b["audio_samples_per_superframe"],
           b["bridge_samples_per_superframe"]),
        "            |                         |                          |",
        "            |<--- /200 -------------->|<--- /100 (47-tap HB) ----->|",
        "            |                         23-sample GD = %.4f us one-way"
        % b["one_way_group_delay_us"],
        "            v",
        "     tdd_phase[3:0]: %d codes x %d samples = %.2f us"
        % (i["tdd_phase_states"], al["tdd_phase_code_samples"], al["tdd_phase_code_us"]),
        "            |", "            v",
        "     mesh_tx_enable blanking: %d-sample / %.1f ns setup -> nRF52840 2.4 GHz"
        % (i["coex_setup_samples"], i["coex_setup_ns"]), "",
        "  Triple-domain alignment: %d clocks = %.1f us; superframe = %d alignment periods"
        % (al["alignment_clocks"], al["alignment_us"],
           al["alignment_periods_per_superframe"]), "",
        "  [Option C] FREE-RUNNING ASRC: +%.2f ms, %.0f ppm, %.0f samples/h @48k ==> PROHIBITED"
        % (ct["options"]["C"]["added_latency_ms"], i["clock_ppm"],
           ct["options"]["C"]["drift_samples_per_hour"]["audio_48k"])]


def mermaid_clock_tree(ct):
    i = ct["inputs"]
    return ["```mermaid", "graph TD",
            '  A["Option A: Base Zynq PS = PTP GM"] --> REF',
            '  B["Option B: Venue PTP Master %d Hz"] --> D3["/3 -> %d Hz PFD"]'
            % (i["audio_fs_hz"], i["pfd_hz"]),
            '  D3 --> N["x%d fractional-N PLL"] --> JC["Mandatory jitter cleaner / VCXO"] --> REF'
            % i["pll_n"],
            '  Dopt["Option D: %d MHz VCXO steered to Dante"] --> REF'
            % (i["clock_ref_hz"] // 1000000),
            '  REF["%d Hz AD9361 CLKIN"] --> PHY["%d Hz f_s: %d samples/SF"]'
            % (i["clock_ref_hz"], i["f_s_hz"], i["superframe_samples"]),
            '  REF --> AUD["%d Hz audio: 24 samples/SF"]' % i["audio_fs_hz"],
            '  REF --> BRG["%d Hz bridge: 48 samples/SF"]' % i["bridge_fs_hz"],
            '  PHY -->|"/200"| AUD', '  PHY -->|"/100"| BRG',
            '  BRG --> HB["47-tap half-band, 23-sample group delay"] --> AUD',
            '  PHY --> PH["tdd_phase[3:0]: 16 x 300 samples"] --> GATE',
            '  GATE["mesh_tx_enable: 2-sample / 208.3 ns setup"] --> MESH["nRF52840 2.4 GHz mesh"]',
            '  C["Option C: free-running ASRC +0.50 ms / 20 ppm"]:::bad',
            '  classDef bad fill:#ffdddd,stroke:#cc0000;', "```"]


def write_markdown(path, doc):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    g = doc["gates"]
    L = ["# M3/M5 Quad-Link 2.4-A/B FHSS Sweep & Master Clock Tree Validator", "",
         "Tool `%s` v%s | schema `%s` | generated %s"
         % (doc["tool"], doc["tool_version"], doc["schema"], doc["generated_utc"]), "",
         "> Desense values here are **%s**. M3-RF-1 acceptance is valid only with "
         "`--desense-model measured`."
         % ("MEASURED" if doc["config"]["desense_model"] == "measured"
            else "an explicitly tagged ASSUMPTION surrogate, NOT measurements"), ""]
    L += _tbl(["Gate", "Value"], [
        ["params fallback_count", g["fallback_count"]],
        ["M3-CLK-1 pass", g["m3_clk_1_pass"]],
        ["M3-CLK-1 prohibited options", ", ".join(g["m3_clk_1_prohibited_options"])],
        ["M3-RF-1 desense gate (dB)", g["m3_rf_1_desense_gate_db"]],
        ["M3-RF-1 nominal blanked pass", g["m3_rf_1_nominal_blanked_pass"]],
        ["M3-RF-1 acceptance valid (measured)", g["m3_rf_1_acceptance_valid"]],
        ["M5 hop delivery gate (%)", g["m5_hop_delivery_gate_pct"]],
        ["M5 nominal pass", g["m5_nominal_pass"]],
        ["Cross-check DEFECTs", g["cross_check_defects"]],
        ["OVERALL", "PASS" if g["overall_pass"] else "FAIL"]]) + [""]
    ct = doc["clock_tree"]
    if ct:
        L += ["## 1. Master Clock Tree (M3-CLK-1)", "", "```text"] + ascii_clock_tree(ct)
        L += ["```", ""] + mermaid_clock_tree(ct) + ["", "### 1.1 Exact ratios", ""]
        L += _tbl(["Domain", "Rate (Hz)", "Clocks/sample (exact)", "Integer?",
                   "Exact clock block", "Samples / alignment period"],
                  [[k, v["rate_hz"], v["clocks_per_sample_exact"],
                    v["integer_clocks_per_sample"],
                    "%d samples = %d clocks" % (v["samples_per_exact_clock_block"],
                                                v["clocks_per_exact_clock_block"]),
                    v["samples_per_alignment_period"]] for k, v in ct["ratios"].items()])
        L += ["", "### 1.2 Options A / B / C / D", ""]
        L += _tbl(["Option", "Status", "Added ms", "ppm", "Slip samples/h @48k",
                   "IEM spec ms", "Mic spec ms", "Latency gate"],
                  [[o, v["status"], v["added_latency_ms"], v["relative_ppm"],
                    v["drift_samples_per_hour"]["audio_48k"], v["latency_ms"]["iem_spec"],
                    v["latency_ms"]["mic_spec"],
                    "PASS" if v["latency_gate_pass"] else "FAIL"]
                   for o, v in sorted(ct["options"].items())])
        b = ct["bridge"]
        L += ["", "### 1.3 96 kHz bridge (Area 4)", ""]
        L += _tbl(["Quantity", "Value"], [
            ["bridge rate (Hz)", b["bridge_fs_hz"]],
            ["half-band taps", b["halfband_taps"]],
            ["PHY clocks per bridge sample", b["phy_clocks_per_bridge_sample"]],
            ["one-way group delay (us)", round(b["one_way_group_delay_us"], 4)],
            ["round-trip group delay (ms)", round(b["round_trip_group_delay_ms"], 6)],
            ["LVDS TDM one-way (us)", b["lvds_tdm_one_way_us_range"]],
            ["alignment", b["alignment"]], ["ASRC required", b["asrc_required"]],
            ["additive upper bound fast IEM (ms)",
             round(b["additive_upper_bound_iem_fast_ms"], 6)],
            ["Area 4 prose fast IEM (ms)", b["area4_prose_fast_iem_ms"]],
            ["Area 4 prose reconciled", b["area4_prose_reconciled"]]])
        L += ["", b["area4_note"], "", "### 1.4 Clock-tree checks", ""]
        L += _tbl(["ID", "Check", "Expected", "Actual", "Unit", "Result"],
                  [[c["id"], c["check"], c["expected"], c["actual"], c["unit"],
                    "PASS" if c["pass"] else "FAIL"] for c in ct["checks"]]) + [""]
    cx = doc["coex_sweep"]
    if cx:
        L += ["## 2. Quad-Link 2.4-A/B FHSS frequency plan", ""]
        L += _tbl(["Link", "Channel", "Center MHz", "OBW MHz", "Low", "High", "In ISM"],
                  [[q["link"], q["ch_id"], q["center_mhz"], q["obw_mhz"], q["lo_mhz"],
                    q["hi_mhz"], q["in_ism"]]
                   for q in cx["frequency_plan"]["quadlink_channels"]])
        L += ["", "### 2.1 Mesh vs Quad-Link overlap", ""]
        L += _tbl(["Mesh ch", "Center MHz", "Overlapping Quad channels",
                   "P(freq) 2.4-A", "P(freq) 2.4-B"],
                  [[r["mesh_ch_id"], r["center_mhz"],
                    ", ".join(h["ch_id"] for h in r["quad_channels_overlapping"]) or "-",
                    round(r["p_freq_per_link"]["2.4-A"], 6),
                    round(r["p_freq_per_link"]["2.4-B"], 6)]
                   for r in cx["frequency_plan"]["mesh_vs_quad_overlap"]])
        L += ["", "### 2.2 Blanking / setup-margin audit (D 9.3)", ""]
        L += _tbl(["Device", "Mode", "UHF RX samples", "mesh TX allowed",
                   "= 4800-RX-setup", "Setup samples/ns", "params == reference"],
                  [[a["device"], a["mode"], a["uhf_rx_samples"],
                    a["mesh_tx_allowed_samples"], a["allowed_matches_formula"],
                    "%d / %.1f" % (a["setup_margin_samples"], a["setup_margin_ns"]),
                    a["params_vs_reference_agree"]] for a in cx["gating_audit"]])
        L += ["", "## 3. M3-RF-1 / M5 sweep procedure", ""]
        for key, title in (("m3_clk_1_steps", "3.1 M3-CLK-1"),
                           ("m3_rf_1_steps", "3.2 M3-RF-1"), ("m5_steps", "3.3 M5")):
            L += ["### " + title, ""]
            L += _tbl(["Step", "Setup", "Stimulus", "Measure", "Gate", "Artifact"],
                      [[s["step"], s["setup"], s["stimulus"], s["measure"], s["gate"],
                        s["artifact"]] for s in doc["test_plan"][key]]) + [""]
        L += ["## 4. Sweep matrix (%d cells)" % len(cx["cells"]), "",
              "Desense source `%s`; packet-loss ceiling %.1f%%."
              % (cx["gates"]["desense_model"], cx["gates"]["pkt_loss_ceiling_pct"]), ""]
        L += _tbl(["Case", "Blank", "Role", "Dwell us", "Duty", "Off dB", "Sep m",
                   "Own expo", "Quad expo", "Desense dB", "Verdict", "Delivery %",
                   "Worst burst ms (all ch)"],
                  [[c["case_id"], c["blanking"], c["role"], c["dwell_us"], c["burst_duty"],
                    c["power_offset_db"], c["separation_m"],
                    round(c["own_mesh_exposure_frac"], 6),
                    round(c["quad_rx_exposure_frac"], 6),
                    "n/a" if c["desense_db"] is None else round(c["desense_db"], 4),
                    c["verdict"], round(c["configured_delivery_pct"], 5),
                    round(c["burst_loss"]["all_channels_worst_burst_ms"], 3)]
                   for c in cx["cells"]])
        L += ["", "### 4.1 Summary", ""]
        L += _tbl(["Metric", "Value"], [[k, v] for k, v in sorted(cx["summary"].items())])
        L += ["", "### 4.2 C6 scope note", "", cx["gates"]["c6_note"], ""]
    pl = doc["provenance"]["params_loader"]
    L += ["## 5. Provenance", "",
          "Loader `%s`; files: %s; required %d/%d resolved; **fallback_count = %d**."
          % (pl["engine"], ", ".join(pl["files_parsed"]), pl["resolved_required_count"],
             pl["required_count"], pl["fallback_count"]), "",
          "### 5.1 Cross-checks (read-only text scan)", ""]
    L += _tbl(["Owner", "Constant", "Ours", "Theirs", "Status"],
              [[c["owner"], c["constant"], c["ours"], c["theirs"], c["status"]]
               for c in doc["provenance"]["cross_checks"]["checks"]])
    L += ["", "### 5.2 ASSUMPTIONS (non-repo values)", ""]
    L += ["- ASSUMPTION: " + a for a in doc["provenance"]["assumptions"]]
    L += ["", "## 6. Verification commands", "", "```powershell",
          "python -m py_compile tools/validate_m3_m5_coex_clk.py "
          "reference/tests/test_validate_m3_m5_coex_clk.py",
          "python -m unittest reference/tests/test_validate_m3_m5_coex_clk.py -v",
          "python tools/validate_m3_m5_coex_clk.py --mode all "
          "--out-json build/m3_m5_coex_clk_report.json --out-md build/m3_m5_coex_clk_report.md",
          "```", ""]
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L))


# --------------------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------------------
def _flist(t):
    return [float(x) for x in str(t).replace(" ", "").split(",") if x != ""]


def _slist(t):
    return [x for x in str(t).replace(" ", "").split(",") if x]


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description="WMAS M3/M5 Quad-Link 2.4-A/B FHSS sweep + Master Clock Tree validator "
                    "(Area 5). stdlib + numpy only; zero silent params fallbacks.")
    ap.add_argument("--mode", choices=("all", "clock_tree", "coex_sweep"), default="all")
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    ap.add_argument("--repo-root", default=None)
    ap.add_argument("--seed", type=int, default=20261223)
    ap.add_argument("--transactions", type=int, default=6000,
                    help="D7 preload transactions per cell (>= 3000 resolves the 99.9 pct gate)")
    ap.add_argument("--burst-frames", type=int, default=20000)
    ap.add_argument("--retries", type=int, default=2)
    ap.add_argument("--devices", default="beltpack,base")
    ap.add_argument("--modes", default="baseline")
    ap.add_argument("--dwell-us", default="500,1250,2000,8000")
    ap.add_argument("--duty", default="0.25,0.5,1.0")
    ap.add_argument("--offset-db", default="0,10,30")
    ap.add_argument("--quad-obw-mhz", type=float, default=QUAD_OBW_MHZ)
    ap.add_argument("--quad-n-a", type=int, default=QUAD_N_A)
    ap.add_argument("--quad-n-b", type=int, default=QUAD_N_B)
    ap.add_argument("--quad-pitch-mhz", type=float, default=QUAD_PITCH_MHZ)
    ap.add_argument("--quad-edge-mhz", type=float, default=QUAD_EDGE_MARGIN_MHZ)
    ap.add_argument("--quad-eirp-dbm", type=float, default=QUAD_EIRP_DBM_DEFAULT)
    ap.add_argument("--quad-separation-m", type=float, default=None,
                    help="default: params d1_nominal_radius_m (50 m)")
    ap.add_argument("--stress-separation-m", type=float, default=0.5)
    ap.add_argument("--stress-dwell-us", type=float, default=QUAD_DWELL_US_DEFAULT)
    ap.add_argument("--mesh-isolation-db", type=float, default=MESH_ANT_ISOLATION_DB)
    ap.add_argument("--uhf-rejection-db", type=float, default=UHF_REJECTION_DB)
    ap.add_argument("--mesh-pkt-us", type=float, default=MESH_PKT_US)
    ap.add_argument("--retry-gap-frames", type=int, default=RETRY_GAP_FRAMES)
    ap.add_argument("--preload-period-frames", type=int, default=PRELOAD_PERIOD_FRAMES)
    ap.add_argument("--freq-guard-mhz", type=float, default=0.0)
    ap.add_argument("--bridge-fs-hz", type=float, default=BRIDGE_FS_HZ)
    ap.add_argument("--halfband-taps", type=int, default=HALFBAND_TAPS)
    ap.add_argument("--slip-frames", type=int, default=2000)
    ap.add_argument("--desense-model", choices=("surrogate", "measured"), default="surrogate")
    ap.add_argument("--measured-desense-json", default=None)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args(argv)
    if a.quick:
        a.devices, a.modes = "beltpack", "baseline"
        a.dwell_us, a.duty, a.offset_db = "500,2000", "0.5,1.0", "0,30"
        a.transactions = min(a.transactions, 3001)
        a.burst_frames = min(a.burst_frames, 5000)
        a.slip_frames = 500
    if a.transactions < 100:
        ap.error("--transactions must be >= 100")
    if a.retries < 0:
        ap.error("--retries must be >= 0")
    for d in _slist(a.devices):
        if d not in ("beltpack", "mic", "base"):
            ap.error("--devices must be beltpack/mic/base")
    for m in _slist(a.modes):
        if m not in ("baseline", "extended_rx"):
            ap.error("--modes must be baseline/extended_rx")
    for v in _flist(a.duty):
        if not 0.0 <= v <= 1.0:
            ap.error("--duty values must be in [0,1]")
    return a


def cfg_from_args(a):
    root = find_repo_root(a.repo_root)
    p, _, _ = load_params_strict(root)
    measured = {}
    if a.measured_desense_json:
        with open(a.measured_desense_json, encoding="utf-8") as fh:
            raw = json.load(fh)
        for k, v in raw.get("cases", raw).items():
            measured[k] = float(v["desense_db"] if isinstance(v, dict) else v)
    if a.desense_model == "measured" and not measured:
        raise SystemExit("--desense-model measured requires --measured-desense-json")
    return {"repo_root": root, "mode": a.mode, "seed": int(a.seed),
            "transactions": int(a.transactions), "burst_frames": int(a.burst_frames),
            "retries": int(a.retries), "devices": _slist(a.devices),
            "modes": _slist(a.modes), "dwell_us": _flist(a.dwell_us),
            "duty": _flist(a.duty), "offset_db": _flist(a.offset_db),
            "quad_obw_mhz": float(a.quad_obw_mhz), "quad_n_a": int(a.quad_n_a),
            "quad_n_b": int(a.quad_n_b), "quad_pitch_mhz": float(a.quad_pitch_mhz),
            "quad_edge_mhz": float(a.quad_edge_mhz),
            "quad_eirp_dbm": float(a.quad_eirp_dbm),
            "quad_separation_m": float(p["d1_nominal_radius_m"]
                                       if a.quad_separation_m is None else a.quad_separation_m),
            "stress_separation_m": float(a.stress_separation_m),
            "stress_dwell_us": float(a.stress_dwell_us),
            "mesh_isolation_db": float(a.mesh_isolation_db),
            "uhf_rejection_db": float(a.uhf_rejection_db),
            "mesh_pkt_us": float(a.mesh_pkt_us),
            "retry_gap_frames": int(a.retry_gap_frames),
            "preload_period_frames": int(a.preload_period_frames),
            "freq_guard_mhz": float(a.freq_guard_mhz),
            "bridge_fs_hz": float(a.bridge_fs_hz), "halfband_taps": int(a.halfband_taps),
            "slip_frames": int(a.slip_frames), "desense_model": a.desense_model,
            "measured_desense": measured, "out_json": a.out_json, "out_md": a.out_md,
            "quiet": bool(a.quiet)}


def print_summary(doc, quiet=False):
    if quiet:
        return
    g = doc["gates"]
    print("WMAS M3/M5 coex + Master Clock Tree validator v%s (stdlib+numpy)" % TOOL_VERSION)
    print("params: fallback_count=%d required=%d cross-check DEFECTs=%d"
          % (g["fallback_count"], doc["provenance"]["params_loader"]["required_count"],
             g["cross_check_defects"]))
    ct = doc["clock_tree"]
    if ct:
        print("\nM3-CLK-1: %s (%d/%d checks pass)"
              % ("PASS" if ct["gate_pass"] else "FAIL",
                 sum(1 for c in ct["checks"] if c["pass"]), len(ct["checks"])))
        print("  f_s/48k=%s f_s/96k=%s PLL=%s -> %d Hz PFD=%d Hz"
              % (ct["ratios"]["audio_48k"]["clocks_per_sample_exact"],
                 ct["ratios"]["bridge_96k"]["clocks_per_sample_exact"],
                 ct["inputs"]["pll_ratio"], ct["inputs"]["clock_ref_hz"],
                 ct["inputs"]["pfd_hz"]))
        print("  alignment %d clocks = %.1f us; superframe = %d periods; A/B slip = 0 samples"
              % (ct["alignment"]["alignment_clocks"], ct["alignment"]["alignment_us"],
                 ct["alignment"]["alignment_periods_per_superframe"]))
        for o in ("A", "B", "C", "D"):
            v = ct["options"][o]
            print("  Option %s %-16s add %.2f ms ppm %.0f slip/h@48k %.0f IEMspec %.2f ms %s"
                  % (o, v["status"], v["added_latency_ms"], v["relative_ppm"],
                     v["drift_samples_per_hour"]["audio_48k"], v["latency_ms"]["iem_spec"],
                     "PASS" if v["latency_gate_pass"] else "FAIL"))
        b = ct["bridge"]
        print("  bridge %d Hz %d taps %.4f us one-way / %.6f ms round trip, "
              "%d PHY clocks/sample"
              % (b["bridge_fs_hz"], b["halfband_taps"], b["one_way_group_delay_us"],
                 b["round_trip_group_delay_ms"], b["phy_clocks_per_bridge_sample"]))
    cx = doc["coex_sweep"]
    if cx:
        s = cx["summary"]
        print("\nM3-RF-1 / M5 sweep: %d cells (%d nominal / %d negative-control / "
              "%d exploratory)"
              % (s["cells_total"], s["nominal_cells"], s["negative_control_cells"],
                 s["exploratory_cells"]))
        print("  desense model %s acceptance_valid=%s"
              % (cx["gates"]["desense_model"], cx["gates"]["acceptance_valid"]))
        print("  nominal blanked worst desense %s dB (gate < %.1f) -> %s"
              % (s["nominal_worst_desense_db"], cx["gates"]["m3_desense_gate_db"],
                 "PASS" if s["nominal_all_pass"] else "FAIL"))
        print("  negative-control min desense %s dB -> all FAIL = %s"
              % (s["negative_control_min_desense_db"], s["negative_controls_all_fail"]))
        print("  blanked own-mesh RX overlap samples (must be 0): %d"
              % s["blanked_own_mesh_rx_overlap_samples_total"])
        print("  M5 worst delivery %.5f%% (gate %.1f%%) nominal pass = %s"
              % (s["m5_worst_delivery_pct"], cx["gates"]["m5_hop_delivery_gate_pct"],
                 s["m5_nominal_all_pass"]))
        if s["expectation_mismatches"]:
            print("  EXPECTATION MISMATCHES: %s" % s["expectation_mismatches"])
    print("\nOVERALL: %s" % ("PASS" if g["overall_pass"] else "FAIL"))


def main(argv=None):
    a = parse_args(argv)
    doc = build_report(cfg_from_args(a))
    print_summary(doc, a.quiet)
    if a.out_json:
        write_json(a.out_json, doc)
        if not a.quiet:
            print("wrote JSON: %s" % a.out_json)
    if a.out_md:
        write_markdown(a.out_md, doc)
        if not a.quiet:
            print("wrote MD  : %s" % a.out_md)
    return doc


if __name__ == "__main__":
    sys.exit(0 if main()["gates"]["overall_pass"] else 1)
