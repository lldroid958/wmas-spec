#!/usr/bin/env python3
"""Cross-project `spec.lock` generator/verifier + UL/DL latency reconciliation + RK-7 venue checker.

Backlog driver : eco/BACKLOG.adoc "Area 5: Cross-Project Coexistence & System-Wide Integration"
                 (pinned cross-project `spec.lock` GAP, UL radio latency / TDD frame-alignment
                 boundary GAP, RK-7 lower-band UHF 4th-harmonic venue-planning GAP) and
                 eco/BACKLOG.adoc GAP-5 (OPEN, deferred post-M2) == reconciliation check LAT-16.

What this tool IS
-----------------
Pure stdlib (no PyYAML, no numpy, no scipy).  It pins the numeric contract shared by the four
sister projects -- `wmas-spec`, `Quad-Link` (Hybrid RF Video, 2.4-A/B FHSS), `mixer-control`
(scene plane) and `diy-aes67-mixer` (Artix-7 / 96 kHz host bridge) -- and emits:

  1. spec.lock JSON : RF/UHF band + power, tdd_phase[3:0] + coexistence blanking, the
     40.000 MHz / 48 kHz / 96 kHz clock-master contract, DL *and* UL latency, control-plane
     separation, the 2.4 GHz venue plan, and the canonical params_sha256 (byte-identical
     recipe to tools/export_json.py).
  2. a UL/DL latency reconciliation sheet : reproduces LAT-01..LAT-15, surfaces the LAT-16
     (-0.028 ms) anomaly, tabulates DL/UL airtime and the TDD frame-alignment wait, and prints
     the GAP-5 sensitivity projection side-by-side with the frozen baseline.
  3. an RK-7 4th-harmonic venue check : exact 4*[f_lo,f_hi] overlap against the 2.4 GHz ISM band,
     the Quad-Link 2.4-A/B FHSS raster and the WMAS nRF52840+nRF21540 mesh, with per-channel
     exclusion recommendations.

What this tool IS NOT
---------------------
It never edits spec/, params/, rtl/, freeze/, reference/vectors/, tools/export_json.py or
params/latency_budget.yaml.  GAP-5 stays OPEN: 0.120 ms is a PROJECTION, never written back.
It produces no desense / PER / SINR / dB claims: RK-7 output is frequency geometry only, and
M3-RF-1 measurement remains required.

Layer discipline (AGENTS.md): prose wins on intent, params win on values, the reference model
wins on bit-exact behavior.  Every value comes from params/*.yaml with ZERO fallbacks: a parse
problem raises instead of substituting a default.  Anything the repo does not state is tagged
`# ASSUMPTION:` inline and echoed into the JSON `assumptions` list.

Usage
-----
  python tools/gen_spec_lock.py --mode all --out-lock build/spec.lock.json \
      --out-csv build/latency_rk7.csv --out-json build/cross_project_report.json
  python tools/gen_spec_lock.py --verify-lock build/spec.lock.json
  python tools/gen_spec_lock.py --mode latency --out-csv build/latency.csv
  python tools/gen_spec_lock.py --mode rk7 --uhf-ch-start-mhz 650 --out-json build/rk7.json
"""
from __future__ import annotations

import argparse
import csv
import glob
import hashlib
import importlib.util
import json
import math
import os
import re
import sys
from fractions import Fraction

TOOL_VERSION = "1.0"
LOCK_SCHEMA = "wmas-spec-lock/1"
REPORT_SCHEMA = "wmas-cross-project-report/1"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SKIP_FILES = {"reconciliation.yaml"}          # same skip set as tools/params.py

PROJECTS = ("wmas-spec", "Quad-Link", "mixer-control", "diy-aes67-mixer")

PROJECT_ROLES = {
    "wmas-spec": "owner of params/ and spec/; sole source of the pinned numbers",
    "Quad-Link": "Hybrid RF Video; 2.4-A/B FHSS victim/aggressor (5.40 MHz OBW, 7+8 channels)",
    "mixer-control": "human/scene plane (SCENE_RECALL, scene_epoch, PARAM_DELTA); strictly isolated",
    "diy-aes67-mixer": "Artix-7 / 96 kHz host bridge; must lock to the same 40.000 MHz domain",
}

# --------------------------------------------------------------------------------------
# Non-params constants.  Repo prose facts are cited; everything else is an ASSUMPTION.
# --------------------------------------------------------------------------------------
# ASSUMPTION: 2.4 GHz ISM allocation edges (public band plan, not stored in params/).
# ASSUMPTION: consistent with eco/BACKLOG.adoc Area 5 / RK-7, which states that the 4th harmonic
# ASSUMPTION: of 614-620.875 MHz lands at 2456-2483.5 MHz (same 2483.5 MHz upper edge).
ISM_LO_MHZ = 2400.0
ISM_HI_MHZ = 2483.5

QUAD_OBW_MHZ = 5.40      # eco/BACKLOG.adoc Area 5: "5.40 MHz OBW"
QUAD_N_A = 7             # eco/BACKLOG.adoc Area 5: "7+8 ch FHSS"
QUAD_N_B = 8
# ASSUMPTION: Quad-Link channel raster.  Area 5 fixes only OBW (5.40 MHz) and counts (7+8).
# ASSUMPTION: uniform 5.5 MHz pitch (0.10 MHz inter-channel guard), 0.55 MHz band-edge margin,
# ASSUMPTION: 2.4-A owns the lower 7 channels, 2.4-B the upper 8.  Identical to the raster in
# ASSUMPTION: tools/sim_coex_2p4ghz.py on main so the two tools cannot disagree.
QUAD_PITCH_MHZ = 5.5
QUAD_EDGE_MARGIN_MHZ = 0.55

# ASSUMPTION: WMAS 2.4 GHz mesh = nRF52840 + nRF21540 (A §2 BOM) BLE-mesh advertising bearer,
# ASSUMPTION: adv channels 37/38/39 = 2402/2426/2480 MHz at a conservative 2.0 MHz OBW.
# ASSUMPTION: no mesh channel plan exists in params/.  Same defaults as tools/sim_coex_2p4ghz.py.
MESH_CENTERS_MHZ = (2402.0, 2426.0, 2480.0)
MESH_OBW_MHZ = 2.0

# ASSUMPTION: IEEE 802.11 2.4 GHz 20 MHz raster, public venue-planning reference only.
WIFI_OBW_MHZ = 20.0

# ASSUMPTION: upper edge of the venue UHF sweep requested by the Area 5 tasking (470-694 MHz).
# ASSUMPTION: params/ stores uhf_high_mhz = 698.00 (IMDA 27d) and Area 6 quotes "614-694 MHz";
# ASSUMPTION: both are reported, neither is silently changed.
UHF_SCAN_HI_MHZ = 694.0

HARMONIC_ORDER = 4       # spec/sections/a-system.adoc §12 RK-7

# ASSUMPTION: GAP-5 proposed resolution (eco/BACKLOG.adoc GAP-5, post-M2 / M3-LAT-2):
# ASSUMPTION: conservative upper bound of the 0.01-0.12 ms Dante TX packetization range in A §6.0.
# ASSUMPTION: PROJECTION ONLY - params/latency_budget.yaml is never modified.
GAP5_STAGE_OUT_MIC_SPEC_MS = 0.120
GAP5_SWEEP_LO_MS = 0.010   # A §6.0 note: Mic Dante TX packetization ~0.01-0.12 ms
GAP5_SWEEP_HI_MS = 0.120

# ASSUMPTION: external cross-project budget figure quoted by Area 5 (1.0-1.5 ms).  Area 5 leaves
# ASSUMPTION: OPEN whether the TDD frame-alignment wait sits inside it; both accountings are shown.
EXTERNAL_BUDGET_MIN_MS = 1.0
EXTERNAL_BUDGET_MAX_MS = 1.5

# eco/BACKLOG.adoc Area 4 (prose, post-M2): synchronous 96 kHz host bridge.  Not in params/.
HOST_FS_HZ = 96000
HOST_HALFBRAND_TAPS = 47

ASSUMPTIONS = [
    "2.4 GHz ISM edges %.1f-%.1f MHz are the public band allocation (not in params/); consistent "
    "with the RK-7 2456-2483.5 MHz statement in eco/BACKLOG.adoc Area 5." % (ISM_LO_MHZ, ISM_HI_MHZ),
    "Quad-Link raster: uniform %.2f MHz pitch, %.2f MHz band-edge margin, 2.4-A = lower %d channels, "
    "2.4-B = upper %d.  Area 5 fixes only %.2f MHz OBW and the %d+%d counts; override with "
    "--quad-centers-a/--quad-centers-b/--quad-pitch-mhz."
    % (QUAD_PITCH_MHZ, QUAD_EDGE_MARGIN_MHZ, QUAD_N_A, QUAD_N_B, QUAD_OBW_MHZ, QUAD_N_A, QUAD_N_B),
    "WMAS mesh plan = nRF52840 BLE-mesh advertising bearer 2402/2426/2480 MHz at %.1f MHz OBW; "
    "no mesh channel plan exists in params/." % MESH_OBW_MHZ,
    "IEEE 802.11 2.4 GHz %.0f MHz raster is a public venue-planning reference only." % WIFI_OBW_MHZ,
    "Venue UHF sweep upper edge %.1f MHz (tasking); params uhf_high_mhz = 698.00 MHz is reported "
    "separately and is not modified." % UHF_SCAN_HI_MHZ,
    "GAP-5 projection stage_out_mic_spec = %.3f ms (upper bound of the A §6.0 0.01-0.12 ms Dante TX "
    "packetization range).  Projection only: params/latency_budget.yaml is NOT edited."
    % GAP5_STAGE_OUT_MIC_SPEC_MS,
    "External cross-project budget %.1f-%.1f ms (Area 5) is treated as ADDITIVE to the WMAS "
    "capsule-to-Dante / Dante-to-ear figures in the scenario table; Area 5 leaves this accounting "
    "boundary OPEN." % (EXTERNAL_BUDGET_MIN_MS, EXTERNAL_BUDGET_MAX_MS),
    "Free-running host wait is modelled as U[0, superframe] with worst case = one superframe; the "
    "additive 'ASRC + alignment' row is a worst-case modelling assumption, not a repo claim.",
    "96 kHz host bridge constants (47-tap half-band, 96 kHz host rate) are quoted from "
    "eco/BACKLOG.adoc Area 4 prose; they are not params/ values and are not part of the M2 freeze.",
    "RK-7 output is frequency geometry only: no desense, PER, SINR or any dB quantity is computed.",
]

# --------------------------------------------------------------------------------------
# Minimal YAML reader: a PyYAML-compatible subset for the repo dialect (stdlib only).
#
# Plain scalars resolve with the SAME implicit rules as PyYAML (yaml.resolver): bool
# yes/no/true/false/on/off, YAML 1.1 ints (0b / 0oct / 0x / decimal / sexagesimal), floats with a
# MANDATORY signed exponent (so "1e-9" stays a string, exactly as PyYAML does), null (~ / null /
# empty), everything else str.  Quoted scalars are always str.  Structures: block mappings, block
# sequences (incl. compact "- key: value" mappings), flow mappings/sequences (multi-line
# tolerated) and |/> block scalars.
#
# There is NO fallback table: an unsupported construct raises YamlSubsetError instead of being
# silently skipped, and a line-consumption audit proves nothing was dropped.
# --------------------------------------------------------------------------------------
class YamlSubsetError(ValueError):
    pass


_BOOL_TRUE = {"yes", "Yes", "YES", "true", "True", "TRUE", "on", "On", "ON"}
_BOOL_FALSE = {"no", "No", "NO", "false", "False", "FALSE", "off", "Off", "OFF"}
_NULL = {"~", "null", "Null", "NULL", ""}
_INT_RE = re.compile(r"^(?:[-+]?0b[0-1_]+|[-+]?0[0-7_]+|[-+]?(?:0|[1-9][0-9_]*)"
                     r"|[-+]?0x[0-9a-fA-F_]+|[-+]?[1-9][0-9_]*(?::[0-5]?[0-9])+)$")
_FLOAT_RE = re.compile(r"^(?:[-+]?(?:[0-9][0-9_]*)\.[0-9_]*(?:[eE][-+][0-9]+)?"
                       r"|\.[0-9_]+(?:[eE][-+][0-9]+)?"
                       r"|[-+]?[0-9][0-9_]*(?::[0-5]?[0-9])+\.[0-9_]*"
                       r"|[-+]?\.(?:inf|Inf|INF)|\.(?:nan|NaN|NAN))$")
_KEY_RE = re.compile(r"^(\"(?:[^\"\\]|\\.)*\"|'[^']*'|[^:#]+?)\s*:(?:\s+(.*))?$")
_ESCAPES = {"0": "\0", "a": "\a", "b": "\b", "t": "\t", "\t": "\t", "n": "\n", "v": "\v",
            "f": "\f", "r": "\r", "e": "\x1b", " ": " ", '"': '"', "/": "/", "\\": "\\",
            "N": "\x85", "_": "\xa0", "L": "\u2028", "P": "\u2029"}


def _strip_comment(line):
    """Drop a trailing YAML comment ('#' at line start or after whitespace, outside quotes)."""
    out, quote, i = [], None, 0
    while i < len(line):
        ch = line[i]
        if quote:
            out.append(ch)
            if quote == '"' and ch == "\\" and i + 1 < len(line):
                out.append(line[i + 1])
                i += 2
                continue
            if ch == quote:
                if quote == "'" and i + 1 < len(line) and line[i + 1] == "'":
                    out.append("'")
                    i += 2
                    continue
                quote = None
            i += 1
            continue
        if ch in "\"'":
            quote = ch
            out.append(ch)
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        else:
            out.append(ch)
        i += 1
    return "".join(out).rstrip()


def _unescape_double(tok):
    body, out, i = tok[1:-1], [], 0
    while i < len(body):
        ch = body[i]
        if ch != "\\":
            out.append(ch)
            i += 1
            continue
        i += 1
        if i >= len(body):
            raise YamlSubsetError("dangling escape in %r" % tok)
        esc = body[i]
        if esc in ("x", "u", "U"):
            n = {"x": 2, "u": 4, "U": 8}[esc]
            out.append(chr(int(body[i + 1:i + 1 + n], 16)))
            i += 1 + n
        elif esc in _ESCAPES:
            out.append(_ESCAPES[esc])
            i += 1
        else:
            raise YamlSubsetError("unsupported escape \\%s in %r" % (esc, tok))
    return "".join(out)


def _resolve_plain(tok):
    """PyYAML-compatible implicit scalar resolution (bool / int / float / null / str)."""
    if tok in _NULL:
        return None
    if tok in _BOOL_TRUE:
        return True
    if tok in _BOOL_FALSE:
        return False
    if _INT_RE.match(tok):
        v = tok.replace("_", "")
        sign = -1 if v.startswith("-") else 1
        if v[0] in "+-":
            v = v[1:]
        if v.startswith("0b"):
            return sign * int(v[2:], 2)
        if v.startswith("0x"):
            return sign * int(v[2:], 16)
        if ":" in v:
            total = 0
            for part in v.split(":"):
                total = total * 60 + int(part)
            return sign * total
        if v.startswith("0") and len(v) > 1:
            return sign * int(v, 8)
        return sign * int(v, 10)
    if _FLOAT_RE.match(tok):
        v = tok.replace("_", "").lower()
        sign = -1 if v.startswith("-") else 1
        if v[0] in "+-":
            v = v[1:]
        if v == ".inf":
            return sign * math.inf
        if v == ".nan":
            return math.nan
        if ":" in v:
            total = 0.0
            for part in v.split(":"):
                total = total * 60.0 + float(part)
            return sign * total
        return sign * float(v)
    return tok


def _split_top_level(text):
    out, buf, depth, quote, i = [], [], 0, None, 0
    while i < len(text):
        ch = text[i]
        if quote:
            buf.append(ch)
            if quote == '"' and ch == "\\" and i + 1 < len(text):
                buf.append(text[i + 1])
                i += 2
                continue
            if ch == quote:
                if quote == "'" and i + 1 < len(text) and text[i + 1] == "'":
                    buf.append("'")
                    i += 2
                    continue
                quote = None
            i += 1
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
        i += 1
    if "".join(buf).strip():
        out.append("".join(buf).strip())
    return out


def _scalar(tok):
    tok = tok.strip()
    if tok.startswith("[") and tok.endswith("]"):
        return [_scalar(t) for t in _split_top_level(tok[1:-1])]
    if tok.startswith("{") and tok.endswith("}"):
        out = {}
        for field in _split_top_level(tok[1:-1]):
            if not field:
                continue
            if ":" not in field:
                raise YamlSubsetError("flow mapping field without ':' in %r" % field)
            k, v = field.split(":", 1)
            out[_scalar(k)] = _scalar(v)
        return out
    if len(tok) >= 2 and tok[0] == tok[-1] and tok[0] in "\"'":
        return _unescape_double(tok) if tok[0] == '"' else tok[1:-1].replace("''", "'")
    return _resolve_plain(tok)


class _YamlSubset:
    """Indentation-driven parser for the repo's YAML dialect (see module comment)."""

    def __init__(self, text):
        self.raw = text.splitlines()
        self.lines = []
        for raw in self.raw:
            lead = raw[:len(raw) - len(raw.lstrip())]
            if "\t" in lead:
                raise YamlSubsetError("tab indentation is not valid YAML: %r" % raw)
            body = _strip_comment(raw)
            self.lines.append((len(body) - len(body.lstrip()), body.strip()))
        self.n = len(self.lines)
        self.consumed = set()

    def _skip(self, i):
        while i < self.n and not self.lines[i][1]:
            self.consumed.add(i)
            i += 1
        return i

    def parse(self):
        i = self._skip(0)
        if i >= self.n:
            return {}
        val, i = self._node(i, self.lines[i][0])
        i = self._skip(i)
        if i != self.n:
            raise YamlSubsetError("unparsed content at line %d: %r" % (i + 1, self.raw[i]))
        missing = [k + 1 for k in range(self.n) if self.lines[k][1] and k not in self.consumed]
        if missing:
            raise YamlSubsetError("lines silently dropped (no fallback allowed): %r" % missing[:10])
        return val

    def _node(self, i, indent):
        ind, body = self.lines[i]
        if body.startswith("- ") or body == "-":
            return self._seq(i, ind)
        if _KEY_RE.match(body):
            return self._map(i, ind)
        self.consumed.add(i)
        return _scalar(body), i + 1

    def _map(self, i, indent):
        out = {}
        while True:
            i = self._skip(i)
            if i >= self.n:
                break
            ind, body = self.lines[i]
            if ind < indent or body.startswith("- "):
                break
            if ind > indent:
                raise YamlSubsetError("unexpected indent at line %d: %r" % (i + 1, self.raw[i]))
            m = _KEY_RE.match(body)
            if not m:
                raise YamlSubsetError("expected 'key:' at line %d: %r" % (i + 1, self.raw[i]))
            key, rest = _scalar(m.group(1)), (m.group(2) or "").strip()
            self.consumed.add(i)
            if rest in (">", "|", ">-", "|-", ">+", "|+"):
                out[key], i = self._block_scalar(i + 1, indent, rest)
            elif rest == "":
                j = self._skip(i + 1)
                if j < self.n and self.lines[j][0] > indent:
                    out[key], i = self._node(j, self.lines[j][0])
                else:
                    out[key], i = None, i + 1
            else:
                rest, i = self._join_flow(i, rest)
                out[key] = _scalar(rest)
        return out, i

    def _seq(self, i, indent):
        out = []
        while True:
            i = self._skip(i)
            if i >= self.n:
                break
            ind, body = self.lines[i]
            if ind != indent or not (body.startswith("- ") or body == "-"):
                break
            self.consumed.add(i)
            rest = body[1:].lstrip()
            if rest == "":
                j = self._skip(i + 1)
                if j < self.n and self.lines[j][0] > indent:
                    val, i = self._node(j, self.lines[j][0])
                else:
                    val, i = None, i + 1
            elif not rest.startswith(("{", "[")) and _KEY_RE.match(rest):
                col = ind + (len(body) - len(rest))
                self.lines[i] = (col, rest)      # compact "- key: value" block mapping
                val, i = self._map(i, col)
            else:
                rest, i = self._join_flow(i, rest)
                val = _scalar(rest)
            out.append(val)
        return out, i

    def _join_flow(self, i, rest):
        """Tolerate a flow collection spanning several lines."""
        if not rest.startswith(("{", "[")):
            return rest, i + 1
        while True:
            depth, quote = 0, None
            for ch in rest:
                if quote:
                    if ch == quote:
                        quote = None
                elif ch in "\"'":
                    quote = ch
                elif ch in "[{":
                    depth += 1
                elif ch in "]}":
                    depth -= 1
            if depth <= 0:
                return rest, i + 1
            i += 1
            if i >= self.n:
                raise YamlSubsetError("unterminated flow collection")
            self.consumed.add(i)
            rest += " " + self.lines[i][1]

    def _block_scalar(self, i, indent, style):
        body, block_indent = [], None
        while i < self.n:
            raw = self.raw[i]
            if raw.strip():
                ind = len(raw) - len(raw.lstrip())
                if ind <= indent:
                    break
                if block_indent is None:
                    block_indent = ind
                body.append(raw[block_indent:])
            else:
                body.append("")
            self.consumed.add(i)
            i += 1
        while body and body[-1] == "":
            body.pop()
        if style[0] == "|":
            text = "\n".join(body)
        else:
            text, prev_blank = "", False
            for k, ln in enumerate(body):
                if ln == "":
                    text += "\n"
                    prev_blank = True
                elif k == 0:
                    text += ln
                elif prev_blank:
                    text += ln
                    prev_blank = False
                else:
                    text += " " + ln
        chomp = style[1:]
        return (text if chomp == "-" else text + "\n"), i


def parse_yaml(text):
    return _YamlSubset(text).parse()


# --------------------------------------------------------------------------------------
# Strict params loader (mirrors tools/params.py semantics; zero fallbacks).
# --------------------------------------------------------------------------------------
def _coerce(entry):
    v = entry["value"]
    if isinstance(v, str) and "/" in v and entry.get("unit") == "ratio":
        n, d = v.split("/")
        return Fraction(int(n), int(d))
    return v


def load_params(root=ROOT):
    """Return (params, loader_info).  params equals tools/params.py:load_params() output."""
    out, files = {}, []
    paths = sorted(glob.glob(os.path.join(root, "params", "*.yaml")))
    if not paths:
        raise SystemExit("no params/*.yaml under %r - pass --repo-root" % root)
    for path in paths:
        fn = os.path.basename(path)
        if fn in SKIP_FILES:
            continue
        with open(path, encoding="utf-8") as fh:
            doc = parse_yaml(fh.read()) or {}
        if not isinstance(doc, dict):
            raise SystemExit("%s: top level must be a mapping" % fn)
        for name, entry in doc.items():
            if not isinstance(entry, dict) or "value" not in entry:
                raise SystemExit("%s: '%s' must be a mapping with a 'value' key" % (fn, name))
            if name in out:
                raise SystemExit("duplicate parameter '%s' in %s and %s"
                                 % (name, fn, out[name]["file"]))
            out[name] = {**entry, "value": _coerce(entry), "file": fn}
        files.append(fn)
    info = {
        "engine": "stdlib YAML subset (PyYAML-compatible implicit resolution)",
        "files": files,
        "skipped_files": sorted(SKIP_FILES),
        "params_loaded": len(out),
        "fallback_count": 0,          # no default-value table exists in this tool
        "unparsed_files": 0,
        "pyyaml_available": importlib.util.find_spec("yaml") is not None,
    }
    return out, info


def plain(v):
    """Identical to tools/export_json.py:plain()."""
    if isinstance(v, Fraction):
        return {"num": v.numerator, "den": v.denominator}
    return v


def canonical_params(params):
    """Identical dict shape to tools/export_json.py:main() before hashing."""
    return {k: {**{a: plain(b) for a, b in p.items() if a != "file"}, "file": p["file"]}
            for k, p in params.items()}


def params_sha256(params):
    """Canonical params hash - byte-identical recipe to tools/export_json.py."""
    return hashlib.sha256(json.dumps(canonical_params(params), sort_keys=True).encode()).hexdigest()


def cross_check_pyyaml(root, params, info):
    """Optional agreement audit against the repo authority tools/params.py (needs PyYAML)."""
    res = {"performed": False, "reason": "PyYAML not installed", "agree": None}
    if importlib.util.find_spec("yaml") is None:
        info["cross_check"] = res
        return
    path = os.path.join(root, "tools", "params.py")
    if not os.path.isfile(path):
        res["reason"] = "tools/params.py not found"
        info["cross_check"] = res
        return
    spec = importlib.util.spec_from_file_location("_wmas_params_authority", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ref = mod.load_params(root)
    ref_hash = hashlib.sha256(json.dumps(canonical_params(ref), sort_keys=True).encode()).hexdigest()
    mine = params_sha256(params)
    diffs = [k for k in sorted(set(ref) | set(params)) if ref.get(k) != params.get(k)]
    res = {"performed": True, "engine": "tools/params.py + PyYAML",
           "agree": (not diffs and ref_hash == mine), "params_sha256": ref_hash,
           "differing_params": diffs[:50]}
    info["cross_check"] = res
    if not res["agree"]:
        raise SystemExit("DEFECT: stdlib parser disagrees with tools/params.py (params=%r, "
                         "hash %s vs %s); refusing to ship a lockfile.  Use --no-cross-check "
                         "only to debug." % (diffs[:10], mine[:12], ref_hash[:12]))


def load_reconciliation(root):
    path = os.path.join(root, "params", "reconciliation.yaml")
    if not os.path.isfile(path):
        raise SystemExit("params/reconciliation.yaml not found under %r" % root)
    with open(path, encoding="utf-8") as fh:
        doc = parse_yaml(fh.read())
    checks = doc.get("checks")
    if not isinstance(checks, list):
        raise SystemExit("reconciliation.yaml: 'checks' must be a list")
    return checks


# --------------------------------------------------------------------------------------
# Reconciliation evaluation - same semantics as tools/derive_check.py.
# --------------------------------------------------------------------------------------
SAFE = {"sum": sum, "abs": abs, "min": min, "max": max, "floor": math.floor,
        "ceil": math.ceil, "log10": math.log10, "log2": math.log2, "round": round}


def eval_checks(checks, params, prefixes=None):
    ns = {k: v["value"] for k, v in params.items()}
    rows = []
    for c in checks:
        cid = str(c.get("id", ""))
        if prefixes and not any(cid.startswith(p) for p in prefixes):
            continue
        expr = c["expr"]
        try:
            got = eval(expr, {"__builtins__": {}}, {**SAFE, **ns})  # trusted repo-local input
        except Exception as exc:                                    # noqa: BLE001
            rows.append({"id": cid, "expr": expr, "expect": c.get("expect"), "got": None,
                         "tol": float(c.get("tol", 0) or 0), "ref": c.get("ref"),
                         "status": "ERROR", "note": str(exc), "known_issue": False})
            continue
        exp, tol = c["expect"], float(c.get("tol", 0))
        ok = (got is exp or got == exp) if isinstance(exp, bool) else abs(float(got) - float(exp)) <= tol
        ref, note = c.get("ref"), ""
        if ok and isinstance(ref, str) and ref in ns and not isinstance(exp, bool):
            ok = abs(float(ns[ref]) - float(exp)) <= max(tol, 1e-12)
            if not ok:
                note = "stored %s = %s" % (ref, ns[ref])
        status = "ok" if ok else ("WARN" if c.get("known_issue") else "FAIL")
        if c.get("known_issue"):
            note = (note + " known issue: " + " ".join(str(c["known_issue"]).split())).strip()
        rows.append({"id": cid, "expr": expr, "expect": plain(exp), "tol": tol,
                     "got": plain(got), "ref": ref, "status": status, "note": note,
                     "known_issue": bool(c.get("known_issue"))})
    return rows


def _r(x, nd=9):
    """Round derived floats so lock/report JSON is clean and byte-stable."""
    if isinstance(x, Fraction):
        return plain(x)
    if isinstance(x, bool) or not isinstance(x, float):
        return x
    return round(x, nd)


def _v(params, name):
    if name not in params:
        raise SystemExit("required parameter '%s' missing from params/ (no fallback allowed)" % name)
    return params[name]["value"]


def _pin_file(params, filename):
    return {n: plain(p["value"]) for n, p in sorted(params.items()) if p["file"] == filename}


# --------------------------------------------------------------------------------------
# Latency reconciliation (A §6.0 / §6.1 / §6.2, GAP-5 / LAT-16).
# --------------------------------------------------------------------------------------
LATENCY_CHECK_PREFIXES = ("LAT-", "PHY-0", "COEX-", "CLK-01", "CLK-02")

STAGE_ROWS = [
    ("Dante / ADC in", "stage_dante_in_spec", "stage_dante_in_fast"),
    ("Framing + L=48 CMFB", "stage_framing_spec", "stage_framing_fast"),
    ("Block-complete -> decoded", "stage_decode_spec", "stage_decode_fast"),
    ("Elastic buffer", "stage_elastic_spec", "stage_elastic_fast"),
    ("DAC / Dante TX out (IEM)", "stage_out_iem_spec", "stage_out_iem_fast"),
]


def build_latency(params, checks, gap5_ms=GAP5_STAGE_OUT_MIC_SPEC_MS):
    p = lambda n: _v(params, n)
    sym_us = float(p("sym_period_us"))
    fs = float(p("f_s"))
    n_dl_data, n_dl_sync = int(p("n_sym_dl_data")), int(p("n_sym_dl_sync"))
    n_ul_data, n_ul_sync = int(p("n_sym_ul_data")), int(p("n_sym_ul_sync"))

    dl_data_us = n_dl_data * sym_us
    dl_total_us = (n_dl_sync + n_dl_data) * sym_us
    ul_data_us = n_ul_data * sym_us
    ul_total_us = (n_ul_sync + n_ul_data) * sym_us
    guard_us = float(p("guard_us"))
    frame_sum_us = dl_total_us + ul_total_us + 2.0 * guard_us

    airtime = {
        "sym_period_us": _r(sym_us),
        "dl_data_airtime_us": _r(dl_data_us),
        "dl_total_airtime_us": _r(dl_total_us),
        "ul_data_airtime_us": _r(ul_data_us),
        "ul_total_airtime_us": _r(ul_total_us),
        "dl_data_airtime_ms": _r(dl_data_us / 1000.0),
        "dl_total_airtime_ms": _r(dl_total_us / 1000.0),
        "ul_data_airtime_ms": _r(ul_data_us / 1000.0),
        "ul_total_airtime_ms": _r(ul_total_us / 1000.0),
        "guard_us": _r(guard_us),
        "guard_total_us": _r(2.0 * guard_us),
        "frame_sum_us": _r(frame_sum_us),
        "superframe_us": _r(float(p("superframe_us"))),
        "dl_slot_us_param": _r(float(p("dl_slot_us"))),
        "ul_slot_us_param": _r(float(p("ul_slot_us"))),
        "dl_airtime_ms_param": _r(float(p("dl_airtime_ms"))),
        "dl_sync_samples": int(p("dl_sync_end_sample")) - int(p("dl_sync_start_sample")) + 1,
        "dl_data_samples": int(p("dl_data_end_sample")) - int(p("dl_data_start_sample")) + 1,
        "ul_sync_samples": int(p("ul_sync_end_sample")) - int(p("ul_sync_start_sample")) + 1,
        "ul_data_samples": int(p("ul_data_end_sample")) - int(p("ul_data_start_sample")) + 1,
        "dl_slot_matches_param": abs(dl_total_us - float(p("dl_slot_us"))) < 1e-9,
        "ul_slot_matches_param": abs(ul_total_us - float(p("ul_slot_us"))) < 1e-9,
        "dl_airtime_matches_param": abs(dl_data_us / 1000.0 - float(p("dl_airtime_ms"))) < 1e-9,
        "frame_sum_matches_superframe": abs(frame_sum_us - float(p("superframe_us"))) < 1e-9,
        "note": "A §6.0: dl_airtime_ms is INSIDE stage_decode_*; never add airtime to the column sum.",
    }

    iem_spec_sum = (p("stage_dante_in_spec") + p("stage_framing_spec") + p("stage_decode_spec")
                    + p("stage_elastic_spec") + p("stage_out_iem_spec"))
    iem_fast_sum = (p("stage_dante_in_fast") + p("stage_framing_fast") + p("stage_decode_fast")
                    + p("stage_elastic_fast") + p("stage_out_iem_fast"))
    mic_fast_sum = iem_fast_sum - p("stage_out_iem_fast") + p("stage_out_mic_fast")
    front_end_spec = p("total_iem_spec") - p("stage_out_iem_spec")
    implied_out_mic_spec = p("total_mic_spec") - front_end_spec
    mic_fast_026 = p("total_mic_fast") - p("stage_elastic_fast") + p("stage_elastic_spec")

    totals = {
        "limit_ms": _r(float(p("limit_ms"))),
        "total_iem_spec": _r(float(p("total_iem_spec"))),
        "total_iem_fast": _r(float(p("total_iem_fast"))),
        "total_mic_spec": _r(float(p("total_mic_spec"))),
        "total_mic_fast": _r(float(p("total_mic_fast"))),
        "iem_spec_stage_sum": _r(iem_spec_sum),
        "iem_fast_stage_sum": _r(iem_fast_sum),
        "mic_fast_stage_sum": _r(mic_fast_sum),
        "iem_spec_margin_ms": _r(p("limit_ms") - p("total_iem_spec")),
        "iem_fast_margin_ms": _r(p("limit_ms") - p("total_iem_fast")),
        "mic_spec_margin_ms": _r(p("limit_ms") - p("total_mic_spec")),
        "mic_fast_margin_ms": _r(p("limit_ms") - p("total_mic_fast")),
        "shared_front_end_spec_ms": _r(front_end_spec),
        "mic_fast_phase_026_ms": _r(mic_fast_026),
        "mic_fast_free_026_ms": _r(mic_fast_026 + p("asrc_penalty")),
        "mic_fast_026_note": "A §6.0 prose row (2.22 / 2.72 ms); derived, not stored in params/.",
    }

    sf_ms = float(p("superframe_us")) / 1000.0
    alignment = {
        "phase_locked_wait_ms": 0.0,
        "free_running_wait_min_ms": 0.0,
        "free_running_wait_max_ms": _r(sf_ms),
        "superframe_us": _r(float(p("superframe_us"))),
        "superframe_samples": int(p("superframe_samples")),
        "asrc_penalty_ms": _r(float(p("asrc_penalty"))),
        "external_budget_min_ms": EXTERNAL_BUDGET_MIN_MS,
        "external_budget_max_ms": EXTERNAL_BUDGET_MAX_MS,
        "boundary_status": "OPEN (eco/BACKLOG.adoc Area 5): the table does not state whether the "
                           "0-0.50 ms TDD alignment wait sits inside the external 1.0-1.5 ms "
                           "cross-project budget.",
        "double_count_warning": "asrc_penalty (A §6.1 Option C, 0.50 ms) is numerically identical "
                                "to the worst-case alignment wait (superframe 500 us) but is a "
                                "different mechanism; the repo free_* column already contains "
                                "0.50 ms - do not add both without an explicit decision.",
        "microfade_is_not_external_budget": "params microfade_min_ms/microfade_max_ms (A §7 "
                                            "Regime 2 hop micro-fade) are NOT the Area 5 external "
                                            "cross-project budget figure.",
    }

    proj_total = front_end_spec + gap5_ms
    proj_free = proj_total + p("asrc_penalty")
    sweep = []
    k = 0
    while True:
        x = round(GAP5_SWEEP_LO_MS + k * 0.010, 6)
        if x > GAP5_SWEEP_HI_MS + 1e-9:
            break
        sweep.append({"stage_out_mic_spec_ms": x,
                      "total_mic_spec_ms": _r(front_end_spec + x),
                      "free_mic_spec_026_ms": _r(front_end_spec + x + p("asrc_penalty")),
                      "margin_vs_limit_ms": _r(p("limit_ms") - (front_end_spec + x))})
        k += 1

    gap5 = {
        "status": "OPEN - deferred post-M2 (GAP-5 / LAT-16 known_issue); params/ NOT modified",
        "lat16_expr": "total_mic_spec - (total_iem_spec - stage_out_iem_spec) >= 0",
        "lat16_implied_stage_out_mic_spec_ms": _r(implied_out_mic_spec),
        "lat16_root_cause": "A §6.0 copied the fast-column output delta (-0.150 ms) into the spec "
                            "column: 0.122 - 0.150 = -0.028 ms (eco/BACKLOG.adoc GAP-5).",
        "lat16_cross_check_ms": _r(p("stage_out_iem_spec")
                                   - (p("stage_out_iem_fast") - p("stage_out_mic_fast"))),
        "assumed_stage_out_mic_spec_ms": _r(float(gap5_ms)),
        "assumption": "# ASSUMPTION: upper bound of the 0.01-0.12 ms Dante TX packetization range "
                      "(A §6.0 note, GAP-5 proposed resolution / M3-LAT-2).",
        "total_mic_spec_projection_ms": _r(proj_total),
        "free_mic_spec_026_projection_ms": _r(proj_free),
        "delta_vs_baseline_ms": _r(proj_total - p("total_mic_spec")),
        "margin_vs_limit_ms": _r(p("limit_ms") - proj_total),
        "free_running_margin_ms": _r(p("limit_ms") - proj_free),
        "free_running_pass": bool(proj_free <= p("limit_ms")),
        "lat15_lockstep_required_ms": _r(proj_free),
        "lat15_current_ms": _r(float(p("free_mic_spec_026"))),
        "sweep": sweep,
    }

    scenarios = [
        {"id": "phase_locked_option_ab", "alignment_wait_ms": 0.0, "asrc_ms": 0.0,
         "iem_spec_ms": _r(p("total_iem_spec")), "mic_spec_ms": _r(p("total_mic_spec")),
         "source": "A §6.0 / §6.1 Option A/B/D (repo)"},
        {"id": "free_running_host_no_asrc", "alignment_wait_ms": _r(sf_ms), "asrc_ms": 0.0,
         "iem_spec_ms": _r(p("total_iem_spec") + sf_ms), "mic_spec_ms": _r(p("total_mic_spec") + sf_ms),
         "source": "# ASSUMPTION: worst-case one-superframe wait, no ASRC"},
        {"id": "option_c_asrc_prohibited", "alignment_wait_ms": 0.0,
         "asrc_ms": _r(float(p("asrc_penalty"))),
         "iem_spec_ms": _r(float(p("free_iem_spec_026"))),
         "mic_spec_ms": _r(float(p("free_mic_spec_026"))),
         "source": "A §6.1 Option C (PROHIBITED) == params free_*_026"},
        {"id": "asrc_plus_alignment_worst", "alignment_wait_ms": _r(sf_ms),
         "asrc_ms": _r(float(p("asrc_penalty"))),
         "iem_spec_ms": _r(p("total_iem_spec") + sf_ms + p("asrc_penalty")),
         "mic_spec_ms": _r(p("total_mic_spec") + sf_ms + p("asrc_penalty")),
         "source": "# ASSUMPTION: additive worst case, NOT a repo claim"},
        {"id": "mic_spec_plus_external_min", "alignment_wait_ms": 0.0, "asrc_ms": 0.0,
         "mic_spec_ms": _r(p("total_mic_spec") + EXTERNAL_BUDGET_MIN_MS),
         "iem_spec_ms": _r(p("total_iem_spec") + EXTERNAL_BUDGET_MIN_MS),
         "source": "# ASSUMPTION: external 1.0 ms additive (Area 5 boundary OPEN)"},
        {"id": "mic_spec_plus_external_max", "alignment_wait_ms": 0.0, "asrc_ms": 0.0,
         "mic_spec_ms": _r(p("total_mic_spec") + EXTERNAL_BUDGET_MAX_MS),
         "iem_spec_ms": _r(p("total_iem_spec") + EXTERNAL_BUDGET_MAX_MS),
         "source": "# ASSUMPTION: external 1.5 ms additive (Area 5 boundary OPEN)"},
    ]

    rows = eval_checks(checks, params, LATENCY_CHECK_PREFIXES)
    lat16 = [r for r in rows if r["id"] == "LAT-16"]
    gap5["lat16_status"] = lat16[0]["status"] if lat16 else "ABSENT"

    stages = [{"stage": label, "spec_ms": _r(float(p(a))), "fast_ms": _r(float(p(b))),
               "spec_param": a, "fast_param": b} for label, a, b in STAGE_ROWS]
    stages.append({"stage": "DAC / Dante TX out (Mic)", "spec_ms": None,
                   "fast_ms": _r(float(p("stage_out_mic_fast"))),
                   "spec_param": "stage_out_mic_spec (NOT DEFINED - GAP-5)",
                   "fast_param": "stage_out_mic_fast"})

    return {"params": _pin_file(params, "latency_budget.yaml"), "stages": stages,
            "airtime": airtime, "totals": totals, "alignment": alignment,
            "gap5": gap5, "scenarios": scenarios, "checks": rows,
            "check_summary": {"evaluated": len(rows),
                              "ok": sum(1 for r in rows if r["status"] == "ok"),
                              "warn": sum(1 for r in rows if r["status"] == "WARN"),
                              "fail": sum(1 for r in rows if r["status"] in ("FAIL", "ERROR"))}}


# --------------------------------------------------------------------------------------
# tdd_phase[3:0] map + clock-master contract (derived, sample-exact).
# --------------------------------------------------------------------------------------
def tdd_phase_map(params):
    g = lambda n: int(_v(params, n))
    sym = g("sym_samples")
    fs = float(_v(params, "f_s"))
    rows = [{"code": g("tdd_phase_code_dl_sync"), "name": "dl_sync",
             "samples": [[g("dl_sync_start_sample"), g("dl_sync_end_sample")]]}]
    lo = g("dl_data_start_sample")
    for k, code in enumerate(range(g("tdd_phase_code_dl_data_first"),
                                   g("tdd_phase_code_dl_data_last") + 1)):
        rows.append({"code": code, "name": "dl_data%d" % (k + 1),
                     "samples": [[lo + k * sym, lo + (k + 1) * sym - 1]]})
    rows.append({"code": g("tdd_phase_code_guard"), "name": "guard",
                 "samples": [[g("guard1_start_sample"), g("guard1_end_sample")],
                             [g("guard2_start_sample"), g("guard2_end_sample")]]})
    rows.append({"code": g("tdd_phase_code_ul_sync"), "name": "ul_sync",
                 "samples": [[g("ul_sync_start_sample"), g("ul_sync_end_sample")]]})
    lo = g("ul_data_start_sample")
    for k, code in enumerate(range(g("tdd_phase_code_ul_data_first"),
                                   g("tdd_phase_code_ul_data_last") + 1)):
        rows.append({"code": code, "name": "ul_data%d" % (k + 1),
                     "samples": [[lo + k * sym, lo + (k + 1) * sym - 1]]})
    for r in rows:
        r["n_samples"] = sum(hi - lo + 1 for lo, hi in r["samples"])
        r["us"] = _r(r["n_samples"] / fs * 1e6, 6)
    rows.sort(key=lambda r: r["code"])
    return rows


def tdd_phase_audit(params, rows):
    iv = sorted([tuple(s) for r in rows for s in r["samples"]])
    n = int(_v(params, "superframe_samples"))
    covered, cursor, contiguous = 0, 0, True
    for lo, hi in iv:
        if lo != cursor:
            contiguous = False
        covered += hi - lo + 1
        cursor = hi + 1
    return {"codes": len(rows), "states_param": int(_v(params, "tdd_phase_states")),
            "samples_covered": covered, "superframe_samples": n,
            "covers_superframe_exactly": bool(covered == n and contiguous and cursor == n),
            "codes_match_states": len(rows) == int(_v(params, "tdd_phase_states"))}


def clock_master(params):
    audio_fs = int(_v(params, "audio_fs_hz"))
    ratio = _v(params, "pll_ratio")
    ref = int(_v(params, "clock_ref_hz"))
    fs = float(_v(params, "f_s"))
    prod = audio_fs * ratio
    one_way_us = (HOST_HALFBRAND_TAPS - 1) / 2.0 / HOST_FS_HZ * 1e6
    return {
        "audio_fs_hz": audio_fs,
        "clock_ref_hz": ref,
        "pll_ratio": plain(ratio),
        "pll_out_hz_exact": plain(prod),
        "pll_contract_ok": bool(prod == ref),
        "rf_sample_rate_hz": _r(fs),
        "rf_samples_per_audio_sample": _r(fs / audio_fs),
        "clock_ppm": plain(_v(params, "clock_ppm")),
        "drift_samples_per_s": plain(_v(params, "drift_samples_per_s")),
        "options": {
            "A": "base as PTP Grandmaster, Broadway as slave; +0 ms (A §6.1)",
            "B": "venue/Broadway PTP Master + fractional-N 2500/3 + mandatory jitter cleaner "
                 "-> 40.000 MHz; +0 ms (A §6.1)",
            "C": "ASRC free-run: PROHIBITED, ~0.50 ms (A §6.1)",
            "D": "40 MHz VCXO steered by PLL locked to Dante 48 kHz; +0 ms (A §6.1)",
        },
        "host_bridge_96k": {
            "host_fs_hz": HOST_FS_HZ,
            "halfband_taps": HOST_HALFBRAND_TAPS,
            "one_way_group_delay_us": _r(one_way_us, 6),
            "round_trip_ms": _r(2.0 * one_way_us / 1000.0, 6),
            "rf_clocks_per_host_sample": _r(fs / HOST_FS_HZ),
            "asrc_required": False,
            "source": "eco/BACKLOG.adoc Area 4 prose (post-M2); NOT a params/ value",
            "rf_phy_rate_is_48k_only": True,
        },
    }


# --------------------------------------------------------------------------------------
# RK-7 4th-harmonic venue geometry.
# --------------------------------------------------------------------------------------
def _band(center, obw):
    return (center - obw / 2.0, center + obw / 2.0)


def _overlap(a, b):
    return max(0.0, min(a[1], b[1]) - max(a[0], b[0]))


def quadlink_plan(cfg):
    c0 = cfg["ism_lo_mhz"] + cfg["quad_edge_mhz"] + cfg["quad_obw_mhz"] / 2.0
    ca = cfg["quad_centers_a"]
    cb = cfg["quad_centers_b"]
    if ca is None:
        ca = [c0 + k * cfg["quad_pitch_mhz"] for k in range(cfg["quad_n_a"])]
    if cb is None:
        cb = [c0 + (cfg["quad_n_a"] + k) * cfg["quad_pitch_mhz"] for k in range(cfg["quad_n_b"])]
    out = []
    for link, centers in (("2.4-A", ca), ("2.4-B", cb)):
        for i, c in enumerate(centers):
            lo, hi = _band(float(c), cfg["quad_obw_mhz"])
            out.append({"ch_id": "%s/ch%d" % (link, i + 1), "link": link, "idx": i,
                        "center_mhz": _r(float(c), 6), "obw_mhz": cfg["quad_obw_mhz"],
                        "lo_mhz": _r(lo, 6), "hi_mhz": _r(hi, 6),
                        "in_ism": bool(lo >= cfg["ism_lo_mhz"] - 1e-9
                                       and hi <= cfg["ism_hi_mhz"] + 1e-9)})
    return out


def mesh_plan(cfg):
    out = []
    for i, c in enumerate(cfg["mesh_centers"]):
        lo, hi = _band(float(c), cfg["mesh_obw_mhz"])
        out.append({"ch_id": "mesh%d" % i, "idx": i, "center_mhz": _r(float(c), 6),
                    "obw_mhz": cfg["mesh_obw_mhz"], "lo_mhz": _r(lo, 6), "hi_mhz": _r(hi, 6)})
    return out


def wifi_plan(cfg):
    if not cfg["include_wifi"]:
        return []
    out = []
    for k in range(1, 14):
        c = 2412.0 + 5.0 * (k - 1)
        lo, hi = _band(c, cfg["wifi_obw_mhz"])
        out.append({"ch_id": "wifi%d" % k, "idx": k - 1, "center_mhz": c,
                    "obw_mhz": cfg["wifi_obw_mhz"], "lo_mhz": _r(lo, 6), "hi_mhz": _r(hi, 6)})
    lo, hi = _band(2484.0, cfg["wifi_obw_mhz"])
    out.append({"ch_id": "wifi14", "idx": 13, "center_mhz": 2484.0,
                "obw_mhz": cfg["wifi_obw_mhz"], "lo_mhz": _r(lo, 6), "hi_mhz": _r(hi, 6)})
    return out


def build_plans(cfg):
    return {"quad": quadlink_plan(cfg), "mesh": mesh_plan(cfg), "wifi": wifi_plan(cfg)}


def imda_subband(params, lo, hi):
    a_lo, a_hi = float(_v(params, "imda_27a_low_mhz")), float(_v(params, "imda_27a_high_mhz"))
    m_lo, m_hi = float(_v(params, "imda_mid_low_mhz")), float(_v(params, "imda_mid_high_mhz"))
    d_lo, d_hi = float(_v(params, "uhf_low_mhz")), float(_v(params, "uhf_high_mhz"))
    erp_27 = float(_v(params, "uhf_erp_mw"))
    erp_mid = float(_v(params, "imda_mid_erp_mw"))
    if hi <= a_lo + 1e-9 or lo >= d_hi - 1e-9:
        return "outside IMDA 27a/mid/27d", None
    if lo >= d_lo - 1e-9 and hi <= d_hi - 1e-9:
        return "27d", erp_27
    if lo >= m_lo - 1e-9 and hi <= m_hi - 1e-9:
        return "mid (534-614)", erp_mid
    if lo >= a_lo - 1e-9 and hi <= a_hi - 1e-9:
        return "27a", erp_27
    return "spans sub-bands", min(erp_27, erp_mid)


def harmonic_report(lo, hi, plans, order=HARMONIC_ORDER,
                    ism=(ISM_LO_MHZ, ISM_HI_MHZ), guard_mhz=0.0, ch_id=None, kind="custom"):
    lo, hi = float(lo), float(hi)
    h_lo, h_hi = order * lo, order * hi
    ov = _overlap((h_lo, h_hi), ism)
    rep = {"ch_id": ch_id or "uhf%.3f" % lo, "kind": kind,
           "uhf_lo_mhz": _r(lo, 6), "uhf_hi_mhz": _r(hi, 6), "uhf_width_mhz": _r(hi - lo, 6),
           "harmonic_order": order, "harmonic_lo_mhz": _r(h_lo, 6), "harmonic_hi_mhz": _r(h_hi, 6),
           "harmonic_width_mhz": _r(h_hi - h_lo, 6), "ism_band_mhz": [ism[0], ism[1]],
           "ism_overlap_mhz": _r(ov, 6),
           "ism_overlap_pct_of_ism": _r(100.0 * ov / (ism[1] - ism[0]), 6),
           "rk7_flag": bool(ov > 0.0),
           "in_ism_harmonic_mhz": [_r(max(h_lo, ism[0]), 6), _r(min(h_hi, ism[1]), 6)] if ov > 0 else [],
           "rk7_equivalent_uhf_range_mhz": [_r(max(lo, ism[0] / order), 6),
                                            _r(min(hi, ism[1] / order), 6)] if ov > 0 else [],
           "quad_channels_hit": [], "mesh_channels_hit": [], "wifi_channels_hit": [],
           "freq_guard_mhz": guard_mhz}
    for group, key in ((plans["quad"], "quad_channels_hit"), (plans["mesh"], "mesh_channels_hit"),
                       (plans["wifi"], "wifi_channels_hit")):
        for ch in group:
            o = _overlap((h_lo, h_hi), (ch["lo_mhz"], ch["hi_mhz"]))
            near = (min(h_hi, ch["hi_mhz"]) - max(h_lo, ch["lo_mhz"])) > -guard_mhz
            if o > 0.0 or (guard_mhz > 0.0 and near):
                rep[key].append({"ch_id": ch["ch_id"], "center_mhz": ch["center_mhz"],
                                 "overlap_mhz": _r(o, 6),
                                 "pct_of_channel": _r(100.0 * o / ch["obw_mhz"], 4),
                                 "fully_covered": bool(o >= ch["obw_mhz"] - 1e-9)})
    rep["exclude_channels"] = sorted([c["ch_id"] for k in ("quad_channels_hit", "mesh_channels_hit",
                                                          "wifi_channels_hit") for c in rep[k]])
    rep["quad_overlap_total_mhz"] = _r(sum(c["overlap_mhz"] for c in rep["quad_channels_hit"]), 6)
    rep["mesh_overlap_total_mhz"] = _r(sum(c["overlap_mhz"] for c in rep["mesh_channels_hit"]), 6)
    return rep


def build_rk7(params, cfg):
    plans = build_plans(cfg)
    ism = (cfg["ism_lo_mhz"], cfg["ism_hi_mhz"])
    order = cfg["harmonic_order"]
    uhf_lo = float(_v(params, "uhf_low_mhz"))
    uhf_hi = float(_v(params, "uhf_high_mhz"))
    edge_hi = ism[1] / order

    edge = harmonic_report(uhf_lo, edge_hi, plans, order, ism, cfg["freq_guard_mhz"],
                           ch_id="rk7-edge", kind="rk7_edge")

    channels, step, width = [], cfg["uhf_scan_step_mhz"], cfg["uhf_ch_width_mhz"]
    if step > 0:
        k = 0
        while cfg["uhf_scan_lo_mhz"] + k * step + width <= cfg["uhf_scan_hi_mhz"] + 1e-9:
            lo = cfg["uhf_scan_lo_mhz"] + k * step
            channels.append(harmonic_report(lo, lo + width, plans, order, ism,
                                            cfg["freq_guard_mhz"],
                                            ch_id="uhf%.3f" % lo, kind="sweep"))
            k += 1
    channels.append(edge)
    if cfg["uhf_ch_start_mhz"] is not None:
        lo = float(cfg["uhf_ch_start_mhz"])
        channels.append(harmonic_report(lo, lo + width, plans, order, ism, cfg["freq_guard_mhz"],
                                        ch_id="probe%.3f" % lo, kind="probe"))
    for c in channels:
        sb, erp = imda_subband(params, c["uhf_lo_mhz"], c["uhf_hi_mhz"])
        c["imda_subband"], c["erp_limit_mw"] = sb, erp

    flagged = [c for c in channels if c["rk7_flag"]]
    sweep_flagged = [c for c in flagged if c["kind"] == "sweep"]
    union = sorted({cid for c in flagged for cid in c["exclude_channels"]})
    all_ids = sorted([c["ch_id"] for c in plans["quad"]] + [c["ch_id"] for c in plans["mesh"]])
    keepout_lo, keepout_hi = ism[0] / order, ism[1] / order
    clean_starts = [c["uhf_lo_mhz"] for c in channels
                    if c["kind"] == "sweep" and c["uhf_lo_mhz"] >= keepout_hi - 1e-9]
    summary = {
        "channels_evaluated": len(channels),
        "flagged_channel_ids": [c["ch_id"] for c in flagged],
        "flagged_sweep_starts_mhz": [c["uhf_lo_mhz"] for c in sweep_flagged],
        "union_exclude_2p4_channels": union,
        "safe_2p4_channels_when_rk7_active": [i for i in all_ids if i not in union],
        "affected_uhf_span_mhz": [_r(max(uhf_lo, keepout_lo), 6), _r(min(uhf_hi, keepout_hi), 6)],
        "affected_fraction_of_committed_band": _r(max(0.0, min(uhf_hi, keepout_hi) - uhf_lo)
                                                  / (uhf_hi - uhf_lo), 9),
        "first_clean_sweep_start_mhz": min(clean_starts) if clean_starts else None,
        "params_uhf_band_mhz": [uhf_lo, uhf_hi],
        "tasking_sweep_mhz": [cfg["uhf_scan_lo_mhz"], cfg["uhf_scan_hi_mhz"]],
        "recommendation": "If any UHF carrier overlaps the keep-out span, blacklist "
                          "union_exclude_2p4_channels for the WMAS mesh and Quad-Link 2.4-A/B "
                          "hop sets, or move the UHF carrier above keepout_uhf_hi_mhz. "
                          "M3-RF-1 measurement is still required (no dB claim here).",
    }
    keepout = {"harmonic_order": order, "ism_band_mhz": [ism[0], ism[1]],
               "keepout_uhf_lo_mhz": _r(keepout_lo, 6), "keepout_uhf_hi_mhz": _r(keepout_hi, 6),
               "clean_if_uhf_hi_le_mhz": _r(keepout_lo, 6),
               "clean_if_uhf_lo_ge_mhz": _r(keepout_hi, 6)}
    return {"config": {k: cfg[k] for k in sorted(cfg)}, "frequency_plan": plans,
            "ism_band_mhz": [ism[0], ism[1]], "rk7_edge": edge, "keepout": keepout,
            "channels": channels, "summary": summary}


# --------------------------------------------------------------------------------------
# spec.lock document + verifier.
# --------------------------------------------------------------------------------------
PINNED_FILES = {
    "rf_spectrum_and_power": "system_requirements.yaml",
    "tdd_numerology": "phy_numerology.yaml",
    "coex_windows_and_d7": "coex_windows.yaml",
    "tdd_phase_and_ul_ctrl": "phy_ctrl_ta.yaml",
    "latency_budget": "latency_budget.yaml",
    "control_plane": "ctrl_plane.yaml",
    "verification_gates": "verif_gates.yaml",
}

LOCK_CFG_KEYS = ("harmonic_order", "ism_lo_mhz", "ism_hi_mhz", "quad_obw_mhz", "quad_pitch_mhz",
                 "quad_edge_mhz", "quad_n_a", "quad_n_b", "quad_centers_a", "quad_centers_b",
                 "mesh_centers", "mesh_obw_mhz", "wifi_obw_mhz", "include_wifi", "freq_guard_mhz",
                 "gap5_stage_out_mic_spec_ms")


def build_contract(params, lat, rk7, cfg):
    sections = {}
    for name, fn in sorted(PINNED_FILES.items()):
        sections[name] = {"source_file": "params/" + fn, "params": _pin_file(params, fn)}
    phase_rows = tdd_phase_map(params)
    setup_ns = int(_v(params, "coex_setup_samples")) / float(_v(params, "f_s")) * 1e9
    sections["derived"] = {
        "airtime": lat["airtime"],
        "latency_totals": lat["totals"],
        "tdd_alignment": lat["alignment"],
        "gap5_projection": {k: v for k, v in lat["gap5"].items() if k != "sweep"},
        "tdd_phase_map": phase_rows,
        "tdd_phase_audit": tdd_phase_audit(params, phase_rows),
        "coex_setup": {"coex_setup_samples": int(_v(params, "coex_setup_samples")),
                       "coex_setup_ns_param": plain(_v(params, "coex_setup_ns")),
                       "coex_setup_ns_exact": _r(setup_ns, 9),
                       "guard_samples": int(_v(params, "guard_samples")),
                       "setup_fits_guard": int(_v(params, "guard_samples"))
                                           > int(_v(params, "coex_setup_samples"))},
        "clock_master": clock_master(params),
        "rk7_venue": {"frequency_plan": rk7["frequency_plan"], "keepout": rk7["keepout"],
                      "rk7_edge": rk7["rk7_edge"]},
    }
    sections["boundaries"] = {
        "control_plane_separation": {
            "wmas_2p4ghz_mesh": "policy, epochs, D7 mic preload, rendezvous, telemetry "
                                "(10-100 ms class, ARQ tolerated)",
            "wmas_inband_dl_control_sc": "frame-level autonomous remap; 10 control SC, "
                                         "QPSK R=1/2, 80-bit payload, CRC-16-CCITT-FALSE",
            "mixer_control_plane": {"messages": ["SCENE_RECALL", "scene_epoch", "PARAM_DELTA"],
                                    "coupling_to_wmas_frame_loop": "none (strictly isolated)"},
            "mesh_in_frame_level_swap_loop": "never",
            "source": "A §8 / D §1-10 and eco/BACKLOG.adoc Area 5 (verified aligned)",
        },
        "clock_domain": "single clock master, Option A/B/D; Option C ASRC prohibited (A §6.1)",
        "rf_audio_rate": "48 kHz strictly on the RF PHY; 96 kHz only on the host bridge (Area 4)",
        "open_gaps": ["GAP-5 / LAT-16 mic spec output stage (post-M2, M3-LAT-2)",
                      "Area 5 UL/TDD alignment accounting vs external 1.0-1.5 ms budget (OPEN)",
                      "Area 5 TX pack ADC + encode latency (UNVERIFIED, M3-LAT-2)",
                      "RK-7 4th-harmonic venue overlap (M3 measurement required)"],
    }
    return sections


def build_lock(params, lat, rk7, cfg, checks):
    contract = build_contract(params, lat, rk7, cfg)
    known = [{"id": r["id"], "status": r["status"], "expr": r["expr"], "note": r["note"]}
             for r in eval_checks(checks, params, ("LAT-",)) if r["known_issue"]]
    pinned = sorted({n for s in contract.values() if isinstance(s, dict) and "params" in s
                     for n in s["params"]})
    doc = {
        "_generated": "tools/gen_spec_lock.py - do not edit",
        "schema": LOCK_SCHEMA,
        "tool_version": TOOL_VERSION,
        "params_sha256": params_sha256(params),
        "contract_sha256": hashlib.sha256(
            json.dumps(contract, sort_keys=True).encode()).hexdigest(),
        "projects": {p: {"role": PROJECT_ROLES[p], "pins": "this contract"} for p in PROJECTS},
        "config": {k: cfg[k] for k in LOCK_CFG_KEYS},
        "contract": contract,
        "provenance": {n: {"file": "params/" + params[n]["file"],
                           "unit": params[n].get("unit", ""),
                           "spec": params[n].get("spec", "")} for n in pinned},
        "known_issues": known,
        "assumptions": ASSUMPTIONS,
    }
    return doc


def diff_json(a, b, path=""):
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            p = (path + "." + str(k)) if path else str(k)
            if k not in a:
                out.append(("ADDED", p, None, b[k]))
            elif k not in b:
                out.append(("REMOVED", p, a[k], None))
            else:
                out.extend(diff_json(a[k], b[k], p))
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append(("LENGTH", path, len(a), len(b)))
        for i in range(min(len(a), len(b))):
            out.extend(diff_json(a[i], b[i], "%s[%d]" % (path, i)))
    else:
        if isinstance(a, bool) != isinstance(b, bool):
            out.append(("TYPE", path, a, b))
        elif a != b:
            out.append(("CHANGED", path, a, b))
    return out


def verify_lock_file(path, live_doc):
    """Return (ok, messages).  Compares a stored lock against the live-repo document."""
    msgs = []
    try:
        with open(path, encoding="utf-8") as fh:
            stored = json.load(fh)
    except Exception as exc:                                        # noqa: BLE001
        return False, ["ERROR cannot read lock %s: %s" % (path, exc)]
    if not isinstance(stored, dict):
        return False, ["ERROR lock root is not a JSON object"]
    if stored.get("schema") != LOCK_SCHEMA:
        msgs.append("SCHEMA  locked=%r live=%r" % (stored.get("schema"), LOCK_SCHEMA))
    if stored.get("contract") is not None:
        self_hash = hashlib.sha256(
            json.dumps(stored["contract"], sort_keys=True).encode()).hexdigest()
        if stored.get("contract_sha256") != self_hash:
            msgs.append("TAMPER  contract_sha256 does not match the stored contract "
                        "(file was hand-edited): stored=%s recomputed=%s"
                        % (stored.get("contract_sha256"), self_hash))
    if stored.get("params_sha256") != live_doc["params_sha256"]:
        msgs.append("HASH    params_sha256 locked=%s live=%s"
                    % (stored.get("params_sha256"), live_doc["params_sha256"]))
    for kind, p, a, b in diff_json(stored, live_doc):
        msgs.append("%-7s %s : locked=%r live=%r" % (kind, p, a, b))
    return (not msgs), msgs


# --------------------------------------------------------------------------------------
# Export helpers.
# --------------------------------------------------------------------------------------
CSV_FIELDS = ["row_type", "id", "group", "item", "formula", "unit", "params_value", "computed",
              "expected", "delta", "status", "uhf_lo_mhz", "uhf_hi_mhz", "harm_lo_mhz",
              "harm_hi_mhz", "ism_overlap_mhz", "rk7_flag", "imda_subband", "erp_limit_mw",
              "quad_hit", "mesh_hit", "wifi_hit", "exclude_channels", "notes"]


def _numeric_rows(d, row_type, group, unit):
    rows = []
    for k, v in sorted(d.items()):
        if isinstance(v, (int, float)) and not isinstance(v, bool):
            rows.append({"row_type": row_type, "group": group, "id": k, "item": k,
                         "unit": unit, "computed": v})
    return rows


def latency_csv_rows(lat):
    rows = []
    for s in lat["stages"]:
        for col, key in (("spec", "spec_ms"), ("fast", "fast_ms")):
            if s[key] is not None:
                rows.append({"row_type": "latency_stage", "group": "A §6.0", "id": s[col + "_param"],
                             "item": s["stage"], "unit": "ms", "params_value": s[key],
                             "computed": s[key], "status": "ok"})
    for c in lat["checks"]:
        got = c["got"]
        delta = None
        if isinstance(got, (int, float)) and isinstance(c["expect"], (int, float)):
            delta = _r(float(got) - float(c["expect"]), 9)
        rows.append({"row_type": "latency_check", "group": "reconciliation", "id": c["id"],
                     "item": c["id"], "formula": c["expr"], "expected": c["expect"],
                     "computed": got, "delta": delta, "status": c["status"], "notes": c["note"]})
    rows += _numeric_rows(lat["airtime"], "airtime", "A §5 / B §2-3", "us")
    rows += _numeric_rows(lat["totals"], "latency_total", "A §6.0", "ms")
    rows += _numeric_rows(lat["alignment"], "alignment", "A §6.1/§6.2", "ms")
    rows += _numeric_rows({k: v for k, v in lat["gap5"].items() if k != "sweep"},
                          "gap5", "GAP-5 / LAT-16", "ms")
    for s in lat["gap5"]["sweep"]:
        rows.append({"row_type": "gap5_sweep", "group": "GAP-5", "id": "out_%.3f" % s["stage_out_mic_spec_ms"],
                     "item": "stage_out_mic_spec sweep", "unit": "ms",
                     "params_value": s["stage_out_mic_spec_ms"],
                     "computed": s["total_mic_spec_ms"], "expected": s["free_mic_spec_026_ms"],
                     "delta": s["margin_vs_limit_ms"], "status": "PROJECTION",
                     "notes": "# ASSUMPTION: 0.01-0.12 ms Dante TX packetization (A §6.0)"})
    for s in lat["scenarios"]:
        rows.append({"row_type": "scenario", "group": "cross-project", "id": s["id"],
                     "item": s["id"], "unit": "ms", "params_value": s["alignment_wait_ms"],
                     "computed": s["mic_spec_ms"], "expected": s["iem_spec_ms"],
                     "status": "INFO", "notes": s["source"]})
    return rows


def rk7_csv_rows(rk7):
    rows = []
    for c in rk7["channels"]:
        rows.append({"row_type": "rk7_channel", "group": c["kind"], "id": c["ch_id"],
                     "item": c["ch_id"], "unit": "MHz",
                     "uhf_lo_mhz": c["uhf_lo_mhz"], "uhf_hi_mhz": c["uhf_hi_mhz"],
                     "harm_lo_mhz": c["harmonic_lo_mhz"], "harm_hi_mhz": c["harmonic_hi_mhz"],
                     "ism_overlap_mhz": c["ism_overlap_mhz"], "rk7_flag": c["rk7_flag"],
                     "imda_subband": c["imda_subband"], "erp_limit_mw": c["erp_limit_mw"],
                     "quad_hit": ";".join(x["ch_id"] for x in c["quad_channels_hit"]),
                     "mesh_hit": ";".join(x["ch_id"] for x in c["mesh_channels_hit"]),
                     "wifi_hit": ";".join(x["ch_id"] for x in c["wifi_channels_hit"]),
                     "exclude_channels": ";".join(c["exclude_channels"]),
                     "computed": c["quad_overlap_total_mhz"],
                     "status": "RK7" if c["rk7_flag"] else "clean",
                     "notes": "geometry only; no dB claim"})
    s = rk7["summary"]
    rows.append({"row_type": "rk7_summary", "group": "venue", "id": "keepout",
                 "item": "UHF keep-out span", "unit": "MHz",
                 "uhf_lo_mhz": rk7["keepout"]["keepout_uhf_lo_mhz"],
                 "uhf_hi_mhz": rk7["keepout"]["keepout_uhf_hi_mhz"],
                 "exclude_channels": ";".join(s["union_exclude_2p4_channels"]),
                 "status": "INFO", "notes": s["recommendation"]})
    rows.append({"row_type": "rk7_summary", "group": "venue", "id": "safe_channels",
                 "item": "2.4 GHz channels usable while RK-7 active", "unit": "",
                 "exclude_channels": ";".join(s["safe_2p4_channels_when_rk7_active"]),
                 "status": "INFO"})
    return rows


def write_json(path, doc):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh, indent=1, sort_keys=True, allow_nan=False)
        fh.write("\n")


def write_csv(path, rows):
    d = os.path.dirname(os.path.abspath(path))
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in CSV_FIELDS})


# --------------------------------------------------------------------------------------
# CLI.
# --------------------------------------------------------------------------------------
def find_root(explicit=None):
    if explicit:
        return os.path.abspath(explicit)
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (os.path.dirname(here), here, os.getcwd()):
        if os.path.isfile(os.path.join(cand, "params", "phy_numerology.yaml")):
            return cand
    return os.path.dirname(here)


def _float_list(text):
    return [float(x) for x in str(text).replace(" ", "").split(",") if x != ""]


def default_cfg(params, **overrides):
    cfg = {
        "uhf_scan_lo_mhz": float(_v(params, "imda_27a_low_mhz")),
        "uhf_scan_hi_mhz": UHF_SCAN_HI_MHZ,
        "uhf_scan_step_mhz": float(_v(params, "tv_channel_mhz")),
        "uhf_ch_width_mhz": float(_v(params, "tv_channel_mhz")),
        "uhf_ch_start_mhz": None,
        "harmonic_order": HARMONIC_ORDER,
        "ism_lo_mhz": ISM_LO_MHZ, "ism_hi_mhz": ISM_HI_MHZ,
        "quad_obw_mhz": QUAD_OBW_MHZ, "quad_pitch_mhz": QUAD_PITCH_MHZ,
        "quad_edge_mhz": QUAD_EDGE_MARGIN_MHZ, "quad_n_a": QUAD_N_A, "quad_n_b": QUAD_N_B,
        "quad_centers_a": None, "quad_centers_b": None,
        "mesh_centers": list(MESH_CENTERS_MHZ), "mesh_obw_mhz": MESH_OBW_MHZ,
        "wifi_obw_mhz": WIFI_OBW_MHZ, "include_wifi": True,
        "freq_guard_mhz": 0.0,
        "gap5_stage_out_mic_spec_ms": GAP5_STAGE_OUT_MIC_SPEC_MS,
    }
    cfg.update({k: v for k, v in overrides.items() if v is not None})
    return cfg


def parse_args(argv=None):
    ap = argparse.ArgumentParser(
        description="Cross-project spec.lock + UL/DL latency reconciliation + RK-7 venue checker "
                    "(Area 5 / GAP-5 / LAT-16).  Stdlib only; no dB claims; never edits params/.")
    ap.add_argument("--mode", choices=("all", "lock", "latency", "rk7"), default="all")
    ap.add_argument("--verify-lock", default=None, metavar="PATH")
    ap.add_argument("--out-lock", default=None)
    ap.add_argument("--out-csv", default=None)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--repo-root", default=None)
    ap.add_argument("--no-cross-check", action="store_true",
                    help="skip the tools/params.py + PyYAML agreement audit (debug only)")
    ap.add_argument("--quiet", action="store_true")
    ap.add_argument("--gap5-stage-out-mic-spec-ms", type=float, default=None)
    ap.add_argument("--uhf-ch-start-mhz", type=float, default=None)
    ap.add_argument("--uhf-ch-width-mhz", type=float, default=None)
    ap.add_argument("--uhf-scan-lo-mhz", type=float, default=None)
    ap.add_argument("--uhf-scan-hi-mhz", type=float, default=None)
    ap.add_argument("--uhf-scan-step-mhz", type=float, default=None)
    ap.add_argument("--harmonic-order", type=int, default=None)
    ap.add_argument("--ism-lo-mhz", type=float, default=None)
    ap.add_argument("--ism-hi-mhz", type=float, default=None)
    ap.add_argument("--quad-obw-mhz", type=float, default=None)
    ap.add_argument("--quad-pitch-mhz", type=float, default=None)
    ap.add_argument("--quad-edge-mhz", type=float, default=None)
    ap.add_argument("--quad-n-a", type=int, default=None)
    ap.add_argument("--quad-n-b", type=int, default=None)
    ap.add_argument("--quad-centers-a", default=None)
    ap.add_argument("--quad-centers-b", default=None)
    ap.add_argument("--mesh-centers", default=None)
    ap.add_argument("--mesh-obw-mhz", type=float, default=None)
    ap.add_argument("--wifi-obw-mhz", type=float, default=None)
    ap.add_argument("--no-wifi", action="store_true")
    ap.add_argument("--freq-guard-mhz", type=float, default=None)
    a = ap.parse_args(argv)
    if a.harmonic_order is not None and a.harmonic_order < 1:
        ap.error("--harmonic-order must be >= 1")
    return a


def cfg_from_args(a, params):
    ov = {
        "uhf_scan_lo_mhz": a.uhf_scan_lo_mhz, "uhf_scan_hi_mhz": a.uhf_scan_hi_mhz,
        "uhf_scan_step_mhz": a.uhf_scan_step_mhz, "uhf_ch_width_mhz": a.uhf_ch_width_mhz,
        "uhf_ch_start_mhz": a.uhf_ch_start_mhz, "harmonic_order": a.harmonic_order,
        "ism_lo_mhz": a.ism_lo_mhz, "ism_hi_mhz": a.ism_hi_mhz,
        "quad_obw_mhz": a.quad_obw_mhz, "quad_pitch_mhz": a.quad_pitch_mhz,
        "quad_edge_mhz": a.quad_edge_mhz, "quad_n_a": a.quad_n_a, "quad_n_b": a.quad_n_b,
        "quad_centers_a": _float_list(a.quad_centers_a) if a.quad_centers_a else None,
        "quad_centers_b": _float_list(a.quad_centers_b) if a.quad_centers_b else None,
        "mesh_centers": _float_list(a.mesh_centers) if a.mesh_centers else None,
        "mesh_obw_mhz": a.mesh_obw_mhz, "wifi_obw_mhz": a.wifi_obw_mhz,
        "freq_guard_mhz": a.freq_guard_mhz,
        "gap5_stage_out_mic_spec_ms": a.gap5_stage_out_mic_spec_ms,
    }
    cfg = default_cfg(params, **ov)
    if a.no_wifi:
        cfg["include_wifi"] = False
    return cfg


def print_summary(lock, lat, rk7, info, mode, quiet):
    if quiet:
        return
    print("gen_spec_lock v%s  schema=%s  mode=%s" % (TOOL_VERSION, LOCK_SCHEMA, mode))
    print("params: %d loaded from %d files, fallback_count=%d, engine=%s"
          % (info["params_loaded"], len(info["files"]), info["fallback_count"], info["engine"]))
    cc = info.get("cross_check", {})
    print("cross-check vs tools/params.py: performed=%s agree=%s"
          % (cc.get("performed"), cc.get("agree")))
    print("params_sha256 = %s" % lock["params_sha256"])
    if mode in ("all", "lock"):
        print("contract_sha256 = %s  (projects: %s)"
              % (lock["contract_sha256"], ", ".join(PROJECTS)))
    if mode in ("all", "latency"):
        a, t, g = lat["airtime"], lat["totals"], lat["gap5"]
        print("")
        print("DL airtime %.2f us data / %.2f us incl Sync | UL airtime %.2f us data / %.2f us incl Sync"
              % (a["dl_data_airtime_us"], a["dl_total_airtime_us"],
                 a["ul_data_airtime_us"], a["ul_total_airtime_us"]))
        print("IEM spec %.3f ms / fast %.3f ms | Mic spec %.3f ms / fast %.3f ms (limit %.2f ms)"
              % (t["total_iem_spec"], t["total_iem_fast"], t["total_mic_spec"],
                 t["total_mic_fast"], t["limit_ms"]))
        print("TDD alignment wait: %.3f ms phase-locked, %.3f-%.3f ms free-running"
              % (lat["alignment"]["phase_locked_wait_ms"],
                 lat["alignment"]["free_running_wait_min_ms"],
                 lat["alignment"]["free_running_wait_max_ms"]))
        print("LAT-16 (%s): implied stage_out_mic_spec = %.3f ms"
              % (g["lat16_status"], g["lat16_implied_stage_out_mic_spec_ms"]))
        print("GAP-5 projection @ %.3f ms: total_mic_spec %.3f ms, free_mic_spec_026 %.3f ms "
              "(delta %+.3f ms, margin %.3f ms)"
              % (g["assumed_stage_out_mic_spec_ms"], g["total_mic_spec_projection_ms"],
                 g["free_mic_spec_026_projection_ms"], g["delta_vs_baseline_ms"],
                 g["margin_vs_limit_ms"]))
        print("checks: %s" % lat["check_summary"])
    if mode in ("all", "rk7"):
        e, s = rk7["rk7_edge"], rk7["summary"]
        print("")
        print("RK-7 edge %.3f-%.3f MHz -> %dx = %.3f-%.3f MHz : ISM overlap %.3f MHz (%.2f%%)"
              % (e["uhf_lo_mhz"], e["uhf_hi_mhz"], e["harmonic_order"], e["harmonic_lo_mhz"],
                 e["harmonic_hi_mhz"], e["ism_overlap_mhz"], e["ism_overlap_pct_of_ism"]))
        print("  quad hit: %s" % [c["ch_id"] for c in e["quad_channels_hit"]])
        print("  mesh hit: %s" % [c["ch_id"] for c in e["mesh_channels_hit"]])
        print("  wifi hit: %s" % [c["ch_id"] for c in e["wifi_channels_hit"]])
        print("  UHF keep-out %.3f-%.3f MHz; flagged sweep starts %s"
              % (rk7["keepout"]["keepout_uhf_lo_mhz"], rk7["keepout"]["keepout_uhf_hi_mhz"],
                 s["flagged_sweep_starts_mhz"]))
        print("  exclude 2.4 GHz channels: %s" % s["union_exclude_2p4_channels"])


def main(argv=None):
    a = parse_args(argv)
    root = find_root(a.repo_root)
    params, info = load_params(root)
    if not a.no_cross_check:
        cross_check_pyyaml(root, params, info)
    if info["fallback_count"] != 0:
        raise SystemExit("fallback_count != 0 - refusing to continue")
    checks = load_reconciliation(root)
    cfg = cfg_from_args(a, params)
    lat = build_latency(params, checks, cfg["gap5_stage_out_mic_spec_ms"])
    rk7 = build_rk7(params, cfg)
    lock = build_lock(params, lat, rk7, cfg, checks)

    if a.verify_lock:
        ok, msgs = verify_lock_file(a.verify_lock, lock)
        if ok:
            if not a.quiet:
                print("LOCK OK  %s  params_sha256=%s" % (a.verify_lock, lock["params_sha256"]))
            return 0
        print("LOCK DRIFT  %s  (%d differences)" % (a.verify_lock, len(msgs)))
        for m in msgs[:200]:
            print("  " + m)
        if len(msgs) > 200:
            print("  ... %d more" % (len(msgs) - 200))
        return 1

    want_lock = a.mode in ("all", "lock")
    want_lat = a.mode in ("all", "latency")
    want_rk7 = a.mode in ("all", "rk7")
    print_summary(lock, lat, rk7, info, a.mode, a.quiet)

    if a.out_lock:
        if want_lock:
            write_json(a.out_lock, lock)
            if not a.quiet:
                print("wrote LOCK: %s" % a.out_lock)
        elif not a.quiet:
            print("note: --out-lock ignored in --mode %s" % a.mode)
    rows = (latency_csv_rows(lat) if want_lat else []) + (rk7_csv_rows(rk7) if want_rk7 else [])
    if a.out_csv:
        if rows:
            write_csv(a.out_csv, rows)
            if not a.quiet:
                print("wrote CSV : %s (%d rows)" % (a.out_csv, len(rows)))
        elif not a.quiet:
            print("note: --out-csv ignored in --mode %s (no tabular rows)" % a.mode)
    if a.out_json:
        report = {"tool": "tools/gen_spec_lock.py", "tool_version": TOOL_VERSION,
                  "schema": REPORT_SCHEMA, "mode": a.mode,
                  "params_sha256": lock["params_sha256"],
                  "contract_sha256": lock["contract_sha256"],
                  "loader": info, "projects": lock["projects"],
                  "latency": lat if want_lat else None,
                  "rk7": rk7 if want_rk7 else None,
                  "known_issues": lock["known_issues"], "assumptions": ASSUMPTIONS}
        write_json(a.out_json, report)
        if not a.quiet:
            print("wrote JSON: %s" % a.out_json)
    return 1 if (want_lat and lat["check_summary"]["fail"]) else 0


if __name__ == "__main__":
    sys.exit(main())
