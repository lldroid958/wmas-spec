#!/usr/bin/env python3
"""Area 6 (Post-M2 / Hardware & Dev Kit): Open Third-Party LVDS Expansion Ports.

Pure stdlib + numpy model for the three WMAS FPGAs (eco/BACKLOG.adoc Area 6,
spec/sections/a-system.adoc §2):

  * base_zynq7020 : 1U base station  (Zynq-7020,  extends the Area-4 96 kHz bridge)
  * iem_artix35t  : IEM RX beltpack  (Artix-7 35T, AD9364 + ES9038Q2M + SKY13351 + nRF52840)
  * mic_artix35t  : handheld Mic TX  (Artix-7 35T, AD9364 + PCM1865  + SKY13351 + nRF52840)

Deliverables implemented here
-----------------------------
1. LEX v1 ("LVDS Expansion") versioned frame serializer/deserializer:
   sync preamble, protocol_version[3:0], endpoint_type, capability_mask[15:0],
   tdd_phase (params/phy_ctrl_ta.yaml tdd_phase_bits), frame_counter
   (frame_counter_bits), 24-bit PCM audio slots at 48/96 kHz, optional
   telemetry/CSI payload, CRC-16-CCITT-FALSE configured EXCLUSIVELY from
   params/ctrl_plane.yaml (poly 0x1021, init 0xFFFF, xorout 0x0000, no
   reflection; check value 0x29B1 over ASCII "123456789").
2. Bit-rate / lane-count / serialization-latency calculator (1/2/4 lanes at a
   target line rate), checked against the sample period (PHY-07: f_s/audio_fs
   = 200 clocks @ 48 kHz, 100 @ 96 kHz) and total_iem_fast / limit_ms
   (params/latency_budget.yaml).
3. Pre-PCB Gate 1: per-bank single-ended / LVDS_25 differential-pair budget for
   XC7A35T (FTG256 / CSG325) and XC7Z020 (CLG400 / CLG484) package plans.
4. Pre-PCB Gate 2: incremental LVDS driver/buffer/isolator power, 3,500 mAh
   18650 runtime delta, and bit-clock harmonic screening against the active
   UHF band (params uhf_low_mhz..uhf_high_mhz = 614..698 MHz), the wider
   470..698 MHz IMDA allocation, and the 2.4 GHz ISM band.

Repo discipline (AGENTS.md)
---------------------------
* Every repo number is read from params/*.yaml with a stdlib YAML-subset
  reader (no PyYAML).  Fallbacks are LOUD: each one emits a warning and
  increments fallback_count; against the real repo fallback_count == 0.
* Every NON-repo hardware/IC number is tagged "# ASSUMPTION:" and must be
  re-verified against vendor datasheets (Xilinx DS180/DS181/UG471, ADI
  AD9364/AD9361, ESS ES9038Q2M, TI PCM1865, Skyworks SKY13351, Nordic
  nRF52840) before PCB release.  Nothing here is a fabricated datasheet
  claim; all such values are configurable budget placeholders.
* The LEX protocol itself is NEW (post-M2, pre-ECO): preamble, field layout,
  capability bits and connector sideband are provisional ASSUMPTIONs to be
  ratified by the Area-6 dev-kit ECO.  This tool does not modify spec/,
  params/, rtl/, freeze/ or reference/vectors/.

What is computed vs. estimated
------------------------------
* Computed from repo params: CRC config, field widths, clock/sample geometry,
  frame bit counts, aggregate Mbps, lane counts, serialization latency,
  latency margins, harmonic hit frequencies, all pin/power arithmetic.
* ASSUMPTION inputs: package I/O counts & bank maps, committed peripheral
  pin widths, LVDS driver/buffer/isolator mW, 18650 voltage/derating,
  endpoint base power, ISM band edges, HR LVDS_25 rate ceiling.

CLI
---
  python tools/budget_lvds_expansion.py --target all --audio-fs 96000 --lanes 2 \
      --out-json build/lvds_expansion.json --out-csv build/lvds_expansion.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

# ==========================================================================
# 1. Minimal YAML-subset reader (stdlib only; no PyYAML per task rules).
#    Handles the params/*.yaml dialect: flat "key: {value: V, unit: U,
#    spec: \"...\"}" flow maps, comments, quoted strings (commas/colons
#    inside quotes are safe), hex ints (0x1021), bools, flow lists, ints
#    with underscores, floats/scientific notation, simple nested blocks.
#    NOT a general YAML parser (no anchors/aliases/tags/multi-doc).
# ==========================================================================

def _strip_comment(line: str) -> str:
    out, quote = [], None
    for i, ch in enumerate(line):
        if quote:
            out.append(ch)
            if ch == quote:
                quote = None
        elif ch in ("'", '"'):
            quote = ch
            out.append(ch)
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        else:
            out.append(ch)
    return "".join(out).rstrip()


def _split_flow(s: str) -> list:
    """Split on commas at bracket-depth 0, respecting quotes."""
    parts, buf, depth, quote = [], [], 0, None
    for ch in s:
        if quote:
            buf.append(ch)
            if ch == quote:
                quote = None
        elif ch in ("'", '"'):
            quote = ch
            buf.append(ch)
        elif ch in "[{":
            depth += 1
            buf.append(ch)
        elif ch in "]}":
            depth -= 1
            buf.append(ch)
        elif ch == "," and depth == 0:
            parts.append("".join(buf))
            buf = []
        else:
            buf.append(ch)
    if buf or parts:
        parts.append("".join(buf))
    return [p.strip() for p in parts if p.strip()]


def _parse_scalar(s: str):
    s = s.strip()
    if s in ("", "~", "null", "Null", "NULL"):
        return None
    if len(s) >= 2 and s[0] in "'\"" and s[-1] == s[0]:
        return s[1:-1]
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        return [_parse_scalar(x) for x in _split_flow(inner)] if inner else []
    if s.startswith("{") and s.endswith("}"):
        d = {}
        for part in _split_flow(s[1:-1]):
            k, _, v = part.partition(":")
            d[k.strip().strip("'\"")] = _parse_scalar(v)
        return d
    low = s.lower()
    if low in ("true", "yes", "on"):
        return True
    if low in ("false", "no", "off"):
        return False
    t = s.replace("_", "")
    if t.lower().startswith(("0x", "-0x")):
        try:
            return int(t, 16)
        except ValueError:
            return s
    try:
        return int(t)
    except ValueError:
        pass
    try:
        return float(t)
    except ValueError:
        return s


def parse_simple_yaml(text: str) -> dict:
    lines = []
    for raw in text.splitlines():
        if "\t" in raw[: len(raw) - len(raw.lstrip())]:
            raw = raw.expandtabs(2)
        line = _strip_comment(raw)
        if not line.strip() or line.strip() in ("---", "..."):
            continue
        indent = len(line) - len(line.lstrip(" "))
        lines.append([indent, line.strip()])

    def parse_block(i: int, indent: int):
        if i < len(lines) and lines[i][1].startswith("- "):
            node = []
            while i < len(lines) and lines[i][0] == indent and lines[i][1].startswith("- "):
                node.append(_parse_scalar(lines[i][1][2:].strip()))
                i += 1
            return node, i
        node = {}
        while i < len(lines) and lines[i][0] == indent and not lines[i][1].startswith("- "):
            key, _, rest = lines[i][1].partition(":")
            key = key.strip().strip("'\"")
            rest = rest.strip()
            if rest:
                node[key] = _parse_scalar(rest)
                i += 1
            elif i + 1 < len(lines) and lines[i + 1][0] > indent:
                child, i = parse_block(i + 1, lines[i + 1][0])
                node[key] = child
            else:
                node[key] = None
                i += 1
        return node, i

    if not lines:
        return {}
    node, _ = parse_block(0, lines[0][0])
    return node if isinstance(node, dict) else {"_root": node}


# Required repo parameters.  Fallback values are the task-stated repo values
# and are used ONLY if params/*.yaml cannot be read; every use is loud
# (warning + fallback_count).  Against the real repo fallback_count == 0.
# NOTE: audio_fs_hz / clock_ref_hz / limit_ms / total_iem_fast live in
# params/latency_budget.yaml on main (not phy_numerology.yaml as the task
# text guessed); the loader scans every params file, so location is agnostic.
REQUIRED_PARAMS = {
    "f_s":               9_600_000.0,   # params/phy_numerology.yaml  (B §2)
    "superframe_us":     500.0,         # params/phy_numerology.yaml  (A §5)
    "frames_per_s":      2000.0,        # params/phy_numerology.yaml  (A §2)
    "n_mics":            6.0,           # params/phy_numerology.yaml  (RQ-2)
    "n_pairs_nominal":   10.0,          # params/phy_numerology.yaml  (RQ-1)
    "audio_fs_hz":       48_000.0,      # params/latency_budget.yaml  (RQ-3)
    "clock_ref_hz":      40_000_000.0,  # params/latency_budget.yaml  (A §6.1)
    "limit_ms":          3.00,          # params/latency_budget.yaml  (RQ-11/12)
    "total_iem_fast":    2.16,          # params/latency_budget.yaml  (A §6.0)
    "total_iem_spec":    2.82,          # params/latency_budget.yaml  (A §6.0)
    "total_mic_fast":    2.01,          # params/latency_budget.yaml  (A §6.0)
    "tdd_phase_bits":    4.0,           # params/phy_ctrl_ta.yaml     (B §15)
    "frame_counter_bits": 24.0,         # params/phy_ctrl_ta.yaml     (B §14)
    "ctrl_crc_bits":     16.0,          # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_poly":     0x1021,        # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_init":     0xFFFF,        # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_xorout":   0x0000,        # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_refin":    False,         # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_refout":   False,         # params/ctrl_plane.yaml      (D §2)
    "ctrl_crc_check":    0x29B1,        # params/ctrl_plane.yaml      (D §2)
    "uhf_low_mhz":       614.0,         # params/system_requirements.yaml (RQ-14)
    "uhf_high_mhz":      698.0,         # params/system_requirements.yaml (RQ-14;
                                        #   repo band is 614-698, task text said 694)
    "imda_27a_low_mhz":  470.0,         # params/system_requirements.yaml (27a)
}


def load_required_params(params_dir: Path):
    """Return (params, warnings, fallback_count).  params[key] = {value, source}."""
    warnings: list = []
    trees: dict = {}
    params_dir = Path(params_dir)
    if params_dir.is_dir():
        for p in sorted(params_dir.glob("*.yaml")):
            if p.name == "reconciliation.yaml":
                continue  # different schema (checks: list); not a value source
            try:
                trees[p.name] = parse_simple_yaml(p.read_text(encoding="utf-8"))
            except Exception as exc:
                warnings.append(f"YAML parse failure in {p.name}: {exc}")
    else:
        warnings.append(f"params dir {params_dir} not found")

    out, fallback_count = {}, 0
    for key, fb in REQUIRED_PARAMS.items():
        val, src = None, None
        for fname, tree in trees.items():
            entry = tree.get(key)
            if isinstance(entry, dict) and "value" in entry:
                val, src = entry["value"], f"params/{fname}"
                break
            if entry is not None and not isinstance(entry, (dict, list)):
                val, src = entry, f"params/{fname}"
                break
        if val is None:
            val, src = fb, "FALLBACK (task-stated repo value; key not found in params/)"
            fallback_count += 1
            warnings.append(f"LOUD FALLBACK: {key} = {fb!r} not resolved from params/*.yaml")
        out[key] = {"value": val, "source": src}
    return out, warnings, fallback_count


# ==========================================================================
# 2. CRC-16-CCITT-FALSE, configured from params/ctrl_plane.yaml (D §2).
# ==========================================================================

@dataclass(frozen=True)
class CrcConfig:
    poly: int = 0x1021
    init: int = 0xFFFF
    xorout: int = 0x0000
    refin: bool = False
    refout: bool = False
    width: int = 16


def crc_config_from_params(par: dict) -> CrcConfig:
    return CrcConfig(
        poly=int(par["ctrl_crc_poly"]["value"]),
        init=int(par["ctrl_crc_init"]["value"]),
        xorout=int(par["ctrl_crc_xorout"]["value"]),
        refin=bool(par["ctrl_crc_refin"]["value"]),
        refout=bool(par["ctrl_crc_refout"]["value"]),
        width=int(par["ctrl_crc_bits"]["value"]),
    )


def _reflect(v: int, width: int) -> int:
    r = 0
    for _ in range(width):
        r = (r << 1) | (v & 1)
        v >>= 1
    return r


def crc16(data: bytes, cfg: CrcConfig) -> int:
    """MSB-first CRC-16 (reflection honoured per cfg; repo cfg = no reflection)."""
    if cfg.width != 16:
        raise ValueError("LEX v1 CRC width must be 16 (ctrl_crc_bits)")
    mask = 0xFFFF
    crc = cfg.init & mask
    for b in data:
        if cfg.refin:
            b = _reflect(b, 8)
        crc ^= (b << 8) & mask
        for _ in range(8):
            crc = ((crc << 1) ^ cfg.poly) & mask if crc & 0x8000 else (crc << 1) & mask
    if cfg.refout:
        crc = _reflect(crc, 16)
    return (crc ^ cfg.xorout) & mask


# ==========================================================================
# 3. LEX v1 frame serializer / deserializer.
#
# Wire layout (MSB-first, raw NRZ; no 8b/10b in this model -- see ASSUMPTION
# below on line-rate overhead):
#   [preamble 16b][header 72b][audio 24b x n_slots][telemetry 8b x tlen][CRC 16b]
# header (72b = 9B with tdd_phase_bits=4, frame_counter_bits=24):
#   protocol_version[4] endpoint_type[2] fs_mode[1] lanes_log2[2] reserved[3]
#   capability_mask[16] tdd_phase[4] frame_counter[24] n_audio_slots[8] tlen[8]
# CRC covers header+audio+telemetry (preamble excluded), appended MSB-first.
#
# One frame is sent per audio sample period (isochronous): 48 kHz -> 20.833 us,
# 96 kHz -> 10.417 us.  frame_counter carries the TDD superframe counter
# (frames_per_s = 2000); all LEX frames inside one 500 us superframe share it,
# and tdd_phase[3:0] tracks the B §15 symbol-phase code.  The 40.000 MHz
# reference is deliberately NOT forwarded on the port (coex: its harmonics
# land in UHF/ISM); third parties recover timing from SYNC + counters.
# ==========================================================================

# ASSUMPTION: provisional sync word (pre-ECO dev-kit choice).  A real OSERDES
# implementation needs comma/alignment characters (e.g. 8b/10b K28.5) and a
# scrambler; this model assumes raw NRZ so line Mbps == payload Mbps.  Add
# 25% overhead if the dev-kit ECO adopts 8b/10b.
LEX_PREAMBLE = 0xA5C3
LEX_PROTOCOL_VERSION = 1          # ASSUMPTION: v1 of the new open protocol
LEX_MAX_SLOTS = 32                # ASSUMPTION: v1 profile cap (field is 8-bit)
LEX_MAX_TELEM = 255               # 8-bit length field
LEX_SIDEBAND_SE = 3               # ASSUMPTION: I2C SCL/SDA (module ID EEPROM) + MODULE_EN

ENDPOINT_BASE = 0
ENDPOINT_IEM_RX = 1
ENDPOINT_MIC_TX = 2
ENDPOINT_NAMES = {ENDPOINT_BASE: "Base", ENDPOINT_IEM_RX: "IEM_RX", ENDPOINT_MIC_TX: "Mic_TX"}

# ASSUMPTION: provisional capability-bit allocation (dev-kit ECO to ratify).
CAP_AUDIO_48K = 1 << 0
CAP_AUDIO_96K = 1 << 1
CAP_TELEMETRY = 1 << 2
CAP_CSI = 1 << 3
CAP_TDD_SYNC = 1 << 4
CAP_CRC16 = 1 << 5
CAP_LOOPBACK = 1 << 6
CAP_ISOLATED = 1 << 7

FS_MODE_TO_HZ = {0: 48000, 1: 96000}
LANES_LOG2 = {1: 0, 2: 1, 4: 2}


class FrameError(ValueError):
    """Decode-side failure with a machine-readable reason."""

    def __init__(self, reason: str, msg: str):
        super().__init__(msg)
        self.reason = reason


@dataclass
class LexFrame:
    protocol_version: int
    endpoint_type: int
    audio_fs_hz: int
    lanes: int
    capability_mask: int
    tdd_phase: int
    frame_counter: int
    audio_slots: list           # each an unsigned 24-bit PCM word
    telemetry: bytes = b""


def _header_bits(phase_bits: int, fc_bits: int) -> int:
    return 12 + 16 + phase_bits + fc_bits + 16


def pack_frame(f: LexFrame, crc: CrcConfig, phase_bits: int = 4, fc_bits: int = 24) -> bytes:
    hb = _header_bits(phase_bits, fc_bits)
    if hb % 8:
        raise ValueError(f"header {hb} bits not byte-aligned (phase/fc widths changed?)")
    if not 0 <= f.protocol_version < 16:
        raise ValueError("protocol_version must fit 4 bits")
    if f.endpoint_type not in ENDPOINT_NAMES:
        raise ValueError("endpoint_type must be Base(0)/IEM_RX(1)/Mic_TX(2)")
    if f.audio_fs_hz not in (48000, 96000):
        raise ValueError("audio_fs_hz must be 48000 or 96000")
    if f.lanes not in LANES_LOG2:
        raise ValueError("lanes must be 1, 2 or 4")
    if not 0 <= f.capability_mask < (1 << 16):
        raise ValueError("capability_mask must fit 16 bits")
    if not 0 <= f.tdd_phase < (1 << phase_bits):
        raise ValueError(f"tdd_phase must fit {phase_bits} bits")
    if not 0 <= f.frame_counter < (1 << fc_bits):
        raise ValueError(f"frame_counter must fit {fc_bits} bits")
    if not 1 <= len(f.audio_slots) <= LEX_MAX_SLOTS:
        raise ValueError(f"n_audio_slots must be 1..{LEX_MAX_SLOTS}")
    for s in f.audio_slots:
        if not 0 <= s < (1 << 24):
            raise ValueError("audio slot must fit 24 bits")
    if len(f.telemetry) > LEX_MAX_TELEM:
        raise ValueError(f"telemetry length must be <= {LEX_MAX_TELEM}")

    fs_mode = 0 if f.audio_fs_hz == 48000 else 1
    h = 0
    h = (h << 4) | f.protocol_version
    h = (h << 2) | f.endpoint_type
    h = (h << 1) | fs_mode
    h = (h << 2) | LANES_LOG2[f.lanes]
    h = (h << 3) | 0                      # reserved, transmitted zero
    h = (h << 16) | f.capability_mask
    h = (h << phase_bits) | f.tdd_phase
    h = (h << fc_bits) | f.frame_counter
    h = (h << 8) | len(f.audio_slots)
    h = (h << 8) | len(f.telemetry)
    body = h.to_bytes(hb // 8, "big")
    for s in f.audio_slots:
        body += s.to_bytes(3, "big")
    body += bytes(f.telemetry)
    c = crc16(body, crc)
    return LEX_PREAMBLE.to_bytes(2, "big") + body + c.to_bytes(2, "big")


def unpack_frame(data: bytes, crc: CrcConfig, phase_bits: int = 4, fc_bits: int = 24,
                 check_crc: bool = True) -> LexFrame:
    hb = _header_bits(phase_bits, fc_bits) // 8
    data = bytes(data)
    if len(data) < 2 + hb + 3 + 2:
        raise FrameError("length", f"runt frame: {len(data)} bytes")
    if int.from_bytes(data[:2], "big") != LEX_PREAMBLE:
        raise FrameError("preamble", "sync preamble mismatch")
    body, rx_crc = data[2:-2], int.from_bytes(data[-2:], "big")
    h = int.from_bytes(body[:hb], "big")
    tlen = h & 0xFF
    nslots = (h >> 8) & 0xFF
    fc = (h >> 16) & ((1 << fc_bits) - 1)
    phase = (h >> (16 + fc_bits)) & ((1 << phase_bits) - 1)
    cap = (h >> (16 + fc_bits + phase_bits)) & 0xFFFF
    top = h >> (32 + fc_bits + phase_bits)
    lanes_log2 = (top >> 3) & 0x3
    fs_mode = (top >> 5) & 0x1
    endpoint = (top >> 6) & 0x3
    version = (top >> 8) & 0xF
    if version != LEX_PROTOCOL_VERSION:
        raise FrameError("version", f"unsupported protocol_version {version}")
    if endpoint not in ENDPOINT_NAMES:
        raise FrameError("field", f"reserved endpoint_type {endpoint}")
    if lanes_log2 not in (0, 1, 2):
        raise FrameError("field", f"reserved lanes_log2 {lanes_log2}")
    if not 1 <= nslots <= LEX_MAX_SLOTS:
        raise FrameError("field", f"n_audio_slots {nslots} out of v1 range")
    expect = hb + 3 * nslots + tlen
    if len(body) != expect:
        raise FrameError("length", f"body {len(body)} B != header-declared {expect} B")
    if check_crc and crc16(body, crc) != rx_crc:
        raise FrameError("crc", "CRC-16 mismatch")
    audio = [int.from_bytes(body[hb + 3 * i: hb + 3 * i + 3], "big") for i in range(nslots)]
    return LexFrame(
        protocol_version=version,
        endpoint_type=endpoint,
        audio_fs_hz=FS_MODE_TO_HZ[fs_mode],
        lanes=(1, 2, 4)[lanes_log2],
        capability_mask=cap,
        tdd_phase=phase,
        frame_counter=fc,
        audio_slots=audio,
        telemetry=body[hb + 3 * nslots:],
    )


# ==========================================================================
# 4. Lane striping + bit-rate / latency calculator.
# ==========================================================================

def stripe_bits(data: bytes, lanes: int) -> np.ndarray:
    """Round-robin bit interleave: bit i -> lane i % lanes (MSB-first, zero-padded)."""
    if lanes not in LANES_LOG2:
        raise ValueError("lanes must be 1, 2 or 4")
    bits = np.unpackbits(np.frombuffer(data, dtype=np.uint8))
    n = int(math.ceil(len(bits) / lanes)) * lanes
    pad = np.zeros(n, dtype=np.uint8)
    pad[: len(bits)] = bits
    return pad.reshape(-1, lanes).T.copy()      # shape (lanes, ceil(nbits/lanes))


def unstripe_bits(lane_bits: np.ndarray, nbits: int) -> bytes:
    flat = lane_bits.T.reshape(-1)[:nbits]
    return np.packbits(flat).tobytes()


def link_budget_report(frame_bits: int, audio_fs_hz: int, lanes: int, line_mbps: float,
                       f_s_hz: float, superframe_us: float, frames_per_s: float,
                       total_fast_ms: float, limit_ms: float, fc_bits: int) -> dict:
    sample_period_us = 1e6 / audio_fs_hz
    clocks_per_sample = f_s_hz / audio_fs_hz
    samples_per_superframe = superframe_us * audio_fs_hz / 1e6
    aggregate_mbps = frame_bits * audio_fs_hz / 1e6
    per_lane_bits = int(math.ceil(frame_bits / lanes))
    ser_us = per_lane_bits / line_mbps                      # bits / (Mb/s) = us
    rt_us = 2.0 * ser_us
    required = None
    for L in (1, 2, 4):
        if aggregate_mbps <= L * line_mbps and math.ceil(frame_bits / L) / line_mbps <= sample_period_us:
            required = L
            break
    total_with_bridge = total_fast_ms + rt_us / 1000.0
    margin = limit_ms - total_with_bridge
    fits = ser_us <= sample_period_us
    return {
        "frame_bits": frame_bits,
        "audio_fs_hz": audio_fs_hz,
        "sample_period_us": sample_period_us,
        "clocks_per_sample": clocks_per_sample,
        "clocks_per_sample_integer": float(clocks_per_sample).is_integer(),
        "samples_per_superframe": samples_per_superframe,
        "samples_per_superframe_integer": float(samples_per_superframe).is_integer(),
        "aggregate_mbps": aggregate_mbps,
        "lanes": lanes,
        "line_mbps": line_mbps,
        "lane_capacity_mbps": lanes * line_mbps,
        "lane_utilization": aggregate_mbps / (lanes * line_mbps),
        "required_lanes": required,
        "per_lane_bits": per_lane_bits,
        "ser_latency_us": ser_us,
        "round_trip_us": rt_us,
        "fits_sample_period": fits,
        "total_fast_plus_bridge_ms": total_with_bridge,
        "margin_vs_limit_ms": margin,
        "frame_counter_wrap_s": (1 << fc_bits) / frames_per_s,
        "pass": bool(fits and margin >= 0.0 and required is not None and lanes >= required),
    }


# ==========================================================================
# 5. Pre-PCB Gate 1: I/O bank & LVDS_25 pair budget.
#    ALL package/peripheral numbers below are ASSUMPTIONS (budget placeholders,
#    configurable via dataclasses; verify against DS180/DS181/UG471 and vendor
#    datasheets before PCB).  Arithmetic on them is exact.
# ==========================================================================

@dataclass(frozen=True)
class Bank:
    name: str
    vcco_v: float
    io_total: int            # ASSUMPTION: user I/O pins in bank
    diff_pair_sites: int     # ASSUMPTION: IO_LxxP/N pair sites in bank


@dataclass(frozen=True)
class CommittedGroup:
    name: str
    se_pins: int
    diff_pairs: int
    vcco_v: float
    note: str


@dataclass(frozen=True)
class PackagePlan:
    package: str
    banks: tuple
    placement: dict          # committed group name -> bank name
    expansion_bank: str      # dedicated LVDS_25 HR bank for the open port


# ASSUMPTION: XC7A35T FTG256 = 170 user I/O, HR banks 14/15/34/35 (DS180/DS181
# to be confirmed).  Bank splits and pair-site counts are budget estimates.
A35T_FTG256_BANKS = (
    Bank("14", 2.5, 50, 24), Bank("15", 2.5, 50, 24),
    Bank("34", 3.3, 50, 24), Bank("35", 3.3, 20, 9),
)
# ASSUMPTION: XC7A35T CSG325 = 150 user I/O (task-stated example; verify DS181).
A35T_CSG325_BANKS = (
    Bank("14", 2.5, 50, 24), Bank("15", 2.5, 50, 24),
    Bank("34", 3.3, 25, 12), Bank("35", 3.3, 25, 12),
)
# ASSUMPTION: XC7Z020 CLG400 = 125 PL user I/O (banks 13/34/35), CLG484 = 200
# (banks 13/33/34/35).  PS MIO/DDR are NOT counted as PL user I/O.
Z020_CLG400_BANKS = (Bank("13", 3.3, 25, 12), Bank("34", 2.5, 50, 24), Bank("35", 2.5, 50, 24))
Z020_CLG484_BANKS = (Bank("13", 3.3, 50, 24), Bank("33", 3.3, 50, 24),
                     Bank("34", 2.5, 50, 24), Bank("35", 2.5, 50, 24))

# ASSUMPTION: AD9364 RX-only LVDS interface = 6 data pairs (12-bit DDR) +
# DATA_CLK + FB_CLK + RX_FRAME = 9 pairs; ctrl = SPI(4)+RESETB+ENABLE+TXNRX+GPO(2)
# = 9 SE @ VDD_INTERFACE 2.5 V.  Verify against AD9364 reference manual.
AD9364_RX_DATA = CommittedGroup("ad9364_data", 0, 9, 2.5, "LVDS 12-bit DDR + DATA_CLK/FB_CLK/RX_FRAME")
AD9364_CTRL = CommittedGroup("ad9364_ctrl", 9, 0, 2.5, "SPI4+RESETB+ENABLE+TXNRX+GPO2")
# ASSUMPTION: Mic AD9364 1R1T adds TX_FRAME -> 10 pairs.
AD9364_RXTX_DATA = CommittedGroup("ad9364_data", 0, 10, 2.5, "RX 9 pairs + TX_FRAME")
# ASSUMPTION: AD9361 2R2T LVDS = 6 data pairs (ch-interleaved DDR) + DATA_CLK +
# FB_CLK + RX_FRAME + TX_FRAME = 10 pairs; ctrl = SPI4+RESETB+ENABLE+TXNRX+SYNC_IN+GPO2.
AD9361_DATA = CommittedGroup("ad9361_data", 0, 10, 2.5, "2R2T LVDS 12-bit DDR + clks/frames")
AD9361_CTRL = CommittedGroup("ad9361_ctrl", 10, 0, 2.5, "SPI4+RESETB+ENABLE+TXNRX+SYNC_IN+GPO2")
# ASSUMPTION: ES9038Q2M I2S (BCLK/LRCK/DATA/MCLK=4) + I2C(2) + mute GPIO(1) = 7 SE.
ES9038 = CommittedGroup("es9038q2m", 7, 0, 3.3, "I2S4+I2C2+mute1 (I2C shared w/ BQ27441)")
# ASSUMPTION: PCM1865 I2S (BCLK/LRCK/DOUT=3) + SCKI(1) + SPI(4) + INT(1) = 9 SE.
PCM1865 = CommittedGroup("pcm1865", 9, 0, 3.3, "I2S3+SCKI1+SPI4+INT1")
# ASSUMPTION: SKY13351 SPDT control V1/V2 = 2 SE.
SKY13351 = CommittedGroup("sky13351", 2, 0, 3.3, "SPDT V1/V2")
# ASSUMPTION: nRF52840 UART4(HWFC)+SPI4(debug)+mesh_tx_enable(1, D §9.3 coex)+RESET+IRQ = 11 SE.
NRF52840 = CommittedGroup("nrf52840", 11, 0, 3.3, "UART4+SPI4+mesh_tx_enable+RESET+IRQ")
NRF52840_BASE = CommittedGroup("nrf52840", 7, 0, 3.3, "UART4+mesh_tx_enable+RESET+IRQ (no SPI)")
# ASSUMPTION: BQ27441 GPOUT(1) on shared I2C (IEM); own I2C(2)+GPOUT(1)=3 on mic.
BQ_IEM = CommittedGroup("bq27441", 1, 0, 3.3, "GPOUT (I2C shared w/ DAC)")
BQ_MIC = CommittedGroup("bq27441", 3, 0, 3.3, "I2C2+GPOUT")
# ASSUMPTION: OLED SPI4 + RESET1 = 5 SE.
OLED = CommittedGroup("oled", 5, 0, 3.3, "SPI4+RESET1")
CLK_SE = CommittedGroup("clk_se", 1, 0, 3.3, "SE clock input (MRCC/SRCC site)")
# ASSUMPTION: base Dante Broadway TDM (BCLK/FSYNC/DIN/DOUT=4) + MCLK(1) +
# host SPI(4) + IRQ + RESET = 10 SE (estimate; verify Broadway module datasheet).
BROADWAY = CommittedGroup("dante_broadway", 10, 0, 3.3, "TDM4+MCLK1+SPI4+IRQ+RESET (est.)")
# ASSUMPTION: base 40 MHz cleaner LVDS ref pair into bank 34; I2C(2) ctrl.
REFCLK_LVDS = CommittedGroup("refclk_lvds", 0, 1, 2.5, "40.000 MHz cleaner LVDS pair")
CLEANER_I2C = CommittedGroup("clk_cleaner_i2c", 2, 0, 3.3, "jitter-cleaner I2C")
PA_EN = CommittedGroup("pa_en", 1, 0, 3.3, "TQP7M9103 enable")
RF_SW_BASE = CommittedGroup("rf_sw", 2, 0, 3.3, "SAW/LNA bypass switch ctrl")
MISC_BASE = CommittedGroup("misc", 3, 0, 3.3, "LED2+PSU_PG")

IEM_GROUPS = (AD9364_RX_DATA, AD9364_CTRL, ES9038, SKY13351, NRF52840, BQ_IEM, OLED, CLK_SE)
MIC_GROUPS = (AD9364_RXTX_DATA, AD9364_CTRL, PCM1865, SKY13351, NRF52840, BQ_MIC, OLED, CLK_SE)
BASE_GROUPS = (AD9361_DATA, AD9361_CTRL, REFCLK_LVDS, BROADWAY, NRF52840_BASE,
               CLEANER_I2C, PA_EN, RF_SW_BASE, MISC_BASE)

IEM_PLACEMENT_FTG = {"ad9364_data": "14", "ad9364_ctrl": "14", "es9038q2m": "34",
                     "sky13351": "34", "nrf52840": "34", "bq27441": "34", "oled": "34", "clk_se": "34"}
# ASSUMPTION: CSG325 3.3V banks are 25 I/O each -> split nRF+OLED into bank 35.
IEM_PLACEMENT_CSG = {"ad9364_data": "14", "ad9364_ctrl": "14", "es9038q2m": "34",
                     "sky13351": "34", "nrf52840": "35", "bq27441": "34", "oled": "35", "clk_se": "34"}
MIC_PLACEMENT_FTG = {"ad9364_data": "14", "ad9364_ctrl": "14", "pcm1865": "34",
                     "sky13351": "34", "nrf52840": "34", "bq27441": "34", "oled": "34", "clk_se": "34"}
MIC_PLACEMENT_CSG = {"ad9364_data": "14", "ad9364_ctrl": "14", "pcm1865": "34",
                     "sky13351": "34", "nrf52840": "35", "bq27441": "34", "oled": "35", "clk_se": "34"}
BASE_PLACEMENT = {"ad9361_data": "34", "ad9361_ctrl": "34", "refclk_lvds": "34",
                  "dante_broadway": "13", "nrf52840": "13", "clk_cleaner_i2c": "13",
                  "pa_en": "13", "rf_sw": "13", "misc": "13"}

TARGET_PLANS = {
    "base_zynq7020": (
        PackagePlan("CLG400", Z020_CLG400_BANKS, BASE_PLACEMENT, "35"),
        PackagePlan("CLG484", Z020_CLG484_BANKS, BASE_PLACEMENT, "35"),
    ),
    "iem_artix35t": (
        PackagePlan("FTG256", A35T_FTG256_BANKS, IEM_PLACEMENT_FTG, "15"),
        PackagePlan("CSG325", A35T_CSG325_BANKS, IEM_PLACEMENT_CSG, "15"),
    ),
    "mic_artix35t": (
        PackagePlan("FTG256", A35T_FTG256_BANKS, MIC_PLACEMENT_FTG, "15"),
        PackagePlan("CSG325", A35T_CSG325_BANKS, MIC_PLACEMENT_CSG, "15"),
    ),
}
TARGET_GROUPS = {"base_zynq7020": BASE_GROUPS, "iem_artix35t": IEM_GROUPS, "mic_artix35t": MIC_GROUPS}


def expansion_pairs(lanes: int) -> int:
    """CLK + SYNC/FRAME + TX_DATA[lanes] + RX_DATA[lanes] + DETECT/FAULT."""
    return 2 * lanes + 3


def evaluate_pin_budget(plan: PackagePlan, groups, lanes: int) -> dict:
    used = {b.name: {"se": 0, "pairs": 0} for b in plan.banks}
    for g in groups:
        b = plan.placement[g.name]
        used[b]["se"] += g.se_pins
        used[b]["pairs"] += g.diff_pairs
    exp_pairs = expansion_pairs(lanes)
    used[plan.expansion_bank]["se"] += LEX_SIDEBAND_SE
    used[plan.expansion_bank]["pairs"] += exp_pairs

    banks_out, overflows, zero_margin = [], [], []
    tot_se = tot_pairs = tot_io = tot_sites = spare_lvds25 = 0
    for b in plan.banks:
        u = used[b.name]
        used_pins = u["se"] + 2 * u["pairs"]
        spare_se = b.io_total - used_pins
        spare_sites = b.diff_pair_sites - u["pairs"]
        spare_pairs = min(spare_sites, spare_se // 2)
        banks_out.append({
            "bank": b.name, "vcco_v": b.vcco_v, "io_total": b.io_total,
            "diff_pair_sites": b.diff_pair_sites,
            "used_se": u["se"], "used_pairs": u["pairs"], "used_pins": used_pins,
            "spare_se": spare_se, "spare_pair_sites": spare_sites,
            "spare_diff_pairs": spare_pairs,
            "is_expansion_bank": b.name == plan.expansion_bank,
        })
        if spare_se < 0:
            overflows.append(f"bank {b.name}: {used_pins} pins > {b.io_total} I/O ({-spare_se} over)")
        if spare_sites < 0:
            overflows.append(f"bank {b.name}: {u['pairs']} pairs > {b.diff_pair_sites} sites")
        if spare_se == 0:
            zero_margin.append(f"bank {b.name}: zero spare SE pins (no rework margin)")
        tot_se += u["se"]
        tot_pairs += u["pairs"]
        tot_io += b.io_total
        tot_sites += b.diff_pair_sites
        if b.vcco_v == 2.5:
            spare_lvds25 += spare_pairs
    return {
        "package": plan.package,
        "expansion_pairs": exp_pairs,
        "expansion_sideband_se": LEX_SIDEBAND_SE,
        "expansion_bank": plan.expansion_bank,
        "banks": banks_out,
        "total_io": tot_io,
        "total_used_pins": tot_se + 2 * tot_pairs,
        "spare_se_total": tot_io - (tot_se + 2 * tot_pairs),
        "spare_diff_pairs_total": tot_sites - tot_pairs,
        "spare_lvds25_pairs": spare_lvds25,
        "overflows": overflows,
        "zero_margin_warnings": zero_margin,
        "pass": not overflows,
    }


# ==========================================================================
# 6. Pre-PCB Gate 2a: LVDS incremental power + 18650 runtime delta.
# ==========================================================================

# ASSUMPTION: TIA/EIA-644-class driver 3.5 mA @ 2.5 V supply share = 8.75 mW per
# driven TX pair (task-stated budget model; NOT a datasheet number).
LVDS_DRIVER_MA = 3.5
LVDS_VCCO_V = 2.5
# ASSUMPTION: 350 mV VOD across 100 ohm termination -> 1.225 mW per RX pair.
LVDS_VOD_V = 0.35
# ASSUMPTION: external quad LVDS buffer/repeater IC: 10 mW quiescent each,
# 2 mW/channel dynamic; ESD TVS leakage ~0.01 mW total; optional digital
# isolator 2.5 mW/channel (diff pairs + sideband).
BUFFER_Q_MW = 10.0
BUFFER_CH_PER_IC = 4
BUFFER_DYN_MW_PER_CH = 2.0
ISOLATOR_MW_PER_CH = 2.5
ESD_LEAK_MW = 0.01
# ASSUMPTION: 3,500 mAh cell capacity is repo PROSE (A §2 "3,500 mAh 18650"),
# not a params/ number.  Nominal 3.6 V -> 12.6 Wh; usable fraction 0.85
# (cutoff + aging), DC-DC efficiency 0.90.  Replace with M3 power measurements.
CELL_MAH = 3500.0
CELL_V_NOM = 3.6
CELL_USABLE_FRACTION = 0.85
DCDC_EFF = 0.90
# ASSUMPTION: endpoint base-power placeholders pending M3 measurement.
BASE_POWER_MW = {"iem_artix35t": 1200.0, "mic_artix35t": 1000.0, "base_zynq7020": None}
# ASSUMPTION: 7-series HR LVDS_25 OSERDES ceiling ~1250 Mb/s (-1 grade); verify
# DS181/UG471.  Used only as a sanity flag on the requested line rate.
HR_LVDS25_MAX_MBPS = 1250.0


def power_report(lanes: int, base_mw, isolator: bool = True) -> dict:
    tx_pairs = lanes + 2                 # CLK, SYNC/FRAME, TX_DATA[lanes]
    rx_pairs = lanes + 1                 # RX_DATA[lanes], DETECT/FAULT (module->FPGA)
    diff_ch = tx_pairs + rx_pairs
    n_buf_ic = math.ceil(tx_pairs / BUFFER_CH_PER_IC) + math.ceil(rx_pairs / BUFFER_CH_PER_IC)
    p_fpga_tx = tx_pairs * LVDS_DRIVER_MA * LVDS_VCCO_V
    p_fpga_rx = rx_pairs * LVDS_DRIVER_MA * LVDS_VOD_V
    p_buf_q = n_buf_ic * BUFFER_Q_MW
    p_buf_dyn = diff_ch * BUFFER_DYN_MW_PER_CH
    p_iso = (diff_ch + LEX_SIDEBAND_SE) * ISOLATOR_MW_PER_CH if isolator else 0.0
    p_lvds = p_fpga_tx + p_fpga_rx + p_buf_q + p_buf_dyn + p_iso + ESD_LEAK_MW
    out = {
        "tx_pairs": tx_pairs, "rx_pairs": rx_pairs, "diff_channels": diff_ch,
        "buffer_ics": n_buf_ic, "isolator": isolator,
        "p_fpga_tx_mw": p_fpga_tx, "p_fpga_rx_term_mw": p_fpga_rx,
        "p_buffer_quiescent_mw": p_buf_q, "p_buffer_dynamic_mw": p_buf_dyn,
        "p_isolator_mw": p_iso, "p_esd_mw": ESD_LEAK_MW,
        "lvds_incremental_mw": p_lvds,
        "power_base_mw": base_mw,
        "cell_mah": CELL_MAH, "cell_v_nom": CELL_V_NOM,
        "cell_energy_wh": CELL_MAH * CELL_V_NOM / 1000.0,
        "cell_usable_fraction": CELL_USABLE_FRACTION, "dcdc_eff": DCDC_EFF,
    }
    if base_mw is None:                  # 1U base is mains-powered (A §2)
        out.update({"power_with_lvds_mw": None, "runtime_base_h": None,
                    "runtime_with_lvds_h": None, "runtime_delta_h": None,
                    "cell_current_added_ma": None, "battery_note": "mains-powered 1U; no cell"})
        return out
    usable_wh = CELL_MAH * CELL_V_NOM / 1000.0 * CELL_USABLE_FRACTION * DCDC_EFF
    p_total = base_mw + p_lvds
    rb = usable_wh / (base_mw / 1000.0)
    rw = usable_wh / (p_total / 1000.0)
    out.update({
        "power_with_lvds_mw": p_total,
        "runtime_base_h": rb,
        "runtime_with_lvds_h": rw,
        "runtime_delta_h": rw - rb,
        "cell_current_added_ma": p_lvds / (CELL_V_NOM * DCDC_EFF),
    })
    return out


# ==========================================================================
# 7. Pre-PCB Gate 2b: LVDS bit-clock harmonic coexistence screening.
#    Discrete-tone screen only (NOT an EMI simulation): final desense verdict
#    is M3 chamber-measured, mirroring the repo's measurement-gated style.
# ==========================================================================

# ASSUMPTION: 2.4 GHz ISM band edges (repo params only pin ctrl_band_ghz=2.4).
ISM_LOW_MHZ = 2400.0
ISM_HIGH_MHZ = 2483.5
# ASSUMPTION: scan harmonics up to 2.6 GHz (covers ISM upper edge + margin;
# higher-order harmonics are attenuated by finite edge rate).
HARMONIC_SCAN_MAX_MHZ = 2600.0


def harmonic_hits(f0_hz: float, bands: dict, scan_max_mhz: float = HARMONIC_SCAN_MAX_MHZ) -> list:
    kmax = int(math.floor(scan_max_mhz * 1e6 / f0_hz))
    if kmax < 1:
        return []
    k = np.arange(1, kmax + 1, dtype=np.int64)
    freqs_hz = k * f0_hz
    hits = []
    for name, (lo_mhz, hi_mhz) in bands.items():
        mask = (freqs_hz >= lo_mhz * 1e6) & (freqs_hz <= hi_mhz * 1e6)
        for kk, ff in zip(k[mask], freqs_hz[mask]):
            hits.append({"band": name, "k": int(kk), "freq_mhz": float(ff / 1e6)})
    return hits


def coex_report(line_mbps: float, uhf_low: float, uhf_high: float, wide_low: float,
                clock_ref_hz: float) -> dict:
    bands = {
        "uhf_active": (uhf_low, uhf_high),          # params RQ-14: 614..698 MHz
        "uhf_wide": (wide_low, uhf_high),           # params 27a low 470 .. 698 MHz
        "ism_24g": (ISM_LOW_MHZ, ISM_HIGH_MHZ),     # ASSUMPTION band edges
    }
    f_bit = line_mbps * 1e6
    fundamentals = [(f_bit, "sdr_bit_clk"), (f_bit / 2.0, "ddr_clk_nrz_fundamental")]
    hits = []
    for f0, label in fundamentals:
        for h in harmonic_hits(f0, bands):
            hits.append({"source": label, "fundamental_mhz": f0 / 1e6, **h})
    n_active = sum(h["band"] == "uhf_active" for h in hits)
    n_ism = sum(h["band"] == "ism_24g" for h in hits)
    n_wide = sum(h["band"] == "uhf_wide" for h in hits)
    verdict = "FAIL" if (n_active or n_ism) else ("WARN" if n_wide else "PASS")
    # Informational: the internal 40.000 MHz sync reference is NOT forwarded on
    # the LEX port (protocol carries tdd_phase/frame_counter instead), but its
    # harmonics are reported to motivate shielding/layout care (cf. RK-7).
    ref_hits = harmonic_hits(clock_ref_hz, bands)
    return {
        "line_mbps": line_mbps,
        "fundamentals_mhz": {"sdr_bit_clk": f_bit / 1e6, "ddr_clk_nrz": f_bit / 2e6},
        "bands_mhz": {k: list(v) for k, v in bands.items()},
        "hits": hits,
        "hits_uhf_active": n_active, "hits_ism": n_ism, "hits_uhf_wide": n_wide,
        "verdict": verdict,
        "sync_ref_40mhz_hits_informational": ref_hits,
        "line_rate_within_hr_lvds25": line_mbps <= HR_LVDS25_MAX_MBPS,
    }


# ==========================================================================
# 8. Report assembly, printing, JSON/CSV export, CLI.
# ==========================================================================

TARGET_ENDPOINT = {"base_zynq7020": ENDPOINT_BASE, "iem_artix35t": ENDPOINT_IEM_RX,
                   "mic_artix35t": ENDPOINT_MIC_TX}
TARGET_DEFAULT_SLOTS = {"base_zynq7020": 2, "iem_artix35t": 2, "mic_artix35t": 1}
TARGET_TOTAL_FAST = {"base_zynq7020": "total_iem_fast", "iem_artix35t": "total_iem_fast",
                     "mic_artix35t": "total_mic_fast"}
TARGET_ORDER = ("base_zynq7020", "iem_artix35t", "mic_artix35t")

CSV_COLUMNS = ["target", "package", "endpoint", "audio_fs_hz", "slots", "telemetry_bytes",
               "lanes", "line_mbps", "frame_bits", "aggregate_mbps", "lane_utilization_pct",
               "required_lanes", "ser_latency_us", "sample_period_us", "fits_sample_period",
               "round_trip_us", "total_fast_plus_bridge_ms", "margin_vs_limit_ms",
               "gate1_pin_pass", "spare_se_total", "spare_lvds25_pairs",
               "lvds_incremental_mw", "power_base_mw", "power_with_lvds_mw",
               "runtime_base_h", "runtime_with_lvds_h", "runtime_delta_h",
               "coex_verdict", "coex_hits_active", "coex_hits_ism", "overall_pass",
               "fallback_count"]


def _jsonable(obj):
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj


def build_report(args) -> dict:
    params_dir = Path(args.params_dir) if args.params_dir else ROOT / "params"
    par, warnings, fallback_count = load_required_params(params_dir)
    pv = {k: v["value"] for k, v in par.items()}
    crc = crc_config_from_params(par)
    phase_bits = int(pv["tdd_phase_bits"])
    fc_bits = int(pv["frame_counter_bits"])

    # Repo cross-checks (loud warnings, never silent).
    crosschecks = {}
    crosschecks["f_s_eq_200x_audio_fs"] = abs(pv["f_s"] - 200.0 * pv["audio_fs_hz"]) < 1e-6
    crosschecks["clock_ref_eq_audio_fs_x_2500_3"] = abs(pv["clock_ref_hz"] - pv["audio_fs_hz"] * 2500.0 / 3.0) < 1e-3
    crosschecks["superframe_x_frames_per_s_eq_1e6"] = abs(pv["superframe_us"] * pv["frames_per_s"] - 1e6) < 1e-6
    crosschecks["crc_check_value_0x29B1"] = crc16(b"123456789", crc) == int(pv["ctrl_crc_check"])
    crosschecks["v1_header_widths_4_24"] = (phase_bits == 4 and fc_bits == 24)
    for name, ok in crosschecks.items():
        if not ok:
            warnings.append(f"repo cross-check FAILED: {name}")
    if not crosschecks["v1_header_widths_4_24"]:
        raise ValueError("LEX v1 header layout is pinned to tdd_phase_bits=4 / frame_counter_bits=24; "
                         "a width change requires a protocol-version bump (new ECO)")

    targets = {}
    for tname in TARGET_ORDER:
        if args.target not in ("all", tname):
            continue
        endpoint = TARGET_ENDPOINT[tname]
        slots = args.slots if args.slots else TARGET_DEFAULT_SLOTS[tname]
        cap = CAP_AUDIO_48K | CAP_AUDIO_96K | CAP_TELEMETRY | CAP_TDD_SYNC | CAP_CRC16
        if endpoint != ENDPOINT_MIC_TX:
            cap |= CAP_CSI
        if endpoint == ENDPOINT_BASE:
            cap |= CAP_ISOLATED
        f = LexFrame(LEX_PROTOCOL_VERSION, endpoint, args.audio_fs, args.lanes, cap,
                     tdd_phase=0, frame_counter=0,
                     audio_slots=[(0x800000 + i) % (1 << 24) for i in range(slots)],
                     telemetry=bytes(range(args.telemetry_bytes)))
        wire = pack_frame(f, crc, phase_bits, fc_bits)
        rt = unpack_frame(wire, crc, phase_bits, fc_bits)
        selfcheck = (rt == f) and (pack_frame(rt, crc, phase_bits, fc_bits) == wire)
        if not selfcheck:
            warnings.append(f"{tname}: serializer self-check FAILED")
        lb = link_budget_report(len(wire) * 8, args.audio_fs, args.lanes, args.line_mbps,
                                pv["f_s"], pv["superframe_us"], pv["frames_per_s"],
                                pv[TARGET_TOTAL_FAST[tname]], pv["limit_ms"], fc_bits)
        pw = power_report(args.lanes, BASE_POWER_MW[tname], isolator=not args.no_isolator)
        cx = coex_report(args.line_mbps, pv["uhf_low_mhz"], pv["uhf_high_mhz"],
                         pv["imda_27a_low_mhz"], pv["clock_ref_hz"])
        pkgs = {}
        for plan in TARGET_PLANS[tname]:
            pb = evaluate_pin_budget(plan, TARGET_GROUPS[tname], args.lanes)
            overall = bool(pb["pass"] and lb["pass"] and selfcheck
                           and cx["verdict"] != "FAIL" and cx["line_rate_within_hr_lvds25"])
            pkgs[plan.package] = {"pin_budget": pb, "overall_pass": overall}
        targets[tname] = {
            "endpoint": ENDPOINT_NAMES[endpoint],
            "slots": slots, "telemetry_bytes": args.telemetry_bytes,
            "frame_bytes": len(wire), "frame_hex": wire.hex(),
            "serializer_selfcheck": selfcheck,
            "link_budget": lb, "power": pw, "coex": cx, "packages": pkgs,
        }

    sweep = {str(r): coex_report(float(r), pv["uhf_low_mhz"], pv["uhf_high_mhz"],
                                 pv["imda_27a_low_mhz"], pv["clock_ref_hz"])
             for r in (96, 192, 384)}
    return {
        "tool": "budget_lvds_expansion", "task": "Area 6 (Qwen Task 15)",
        "cli": {"target": args.target, "audio_fs": args.audio_fs, "lanes": args.lanes,
                "line_mbps": args.line_mbps, "telemetry_bytes": args.telemetry_bytes,
                "slots": args.slots, "no_isolator": args.no_isolator},
        "params": par, "fallback_count": fallback_count,
        "repo_crosschecks": crosschecks,
        "protocol": {
            "name": "LEX", "version": LEX_PROTOCOL_VERSION,
            "preamble_hex": f"0x{LEX_PREAMBLE:04X}",
            "header_bits": _header_bits(phase_bits, fc_bits),
            "tdd_phase_bits": phase_bits, "frame_counter_bits": fc_bits,
            "crc": {"poly": f"0x{crc.poly:04X}", "init": f"0x{crc.init:04X}",
                    "xorout": f"0x{crc.xorout:04X}", "refin": crc.refin, "refout": crc.refout},
            "max_slots": LEX_MAX_SLOTS, "sideband_se": LEX_SIDEBAND_SE,
        },
        "targets": targets,
        "coex_line_rate_sweep_mbps": sweep,
        "warnings": warnings,
    }


def print_report(rep: dict) -> None:
    print("Area 6 LVDS expansion budget (LEX v1)  —  pre-PCB Gates 1/2 + contract")
    print(f"  fallback_count={rep['fallback_count']}  "
          f"crosschecks={'OK' if all(rep['repo_crosschecks'].values()) else 'FAIL'}")
    pr = rep["protocol"]
    print(f"  LEX v{pr['version']} preamble={pr['preamble_hex']} header={pr['header_bits']}b "
          f"phase={pr['tdd_phase_bits']}b fc={pr['frame_counter_bits']}b "
          f"CRC poly={pr['crc']['poly']} init={pr['crc']['init']}")
    for tname, t in rep["targets"].items():
        lb, pw, cx = t["link_budget"], t["power"], t["coex"]
        print(f"\n[{tname}]  endpoint={t['endpoint']}  slots={t['slots']}  "
              f"telemetry={t['telemetry_bytes']}B  frame={t['frame_bytes']}B "
              f"({lb['frame_bits']}b)  selfcheck={'OK' if t['serializer_selfcheck'] else 'FAIL'}")
        print(f"  link: {lb['aggregate_mbps']:.3f} Mbps @ {lb['audio_fs_hz']} Hz, "
              f"{lb['lanes']} lane(s) x {lb['line_mbps']:g} Mbps "
              f"(util {lb['lane_utilization']*100:.2f}%, required {lb['required_lanes']}), "
              f"ser {lb['ser_latency_us']:.3f} us vs period {lb['sample_period_us']:.3f} us, "
              f"RT {lb['round_trip_us']:.3f} us")
        print(f"  latency: fast+bridge {lb['total_fast_plus_bridge_ms']:.4f} ms, "
              f"margin vs limit {lb['margin_vs_limit_ms']:.4f} ms, "
              f"fc wrap {lb['frame_counter_wrap_s']/3600:.3f} h  -> {'PASS' if lb['pass'] else 'FAIL'}")
        for pkg, p in t["packages"].items():
            pb = p["pin_budget"]
            print(f"  pins[{pkg}]: used {pb['total_used_pins']}/{pb['total_io']} "
                  f"(spare SE {pb['spare_se_total']}, spare LVDS_25 pairs {pb['spare_lvds25_pairs']}, "
                  f"expansion {pb['expansion_pairs']} pairs + {pb['expansion_sideband_se']} SE) "
                  f"-> {'PASS' if pb['pass'] else 'FAIL'}  overall={'PASS' if p['overall_pass'] else 'FAIL'}")
            for ov in pb["overflows"]:
                print(f"    OVERFLOW: {ov}")
            for zm in pb["zero_margin_warnings"]:
                print(f"    note: {zm}")
        if pw["power_base_mw"] is None:
            print(f"  power: LVDS incremental {pw['lvds_incremental_mw']:.2f} mW "
                  f"(TX {pw['tx_pairs']} / RX {pw['rx_pairs']} pairs, {pw['buffer_ics']} buffer ICs); mains-powered")
        else:
            print(f"  power: +{pw['lvds_incremental_mw']:.2f} mW -> {pw['power_with_lvds_mw']:.1f} mW total; "
                  f"runtime {pw['runtime_base_h']:.3f} h -> {pw['runtime_with_lvds_h']:.3f} h "
                  f"(delta {pw['runtime_delta_h']*60:.1f} min, +{pw['cell_current_added_ma']:.1f} mA from cell)")
        print(f"  coex @ {cx['line_mbps']:g} Mbps: {cx['verdict']} "
              f"(active-UHF hits {cx['hits_uhf_active']}, ISM hits {cx['hits_ism']}, "
              f"wide-UHF hits {cx['hits_uhf_wide']})")
        for h in cx["hits"][:6]:
            print(f"    hit: {h['source']} {h['fundamental_mhz']:g} MHz x{h['k']} = "
                  f"{h['freq_mhz']:.3f} MHz in {h['band']}")
    print("\n  line-rate coex sweep (active UHF / ISM / wide):")
    for r, c in rep["coex_line_rate_sweep_mbps"].items():
        print(f"    {r:>4} Mbps: {c['verdict']:4s}  ({c['hits_uhf_active']}/{c['hits_ism']}/{c['hits_uhf_wide']})")
    for w in rep["warnings"]:
        print(f"  WARNING: {w}", file=sys.stderr)


def write_csv(rep: dict, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_COLUMNS)
        w.writeheader()
        for tname, t in rep["targets"].items():
            lb, pw, cx = t["link_budget"], t["power"], t["coex"]
            for pkg, p in t["packages"].items():
                pb = p["pin_budget"]
                w.writerow({
                    "target": tname, "package": pkg, "endpoint": t["endpoint"],
                    "audio_fs_hz": lb["audio_fs_hz"], "slots": t["slots"],
                    "telemetry_bytes": t["telemetry_bytes"], "lanes": lb["lanes"],
                    "line_mbps": lb["line_mbps"], "frame_bits": lb["frame_bits"],
                    "aggregate_mbps": f"{lb['aggregate_mbps']:.6f}",
                    "lane_utilization_pct": f"{lb['lane_utilization']*100:.4f}",
                    "required_lanes": lb["required_lanes"],
                    "ser_latency_us": f"{lb['ser_latency_us']:.6f}",
                    "sample_period_us": f"{lb['sample_period_us']:.6f}",
                    "fits_sample_period": lb["fits_sample_period"],
                    "round_trip_us": f"{lb['round_trip_us']:.6f}",
                    "total_fast_plus_bridge_ms": f"{lb['total_fast_plus_bridge_ms']:.6f}",
                    "margin_vs_limit_ms": f"{lb['margin_vs_limit_ms']:.6f}",
                    "gate1_pin_pass": pb["pass"], "spare_se_total": pb["spare_se_total"],
                    "spare_lvds25_pairs": pb["spare_lvds25_pairs"],
                    "lvds_incremental_mw": f"{pw['lvds_incremental_mw']:.4f}",
                    "power_base_mw": pw["power_base_mw"],
                    "power_with_lvds_mw": pw["power_with_lvds_mw"],
                    "runtime_base_h": None if pw["runtime_base_h"] is None else f"{pw['runtime_base_h']:.6f}",
                    "runtime_with_lvds_h": None if pw["runtime_with_lvds_h"] is None else f"{pw['runtime_with_lvds_h']:.6f}",
                    "runtime_delta_h": None if pw["runtime_delta_h"] is None else f"{pw['runtime_delta_h']:.6f}",
                    "coex_verdict": cx["verdict"], "coex_hits_active": cx["hits_uhf_active"],
                    "coex_hits_ism": cx["hits_ism"], "overall_pass": p["overall_pass"],
                    "fallback_count": rep["fallback_count"],
                })


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Area 6 open LVDS expansion: LEX v1 serializer + "
                                             "Artix-7 35T / Zynq-7020 pin/power/coex budget (stdlib+numpy)")
    ap.add_argument("--target", choices=["all", "base_zynq7020", "iem_artix35t", "mic_artix35t"],
                    default="all")
    ap.add_argument("--audio-fs", type=int, choices=[48000, 96000], default=96000)
    ap.add_argument("--lanes", type=int, choices=[1, 2, 4], default=2)
    ap.add_argument("--line-mbps", type=float, default=384.0,
                    help="target LVDS line rate per data lane (default 384; 96/192 fail coex screen)")
    ap.add_argument("--telemetry-bytes", type=int, default=8, help="optional telemetry/CSI payload 0..255")
    ap.add_argument("--slots", type=int, default=None,
                    help="override 24-bit audio slots/frame (default: base 2, IEM 2, mic 1; max 32)")
    ap.add_argument("--no-isolator", action="store_true", help="omit digital-isolator power term")
    ap.add_argument("--params-dir", type=str, default=None)
    ap.add_argument("--out-json", type=str, default=None)
    ap.add_argument("--out-csv", type=str, default=None)
    ap.add_argument("--fail-on-gate", action="store_true", help="exit 2 if any target/package FAILs")
    ap.add_argument("--fail-on-fallback", action="store_true", help="exit 3 if fallback_count > 0")
    args = ap.parse_args(argv)
    if not 0 <= args.telemetry_bytes <= LEX_MAX_TELEM:
        ap.error("--telemetry-bytes must be 0..255")
    if args.slots is not None and not 1 <= args.slots <= LEX_MAX_SLOTS:
        ap.error(f"--slots must be 1..{LEX_MAX_SLOTS}")
    if args.line_mbps <= 0:
        ap.error("--line-mbps must be > 0")
    rep = build_report(args)
    print_report(rep)
    if args.out_json:
        p = Path(args.out_json)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(_jsonable(rep), indent=2) + "\n", encoding="utf-8")
        print(f"  wrote {args.out_json}")
    if args.out_csv:
        write_csv(rep, Path(args.out_csv))
        print(f"  wrote {args.out_csv}")
    if args.fail_on_fallback and rep["fallback_count"] > 0:
        return 3
    if args.fail_on_gate and any(not p["overall_pass"]
                                 for t in rep["targets"].values() for p in t["packages"].values()):
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
