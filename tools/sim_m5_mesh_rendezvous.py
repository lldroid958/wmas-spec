#!/usr/bin/env python3
"""M5 2.4 GHz control-plane mesh simulator (Area 5 + M5).

Covers the four normative M5 gates of ``spec/sections/e-verification.adoc`` §6:

* **A** deterministic ``Map 0`` (``ctrl_default_map_id``) split-brain fallback on
  epoch divergence / map conflict / mesh loss (D §6).
* **B** ``STATE_REQ`` / ``STATE_RESP`` rendezvous after total link loss (D §6),
  with frame-counter-exact activation so mesh jitter cannot move the hop (D §4).
* **C** ``m5_hop_delivery_pct`` hop-delivery reliability with bounded retries
  confined to ``mesh_tx_enable`` windows (D §9.3, ``params/coex_windows.yaml``).
* **D** ``d7_mesh_preload_lead_frames`` preload lead plus the D7 mic
  ``5.75 %`` vs ``51.75 %`` DL-RX duty-cycle trade-off (A §11, D §4).

Reuse: ``wmas_ref.coex_gating.mesh_tx_enable`` is imported and used for every
gating decision (never reimplemented).  Every numeric anchor is read from
``params/*.yaml`` by a strict flow-dict loader with **zero silent fallbacks**
(``fallback_count == 0``); a missing key or an unparseable line raises.

Anything the spec does not state is tagged ``# ASSUMPTION:`` at its definition
and echoed into the JSON / Markdown reports.  stdlib + numpy only.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import re
import struct
import sys
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_REF = os.path.join(ROOT, "reference")
if _REF not in sys.path:
    sys.path.insert(0, _REF)

from wmas_ref import coex_gating as cg  # noqa: E402  (reuse, do not reimplement)

mesh_tx_enable = cg.mesh_tx_enable

_PARAM_FILES = ("ctrl_plane.yaml", "coex_windows.yaml", "phy_numerology.yaml",
                "verif_gates.yaml")

REQUIRED_PARAMS = (
    "ctrl_default_map_id", "ctrl_epoch_bits", "ctrl_map_id_bits",
    "ctrl_activation_delta_bits", "ctrl_crc_bits", "ctrl_crc_poly",
    "ctrl_crc_init", "ctrl_crc_xorout", "ctrl_crc_refin", "ctrl_crc_refout",
    "ctrl_crc_check", "d7_mesh_preload_lead_frames", "remap_dwell_frames",
    "remap_cooldown_frames", "remap_dwell_ms", "remap_cooldown_ms",
    "dl_sync_start_sample", "dl_sync_end_sample", "dl_data_end_sample",
    "ul_sync_start_sample", "ul_data_end_sample", "coex_mic_rx_samples",
    "coex_beltpack_rx_samples", "coex_base_rx_samples", "coex_mic_duty_pct",
    "coex_mic_ext_duty_pct", "d7_mesh_preload_lead_ms", "f_s",
    "superframe_samples", "superframe_us", "frames_per_s", "coex_setup_samples",
    "n_pairs_nominal", "n_mics", "m5_hop_delivery_pct",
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
# CRC-16-CCITT-FALSE (D §2) - parameters from params/ctrl_plane.yaml.
# ===========================================================================
def _crc16_table(poly: int) -> Tuple[int, ...]:
    tbl = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
        tbl.append(crc)
    return tuple(tbl)


class MeshCrc:
    """MSB-first CRC-16 used to gate every mesh PDU (poly/init/xorout from params)."""

    def __init__(self, poly: int, init: int, xorout: int,
                 refin: bool, refout: bool, check: int):
        if refin or refout:
            raise ValueError("mesh CRC model only supports refin=refout=false (D §2)")
        self.poly, self.init, self.xorout = int(poly), int(init), int(xorout)
        self.table = _crc16_table(self.poly)
        got = self.compute(b"123456789")
        if got != int(check):
            raise ValueError(f"CRC-16 self-check failed: 0x{got:04X} != 0x{int(check):04X}")
        self.check = int(check)

    @classmethod
    def from_params(cls, p: ParamStore) -> "MeshCrc":
        return cls(int(p.get("ctrl_crc_poly")), int(p.get("ctrl_crc_init")),
                   int(p.get("ctrl_crc_xorout")), bool(p.get("ctrl_crc_refin")),
                   bool(p.get("ctrl_crc_refout")), int(p.get("ctrl_crc_check")))

    def compute(self, data: bytes) -> int:
        crc = self.init
        for b in data:
            crc = ((crc << 8) & 0xFFFF) ^ self.table[((crc >> 8) ^ b) & 0xFF]
        return crc ^ self.xorout

    def append(self, payload: bytes) -> bytes:
        return payload + struct.pack(">H", self.compute(payload))

    def verify(self, frame: bytes) -> bool:
        if len(frame) < 2:
            return False
        return self.compute(frame[:-2]) == int.from_bytes(frame[-2:], "big")


# ---- mesh PDU payloads (byte-exact; airtime derived from these lengths) ----
MSG_HOP_ANNOUNCE = 0x01
MSG_ACK = 0x02
MSG_STATE_REQ = 0x03
MSG_STATE_RESP = 0x04
MSG_KEEPALIVE = 0x05


def pack_hop_announce(seq: int, epoch: int, next_epoch: int, map_id: int,
                      activation_delta: int, target_frame: int) -> bytes:
    return struct.pack(">BBBBHHI", MSG_HOP_ANNOUNCE, epoch, next_epoch, map_id,
                       seq & 0xFFFF, activation_delta & 0xFFFF, target_frame & 0xFFFFFFFF)


def pack_ack(seq: int) -> bytes:
    return struct.pack(">BH", MSG_ACK, seq & 0xFFFF)


def pack_state_req(seq: int, node_id: int, last_epoch: int) -> bytes:
    return struct.pack(">BHBB", MSG_STATE_REQ, seq & 0xFFFF, node_id & 0xFF, last_epoch & 0xFF)


def pack_state_resp(epoch: int, active_map: int, next_epoch: int, next_map: int,
                    activation_delta: int, target_frame: int) -> bytes:
    return struct.pack(">BBBBBHHI", MSG_STATE_RESP, epoch, active_map, next_epoch,
                       next_map, activation_delta & 0xFFFF, 0, target_frame & 0xFFFFFFFF)


def pack_keepalive(epoch: int, active_map: int, seq: int) -> bytes:
    return struct.pack(">BBBH", MSG_KEEPALIVE, epoch, active_map, seq & 0xFFFF)


PAYLOAD_BYTES = {
    "hop_announce": len(pack_hop_announce(0, 0, 0, 0, 0, 0)),
    "ack": len(pack_ack(0)),
    "state_req": len(pack_state_req(0, 0, 0)),
    "state_resp": len(pack_state_resp(0, 0, 0, 0, 0, 0)),
    "keepalive": len(pack_keepalive(0, 0, 0)),
}


# ===========================================================================
# Mesh PHY / protocol assumptions and the repo-derived configuration.
# ===========================================================================
@dataclass(frozen=True)
class MeshPhy:
    # ASSUMPTION: 2.4 GHz mesh PHY = 2 Mbit/s GFSK (BLE-2M-like); the spec fixes
    # no mesh air-interface rate (D §4 only fixes the 50 ms preload lead).
    rate_mbps: float = 2.0
    # ASSUMPTION: BLE-2M-like framing: 2 B preamble + 4 B access address +
    # 2 B PDU header ahead of the payload; CRC-16 width comes from ctrl_crc_bits.
    preamble_bytes: int = 2
    access_addr_bytes: int = 4
    pdu_header_bytes: int = 2
    crc_bytes: int = 2
    # ASSUMPTION: 150 us inter-frame spacing between DATA and ACK (BLE T_IFS).
    ifs_us: float = 150.0
    # ASSUMPTION: bounded hop-announcement ARQ budget = 4 attempts (1 + 3 retries).
    max_attempts: int = 4
    # ASSUMPTION: truncated-exponential retry backoff 2..16 frames + 0..3 jitter.
    backoff_base_frames: int = 2
    backoff_cap_frames: int = 16
    backoff_jitter_frames: int = 4
    # ASSUMPTION: coordinator releases the preload 40 frames (20 ms) before the
    # D7 lead deadline so retries do not eat into the 100-frame preload lead.
    preload_margin_frames: int = 40
    # ASSUMPTION: STATE_REQ rendezvous is persistent but bounded to 64 attempts.
    rendezvous_max_attempts: int = 64

    def overhead_bytes(self) -> int:
        return self.preamble_bytes + self.access_addr_bytes + self.pdu_header_bytes + self.crc_bytes

    def bits(self, payload_bytes: int) -> int:
        return 8 * (self.overhead_bytes() + payload_bytes)

    def airtime_samples(self, payload_bytes: int, f_s: int) -> int:
        return int(math.ceil(self.bits(payload_bytes) * f_s / (self.rate_mbps * 1e6)))

    def ifs_samples(self, f_s: int) -> int:
        return int(math.ceil(self.ifs_us * 1e-6 * f_s))


@dataclass
class MeshConfig:
    f_s: int
    S: int
    frames_per_s: int
    frame_ms: float
    setup_samples: int
    default_map_id: int
    epoch_mod: int
    map_mod: int
    delta_max: int
    lead_frames: int
    lead_ms: float
    map0_dwell_frames: int
    cooldown_frames: int
    hop_gate_pct: float
    n_beltpacks: int
    n_mics: int
    mic_duty_pct: float
    mic_ext_duty_pct: float
    # ASSUMPTION: mesh-loss timeout = 20 frames (10 ms) without a valid mesh PDU
    # before the deterministic Map 0 fallback fires (D §6 states no timer).
    loss_timeout_frames: int = 20
    # ASSUMPTION: coordinator keepalive cadence 10 frames (5 ms), < loss timeout.
    keepalive_frames: int = 10
    # ASSUMPTION: a rolling 4-bit epoch may advance at most 2 counts per accepted
    # announcement; anything else is treated as split-brain epoch divergence.
    epoch_forward_window: int = 2
    # ASSUMPTION: a STATE_RESP must arrive >= 4 frames before target_frame to be
    # applied; later responses defer to the next epoch (never a late hop).
    min_apply_lead_frames: int = 4
    # ASSUMPTION: rendezvous must complete within 100 frames (50 ms) of link restore.
    rendezvous_deadline_frames: int = 100
    # ASSUMPTION: coordinator polls endpoints round-robin, 1 frame apart, so
    # STATE_REQ exchanges never collide on the single coordinator radio.
    rendezvous_stagger_frames: int = 1
    fallback_count: int = 0


def build_config(p: ParamStore) -> MeshConfig:
    fps = int(p.get("frames_per_s"))
    S = int(p.get("superframe_samples"))
    frame_ms = float(p.get("superframe_us")) / 1000.0
    if abs(fps * frame_ms / 1000.0 - 1.0) > 1e-9:
        raise ValueError("frames_per_s and superframe_us disagree (params defect)")
    lead = int(p.get("d7_mesh_preload_lead_frames"))
    lead_ms = lead * 1000.0 / fps
    if abs(lead_ms - float(p.get("d7_mesh_preload_lead_ms"))) > 1e-9:
        raise ValueError("d7_mesh_preload_lead_frames/ms disagree (params defect)")
    dwell = int(p.get("remap_dwell_frames"))
    cool = int(p.get("remap_cooldown_frames"))
    if abs(dwell * 1000.0 / fps - float(p.get("remap_dwell_ms"))) > 1e-9:
        raise ValueError("remap_dwell_frames/ms disagree (params defect)")
    if abs(cool * 1000.0 / fps - float(p.get("remap_cooldown_ms"))) > 1e-9:
        raise ValueError("remap_cooldown_frames/ms disagree (params defect)")
    return MeshConfig(
        f_s=int(p.get("f_s")), S=S, frames_per_s=fps, frame_ms=frame_ms,
        setup_samples=int(p.get("coex_setup_samples")),
        default_map_id=int(p.get("ctrl_default_map_id")),
        epoch_mod=1 << int(p.get("ctrl_epoch_bits")),
        map_mod=1 << int(p.get("ctrl_map_id_bits")),
        delta_max=(1 << int(p.get("ctrl_activation_delta_bits"))) - 1,
        lead_frames=lead, lead_ms=lead_ms,
        map0_dwell_frames=dwell, cooldown_frames=cool,
        hop_gate_pct=float(p.get("m5_hop_delivery_pct")),
        n_beltpacks=int(p.get("n_pairs_nominal")), n_mics=int(p.get("n_mics")),
        mic_duty_pct=float(p.get("coex_mic_duty_pct")),
        mic_ext_duty_pct=float(p.get("coex_mic_ext_duty_pct")),
        fallback_count=p.fallback_count)


# ===========================================================================
# Gating: everything goes through wmas_ref.coex_gating.mesh_tx_enable.
# ===========================================================================
BASE_KEY = ("base", "baseline")
DEVICE_CLASSES = (("beltpack", "baseline"), ("mic", "baseline"), ("mic", "extended_rx"))
DEVICE_KEYS = (BASE_KEY,) + DEVICE_CLASSES


def _window_all_true(enabled: np.ndarray, length: int) -> np.ndarray:
    """ok[i] == True iff every sample of the circular window [i, i+length) is enabled."""
    S = enabled.size
    if not 0 < length <= S:
        raise ValueError(f"window length {length} out of range for superframe {S}")
    ext = np.concatenate([enabled, enabled]).astype(np.int32)
    c = np.concatenate([[0], np.cumsum(ext)])
    return (c[length:length + S] - c[0:S]) == length


class GatingModel:
    """Exhaustive per-sample mesh_tx_enable tables + params/reference cross-check."""

    def __init__(self, p: ParamStore):
        self.S = int(p.get("superframe_samples"))
        if cg.SUPERFRAME_SAMPLES != self.S:
            raise ValueError("coex_gating.SUPERFRAME_SAMPLES != params superframe_samples")
        if cg.SETUP_MARGIN_SAMPLES != int(p.get("coex_setup_samples")):
            raise ValueError("coex_gating.SETUP_MARGIN_SAMPLES != params coex_setup_samples")
        d0 = int(p.get("dl_sync_start_sample"))
        d1 = int(p.get("dl_sync_end_sample"))
        d2 = int(p.get("dl_data_end_sample"))
        u0 = int(p.get("ul_sync_start_sample"))
        u1 = int(p.get("ul_data_end_sample"))
        self.windows = {
            ("beltpack", "baseline"): (d0, d2),
            ("beltpack", "extended_rx"): (d0, d2),
            ("mic", "baseline"): (d0, d1),
            ("mic", "extended_rx"): (d0, d2),
            ("base", "baseline"): (u0, u1),
            ("base", "extended_rx"): (u0, u1),
        }
        for k, v in self.windows.items():
            if tuple(cg.UHF_RX_WINDOWS[k]) != v:
                raise ValueError(f"params vs reference UHF RX window mismatch for {k}: "
                                 f"{v} vs {cg.UHF_RX_WINDOWS[k]}")
        self._enabled = {
            k: np.array([cg.mesh_tx_enable(ph, k[1], k[0]) for ph in range(self.S)], dtype=bool)
            for k in DEVICE_KEYS
        }
        self.rx_samples_check = {
            ("beltpack", "baseline"): int(p.get("coex_beltpack_rx_samples")),
            ("mic", "baseline"): int(p.get("coex_mic_rx_samples")),
            ("base", "baseline"): int(p.get("coex_base_rx_samples")),
        }
        for k, want in self.rx_samples_check.items():
            lo, hi = self.windows[k]
            if hi - lo + 1 != want:
                raise ValueError(f"coex rx_samples param mismatch for {k}")

    def enabled(self, key: Tuple[str, str]) -> np.ndarray:
        return self._enabled[key]

    def tx_enable_pct(self, key: Tuple[str, str]) -> float:
        return 100.0 * float(self._enabled[key].mean())

    def rx_duty_pct(self, key: Tuple[str, str]) -> float:
        lo, hi = self.windows[key]
        return 100.0 * (hi - lo + 1) / self.S

    def longest_tx_run(self, key: Tuple[str, str]) -> int:
        en = self._enabled[key]
        if bool(en.all()):
            return self.S
        doubled = np.concatenate([en, en])
        best = run = 0
        for v in doubled:
            run = run + 1 if v else 0
            best = max(best, run)
        return int(min(best, self.S))


class ExchangeSchedule:
    """Feasible start phases for a two-way mesh exchange under TX blanking.

    The first PDU must fit entirely inside the *transmitter's* mesh_tx_enable
    window; the reply must fit entirely inside the *responder's* window, starting
    ``first + ifs`` samples later.  ASSUMPTION: link-layer ARQ requires both
    directions, so both ends' blanking windows constrain the exchange.
    """

    def __init__(self, gating: GatingModel, tx_key, rx_key,
                 first_samples: int, second_samples: int, ifs_samples: int,
                 label: str = ""):
        self.S = gating.S
        self.tx, self.rx = tx_key, rx_key
        self.first, self.second, self.ifs = first_samples, second_samples, ifs_samples
        self.span = first_samples + ifs_samples + second_samples
        self.label = label
        if self.span > self.S:
            raise ValueError(f"{label}: exchange span {self.span} exceeds superframe {self.S}")
        a = _window_all_true(gating.enabled(tx_key), first_samples)
        b = _window_all_true(gating.enabled(rx_key), second_samples)
        idx = (np.arange(self.S) + first_samples + ifs_samples) % self.S
        self.phases: List[int] = [int(x) for x in np.flatnonzero(a & b[idx])]
        if not self.phases:
            raise ValueError(f"{label}: no feasible exchange start phase under mesh_tx_enable")

    @property
    def feasible_pct(self) -> float:
        return 100.0 * len(self.phases) / self.S

    def next_start(self, t: int) -> int:
        """Earliest absolute sample index >= t at which the exchange can start."""
        f, ph = divmod(int(t), self.S)
        i = bisect.bisect_left(self.phases, ph)
        if i < len(self.phases):
            return f * self.S + self.phases[i]
        return (f + 1) * self.S + self.phases[0]


def build_schedules(gating: GatingModel, phy: MeshPhy, cfg: MeshConfig) -> Dict[str, dict]:
    ifs = phy.ifs_samples(cfg.f_s)
    ann = phy.airtime_samples(PAYLOAD_BYTES["hop_announce"], cfg.f_s)
    ack = phy.airtime_samples(PAYLOAD_BYTES["ack"], cfg.f_s)
    req = phy.airtime_samples(PAYLOAD_BYTES["state_req"], cfg.f_s)
    resp = phy.airtime_samples(PAYLOAD_BYTES["state_resp"], cfg.f_s)
    fwd = {k: ExchangeSchedule(gating, BASE_KEY, k, ann, ack, ifs, f"hop->{k[0]}/{k[1]}")
           for k in DEVICE_CLASSES}
    rev = {k: ExchangeSchedule(gating, k, BASE_KEY, req, resp, ifs, f"req->{k[0]}/{k[1]}")
           for k in DEVICE_CLASSES}
    return {"fwd": fwd, "rev": rev,
            "samples": {"hop_announce": ann, "ack": ack, "state_req": req,
                        "state_resp": resp, "ifs": ifs}}


# ===========================================================================
# 2.4 GHz packet-error channel.
# ===========================================================================
@dataclass(frozen=True)
class ChannelModel:
    """Gilbert-Elliott burst channel (``kind='ge'``) or i.i.d. PER (``kind='iid'``)."""
    name: str
    kind: str
    per_good: float
    per_bad: float
    bad_duty: float
    mean_bad_frames: float

    @property
    def p_bg(self) -> float:
        return 1.0 / self.mean_bad_frames if self.kind == "ge" else 0.0

    @property
    def p_gb(self) -> float:
        if self.kind != "ge":
            return 0.0
        return self.bad_duty * self.p_bg / (1.0 - self.bad_duty)

    def mean_per(self) -> float:
        return (1.0 - self.bad_duty) * self.per_good + self.bad_duty * self.per_bad

    def initial(self, rng) -> int:
        return 1 if rng.random() < self.bad_duty else 0

    def step(self, state: int, frames: int, rng) -> int:
        if self.kind != "ge":
            return 0
        p_gb, p_bg = self.p_gb, self.p_bg
        for _ in range(int(frames)):
            if state == 0:
                if rng.random() < p_gb:
                    state = 1
            elif rng.random() < p_bg:
                state = 0
        return state

    def per(self, state: int) -> float:
        return self.per_bad if state else self.per_good

    def handshake_success(self, bit_ratio: float) -> float:
        """P(DATA ok AND reply ok) for one attempt at the good-state PER."""
        return (1.0 - self.per_good) ** (1.0 + bit_ratio)

    def analytic_iid_delivery_pct(self, attempts: int, bit_ratio: float) -> Optional[float]:
        """Closed form 1-(1-q)^R with q the two-way handshake success probability."""
        if self.kind != "iid":
            return None
        q = self.handshake_success(bit_ratio)
        return 100.0 * (1.0 - (1.0 - q) ** attempts)


# ASSUMPTION: nominal 2.4 GHz mesh PER ~0.2 % in the clear with 1 % Wi-Fi burst
# occupancy at 35 % PER during a 2 ms burst (mean 4 frames).  No mesh PER is
# specified in params/; M5 bench measurement replaces these.
REGIME_NOMINAL = ChannelModel("nominal", "ge", 0.002, 0.35, 0.01, 4.0)
# ASSUMPTION: congested venue - 5 % background PER, 10 % occupancy of 10-frame
# (5 ms) 50 % PER bursts.  Marginal regime, expected to miss the 99.9 % gate.
REGIME_CONGESTED = ChannelModel("congested", "ge", 0.05, 0.50, 0.10, 10.0)
# ASSUMPTION: jammed stress - 50 % duty of 20 ms bursts at 85 % PER on top of
# 15 % background PER.  Negative control: MUST fail the M5 gate.
REGIME_JAMMED = ChannelModel("jammed_stress", "ge", 0.15, 0.85, 0.50, 40.0)
# ASSUMPTION: i.i.d. 60 % PER stress used as an analytic cross-check of the
# Monte Carlo (closed form 1 - (1-q)^R).
REGIME_STRESS_IID = ChannelModel("stress_iid", "iid", 0.60, 0.60, 0.0, 1.0)
REGIMES = (REGIME_NOMINAL, REGIME_CONGESTED, REGIME_JAMMED, REGIME_STRESS_IID)


def _ack_bit_ratio(phy: MeshPhy) -> float:
    return phy.bits(PAYLOAD_BYTES["ack"]) / phy.bits(PAYLOAD_BYTES["hop_announce"])


def backoff_frames(phy: MeshPhy, attempt: int, rng) -> int:
    base = min(phy.backoff_base_frames + attempt, phy.backoff_cap_frames)
    return int(base + rng.integers(0, phy.backoff_jitter_frames))


# ===========================================================================
# Exchange engines.
# ===========================================================================
def simulate_announcement(rng, sched: ExchangeSchedule, chan: ChannelModel,
                          phy: MeshPhy, crc: MeshCrc, cfg: MeshConfig,
                          target_frame: int, lead_frames: int, margin_frames: int,
                          seq: int = 0, epoch: int = 1, next_epoch: int = 2,
                          map_id: int = 1, max_attempts: Optional[int] = None,
                          trace: bool = False) -> dict:
    """One hop announcement with bounded ARQ inside mesh_tx_enable windows.

    Delivery is counted only when the coordinator receives the ACK before the
    activation frame; ``lead_ok`` additionally requires the D7 preload lead.
    """
    attempts_cap = phy.max_attempts if max_attempts is None else int(max_attempts)
    release_frame = target_frame - lead_frames - margin_frames
    deadline = target_frame * cfg.S
    state = chan.initial(rng)
    last_frame = release_frame
    delta = max(0, min(cfg.delta_max, lead_frames + margin_frames))
    payload = pack_hop_announce(seq, epoch, next_epoch, map_id, delta, target_frame)
    frame_bytes = crc.append(payload)
    bit_ratio = _ack_bit_ratio(phy)
    node_rx_frame = None
    ack_frame = None
    attempts = 0
    reason = "retries_exhausted"
    tr: List[tuple] = []
    t = release_frame * cfg.S
    for k in range(attempts_cap):
        start = sched.next_start(t)
        end = start + sched.span
        if end > deadline:
            reason = "deadline"
            break
        attempts += 1
        f = start // cfg.S
        state = chan.step(state, f - last_frame, rng)
        last_frame = f
        per = chan.per(state)
        # ASSUMPTION: independent bit errors within a PDU, so the shorter ACK
        # scales as 1-(1-PER_data)^(bits_ack/bits_data).
        per_ack = 1.0 - (1.0 - per) ** bit_ratio
        data_ok = bool(rng.random() >= per)
        rx = frame_bytes
        if not data_ok:
            ba = bytearray(frame_bytes)
            bit = int(rng.integers(0, 8 * len(ba)))
            ba[bit // 8] ^= (1 << (bit % 8))
            rx = bytes(ba)
        crc_ok = crc.verify(rx)
        if crc_ok != data_ok:
            raise AssertionError("CRC-16 must detect every injected single-bit error")
        ack_ok = False
        if crc_ok:
            if node_rx_frame is None:
                node_rx_frame = (start + sched.first) // cfg.S
            ack_ok = bool(rng.random() >= per_ack)
        if trace:
            tr.append((int(start), int(end), bool(crc_ok), bool(ack_ok)))
        if ack_ok:
            ack_frame = (end - 1) // cfg.S
            reason = "delivered"
            break
        t = end + backoff_frames(phy, k, rng) * cfg.S
    delivered = ack_frame is not None
    return {
        "delivered": delivered,
        "ack_frame": ack_frame,
        "node_rx_frame": node_rx_frame,
        "attempts": attempts,
        "reason": reason,
        "lead_ok": bool(delivered and ack_frame <= target_frame - lead_frames),
        "lead_frames_actual": (target_frame - ack_frame) if delivered else None,
        "latency_frames": (ack_frame - release_frame) if delivered else None,
        "release_frame": release_frame,
        "target_frame": target_frame,
        "trace": tr,
    }


def simulate_rendezvous(rng, sched: ExchangeSchedule, chan: ChannelModel,
                        phy: MeshPhy, cfg: MeshConfig, start_frame: int,
                        link_up_frame: int,
                        max_attempts: Optional[int] = None) -> dict:
    """STATE_REQ / STATE_RESP retry loop; returns the frame the RESP lands."""
    cap = phy.rendezvous_max_attempts if max_attempts is None else int(max_attempts)
    state = chan.initial(rng)
    last = start_frame
    t = start_frame * cfg.S
    bit_ratio = phy.bits(PAYLOAD_BYTES["state_resp"]) / phy.bits(PAYLOAD_BYTES["state_req"])
    for k in range(cap):
        start = sched.next_start(t)
        end = start + sched.span
        f = start // cfg.S
        state = chan.step(state, f - last, rng)
        last = f
        ok = False
        if f >= link_up_frame:
            per = chan.per(state)
            per_resp = 1.0 - (1.0 - per) ** bit_ratio
            ok = bool(rng.random() >= per) and bool(rng.random() >= per_resp)
        if ok:
            return {"ok": True, "frame": (end - 1) // cfg.S, "attempts": k + 1}
        t = end + backoff_frames(phy, k, rng) * cfg.S
    return {"ok": False, "frame": None, "attempts": cap}


# ===========================================================================
# Endpoint control-plane state machine (D §4 / §6).
# ===========================================================================
class MeshNode:
    """Epoch/map mirror + deterministic Map 0 fallback + rendezvous recovery.

    Model rules (D §6 fixes the *what*, not the timers; timers are ASSUMPTIONs
    or reuse remap_dwell_frames / remap_cooldown_frames):

    * loss of valid mesh PDUs for > ``loss_timeout_frames`` -> Map 0 fallback;
    * same-epoch map conflict or out-of-window epoch jump -> immediate Map 0;
    * while in Map 0 only a STATE_RESP re-synchronises the node (D §6);
    * Map 0 is held for >= ``remap_dwell_frames`` before the rendezvoused map
      is executed (mirrors T_dwell, D §3.3);
    * after an executed activation, further activations are inhibited for
      ``remap_cooldown_frames`` (mirrors T_cooldown anti-ping-pong, D §3.3);
    * pending activations execute exactly at target_frame off the DL-sync frame
      counter, so mesh jitter cannot move the hop instant (D §4).
    """

    def __init__(self, node_id: int, key: Tuple[str, str], cfg: MeshConfig,
                 epoch: int, map_id: int):
        self.id = node_id
        self.key = key
        self.cfg = cfg
        self.epoch = epoch
        self.map_id = map_id
        self.synced_map = map_id
        self.state = "sync"
        self.pending: Optional[dict] = None
        self.last_ok = 0
        self.fallback_frame: Optional[int] = None
        self.holdoff_until = -1
        self.cooldown_until = -1
        self.fallbacks = 0
        self.deferrals = 0
        self.events: List[dict] = []

    def log(self, frame: int, event: str, **kw) -> None:
        self.events.append({"frame": int(frame), "node": self.id, "event": event, **kw})

    def _fallback(self, frame: int, cause: str) -> None:
        if self.state == "map0":
            return
        self.state = "map0"
        self.fallback_frame = frame
        self.map_id = self.cfg.default_map_id
        self.synced_map = self.cfg.default_map_id
        self.pending = None
        self.holdoff_until = frame + self.cfg.map0_dwell_frames
        self.fallbacks += 1
        self.log(frame, "map0_fallback", cause=cause, map_id=self.map_id)

    def rx_keepalive(self, frame: int, msg: dict) -> None:
        # Keepalive is liveness only: it never mutates epoch/map state.
        if self.state == "sync":
            self.last_ok = frame

    def rx_announce(self, frame: int, msg: dict) -> None:
        if self.state != "sync":
            self.log(frame, "announce_ignored_map0")
            return
        delta = (msg["epoch"] - self.epoch) % self.cfg.epoch_mod
        if delta == 0:
            expected = (self.pending["map_id"]
                        if self.pending and self.pending["epoch"] == msg["epoch"]
                        else self.map_id)
            if msg["map_id"] != expected:
                self._fallback(frame, "map_conflict_same_epoch")
                return
            self.last_ok = frame
            return
        if delta <= self.cfg.epoch_forward_window:
            self.epoch = msg["epoch"]
            self.last_ok = frame
            self.pending = {"target_frame": msg["target_frame"],
                            "map_id": msg["map_id"], "epoch": msg["epoch"]}
            self.log(frame, "preload_accept", target_frame=msg["target_frame"],
                     map_id=msg["map_id"], epoch=msg["epoch"])
            return
        self._fallback(frame, "epoch_divergence")

    def rx_state_resp(self, frame: int, msg: dict) -> None:
        self.state = "sync"
        self.epoch = msg["epoch"]
        self.synced_map = msg["active_map"]
        self.last_ok = frame
        if self.holdoff_until < 0:
            self.map_id = msg["active_map"]
        if msg["target_frame"] - frame >= self.cfg.min_apply_lead_frames:
            self.pending = {"target_frame": msg["target_frame"],
                            "map_id": msg["next_map"], "epoch": msg["next_epoch"]}
            self.log(frame, "state_resp_apply", target_frame=msg["target_frame"],
                     next_map=msg["next_map"])
        else:
            self.pending = None
            self.deferrals += 1
            self.log(frame, "state_resp_late_defer", target_frame=msg["target_frame"])
        self.log(frame, "rendezvous_sync", epoch=self.epoch, map_id=self.synced_map)

    def tick(self, frame: int) -> None:
        if self.state == "sync" and frame - self.last_ok > self.cfg.loss_timeout_frames:
            self._fallback(frame, "mesh_loss_timeout")
        if (self.state == "sync" and self.holdoff_until >= 0
                and frame >= self.holdoff_until):
            self.map_id = self.synced_map
            self.holdoff_until = -1
            self.log(frame, "map0_exit", map_id=self.map_id)
        if self.pending is not None and frame >= self.pending["target_frame"]:
            tgt = self.pending["target_frame"]
            if frame != tgt:
                self.log(frame, "activation_missed", target_frame=tgt)
                self.pending = None
            elif (self.state != "sync" or frame < self.holdoff_until
                  or frame < self.cooldown_until):
                self.deferrals += 1
                self.log(frame, "activation_deferred", target_frame=tgt)
                self.pending = None
            else:
                self.map_id = self.pending["map_id"]
                self.epoch = self.pending["epoch"]
                self.synced_map = self.map_id
                self.cooldown_until = frame + self.cfg.cooldown_frames
                self.log(frame, "activate", map_id=self.map_id, epoch=self.epoch)
                self.pending = None


def _fleet(cfg: MeshConfig, mic_mode: str = "baseline", epoch: int = 3,
           map_id: int = 7) -> List[MeshNode]:
    keys = ([("beltpack", "baseline")] * cfg.n_beltpacks
            + [("mic", mic_mode)] * cfg.n_mics)
    return [MeshNode(i, k, cfg, epoch, map_id) for i, k in enumerate(keys)]


def _fallback_trace(nodes: Sequence[MeshNode]) -> List[tuple]:
    return [(n.id, e["frame"], e["cause"], e["map_id"])
            for n in nodes for e in n.events if e["event"] == "map0_fallback"]


def _rv_rng(seed: int, tag: int, node_id: int):
    return np.random.default_rng([seed, tag, node_id])


# ===========================================================================
# Scenario A - directed split-brain / partition -> deterministic Map 0.
# ===========================================================================
A_PART_START, A_PART_END = 100, 300
A_CONFLICT_F, A_DIVERGE_F, A_PRELOAD_F = 150, 160, 160
A_ACT_F, A_PUSH_F, A_RECOV_ACT_F, A_END = 260, 380, 520, 700


def _scenario_a_run(cfg: MeshConfig, schedules: dict, phy: MeshPhy,
                    chan: ChannelModel, seed: int) -> List[MeshNode]:
    partition = set(range(4))
    conflict = {4, 5, 6}
    diverge = {7, 8}
    nodes = _fleet(cfg)
    events: Dict[int, list] = defaultdict(list)
    for f in range(0, A_END, cfg.keepalive_frames):
        for n in nodes:
            if n.id in partition and A_PART_START <= f < A_PART_END:
                continue
            events[f].append((n.id, "keepalive", {}))
    for n in nodes:
        if n.id not in partition:
            events[A_PRELOAD_F].append((n.id, "announce",
                                        {"epoch": 4, "map_id": 2, "target_frame": A_ACT_F}))
    for i in sorted(conflict):
        events[A_CONFLICT_F].append((i, "announce",
                                     {"epoch": 3, "map_id": 5, "target_frame": A_ACT_F}))
    for i in sorted(diverge):
        events[A_DIVERGE_F].append((i, "announce",
                                    {"epoch": (3 + 7) % cfg.epoch_mod, "map_id": 2,
                                     "target_frame": A_ACT_F}))
    for n in nodes:
        if n.id not in partition:
            events[A_PUSH_F].append((n.id, "announce",
                                     {"epoch": 5, "map_id": 6, "target_frame": A_RECOV_ACT_F}))
    rv_done: Dict[int, dict] = {}
    for f in range(A_END):
        for nid, kind, msg in events.get(f, ()):
            n = nodes[nid]
            if kind == "keepalive":
                n.rx_keepalive(f, msg)
            elif kind == "announce":
                n.rx_announce(f, msg)
            else:
                n.rx_state_resp(f, msg)
        for n in nodes:
            n.tick(f)
            if n.state == "map0" and n.id not in rv_done:
                link_up = A_PART_END if n.id in partition else 0
                res = simulate_rendezvous(
                    _rv_rng(seed, 4100, n.id), schedules["rev"][n.key], chan, phy, cfg,
                    f + 1 + n.id * cfg.rendezvous_stagger_frames, link_up)
                rv_done[n.id] = res
                if res["ok"]:
                    if res["frame"] < A_ACT_F:
                        resp = {"epoch": 3, "active_map": 7, "next_epoch": 4,
                                "next_map": 2, "target_frame": A_ACT_F}
                    else:
                        resp = {"epoch": 4, "active_map": 2, "next_epoch": 5,
                                "next_map": 6, "target_frame": A_RECOV_ACT_F}
                    events[res["frame"]].append((n.id, "resp", resp))
    return nodes


def scenario_a(cfg: MeshConfig, schedules: dict, phy: MeshPhy,
               chan: ChannelModel, seed: int) -> dict:
    nodes = _scenario_a_run(cfg, schedules, phy, chan, seed)
    partition = set(range(4))
    conflict = {4, 5, 6}
    diverge = {7, 8}
    touched = partition | conflict | diverge
    trace = _fallback_trace(nodes)
    part_bound = cfg.keepalive_frames + cfg.loss_timeout_frames + 1
    part_delays = {n.id: n.fallback_frame - A_PART_START for n in nodes if n.id in partition}
    direct_delays = {}
    for n in nodes:
        if n.id in conflict:
            direct_delays[n.id] = n.fallback_frame - A_CONFLICT_F
        elif n.id in diverge:
            direct_delays[n.id] = n.fallback_frame - A_DIVERGE_F
    unaffected = [n for n in nodes if n.id not in touched]
    seeds = [seed, seed + 1, seed + 7]
    traces = [_fallback_trace(_scenario_a_run(cfg, schedules, phy, chan, s)) for s in seeds]
    deterministic = all(t == traces[0] for t in traces)
    map0_ok = all(t[3] == cfg.default_map_id for t in trace)
    part_ok = all(0 <= d <= part_bound for d in part_delays.values())
    direct_ok = all(0 <= d <= 1 for d in direct_delays.values())
    no_spurious = all(n.fallbacks == 0 for n in unaffected)
    final_maps = sorted({n.map_id for n in nodes})
    final_epochs = sorted({n.epoch for n in nodes})
    converged = len(final_maps) == 1 and len(final_epochs) == 1
    verdict = "PASS" if (map0_ok and part_ok and direct_ok and no_spurious
                         and converged and deterministic) else "FAIL"
    return {
        "verdict": verdict,
        "fleet_size": len(nodes),
        "partitioned_nodes": sorted(partition),
        "map_conflict_nodes": sorted(conflict),
        "epoch_divergence_nodes": sorted(diverge),
        "fallback_events": len(trace),
        "fallback_map_ids": sorted({t[3] for t in trace}),
        "default_map_id": cfg.default_map_id,
        "partition_fallback_delay_frames": part_delays,
        "partition_fallback_bound_frames": part_bound,
        "max_partition_fallback_delay_frames": max(part_delays.values()),
        "direct_fallback_delay_frames": direct_delays,
        "max_direct_fallback_delay_frames": max(direct_delays.values()),
        "unaffected_nodes": [n.id for n in unaffected],
        "spurious_fallbacks_on_unaffected": sum(n.fallbacks for n in unaffected),
        "deterministic_across_seeds": deterministic,
        "seeds_checked": seeds,
        "final_map_ids": final_maps,
        "final_epochs": final_epochs,
        "fleet_reconverged": converged,
        "fallback_trace": [{"node": t[0], "frame": t[1], "cause": t[2], "map_id": t[3]}
                           for t in trace],
    }


# ===========================================================================
# Scenario B - total loss -> STATE_REQ / STATE_RESP rendezvous.
# ===========================================================================
B_LOSS_START, B_LOSS_END, B_ACT_F, B_END = 200, 400, 600, 800


def scenario_b(cfg: MeshConfig, schedules: dict, phy: MeshPhy,
               chan: ChannelModel, seed: int) -> dict:
    nodes = _fleet(cfg)
    events: Dict[int, list] = defaultdict(list)
    for f in range(0, B_END, cfg.keepalive_frames):
        if B_LOSS_START <= f < B_LOSS_END:
            continue
        for n in nodes:
            events[f].append((n.id, "keepalive", {}))
    resp = {"epoch": 3, "active_map": 7, "next_epoch": 4, "next_map": 2,
            "target_frame": B_ACT_F}
    rv: Dict[int, dict] = {}
    for f in range(B_END):
        for nid, kind, msg in events.get(f, ()):
            if kind == "keepalive":
                nodes[nid].rx_keepalive(f, msg)
            else:
                nodes[nid].rx_state_resp(f, msg)
        for n in nodes:
            n.tick(f)
            if n.state == "map0" and n.id not in rv:
                res = simulate_rendezvous(
                    _rv_rng(seed, 4200, n.id), schedules["rev"][n.key], chan, phy, cfg,
                    f + 1 + n.id * cfg.rendezvous_stagger_frames, B_LOSS_END)
                rv[n.id] = res
                if res["ok"]:
                    events[res["frame"]].append((n.id, "resp", resp))
    sync_frames = {n.id: rv[n.id]["frame"] for n in nodes}
    attempts = {n.id: rv[n.id]["attempts"] for n in nodes}
    all_rv_ok = all(rv[n.id]["ok"] for n in nodes)
    deadline = B_LOSS_END + cfg.rendezvous_deadline_frames
    within_deadline = all(f is not None and f <= deadline for f in sync_frames.values())
    act_frames = sorted({e["frame"] for n in nodes for e in n.events if e["event"] == "activate"})
    resp_frames = sorted({e["frame"] for n in nodes for e in n.events
                          if e["event"] == "rendezvous_sync"})
    fb = _fallback_trace(nodes)
    map0_ok = all(t[3] == cfg.default_map_id for t in fb) and len(fb) == len(nodes)
    fb_frames = sorted({t[1] for t in fb})
    final_maps = sorted({n.map_id for n in nodes})
    final_epochs = sorted({n.epoch for n in nodes})
    synced = all(n.state == "sync" for n in nodes)
    verdict = "PASS" if (map0_ok and all_rv_ok and within_deadline and synced
                         and act_frames == [B_ACT_F] and len(final_maps) == 1
                         and len(final_epochs) == 1) else "FAIL"
    return {
        "verdict": verdict,
        "fleet_size": len(nodes),
        "loss_start_frame": B_LOSS_START,
        "loss_end_frame": B_LOSS_END,
        "loss_duration_ms": (B_LOSS_END - B_LOSS_START) * cfg.frame_ms,
        "fallback_frames": fb_frames,
        "fallback_map_ids": sorted({t[3] for t in fb}),
        "rendezvous_ok": all_rv_ok,
        "rendezvous_frames": sync_frames,
        "rendezvous_attempts": attempts,
        "max_rendezvous_attempts": max(attempts.values()),
        "max_rendezvous_frames_after_restore": max(f for f in sync_frames.values()
                                                   if f is not None) - B_LOSS_END,
        "rendezvous_deadline_frames": cfg.rendezvous_deadline_frames,
        "rendezvous_within_deadline": within_deadline,
        "resp_frame_spread_frames": (max(resp_frames) - min(resp_frames)) if resp_frames else 0,
        "activation_frames": act_frames,
        "final_map_ids": final_maps,
        "final_epochs": final_epochs,
        "all_nodes_synced": synced,
    }


def directed_fsm_checks(cfg: MeshConfig) -> dict:
    """Directed edge cases: late STATE_RESP, Map 0 dwell, activation cooldown, CRC."""
    # (1) STATE_RESP arriving closer than min_apply_lead_frames to target -> defer.
    n1 = MeshNode(0, ("beltpack", "baseline"), cfg, epoch=3, map_id=7)
    n1._fallback(0, "directed_loss")
    n1.rx_state_resp(100, {"epoch": 3, "active_map": 7, "next_epoch": 4,
                           "next_map": 2, "target_frame": 102})
    n1.tick(100)
    late_deferred = n1.pending is None and n1.deferrals == 1

    # (2) Activation inside the Map 0 dwell window -> deferred, node stays Map 0.
    n2 = MeshNode(1, ("mic", "baseline"), cfg, epoch=3, map_id=7)
    n2._fallback(0, "directed_loss")
    n2.rx_state_resp(10, {"epoch": 3, "active_map": 7, "next_epoch": 4,
                          "next_map": 2, "target_frame": 60})
    for f in range(10, 61):
        n2.last_ok = f          # keepalive liveness so only T_dwell can block
        n2.tick(f)
    dwell_held = (n2.map_id == cfg.default_map_id and n2.deferrals == 1
                  and n2.holdoff_until == cfg.map0_dwell_frames)

    # (3) Second activation inside T_cooldown -> deferred (anti ping-pong).
    n3 = MeshNode(2, ("beltpack", "baseline"), cfg, epoch=3, map_id=7)
    n3.last_ok = 0
    n3.rx_announce(0, {"epoch": 4, "map_id": 2, "target_frame": 10})
    for f in range(0, 11):
        n3.last_ok = f
        n3.tick(f)
    first_ok = n3.map_id == 2
    n3.rx_announce(20, {"epoch": 5, "map_id": 3, "target_frame": 60})
    for f in range(20, 61):
        n3.last_ok = f
        n3.tick(f)
    cooldown_held = first_ok and n3.map_id == 2 and n3.deferrals == 1

    # (4) CRC-16 detects every single-bit error in a hop announcement PDU.
    crc = MeshCrc(0x1021, 0xFFFF, 0x0000, False, False, 0x29B1)
    pdu = crc.append(pack_hop_announce(7, 4, 5, 2, 140, 4096))
    detected = 0
    total = 8 * len(pdu)
    for bit in range(total):
        ba = bytearray(pdu)
        ba[bit // 8] ^= (1 << (bit % 8))
        if not crc.verify(bytes(ba)):
            detected += 1
    return {
        "late_state_resp_deferred": bool(late_deferred),
        "map0_dwell_holds_activation": bool(dwell_held),
        "cooldown_blocks_second_activation": bool(cooldown_held),
        "crc_single_bit_errors_detected": detected,
        "crc_single_bit_errors_total": total,
        "crc_all_single_bit_detected": detected == total,
        "verdict": "PASS" if (late_deferred and dwell_held and cooldown_held
                              and detected == total) else "FAIL",
    }


# ===========================================================================
# Scenario C - hop delivery reliability under mesh_tx_enable gating.
# ===========================================================================
def _delivery_row(regime: ChannelModel, key: Tuple[str, str], sched: ExchangeSchedule,
                  phy: MeshPhy, crc: MeshCrc, cfg: MeshConfig, trials: int,
                  seed: int, stream: int, lead_frames: int, margin_frames: int,
                  target_frame: int, lead_required_frames: Optional[int] = None) -> dict:
    lead_req = int(lead_frames if lead_required_frames is None else lead_required_frames)
    delivered = 0
    node_rx = 0
    lead_ok = 0
    first_try = 0
    attempts_hist: List[int] = []
    lat: List[int] = []
    leads: List[int] = []
    reasons: Dict[str, int] = defaultdict(int)
    for i in range(trials):
        rng = np.random.default_rng([seed, stream, i])
        r = simulate_announcement(rng, sched, regime, phy, crc, cfg, target_frame,
                                  lead_frames, margin_frames, seq=i,
                                  epoch=(i % cfg.epoch_mod),
                                  next_epoch=((i + 1) % cfg.epoch_mod),
                                  map_id=(i % cfg.map_mod))
        attempts_hist.append(r["attempts"])
        reasons[r["reason"]] += 1
        if r["node_rx_frame"] is not None:
            node_rx += 1
        if r["delivered"]:
            delivered += 1
            lead_ok += int(r["lead_frames_actual"] >= lead_req)
            lat.append(r["latency_frames"])
            leads.append(r["lead_frames_actual"])
            first_try += int(r["attempts"] == 1)
    pct = 100.0 * delivered / trials if trials else 0.0
    arr = np.asarray(lat, dtype=float) if lat else np.zeros(1)
    aarr = np.asarray(attempts_hist, dtype=float)
    analytic = regime.analytic_iid_delivery_pct(phy.max_attempts, _ack_bit_ratio(phy))
    return {
        "regime": regime.name,
        "device_class": f"{key[0]}/{key[1]}",
        "lead_scheduled_frames": lead_frames,
        "lead_required_frames": lead_req,
        "trials": trials,
        "delivered": delivered,
        "delivery_pct": round(pct, 5),
        "gate_pct": cfg.hop_gate_pct,
        "verdict": "PASS" if pct >= cfg.hop_gate_pct else "FAIL",
        "node_received_pct": round(100.0 * node_rx / trials, 5) if trials else 0.0,
        "preload_lead_pct": round(100.0 * lead_ok / trials, 5) if trials else 0.0,
        "first_attempt_pct": round(100.0 * first_try / trials, 5) if trials else 0.0,
        "mean_attempts": round(float(aarr.mean()), 4),
        "max_attempts_used": int(aarr.max()),
        "attempts_cap": phy.max_attempts,
        "mean_latency_frames": round(float(arr.mean()), 4),
        "p99_latency_frames": round(float(np.percentile(arr, 99)), 4),
        "p999_latency_frames": round(float(np.percentile(arr, 99.9)), 4),
        "mean_latency_ms": round(float(arr.mean()) * cfg.frame_ms, 4),
        "min_lead_frames_actual": int(min(leads)) if leads else None,
        "fail_retries_exhausted": int(reasons.get("retries_exhausted", 0)),
        "fail_deadline": int(reasons.get("deadline", 0)),
        "mean_channel_per": round(regime.mean_per(), 6),
        "feasible_start_pct": round(sched.feasible_pct, 4),
        "analytic_iid_delivery_pct": None if analytic is None else round(analytic, 5),
    }


def scenario_c(cfg: MeshConfig, schedules: dict, phy: MeshPhy, crc: MeshCrc,
               trials: int, seed: int) -> dict:
    # ASSUMPTION: target_frame anchor 1000 frames into the show; only relative
    # timing matters, the anchor just keeps every release frame positive.
    target = 1000 + cfg.lead_frames + phy.preload_margin_frames
    rows = []
    for ri, regime in enumerate(REGIMES):
        for ci, key in enumerate(DEVICE_CLASSES):
            rows.append(_delivery_row(regime, key, schedules["fwd"][key], phy, crc,
                                      cfg, trials, seed, 5000 + ri * 10 + ci,
                                      cfg.lead_frames, phy.preload_margin_frames, target))
    nominal = [r for r in rows if r["regime"] == REGIME_NOMINAL.name]
    jammed = [r for r in rows if r["regime"] == REGIME_JAMMED.name]
    iid = [r for r in rows if r["regime"] == REGIME_STRESS_IID.name]
    nominal_pass = all(r["verdict"] == "PASS" for r in nominal)
    stress_fail = all(r["verdict"] == "FAIL" for r in jammed)
    iid_err = max(abs(r["delivery_pct"] - r["analytic_iid_delivery_pct"]) for r in iid)
    # ASSUMPTION: Monte Carlo tolerance = max(3 pp, 4 sigma of the binomial
    # standard error at the analytic delivery probability and the row trial count).
    iid_tol = 3.0
    for r in iid:
        pd = r["analytic_iid_delivery_pct"] / 100.0
        se = 100.0 * math.sqrt(max(pd * (1.0 - pd), 1e-12) / max(1, r["trials"]))
        iid_tol = max(iid_tol, 4.0 * se)
    iid_ok = iid_err <= iid_tol
    bounded = all(r["max_attempts_used"] <= phy.max_attempts for r in rows)
    verdict = "PASS" if (nominal_pass and stress_fail and iid_ok and bounded) else "FAIL"
    return {
        "verdict": verdict,
        "rows": rows,
        "trials_per_row": trials,
        "nominal_all_pass": nominal_pass,
        "stress_all_fail": stress_fail,
        "iid_mc_vs_analytic_max_err_pct": round(iid_err, 5),
        "iid_tolerance_pct": round(iid_tol, 4),
        "retries_bounded": bounded,
        "gate_pct": cfg.hop_gate_pct,
    }


# ===========================================================================
# Scenario D - D7 preload lead, mic RX duty trade-off, fleet preload capacity.
# ===========================================================================
def _fleet_preload(cfg: MeshConfig, schedules: dict, mic_mode: str,
                   release_frame: int) -> dict:
    """Greedy single-radio coordinator schedule for a full-fleet preload push."""
    order = ([("beltpack", "baseline")] * cfg.n_beltpacks
             + [("mic", mic_mode)] * cfg.n_mics)
    t = release_frame * cfg.S
    ends = []
    waits = []
    busy = 0
    for key in order:
        sched = schedules["fwd"][key]
        s = sched.next_start(t)
        waits.append(s - t)
        e = s + sched.span
        busy += sched.span
        ends.append(e)
        t = e  # ASSUMPTION: one half-duplex coordinator radio, no spatial reuse.
    last = max(ends)
    frames = (last - 1) // cfg.S - release_frame + 1
    idle = (last - release_frame * cfg.S) - busy
    return {
        "mic_mode": mic_mode,
        "fleet_size": len(order),
        "preload_frames": int(frames),
        "preload_ms": round(frames * cfg.frame_ms, 4),
        "release_frame": release_frame,
        "last_ack_frame": (last - 1) // cfg.S,
        "gating_idle_samples": int(idle),
        "gating_idle_frames": round(idle / cfg.S, 4),
        "max_start_wait_samples": int(max(waits)),
        "radio_busy_samples": int(busy),
    }


def scenario_d(cfg: MeshConfig, gating: GatingModel, schedules: dict, phy: MeshPhy,
               crc: MeshCrc, trials: int, seed: int) -> dict:
    duty = []
    for key in DEVICE_KEYS:
        lo, hi = gating.windows[key]
        run = gating.longest_tx_run(key)
        duty.append({
            "device_class": f"{key[0]}/{key[1]}",
            "uhf_rx_window": [lo, hi],
            "uhf_rx_samples": hi - lo + 1,
            "rx_duty_pct": round(gating.rx_duty_pct(key), 4),
            "mesh_tx_enable_pct": round(gating.tx_enable_pct(key), 4),
            "longest_tx_run_samples": run,
            "longest_tx_run_us": round(run * 1e6 / cfg.f_s, 4),
        })
    mic_base = gating.rx_duty_pct(("mic", "baseline"))
    mic_ext = gating.rx_duty_pct(("mic", "extended_rx"))
    duty_params_ok = (abs(mic_base - cfg.mic_duty_pct) < 1e-9
                      and abs(mic_ext - cfg.mic_ext_duty_pct) < 1e-9)
    opp = [{"device_class": f"{k[0]}/{k[1]}",
            "feasible_starts": len(schedules["fwd"][k].phases),
            "feasible_start_pct": round(schedules["fwd"][k].feasible_pct, 4),
            "exchange_span_samples": schedules["fwd"][k].span,
            "exchange_span_us": round(schedules["fwd"][k].span * 1e6 / cfg.f_s, 4)}
           for k in DEVICE_CLASSES]

    target = 2000 + cfg.lead_frames + phy.preload_margin_frames
    lead_rows = []
    for ci, key in enumerate(DEVICE_CLASSES):
        lead_rows.append(_delivery_row(REGIME_NOMINAL, key, schedules["fwd"][key], phy,
                                       crc, cfg, trials, seed, 6000 + ci,
                                       cfg.lead_frames, phy.preload_margin_frames, target))
    lead_ok = all(r["preload_lead_pct"] >= cfg.hop_gate_pct for r in lead_rows)
    min_lead = min(r["min_lead_frames_actual"] for r in lead_rows
                   if r["min_lead_frames_actual"] is not None)
    lead_margin_ok = min_lead >= cfg.lead_frames

    sweep_trials = max(200, trials // 4)
    sweep = []
    for li, lead in enumerate((0, 25, 50, cfg.lead_frames)):
        row = _delivery_row(REGIME_NOMINAL, DEVICE_CLASSES[0],
                            schedules["fwd"][DEVICE_CLASSES[0]], phy, crc, cfg,
                            sweep_trials, seed, 6100 + li, lead,
                            phy.preload_margin_frames, target,
                            lead_required_frames=cfg.lead_frames)
        row["lead_provided_frames"] = lead
        row["lead_required_frames"] = cfg.lead_frames
        row["lead_gate"] = "PASS" if row["preload_lead_pct"] >= cfg.hop_gate_pct else "FAIL"
        sweep.append(row)
    sweep_neg_ok = sweep[0]["lead_gate"] == "FAIL" and sweep[-1]["lead_gate"] == "PASS"

    release = target - cfg.lead_frames - phy.preload_margin_frames
    fleets = [_fleet_preload(cfg, schedules, m, release) for m in ("baseline", "extended_rx")]
    fleet_ok = all(f["preload_frames"] <= phy.preload_margin_frames for f in fleets)

    verdict = "PASS" if (duty_params_ok and lead_ok and lead_margin_ok and sweep_neg_ok
                         and fleet_ok) else "FAIL"
    return {
        "verdict": verdict,
        "lead_frames": cfg.lead_frames,
        "lead_ms": cfg.lead_ms,
        "frames_per_s": cfg.frames_per_s,
        "duty_table": duty,
        "duty_params_match": duty_params_ok,
        "mic_duty_delta_pct": round(mic_ext - mic_base, 4),
        "mic_tx_enable_loss_pct": round(gating.tx_enable_pct(("mic", "baseline"))
                                        - gating.tx_enable_pct(("mic", "extended_rx")), 4),
        "exchange_opportunities": opp,
        "lead_check_rows": lead_rows,
        "min_lead_frames_actual": int(min_lead),
        "lead_margin_ok": lead_margin_ok,
        "lead_sweep": sweep,
        "lead_sweep_negative_control_ok": sweep_neg_ok,
        "fleet_preload": fleets,
        "fleet_preload_within_margin": fleet_ok,
        "preload_margin_frames": phy.preload_margin_frames,
    }


# ===========================================================================
# Report assembly / export / CLI.
# ===========================================================================
ASSUMPTIONS = (
    "ASSUMPTION: mesh PHY = 2 Mbit/s GFSK with 2 B preamble + 4 B access address + 2 B PDU header + CRC-16; no mesh air rate is specified in params/.",
    "ASSUMPTION: 150 us DATA->ACK inter-frame spacing (BLE T_IFS).",
    "ASSUMPTION: hop-announcement ARQ budget = 4 attempts, truncated-exponential backoff 2..16 frames + 0..3 frames jitter.",
    "ASSUMPTION: coordinator releases preload 40 frames (20 ms) ahead of the D7 lead deadline so retries preserve the 100-frame lead.",
    "ASSUMPTION: PER regimes - nominal GE(0.2 %, 35 %, 1 % duty, 4-frame bursts), congested GE(5 %, 50 %, 10 %, 10 frames), jammed GE(15 %, 85 %, 50 %, 40 frames), stress i.i.d. 60 %.",
    "ASSUMPTION: ACK/RESP PER scales as 1-(1-PER)^(bits_reply/bits_request) (independent bit errors).",
    "ASSUMPTION: an exchange needs the transmitter's mesh_tx_enable for the first PDU and the responder's for the reply (two-way ARQ).",
    "ASSUMPTION: mesh-loss timeout 20 frames, keepalive cadence 10 frames, epoch forward window 2, minimum STATE_RESP apply lead 4 frames.",
    "ASSUMPTION: Map 0 hold-off reuses remap_dwell_frames and post-activation inhibit reuses remap_cooldown_frames (D §3.3 timers mapped onto the D §6 fallback FSM).",
    "ASSUMPTION: rendezvous deadline 100 frames after link restore, round-robin 1-frame stagger, 64 bounded STATE_REQ attempts.",
    "ASSUMPTION: single half-duplex coordinator radio; fleet preload is greedily scheduled with no spatial reuse.",
    "ASSUMPTION: scenario A uses an ideal keepalive channel so the split-brain fallback trace is purely directed; PER effects are exercised in B/C/D.",
    "ASSUMPTION: i.i.d. analytic cross-check tolerance = max(3 pp, 4 sigma binomial standard error).",
)


def build_payload(seed: int, trials: int, p: ParamStore, cfg: MeshConfig,
                  phy: MeshPhy, schedules: dict, a: dict, b: dict, checks: dict,
                  c: dict, d: dict) -> dict:
    verdicts = {"A_split_brain": a["verdict"], "B_rendezvous": b["verdict"],
                "directed_fsm": checks["verdict"], "C_hop_delivery": c["verdict"],
                "D_preload_duty": d["verdict"]}
    overall = "PASS" if all(v == "PASS" for v in verdicts.values()) else "FAIL"
    return {
        "tool": "sim_m5_mesh_rendezvous",
        "seed": seed,
        "trials": trials,
        "fallback_count": p.fallback_count,
        "yaml_files": list(p.files),
        "reuse": {
            "mesh_tx_enable": "wmas_ref.coex_gating.mesh_tx_enable",
            "uhf_rx_windows": "wmas_ref.coex_gating.UHF_RX_WINDOWS",
            "crc": "params/ctrl_plane.yaml CRC-16-CCITT-FALSE (check 0x%04X)" % int(p.get("ctrl_crc_check")),
        },
        "gates": {
            "m5_hop_delivery_pct": cfg.hop_gate_pct,
            "ctrl_default_map_id": cfg.default_map_id,
            "d7_mesh_preload_lead_frames": cfg.lead_frames,
            "d7_mesh_preload_lead_ms": cfg.lead_ms,
            "remap_dwell_frames": cfg.map0_dwell_frames,
            "remap_cooldown_frames": cfg.cooldown_frames,
            "coex_mic_duty_pct": cfg.mic_duty_pct,
            "coex_mic_ext_duty_pct": cfg.mic_ext_duty_pct,
        },
        "timing": {
            "f_s_hz": cfg.f_s, "superframe_samples": cfg.S,
            "frames_per_s": cfg.frames_per_s, "frame_ms": cfg.frame_ms,
            "coex_setup_samples": cfg.setup_samples,
            "pdu_samples": schedules["samples"],
            "pdu_payload_bytes": PAYLOAD_BYTES,
            "ifs_us": phy.ifs_us, "rate_mbps": phy.rate_mbps,
            "max_attempts": phy.max_attempts,
            "preload_margin_frames": phy.preload_margin_frames,
        },
        "scenarios": {
            "A_split_brain": a,
            "B_rendezvous": b,
            "directed_fsm": checks,
            "C_hop_delivery": c,
            "D_preload_duty": d,
        },
        "verdicts": verdicts,
        "overall_verdict": overall,
        "assumptions": list(ASSUMPTIONS),
        "param_provenance": p.provenance(),
    }


def run_all(seed: int = 42, trials: int = 2000, root: str = ROOT) -> dict:
    p = ParamStore(root)
    p.require(REQUIRED_PARAMS)
    cfg = build_config(p)
    phy = MeshPhy()
    if phy.crc_bytes * 8 != int(p.get("ctrl_crc_bits")):
        raise ValueError("mesh CRC width != ctrl_crc_bits")
    crc = MeshCrc.from_params(p)
    gating = GatingModel(p)
    schedules = build_schedules(gating, phy, cfg)
    a = scenario_a(cfg, schedules, phy, REGIME_NOMINAL, seed)
    b = scenario_b(cfg, schedules, phy, REGIME_NOMINAL, seed)
    checks = directed_fsm_checks(cfg)
    c = scenario_c(cfg, schedules, phy, crc, trials, seed)
    d = scenario_d(cfg, gating, schedules, phy, crc, trials, seed)
    return build_payload(seed, trials, p, cfg, phy, schedules, a, b, checks, c, d)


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
    t = payload["timing"]
    s = payload["scenarios"]
    a, b, c, d = (s["A_split_brain"], s["B_rendezvous"], s["C_hop_delivery"], s["D_preload_duty"])
    L: List[str] = []
    L.append("# M5 2.4 GHz Mesh Rendezvous / Map 0 Split-Brain / D7 Preload Report")
    L.append("")
    L.append(f"* tool: `{payload['tool']}`  seed: `{payload['seed']}`  trials/row: `{payload['trials']}`")
    L.append(f"* **fallback_count: {payload['fallback_count']}** (zero silent YAML fallbacks)")
    L.append(f"* overall verdict: **{payload['overall_verdict']}**")
    L.append(f"* gating reuse: `{payload['reuse']['mesh_tx_enable']}`")
    L.append("")
    L.append("## Gates (params/*.yaml)")
    L += _md_table(["gate", "value"], sorted(g.items()))
    L.append("")
    L.append("## Timing / mesh PHY (ASSUMPTION-tagged)")
    L += _md_table(["item", "value"], [
        ("f_s [Hz]", t["f_s_hz"]), ("superframe [samples]", t["superframe_samples"]),
        ("frame [ms]", t["frame_ms"]), ("mesh rate [Mbit/s]", t["rate_mbps"]),
        ("DATA/ACK/REQ/RESP/IFS [samples]",
         f"{t['pdu_samples']['hop_announce']}/{t['pdu_samples']['ack']}/"
         f"{t['pdu_samples']['state_req']}/{t['pdu_samples']['state_resp']}/{t['pdu_samples']['ifs']}"),
        ("max attempts", t["max_attempts"]),
        ("preload retry margin [frames]", t["preload_margin_frames"]),
    ])
    L.append("")
    L.append(f"## Scenario A - split-brain Map {g['ctrl_default_map_id']} fallback: **{a['verdict']}**")
    L += _md_table(["metric", "value"], [
        ("fleet size", a["fleet_size"]),
        ("fallback events", a["fallback_events"]),
        ("fallback map ids", a["fallback_map_ids"]),
        ("max partition fallback delay [frames]", a["max_partition_fallback_delay_frames"]),
        ("partition bound [frames]", a["partition_fallback_bound_frames"]),
        ("max conflict/divergence fallback delay [frames]", a["max_direct_fallback_delay_frames"]),
        ("spurious fallbacks on unaffected nodes", a["spurious_fallbacks_on_unaffected"]),
        ("deterministic across seeds", a["deterministic_across_seeds"]),
        ("fleet re-converged", a["fleet_reconverged"]),
        ("final map ids / epochs", f"{a['final_map_ids']} / {a['final_epochs']}"),
    ])
    L.append("")
    L.append(f"## Scenario B - STATE_REQ/STATE_RESP rendezvous: **{b['verdict']}**")
    L += _md_table(["metric", "value"], [
        ("total loss [frames]", f"{b['loss_start_frame']}..{b['loss_end_frame']}"),
        ("loss duration [ms]", b["loss_duration_ms"]),
        ("fallback frames", b["fallback_frames"]),
        ("rendezvous ok / within deadline", f"{b['rendezvous_ok']} / {b['rendezvous_within_deadline']}"),
        ("max rendezvous frames after restore", b["max_rendezvous_frames_after_restore"]),
        ("max STATE_REQ attempts", b["max_rendezvous_attempts"]),
        ("RESP frame spread [frames]", b["resp_frame_spread_frames"]),
        ("activation frames (fleet)", b["activation_frames"]),
        ("final map ids / epochs", f"{b['final_map_ids']} / {b['final_epochs']}"),
    ])
    L.append("")
    L.append(f"## Scenario C - hop delivery under mesh_tx_enable: **{c['verdict']}**")
    L.append(f"Gate: >= {c['gate_pct']} %.  Nominal all PASS: {c['nominal_all_pass']}; "
             f"jammed stress all FAIL (expected): {c['stress_all_fail']}; "
             f"i.i.d. MC vs analytic max error: {c['iid_mc_vs_analytic_max_err_pct']} pp "
             f"(tolerance {c['iid_tolerance_pct']} pp).")
    L += _md_table(
        ["regime", "device", "trials", "delivered", "delivery %", "lead %",
         "mean att", "p99.9 lat [frames]", "fail(retry/deadline)", "verdict"],
        [[r["regime"], r["device_class"], r["trials"], r["delivered"], r["delivery_pct"],
          r["preload_lead_pct"], r["mean_attempts"], r["p999_latency_frames"],
          f"{r['fail_retries_exhausted']}/{r['fail_deadline']}", r["verdict"]] for r in c["rows"]])
    L.append("")
    L.append(f"## Scenario D - D7 preload lead & mic RX duty: **{d['verdict']}**")
    L.append(f"Lead = {d['lead_frames']} frames = {d['lead_ms']} ms at {d['frames_per_s']} frames/s; "
             f"minimum observed lead {d['min_lead_frames_actual']} frames.")
    L += _md_table(["device/mode", "UHF RX window", "RX duty %", "mesh TX enable %",
                    "longest TX run [us]"],
                   [[r["device_class"], r["uhf_rx_window"], r["rx_duty_pct"],
                     r["mesh_tx_enable_pct"], r["longest_tx_run_us"]] for r in d["duty_table"]])
    L.append("")
    L += _md_table(["device/mode", "feasible exchange starts", "feasible %", "span [us]"],
                   [[r["device_class"], r["feasible_starts"], r["feasible_start_pct"],
                     r["exchange_span_us"]] for r in d["exchange_opportunities"]])
    L.append("")
    L += _md_table(["lead provided [frames]", "delivery %", "lead-compliant %", "lead gate"],
                   [[r["lead_provided_frames"], r["delivery_pct"], r["preload_lead_pct"],
                     r["lead_gate"]] for r in d["lead_sweep"]])
    L.append("")
    L += _md_table(["mic D7 mode", "fleet size", "fleet preload [frames]", "fleet preload [ms]",
                    "gating idle [frames]"],
                   [[r["mic_mode"], r["fleet_size"], r["preload_frames"], r["preload_ms"],
                     r["gating_idle_frames"]] for r in d["fleet_preload"]])
    L.append("")
    L.append("## Directed FSM checks")
    L += _md_table(["check", "result"], [(k, v) for k, v in s["directed_fsm"].items()])
    L.append("")
    L.append("## Assumptions (non-repo estimates)")
    for x in payload["assumptions"]:
        L.append(f"* {x}")
    L.append("")
    L.append("## Verdicts")
    L += _md_table(["scenario", "verdict"], sorted(payload["verdicts"].items()))
    L.append("")
    return "\n".join(L)


def write_md(payload: dict, path: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(render_markdown(payload))


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description="M5 2.4 GHz mesh rendezvous / Map 0 split-brain / D7 preload simulator")
    ap.add_argument("--trials", type=int, default=2000,
                    help="hop announcements per regime/device row")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-md", default=None)
    args = ap.parse_args(argv)
    if args.trials < 1:
        ap.error("--trials must be >= 1")
    payload = run_all(args.seed, args.trials)
    if args.out_json:
        write_json(payload, args.out_json)
    if args.out_md:
        write_md(payload, args.out_md)
    c = payload["scenarios"]["C_hop_delivery"]
    nom = [r for r in c["rows"] if r["regime"] == "nominal"]
    jam = [r for r in c["rows"] if r["regime"] == "jammed_stress"]
    print(f"[m5] seed={args.seed} trials={args.trials} fallback_count={payload['fallback_count']} "
          f"overall={payload['overall_verdict']}")
    print("[m5] A=%s B=%s C=%s D=%s directed=%s" % (
        payload["scenarios"]["A_split_brain"]["verdict"],
        payload["scenarios"]["B_rendezvous"]["verdict"], c["verdict"],
        payload["scenarios"]["D_preload_duty"]["verdict"],
        payload["scenarios"]["directed_fsm"]["verdict"]))
    for r in nom + jam:
        print(f"[m5] {r['regime']:<14} {r['device_class']:<18} delivery={r['delivery_pct']:.4f}% "
              f"gate={r['gate_pct']}% {r['verdict']}")
    if args.out_json:
        print(f"[m5] wrote JSON: {args.out_json}")
    if args.out_md:
        print(f"[m5] wrote MD:   {args.out_md}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
