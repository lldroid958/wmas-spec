# =============================================================================
# tb/test_hb96k_lvds_bridge_rtl.py — self-checking cocotb TB (cocotb 2.x,
# Icarus 12 -g2012) for rtl/hb96k_lvds_bridge_top.sv (Area 4 + Area 6).
#
# Golden models are imported DIRECTLY (no re-modeling):
#   reference/wmas_ref/halfband_96k.py  -> HalfBandDecim2 / HalfBandInterp2
#   tools/budget_lvds_expansion.py      -> pack_frame / unpack_frame / crc16 /
#                                          stripe_bits (CRC/widths from params/)
#
#   T1: paced stereo 96 kHz ramp/impulse/edge samples -> rf_48k_tx_{l,r}
#       bit-exact vs HalfBandDecim2.push(); lvds_tx_data bit-exact vs
#       pack_frame() + stripe_bits(); then a strobe-while-busy drop sub-test
#       (tx_dropped pulse + sticky, audio path still bit-exact, no slip).
#   T2: live LVDS loopback (tx->rx) + live RF loopback (rf_48k_tx->rf_48k_rx):
#       rx_crc_ok==1, recovered audio == input stereo samples, host_96k_rx
#       even/odd == HalfBandInterp2(HalfBandDecim2(x)) with exact 46-sample
#       @96 kHz round-trip group delay (impulse peak + mirror + zero tail).
#   T3: >= 2 full 500 us superframes (100 samples @96 kHz): sample_in_frame
#       wraps 0..47, frame_counter increments every 48, tdd_phase == sif/3,
#       rx_frame_counter / rx_tdd_phase track cleanly per frame.
#   T4: single-bit flips on lvds_rx_data mid-frame (audio region + CRC region)
#       -> rx_frame_valid==1, rx_crc_ok==0, len_match==1, calc/rx CRC values
#       bit-exact vs the corrupted wire; clean frames before/after recover.
#
# Run:  make -C tb -f hb96k_lvds_bridge.mk
#       make -C tb -f hb96k_lvds_bridge.mk LANES=2 TELEM_BYTES=8
#       make -C tb -f hb96k_lvds_bridge.mk LANES=4 TELEM_BYTES=0
#
# ASSUMPTION: TB clock is 10 ns for sim speed; host strobes are paced by
#   CADENCE = BODY_BITS+2+FRAME_BITS+8 clks so the bit-serial-CRC framer
#   finishes each frame with no tx_dropped and the RX settles before the next
#   launch. This is a verification pacing, NOT the 96 kHz real-time rate (the
#   serial-CRC framer cannot sustain 100 clk/sample; see bridge top header).
# =============================================================================
import collections
import logging
import os
import sys

import numpy as np

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge


def _spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else []
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if (os.path.isfile(os.path.join(c, "reference", "wmas_ref", "halfband_96k.py"))
                and os.path.isfile(os.path.join(c, "tools", "budget_lvds_expansion.py"))):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
sys.path.insert(0, ROOT)
from wmas_ref.halfband_96k import (  # direct reference import
    RECOMMENDED_FRAC, HalfBandDecim2, HalfBandInterp2,
    design_halfband_47, quantize_coeffs,
)
from tools import budget_lvds_expansion as ble  # direct golden import

PAR, PAR_WARN, PAR_FB = ble.load_required_params(os.path.join(ROOT, "params"))
assert PAR_FB == 0, f"params fallback must be zero: {PAR_WARN}"
CRC = ble.crc_config_from_params(PAR)
PB = int(PAR["tdd_phase_bits"]["value"])
FC = int(PAR["frame_counter_bits"]["value"])
assert PB == 4 and FC == 24, "LEX v1 profile expects tdd_phase=4b / frame_counter=24b"

# ---- DUT profile (mk -P overrides export these) ----
LANES = int(os.environ.get("TEST_LANES", "1"))
TELEM_BYTES = int(os.environ.get("TEST_TELEM_BYTES", "8"))
ENDPOINT = int(os.environ.get("TEST_ENDPOINT_TYPE", "0"), 0)
VERSION = int(os.environ.get("TEST_PROTOCOL_VERSION", "1"), 0)
CAPMASK = int(os.environ.get("TEST_CAPABILITY_MASK", "1"), 0)
assert LANES in (1, 2, 4) and 0 <= TELEM_BYTES <= 255

NSLOTS = 2
AUD_BITS = 24 * NSLOTS
TEL_BITS = 8 * TELEM_BYTES
TEL_W = max(2, TEL_BITS)
BODY_BITS = 72 + AUD_BITS + TEL_BITS
FRAME_BITS = 32 + BODY_BITS
WORDS = FRAME_BITS // LANES
CADENCE = BODY_BITS + 2 + FRAME_BITS + 8          # ASSUMPTION: TB pacing (see header)
HI_SAMPLES_PER_FRAME = 48
CLK_NS = 10
FRAC = RECOMMENDED_FRAC                            # 19 (Q1.19)
Q = quantize_coeffs(design_halfband_47(), FRAC)
LO, HI = -(1 << 23), (1 << 23) - 1
LANES_LOG2 = {1: 0, 2: 1, 4: 2}

LOG = logging.getLogger("wmas.tb.hb96k_lvds_bridge")


def sig(dut, name):
    return getattr(dut, name)


def wr(dut, name, value, width=None):
    v = int(value)
    if width is not None:
        v &= (1 << width) - 1
    sig(dut, name).value = v


def rd_u(dut, name):
    try:
        return int(sig(dut, name).value)
    except ValueError as exc:
        raise AssertionError(f"{name} is X/Z: {exc}") from exc


def rd_s(dut, name, width=24):
    v = rd_u(dut, name)
    return v - (1 << width) if v >= (1 << (width - 1)) else v


def u24(x):
    return int(x) & 0xFFFFFF


def telem_for(n):
    return bytes((n + j) & 0xFF for j in range(TELEM_BYTES)) if TELEM_BYTES else b""


def expected_frame(strobe_idx, l, r):
    return ble.LexFrame(VERSION, ENDPOINT, 96000, LANES, CAPMASK,
                        (strobe_idx % HI_SAMPLES_PER_FRAME) // 3,
                        strobe_idx // HI_SAMPLES_PER_FRAME,
                        [u24(l), u24(r)], telem_for(strobe_idx))


def words_to_bytes(words):
    bits = [(w >> l) & 1 for w in words for l in range(LANES)]
    assert len(bits) % 8 == 0
    return bytes(int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8))


def group_frames(words, syncs):
    assert len(words) == len(syncs)
    frames, cur = [], None
    for w, s in zip(words, syncs):
        if s:
            if cur is not None:
                frames.append(cur)
            cur = []
        assert cur is not None, "tx word before first frame_sync"
        cur.append(w)
    if cur is not None:
        frames.append(cur)
    return frames


def check_striping(words, wire, tag=""):
    lb = ble.stripe_bits(wire, LANES)
    serial = [(b >> (7 - i)) & 1 for b in wire for i in range(8)]
    for l in range(LANES):
        lane = [serial[i] for i in range(l, len(serial), LANES)]
        assert lane == list(lb[l]), f"{tag}: lane {l} striping != stripe_bits()"


def snapshot(dut):
    return dict(
        crc_ok=rd_u(dut, "rx_crc_ok"), len_match=rd_u(dut, "rx_len_match"),
        audio_l=rd_u(dut, "rx_audio_l"), audio_r=rd_u(dut, "rx_audio_r"),
        phase=rd_u(dut, "rx_tdd_phase"), fc=rd_u(dut, "rx_frame_counter"),
        telem=rd_u(dut, "rx_telem"), version=rd_u(dut, "rx_protocol_version"),
        endpoint=rd_u(dut, "rx_endpoint_type"), fs=rd_u(dut, "rx_fs_mode"),
        lanes_log2=rd_u(dut, "rx_lanes_log2"), reserved=rd_u(dut, "rx_reserved"),
        cap=rd_u(dut, "rx_capability_mask"), nslots=rd_u(dut, "rx_n_audio_slots"),
        tlen=rd_u(dut, "rx_telem_len"), rx_crc=rd_u(dut, "rx_crc"),
        calc_crc=rd_u(dut, "rx_calc_crc"),
    )


class Bridge:
    """Live loopback: lvds_tx -> lvds_rx (1-clk, in_ready-paced for LANES>1)
    and rf_48k_tx -> rf_48k_rx (1-clk pulse). Captures TX words, RX snapshots
    and host_96k_rx pairs. Optional per-word RX bit flips for T4."""

    def __init__(self, dut, flips=None):
        self.dut = dut
        self.stop = False
        self.flips = flips or {}
        self.tx_words, self.tx_syncs = [], []
        self.rx_snaps, self.rx_pairs, self.rf_tx = [], [], []
        self.pending = collections.deque()
        self.driving = None
        self.rf_pending = None
        self.rf_driven = False
        self.word_idx = 0

    async def run(self):
        dut = self.dut
        clk = sig(dut, "clk")
        while not self.stop:
            await FallingEdge(clk)
            if self.driving is None and self.pending:
                self.driving = self.pending.popleft()
            wr(dut, "lvds_rx_valid", 1 if self.driving is not None else 0, 1)
            wr(dut, "lvds_rx_data", self.driving if self.driving is not None else 0, LANES)
            if self.rf_pending is not None:
                l, r = self.rf_pending
                wr(dut, "rf_48k_rx_l", l, 24)
                wr(dut, "rf_48k_rx_r", r, 24)
                wr(dut, "rf_48k_rx_valid", 1, 1)
                self.rf_pending = None
                self.rf_driven = True
            elif self.rf_driven:
                wr(dut, "rf_48k_rx_valid", 0, 1)
                self.rf_driven = False
            await ReadOnly()
            ready = rd_u(dut, "lvds_rx_ready")
            await RisingEdge(clk)
            if self.driving is not None and ready:
                self.driving = None
            await ReadOnly()
            if rd_u(dut, "lvds_tx_valid"):
                w = rd_u(dut, "lvds_tx_data")
                self.tx_words.append(w)
                self.tx_syncs.append(rd_u(dut, "lvds_tx_frame_sync"))
                self.pending.append(w ^ self.flips.get(self.word_idx, 0))
                self.word_idx += 1
            if rd_u(dut, "rf_48k_tx_valid"):
                l = rd_u(dut, "rf_48k_tx_l")
                r = rd_u(dut, "rf_48k_tx_r")
                self.rf_tx.append((l, r))
                self.rf_pending = (l, r)
            if rd_u(dut, "host_96k_rx_valid"):
                self.rx_pairs.append((rd_s(dut, "host_96k_rx_even_l"),
                                      rd_s(dut, "host_96k_rx_odd_l"),
                                      rd_s(dut, "host_96k_rx_even_r"),
                                      rd_s(dut, "host_96k_rx_odd_r")))
            if rd_u(dut, "rx_frame_valid"):
                self.rx_snaps.append(snapshot(dut))


async def do_reset(dut):
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    for n in ("host_96k_valid", "host_96k_l", "host_96k_r", "rf_48k_rx_valid",
              "rf_48k_rx_l", "rf_48k_rx_r", "lvds_rx_valid", "lvds_rx_data", "telem_tx"):
        wr(dut, n, 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(clk)
        await ReadOnly()
        for n in ("rf_48k_tx_valid", "host_96k_rx_valid", "lvds_tx_valid",
                  "lvds_tx_frame_sync", "rx_frame_valid", "rx_crc_ok", "rx_len_match",
                  "tx_dropped", "tx_drop_sticky", "framer_busy", "sample_in_frame",
                  "frame_counter", "tdd_phase", "rx_audio_l", "rx_audio_r",
                  "rx_frame_counter", "rx_tdd_phase"):
            assert rd_u(dut, n) == 0, f"{n} not cleared in reset"
    await FallingEdge(clk)
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(clk)


async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    await do_reset(dut)


async def push_host(dut, l, r, strobe_count, ref_l, ref_r, tag, expect_drop=False):
    """Drive one host strobe; check decim outputs, drop flag and counters.
    strobe_count = total host strobes since reset INCLUDING this one."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    assert rd_u(dut, "framer_busy") == (1 if expect_drop else 0), f"{tag}: busy pre-state"
    wr(dut, "host_96k_l", l, 24)
    wr(dut, "host_96k_r", r, 24)
    wr(dut, "telem_tx", int.from_bytes(telem_for(strobe_count - 1), "big") if TELEM_BYTES else 0, TEL_W)
    wr(dut, "host_96k_valid", 1, 1)
    await RisingEdge(clk)                          # accept edge E
    await ReadOnly()
    exp_l = ref_l.push(int(l))
    exp_r = ref_r.push(int(r))
    v = rd_u(dut, "rf_48k_tx_valid")
    assert v == (1 if exp_l is not None else 0), f"{tag}: rf_48k_tx_valid phase"
    if exp_l is not None:
        assert rd_s(dut, "rf_48k_tx_l") == exp_l, f"{tag}: rf_48k_tx_l != HalfBandDecim2"
        assert rd_s(dut, "rf_48k_tx_r") == exp_r, f"{tag}: rf_48k_tx_r != HalfBandDecim2"
    assert rd_u(dut, "tx_dropped") == (1 if expect_drop else 0), f"{tag}: tx_dropped"
    k = strobe_count
    assert rd_u(dut, "sample_in_frame") == k % 48, f"{tag}: sample_in_frame"
    assert rd_u(dut, "frame_counter") == k // 48, f"{tag}: frame_counter"
    assert rd_u(dut, "tdd_phase") == (k % 48) // 3, f"{tag}: tdd_phase"
    await FallingEdge(clk)
    wr(dut, "host_96k_valid", 0, 1)


async def idle(dut, n):
    for _ in range(n):
        await RisingEdge(sig(dut, "clk"))


async def stop_bridge(dut, bridge):
    bridge.stop = True
    for _ in range(4):
        await RisingEdge(sig(dut, "clk"))


def check_tx_frames(bridge, expected, tag):
    frames = group_frames(bridge.tx_words, bridge.tx_syncs)
    assert len(frames) == len(expected), f"{tag}: {len(frames)} TX frames != {len(expected)}"
    for k, (words, f) in enumerate(zip(frames, expected)):
        assert len(words) == WORDS, f"{tag}/#{k}: {len(words)} words != {WORDS}"
        wire = words_to_bytes(words)
        gold = ble.pack_frame(f, CRC, PB, FC)
        assert wire == gold, f"{tag}/#{k}: TX wire != pack_frame()\n{wire.hex()}\n{gold.hex()}"
        check_striping(words, wire, tag=f"{tag}/#{k}")
    return frames


def check_rx_clean(s, f, tag):
    assert s["crc_ok"] == 1 and s["len_match"] == 1, f"{tag}: crc_ok/len_match"
    assert s["audio_l"] == f.audio_slots[0] and s["audio_r"] == f.audio_slots[1], f"{tag}: audio"
    assert s["phase"] == f.tdd_phase and s["fc"] == f.frame_counter, f"{tag}: phase/fc"
    assert s["version"] == VERSION and s["endpoint"] == ENDPOINT, f"{tag}: version/endpoint"
    assert s["fs"] == 1 and s["lanes_log2"] == LANES_LOG2[LANES], f"{tag}: fs/lanes"
    assert s["reserved"] == 0 and s["cap"] == CAPMASK, f"{tag}: reserved/cap"
    assert s["nslots"] == NSLOTS and s["tlen"] == TELEM_BYTES, f"{tag}: nslots/tlen"
    tint = int.from_bytes(f.telemetry, "big") if TELEM_BYTES else 0
    assert s["telem"] == tint, f"{tag}: telem"
    body = ble.pack_frame(f, CRC, PB, FC)[2:-2]
    assert s["rx_crc"] == s["calc_crc"] == ble.crc16(body, CRC), f"{tag}: crc value"


# ---- T1: TX decimation + LEX v1 frame check (+ drop sub-test) ---------------
@cocotb.test()
async def test_t1_tx_decim_and_frame(dut):
    await start_and_reset(dut)
    bridge = Bridge(dut)
    cocotb.start_soon(bridge.run())
    ref_l, ref_r = HalfBandDecim2(Q, FRAC), HalfBandDecim2(Q, FRAC)
    rng = np.random.default_rng(0x4B1D)
    expected = []
    n = 0
    N = 64
    for k in range(N):
        if k == 0:
            l, r = HI, LO                          # impulse, both full-scale signs
        elif k % 8 == 1:
            l, r = (k * 100003) % (1 << 24), (-(k * 100003)) % (1 << 24)
            l = l - (1 << 24) if l >= (1 << 23) else l
            r = r - (1 << 24) if r >= (1 << 23) else r
        else:
            l, r = int(rng.integers(LO, HI + 1)), int(rng.integers(LO, HI + 1))
        expected.append(expected_frame(n, l, r))
        await push_host(dut, l, r, n + 1, ref_l, ref_r, f"T1/n={n}")
        n += 1
        await idle(dut, CADENCE - 1)
    # drop sub-test: launch A, then strobe B while busy -> dropped, audio still flows
    la, ra = 0x123456, -0x234567
    expected.append(expected_frame(n, la, ra))
    await push_host(dut, la, ra, n + 1, ref_l, ref_r, f"T1/dropA/n={n}")
    n += 1
    await idle(dut, 3)
    lb, rb = 0x654321, -0x112233
    await push_host(dut, lb, rb, n + 1, ref_l, ref_r, f"T1/dropB/n={n}", expect_drop=True)
    n += 1
    await idle(dut, 2 * CADENCE)
    await stop_bridge(dut, bridge)
    assert rd_u(dut, "tx_drop_sticky") == 1, "T1: tx_drop_sticky not set after drop"
    frames = check_tx_frames(bridge, expected, "T1")
    assert len(bridge.rx_snaps) == len(expected), "T1: RX snapshot count"
    for k, (s, f) in enumerate(zip(bridge.rx_snaps, expected)):
        check_rx_clean(s, f, f"T1/rx#{k}")
    LOG.info("T1 PASS: %d frames bit-exact vs pack_frame(); decim bit-exact; "
             "1 strobe-while-busy drop flagged, audio path slipped 0 samples", len(frames))


# ---- T2: full LEX loopback + RX interpolation, 46-sample group delay --------
@cocotb.test()
async def test_t2_loopback_and_interp(dut):
    await start_and_reset(dut)
    bridge = Bridge(dut)
    cocotb.start_soon(bridge.run())
    ref_dl, ref_dr = HalfBandDecim2(Q, FRAC), HalfBandDecim2(Q, FRAC)
    ref_il, ref_ir = HalfBandInterp2(Q, FRAC), HalfBandInterp2(Q, FRAC)
    rng = np.random.default_rng(0x2F0A)
    inputs, expected = [], []
    n = 0
    for k in range(184):
        if k == 0:
            l, r = HI, LO                          # impulse for the delay anchor
        elif k < 120:
            l, r = 0, 0                            # zero tail -> clean mirror
        else:
            l, r = int(rng.integers(LO, HI + 1)), int(rng.integers(LO, HI + 1))
        inputs.append((l, r))
        expected.append(expected_frame(n, l, r))
        await push_host(dut, l, r, n + 1, ref_dl, ref_dr, f"T2/n={n}")
        n += 1
        await idle(dut, CADENCE - 1)
    await idle(dut, 2 * CADENCE)
    await stop_bridge(dut, bridge)

    # reference round-trip chain (fresh decimators; ref_dl/ref_dr already advanced
    # by the inline push_host checks above, so they must NOT be reused here)
    chain_dl, chain_dr = HalfBandDecim2(Q, FRAC), HalfBandDecim2(Q, FRAC)
    zl, zr = [], []
    for (l, r) in inputs:
        yl, yr = chain_dl.push(int(l)), chain_dr.push(int(r))
        if yl is not None:
            zl.extend(ref_il.push(yl))
            zr.extend(ref_ir.push(yr))
    got_l = [p[i] for p in bridge.rx_pairs for i in (0, 1)]
    got_r = [p[i] for p in bridge.rx_pairs for i in (2, 3)]
    assert len(bridge.rx_pairs) == len(inputs) // 2, "T2: host_96k_rx pair count"
    assert got_l == zl, "T2: host_96k_rx L != HalfBandInterp2(HalfBandDecim2(x))"
    assert got_r == zr, "T2: host_96k_rx R != HalfBandInterp2(HalfBandDecim2(x))"
    # exact 46-sample @96k round-trip group delay on the impulse segment
    peak_l = max(range(120), key=lambda i: got_l[i])
    peak_r = min(range(120), key=lambda i: got_r[i])
    assert peak_l == 46 and peak_r == 46, f"T2: round-trip peak {peak_l}/{peak_r} != 46"
    assert all(got_l[46 - d] == got_l[46 + d] for d in range(47)), "T2: L mirror about 46"
    assert all(got_r[46 - d] == got_r[46 + d] for d in range(47)), "T2: R mirror about 46"
    assert all(v == 0 for v in got_l[93:120]) and all(v == 0 for v in got_r[93:120]), "T2: tail"

    frames = check_tx_frames(bridge, expected, "T2")
    assert len(bridge.rx_snaps) == len(expected), "T2: RX snapshot count"
    for k, (s, f) in enumerate(zip(bridge.rx_snaps, expected)):
        check_rx_clean(s, f, f"T2/rx#{k}")
        if VERSION == ble.LEX_PROTOCOL_VERSION:
            back = ble.unpack_frame(words_to_bytes(frames[k]), CRC, PB, FC)
            assert back == f, f"T2/rx#{k}: unpack_frame roundtrip"
    LOG.info("T2 PASS: live LVDS+RF loopback, crc_ok==1, audio recovered, "
             "interp bit-exact, round-trip peak exactly 46 samples @96k (479.167 us)")


# ---- T3: superframe & tdd_phase wrap across >= 2 full 500 us frames ---------
@cocotb.test()
async def test_t3_superframe_wrap(dut):
    await start_and_reset(dut)
    bridge = Bridge(dut)
    cocotb.start_soon(bridge.run())
    ref_l, ref_r = HalfBandDecim2(Q, FRAC), HalfBandDecim2(Q, FRAC)
    rng = np.random.default_rng(0x50F3)
    expected = []
    N = 100                                        # > 2 x 48 samples
    for n in range(N):
        l, r = int(rng.integers(LO, HI + 1)), int(rng.integers(LO, HI + 1))
        expected.append(expected_frame(n, l, r))
        await push_host(dut, l, r, n + 1, ref_l, ref_r, f"T3/n={n}")
        await idle(dut, CADENCE - 1)
    await idle(dut, 2 * CADENCE)
    await stop_bridge(dut, bridge)
    assert len(bridge.rx_snaps) == N, "T3: RX snapshot count"
    for n, s in enumerate(bridge.rx_snaps):
        assert s["fc"] == n // 48, f"T3: rx_frame_counter[{n}] = {s['fc']} != {n // 48}"
        assert s["phase"] == (n % 48) // 3, f"T3: rx_tdd_phase[{n}]"
        assert s["crc_ok"] == 1, f"T3: crc_ok[{n}]"
    fcs = [s["fc"] for s in bridge.rx_snaps]
    assert fcs == sorted(fcs) and fcs[47] == 0 and fcs[48] == 1 and fcs[95] == 1 and fcs[96] == 2, \
        "T3: frame_counter wrap boundaries"
    check_tx_frames(bridge, expected, "T3")
    LOG.info("T3 PASS: sample_in_frame wraps 0..47, frame_counter increments every 48 "
             "samples, tdd_phase == sif/3, rx counters track across %d samples", N)


# ---- T4: CRC error injection on lvds_rx_data mid-frame ----------------------
@cocotb.test()
async def test_t4_crc_error_injection(dut):
    await start_and_reset(dut)
    aud_bit = 100                                  # serial bit in ch0 audio region (88..135)
    crc_bit = FRAME_BITS - 8                       # serial bit in the CRC field
    flips = {
        1 * WORDS + aud_bit // LANES: 1 << (aud_bit % LANES),
        2 * WORDS + crc_bit // LANES: 1 << (crc_bit % LANES),
    }
    bridge = Bridge(dut, flips=flips)
    cocotb.start_soon(bridge.run())
    ref_l, ref_r = HalfBandDecim2(Q, FRAC), HalfBandDecim2(Q, FRAC)
    rng = np.random.default_rng(0xC7C1)
    expected = []
    N = 4
    for n in range(N):
        l, r = int(rng.integers(LO, HI + 1)), int(rng.integers(LO, HI + 1))
        expected.append(expected_frame(n, l, r))
        await push_host(dut, l, r, n + 1, ref_l, ref_r, f"T4/n={n}")
        await idle(dut, CADENCE - 1)
    await idle(dut, 2 * CADENCE)
    await stop_bridge(dut, bridge)

    frames = check_tx_frames(bridge, expected, "T4")   # TX side unaffected by RX flips
    assert len(bridge.rx_snaps) == N, "T4: RX snapshot count (frame_valid must still pulse)"
    for k, (words, f, s) in enumerate(zip(frames, expected, bridge.rx_snaps)):
        rx_words = [w ^ flips.get(k * WORDS + j, 0) for j, w in enumerate(words)]
        rx_wire = words_to_bytes(rx_words)
        corrupted = rx_wire != words_to_bytes(words)
        exp_audio = int.from_bytes(rx_wire[11:17], "big")
        exp_calc = ble.crc16(rx_wire[2:-2], CRC)
        exp_rx = int.from_bytes(rx_wire[-2:], "big")
        assert s["audio_l"] == (exp_audio >> 24) & 0xFFFFFF, f"T4/#{k}: rx_audio_l"
        assert s["audio_r"] == exp_audio & 0xFFFFFF, f"T4/#{k}: rx_audio_r"
        assert s["calc_crc"] == exp_calc and s["rx_crc"] == exp_rx, f"T4/#{k}: crc values"
        assert s["len_match"] == 1, f"T4/#{k}: len_match (geometry fields untouched)"
        assert s["crc_ok"] == (0 if corrupted else 1), f"T4/#{k}: crc_ok"
        if corrupted:
            assert s["phase"] == f.tdd_phase and s["fc"] == f.frame_counter, f"T4/#{k}: hdr fields"
    assert bridge.rx_snaps[0]["crc_ok"] == 1 and bridge.rx_snaps[3]["crc_ok"] == 1, "T4: recovery"
    assert bridge.rx_snaps[1]["crc_ok"] == 0 and bridge.rx_snaps[2]["crc_ok"] == 0, "T4: detect"
    LOG.info("T4 PASS: audio-region + CRC-region single-bit flips -> frame_valid==1, "
             "crc_ok==0, len_match==1, CRC values bit-exact; clean frames recover")
