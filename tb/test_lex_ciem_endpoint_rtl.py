# =============================================================================
# tb/test_lex_ciem_endpoint_rtl.py — self-checking cocotb TB (cocotb 2.x,
# Icarus -g2012).  Area 6 CIEM LEX v1 endpoint wrapper (Task 25):
# rtl/lex_ciem_endpoint.sv via tb_lex_ciem_endpoint_top (profiles: i = IEM RX
# beltpack LANES=1 defaults, m = Handheld Mic TX LANES=2).
# Imports the golden model DIRECTLY from tools/budget_lvds_expansion.py (no
# re-modeling) and loads CRC/field widths from the real params/*.yaml.
#   T1: normal loopback & capability handshake — TX words bit-exact vs
#       pack_frame(), loopback deframe, aux_5v_enable/port_isolated/link_up/
#       rx_crc_ok, richer peer capability mask (nominal tool cap), 48 kHz frame.
#   T2: 5V aux-power fault isolation & recovery — immediate aux_5v_enable drop,
#       sticky port_isolated, link_up drop, TX gated while audio_tx_valid
#       pulses, RX ignored, internal audio_bypass_* uninterrupted, fault_clear
#       recovery and clean re-lock.
#   T3: protocol-version mismatch (valid CRC, version != 1) -> rx_crc_ok == 1,
#       rx_version_ok == 0, link_up stays 0, port isolates; plus a directed
#       capability-mismatch frame and recovery.
#   T4: CRC-16 single-bit error injection -> rx_frame_valid pulses with
#       rx_crc_ok == 0, calc/rx CRC bit-exact vs ble.crc16(), link stays up
#       (CRC errors do NOT isolate); clean frame restores rx_crc_ok.
#   T5 (extra): Mic TX LANES=2 profile — 2-lane striping vs stripe_bits(),
#       ready-paced loopback, quick fault/clear cycle.
# =============================================================================
import logging
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

def _spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else []
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "tools", "budget_lvds_expansion.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")

ROOT = _spec_root()
sys.path.insert(0, ROOT)
from tools import budget_lvds_expansion as ble  # direct golden import

PAR, PAR_WARN, PAR_FB = ble.load_required_params(os.path.join(ROOT, "params"))
assert PAR_FB == 0, f"params fallback must be zero: {PAR_WARN}"
CRC = ble.crc_config_from_params(PAR)
PB = int(PAR["tdd_phase_bits"]["value"])
FC = int(PAR["frame_counter_bits"]["value"])
PREAMBLE = ble.LEX_PREAMBLE

LOG = logging.getLogger("wmas.tb.lex_ciem_endpoint")
CLK_NS = 10

# Fixed wrapper/TB-top geometry: NSLOTS=2 (stereo), TELEM_BYTES=8.
NSLOTS = 2
TELEM = 8
BODY_BITS = 72 + 24 * NSLOTS + 8 * TELEM          # 184
FRAME_BITS = 32 + BODY_BITS                       # 216
LOCAL_CAP = 0x0003                                # wrapper CAPABILITY_MASK default
# Nominal IEM capability set from budget_lvds_expansion.build_report() (0x3F).
NOMINAL_CAP = (ble.CAP_AUDIO_48K | ble.CAP_AUDIO_96K | ble.CAP_TELEMETRY
               | ble.CAP_TDD_SYNC | ble.CAP_CRC16 | ble.CAP_CSI)

# profile key -> LANES, ENDPOINT_TYPE param, TB-top port prefix
PROFILES = {
    "i": dict(L=1, EP=ble.ENDPOINT_IEM_RX, p="i_"),
    "m": dict(L=2, EP=ble.ENDPOINT_MIC_TX, p="m_"),
}
INPUTS = ("ext_port_enable", "aux_5v_fault", "fault_clear", "fs_mode",
          "audio_tx_l", "audio_tx_r", "audio_tx_valid", "tdd_phase",
          "frame_counter", "telem_tx", "lvds_rx_valid", "lvds_rx_data")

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

def bits_of(data):
    return [(b >> (7 - i)) & 1 for b in data for i in range(8)]

def bits_to_bytes(bits):
    assert len(bits) % 8 == 0
    return bytes(int("".join(str(b) for b in bits[i:i + 8]), 2)
                 for i in range(0, len(bits), 8))

def bits_to_words(bits, lanes):
    pad = (-len(bits)) % lanes
    bits = list(bits) + [0] * pad
    words = []
    for i in range(0, len(bits), lanes):
        w = 0
        for l in range(lanes):
            w |= bits[i + l] << l
        words.append(w)
    return words

def golden(f):
    return ble.pack_frame(f, CRC, PB, FC)

def telem_int(f):
    return int.from_bytes(f.telemetry, "big")

async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for P in PROFILES.values():
        for n in INPUTS:
            wr(dut, P["p"] + n, 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for P in PROFILES.values():
            p = P["p"]
            assert rd_u(dut, p + "port_isolated") == 1, f"{p}not isolated at reset"
            assert rd_u(dut, p + "link_up") == 0, f"{p}link_up not cleared in reset"
            assert rd_u(dut, p + "aux_5v_enable") == 0, f"{p}aux rail not off in reset"
            assert rd_u(dut, p + "lvds_tx_valid") == 0, f"{p}tx not gated in reset"
            assert rd_u(dut, p + "tx_busy") == 0, f"{p}framer not idle in reset"
            assert rd_u(dut, p + "rx_frame_valid") == 0, f"{p}rx not cleared in reset"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(sig(dut, "clk"))

async def settle(dut):
    """Mid-cycle read point: all combinational outputs settled."""
    await FallingEdge(sig(dut, "clk"))
    await ReadOnly()

async def enable_port(dut, key, tag=""):
    """Enable the port and pulse fault_clear to release reset-default isolation."""
    p = PROFILES[key]["p"]
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, p + "ext_port_enable", 1, 1)
    wr(dut, p + "fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, p + "port_isolated") == 0, f"{tag}: isolation not cleared"
    assert rd_u(dut, p + "aux_5v_enable") == 1, f"{tag}: aux rail not enabled"
    await FallingEdge(clk)
    wr(dut, p + "fault_clear", 0, 1)

async def drive_frame(dut, key, f, tag=""):
    """Pulse audio_tx_valid once; collect the gated TX words (bit-exact check
    is done by the caller against pack_frame())."""
    P = PROFILES[key]
    p, L = P["p"], P["L"]
    words_exp = FRAME_BITS // L
    clk = sig(dut, "clk")
    assert f.protocol_version == 1 and f.endpoint_type == P["EP"], f"{tag}: param mismatch"
    assert f.lanes == L and f.capability_mask == LOCAL_CAP, f"{tag}: param mismatch"
    assert len(f.audio_slots) == NSLOTS and len(f.telemetry) == TELEM, f"{tag}: geometry"

    await FallingEdge(clk)
    assert rd_u(dut, p + "tx_busy") == 0, f"{tag}: busy before start"
    wr(dut, p + "fs_mode", 0 if f.audio_fs_hz == 48000 else 1, 1)
    wr(dut, p + "tdd_phase", f.tdd_phase, 4)
    wr(dut, p + "frame_counter", f.frame_counter, 24)
    wr(dut, p + "audio_tx_l", f.audio_slots[0], 24)
    wr(dut, p + "audio_tx_r", f.audio_slots[1], 24)
    wr(dut, p + "telem_tx", telem_int(f), 64)
    wr(dut, p + "audio_tx_valid", 1, 1)
    await RisingEdge(clk)                     # E0: framer accepts
    await FallingEdge(clk)
    wr(dut, p + "audio_tx_valid", 0, 1)

    words, syncs = [], []
    for _ in range(BODY_BITS + words_exp + 16):
        await RisingEdge(clk)
        await ReadOnly()
        if rd_u(dut, p + "lvds_tx_valid"):
            words.append(rd_u(dut, p + "lvds_tx_data"))
            syncs.append(rd_u(dut, p + "lvds_tx_frame_sync"))
        if len(words) == words_exp:
            break
    assert len(words) == words_exp, f"{tag}: got {len(words)} words, expected {words_exp}"
    assert syncs[0] == 1 and sum(syncs) == 1, f"{tag}: frame_sync not a single first-word pulse"
    serial = []
    for w in words:
        for l in range(L):
            serial.append((w >> l) & 1)
    return bits_to_bytes(serial), words

def check_striping(words, wire, lanes, tag=""):
    lb = ble.stripe_bits(wire, lanes)
    serial = []
    for w in words:
        for l in range(lanes):
            serial.append((w >> l) & 1)
    for l in range(lanes):
        lane_bits = serial[l::lanes]
        assert lane_bits == list(lb[l]), f"{tag}: lane {l} striping mismatch"

def snapshot(dut, key):
    p = PROFILES[key]["p"]
    return dict(
        crc_ok=rd_u(dut, p + "rx_crc_ok"),
        audio_l=rd_u(dut, p + "rx_audio_l"), audio_r=rd_u(dut, p + "rx_audio_r"),
        phase=rd_u(dut, p + "rx_tdd_phase"), fc=rd_u(dut, p + "rx_frame_counter"),
        telem=rd_u(dut, p + "rx_telem"), cap=rd_u(dut, p + "rx_peer_cap_mask"),
        rx_crc=rd_u(dut, p + "rx_crc"), calc_crc=rd_u(dut, p + "rx_calc_crc"),
    )

async def _monitor(dut, key, snaps, stop):
    p = PROFILES[key]["p"]
    while not stop[0]:
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        if rd_u(dut, p + "rx_frame_valid"):
            snaps.append(snapshot(dut, key))

async def feed_words(dut, key, words):
    """Ready-paced word feed (LANES>1 deframer accepts 1 word / LANES clks)."""
    P = PROFILES[key]
    p, L = P["p"], P["L"]
    clk = sig(dut, "clk")
    for w in words:
        while True:
            await FallingEdge(clk)
            wr(dut, p + "lvds_rx_data", w, L)
            wr(dut, p + "lvds_rx_valid", 1, 1)
            await ReadOnly()
            ready = rd_u(dut, p + "lvds_rx_ready")
            await RisingEdge(clk)             # DUT samples here
            if ready:
                break
    await FallingEdge(clk)
    wr(dut, p + "lvds_rx_valid", 0, 1)

async def run_rx(dut, key, bits, expect_n, tag=""):
    P = PROFILES[key]
    words = bits_to_words(bits, P["L"])
    snaps, stop = [], [False]
    cocotb.start_soon(_monitor(dut, key, snaps, stop))
    await feed_words(dut, key, words)
    for _ in range(len(bits) + 40):
        if len(snaps) >= expect_n:
            break
        await RisingEdge(sig(dut, "clk"))
    stop[0] = True
    await RisingEdge(sig(dut, "clk"))
    await RisingEdge(sig(dut, "clk"))
    assert len(snaps) == expect_n, f"{tag}: {len(snaps)} rx_frame_valid pulses, expected {expect_n}"
    return snaps

def check_rx(s, f, tag=""):
    assert s["crc_ok"] == 1, f"{tag}: crc_ok"
    assert s["audio_l"] == f.audio_slots[0], f"{tag}: audio L"
    assert s["audio_r"] == f.audio_slots[1], f"{tag}: audio R"
    assert s["phase"] == f.tdd_phase, f"{tag}: tdd_phase"
    assert s["fc"] == f.frame_counter, f"{tag}: frame_counter"
    assert s["telem"] == telem_int(f), f"{tag}: telemetry"
    assert s["cap"] == f.capability_mask, f"{tag}: peer capability mask"
    body = golden(f)[2:-2]
    assert s["rx_crc"] == s["calc_crc"] == ble.crc16(body, CRC), f"{tag}: crc value"

def check_status(dut, key, ver_ok, cap_ok, link, iso, tag=""):
    p = PROFILES[key]["p"]
    assert rd_u(dut, p + "rx_version_ok") == ver_ok, f"{tag}: rx_version_ok"
    assert rd_u(dut, p + "rx_cap_ok") == cap_ok, f"{tag}: rx_cap_ok"
    assert rd_u(dut, p + "link_up") == link, f"{tag}: link_up"
    assert rd_u(dut, p + "port_isolated") == iso, f"{tag}: port_isolated"

# ---- T1: normal loopback & capability handshake -----------------------------
@cocotb.test()
async def test_t1_normal_loopback_handshake(dut):
    await start_and_reset(dut)
    await enable_port(dut, "i", tag="T1/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, LOCAL_CAP, 5, 0x00ABCD,
                     [0x800000, 0x7FFFFF], bytes(range(8)))
    wire, words = await drive_frame(dut, "i", f, tag="T1/tx")
    assert wire == golden(f), f"T1: TX {wire.hex()} != pack_frame {golden(f).hex()}"
    check_striping(words, wire, 1, tag="T1")
    snaps = await run_rx(dut, "i", bits_of(wire), 1, tag="T1/loop")
    check_rx(snaps[0], f, tag="T1/loop")
    await settle(dut)
    assert rd_u(dut, "i_aux_5v_enable") == 1, "T1: aux rail"
    assert rd_u(dut, "i_rx_crc_ok") == 1, "T1: rx_crc_ok"
    check_status(dut, "i", 1, 1, 1, 0, tag="T1/loop")

    # Richer peer: Mic TX frame with the budget tool's nominal IEM cap (0x3F).
    f2 = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, NOMINAL_CAP, 9, 0x123456,
                      [0x7FFFFF, 0x800000], bytes(range(8)))
    snaps2 = await run_rx(dut, "i", bits_of(golden(f2)), 1, tag="T1/peer")
    check_rx(snaps2[0], f2, tag="T1/peer")
    await settle(dut)
    assert rd_u(dut, "i_rx_peer_cap_mask") == NOMINAL_CAP, "T1: peer cap mask"
    check_status(dut, "i", 1, 1, 1, 0, tag="T1/peer")

    # 48 kHz variant through the TX path (fs_mode = 0).
    f3 = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 48000, 1, LOCAL_CAP, 0, 0x000001,
                      [0x000000, 0xFFFFFF], bytes(range(8)))
    wire3, _ = await drive_frame(dut, "i", f3, tag="T1/48k")
    assert wire3 == golden(f3), "T1: 48 kHz TX mismatch"
    LOG.info("T1 PASS: loopback bit-exact vs pack_frame(), handshake + cap negotiation")

# ---- T2: 5V aux-power fault isolation & recovery ----------------------------
@cocotb.test()
async def test_t2_aux_5v_fault_isolation_recovery(dut):
    await start_and_reset(dut)
    await enable_port(dut, "i", tag="T2/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, LOCAL_CAP, 7, 0x000123,
                     [0x010203, 0xFEDCBA], bytes(range(8)))
    wire, _ = await drive_frame(dut, "i", f, tag="T2/tx")
    assert wire == golden(f), "T2: TX mismatch"
    snaps = await run_rx(dut, "i", bits_of(wire), 1, tag="T2/lock")
    check_rx(snaps[0], f, tag="T2/lock")
    await settle(dut)
    assert rd_u(dut, "i_link_up") == 1, "T2: link not up before fault"

    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "i_aux_5v_fault", 1, 1)
    await ReadOnly()                          # same cycle, BEFORE any clock edge
    assert rd_u(dut, "i_aux_5v_enable") == 0, "T2: aux rail not dropped immediately"
    assert rd_u(dut, "i_lvds_tx_valid") == 0, "T2: tx not gated immediately"
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "i_port_isolated") == 1, "T2: isolation not latched"
    assert rd_u(dut, "i_link_up") == 0, "T2: link_up not dropped"

    # Hold the fault: TX requests dropped, RX ignored, internal audio uninterrupted.
    for k in range(6):
        await FallingEdge(clk)
        al = (0xA5A5A0 + k) & 0xFFFFFF
        ar = (0x5A5A0F + k) & 0xFFFFFF
        wr(dut, "i_audio_tx_l", al, 24)
        wr(dut, "i_audio_tx_r", ar, 24)
        wr(dut, "i_audio_tx_valid", 1, 1)
        wr(dut, "i_lvds_rx_valid", 1, 1)
        wr(dut, "i_lvds_rx_data", 1, 1)
        await RisingEdge(clk)
        await ReadOnly()
        assert rd_u(dut, "i_lvds_tx_valid") == 0, "T2: tx_valid during isolation"
        assert rd_u(dut, "i_lvds_tx_data") == 0, "T2: tx_data not idle 0"
        assert rd_u(dut, "i_tx_busy") == 0, "T2: framer started during isolation"
        assert rd_u(dut, "i_rx_frame_valid") == 0, "T2: rx not ignored during isolation"
        assert rd_u(dut, "i_port_isolated") == 1 and rd_u(dut, "i_link_up") == 0, "T2: sticky"
        assert rd_u(dut, "i_aux_5v_enable") == 0, "T2: rail during isolation"
        assert rd_u(dut, "i_audio_bypass_valid") == 1, "T2: internal audio stalled"
        assert rd_u(dut, "i_audio_bypass_l") == al, "T2: bypass L corrupted"
        assert rd_u(dut, "i_audio_bypass_r") == ar, "T2: bypass R corrupted"
    await FallingEdge(clk)
    wr(dut, "i_audio_tx_valid", 0, 1)
    wr(dut, "i_lvds_rx_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "i_audio_bypass_valid") == 0, "T2: bypass valid stuck"

    # Deassert fault, pulse fault_clear -> clean recovery.
    await FallingEdge(clk)
    wr(dut, "i_aux_5v_fault", 0, 1)
    wr(dut, "i_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "i_port_isolated") == 0, "T2: isolation not cleared"
    assert rd_u(dut, "i_aux_5v_enable") == 1, "T2: rail not re-enabled"
    assert rd_u(dut, "i_link_up") == 0, "T2: link_up before re-lock"
    await FallingEdge(clk)
    wr(dut, "i_fault_clear", 0, 1)

    f2 = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, LOCAL_CAP, 2, 0x000124,
                      [0x7FFFFF, 0x800000], bytes(range(8)))
    wire2, _ = await drive_frame(dut, "i", f2, tag="T2/recover")
    assert wire2 == golden(f2), "T2: recovery TX mismatch"
    snaps2 = await run_rx(dut, "i", bits_of(wire2), 1, tag="T2/relock")
    check_rx(snaps2[0], f2, tag="T2/relock")
    await settle(dut)
    assert rd_u(dut, "i_aux_5v_enable") == 1, "T2: rail after recovery"
    check_status(dut, "i", 1, 1, 1, 0, tag="T2/recovered")
    LOG.info("T2 PASS: immediate rail drop, sticky isolation, audio uninterrupted, clean recovery")

# ---- T3: protocol version mismatch (+ capability mismatch) ------------------
@cocotb.test()
async def test_t3_protocol_version_mismatch(dut):
    await start_and_reset(dut)
    await enable_port(dut, "i", tag="T3/enable")
    await settle(dut)
    assert rd_u(dut, "i_link_up") == 0, "T3: link_up before any frame"

    bad = ble.LexFrame(2, ble.ENDPOINT_IEM_RX, 96000, 1, NOMINAL_CAP, 3, 0x000042,
                       [0x123456, 0xABCDEF], bytes(range(8)))
    wire = golden(bad)                        # valid CRC, protocol_version != 1
    snaps = await run_rx(dut, "i", bits_of(wire), 1, tag="T3/ver")
    s = snaps[0]
    assert s["crc_ok"] == 1, "T3: crc_ok on valid-CRC wrong-version frame"
    body = wire[2:-2]
    assert s["rx_crc"] == s["calc_crc"] == ble.crc16(body, CRC), "T3: crc value"
    await settle(dut)
    assert rd_u(dut, "i_rx_crc_ok") == 1, "T3: rx_crc_ok"
    check_status(dut, "i", 0, 1, 0, 1, tag="T3/ver")
    assert rd_u(dut, "i_aux_5v_enable") == 0, "T3: rail not cut on version mismatch"

    # Capability mismatch: version OK, peer missing the mandatory 48 kHz bit.
    await enable_port(dut, "i", tag="T3/clear1")
    badcap = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, 0x0002, 4, 0x000043,
                          [0x000001, 0x000002], bytes(range(8)))
    snaps = await run_rx(dut, "i", bits_of(golden(badcap)), 1, tag="T3/cap")
    assert snaps[0]["crc_ok"] == 1, "T3: crc_ok on cap-mismatch frame"
    await settle(dut)
    check_status(dut, "i", 1, 0, 0, 1, tag="T3/cap")

    # Recovery with a good frame after fault_clear.
    await enable_port(dut, "i", tag="T3/clear2")
    good = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, NOMINAL_CAP, 1, 0x000044,
                        [0x800000, 0x7FFFFF], bytes(range(8)))
    snaps = await run_rx(dut, "i", bits_of(golden(good)), 1, tag="T3/good")
    check_rx(snaps[0], good, tag="T3/good")
    await settle(dut)
    check_status(dut, "i", 1, 1, 1, 0, tag="T3/recovered")
    LOG.info("T3 PASS: version/capability mismatch isolates, link_up stays 0, recovery OK")

# ---- T4: CRC-16 error injection ---------------------------------------------
@cocotb.test()
async def test_t4_crc16_error_injection(dut):
    await start_and_reset(dut)
    await enable_port(dut, "i", tag="T4/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 1, LOCAL_CAP, 6, 0x000777,
                     [0x0BADF0, 0x00D15E], bytes(range(8)))
    wire, _ = await drive_frame(dut, "i", f, tag="T4/tx")
    assert wire == golden(f), "T4: TX mismatch"
    snaps = await run_rx(dut, "i", bits_of(wire), 1, tag="T4/lock")
    check_rx(snaps[0], f, tag="T4/lock")
    await settle(dut)
    assert rd_u(dut, "i_link_up") == 1, "T4: link not up before injection"

    gb = bits_of(wire)
    flip = 100                                # audio region (preamble 16 + header 72 = 88)
    bad = gb[:]
    bad[flip] ^= 1
    bad_wire = bits_to_bytes(bad)
    snaps = await run_rx(dut, "i", bad, 1, tag="T4/flip")
    s = snaps[0]
    assert s["crc_ok"] == 0, "T4: crc_ok != 0 after bit flip"
    assert s["rx_crc"] == int.from_bytes(bad_wire[-2:], "big"), "T4: rx_crc"
    assert s["calc_crc"] == ble.crc16(bad_wire[2:-2], CRC), "T4: calc_crc"
    await settle(dut)
    assert rd_u(dut, "i_link_up") == 1, "T4: CRC error must NOT drop the link"
    assert rd_u(dut, "i_port_isolated") == 0, "T4: CRC error must NOT isolate"
    assert rd_u(dut, "i_rx_version_ok") == 1, "T4: header intact, version_ok"

    snaps = await run_rx(dut, "i", gb, 1, tag="T4/clean")
    check_rx(snaps[0], f, tag="T4/clean")
    await settle(dut)
    assert rd_u(dut, "i_rx_crc_ok") == 1 and rd_u(dut, "i_link_up") == 1, "T4: clean restore"
    LOG.info("T4 PASS: single-bit flip -> frame_valid with crc_ok==0, CRC values bit-exact")

# ---- T5 (extra): Mic TX LANES=2 profile --------------------------------------
@cocotb.test()
async def test_t5_mic_tx_2lane_profile(dut):
    await start_and_reset(dut)
    await enable_port(dut, "m", tag="T5/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 2, LOCAL_CAP, 11, 0x00FEDC,
                     [0x010203, 0xFEDCBA], bytes(range(8)))
    wire, words = await drive_frame(dut, "m", f, tag="T5/tx")
    assert wire == golden(f), f"T5: TX {wire.hex()} != pack_frame {golden(f).hex()}"
    check_striping(words, wire, 2, tag="T5")
    snaps = await run_rx(dut, "m", bits_of(wire), 1, tag="T5/loop")
    check_rx(snaps[0], f, tag="T5/loop")
    await settle(dut)
    assert rd_u(dut, "m_aux_5v_enable") == 1, "T5: aux rail"
    check_status(dut, "m", 1, 1, 1, 0, tag="T5/loop")

    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "m_aux_5v_fault", 1, 1)
    await ReadOnly()
    assert rd_u(dut, "m_aux_5v_enable") == 0, "T5: immediate rail drop"
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "m_port_isolated") == 1 and rd_u(dut, "m_link_up") == 0, "T5: isolation"
    assert rd_u(dut, "m_lvds_tx_valid") == 0, "T5: tx gated"
    await FallingEdge(clk)
    wr(dut, "m_aux_5v_fault", 0, 1)
    wr(dut, "m_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "m_port_isolated") == 0 and rd_u(dut, "m_aux_5v_enable") == 1, "T5: recovery"
    await FallingEdge(clk)
    wr(dut, "m_fault_clear", 0, 1)
    LOG.info("T5 PASS: Mic TX 2-lane striping vs stripe_bits(), loopback + fault/clear")
