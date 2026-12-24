# =============================================================================
# tb/test_lex_mic_endpoint_rtl.py — self-checking cocotb TB (cocotb 2.x,
# Icarus -g2012).  Area 6 Handheld Mic TX LEX v1 endpoint wrapper (Task 30):
# rtl/lex_mic_endpoint.sv via tb_lex_mic_endpoint_top (profiles: a = LANES=1
# wrapper defaults, b = LANES=2 striping/backpressure; both ENDPOINT_TYPE=2).
# Imports the golden model DIRECTLY from tools/budget_lvds_expansion.py (no
# re-modeling) and loads CRC/field widths from the real params/*.yaml.
#   T1: reset & default isolated bypass — port_isolated=1 at reset,
#       lvds_tx_valid/aux_pwr_enable=0, mic_tx_out passes mic_adc_pcm
#       undisturbed (1-clk registered), ext DSP never routes while isolated.
#   T2: bit-exact LEX v1 handshake & external DSP return — TX words bit-exact
#       vs pack_frame()/unpack_frame() (ENDPOINT_TYPE=2, mono NSLOTS=1),
#       loopback deframe, link_up=1, richer peer capability mask, 48 kHz
#       variant, ext_dsp_pcm routes to mic_tx_out only when enabled+routed.
#   T3: fault / version-mismatch isolation & seamless mic fallback —
#       immediate aux_pwr_enable drop, sticky port_isolated, fault_clear
#       ignored while aux_fault=1, crc_ok version-mismatch and capability-
#       mismatch frames isolate, mic_tx_out falls back to mic_adc_pcm with
#       ZERO dropped samples (per-sample check across the fault edge),
#       recovery + DSP routing resume.
#   T4 (extra): CRC-16 single-bit error -> frame_valid with crc_ok=0, CRC
#       values bit-exact vs ble.crc16(), link stays up (CRC errors do NOT
#       isolate) and DSP routing survives; clean frame restores crc_ok.
#   T5 (extra): LANES=2 profile — 2-lane striping vs stripe_bits(),
#       ready-paced loopback, accessory hot-unplug (DETECT) immediate rail
#       cut + sticky isolation + seamless bypass, re-plug recovery, quick
#       aux_fault/clear cycle.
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

LOG = logging.getLogger("wmas.tb.lex_mic_endpoint")
CLK_NS = 10

# Fixed wrapper/TB-top geometry: NSLOTS=1 (mono capsule), TELEM_BYTES=8.
NSLOTS = 1
TELEM = 8
BODY_BITS = 72 + 24 * NSLOTS + 8 * TELEM          # 160
FRAME_BITS = 32 + BODY_BITS                       # 192
LOCAL_CAP = 0x0037                                # wrapper CAPABILITY_MASK default
# Nominal Mic_TX capability set from budget_lvds_expansion.build_report().
NOMINAL_MIC_CAP = (ble.CAP_AUDIO_48K | ble.CAP_AUDIO_96K | ble.CAP_TELEMETRY
                   | ble.CAP_TDD_SYNC | ble.CAP_CRC16)
assert NOMINAL_MIC_CAP == LOCAL_CAP
# Richer peer (base-station / accessory ID): adds CSI + ISOLATED bits.
PEER_CAP = NOMINAL_MIC_CAP | ble.CAP_CSI | ble.CAP_ISOLATED

# profile key -> LANES, TB-top port prefix (both instances are Mic TX EP=2)
PROFILES = {
    "a": dict(L=1, p="a_"),
    "b": dict(L=2, p="b_"),
}
INPUTS = ("ext_port_enable", "accessory_detect", "aux_fault", "fault_clear",
          "fs_mode", "mic_adc_pcm", "mic_adc_valid", "tdd_phase", "frame_seq",
          "telem_tx", "ext_dsp_enable", "ext_dsp_pcm", "ext_dsp_valid",
          "lvds_rx_valid", "lvds_rx_data")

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
            assert rd_u(dut, p + "aux_pwr_enable") == 0, f"{p}aux rail not off in reset"
            assert rd_u(dut, p + "lvds_tx_valid") == 0, f"{p}tx not gated in reset"
            assert rd_u(dut, p + "tx_busy") == 0, f"{p}framer not idle in reset"
            assert rd_u(dut, p + "rx_frame_valid") == 0, f"{p}rx not cleared in reset"
            assert rd_u(dut, p + "mic_tx_out_valid") == 0, f"{p}tx feed not cleared in reset"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(sig(dut, "clk"))

async def settle(dut):
    """Mid-cycle read point: all combinational outputs settled."""
    await FallingEdge(sig(dut, "clk"))
    await ReadOnly()

async def wait_idle(dut, key, tag=""):
    p = PROFILES[key]["p"]
    for _ in range(BODY_BITS + FRAME_BITS + 16):
        await FallingEdge(sig(dut, "clk"))
        await ReadOnly()
        if rd_u(dut, p + "tx_busy") == 0:
            return
    raise AssertionError(f"{tag}: framer never returned idle")

async def enable_port(dut, key, tag=""):
    """Enable + DETECT + fault_clear pulse: release reset-default isolation."""
    p = PROFILES[key]["p"]
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, p + "ext_port_enable", 1, 1)
    wr(dut, p + "accessory_detect", 1, 1)
    wr(dut, p + "fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, p + "port_isolated") == 0, f"{tag}: isolation not cleared"
    assert rd_u(dut, p + "aux_pwr_enable") == 1, f"{tag}: aux rail not enabled"
    assert rd_u(dut, p + "link_up") == 0, f"{tag}: link_up before any good frame"
    await FallingEdge(clk)
    wr(dut, p + "fault_clear", 0, 1)

async def drive_frame(dut, key, f, tag=""):
    """Pulse mic_adc_valid once; collect the gated TX words (bit-exact check
    is done by the caller against pack_frame())."""
    P = PROFILES[key]
    p, L = P["p"], P["L"]
    words_exp = FRAME_BITS // L
    clk = sig(dut, "clk")
    assert f.protocol_version == 1 and f.endpoint_type == ble.ENDPOINT_MIC_TX, f"{tag}: param mismatch"
    assert f.lanes == L and f.capability_mask == LOCAL_CAP, f"{tag}: param mismatch"
    assert len(f.audio_slots) == NSLOTS and len(f.telemetry) == TELEM, f"{tag}: geometry"

    await wait_idle(dut, key, tag)
    await FallingEdge(clk)
    assert rd_u(dut, p + "tx_busy") == 0, f"{tag}: busy before start"
    wr(dut, p + "fs_mode", 0 if f.audio_fs_hz == 48000 else 1, 1)
    wr(dut, p + "tdd_phase", f.tdd_phase, 4)
    wr(dut, p + "frame_seq", f.frame_counter, 24)
    wr(dut, p + "mic_adc_pcm", f.audio_slots[0], 24)
    wr(dut, p + "telem_tx", telem_int(f), 64)
    wr(dut, p + "mic_adc_valid", 1, 1)
    await RisingEdge(clk)                     # E0: framer accepts
    await FallingEdge(clk)
    wr(dut, p + "mic_adc_valid", 0, 1)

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
        crc_ok=rd_u(dut, p + "rx_crc_ok"), len_match=rd_u(dut, p + "rx_len_match"),
        endpoint=rd_u(dut, p + "rx_endpoint_type"), fs=rd_u(dut, p + "rx_fs_mode"),
        audio=rd_u(dut, p + "rx_audio"),
        phase=rd_u(dut, p + "rx_tdd_phase"), fc=rd_u(dut, p + "rx_frame_seq"),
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
    assert s["len_match"] == 1, f"{tag}: len_match"
    assert s["endpoint"] == f.endpoint_type, f"{tag}: peer endpoint_type"
    assert s["fs"] == (0 if f.audio_fs_hz == 48000 else 1), f"{tag}: fs_mode"
    assert s["audio"] == f.audio_slots[0], f"{tag}: audio slot 0"
    assert s["phase"] == f.tdd_phase, f"{tag}: tdd_phase"
    assert s["fc"] == f.frame_counter, f"{tag}: frame_seq"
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

async def dsp_sample(dut, key, pcm, tag=""):
    """One ext_dsp_valid strobe (no internal strobe -> no output sample)."""
    p = PROFILES[key]["p"]
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, p + "ext_dsp_pcm", pcm, 24)
    wr(dut, p + "ext_dsp_valid", 1, 1)
    await RisingEdge(clk)                     # capture edge
    await ReadOnly()
    assert rd_u(dut, p + "mic_tx_out_valid") == 0, f"{tag}: spurious output sample"
    await FallingEdge(clk)
    wr(dut, p + "ext_dsp_valid", 0, 1)

async def adc_expect(dut, key, pcm, expect, tag=""):
    """One internal sample; check the 1-clk registered mux output."""
    p = PROFILES[key]["p"]
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, p + "mic_adc_pcm", pcm, 24)
    wr(dut, p + "mic_adc_valid", 1, 1)
    await RisingEdge(clk)                     # output register captures here
    await ReadOnly()
    assert rd_u(dut, p + "mic_tx_out_valid") == 1, f"{tag}: output sample dropped"
    assert rd_u(dut, p + "mic_tx_out_pcm") == expect, (
        f"{tag}: out {rd_u(dut, p + 'mic_tx_out_pcm'):06X} != expected {expect:06X}")
    await FallingEdge(clk)
    wr(dut, p + "mic_adc_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, p + "mic_tx_out_valid") == 0, f"{tag}: out_valid stuck"

async def stream_adc(dut, key, samples, ext=None, fault_at=None,
                     idle_tx=False, busy_zero=False, tag=""):
    """Drive len(samples) consecutive internal samples (one per clk) and
    collect mic_tx_out_pcm; assert mic_tx_out_valid == 1 on EVERY sample
    (zero dropped samples).  ext[k] is driven alongside sample k while
    k < fault_at; aux_fault asserts at the falling edge before sample
    fault_at (immediate rail/TX cut checked BEFORE the capturing edge)."""
    p = PROFILES[key]["p"]
    clk = sig(dut, "clk")
    obs = []
    for k, a in enumerate(samples):
        await FallingEdge(clk)
        wr(dut, p + "mic_adc_pcm", a, 24)
        wr(dut, p + "mic_adc_valid", 1, 1)
        if ext is not None and (fault_at is None or k < fault_at):
            wr(dut, p + "ext_dsp_pcm", ext[k], 24)
            wr(dut, p + "ext_dsp_valid", 1, 1)
        else:
            wr(dut, p + "ext_dsp_valid", 0, 1)
        if fault_at is not None and k == fault_at:
            wr(dut, p + "aux_fault", 1, 1)
            await ReadOnly()                  # same cycle, BEFORE any clock edge
            assert rd_u(dut, p + "aux_pwr_enable") == 0, f"{tag}: rail not dropped immediately"
            assert rd_u(dut, p + "lvds_tx_valid") == 0, f"{tag}: tx not gated immediately"
        await RisingEdge(clk)
        await ReadOnly()
        assert rd_u(dut, p + "mic_tx_out_valid") == 1, f"{tag}: dropped sample {k}"
        obs.append(rd_u(dut, p + "mic_tx_out_pcm"))
        if idle_tx:
            assert rd_u(dut, p + "lvds_tx_valid") == 0, f"{tag}: tx_valid while gated"
        if busy_zero:
            assert rd_u(dut, p + "tx_busy") == 0, f"{tag}: framer started while gated"
        if fault_at is not None and k >= fault_at:
            assert rd_u(dut, p + "port_isolated") == 1, f"{tag}: isolation not latched"
            assert rd_u(dut, p + "link_up") == 0, f"{tag}: link_up not dropped"
            assert rd_u(dut, p + "aux_pwr_enable") == 0, f"{tag}: rail during isolation"
            assert rd_u(dut, p + "lvds_tx_valid") == 0, f"{tag}: tx during isolation"
    await FallingEdge(clk)
    wr(dut, p + "mic_adc_valid", 0, 1)
    wr(dut, p + "ext_dsp_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, p + "mic_tx_out_valid") == 0, f"{tag}: out_valid stuck"
    return obs

# ---- T1: reset & default isolated bypass ------------------------------------
@cocotb.test()
async def test_t1_reset_default_isolated_bypass(dut):
    await start_and_reset(dut)
    # Port disabled, no accessory: sticky isolation, rail off, TX gated,
    # internal capsule path passes through undisturbed (1-clk latency).
    A = [0x000000, 0x7FFFFF, 0x800000, 0xFFFFFF,
         0x123456, 0xA5A5A5, 0x000001, 0xFEDCBA]
    obs = await stream_adc(dut, "a", A, idle_tx=True, busy_zero=True, tag="T1/bypass")
    assert obs == A, f"T1: bypass corrupted: {[hex(x) for x in obs]}"
    await settle(dut)
    assert rd_u(dut, "a_port_isolated") == 1, "T1: isolation not sticky at rest"
    assert rd_u(dut, "a_aux_pwr_enable") == 0, "T1: rail on while disabled"
    assert rd_u(dut, "a_link_up") == 0, "T1: link_up while isolated"

    # ext DSP must NOT route while isolated/link down, even if enabled.
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 1, 1)
    await dsp_sample(dut, "a", 0x0BADF0, tag="T1/dsp")
    obs = await stream_adc(dut, "a", [0x112233, 0x445566],
                           ext=[0xAAAAAA, 0xBBBBBB], idle_tx=True, busy_zero=True,
                           tag="T1/noroute")
    assert obs == [0x112233, 0x445566], "T1: ext DSP routed while isolated"

    # DETECT absent: rail stays off even with ext_port_enable + fault_clear.
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "a_ext_port_enable", 1, 1)
    wr(dut, "a_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "a_aux_pwr_enable") == 0, "T1: rail on without DETECT"
    assert rd_u(dut, "a_port_isolated") == 1, "T1: isolation cleared without DETECT"
    await FallingEdge(clk)
    wr(dut, "a_fault_clear", 0, 1)
    wr(dut, "a_ext_port_enable", 0, 1)
    wr(dut, "a_ext_dsp_enable", 0, 1)
    LOG.info("T1 PASS: reset isolated, rail/TX gated, undisturbed 1-clk capsule bypass")

# ---- T2: bit-exact LEX v1 handshake & external DSP return -------------------
@cocotb.test()
async def test_t2_handshake_bit_exact_and_dsp_return(dut):
    await start_and_reset(dut)
    await enable_port(dut, "a", tag="T2/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, LOCAL_CAP, 5, 0x00ABCD,
                     [0x800000], bytes(range(8)))
    wire, words = await drive_frame(dut, "a", f, tag="T2/tx")
    assert wire == golden(f), f"T2: TX {wire.hex()} != pack_frame {golden(f).hex()}"
    rt = ble.unpack_frame(wire, CRC, PB, FC)
    assert rt == f, "T2: unpack_frame(TX wire) != source frame"
    assert ble.pack_frame(rt, CRC, PB, FC) == wire, "T2: repack not bit-exact"
    check_striping(words, wire, 1, tag="T2")
    snaps = await run_rx(dut, "a", bits_of(wire), 1, tag="T2/loop")
    check_rx(snaps[0], f, tag="T2/loop")
    await settle(dut)
    assert rd_u(dut, "a_aux_pwr_enable") == 1, "T2: aux rail"
    check_status(dut, "a", 1, 1, 1, 0, tag="T2/loop")

    # Richer peer ID (base/accessory, EP=0, cap adds CSI+ISOLATED): accepted.
    f2 = ble.LexFrame(1, ble.ENDPOINT_BASE, 96000, 1, PEER_CAP, 9, 0x123456,
                      [0x7EDCBA], bytes(range(8)))
    snaps2 = await run_rx(dut, "a", bits_of(golden(f2)), 1, tag="T2/peer")
    check_rx(snaps2[0], f2, tag="T2/peer")
    await settle(dut)
    assert rd_u(dut, "a_rx_peer_cap_mask") == PEER_CAP, "T2: peer cap mask"
    assert rd_u(dut, "a_rx_endpoint_type") == ble.ENDPOINT_BASE, "T2: peer endpoint"
    check_status(dut, "a", 1, 1, 1, 0, tag="T2/peer")

    # 48 kHz variant through the TX path (fs_mode = 0).
    f3 = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 48000, 1, LOCAL_CAP, 0, 0x000001,
                      [0x000000], bytes(range(8)))
    wire3, _ = await drive_frame(dut, "a", f3, tag="T2/48k")
    assert wire3 == golden(f3), "T2: 48 kHz TX mismatch"

    # DSP return routing: disabled -> internal; enabled -> substituted;
    # freshness consumed -> internal; re-disabled -> internal; re-enabled.
    await adc_expect(dut, "a", 0x100001, 0x100001, tag="T2/dsp-off")
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 1, 1)
    await dsp_sample(dut, "a", 0x7EDCBA, tag="T2/dsp")
    await adc_expect(dut, "a", 0x100002, 0x7EDCBA, tag="T2/dsp-on")
    await adc_expect(dut, "a", 0x100003, 0x100003, tag="T2/dsp-stale")
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 0, 1)
    await adc_expect(dut, "a", 0x100004, 0x100004, tag="T2/dsp-disabled")
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 1, 1)
    await dsp_sample(dut, "a", 0x556677, tag="T2/dsp2")
    await adc_expect(dut, "a", 0x100005, 0x556677, tag="T2/dsp-reenabled")
    LOG.info("T2 PASS: TX/RX bit-exact vs pack_frame()/unpack_frame(), link_up, DSP routing")

# ---- T3: fault / version-mismatch isolation & seamless mic fallback ---------
@cocotb.test()
async def test_t3_fault_version_mismatch_seamless_fallback(dut):
    await start_and_reset(dut)
    await enable_port(dut, "a", tag="T3/enable")
    good = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, LOCAL_CAP, 2, 0x000044,
                        [0x800000], bytes(range(8)))
    snaps = await run_rx(dut, "a", bits_of(golden(good)), 1, tag="T3/lock")
    check_rx(snaps[0], good, tag="T3/lock")
    await settle(dut)
    assert rd_u(dut, "a_link_up") == 1, "T3: link not up before fault"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 1, 1)

    # Continuous internal stream with DSP substitution; aux_fault asserts
    # before sample 10.  Every sample must appear at mic_tx_out (zero drop):
    # k=0 internal (no fresh ext yet), k=1..9 -> ext[k-1], k>=10 -> internal.
    N, FAULT_AT = 16, 10
    A = [(0x300000 + 0x101 * k) & 0xFFFFFF for k in range(N)]
    E = [(0xE00000 + 0x111 * k) & 0xFFFFFF for k in range(N)]
    obs = await stream_adc(dut, "a", A, ext=E, fault_at=FAULT_AT, tag="T3/fault")
    exp = [A[0]] + E[:FAULT_AT - 1] + A[FAULT_AT:]
    assert obs == exp, ("T3: fallback stream mismatch\n"
                        f" got {[hex(x) for x in obs]}\n exp {[hex(x) for x in exp]}")

    clk = sig(dut, "clk")
    # fault_clear is ignored while aux_fault is still high.
    await FallingEdge(clk)
    wr(dut, "a_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "a_port_isolated") == 1, "T3: cleared while aux_fault high"
    assert rd_u(dut, "a_aux_pwr_enable") == 0, "T3: rail on while aux_fault high"
    await FallingEdge(clk)
    wr(dut, "a_fault_clear", 0, 1)
    wr(dut, "a_aux_fault", 0, 1)
    wr(dut, "a_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "a_port_isolated") == 0, "T3: isolation not cleared"
    assert rd_u(dut, "a_aux_pwr_enable") == 1, "T3: rail not re-enabled"
    assert rd_u(dut, "a_link_up") == 0, "T3: link_up before re-lock"
    await FallingEdge(clk)
    wr(dut, "a_fault_clear", 0, 1)

    # crc_ok version-mismatch frame (version=2): trusted -> sticky isolation.
    bad = ble.LexFrame(2, ble.ENDPOINT_MIC_TX, 96000, 1, LOCAL_CAP, 3, 0x000042,
                       [0x123456], bytes(range(8)))
    wire = golden(bad)
    snaps = await run_rx(dut, "a", bits_of(wire), 1, tag="T3/ver")
    s = snaps[0]
    assert s["crc_ok"] == 1, "T3: crc_ok on valid-CRC wrong-version frame"
    assert s["rx_crc"] == s["calc_crc"] == ble.crc16(wire[2:-2], CRC), "T3: crc value"
    await settle(dut)
    check_status(dut, "a", 0, 1, 0, 1, tag="T3/ver")
    assert rd_u(dut, "a_aux_pwr_enable") == 0, "T3: rail not cut on version mismatch"
    # Bypass continues during mismatch isolation; ext DSP must not route.
    await wait_idle(dut, "a", tag="T3/ver")
    obs = await stream_adc(dut, "a", [0x0A0B0C, 0x0D0E0F],
                           ext=[0xEEEEEE, 0xDDDDDD], idle_tx=True, tag="T3/ver-bypass")
    assert obs == [0x0A0B0C, 0x0D0E0F], "T3: bypass corrupted during mismatch isolation"

    # Capability mismatch: version OK, peer missing the mandatory 48 kHz bit.
    await enable_port(dut, "a", tag="T3/clear1")
    badcap = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, 0x0002, 4, 0x000043,
                          [0x000001], bytes(range(8)))
    snaps = await run_rx(dut, "a", bits_of(golden(badcap)), 1, tag="T3/cap")
    assert snaps[0]["crc_ok"] == 1, "T3: crc_ok on cap-mismatch frame"
    await settle(dut)
    check_status(dut, "a", 1, 0, 0, 1, tag="T3/cap")
    assert rd_u(dut, "a_aux_pwr_enable") == 0, "T3: rail not cut on cap mismatch"

    # Recovery: fault_clear + good frame -> link up, DSP routing resumes.
    await enable_port(dut, "a", tag="T3/clear2")
    good2 = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, LOCAL_CAP, 1, 0x000045,
                         [0x7FFFFF], bytes(range(8)))
    snaps = await run_rx(dut, "a", bits_of(golden(good2)), 1, tag="T3/good")
    check_rx(snaps[0], good2, tag="T3/good")
    await settle(dut)
    check_status(dut, "a", 1, 1, 1, 0, tag="T3/recovered")
    await dsp_sample(dut, "a", 0x0C0FFE, tag="T3/dsp")
    await adc_expect(dut, "a", 0x200001, 0x0C0FFE, tag="T3/dsp-resume")
    LOG.info("T3 PASS: immediate rail cut, sticky isolation, zero-drop fallback, recovery")

# ---- T4 (extra): CRC-16 error injection does NOT isolate ---------------------
@cocotb.test()
async def test_t4_crc16_error_no_isolation(dut):
    await start_and_reset(dut)
    await enable_port(dut, "a", tag="T4/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 1, LOCAL_CAP, 6, 0x000777,
                     [0x0BADF0], bytes(range(8)))
    wire = golden(f)
    snaps = await run_rx(dut, "a", bits_of(wire), 1, tag="T4/lock")
    check_rx(snaps[0], f, tag="T4/lock")
    await settle(dut)
    assert rd_u(dut, "a_link_up") == 1, "T4: link not up before injection"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "a_ext_dsp_enable", 1, 1)
    await dsp_sample(dut, "a", 0x112233, tag="T4/dsp")
    await adc_expect(dut, "a", 0x300001, 0x112233, tag="T4/dsp-on")

    gb = bits_of(wire)
    flip = 100                                # audio region (preamble 16 + header 72 = 88)
    bad = gb[:]
    bad[flip] ^= 1
    bad_wire = bits_to_bytes(bad)
    snaps = await run_rx(dut, "a", bad, 1, tag="T4/flip")
    s = snaps[0]
    assert s["crc_ok"] == 0, "T4: crc_ok != 0 after bit flip"
    assert s["rx_crc"] == int.from_bytes(bad_wire[-2:], "big"), "T4: rx_crc"
    assert s["calc_crc"] == ble.crc16(bad_wire[2:-2], CRC), "T4: calc_crc"
    await settle(dut)
    assert rd_u(dut, "a_link_up") == 1, "T4: CRC error must NOT drop the link"
    assert rd_u(dut, "a_port_isolated") == 0, "T4: CRC error must NOT isolate"
    assert rd_u(dut, "a_rx_version_ok") == 1, "T4: header intact, version_ok"
    # DSP routing survives a plain CRC error.
    await dsp_sample(dut, "a", 0x445566, tag="T4/dsp2")
    await adc_expect(dut, "a", 0x300002, 0x445566, tag="T4/dsp-survives")

    snaps = await run_rx(dut, "a", gb, 1, tag="T4/clean")
    check_rx(snaps[0], f, tag="T4/clean")
    await settle(dut)
    assert rd_u(dut, "a_rx_crc_ok") == 1 and rd_u(dut, "a_link_up") == 1, "T4: clean restore"
    LOG.info("T4 PASS: single-bit flip -> crc_ok==0, CRC values bit-exact, no isolation")

# ---- T5 (extra): LANES=2 profile + accessory hot-unplug ----------------------
@cocotb.test()
async def test_t5_2lane_profile_and_hot_unplug(dut):
    await start_and_reset(dut)
    await enable_port(dut, "b", tag="T5/enable")
    f = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 2, LOCAL_CAP, 11, 0x00FEDC,
                     [0x010203], bytes(range(8)))
    wire, words = await drive_frame(dut, "b", f, tag="T5/tx")
    assert wire == golden(f), f"T5: TX {wire.hex()} != pack_frame {golden(f).hex()}"
    assert ble.unpack_frame(wire, CRC, PB, FC) == f, "T5: unpack mismatch"
    check_striping(words, wire, 2, tag="T5")
    snaps = await run_rx(dut, "b", bits_of(wire), 1, tag="T5/loop")
    check_rx(snaps[0], f, tag="T5/loop")
    await settle(dut)
    assert rd_u(dut, "b_aux_pwr_enable") == 1, "T5: aux rail"
    check_status(dut, "b", 1, 1, 1, 0, tag="T5/loop")
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "b_ext_dsp_enable", 1, 1)
    await dsp_sample(dut, "b", 0x223344, tag="T5/dsp")
    await adc_expect(dut, "b", 0x400001, 0x223344, tag="T5/dsp-on")

    # Hot-unplug: DETECT drops -> immediate rail/TX cut, sticky isolation,
    # seamless internal bypass (ext DSP enabled but must not route).
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "b_accessory_detect", 0, 1)
    await ReadOnly()                          # same cycle, BEFORE any clock edge
    assert rd_u(dut, "b_aux_pwr_enable") == 0, "T5: rail not dropped immediately on unplug"
    assert rd_u(dut, "b_lvds_tx_valid") == 0, "T5: tx not gated immediately on unplug"
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "b_port_isolated") == 1, "T5: unplug isolation not latched"
    assert rd_u(dut, "b_link_up") == 0, "T5: link_up not dropped on unplug"
    obs = await stream_adc(dut, "b", [0x515253, 0x616263, 0x717273],
                           ext=[0xAAAA01, 0xAAAA02, 0xAAAA03],
                           idle_tx=True, tag="T5/unplug-bypass")
    assert obs == [0x515253, 0x616263, 0x717273], "T5: bypass corrupted after unplug"

    # Re-plug + fault_clear + good frame -> clean re-lock.
    await enable_port(dut, "b", tag="T5/replug")
    good2 = ble.LexFrame(1, ble.ENDPOINT_MIC_TX, 96000, 2, LOCAL_CAP, 1, 0x00FEDD,
                         [0x7FFFFF], bytes(range(8)))
    snaps = await run_rx(dut, "b", bits_of(golden(good2)), 1, tag="T5/relock")
    check_rx(snaps[0], good2, tag="T5/relock")
    await settle(dut)
    check_status(dut, "b", 1, 1, 1, 0, tag="T5/relocked")

    # Quick aux_fault / clear cycle on the 2-lane profile.
    await FallingEdge(clk)
    wr(dut, "b_aux_fault", 1, 1)
    await ReadOnly()
    assert rd_u(dut, "b_aux_pwr_enable") == 0, "T5: immediate rail drop"
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "b_port_isolated") == 1 and rd_u(dut, "b_link_up") == 0, "T5: isolation"
    assert rd_u(dut, "b_lvds_tx_valid") == 0, "T5: tx gated"
    await FallingEdge(clk)
    wr(dut, "b_aux_fault", 0, 1)
    wr(dut, "b_fault_clear", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "b_port_isolated") == 0 and rd_u(dut, "b_aux_pwr_enable") == 1, "T5: recovery"
    await FallingEdge(clk)
    wr(dut, "b_fault_clear", 0, 1)
    LOG.info("T5 PASS: 2-lane striping vs stripe_bits(), hot-unplug fail-safe, fault/clear")
