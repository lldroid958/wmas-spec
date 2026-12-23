# =============================================================================
# tb/test_lvds_exp_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# Area 6 LEX v1: lvds_exp_framer / lvds_exp_deframer.
# Imports the golden model DIRECTLY from tools/budget_lvds_expansion.py (no
# re-modeling) and loads CRC/field widths from the real params/*.yaml.
#   T1: nominal base_zynq7020 / iem_artix35t / mic_artix35t frames (+ directed
#       vector, + zero-telemetry) -> framer serial output bit-exact vs
#       pack_frame(), and per-lane striping vs stripe_bits().
#   T2: framer -> deframer loopback with leading idle/garbage bits (preamble
#       search), all fields + 24-bit audio recovered, crc_ok == 1; zero-gap
#       back-to-back frames.
#   T3: exhaustive single-bit flips across header/audio/telemetry/CRC (preamble
#       excluded) -> crc_ok == 0 while frame_valid still pulses; len_match == 0
#       for n_audio_slots/tlen flips.
#   T4: 120 randomized frames (tdd_phase 0..15, random frame_counter, random
#       24-bit audio) bit-exact vs pack_frame()/unpack_frame().
# =============================================================================
import logging
import os
import random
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
LANES_LOG2 = {1: 0, 2: 1, 4: 2}

LOG = logging.getLogger("wmas.tb.lvds_exp")
CLK_NS = 10

# profile key -> (LANES, NSLOTS, TELEM_BYTES, framer prefix, deframer prefix)
PROFILES = {
    "a": dict(L=1, N=2, T=8, fp="fa_", dp="da_"),
    "b": dict(L=2, N=2, T=8, fp="fb_", dp="db_"),
    "c": dict(L=2, N=1, T=8, fp="fc_", dp="dc_"),
    "d": dict(L=1, N=2, T=0, fp="fd_", dp="dd_"),
}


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


def audio_int(slots):
    v = 0
    for s in slots:
        v = (v << 24) | s
    return v


def golden(f):
    return ble.pack_frame(f, CRC, PB, FC)


def safe_prefix(rng, n):
    """Random garbage that cannot false-lock: no 0xA5C3 inside, and the last 15
    bits are not preamble[0:15] (which would alias onto the real first bit)."""
    if n < 16:
        return [rng.randrange(2) for _ in range(n)]
    while True:
        p = [rng.randrange(2) for _ in range(n)]
        ok = True
        for i in range(15, len(p)):
            v = 0
            for b in p[i - 15:i + 1]:
                v = (v << 1) | b
            if v == PREAMBLE:
                ok = False
                break
        if ok:
            pre = 0
            for b in p[-15:]:
                pre = (pre << 1) | b
            if pre == (PREAMBLE >> 1):
                ok = False
        if ok:
            return p


async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for P in PROFILES.values():
        for n in ("start", "version", "endpoint", "fs_mode", "cap", "phase", "fc", "audio", "telem"):
            wr(dut, P["fp"] + n, 0)
        wr(dut, P["dp"] + "in_valid", 0)
        wr(dut, P["dp"] + "in_data", 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for P in PROFILES.values():
            for n in ("busy", "out_valid", "frame_sync"):
                assert rd_u(dut, P["fp"] + n) == 0, f"{P['fp']}{n} not cleared in reset"
            for n in ("frame_valid", "crc_ok", "len_match"):
                assert rd_u(dut, P["dp"] + n) == 0, f"{P['dp']}{n} not cleared in reset"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(sig(dut, "clk"))


async def drive_framer(dut, key, f, disturb=False, tag=""):
    """Drive one frame; return (wire_bytes, out_words). Polls out_valid."""
    P = PROFILES[key]
    fp = P["fp"]
    L = P["L"]
    body_bits = 72 + 24 * P["N"] + 8 * P["T"]
    frame_bits = 32 + body_bits
    words_exp = frame_bits // L
    clk = sig(dut, "clk")

    await FallingEdge(clk)
    assert rd_u(dut, fp + "busy") == 0, f"{tag}: busy high before start"
    wr(dut, fp + "version", f.protocol_version, 4)
    wr(dut, fp + "endpoint", f.endpoint_type, 2)
    wr(dut, fp + "fs_mode", 0 if f.audio_fs_hz == 48000 else 1, 1)
    wr(dut, fp + "cap", f.capability_mask, 16)
    wr(dut, fp + "phase", f.tdd_phase, 4)
    wr(dut, fp + "fc", f.frame_counter, 24)
    wr(dut, fp + "audio", audio_int(f.audio_slots), 24 * P["N"])
    tint = int.from_bytes(f.telemetry, "big") if P["T"] else 0
    wr(dut, fp + "telem", tint, max(2, 8 * P["T"]))
    wr(dut, fp + "start", 1, 1)
    await RisingEdge(clk)                     # E0 accept
    await FallingEdge(clk)
    wr(dut, fp + "start", 0, 1)

    words, syncs = [], []
    disturbed = False
    disturb_active = False
    for _ in range(body_bits + words_exp + 16):
        await RisingEdge(clk)
        await ReadOnly()
        if rd_u(dut, fp + "out_valid"):
            words.append(rd_u(dut, fp + "out_data"))
            syncs.append(rd_u(dut, fp + "frame_sync"))
        if disturb_active:
            await FallingEdge(clk)
            wr(dut, fp + "start", 0, 1)
            disturb_active = False
        elif disturb and not disturbed and len(words) == 2:
            # start + changed inputs while busy MUST be ignored
            await FallingEdge(clk)
            wr(dut, fp + "start", 1, 1)
            wr(dut, fp + "version", f.protocol_version ^ 0xF, 4)
            wr(dut, fp + "fc", f.frame_counter ^ 0xFFFFFF, 24)
            disturbed = True
            disturb_active = True
        if len(words) == words_exp:
            break
    assert len(words) == words_exp, f"{tag}: got {len(words)} words, expected {words_exp}"
    assert syncs[0] == 1 and sum(syncs) == 1, f"{tag}: frame_sync not a single first-word pulse"

    serial = []
    for w in words:
        for l in range(L):
            serial.append((w >> l) & 1)
    return bits_to_bytes(serial), words


def snapshot(dut, key):
    dp = PROFILES[key]["dp"]
    return dict(
        version=rd_u(dut, dp + "version"), endpoint=rd_u(dut, dp + "endpoint"),
        fs=rd_u(dut, dp + "fs_mode"), lanes=rd_u(dut, dp + "lanes_log2"),
        reserved=rd_u(dut, dp + "reserved"), cap=rd_u(dut, dp + "cap"),
        phase=rd_u(dut, dp + "phase"), fc=rd_u(dut, dp + "fc"),
        nslots=rd_u(dut, dp + "nslots"), tlen=rd_u(dut, dp + "tlen"),
        audio=rd_u(dut, dp + "audio"), telem=rd_u(dut, dp + "telem"),
        rx_crc=rd_u(dut, dp + "rx_crc"), calc_crc=rd_u(dut, dp + "calc_crc"),
        crc_ok=rd_u(dut, dp + "crc_ok"), len_match=rd_u(dut, dp + "len_match"),
    )


async def _monitor(dut, key, snaps, stop):
    dp = PROFILES[key]["dp"]
    while not stop[0]:
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        if rd_u(dut, dp + "frame_valid"):
            snaps.append(snapshot(dut, key))


async def feed_words(dut, key, words):
    P = PROFILES[key]
    dp = P["dp"]
    clk = sig(dut, "clk")
    for w in words:
        while True:
            await FallingEdge(clk)
            wr(dut, dp + "in_data", w, P["L"])
            wr(dut, dp + "in_valid", 1, 1)
            await ReadOnly()
            ready = rd_u(dut, dp + "in_ready")
            await RisingEdge(clk)             # DUT samples here
            if ready:
                break
    await FallingEdge(clk)
    wr(dut, dp + "in_valid", 0, 1)


async def run_deframer(dut, key, bits, expect_n, tag=""):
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
    assert len(snaps) == expect_n, f"{tag}: {len(snaps)} frame_valid pulses, expected {expect_n}"
    return snaps


def check_clean(s, f, key, tag=""):
    P = PROFILES[key]
    tint = int.from_bytes(f.telemetry, "big") if P["T"] else 0
    assert s["version"] == f.protocol_version, f"{tag}: version"
    assert s["endpoint"] == f.endpoint_type, f"{tag}: endpoint"
    assert s["fs"] == (0 if f.audio_fs_hz == 48000 else 1), f"{tag}: fs_mode"
    assert s["lanes"] == LANES_LOG2[f.lanes], f"{tag}: lanes_log2"
    assert s["reserved"] == 0, f"{tag}: reserved"
    assert s["cap"] == f.capability_mask, f"{tag}: cap"
    assert s["phase"] == f.tdd_phase, f"{tag}: phase"
    assert s["fc"] == f.frame_counter, f"{tag}: fc"
    assert s["nslots"] == len(f.audio_slots), f"{tag}: nslots"
    assert s["tlen"] == len(f.telemetry), f"{tag}: tlen"
    assert s["audio"] == audio_int(f.audio_slots), f"{tag}: audio"
    assert s["telem"] == tint, f"{tag}: telem"
    assert s["crc_ok"] == 1 and s["len_match"] == 1, f"{tag}: crc_ok/len_match"
    body = golden(f)[2:-2]
    assert s["rx_crc"] == s["calc_crc"] == ble.crc16(body, CRC), f"{tag}: crc value"


def nominal(ep, slots, lanes):
    cap = (ble.CAP_AUDIO_48K | ble.CAP_AUDIO_96K | ble.CAP_TELEMETRY
           | ble.CAP_TDD_SYNC | ble.CAP_CRC16)
    if ep != ble.ENDPOINT_MIC_TX:
        cap |= ble.CAP_CSI
    if ep == ble.ENDPOINT_BASE:
        cap |= ble.CAP_ISOLATED
    return ble.LexFrame(ble.LEX_PROTOCOL_VERSION, ep, 96000, lanes, cap, 0, 0,
                        [(0x800000 + i) % (1 << 24) for i in range(slots)],
                        bytes(range(8)))


def check_striping(words, wire, lanes, tag=""):
    lb = ble.stripe_bits(wire, lanes)
    serial = bits_of(wire)
    for l in range(lanes):
        lane_bits = [serial[i] for i in range(l, len(serial), lanes)]
        assert lane_bits == list(lb[l]), f"{tag}: lane {l} striping mismatch"


# ---- T1: nominal frames bit-exact vs pack_frame() ---------------------------
@cocotb.test()
async def test_t1_known_vectors_pack(dut):
    await start_and_reset(dut)
    cases = [
        ("a", nominal(ble.ENDPOINT_BASE, 2, 1), False),
        ("b", nominal(ble.ENDPOINT_BASE, 2, 2), False),
        ("a", nominal(ble.ENDPOINT_IEM_RX, 2, 1), False),
        ("b", nominal(ble.ENDPOINT_IEM_RX, 2, 2), True),   # start-while-busy gating
        ("c", nominal(ble.ENDPOINT_MIC_TX, 1, 2), False),
        ("b", ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 2, 0xA5A5, 9, 0x123456,
                           [0x7FFFFF, 0x800000], bytes(range(8))), False),
        ("d", ble.LexFrame(1, ble.ENDPOINT_BASE, 48000, 1, 0x00BF, 5, 0xABCDEF,
                           [0x000000, 0xFFFFFF], b""), False),
    ]
    for key, f, disturb in cases:
        wire = golden(f)
        data, words = await drive_framer(dut, key, f, disturb=disturb, tag=f"T1/{key}")
        assert data == wire, f"T1/{key}: framer {data.hex()} != golden {wire.hex()}"
        check_striping(words, wire, PROFILES[key]["L"], tag=f"T1/{key}")
    LOG.info("T1 PASS: %d nominal/directed frames bit-exact vs pack_frame()", len(cases))


# ---- T2: loopback with garbage prefix + back-to-back ------------------------
@cocotb.test()
async def test_t2_loopback_preamble_search(dut):
    await start_and_reset(dut)
    rng = random.Random(0x1E0D)
    for key, f in [
        ("a", nominal(ble.ENDPOINT_IEM_RX, 2, 1)),
        ("b", nominal(ble.ENDPOINT_BASE, 2, 2)),
        ("c", nominal(ble.ENDPOINT_MIC_TX, 1, 2)),
        ("d", ble.LexFrame(1, ble.ENDPOINT_BASE, 96000, 1, 0x00BF, 7, 0x010203,
                           [0x123456, 0xFEDCBA], b"")),
    ]:
        wire = golden(f)
        data, _ = await drive_framer(dut, key, f, tag=f"T2/pack/{key}")
        assert data == wire
        prefix = safe_prefix(rng, 40)
        snaps = await run_deframer(dut, key, prefix + bits_of(wire), 1, tag=f"T2/{key}")
        check_clean(snaps[0], f, key, tag=f"T2/{key}")

    # zero-gap back-to-back on profile b
    f0 = nominal(ble.ENDPOINT_IEM_RX, 2, 2)
    f1 = ble.LexFrame(1, ble.ENDPOINT_BASE, 96000, 2, 0xFFFF, 15, 0x000001,
                      [0x000000, 0xFFFFFF], bytes(range(8)))
    w0, w1 = golden(f0), golden(f1)
    d0, _ = await drive_framer(dut, "b", f0, tag="T2/b2b/p0")
    d1, _ = await drive_framer(dut, "b", f1, tag="T2/b2b/p1")
    assert d0 == w0 and d1 == w1
    prefix = safe_prefix(rng, 23)
    snaps = await run_deframer(dut, "b", prefix + bits_of(w0) + bits_of(w1), 2, tag="T2/b2b")
    check_clean(snaps[0], f0, "b", tag="T2/b2b/0")
    check_clean(snaps[1], f1, "b", tag="T2/b2b/1")
    LOG.info("T2 PASS: loopback + garbage-prefix search + zero-gap back-to-back")


# ---- T3: exhaustive single-bit flips (preamble excluded) --------------------
@cocotb.test()
async def test_t3_single_bit_flips(dut):
    await start_and_reset(dut)
    key = "b"
    P = PROFILES[key]
    f = ble.LexFrame(1, ble.ENDPOINT_IEM_RX, 96000, 2, 0xA5A5, 9, 0x123456,
                      [0x7FFFFF, 0x800000], bytes(range(8)))
    wire = golden(f)
    gb = bits_of(wire)
    n = len(gb)
    detected = 0
    for pos in range(16, n):                  # skip 16 preamble bits
        bad = gb[:]
        bad[pos] ^= 1
        bad_wire = bits_to_bytes(bad)
        snaps = await run_deframer(dut, key, bad, 1, tag=f"T3/bit{pos}")
        s = snaps[0]
        body = bad_wire[2:-2]
        rx = int.from_bytes(bad_wire[-2:], "big")
        calc = ble.crc16(body, CRC)
        assert s["crc_ok"] == 0, f"T3/bit{pos}: crc_ok != 0"
        assert s["calc_crc"] == calc, f"T3/bit{pos}: calc_crc"
        assert s["rx_crc"] == rx, f"T3/bit{pos}: rx_crc"
        h = int.from_bytes(bad_wire[2:11], "big")
        ns, tl = (h >> 8) & 0xFF, h & 0xFF
        assert s["nslots"] == ns and s["tlen"] == tl, f"T3/bit{pos}: length fields"
        assert s["len_match"] == int(ns == P["N"] and tl == P["T"]), f"T3/bit{pos}: len_match"
        detected += 1
    assert detected == n - 16
    LOG.info("T3 PASS: %d/%d non-preamble bit flips -> crc_ok==0 with frame_valid", detected, n)


# ---- T4: 120 randomized frames bit-exact pack + roundtrip -------------------
@cocotb.test()
async def test_t4_randomized_fuzz_120(dut):
    await start_and_reset(dut)
    rng = random.Random(0xC7815C26)
    keys = ["a", "b", "c", "d"]
    n_frames = 120
    for k in range(n_frames):
        key = keys[k % len(keys)]
        P = PROFILES[key]
        ep = rng.randrange(3)
        fs = rng.choice([48000, 96000])
        phase = rng.randrange(16)
        fc = rng.randrange(1 << 24)
        cap = rng.randrange(1 << 16)
        slots = [rng.randrange(1 << 24) for _ in range(P["N"])]
        telem = bytes(rng.randrange(256) for _ in range(P["T"]))
        f = ble.LexFrame(1, ep, fs, P["L"], cap, phase, fc, slots, telem)
        wire = golden(f)
        data, words = await drive_framer(dut, key, f, tag=f"T4/p#{k}")
        assert data == wire, f"T4#{k}: pack mismatch"
        check_striping(words, wire, P["L"], tag=f"T4/#{k}")
        prefix = safe_prefix(rng, 16 + (k % 24))
        snaps = await run_deframer(dut, key, prefix + bits_of(wire), 1, tag=f"T4/u#{k}")
        check_clean(snaps[0], f, key, tag=f"T4/#{k}")
        back = ble.unpack_frame(wire, CRC, PB, FC)
        assert back == f, f"T4#{k}: golden roundtrip"
    LOG.info("T4 PASS: %d randomized frames bit-exact (pack + deframe roundtrip)", n_frames)
