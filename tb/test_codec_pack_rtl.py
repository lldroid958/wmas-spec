# =============================================================================
# tb/test_codec_pack_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS v6.3-rev1.15, C §7.1 / §8 / §8.1 / §9 (Mode 0 DL pack/unpack + 5 CRC + D5).
# Imports codec_pack / codec_decode DIRECTLY from reference/wmas_ref (no re-modeling).
#   T1 reset/idle, exact cycle latencies (384 / 426), 1-clk pulses, busy gating
#   T2 100 seeded random frames: pack_dl_mode0 -> TX -> RX -> unpack_dl_mode0,
#      bit-exact at 384 AND 426 bits (SR-2 pad), TX stream == reference bits
#   T3 exhaustive 384 single-bit flips: exact CRC failure mapping + D5 gating
#      (0..29 hdr, 30..239 b0, 240..339 b1, 340..373 b2, 374..377 b3,
#       378..383 tail uncovered), fields still bit-exact vs unpack_dl_mode0
#   T4 D5 threshold sweep: all 256 Q0.8 codes x 3 bands vs partial_decode_gate
#   T5 directed corners (mode_id 0..15, rails, anchors), back-to-back period,
#      RX stall gating + start-while-busy ignored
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
    cands = ([os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else [])
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "codec_pack.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")

ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.codec_pack import pack_dl_mode0, unpack_dl_mode0      # direct reference import
from wmas_ref.codec_decode import partial_decode_gate, D5_THRESHOLDS

LOG = logging.getLogger("wmas.tb.codec_pack")
CLK_NS = 10
FCLK_MHZ = 96.0                 # ASSUMPTION A3: reporting clock (M2-LAT-1 convention)
N_CORE, N_PAD = 384, 426
Q_FULL = (255, 255, 255)        # Q0.8 full-confidence codes (255/256 >= all thresholds)

# Flat-bus convention: sample n at [W*n +: W] (same as tb_cmfb_top pack25).
WIDTHS = {"b0_mid_q": 16, "b0_side_q": 16, "b1_mid_q": 10,
          "b1_side_q": 6, "b2_mid_q": 3, "b2_side_q": 2}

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

def pack_flat(vals, w):
    v = 0
    for i, x in enumerate(vals):
        v |= (int(x) & ((1 << w) - 1)) << (w * i)
    return v

def unpack_flat(v, w, n=6):
    out = []
    for i in range(n):
        raw = (v >> (w * i)) & ((1 << w) - 1)
        out.append(raw - (1 << w) if raw & (1 << (w - 1)) else raw)
    return out

def rand_frame(rng, mode_id=0):
    return dict(
        mode_id=mode_id,
        anchor_val=rng.randrange(1 << 14),
        b0_mid_e=rng.randrange(16),
        b0_mid_q=[rng.randint(-32768, 32767) for _ in range(6)],
        b0_side_e=rng.randrange(16),
        b0_side_q=[rng.randint(-32768, 32767) for _ in range(6)],
        b1_mid_q=[rng.randint(-512, 511) for _ in range(6)],
        b1_side_q=[rng.randint(-32, 31) for _ in range(6)],
        b2_mid_q=[rng.randint(-4, 3) for _ in range(6)],
        b2_side_q=[rng.randint(-2, 1) for _ in range(6)],
    )

def ref_bits(f, pad):
    return pack_dl_mode0(pad_bits=(42 if pad else 0), **f)

async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for name in ("tx_start", "tx_pad42", "tx_mode_id", "tx_anchor_val",
                 "tx_b0_mid_e", "tx_b0_mid_q", "tx_b0_side_e", "tx_b0_side_q",
                 "tx_b1_mid_q", "tx_b1_side_q", "tx_b2_mid_q", "tx_b2_side_q",
                 "rx_start", "rx_pad42", "rx_bit", "rx_bit_valid",
                 "rx_q1", "rx_q2", "rx_q3"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for v in ("tx_busy", "tx_bit_valid", "tx_last", "rx_busy", "rx_valid",
                  "rx_frame_ok", "rx_b0_en", "rx_b1_en", "rx_b2_en", "rx_b3_en"):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
        assert rd_u(dut, "rx_crc_ok") == 0, "rx_crc_ok not 00000 in reset"
        assert rd_u(dut, "tx_bit_idx") == 0
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1)
    await FallingEdge(sig(dut, "clk"))

async def tx_frame(dut, f, pad, tag=""):
    """Drive one TX frame; return the serial bit list. Checks idx/valid/last/busy
    every cycle: bit k is presented in cycle k after the accept edge, busy falls
    exactly N cycles after accept (N=384/426)."""
    n = N_PAD if pad else N_CORE
    await FallingEdge(sig(dut, "clk"))
    assert rd_u(dut, "tx_busy") == 0, f"{tag}: TX busy before start"
    wr(dut, "tx_mode_id", f["mode_id"], 4)
    wr(dut, "tx_anchor_val", f["anchor_val"], 14)
    wr(dut, "tx_b0_mid_e", f["b0_mid_e"], 4)
    wr(dut, "tx_b0_side_e", f["b0_side_e"], 4)
    for name, w in WIDTHS.items():
        wr(dut, "tx_" + name, pack_flat(f[name], w), 6 * w)
    wr(dut, "tx_pad42", int(pad))
    wr(dut, "tx_start", 1)
    await RisingEdge(sig(dut, "clk"))                 # E0: accept edge
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "tx_start", 0)
    bits = []
    for k in range(n):
        await ReadOnly()
        assert rd_u(dut, "tx_busy") == 1 and rd_u(dut, "tx_bit_valid") == 1, f"{tag}: bit {k} valid"
        assert rd_u(dut, "tx_bit_idx") == k, f"{tag}: idx {rd_u(dut, 'tx_bit_idx')} != {k}"
        assert rd_u(dut, "tx_last") == (1 if k == n - 1 else 0), f"{tag}: last at {k}"
        bits.append(rd_u(dut, "tx_bit"))
        await RisingEdge(sig(dut, "clk"))             # E_{k+1}
    await ReadOnly()
    assert rd_u(dut, "tx_busy") == 0 and rd_u(dut, "tx_bit_valid") == 0, f"{tag}: busy not cleared at N"
    return bits

def rx_expected(bits, q_codes):
    """Expected RX outputs from the reference model (fields + CRC + D5 gate)."""
    u = unpack_dl_mode0(bits)
    c = u["crc_ok"]
    crc_ok = (int(c["b3"]) << 4) | (int(c["b2"]) << 3) | (int(c["b1"]) << 2) | (int(c["b0"]) << 1) | int(c["hdr"])
    b0_en, up = partial_decode_gate(c["b0"], [k / 256.0 for k in q_codes], c["hdr"])
    ens = (int(b0_en), int(up[0] and c["b1"]), int(up[1] and c["b2"]), int(up[2] and c["b3"]))
    return u, crc_ok, ens

def rx_read(dut):
    got = dict(
        mode_id=rd_u(dut, "rx_mode_id"),
        anchor_val=rd_u(dut, "rx_anchor_val"),
        b0_mid=(rd_u(dut, "rx_b0_mid_e"), unpack_flat(rd_u(dut, "rx_b0_mid_q"), 16)),
        b0_side=(rd_u(dut, "rx_b0_side_e"), unpack_flat(rd_u(dut, "rx_b0_side_q"), 16)),
        b1_mid_q=unpack_flat(rd_u(dut, "rx_b1_mid_q"), 10),
        b1_side_q=unpack_flat(rd_u(dut, "rx_b1_side_q"), 6),
        b2_mid_q=unpack_flat(rd_u(dut, "rx_b2_mid_q"), 3),
        b2_side_q=unpack_flat(rd_u(dut, "rx_b2_side_q"), 2),
    )
    crc_ok = rd_u(dut, "rx_crc_ok")
    ens = (rd_u(dut, "rx_b0_en"), rd_u(dut, "rx_b1_en"), rd_u(dut, "rx_b2_en"), rd_u(dut, "rx_b3_en"))
    frame_ok = rd_u(dut, "rx_frame_ok")
    return got, crc_ok, ens, frame_ok

def check_rx(dut, bits, q_codes, tag):
    got, crc_ok, ens, frame_ok = rx_read(dut)
    u, exp_crc, exp_ens = rx_expected(bits, q_codes)
    for key in ("mode_id", "anchor_val", "b0_mid", "b0_side",
                "b1_mid_q", "b1_side_q", "b2_mid_q", "b2_side_q"):
        assert got[key] == u[key], f"{tag}: {key} DUT={got[key]} REF={u[key]}"
    assert crc_ok == exp_crc, f"{tag}: crc_ok {crc_ok:05b} != {exp_crc:05b}"
    assert ens == exp_ens, f"{tag}: D5 enables {ens} != {exp_ens} (q={q_codes})"
    assert frame_ok == int(u["crc_ok"]["hdr"]), f"{tag}: frame_ok mismatch"

async def rx_frame(dut, bits, pad, q_codes=Q_FULL, tag=""):
    """Drive one RX frame bit-by-bit. With continuous i_bit_valid, o_valid rises
    exactly N cycles after the arm edge; it is a 1-cycle pulse."""
    n = N_PAD if pad else N_CORE
    assert len(bits) == n, f"{tag}: expected {n} bits, got {len(bits)}"
    await FallingEdge(sig(dut, "clk"))
    assert rd_u(dut, "rx_busy") == 0, f"{tag}: RX busy before start"
    wr(dut, "rx_pad42", int(pad))
    for name, k in zip(("rx_q1", "rx_q2", "rx_q3"), q_codes):
        wr(dut, name, k, 8)
    wr(dut, "rx_bit_valid", 0)
    wr(dut, "rx_start", 1)
    await RisingEdge(sig(dut, "clk"))                 # E0: arm edge
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rx_start", 0)
    for k, b in enumerate(bits):
        wr(dut, "rx_bit", b)
        wr(dut, "rx_bit_valid", 1)
        await RisingEdge(sig(dut, "clk"))             # E_{k+1}: samples bit k
        await FallingEdge(sig(dut, "clk"))
    wr(dut, "rx_bit_valid", 0)
    await ReadOnly()
    assert rd_u(dut, "rx_valid") == 1, f"{tag}: o_valid not set at N"
    assert rd_u(dut, "rx_busy") == 0, f"{tag}: busy not cleared at o_valid"
    check_rx(dut, bits, q_codes, tag)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert rd_u(dut, "rx_valid") == 0, f"{tag}: o_valid not a 1-clk pulse"

async def round_trip(dut, f, pad, tag):
    rb = ref_bits(f, pad)
    tb = await tx_frame(dut, f, pad, tag)
    assert tb == rb, f"{tag}: TX stream != pack_dl_mode0 (first diff at {next(i for i,(a,b) in enumerate(zip(tb,rb)) if a!=b)})"
    if pad:
        assert tb[N_CORE:] == [0] * 42, f"{tag}: SR-2 pad not all zero"
    await rx_frame(dut, tb, pad, Q_FULL, tag=tag)
    return tb

@cocotb.test()
async def test_t1_reset_latency_handshake(dut):
    """Reset/idle, exact 384/426-cycle latencies, pulses, start-while-busy ignored."""
    await start_and_reset(dut)
    for _ in range(4):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for v in ("tx_busy", "tx_bit_valid", "tx_last", "rx_busy", "rx_valid"):
            assert rd_u(dut, v) == 0, f"spurious {v} while idle"

    f0 = dict(mode_id=0, anchor_val=0, b0_mid_e=0, b0_mid_q=[0] * 6,
              b0_side_e=0, b0_side_q=[0] * 6, b1_mid_q=[0] * 6, b1_side_q=[0] * 6,
              b2_mid_q=[0] * 6, b2_side_q=[0] * 6)
    for pad in (0, 1):
        tb = await round_trip(dut, f0, pad, f"T1 pad={pad}")
        assert tb[:18] == [0] * 18 and tb[374:384] == [0] * 10  # hdr=0, b3 crc=0, tail=0

    # TX start while busy is ignored (ASSUMPTION A1): garbage mid-frame request.
    rng = random.Random(1)
    f = rand_frame(rng)
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "tx_mode_id", f["mode_id"], 4)
    wr(dut, "tx_anchor_val", f["anchor_val"], 14)
    wr(dut, "tx_b0_mid_e", f["b0_mid_e"], 4)
    wr(dut, "tx_b0_side_e", f["b0_side_e"], 4)
    for name, w in WIDTHS.items():
        wr(dut, "tx_" + name, pack_flat(f[name], w), 6 * w)
    wr(dut, "tx_pad42", 0)
    wr(dut, "tx_start", 1)
    await RisingEdge(sig(dut, "clk"))                 # accept
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "tx_start", 0)
    bits = []
    for k in range(N_CORE):
        if k == 100:                                  # garbage request mid-frame
            wr(dut, "tx_start", 1)                    # sampled at E_{k+1} while busy
            wr(dut, "tx_anchor_val", 0x3FFF, 14)
            wr(dut, "tx_b0_mid_q", pack_flat([32767] * 6, 16), 96)
        await ReadOnly()
        assert rd_u(dut, "tx_bit_idx") == k
        bits.append(rd_u(dut, "tx_bit"))
        await RisingEdge(sig(dut, "clk"))
        await FallingEdge(sig(dut, "clk"))
        if k == 100:
            wr(dut, "tx_start", 0)
    assert bits == ref_bits(f, 0), "T1: mid-frame start was not ignored"
    LOG.info("T1 PASS: TX bit k in cycle k after accept; busy low at N; RX o_valid at N "
             "(N=384: %.2f us, N=426: %.2f us @%.0f MHz); 1-clk pulses; busy gating OK",
             N_CORE / FCLK_MHZ, N_PAD / FCLK_MHZ, FCLK_MHZ)

@cocotb.test()
async def test_t2_random_round_trip_100(dut):
    """100 seeded random frames, bit-exact 384-bit AND 426-bit round-trips."""
    await start_and_reset(dut)
    rng = random.Random(0xC0DEC0DE)
    n = 100
    for k in range(n):
        f = rand_frame(rng)
        await round_trip(dut, f, 0, f"T2 #{k}/384")
        await round_trip(dut, f, 1, f"T2 #{k}/426")
    LOG.info("T2 PASS: %d random frames bit-exact at 384 and 426 bits "
             "(pack_dl_mode0 -> TX -> RX -> unpack_dl_mode0)", n)

@cocotb.test()
async def test_t3_exhaustive_single_bit_flips(dut):
    """All 384 single-bit flips: exact CRC failure mapping + D5 gating + fields."""
    await start_and_reset(dut)
    rng = random.Random(0xB1DF11)
    f = rand_frame(rng)
    base = ref_bits(f, 0)
    # bit index -> crc_ok bit position ({b3,b2,b1,b0,hdr}); None = tail uncovered
    def fail_bit(p):
        if p < 30:   return 0
        if p < 240:  return 1
        if p < 340:  return 2
        if p < 374:  return 3
        if p < 378:  return 4
        return None
    counts = {}
    for p in range(N_CORE):
        flipped = list(base)
        flipped[p] ^= 1
        await rx_frame(dut, flipped, 0, Q_FULL, tag=f"T3 flip {p}")
        fb = fail_bit(p)
        exp = 0b11111 if fb is None else (0b11111 ^ (1 << fb))
        assert rd_u(dut, "rx_crc_ok") == exp, f"T3 flip {p}: crc_ok mapping wrong"
        # D5 consequence with full confidence (also checked vs reference in rx_frame):
        ens = tuple(rd_u(dut, s) for s in ("rx_b0_en", "rx_b1_en", "rx_b2_en", "rx_b3_en"))
        if fb is None:   exp_ens = (1, 1, 1, 1)       # tail: uncovered, everything decodes
        elif fb == 0:    exp_ens = (0, 0, 0, 0)       # hdr: whole frame invalid
        elif fb == 1:    exp_ens = (0, 0, 0, 0)       # b0: PLC + all uppers muted
        elif fb == 2:    exp_ens = (1, 0, 1, 1)       # b1 muted only
        elif fb == 3:    exp_ens = (1, 1, 0, 1)       # b2 muted only
        else:            exp_ens = (1, 1, 1, 0)       # b3 muted only
        assert ens == exp_ens, f"T3 flip {p}: enables {ens} != {exp_ens}"
        assert rd_u(dut, "rx_frame_ok") == (0 if fb == 0 else 1)
        counts[fb] = counts.get(fb, 0) + 1
    assert counts == {0: 30, 1: 210, 2: 100, 3: 34, 4: 4, None: 6}, counts
    LOG.info("T3 PASS: 384/384 flips mapped exactly: hdr=30 b0=210 b1=100 b2=34 b3=4 tail=6; "
             "fields bit-exact vs unpack_dl_mode0 on every corrupted frame")

@cocotb.test()
async def test_t4_d5_threshold_sweep(dut):
    """All 256 Q0.8 codes per band vs partial_decode_gate; CRC failure dominates."""
    await start_and_reset(dut)
    rng = random.Random(0xD5D5)
    f = rand_frame(rng)
    base = ref_bits(f, 0)
    await rx_frame(dut, base, 0, Q_FULL, tag="T4 clean")
    # Enables are combinational over registered CRC results + live q inputs:
    # sweep q while idle (documented RX interface behavior).
    for band in range(3):
        for k in range(256):
            q = [255, 255, 255]
            q[band] = k
            for name, kk in zip(("rx_q1", "rx_q2", "rx_q3"), q):
                wr(dut, name, kk, 8)
            await FallingEdge(sig(dut, "clk"))
            await ReadOnly()
            _, exp_crc, exp_ens = rx_expected(base, q)
            assert rd_u(dut, "rx_crc_ok") == exp_crc == 0b11111
            ens = tuple(rd_u(dut, s) for s in ("rx_b0_en", "rx_b1_en", "rx_b2_en", "rx_b3_en"))
            assert ens == exp_ens, f"T4 band{band+1} q={k}: {ens} != {exp_ens}"
    # Explicit boundary codes (ceil(t*256)): 230/231, 204/205, 153/154.
    for band, lo, hi in ((1, 230, 231), (2, 204, 205), (3, 153, 154)):
        for k, want in ((lo, 0), (hi, 1)):
            q = [255, 255, 255]
            q[band - 1] = k
            for name, kk in zip(("rx_q1", "rx_q2", "rx_q3"), q):
                wr(dut, name, kk, 8)
            await FallingEdge(sig(dut, "clk"))
            await ReadOnly()
            assert rd_u(dut, f"rx_b{band}_en") == want, f"T4 boundary b{band} q={k}"
    # A b1 CRC failure keeps b1 muted even at full confidence; b2/b3 still decode.
    flipped = list(base)
    flipped[240] ^= 1
    await rx_frame(dut, flipped, 0, Q_FULL, tag="T4 b1 fail, q full")
    # A header failure mutes everything even at full confidence (vs gate reference).
    flipped = list(base)
    flipped[0] ^= 1
    await rx_frame(dut, flipped, 0, Q_FULL, tag="T4 hdr fail, q full")
    LOG.info("T4 PASS: 3x256 Q0.8 codes bit-exact vs partial_decode_gate "
             "(thresholds %s -> Q0.8 codes 231/205/154); CRC failure dominates q", D5_THRESHOLDS)

@cocotb.test()
async def test_t5_directed_streaming_stalls(dut):
    """mode_id sweep, sample rails, anchors; back-to-back period N+1; RX stalls."""
    await start_and_reset(dut)
    rng = random.Random(5)
    # mode_id is a header passthrough: pack_dl_mode0 keeps Mode 0 layout for any id.
    for mid in range(16):
        f = rand_frame(rng, mode_id=mid)
        await round_trip(dut, f, 0, f"T5 mode {mid}")
    corners = []
    for e in (0, 15):
        for v in (-32768, 32767, 0, -1, 1):
            f = dict(mode_id=0, anchor_val=0x3FFF if e else 0,
                     b0_mid_e=e, b0_mid_q=[v] * 6, b0_side_e=15 - e, b0_side_q=[-v if v != -32768 else 32767] * 6,
                     b1_mid_q=[-512 if v < 0 else 511] * 6, b1_side_q=[-32 if v < 0 else 31] * 6,
                     b2_mid_q=[-4 if v < 0 else 3] * 6, b2_side_q=[-2 if v < 0 else 1] * 6)
            corners.append(f)
    for k, f in enumerate(corners):
        await round_trip(dut, f, 0, f"T5 corner {k}")
        await round_trip(dut, f, 1, f"T5 corner {k}/426")

    # Back-to-back TX: re-arm on the first cycle busy is low -> period N+1 clk.
    f = rand_frame(rng)
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "tx_mode_id", f["mode_id"], 4)
    wr(dut, "tx_anchor_val", f["anchor_val"], 14)
    wr(dut, "tx_b0_mid_e", f["b0_mid_e"], 4)
    wr(dut, "tx_b0_side_e", f["b0_side_e"], 4)
    for name, w in WIDTHS.items():
        wr(dut, "tx_" + name, pack_flat(f[name], w), 6 * w)
    wr(dut, "tx_pad42", 0)
    wr(dut, "tx_start", 1)
    await RisingEdge(sig(dut, "clk"))                 # accept #1
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "tx_start", 0)
    periods = []
    for rep in range(3):
        cnt = 0
        while True:
            await ReadOnly()
            if rd_u(dut, "tx_busy") == 0:
                break
            cnt += 1
            await RisingEdge(sig(dut, "clk"))
        periods.append(cnt)
        await FallingEdge(sig(dut, "clk"))
        wr(dut, "tx_start", 1)
        await RisingEdge(sig(dut, "clk"))             # next accept
        await FallingEdge(sig(dut, "clk"))
        wr(dut, "tx_start", 0)
    assert periods == [N_CORE, N_CORE, N_CORE], periods
    LOG.info("T5 streaming: TX busy spans %d clk; re-arm next cycle -> period %d clk "
             "(%.2f us/frame @%.0f MHz)", N_CORE, N_CORE + 1, (N_CORE + 1) / FCLK_MHZ, FCLK_MHZ)

    # RX with stalls + a start-while-busy pulse: results still bit-exact.
    f = rand_frame(rng)
    bits = ref_bits(f, 0)
    stalls = {5: 3, 100: 2, 379: 4}
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rx_pad42", 0)
    for name, kk in zip(("rx_q1", "rx_q2", "rx_q3"), Q_FULL):
        wr(dut, name, kk, 8)
    wr(dut, "rx_bit_valid", 0)
    wr(dut, "rx_start", 1)
    await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rx_start", 0)
    for k, b in enumerate(bits):
        if k in stalls:
            wr(dut, "rx_bit_valid", 0)
            for s in range(stalls[k]):
                if k == 100 and s == 0:               # start while busy: must be ignored
                    wr(dut, "rx_start", 1)
                await RisingEdge(sig(dut, "clk"))
                await FallingEdge(sig(dut, "clk"))
                wr(dut, "rx_start", 0)
        wr(dut, "rx_bit", b)
        wr(dut, "rx_bit_valid", 1)
        await RisingEdge(sig(dut, "clk"))
        await FallingEdge(sig(dut, "clk"))
    wr(dut, "rx_bit_valid", 0)
    await ReadOnly()
    assert rd_u(dut, "rx_valid") == 1
    check_rx(dut, bits, Q_FULL, "T5 stalled RX")
    LOG.info("T5 PASS: 16 mode_ids + %d corner frames (384/426), period %d clk, "
             "RX stall gating + start-while-busy ignored", len(corners), N_CORE + 1)
