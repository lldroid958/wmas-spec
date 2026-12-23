# =============================================================================
# tb/test_ctrl_sc_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS M2-CTRL-1 completion: ctrl_sc_pack, ctrl_sc_unpack, ctrl_standby_sel.
# Imports ctrl_plane DIRECTLY from reference/wmas_ref (no re-modeling).
#   T1: Known vectors (zero, max, alternating, spec examples) + reset/latency/
#       start-while-busy gating -> bit-exact match vs pack_dl_control().
#   T2: Loopback ctrl_sc_pack -> ctrl_sc_unpack recovers exact fields with
#       crc_ok == 1 and tail_zero_ok == 1, plus back-to-back 60-clk period.
#   T3: Exhaustive 80 single-bit flips across all 4 regions (header, crc16,
#       reserved, tail) -> exact crc_ok / tail_zero_ok & field match vs
#       unpack_dl_control().
#   T4: Randomized fuzz (250 frames, clean + corrupted) vs pack_dl_control /
#       unpack_dl_control / dl_control_crc.
#   T5: ctrl_standby_sel vs select_standby_slot on nominal, 15.999 vs 16.000 MHz
#       boundaries (+/-), deterministic tie-break, no-valid-candidate, sparse
#       cand_valid masks, and 200 randomized candidate tables.
# =============================================================================
import logging
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer


def _spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else []
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "ctrl_plane.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.ctrl_plane import (  # direct reference import
    CTRL_PAYLOAD_BITS,
    REMAP_STANDBY_MIN_SEP_MHZ,
    dl_control_crc,
    pack_dl_control,
    select_standby_slot,
    unpack_dl_control,
)

LOG = logging.getLogger("wmas.tb.ctrl_sc")
CLK_NS = 10
LAT_CYCLES = 59       # E0 accept -> E1..E58 (58 CRC shifts) -> E59 valid pulse
MAX_CANDS = 8
FREQ_W = 24
MIN_SEP_KHZ = int(round(REMAP_STANDBY_MIN_SEP_MHZ * 1000.0))  # 16000 kHz
RES_MASK = (1 << 34) - 1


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


def bits_to_u80(bits):
    assert len(bits) == CTRL_PAYLOAD_BITS
    v = 0
    for b in bits:
        v = (v << 1) | (int(b) & 1)
    return v


def u80_to_bits(val):
    return [(int(val) >> (CTRL_PAYLOAD_BITS - 1 - i)) & 1 for i in range(CTRL_PAYLOAD_BITS)]


def pack_cands_flat(freqs_khz):
    assert len(freqs_khz) <= MAX_CANDS
    bus = 0
    for i, f in enumerate(freqs_khz):
        bus |= (int(f) & ((1 << FREQ_W) - 1)) << (FREQ_W * i)
    return bus


async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for name in (
        "pack_start", "pack_epoch", "pack_next_epoch",
        "pack_activation_delta", "pack_map_id", "pack_reserved",
        "unpack_start", "unpack_payload",
        "sel_primary_freq_khz", "sel_cand_freq_khz", "sel_cand_valid",
    ):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for v in (
            "pack_busy", "pack_valid", "pack_payload",
            "unpack_busy", "unpack_valid", "unpack_epoch", "unpack_next_epoch",
            "unpack_activation_delta", "unpack_map_id", "unpack_reserved",
            "unpack_tail", "unpack_rx_crc", "unpack_calc_crc",
            "unpack_crc_ok", "unpack_tail_zero_ok",
        ):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(sig(dut, "clk"))


async def run_pack(dut, epoch, next_epoch, activation_delta, map_id, reserved,
                   check_cycles=True, disturb_mid=False, tag=""):
    """Drive one frame into ctrl_sc_pack; verify exact 59-clk latency & 1-clk valid."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    assert rd_u(dut, "pack_busy") == 0, f"{tag}: pack_busy high before start"
    wr(dut, "pack_epoch", epoch, 4)
    wr(dut, "pack_next_epoch", next_epoch, 4)
    wr(dut, "pack_activation_delta", activation_delta, 12)
    wr(dut, "pack_map_id", map_id, 4)
    wr(dut, "pack_reserved", reserved, 34)
    wr(dut, "pack_start", 1, 1)
    await RisingEdge(clk)                    # E0: accept edge
    await FallingEdge(clk)
    wr(dut, "pack_start", 0, 1)

    for cyc in range(1, LAT_CYCLES):         # E1..E58 (58 CRC shifts)
        if disturb_mid and cyc == 20:
            wr(dut, "pack_start", 1, 1)      # must be ignored while busy
            wr(dut, "pack_epoch", epoch ^ 0xF, 4)
            wr(dut, "pack_reserved", reserved ^ RES_MASK, 34)
        if check_cycles:
            await ReadOnly()
            assert rd_u(dut, "pack_busy") == 1, f"{tag}: pack_busy dropped at cyc {cyc - 1}"
            assert rd_u(dut, "pack_valid") == 0, f"{tag}: pack_valid early at cyc {cyc - 1}"
        await RisingEdge(clk)
        if disturb_mid and cyc == 20:
            await FallingEdge(clk)
            wr(dut, "pack_start", 0, 1)

    # Between E58 and E59 (ST_FINAL): still busy, valid still 0
    if check_cycles:
        await ReadOnly()
        assert rd_u(dut, "pack_busy") == 1, f"{tag}: pack_busy dropped before ST_FINAL"
        assert rd_u(dut, "pack_valid") == 0, f"{tag}: pack_valid early before ST_FINAL"

    await RisingEdge(clk)                    # E59: ST_FINAL -> ST_IDLE, valid rises
    await ReadOnly()
    assert rd_u(dut, "pack_valid") == 1, f"{tag}: pack_valid not set at cyc {LAT_CYCLES}"
    assert rd_u(dut, "pack_busy") == 0, f"{tag}: pack_busy not cleared at cyc {LAT_CYCLES}"
    payload = rd_u(dut, "pack_payload")

    await RisingEdge(clk)                    # E60: valid must clear (1-clk pulse)
    await ReadOnly()
    assert rd_u(dut, "pack_valid") == 0, f"{tag}: pack_valid not a 1-cycle pulse"
    assert rd_u(dut, "pack_payload") == payload, f"{tag}: pack_payload did not hold"
    return payload


async def run_unpack(dut, payload, check_cycles=True, disturb_mid=False, tag=""):
    """Drive one 80-bit payload into ctrl_sc_unpack; verify latency & return dict."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    assert rd_u(dut, "unpack_busy") == 0, f"{tag}: unpack_busy high before start"
    wr(dut, "unpack_payload", payload, 80)
    wr(dut, "unpack_start", 1, 1)
    await RisingEdge(clk)                    # E0: accept edge
    await FallingEdge(clk)
    wr(dut, "unpack_start", 0, 1)

    for cyc in range(1, LAT_CYCLES):         # E1..E58
        if disturb_mid and cyc == 25:
            wr(dut, "unpack_start", 1, 1)    # must be ignored while busy
            wr(dut, "unpack_payload", payload ^ ((1 << 80) - 1), 80)
        if check_cycles:
            await ReadOnly()
            assert rd_u(dut, "unpack_busy") == 1, f"{tag}: unpack_busy dropped at cyc {cyc - 1}"
            assert rd_u(dut, "unpack_valid") == 0, f"{tag}: unpack_valid early at cyc {cyc - 1}"
        await RisingEdge(clk)
        if disturb_mid and cyc == 25:
            await FallingEdge(clk)
            wr(dut, "unpack_start", 0, 1)

    if check_cycles:
        await ReadOnly()
        assert rd_u(dut, "unpack_busy") == 1, f"{tag}: unpack_busy dropped before ST_FINAL"
        assert rd_u(dut, "unpack_valid") == 0, f"{tag}: unpack_valid early before ST_FINAL"

    await RisingEdge(clk)                    # E59: ST_FINAL -> ST_IDLE
    await ReadOnly()
    assert rd_u(dut, "unpack_valid") == 1, f"{tag}: unpack_valid not set at cyc {LAT_CYCLES}"
    assert rd_u(dut, "unpack_busy") == 0, f"{tag}: unpack_busy not cleared at cyc {LAT_CYCLES}"
    got = dict(
        epoch=rd_u(dut, "unpack_epoch"),
        next_epoch=rd_u(dut, "unpack_next_epoch"),
        activation_delta=rd_u(dut, "unpack_activation_delta"),
        map_id=rd_u(dut, "unpack_map_id"),
        reserved=rd_u(dut, "unpack_reserved"),
        tail=rd_u(dut, "unpack_tail"),
        rx_crc=rd_u(dut, "unpack_rx_crc"),
        calc_crc=rd_u(dut, "unpack_calc_crc"),
        crc_ok=rd_u(dut, "unpack_crc_ok"),
        tail_zero_ok=rd_u(dut, "unpack_tail_zero_ok"),
    )

    await RisingEdge(clk)                    # E60: verify 1-cycle valid pulse
    await ReadOnly()
    assert rd_u(dut, "unpack_valid") == 0, f"{tag}: unpack_valid not a 1-cycle pulse"
    return got


def check_unpack_vs_ref(got, payload, tag=""):
    ref = unpack_dl_control(u80_to_bits(payload))
    exp_calc_crc = dl_control_crc(
        ref["epoch"], ref["next_epoch"], ref["activation_delta"],
        ref["map_id"], ref["reserved"],
    )
    assert got["epoch"] == ref["epoch"], f"{tag}: epoch {got['epoch']} != {ref['epoch']}"
    assert got["next_epoch"] == ref["next_epoch"], f"{tag}: next_epoch mismatch"
    assert got["activation_delta"] == ref["activation_delta"], f"{tag}: act_delta mismatch"
    assert got["map_id"] == ref["map_id"], f"{tag}: map_id mismatch"
    assert got["reserved"] == ref["reserved"], f"{tag}: reserved mismatch"
    assert got["tail"] == ref["tail"], f"{tag}: tail {got['tail']} != {ref['tail']}"
    assert got["rx_crc"] == ref["crc"], f"{tag}: rx_crc {got['rx_crc']:#06x} != {ref['crc']:#06x}"
    assert got["calc_crc"] == exp_calc_crc, f"{tag}: calc_crc {got['calc_crc']:#06x} != {exp_calc_crc:#06x}"
    assert got["crc_ok"] == int(ref["crc_ok"]), f"{tag}: crc_ok {got['crc_ok']} != {int(ref['crc_ok'])}"
    assert got["tail_zero_ok"] == int(ref["tail"] == 0), f"{tag}: tail_zero_ok mismatch"


# ---- T1: Known vectors pack -> match pack_dl_control bit-for-bit ------------
@cocotb.test()
async def test_t1_known_vectors_pack(dut):
    """T1: Known header vectors (zero, max, alternating, spec) + busy gating."""
    await start_and_reset(dut)
    vectors = [
        ("all_zero",   0,      0,      0,      0,      0),
        ("all_max",    15,     15,     4095,   15,     RES_MASK),
        ("alt_1010",   0b1010, 0b0101, 0xAAA,  0b0101, 0x2AAAAAAAA),
        ("alt_0101",   0b0101, 0b1010, 0x555,  0b1010, 0x155555555),
        ("spec_1234",  1,      2,      3,      4,      0),
        ("spec_56100", 5,      6,      100,    0,      0),
        ("msb_only",   8,      0,      0,      0,      0),
        ("res_lsb",    0,      0,      0,      0,      1),
    ]
    for name, e, ne, ad, mi, res in vectors:
        exp_u80 = bits_to_u80(pack_dl_control(e, ne, ad, mi, res))
        got_u80 = await run_pack(
            dut, e, ne, ad, mi, res,
            check_cycles=True,
            disturb_mid=(name == "alt_1010"),
            tag=f"T1/{name}",
        )
        assert got_u80 == exp_u80, (
            f"T1/{name}: payload {got_u80:#022x} != ref {exp_u80:#022x}"
        )
        assert (got_u80 & 0x3F) == 0, f"T1/{name}: tail bits not zero"
    LOG.info("T1 PASS: %d known vectors match pack_dl_control() bit-for-bit", len(vectors))


# ---- T2: Loopback ctrl_sc_pack -> ctrl_sc_unpack ----------------------------
@cocotb.test()
async def test_t2_pack_unpack_loopback(dut):
    """T2: Pack->Unpack loopback recovers exact fields; back-to-back period check."""
    await start_and_reset(dut)
    vectors = [
        (0, 0, 0, 0, 0),
        (15, 15, 4095, 15, RES_MASK),
        (0b1010, 0b0101, 0x123, 0b1100, 0),
        (3, 4, 500, 7, 0x123456789 & RES_MASK),
        (9, 10, 2048, 12, 0x3F00FF00F & RES_MASK),
    ]
    for idx, (e, ne, ad, mi, res) in enumerate(vectors):
        packed = await run_pack(dut, e, ne, ad, mi, res, tag=f"T2/pack#{idx}")
        got = await run_unpack(
            dut, packed,
            check_cycles=True,
            disturb_mid=(idx == 2),
            tag=f"T2/unpack#{idx}",
        )
        check_unpack_vs_ref(got, packed, tag=f"T2#{idx}")
        assert (got["epoch"], got["next_epoch"], got["activation_delta"],
                got["map_id"], got["reserved"], got["tail"]) == (e, ne, ad, mi, res, 0)
        assert got["rx_crc"] == got["calc_crc"] == dl_control_crc(e, ne, ad, mi, res)
        assert got["crc_ok"] == 1 and got["tail_zero_ok"] == 1

    # Back-to-back pack re-arm on the cycle immediately following valid (60-clk period).
    clk = sig(dut, "clk")
    b2b = [(1, 2, 10, 3, 0), (4, 5, 20, 6, 0x55555555)]
    await FallingEdge(clk)
    wr(dut, "pack_epoch", b2b[0][0], 4)
    wr(dut, "pack_next_epoch", b2b[0][1], 4)
    wr(dut, "pack_activation_delta", b2b[0][2], 12)
    wr(dut, "pack_map_id", b2b[0][3], 4)
    wr(dut, "pack_reserved", b2b[0][4], 34)
    wr(dut, "pack_start", 1, 1)
    await RisingEdge(clk)                    # accept frame 0
    await FallingEdge(clk)
    wr(dut, "pack_start", 0, 1)
    for _ in range(LAT_CYCLES - 1):
        await RisingEdge(clk)
    await RisingEdge(clk)                    # valid for frame 0
    await ReadOnly()
    assert rd_u(dut, "pack_valid") == 1 and rd_u(dut, "pack_busy") == 0
    assert rd_u(dut, "pack_payload") == bits_to_u80(pack_dl_control(*b2b[0]))
    # Immediately arm frame 1 on the very next rising edge (no extra idle cycle).
    await FallingEdge(clk)
    wr(dut, "pack_epoch", b2b[1][0], 4)
    wr(dut, "pack_next_epoch", b2b[1][1], 4)
    wr(dut, "pack_activation_delta", b2b[1][2], 12)
    wr(dut, "pack_map_id", b2b[1][3], 4)
    wr(dut, "pack_reserved", b2b[1][4], 34)
    wr(dut, "pack_start", 1, 1)
    await RisingEdge(clk)                    # accept frame 1 (60 clk after frame 0)
    await FallingEdge(clk)
    wr(dut, "pack_start", 0, 1)
    for _ in range(LAT_CYCLES):
        await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "pack_valid") == 1 and rd_u(dut, "pack_busy") == 0
    assert rd_u(dut, "pack_payload") == bits_to_u80(pack_dl_control(*b2b[1]))
    LOG.info("T2 PASS: loopback exact + back-to-back 60-clk period verified")


# ---- T3: Single-bit flip in every region (exhaustive 80 bits) ---------------
@cocotb.test()
async def test_t3_single_bit_flips_all_regions(dut):
    """T3: All 80 single-bit flips across header, crc16, reserved, and tail."""
    await start_and_reset(dut)
    base_args = (3, 4, 500, 7, 0x123456789 & RES_MASK)
    base_u80 = await run_pack(dut, *base_args, check_cycles=False, tag="T3/base")
    assert base_u80 == bits_to_u80(pack_dl_control(*base_args))

    region_counts = {"header": 0, "crc16": 0, "reserved": 0, "tail": 0}
    # bit_idx 0 = MSB (payload[79]), bit_idx 79 = LSB (payload[0])
    for bit_idx in range(CTRL_PAYLOAD_BITS):
        corrupted = base_u80 ^ (1 << (CTRL_PAYLOAD_BITS - 1 - bit_idx))
        got = await run_unpack(dut, corrupted, check_cycles=False, tag=f"T3/bit{bit_idx}")
        check_unpack_vs_ref(got, corrupted, tag=f"T3/bit{bit_idx}")
        if bit_idx < 24:
            region = "header"
            assert got["crc_ok"] == 0 and got["tail_zero_ok"] == 1
        elif bit_idx < 40:
            region = "crc16"
            assert got["crc_ok"] == 0 and got["tail_zero_ok"] == 1
        elif bit_idx < 74:
            region = "reserved"
            assert got["crc_ok"] == 0 and got["tail_zero_ok"] == 1
        else:
            region = "tail"
            assert got["crc_ok"] == 1 and got["tail_zero_ok"] == 0
            assert got["tail"] != 0
        region_counts[region] += 1

    assert region_counts == {"header": 24, "crc16": 16, "reserved": 34, "tail": 6}, region_counts
    LOG.info("T3 PASS: 80/80 single-bit flips verified (%s)", region_counts)


# ---- T4: Randomized fuzz (250 frames) ---------------------------------------
@cocotb.test()
async def test_t4_randomized_fuzz_250(dut):
    """T4: 250 random frames matching pack_dl_control / unpack_dl_control."""
    await start_and_reset(dut)
    rng = random.Random(0xC7815C26)
    n_frames = 250
    for k in range(n_frames):
        e = rng.randrange(16)
        ne = rng.randrange(16)
        ad = rng.randrange(4096)
        mi = rng.randrange(16)
        res = rng.randrange(1 << 34)
        ref_u80 = bits_to_u80(pack_dl_control(e, ne, ad, mi, res))
        dut_u80 = await run_pack(dut, e, ne, ad, mi, res, check_cycles=False, tag=f"T4/p#{k}")
        assert dut_u80 == ref_u80, f"T4#{k}: pack mismatch"

        # Clean unpack
        got = await run_unpack(dut, dut_u80, check_cycles=False, tag=f"T4/u#{k}")
        check_unpack_vs_ref(got, dut_u80, tag=f"T4/clean#{k}")
        assert got["crc_ok"] == 1 and got["tail_zero_ok"] == 1

        # Every 5th frame, also test a random bit-flip corruption
        if (k % 5) == 0:
            flip_pos = rng.randrange(CTRL_PAYLOAD_BITS)
            bad_u80 = dut_u80 ^ (1 << (CTRL_PAYLOAD_BITS - 1 - flip_pos))
            got_bad = await run_unpack(dut, bad_u80, check_cycles=False, tag=f"T4/bad#{k}")
            check_unpack_vs_ref(got_bad, bad_u80, tag=f"T4/bad#{k}")
    LOG.info("T4 PASS: %d randomized frames (+50 corrupted) bit-exact", n_frames)


# ---- T5: Standby slot selector ----------------------------------------------
async def check_standby(dut, primary_khz, cands_khz, valid_mask, tag="", use_mhz_ref=True):
    """Drive ctrl_standby_sel and verify against select_standby_slot()."""
    wr(dut, "sel_primary_freq_khz", primary_khz, FREQ_W)
    wr(dut, "sel_cand_freq_khz", pack_cands_flat(cands_khz), MAX_CANDS * FREQ_W)
    wr(dut, "sel_cand_valid", valid_mask, MAX_CANDS)
    await Timer(1, "ns")

    got_valid = rd_u(dut, "sel_valid")
    got_idx = rd_u(dut, "sel_idx")
    got_freq = rd_u(dut, "sel_freq_khz")

    # Build the pre-ranked list of active (valid_mask=1) candidates
    active = [(i, cands_khz[i]) for i in range(len(cands_khz)) if (valid_mask >> i) & 1]
    try:
        if use_mhz_ref:
            ref_mhz = select_standby_slot(
                primary_khz / 1000.0,
                [f / 1000.0 for _, f in active],
            )
            ref_khz = int(round(ref_mhz * 1000.0))
        else:
            # Exact integer-kHz call avoids IEEE-754 decimal subtraction artifacts
            # (e.g. 527.833 - 511.833 = 15.999999999999943) on arbitrary 1-kHz grid steps.
            ref_khz = int(select_standby_slot(
                float(primary_khz),
                [float(f) for _, f in active],
                min_sep_mhz=float(MIN_SEP_KHZ),
            ))
        ref_valid = 1
        ref_idx = next(i for i, f in active if f == ref_khz and abs(f - primary_khz) >= MIN_SEP_KHZ)
    except ValueError:
        ref_valid = 0
        ref_idx = 0
        ref_khz = 0

    assert got_valid == ref_valid, f"{tag}: sel_valid {got_valid} != {ref_valid}"
    assert got_idx == ref_idx, f"{tag}: sel_idx {got_idx} != {ref_idx}"
    assert got_freq == ref_khz, f"{tag}: sel_freq_khz {got_freq} != {ref_khz}"


@cocotb.test()
async def test_t5_standby_selector(dut):
    """T5: Standby selector nominal, 15.999/16.000 MHz boundary, tie-break, none, fuzz."""
    await start_and_reset(dut)

    # Directed cases (all integer-MHz primaries -> exact in binary float & integer kHz)
    directed = [
        # (tag, primary_khz, cands_khz, valid_mask)
        ("exact_pos_16000",   650000, [666000, 0, 0, 0, 0, 0, 0, 0], 0b00000001),
        ("exact_neg_16000",   650000, [634000, 0, 0, 0, 0, 0, 0, 0], 0b00000001),
        ("reject_pos_15999",  650000, [665999, 0, 0, 0, 0, 0, 0, 0], 0b00000001),
        ("reject_neg_15999",  650000, [634001, 0, 0, 0, 0, 0, 0, 0], 0b00000001),
        ("boundary_pair_pos", 650000, [665999, 666000, 680000, 0, 0, 0, 0, 0], 0b00000111),
        ("boundary_pair_neg", 650000, [634001, 634000, 620000, 0, 0, 0, 0, 0], 0b00000111),
        ("rank_order_first",  650000, [655000, 670000, 666000, 700000, 0, 0, 0, 0], 0b00001111),
        ("tie_equidistant_a", 650000, [666000, 634000, 0, 0, 0, 0, 0, 0], 0b00000011),
        ("tie_equidistant_b", 650000, [634000, 666000, 0, 0, 0, 0, 0, 0], 0b00000011),
        ("tie_identical_f",   650000, [651000, 675000, 675000, 0, 0, 0, 0, 0], 0b00000111),
        ("last_slot_only",    650000, [650000, 651000, 655000, 660000, 665000, 665999, 634001, 666000], 0xFF),
        ("none_all_close",    650000, [650000, 651000, 660000, 665999, 634001, 640000, 649999, 650001], 0xFF),
        ("none_mask_zero",    650000, [700000, 600000, 666000, 634000, 0, 0, 0, 0], 0x00),
        ("masked_out_first",  650000, [700000, 652000, 630000, 680000, 0, 0, 0, 0], 0b00001110),
        ("masked_all_elig",   650000, [700000, 652000, 630000, 665999, 0, 0, 0, 0], 0b00001010),
        ("extreme_u24_span",  0,      [15999, 16000, 16777215, 0, 0, 0, 0, 0], 0b00000111),
        ("extreme_u24_high",  16777215, [16761216, 16761215, 0, 0, 0, 0, 0, 0], 0b00000111),
    ]
    for tag, prim, cands, mask in directed:
        await check_standby(dut, prim, cands, mask, tag=f"T5/{tag}", use_mhz_ref=True)

    # Randomized sweep (200 cases) with heavy boundary weighting (+/-15999, +/-16000, +/-16001)
    rng = random.Random(0x57A4DB7)
    for k in range(200):
        prim = rng.randint(470000, 960000)
        cands = []
        for _ in range(MAX_CANDS):
            r = rng.random()
            if r < 0.35:
                delta = rng.choice([-16001, -16000, -15999, 15999, 16000, 16001])
                cands.append(prim + delta)
            else:
                cands.append(rng.randint(470000, 960000))
        mask = rng.randrange(1 << MAX_CANDS)
        await check_standby(dut, prim, cands, mask, tag=f"T5/rand#{k}", use_mhz_ref=False)

    LOG.info("T5 PASS: %d directed + 200 randomized standby-selector cases exact", len(directed))
