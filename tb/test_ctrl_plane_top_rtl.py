# =============================================================================
# tb/test_ctrl_plane_top_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus 12)
# Task 22: unified ctrl_plane_top (remap_fsm + ctrl_standby_sel + ctrl_sc_pack
# + ctrl_sc_unpack). Imports ctrl_plane DIRECTLY from reference/wmas_ref
# (no re-modeling). Bit-exact targets: RemapFixed (primary), cross-checked
# against the float RemapStateMachine on every frame; pack_dl_control /
# unpack_dl_control / dl_control_crc / select_standby_slot.
#
# Timing contract under test (frame_tick accepted at edge T):
#   T    : FSM update visible (fsm_out_valid=1), ema/state/counters == RemapFixed
#   T+1  : remap_triggered / return_triggered pulse; selected_standby_* latched
#   T+61 : tx_sc_valid 1-clk pulse (2-clk glue + 59-clk packer latency)
#   RX   : start accept R0 -> rx_payload_valid at R59 (59-clk unpacker latency)
#
#   T1: nominal hold + TX/RX loopback (bit-exact vs pack/unpack), remap_enable
#       freeze glue, tx_dropped pulse/sticky on busy launch, exact latency.
#   T2: degraded burst -> swap on the EXACT RemapFixed frame (frame 9 of the
#       0 dB burst from a 20 dB seed); standby selection == select_standby_slot
#       (15.999 MHz rejected / 16.000 MHz accepted, lowest eligible index);
#       beacon carries remap map/next_epoch/activation_delta; epoch+1 wrap;
#       selection latch holds when the candidate table is withdrawn.
#   T3: dwell-gated return at standby frame 100; cooldown suppresses re-swap
#       for exactly 100 frames even though EMA crosses t_swap at burst frame
#       26; re-swap at burst frame 101; no-candidate trigger path (sticky flag,
#       active-map beacon); post-cooldown re-selection with a new table.
#   T4: single-bit flips in header/CRC/reserved -> rx_payload_valid=1,
#       rx_crc_ok=0; tail flip -> crc_ok=1, tail_zero_ok=0; rx_dropped glue;
#       all decoded fields bit-exact vs unpack_dl_control().
# =============================================================================
import logging
import os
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
from wmas_ref.ctrl_plane import (  # direct reference import — no re-modeling
    CTRL_DEFAULT_MAP_ID,
    CTRL_PAYLOAD_BITS,
    REMAP_COOLDOWN_FRAMES,
    REMAP_DWELL_FRAMES,
    REMAP_STANDBY_MIN_SEP_MHZ,
    RemapFixed,
    RemapStateMachine,
    dl_control_crc,
    pack_dl_control,
    remap_quant_snr_q8,
    select_standby_slot,
    unpack_dl_control,
)

LOG = logging.getLogger("wmas.tb.ctrl_plane_top")
CLK_NS = 10
PACK_LAT = 59                      # accept -> valid (merged ctrl_sc TB contract)
LAUNCH_DLY = 2                     # frame_tick -> pack accept (top glue)
TX_LAT = LAUNCH_DLY + PACK_LAT     # 61: frame_tick -> tx_sc_valid

MAX_CANDS = int(os.environ.get("TEST_MAX_CANDS", "8"))
IDX_W = int(os.environ.get("TEST_IDX_W", "3"))
FREQ_W = int(os.environ.get("TEST_FREQ_W", "24"))
MIN_SEP_KHZ = int(os.environ.get("TEST_MIN_SEP_KHZ", "16000"))
assert (1 << IDX_W) >= MAX_CANDS, "need 2**IDX_W >= MAX_CANDS"
assert FREQ_W >= 20, "directed kHz tables need FREQ_W >= 20"
if "TEST_MIN_SEP_KHZ" not in os.environ:
    # zero-fallback mirror check against params-backed reference constant
    assert MIN_SEP_KHZ == int(round(REMAP_STANDBY_MIN_SEP_MHZ * 1000.0))
DEFAULT_PARAMS = (MAX_CANDS == 8 and IDX_W == 3 and FREQ_W == 24 and MIN_SEP_KHZ == 16000)
assert REMAP_DWELL_FRAMES == 100 and REMAP_COOLDOWN_FRAMES == 100  # pinned-frame math

SEED_DB = 20.0                     # exact Q8.8 multiples: quantization is identity
HIGH_DB = 30.0
LOW_DB = 0.0
PRIM_KHZ = 650000
RMAP = 5                           # coordinator-assigned standby map id (T2)
AD = 100                           # remap activation delta (T2)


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


def rd_s24(dut, name):
    v = rd_u(dut, name)
    return v - (1 << 24) if v >= (1 << 23) else v


def bits_to_u80(bits):
    assert len(bits) == CTRL_PAYLOAD_BITS
    v = 0
    for b in bits:
        v = (v << 1) | (int(b) & 1)
    return v


def u80_to_bits(val):
    return [(int(val) >> (CTRL_PAYLOAD_BITS - 1 - i)) & 1 for i in range(CTRL_PAYLOAD_BITS)]


def quant(db):
    return remap_quant_snr_q8(db)


def pack_cands_flat(freqs_khz):
    bus = 0
    for i, f in enumerate(freqs_khz[:MAX_CANDS]):
        bus |= (int(f) & ((1 << FREQ_W) - 1)) << (FREQ_W * i)
    return bus


def mk_table(prim_khz, entries):
    ent = list(entries[:MAX_CANDS])
    cands = ent + [0] * (MAX_CANDS - len(ent))
    mask = (1 << len(ent)) - 1
    return (prim_khz, cands, mask)


def ref_sel(table):
    """Exact integer-kHz call (avoids IEEE-754 decimal subtraction artifacts)."""
    prim, cands, mask = table
    active = [(i, f) for i, f in enumerate(cands) if (mask >> i) & 1]
    try:
        fk = int(select_standby_slot(
            float(prim), [float(f) for _, f in active],
            min_sep_mhz=float(MIN_SEP_KHZ),
        ))
        idx = next(i for i, f in active if f == fk and abs(f - prim) >= MIN_SEP_KHZ)
        return 1, idx, fk
    except ValueError:
        return 0, 0, 0


def new_mirror():
    return dict(sel_ok=0, slot=0, freq=0, no_cand=0)


def exp_fields(info, mirror, state):
    """ASSUMPTION A3 field mux, mirrored bit-exactly from the RTL contract."""
    e = info["epoch"]
    if state == "standby" and mirror["sel_ok"]:
        return (e, (e + 1) & 0xF, info["ad"], info["rmap"])
    return (e, e, 0, info["amap"])


async def set_table(dut, table, check_live=True, tag=""):
    prim, cands, mask = table
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "primary_freq_khz", prim, FREQ_W)
    wr(dut, "cand_freq_khz", pack_cands_flat(cands), MAX_CANDS * FREQ_W)
    wr(dut, "cand_valid", mask, MAX_CANDS)
    await Timer(1, "ns")
    if check_live:
        assert rd_u(dut, "standby_sel_valid") == ref_sel(table)[0], f"{tag}: live sel_valid"


async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for name in (
        "frame_tick", "remap_enable", "frame_seq", "epoch",
        "fsm_init_start", "primary_snr_q88", "snr_q88",
        "primary_freq_khz", "cand_freq_khz", "cand_valid",
        "active_map_id", "remap_map_id", "remap_activation_delta",
        "rx_sc_valid", "rx_sc_bits",
    ):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        for v in (
            "tx_busy", "tx_dropped", "tx_drop_sticky", "tx_sc_valid", "tx_sc_bits",
            "tx_frame_seq", "remap_triggered", "return_triggered", "fsm_out_valid",
            "fsm_state", "cooldown_active", "cooldown_cnt", "standby_cnt", "ema_q816",
            "selected_standby_slot", "selected_standby_freq_khz", "selected_standby_valid",
            "standby_sel_valid", "remap_no_candidate",
            "rx_busy", "rx_dropped", "rx_drop_sticky", "rx_payload_valid", "rx_crc_ok",
            "rx_tail_zero_ok", "rx_epoch", "rx_next_epoch", "rx_activation_delta",
            "rx_map_id", "rx_reserved", "rx_tail", "rx_crc", "rx_calc_crc",
        ):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(sig(dut, "clk"))


async def seed_fsm(dut, primary_db, tag=""):
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "primary_snr_q88", quant(primary_db), 16)
    wr(dut, "fsm_init_start", 1, 1)
    await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "fsm_init_start", 0, 1)
    await ReadOnly()
    assert rd_u(dut, "fsm_out_valid") == 0, f"{tag}: init must not pulse out_valid"
    assert rd_s24(dut, "ema_q816") == quant(primary_db) << 8, f"{tag}: EMA seed"
    assert rd_u(dut, "fsm_state") == 0, f"{tag}: init state"
    assert rd_u(dut, "standby_cnt") == 0 and rd_u(dut, "cooldown_cnt") == 0
    assert rd_u(dut, "remap_triggered") == 0 and rd_u(dut, "return_triggered") == 0


async def tick_frame(dut, ref, flt, snr_db, seq, table, mirror,
                     amap=CTRL_DEFAULT_MAP_ID, rmap=RMAP, ad=AD,
                     enabled=True, tag=""):
    """One frame_tick; check FSM observability at T and trigger pulses at T+1.
    Returns at cycle (T+1, T+2) in ReadOnly. Reference updated in lockstep."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "snr_q88", quant(snr_db), 16)
    wr(dut, "frame_seq", seq, 24)
    wr(dut, "epoch", seq & 0xF, 4)
    wr(dut, "active_map_id", amap, 4)
    wr(dut, "remap_map_id", rmap, 4)
    wr(dut, "remap_activation_delta", ad, 12)
    wr(dut, "remap_enable", int(enabled), 1)
    wr(dut, "frame_tick", 1, 1)
    await RisingEdge(clk)                      # T: FSM accept edge
    await FallingEdge(clk)
    wr(dut, "frame_tick", 0, 1)
    prev_swaps, prev_returns = ref.swaps, ref.returns
    if enabled:
        ref.update(snr_db)
        flt.update(snr_db)
    await ReadOnly()                            # cycle (T, T+1)
    assert rd_u(dut, "fsm_out_valid") == int(enabled), f"{tag}: fsm_out_valid"
    assert rd_s24(dut, "ema_q816") == ref.ema_q16, f"{tag}: EMA {rd_s24(dut,'ema_q816')} != {ref.ema_q16}"
    assert rd_u(dut, "fsm_state") == (1 if ref.state == "standby" else 0), f"{tag}: state"
    assert rd_u(dut, "standby_cnt") == ref.standby_frames, f"{tag}: standby_cnt"
    assert rd_u(dut, "cooldown_cnt") == ref.cooldown_remaining, f"{tag}: cooldown_cnt"
    assert rd_u(dut, "cooldown_active") == int(ref.cooldown_remaining > 0), f"{tag}: cooldown_active"
    swap = enabled and ref.swaps > prev_swaps
    ret = enabled and ref.returns > prev_returns
    await RisingEdge(clk)                      # T+1
    await ReadOnly()
    assert rd_u(dut, "remap_triggered") == int(swap), f"{tag}: remap_triggered (swap={swap})"
    assert rd_u(dut, "return_triggered") == int(ret), f"{tag}: return_triggered (ret={ret})"
    if swap:
        v, i, f = ref_sel(table)
        mirror.update(sel_ok=v, slot=i, freq=f)
        if not v:
            mirror["no_cand"] = 1
    assert rd_u(dut, "selected_standby_valid") == mirror["sel_ok"], f"{tag}: sel latch valid"
    assert rd_u(dut, "selected_standby_slot") == mirror["slot"], f"{tag}: sel latch slot"
    assert rd_u(dut, "selected_standby_freq_khz") == mirror["freq"], f"{tag}: sel latch freq"
    assert rd_u(dut, "remap_no_candidate") == mirror["no_cand"], f"{tag}: no_cand sticky"
    # fixed-point vs float model agreement on every frame (event-frame equality)
    assert flt.swaps == ref.swaps and flt.returns == ref.returns, f"{tag}: fixed/float model diverge"
    return dict(seq=seq, epoch=seq & 0xF, amap=amap, rmap=rmap, ad=ad, swap=swap, ret=ret)


async def wait_tx(dut, n_edges, fields, seq, tag=""):
    """Exactly n_edges rising edges, then tx_sc_valid must be high (latency pin)."""
    clk = sig(dut, "clk")
    for _ in range(n_edges):
        await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "tx_sc_valid") == 1, f"{tag}: tx_sc_valid not set after {n_edges} edges"
    assert rd_u(dut, "tx_busy") == 0, f"{tag}: tx_busy at valid"
    assert rd_u(dut, "tx_dropped") == 0, f"{tag}: unexpected drop at valid"
    got = rd_u(dut, "tx_sc_bits")
    assert rd_u(dut, "tx_frame_seq") == seq, f"{tag}: tx_frame_seq"
    e, ne, ad, mi = fields
    exp = bits_to_u80(pack_dl_control(e, ne, ad, mi, 0))
    assert got == exp, f"{tag}: tx_sc_bits {got:020x} != pack_dl_control {exp:020x}"
    assert (got & 0x3F) == 0, f"{tag}: tail not zero"
    return got


async def tx_pulse_clear(dut, held, tag=""):
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert rd_u(dut, "tx_sc_valid") == 0, f"{tag}: tx_sc_valid not a 1-clk pulse"
    assert rd_u(dut, "tx_sc_bits") == held, f"{tag}: tx_sc_bits did not hold"


async def rx_frame(dut, payload, tag=""):
    """Drive one 80-bit frame into the RX path; full field check vs reference."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    assert rd_u(dut, "rx_busy") == 0, f"{tag}: rx_busy before start"
    wr(dut, "rx_sc_bits", payload, 80)
    wr(dut, "rx_sc_valid", 1, 1)
    await RisingEdge(clk)                      # R0: accept
    await FallingEdge(clk)
    wr(dut, "rx_sc_valid", 0, 1)
    for _ in range(PACK_LAT):                  # R1..R59
        await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "rx_payload_valid") == 1, f"{tag}: rx_payload_valid not set at R59"
    assert rd_u(dut, "rx_busy") == 0, f"{tag}: rx_busy at valid"
    got = dict(
        epoch=rd_u(dut, "rx_epoch"),
        next_epoch=rd_u(dut, "rx_next_epoch"),
        activation_delta=rd_u(dut, "rx_activation_delta"),
        map_id=rd_u(dut, "rx_map_id"),
        reserved=rd_u(dut, "rx_reserved"),
        tail=rd_u(dut, "rx_tail"),
        rx_crc=rd_u(dut, "rx_crc"),
        calc_crc=rd_u(dut, "rx_calc_crc"),
        crc_ok=rd_u(dut, "rx_crc_ok"),
        tail_zero_ok=rd_u(dut, "rx_tail_zero_ok"),
    )
    ref = unpack_dl_control(u80_to_bits(payload))
    exp_calc = dl_control_crc(ref["epoch"], ref["next_epoch"], ref["activation_delta"],
                              ref["map_id"], ref["reserved"])
    for k in ("epoch", "next_epoch", "activation_delta", "map_id", "reserved", "tail"):
        assert got[k] == ref[k], f"{tag}: {k} {got[k]} != {ref[k]}"
    assert got["rx_crc"] == ref["crc"], f"{tag}: rx_crc"
    assert got["calc_crc"] == exp_calc, f"{tag}: calc_crc"
    assert got["crc_ok"] == int(ref["crc_ok"]), f"{tag}: crc_ok"
    assert got["tail_zero_ok"] == int(ref["tail"] == 0), f"{tag}: tail_zero_ok"
    await RisingEdge(clk)                      # R60: 1-clk pulse check
    await ReadOnly()
    assert rd_u(dut, "rx_payload_valid") == 0, f"{tag}: rx_payload_valid not a 1-clk pulse"
    return got


async def frame_and_beacon(dut, ref, flt, snr, seq, table, mirror, tag, **kw):
    info = await tick_frame(dut, ref, flt, snr, seq, table, mirror, tag=tag, **kw)
    got = await wait_tx(dut, TX_LAT - 1, exp_fields(info, mirror, ref.state), seq, tag=tag)
    return info, got


# ---- T1: nominal hold + TX/RX loopback + glue checks -------------------------
@cocotb.test()
async def test_t1_nominal_hold_loopback(dut):
    """T1: high-quality hold; beacon/loopback bit-exact; enable freeze; drop flag."""
    await start_and_reset(dut)
    ref, flt, mirror = RemapFixed(SEED_DB), RemapStateMachine(SEED_DB), new_mirror()
    table = mk_table(PRIM_KHZ, [655000, 665999, 666000, 700000, 634000])
    await set_table(dut, table, tag="T1/table")
    await seed_fsm(dut, SEED_DB, tag="T1/seed")

    for seq in range(12):
        amap = CTRL_DEFAULT_MAP_ID if seq < 8 else 3   # active-map passthrough
        info, got = await frame_and_beacon(
            dut, ref, flt, SEED_DB, seq, table, mirror,
            amap=amap, tag=f"T1/n{seq}")
        assert not info["swap"] and ref.state == "primary"
        assert ref.ema_q16 == quant(SEED_DB) << 8      # EMA constant at seed
        if seq == 0:
            await tx_pulse_clear(dut, got, tag="T1/pulse")
        rxd = await rx_frame(dut, got, tag=f"T1/loop{seq}")
        assert rxd["crc_ok"] == 1 and rxd["tail_zero_ok"] == 1
        assert (rxd["epoch"], rxd["next_epoch"], rxd["activation_delta"], rxd["map_id"]) == \
               (seq & 0xF, seq & 0xF, 0, amap)

    # remap_enable=0: FSM freezes (even under 0 dB), beacons continue (A1/A2)
    for seq in range(12, 17):
        info, got = await frame_and_beacon(
            dut, ref, flt, LOW_DB, seq, table, mirror,
            enabled=False, tag=f"T1/freeze{seq}")
        assert not info["swap"] and ref.state == "primary"
    info, got = await frame_and_beacon(dut, ref, flt, SEED_DB, 17, table, mirror, tag="T1/thaw")

    # Drop glue: two ticks 10 clk apart -> 2nd launch attempt hits busy packer.
    clk = sig(dut, "clk")
    infoA = await tick_frame(dut, ref, flt, SEED_DB, 18, table, mirror, tag="T1/dropA")
    for _ in range(8):                         # TA+2 .. TA+9
        await RisingEdge(clk)
    infoB = await tick_frame(dut, ref, flt, SEED_DB, 19, table, mirror, tag="T1/dropB")
    assert not infoB["swap"]                   # FSM advanced on both frames
    await RisingEdge(clk)                      # TA+12: drop pulse registered
    await ReadOnly()
    assert rd_u(dut, "tx_dropped") == 1, "T1: tx_dropped pulse missing"
    assert rd_u(dut, "tx_drop_sticky") == 1, "T1: tx_drop_sticky not set"
    assert rd_u(dut, "tx_sc_valid") == 0
    got = await wait_tx(dut, 49, exp_fields(infoA, mirror, ref.state), 18, tag="T1/dropA")
    await tx_pulse_clear(dut, got, tag="T1/dropA")
    for _ in range(6):                         # dropped frame emits no beacon
        await RisingEdge(clk)
        await ReadOnly()
        assert rd_u(dut, "tx_sc_valid") == 0, "T1: phantom beacon for dropped frame"
    assert rd_u(dut, "tx_drop_sticky") == 1
    LOG.info("T1 PASS: hold + loopback bit-exact; enable freeze; drop pulse/sticky; latency %d clk", TX_LAT)


# ---- T2: degraded remap trigger + standby selection --------------------------
@cocotb.test()
async def test_t2_degraded_remap_standby(dut):
    """T2: swap on the exact RemapFixed frame; selector index/bit-exact beacon."""
    await start_and_reset(dut)
    ref, flt, mirror = RemapFixed(SEED_DB), RemapStateMachine(SEED_DB), new_mirror()
    tableA = mk_table(PRIM_KHZ, [655000, 665999, 666000, 700000, 634000])
    await set_table(dut, tableA, tag="T2/tableA")     # live sel_valid == 1
    await seed_fsm(dut, SEED_DB, tag="T2/seed")

    # all-ineligible table -> live sel_valid == 0 (15.999 MHz rejected)
    bad = mk_table(PRIM_KHZ, [650000, 665999, 634001, 655000, 660000, 640000, 649999, 650001])
    await set_table(dut, bad, tag="T2/bad")
    await set_table(dut, tableA, tag="T2/restore")

    swap_seq = None
    for seq in range(40):
        info, got = await frame_and_beacon(
            dut, ref, flt, LOW_DB, seq, tableA, mirror, tag=f"T2/d{seq}")
        if info["swap"]:
            swap_seq = seq
            if DEFAULT_PARAMS:
                # +5000 rejected, +15999 rejected, +16000 accepted -> index 2
                assert mirror["sel_ok"] == 1 and mirror["slot"] == 2 and mirror["freq"] == 666000
            rxd = await rx_frame(dut, got, tag="T2/swaploop")
            assert rxd["crc_ok"] == 1
            assert rxd["map_id"] == RMAP
            assert rxd["next_epoch"] == (seq + 1) & 0xF
            assert rxd["activation_delta"] == AD
            assert rxd["epoch"] == seq & 0xF
            break
    assert swap_seq is not None, "T2: no swap within 40 degraded frames"
    assert swap_seq == 8, f"T2: swap at frame {swap_seq+1}, RemapFixed pins frame 9"

    # withdraw the candidate table mid-standby: latch must hold, beacon unchanged
    empty = mk_table(PRIM_KHZ, [])
    await set_table(dut, empty, tag="T2/withdraw")
    for seq in range(swap_seq + 1, 16):
        info, got = await frame_and_beacon(
            dut, ref, flt, LOW_DB, seq, empty, mirror, tag=f"T2/s{seq}")
        assert not info["swap"] and ref.state == "standby"
        assert mirror["sel_ok"] == 1                      # latch holds (A6)
        if seq == 15:                                     # epoch wrap 15 -> 0
            rxd = await rx_frame(dut, got, tag="T2/wrap")
            assert rxd["epoch"] == 15 and rxd["next_epoch"] == 0
            assert rxd["map_id"] == RMAP and rxd["crc_ok"] == 1
    LOG.info("T2 PASS: swap at degraded frame 9 (fixed==float), slot idx %d @ %d kHz, wrap + latch hold",
             mirror["slot"], mirror["freq"])


# ---- T3: dwell return + cooldown enforcement + re-selection ------------------
@cocotb.test()
async def test_t3_cooldown_enforcement(dut):
    """T3: return at dwell 100; cooldown suppresses re-swap for exactly 100 frames."""
    await start_and_reset(dut)
    ref, flt, mirror = RemapFixed(SEED_DB), RemapStateMachine(SEED_DB), new_mirror()
    tableA = mk_table(PRIM_KHZ, [655000, 665999, 666000, 700000, 634000])
    await set_table(dut, tableA, tag="T3/tableA")
    await seed_fsm(dut, SEED_DB, tag="T3/seed")
    seq = 0

    # p1: degrade to first swap (frame 9)
    for k in range(1, 10):
        info, _ = await frame_and_beacon(dut, ref, flt, LOW_DB, seq, tableA, mirror, tag=f"T3/p1.{k}")
        seq += 1
        assert info["swap"] == (k == 9)
    assert ref.state == "standby"

    # p2: 100 standby frames at 30 dB -> dwell-gated return exactly at frame 100
    for k in range(1, REMAP_DWELL_FRAMES + 1):
        info, _ = await frame_and_beacon(dut, ref, flt, HIGH_DB, seq, tableA, mirror, tag=f"T3/p2.{k}")
        seq += 1
        assert not info["swap"]
        assert info["ret"] == (k == REMAP_DWELL_FRAMES), f"T3: return at standby frame {k}"
    assert ref.state == "primary" and rd_u(dut, "cooldown_cnt") == REMAP_COOLDOWN_FRAMES

    # p3: degraded burst during cooldown, candidate table WITHDRAWN.
    # EMA crosses t_swap at burst frame 26 but re-swap only at frame 101.
    empty = mk_table(PRIM_KHZ, [])
    await set_table(dut, empty, tag="T3/withdraw")
    for k in range(1, REMAP_COOLDOWN_FRAMES + 2):
        info, got = await frame_and_beacon(
            dut, ref, flt, LOW_DB, seq, empty, mirror, rmap=7, ad=250, tag=f"T3/p3.{k}")
        seq += 1
        if k == 26:
            assert ref.ema_q16 < ref.t_swap_q16, "T3: EMA must be below t_swap during cooldown"
        if k <= REMAP_COOLDOWN_FRAMES:
            assert not info["swap"] and ref.state == "primary", f"T3: swap leaked at burst frame {k}"
            assert rd_u(dut, "cooldown_cnt") == REMAP_COOLDOWN_FRAMES - k
        else:
            assert info["swap"], "T3: re-swap must fire at cooldown-expiry frame 101"
            assert mirror["sel_ok"] == 0 and mirror["no_cand"] == 1   # A6 path
            rxd = await rx_frame(dut, got, tag="T3/p3loop")
            assert rxd["crc_ok"] == 1
            assert rxd["map_id"] == CTRL_DEFAULT_MAP_ID               # active-map beacon
            assert rxd["next_epoch"] == rxd["epoch"] and rxd["activation_delta"] == 0

    # p4: second dwell-gated return at standby frame 100
    for k in range(1, REMAP_DWELL_FRAMES + 1):
        info, _ = await frame_and_beacon(dut, ref, flt, HIGH_DB, seq, empty, mirror, tag=f"T3/p4.{k}")
        seq += 1
        assert info["ret"] == (k == REMAP_DWELL_FRAMES)

    # p5: second cooldown burst with a NEW negative-side table -> re-selection
    tableB = mk_table(PRIM_KHZ, [646000, 634001, 634000, 620000, 666000])
    await set_table(dut, tableB, tag="T3/tableB")
    for k in range(1, REMAP_COOLDOWN_FRAMES + 2):
        info, got = await frame_and_beacon(
            dut, ref, flt, LOW_DB, seq, tableB, mirror, rmap=7, ad=250, tag=f"T3/p5.{k}")
        seq += 1
        if k <= REMAP_COOLDOWN_FRAMES:
            assert not info["swap"], f"T3/p5: swap leaked at burst frame {k}"
        else:
            assert info["swap"], "T3/p5: re-swap must fire at frame 101"
            if DEFAULT_PARAMS:
                # -4000 rejected, -15999 rejected, -16000 accepted -> index 2
                assert mirror["sel_ok"] == 1 and mirror["slot"] == 2 and mirror["freq"] == 634000
            assert mirror["no_cand"] == 1                 # sticky until reset
            rxd = await rx_frame(dut, got, tag="T3/p5loop")
            assert rxd["crc_ok"] == 1
            assert rxd["map_id"] == 7 and rxd["activation_delta"] == 250
            assert rxd["next_epoch"] == (rxd["epoch"] + 1) & 0xF
    LOG.info("T3 PASS: return@100, cooldown 100 frames exact (cross@26 suppressed), "
             "no-candidate path, re-selection idx %d @ %d kHz", mirror["slot"], mirror["freq"])


# ---- T4: CRC-16 error injection ----------------------------------------------
@cocotb.test()
async def test_t4_crc_error_injection(dut):
    """T4: 1-bit flips -> rx_payload_valid=1, crc_ok=0 (tail: crc_ok=1); rx drop glue."""
    await start_and_reset(dut)
    ref, flt, mirror = RemapFixed(SEED_DB), RemapStateMachine(SEED_DB), new_mirror()
    table = mk_table(PRIM_KHZ, [666000])
    await set_table(dut, table, tag="T4/table")
    await seed_fsm(dut, SEED_DB, tag="T4/seed")
    info, base = await frame_and_beacon(dut, ref, flt, SEED_DB, 0, table, mirror, tag="T4/base")
    assert base == bits_to_u80(pack_dl_control(0, 0, 0, CTRL_DEFAULT_MAP_ID, 0))
    clean = await rx_frame(dut, base, tag="T4/clean")
    assert clean["crc_ok"] == 1 and clean["tail_zero_ok"] == 1

    # bit_idx 0 = MSB (payload[79]); header/CRC/reserved flips clear crc_ok,
    # tail flip keeps crc_ok (tail excluded from CRC coverage) per reference.
    for region, bit_idx in (("header", 3), ("crc16", 30), ("reserved", 50), ("tail", 79)):
        bad = base ^ (1 << (CTRL_PAYLOAD_BITS - 1 - bit_idx))
        got = await rx_frame(dut, bad, tag=f"T4/flip_{region}")
        if region == "tail":
            assert got["crc_ok"] == 1 and got["tail_zero_ok"] == 0
        else:
            assert got["crc_ok"] == 0 and got["tail_zero_ok"] == 1

    # rx_dropped glue: second start while busy is ignored, decode unaffected.
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    assert rd_u(dut, "rx_busy") == 0
    wr(dut, "rx_sc_bits", base, 80)
    wr(dut, "rx_sc_valid", 1, 1)
    await RisingEdge(clk)                      # R0 accept
    await FallingEdge(clk)
    wr(dut, "rx_sc_valid", 0, 1)
    for _ in range(9):                         # R1..R9
        await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "rx_sc_bits", base ^ 1, 80)        # corrupt input + start while busy
    wr(dut, "rx_sc_valid", 1, 1)
    await RisingEdge(clk)                      # R10: ignored (busy)
    await FallingEdge(clk)
    wr(dut, "rx_sc_valid", 0, 1)
    await ReadOnly()                            # cycle (R10, R11)
    assert rd_u(dut, "rx_dropped") == 1, "T4: rx_dropped pulse missing"
    assert rd_u(dut, "rx_drop_sticky") == 1
    assert rd_u(dut, "rx_payload_valid") == 0
    for _ in range(49):                        # R11..R59
        await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "rx_payload_valid") == 1
    assert rd_u(dut, "rx_crc_ok") == 1, "T4: busy-frame decode corrupted by ignored start"
    assert rd_u(dut, "rx_epoch") == 0 and rd_u(dut, "rx_map_id") == CTRL_DEFAULT_MAP_ID
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "rx_payload_valid") == 0

    got = await rx_frame(dut, base, tag="T4/recover")
    assert got["crc_ok"] == 1 and rd_u(dut, "rx_drop_sticky") == 1
    LOG.info("T4 PASS: header/CRC/reserved flips -> crc_ok=0; tail flip -> crc_ok=1; rx drop glue")
