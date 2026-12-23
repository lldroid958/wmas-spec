"""M2/M4 self-checking TB: ul_pc_fsm (D4, B §12) + ul_ta_ctrl (B §13) vs the
frozen reference model reference/wmas_ref/phy_ctrl_ta.py, step-for-step.

cocotb 1.x/2.x compatible: getattr(dut, ...), int(sig.value), positional
Timer/Clock units, cocotb.start_soon (no fork, no .integer, no units=).

Coverage:
  T1 deadband boundary sweep (-56.1 / -56.0 / -55.0 / -54.0 / -53.9 dBm) plus
     +-1-LSB Q8 probes around the inclusive +-1.0 dB hold boundaries.
  T2 upper/lower ERP clamp saturation (+11.0 / -19.0 dBm) under prolonged
     step-up / step-down, plus reset_erp reseed (ASSUMPTION P3).
  T3 slew: 30 back-to-back 1 dB frames -19 -> +11 at 1 update/clk; achieved
     slew at 2000 frames/s (500 us superframe) = 2000 dB/s >= 20 dB/s.
  T4 TA ramp 0 -> 7 -> 0 with +-10 / +-127 out-of-range injections: clamp to
     [0, 7], 1-sample step limit, +-1-sample deadband (ASSUMPTION T2).
  T5 randomized fuzz (WMAS_TB_FUZZ_FRAMES, default 400 >= 300) comparing ERP,
     tpc_cmd, ta_samples, ta_adj_dir against the model every frame.

Reference-model interface conventions (mirrored from the RTL ASSUMPTIONs):
  * Q8 dBm: the model is fed rx_q8 / 256.0 (exact binary fraction), so the
    float model and the integer RTL see the identical measurement value.
  * tpc_cmd / ta_adj_dir: 2-bit two's-complement of the model's `steps`
    decision computed BEFORE clamping (P1/P2, T3): 01=+1, 00=hold, 11=-1.
  * TA tracking policy (T1/T2): |err| <= ta_tracking_error_samples -> hold,
    else +-ta_resolution_samples, clamped like timing_advance_samples.
"""
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "reference"))
sys.path.insert(0, str(ROOT))

from wmas_ref import phy_ctrl_ta as pc  # noqa: E402

CLK_NS = 10
Q = 256  # Q8 scale: value = dBm * 256
FUZZ_FRAMES = int(os.environ.get("WMAS_TB_FUZZ_FRAMES", "400"))


def sig(dut, name):
    return getattr(dut, name)


def rd(dut, name):
    return int(sig(dut, name).value)


def rd_s(dut, name, w):
    v = rd(dut, name)
    return v - (1 << w) if (v >> (w - 1)) & 1 else v


def wr(dut, name, val, w):
    sig(dut, name).value = int(val) & ((1 << w) - 1)


def pc_ref(erp_dbm, rx_dbm):
    """Golden next ERP via ul_power_control_step + documented cmd (P1/P2)."""
    nxt = pc.ul_power_control_step(erp_dbm, rx_dbm)
    err = pc.UL_PC_TARGET_DBM - rx_dbm
    if err > pc.UL_PC_DEADBAND_DB:
        steps = pc.UL_PC_MAX_STEPS_PER_CMD
    elif err < -pc.UL_PC_DEADBAND_DB:
        steps = -pc.UL_PC_MAX_STEPS_PER_CMD
    else:
        steps = 0
    return nxt, steps & 0b11


def ta_ref(ta, err):
    """Golden-constant TA tracking policy (T1/T2/T3 in ul_ta_ctrl.sv)."""
    db = pc.TA_TRACKING_ERROR_SAMPLES
    if err > db:
        d = pc.TA_RESOLUTION_SAMPLES
    elif err < -db:
        d = -pc.TA_RESOLUTION_SAMPLES
    else:
        d = 0
    return max(0, min(pc.TA_MAX_SAMPLES, ta + d)), d & 0b11


async def init(dut):
    wr(dut, "rst_n", 0, 1)
    wr(dut, "pc_valid", 0, 1)
    wr(dut, "pc_reset_erp", 0, 1)
    wr(dut, "rx_power_dbm_q8", 0, 16)
    wr(dut, "ta_valid", 0, 1)
    wr(dut, "timing_err_samples", 0, 8)
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 0, 1)
    for _ in range(4):
        await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert rd_s(dut, "tx_erp_dbm_q8", 16) == int(pc.UL_PC_MAX_ERP_DBM * Q)
    assert rd(dut, "tpc_cmd") == 0
    assert rd(dut, "ta_samples") == 0
    assert rd(dut, "ta_adj_dir") == 0
    assert rd(dut, "pc_out_valid") == 0
    assert rd(dut, "ta_out_valid") == 0


async def frame(dut, rx_q8, ta_err, reset_erp=0):
    """One closed-loop update on both blocks. Drive at FallingEdge, sample at
    RisingEdge + ReadOnly. Consecutive calls keep valid high: 1 update/clk."""
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "pc_valid", 1, 1)
    wr(dut, "pc_reset_erp", reset_erp, 1)
    wr(dut, "rx_power_dbm_q8", rx_q8, 16)
    wr(dut, "ta_valid", 1, 1)
    wr(dut, "timing_err_samples", ta_err, 8)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert rd(dut, "pc_out_valid") == 1
    assert rd(dut, "ta_out_valid") == 1
    return (rd_s(dut, "tx_erp_dbm_q8", 16), rd(dut, "tpc_cmd"),
            rd(dut, "ta_samples"), rd(dut, "ta_adj_dir"))


def check_frame(got, erp_dbm, rx_q8, ta, ta_err, label, reset_erp=0):
    erp_q8, cmd, ta_o, dir_o = got
    if reset_erp:
        exp_erp, exp_cmd = pc.UL_PC_MAX_ERP_DBM, 0b00
    else:
        exp_erp, exp_cmd = pc_ref(erp_dbm, rx_q8 / Q)
    exp_ta, exp_dir = ta_ref(ta, ta_err)
    assert erp_q8 == int(round(exp_erp * Q)), (
        f"{label}: ERP {erp_q8 / Q} dBm != ref {exp_erp} dBm (rx={rx_q8 / Q})")
    assert cmd == exp_cmd, f"{label}: tpc_cmd {cmd:02b} != ref {exp_cmd:02b}"
    assert ta_o == exp_ta, f"{label}: ta {ta_o} != ref {exp_ta} (err={ta_err})"
    assert dir_o == exp_dir, f"{label}: ta_adj_dir {dir_o:02b} != ref {exp_dir:02b}"
    assert pc.UL_PC_MIN_ERP_DBM <= erp_q8 / Q <= pc.UL_PC_MAX_ERP_DBM
    assert 0 <= ta_o <= pc.TA_MAX_SAMPLES
    assert abs(ta_o - ta) <= pc.TA_RESOLUTION_SAMPLES
    if not reset_erp:
        assert abs(erp_q8 / Q - erp_dbm) <= pc.UL_PC_STEP_DB * pc.UL_PC_MAX_STEPS_PER_CMD
    return exp_erp, exp_ta


async def idle(dut, n=3):
    """valid low: out_valid must stay 0 and all state outputs must hold."""
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "pc_valid", 0, 1)
    wr(dut, "pc_reset_erp", 0, 1)
    wr(dut, "ta_valid", 0, 1)
    prev = None
    for _ in range(n):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        assert rd(dut, "pc_out_valid") == 0
        assert rd(dut, "ta_out_valid") == 0
        cur = (rd_s(dut, "tx_erp_dbm_q8", 16), rd(dut, "tpc_cmd"),
               rd(dut, "ta_samples"), rd(dut, "ta_adj_dir"))
        if prev is not None:
            assert cur == prev, "state changed while idle"
        prev = cur


@cocotb.test()
async def t1_deadband_boundaries(dut):
    """T1: -56.1/-56.0/-55.0/-54.0/-53.9 dBm sweep + 1-LSB boundary probes."""
    await init(dut)
    erp, ta = pc.UL_PC_MAX_ERP_DBM, 0
    # walk ERP to mid-range (-4 dBm) so +-1 steps cannot hit a clamp
    for i in range(15):
        rx = int(-20 * Q)
        got = await frame(dut, rx, 0)
        erp, ta = check_frame(got, erp, rx, ta, 0, f"T1 seed[{i}]")
    assert erp == -4.0
    for i, (rx_dbm, want) in enumerate(
            [(-56.1, +1), (-56.0, 0), (-55.0, 0), (-54.0, 0), (-53.9, -1)]):
        rx_q8 = int(round(rx_dbm * Q))
        err = pc.UL_PC_TARGET_DBM - rx_q8 / Q
        side = 1 if err > pc.UL_PC_DEADBAND_DB else (
            -1 if err < -pc.UL_PC_DEADBAND_DB else 0)
        assert side == want, f"Q8 quantization changed the {rx_dbm} dBm intent"
        before = erp
        got = await frame(dut, rx_q8, 0)
        erp, ta = check_frame(got, erp, rx_q8, ta, 0, f"T1[{i}] rx={rx_dbm}")
        assert erp - before == want * pc.UL_PC_STEP_DB
    # exact Q8 probes: inclusive hold at err == +-1.0 dB, step 1 LSB outside
    for rx_q8, want_cmd in [(-56 * Q - 1, 0b01), (-56 * Q, 0b00),
                            (-54 * Q, 0b00), (-54 * Q + 1, 0b11)]:
        got = await frame(dut, rx_q8, 0)
        erp, ta = check_frame(got, erp, rx_q8, ta, 0, f"T1 lsb rx_q8={rx_q8}")
        assert got[1] == want_cmd
    await idle(dut)


@cocotb.test()
async def t2_clamp_saturation(dut):
    """T2: +11.0 dBm / -19.0 dBm rails under prolonged up/down + reset_erp."""
    await init(dut)
    erp, ta = pc.UL_PC_MAX_ERP_DBM, 0
    rx_up = int(-70 * Q)   # err = +15 dB -> step-up command every frame
    for i in range(40):
        got = await frame(dut, rx_up, 0)
        erp, ta = check_frame(got, erp, rx_up, ta, 0, f"T2 up[{i}]")
        assert erp == pc.UL_PC_MAX_ERP_DBM and got[1] == 0b01
    rx_dn = int(-20 * Q)   # err = -35 dB -> step-down command every frame
    for i in range(60):
        got = await frame(dut, rx_dn, 0)
        erp, ta = check_frame(got, erp, rx_dn, ta, 0, f"T2 dn[{i}]")
        assert got[1] == 0b11
        if i >= 30:
            assert erp == pc.UL_PC_MIN_ERP_DBM
    rx_up2 = int(-100 * Q)
    for i in range(45):
        got = await frame(dut, rx_up2, 0)
        erp, ta = check_frame(got, erp, rx_up2, ta, 0, f"T2 up2[{i}]")
        assert got[1] == 0b01
        if i >= 30:
            assert erp == pc.UL_PC_MAX_ERP_DBM
    # reset_erp (P3): reseed to +11.0 dBm with hold command, even mid-ramp
    got = await frame(dut, rx_dn, 0)
    erp, ta = check_frame(got, erp, rx_dn, ta, 0, "T2 pre-reset")
    assert erp == 10.0
    got = await frame(dut, rx_up, 0, reset_erp=1)
    erp, ta = check_frame(got, erp, rx_up, ta, 0, "T2 reset", reset_erp=1)
    assert erp == pc.UL_PC_MAX_ERP_DBM and got[1] == 0b00
    await idle(dut)


@cocotb.test()
async def t3_slew_rate(dut):
    """T3: 1 dB/frame back-to-back; >= 20 dB/s at 2000 frames/s (500 us)."""
    await init(dut)
    erp, ta = pc.UL_PC_MAX_ERP_DBM, 0
    rx_dn = int(-20 * Q)
    for i in range(40):
        got = await frame(dut, rx_dn, 0)
        erp, ta = check_frame(got, erp, rx_dn, ta, 0, f"T3 seed[{i}]")
    assert erp == pc.UL_PC_MIN_ERP_DBM
    rx_up = int(-100 * Q)
    n_steps = int(pc.UL_PC_RANGE_DB / pc.UL_PC_STEP_DB)   # 30
    prev = erp
    deltas = []
    for i in range(n_steps):
        got = await frame(dut, rx_up, 0)   # valid stays high: 1 update/clk
        erp, ta = check_frame(got, erp, rx_up, ta, 0, f"T3 ramp[{i}]")
        deltas.append(erp - prev)
        prev = erp
    assert erp == pc.UL_PC_MAX_ERP_DBM
    assert all(d == pc.UL_PC_STEP_DB for d in deltas), "1 dB/frame violated"
    frame_rate = pc.F_S_HZ / pc.SUPERFRAME_SAMPLES       # 2000 frames/s
    assert frame_rate == 2000.0
    slew = sum(deltas) / (n_steps / frame_rate)          # 30 dB / 15 ms
    assert slew >= pc.UL_PC_SLEW_DB_PER_S
    assert pc.UL_PC_STEP_DB * frame_rate >= pc.UL_PC_SLEW_DB_PER_S
    cocotb.log.info("T3: %d frames x %.1f dB in %.1f ms -> %.0f dB/s >= %.0f dB/s",
                    n_steps, pc.UL_PC_STEP_DB, 1e3 * n_steps / frame_rate, slew,
                    pc.UL_PC_SLEW_DB_PER_S)
    await idle(dut)


@cocotb.test()
async def t4_ta_ramp_clamp(dut):
    """T4: TA 0->7->0, +-10/+-127 injections, [0,7] clamp, 1-sample steps."""
    await init(dut)
    erp, ta = pc.UL_PC_MAX_ERP_DBM, 0
    rx_hold = int(-55 * Q)   # PC holds (err = 0) while TA is exercised

    async def step(err, label):
        nonlocal erp, ta
        got = await frame(dut, rx_hold, err)
        erp, ta = check_frame(got, erp, rx_hold, ta, err, label)
        return got

    # golden absolute-map tie-in: clamp semantics and 109.3 m max range
    assert pc.timing_advance_samples(0.0) == 0
    assert pc.timing_advance_samples(109.3) == pc.TA_MAX_SAMPLES
    assert pc.timing_advance_samples(1e6) == pc.TA_MAX_SAMPLES
    # negative error at ta=0: pinned at 0, direction still requests down
    for i in range(5):
        got = await step(-10, f"T4 lo[{i}]")
        assert ta == 0 and got[3] == 0b11
    # deadband: |err| <= 1 sample holds (inclusive boundary)
    for err in (-1, 0, 1):
        got = await step(err, f"T4 db {err}")
        assert ta == 0 and got[3] == 0b00
    # ramp 0 -> 7 with out-of-range +10: exactly 1 sample per update
    for k in range(1, pc.TA_MAX_SAMPLES + 1):
        prev = ta
        got = await step(+10, f"T4 up[{k}]")
        assert ta == k and ta - prev == 1 and got[3] == 0b01
    # saturation at 7 (also +127 extreme)
    for i, err in enumerate([10, 127, 10, 127, 10]):
        got = await step(err, f"T4 hi[{i}]")
        assert ta == pc.TA_MAX_SAMPLES and got[3] == 0b01
    # ramp 7 -> 0 with out-of-range -10
    for k in range(pc.TA_MAX_SAMPLES - 1, -1, -1):
        prev = ta
        got = await step(-10, f"T4 dn[{k}]")
        assert ta == k and prev - ta == 1 and got[3] == 0b11
    # saturation at 0 with -127 extreme
    for i in range(5):
        got = await step(-127, f"T4 lo2[{i}]")
        assert ta == 0 and got[3] == 0b11
    # smallest errors just outside the deadband move exactly 1 sample
    got = await step(+2, "T4 +2")
    assert ta == 1 and got[3] == 0b01
    got = await step(-2, "T4 -2")
    assert ta == 0 and got[3] == 0b11
    await idle(dut)


@cocotb.test()
async def t5_random_fuzz(dut):
    """T5: WMAS_TB_FUZZ_FRAMES (default 400) randomized frames vs the model."""
    assert FUZZ_FRAMES >= 300, "task requires 300+ fuzz frames"
    await init(dut)
    rng = random.Random(0xD4B13)
    erp, ta = pc.UL_PC_MAX_ERP_DBM, 0
    rx_spikes = [-56 * Q, -54 * Q, -56 * Q - 1, -54 * Q + 1, -55 * Q]
    ta_spikes = [-128, -10, -2, -1, 0, 1, 2, 10, 127]
    n_cmd = {0: 0, 1: 0, 3: 0}
    n_reset = 0
    for i in range(FUZZ_FRAMES):
        rx_q8 = rng.choice(rx_spikes) if rng.random() < 0.15 else \
            rng.randint(-110 * Q, -20 * Q)
        ta_err = rng.choice(ta_spikes) if rng.random() < 0.4 else \
            rng.randint(-128, 127)
        reset = 1 if rng.random() < 0.02 else 0
        got = await frame(dut, rx_q8, ta_err, reset)
        erp, ta = check_frame(got, erp, rx_q8, ta, ta_err, f"T5[{i}]", reset)
        n_cmd[got[1]] += 1
        n_reset += reset
    assert all(v > 0 for v in n_cmd.values()), f"cmd coverage gap: {n_cmd}"
    assert n_reset > 0, "no reset_erp exercised in fuzz"
    cocotb.log.info("T5: %d frames, tpc up/hold/down = %d/%d/%d, resets = %d",
                    FUZZ_FRAMES, n_cmd[1], n_cmd[0], n_cmd[3], n_reset)
    await idle(dut)
