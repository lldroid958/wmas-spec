"""Bit-exact cocotb TB: remap_fsm + safety_limiter_clip vs RemapFixed & LimiterFixed."""
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from wmas_ref.codec_decode import LimiterFixed
from wmas_ref.ctrl_plane import RemapFixed

CLK_NS = 10
UNITY = 1 << 23
MAX_Y = 1 << 22
L_MIN, L_MAX = -(1 << 23), (1 << 23) - 1
LIM_LAT = 27


def sig(dut, name):
    return getattr(dut, name)


def rd_s(h, w):
    v = int(h.value)
    return v - (1 << w) if (v >> (w - 1)) & 1 else v


def wr(h, v, w):
    h.value = int(v) & ((1 << w) - 1)


async def do_reset(dut):
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "rst_n"), 0, 1)
    wr(sig(dut, "remap_init_start"), 0, 1)
    wr(sig(dut, "remap_in_valid"), 0, 1)
    wr(sig(dut, "lim_in_valid"), 0, 1)
    for _ in range(4):
        await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "rst_n"), 1, 1)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert int(sig(dut, "gain_q123").value) == UNITY


async def init(dut):
    wr(sig(dut, "rst_n"), 0, 1)
    wr(sig(dut, "remap_init_start"), 0, 1)
    wr(sig(dut, "remap_in_valid"), 0, 1)
    wr(sig(dut, "lim_in_valid"), 0, 1)
    wr(sig(dut, "primary_snr_q88"), 0, 16)
    wr(sig(dut, "snr_q88"), 0, 16)
    wr(sig(dut, "l_in"), 0, 24)
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    await do_reset(dut)


async def remap_seed(dut, primary_q8):
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "remap_in_valid"), 0, 1)
    wr(sig(dut, "primary_snr_q88"), primary_q8, 16)
    wr(sig(dut, "remap_init_start"), 1, 1)
    await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "remap_init_start"), 0, 1)


async def remap_frame(dut, ref, snr_q8, idx):
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "snr_q88"), snr_q8, 16)
    wr(sig(dut, "remap_in_valid"), 1, 1)
    state_ref = ref.update(snr_q8 / 256.0)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    e = rd_s(sig(dut, "ema_q816"), 24)
    m = int(sig(dut, "mode").value)
    s_cnt = int(sig(dut, "standby_cnt").value)
    c_cnt = int(sig(dut, "cooldown_cnt").value)
    assert int(sig(dut, "remap_out_valid").value) == 1
    m_ref = 0 if state_ref == "primary" else 1
    assert (e, m, s_cnt, c_cnt) == (ref.ema_q16, m_ref, ref.standby_frames, ref.cooldown_remaining), (
        f"frame {idx}: DUT={(e, m, s_cnt, c_cnt)} != REF={(ref.ema_q16, m_ref, ref.standby_frames, ref.cooldown_remaining)}"
    )
    return m


async def lim_sample(dut, ref, l, idx):
    while True:
        await FallingEdge(sig(dut, "clk"))
        if int(sig(dut, "lim_in_ready").value) == 1:
            break
    wr(sig(dut, "l_in"), l, 24)
    wr(sig(dut, "lim_in_valid"), 1, 1)
    await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "lim_in_valid"), 0, 1)
    y_ref = ref.step(2 * l)
    lat = 0
    for _ in range(40):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        lat += 1
        if int(sig(dut, "lim_out_valid").value) == 1:
            y = rd_s(sig(dut, "y_out"), 24)
            g = int(sig(dut, "gain_q123").value)
            assert abs(y) <= MAX_Y, f"overshoot at {idx}: y={y}"
            assert y == y_ref, f"sample {idx} l={l}: y={y} != ref {y_ref}"
            assert g == ref.gain_q23, f"sample {idx} l={l}: gain={g} != ref {ref.gain_q23}"
            return y, g, lat
    raise TimeoutError(f"sample {idx}: timeout")


@cocotb.test()
async def test_remap_scenarios_and_random(dut):
    """Bit-exact RemapFixed across directed scenarios + 1000 random SNR steps."""
    await init(dut)
    seqs = [
        (25.0, [25.0] * 10 + [15.0] * 30 + [26.0] * 150 + [15.0] * 150),
        (20.0, [20.0] * 5 + [10.0] * 120 + [22.0] * 120),
        (30.0, [30.0] * 50),
    ]
    for prim_db, seq in seqs:
        await remap_seed(dut, int(round(prim_db * 256)))
        ref = RemapFixed(prim_db)
        for idx, db in enumerate(seq):
            await remap_frame(dut, ref, int(round(db * 256)), idx)

    rng = random.Random(0x5EED1234)
    prim_q8 = 25 * 256
    await remap_seed(dut, prim_q8)
    ref = RemapFixed(25.0)
    for idx in range(1000):
        snr_q8 = rng.randint(10 * 256, 35 * 256)
        await remap_frame(dut, ref, snr_q8, idx)
    await FallingEdge(sig(dut, "clk"))
    wr(sig(dut, "remap_in_valid"), 0, 1)


@cocotb.test()
async def test_limiter_unity_transients_and_random(dut):
    """Bit-exact LimiterFixed across unity, attack/release, and 2000 random samples."""
    await init(dut)
    ref = LimiterFixed()
    for i, l in enumerate([0, 1, -1, MAX_Y, -MAX_Y, 1000, -1000]):
        y, g, lat = await lim_sample(dut, ref, l, i)
        assert g == UNITY and y == l and lat == LIM_LAT

    for i, l in enumerate([L_MAX] * 100 + [L_MIN] * 100 + [1000] * 300):
        await lim_sample(dut, ref, l, i)

    rng = random.Random(0xC0FFEE)
    for i in range(2000):
        l = rng.randint(L_MIN, L_MAX)
        await lim_sample(dut, ref, l, i)
