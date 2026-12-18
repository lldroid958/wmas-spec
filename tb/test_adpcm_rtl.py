# =============================================================================
# tb/test_adpcm_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS v6.3-rev1.13, C §5.2 / §5.2.1 / §5.3 (M2-COD-2).
# Imports AdpcmFixed / jayant_num and TpdfPrng DIRECTLY (no re-modeling).
#   T1 reset/idle + exact cycle latencies (dec=3 ; enc=7 or B+6)
#   T2 2520-sample chirp/Nyquist/step excitation per B in {1,2,3,4,6,7,10}:
#      enc->dec lock + state (A1,A2,D,s1,s2), A2 +-1536 clamps, B=1 mid-rise,
#      B=3 q=-4, B=4 q=-8, C3 sync reset every 100 frames (600 samples)
#   T3 1000 random 25-bit samples per B, bit-exact vs AdpcmFixed
#   T4 internal tpdf_prng lane vs TpdfPrng; C3 relock NEVER reseeds the PRNG
#   T5 directed corners: B=1 N=0 -> +1, GAP-1 ties, anchor/D clamps
# =============================================================================
import logging
import math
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
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "adpcm.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.adpcm import (AdpcmFixed, jayant_num, ADPCM_DELTA_FRAC_BITS,
                            ADPCM_A2_MAX_Q11)
from wmas_ref.tpdf_prng import TpdfPrng

LOG = logging.getLogger("wmas.tb.adpcm")
CLK_NS = 10
FCLK_MHZ = 96.0
BL = [1, 2, 3, 4, 6, 7, 10]
LO, HI = -(1 << 24), (1 << 24) - 1
DEC_LAT = 3
SAMPLES_PER_FRAME = 6
SYNC_FRAMES = 100
SYNC_SAMPLES = SAMPLES_PER_FRAME * SYNC_FRAMES
PRNG_INIT_LAT = 117


def enc_lat(B, saturating=False):
    return 7 if (B == 1 or saturating) else B + 6


_shadow = {}


def wr(dut, name, value):
    _shadow[name] = int(value)
    getattr(dut, name).value = int(value)


def rd_u(dut, name):
    try:
        return int(getattr(dut, name).value)
    except ValueError as exc:
        raise AssertionError(f"{name} is X/Z: {exc}") from exc


def set_field(dut, name, g, w, val):
    v = _shadow.get(name, 0)
    mask = ((1 << w) - 1) << (g * w)
    v = (v & ~mask) | ((int(val) & ((1 << w) - 1)) << (g * w))
    wr(dut, name, v)


def get_field(dut, name, g, w):
    return (rd_u(dut, name) >> (g * w)) & ((1 << w) - 1)


def get_sfield(dut, name, g, w):
    u = get_field(dut, name, g, w)
    return u - (1 << w) if u & (1 << (w - 1)) else u


def rd_s(dut, name, w):
    u = rd_u(dut, name) & ((1 << w) - 1)
    return u - (1 << w) if u & (1 << (w - 1)) else u


async def start_and_reset(dut):
    _shadow.clear()
    cocotb.start_soon(Clock(dut.clk, CLK_NS, "ns").start())
    for name in ("i_enc_valid", "i_enc_x", "i_enc_tpdf", "i_enc_relock",
                 "i_enc_anchor_valid", "i_enc_anchor", "i_dec_valid", "i_dec_q",
                 "i_dec_relock", "i_dec_anchor_valid", "i_dec_anchor",
                 "int_init_start", "int_stream_id", "i_int_valid", "i_int_x",
                 "i_int_relock", "i_int_anchor_valid", "i_int_anchor"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert rd_u(dut, "o_enc_valid") == 0, "enc o_valid not cleared in reset"
        assert rd_u(dut, "o_dec_valid") == 0, "dec o_valid not cleared in reset"
        assert rd_u(dut, "o_enc_busy") == 0, "enc busy not cleared in reset"
        assert rd_u(dut, "o_dec_busy") == 0, "dec busy not cleared in reset"
    await FallingEdge(dut.clk)
    wr(dut, "rst_n", 1)
    await FallingEdge(dut.clk)


async def enc_step(dut, g, x, t):
    await FallingEdge(dut.clk)
    set_field(dut, "i_enc_x", g, 25, x)
    set_field(dut, "i_enc_tpdf", g, 17, t)
    set_field(dut, "i_enc_valid", g, 1, 1)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    set_field(dut, "i_enc_valid", g, 1, 0)
    lat = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if get_field(dut, "o_enc_valid", g, 1):
            break
        assert lat < 64, "enc timeout"
    q = get_sfield(dut, "o_enc_q", g, 11)
    sh = get_sfield(dut, "o_enc_shat", g, 32)
    state = (get_sfield(dut, "o_enc_a1", g, 13), get_sfield(dut, "o_enc_a2", g, 13),
             get_field(dut, "o_enc_delta", g, 35), get_sfield(dut, "o_enc_s1", g, 32),
             get_sfield(dut, "o_enc_s2", g, 32))
    return q, sh, state, lat


async def dec_step(dut, g, q):
    await FallingEdge(dut.clk)
    set_field(dut, "i_dec_q", g, 11, q)
    set_field(dut, "i_dec_valid", g, 1, 1)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    set_field(dut, "i_dec_valid", g, 1, 0)
    lat = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if get_field(dut, "o_dec_valid", g, 1):
            break
        assert lat < 64, "dec timeout"
    sh = get_sfield(dut, "o_dec_shat", g, 32)
    state = (get_sfield(dut, "o_dec_a1", g, 13), get_sfield(dut, "o_dec_a2", g, 13),
             get_field(dut, "o_dec_delta", g, 35), get_sfield(dut, "o_dec_s1", g, 32),
             get_sfield(dut, "o_dec_s2", g, 32))
    return sh, state, lat


async def relock(dut, g, anchor_q10):
    await FallingEdge(dut.clk)
    set_field(dut, "i_enc_anchor", g, 35, anchor_q10)
    set_field(dut, "i_dec_anchor", g, 35, anchor_q10)
    set_field(dut, "i_enc_anchor_valid", g, 1, 1)
    set_field(dut, "i_dec_anchor_valid", g, 1, 1)
    set_field(dut, "i_enc_relock", g, 1, 1)
    set_field(dut, "i_dec_relock", g, 1, 1)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    for nm in ("i_enc_relock", "i_dec_relock", "i_enc_anchor_valid", "i_dec_anchor_valid"):
        set_field(dut, nm, g, 1, 0)


def tpdf_draw(prng):
    return ((prng.next_u32() >> 16) + (prng.next_u32() >> 16)) - 65536


def model_state(m):
    return (m.A1, m.A2, m.D, m.s1, m.s2)


def excitation(n_total):
    A = 1 << 23
    x = []
    for n in range(n_total):
        if n < 600:
            v = A if (n % 2 == 0) else -A
        elif n < 1400:
            f = 200.0 + 5000.0 * (n - 600) / 800.0
            v = int(round(A * math.sin(2.0 * math.pi * f * n / 12000.0)))
        elif n < 2000:
            v = A if ((n // 40) % 2 == 0) else -A
        else:
            v = int(round(A * math.sin(2.0 * math.pi * 300.0 * n / 12000.0)))
        x.append(max(LO, min(HI, v)))
    return x


async def run_lane(dut, g, B, xs, seed, use_c3, tag):
    enc_m = AdpcmFixed(B)
    dec_m = AdpcmFixed(B)
    prng = TpdfPrng(stream_id=seed)
    anchor = 150 << ADPCM_DELTA_FRAC_BITS
    cnt = {"a2clamp": 0, "b1_mid": 0, "qmin": 0, "c3": 0, "dmin": 0, "dmax": 0}
    for n, x in enumerate(xs):
        if use_c3 and n > 0 and n % SYNC_SAMPLES == 0:
            enc_m.relock_reset(anchor)
            dec_m.relock_reset(anchor)
            await relock(dut, g, anchor)
            cnt["c3"] += 1
        t = tpdf_draw(prng)
        q_ref, sh_e_ref = enc_m.encode_step(x, t)
        q, sh_e, st_e, _ = await enc_step(dut, g, x, t)
        assert q == q_ref, f"{tag}[{n}] B={B} q {q} != {q_ref}"
        assert sh_e == sh_e_ref, f"{tag}[{n}] B={B} sh_e {sh_e} != {sh_e_ref}"
        sh_d_ref = dec_m.decode_step(q)
        sh_d, st_d, _ = await dec_step(dut, g, q)
        assert sh_d == sh_d_ref, f"{tag}[{n}] B={B} sh_d {sh_d} != {sh_d_ref}"
        assert st_e == model_state(enc_m), f"{tag}[{n}] enc state {st_e} != {model_state(enc_m)}"
        assert st_d == model_state(dec_m), f"{tag}[{n}] dec state {st_d} != {model_state(dec_m)}"
        assert st_e == st_d, f"{tag}[{n}] ENC/DEC LOCK LOST"
        if abs(enc_m.A2) == ADPCM_A2_MAX_Q11:
            cnt["a2clamp"] += 1
        if B == 1:
            assert q in (-1, 1)
            cnt["b1_mid"] += 1
        if B >= 2 and q == -(1 << (B - 1)):
            cnt["qmin"] += 1
        if enc_m.D == enc_m.d_min:
            cnt["dmin"] += 1
        if enc_m.D == enc_m.d_max:
            cnt["dmax"] += 1
    return cnt


@cocotb.test()
async def test_t1_reset_latency(dut):
    await start_and_reset(dut)
    for g, B in enumerate(BL):
        _, _, _, la = await enc_step(dut, g, 0, 0)
        assert la == enc_lat(B), f"B={B} enc latency {la} != {enc_lat(B)}"
        _, _, ld = await dec_step(dut, g, 1 if B == 1 else 0)
        assert ld == DEC_LAT, f"B={B} dec latency {ld} != {DEC_LAT}"
    LOG.info("T1 PASS: dec=%d clk; enc latencies %s", DEC_LAT,
             {B: enc_lat(B) for B in BL})


@cocotb.test()
async def test_t2_lock_chirp_nyquist_step(dut):
    await start_and_reset(dut)
    xs = excitation(2520)
    tot = {"a2clamp": 0, "qmin_b3": 0, "qmin_b4": 0, "b1_mid": 0, "c3": 0}
    for g, B in enumerate(BL):
        c = await run_lane(dut, g, B, xs, seed=g + 1, use_c3=True, tag="T2")
        tot["a2clamp"] += c["a2clamp"]
        tot["c3"] += c["c3"]
        if B == 1:
            tot["b1_mid"] += c["b1_mid"]
        if B == 3:
            tot["qmin_b3"] += c["qmin"]
        if B == 4:
            tot["qmin_b4"] += c["qmin"]
        LOG.info("T2 B=%d: %s", B, c)
    # Exercise both +1536 and -1536 A2 clamping (C3 resets every 600 samples above)
    g10 = BL.index(10)
    nyq = [HI if (n % 2 == 0) else -HI for n in range(1600)]
    qfs = [HI if ((n // 2) % 2 == 0) else -HI for n in range(1600)]
    await relock(dut, g10, 1 << ADPCM_DELTA_FRAC_BITS)
    c_pos = await run_lane(dut, g10, 10, nyq, seed=99, use_c3=False, tag="T2_pos")
    await relock(dut, g10, 1 << ADPCM_DELTA_FRAC_BITS)
    c_neg = await run_lane(dut, g10, 10, qfs, seed=100, use_c3=False, tag="T2_neg")
    tot["a2clamp"] += c_pos["a2clamp"] + c_neg["a2clamp"]
    assert tot["a2clamp"] > 10, "A2 +-1536 clamping never exercised"
    assert tot["b1_mid"] > 0, "B=1 mid-rise never exercised"
    assert tot["qmin_b3"] > 0, "B=3 q=-4 never exercised"
    assert tot["qmin_b4"] > 0, "B=4 q=-8 never exercised"
    assert tot["c3"] > 0, "C3 sync reset never exercised"
    LOG.info("T2 PASS: 2520 samples x %d lanes bit-exact lock; %s", len(BL), tot)


@cocotb.test()
async def test_t3_random_bit_exact(dut):
    await start_and_reset(dut)
    for g, B in enumerate(BL):
        rng = random.Random(0xAD0000 + B)
        xs = [rng.randint(LO, HI) for _ in range(1000)]
        await run_lane(dut, g, B, xs, seed=40 + B, use_c3=True, tag="T3")
    LOG.info("T3 PASS: 1000 random 25-bit samples per B in %s bit-exact", BL)


@cocotb.test()
async def test_t4_internal_prng_free_run(dut):
    await start_and_reset(dut)
    B = 10
    stream_id = 3
    enc_m = AdpcmFixed(B)
    prng = TpdfPrng(stream_id=stream_id)
    await FallingEdge(dut.clk)
    wr(dut, "int_stream_id", stream_id)
    wr(dut, "int_init_start", 1)
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    wr(dut, "int_init_start", 0)
    for _ in range(PRNG_INIT_LAT + 4):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if rd_u(dut, "int_prng_ready"):
            break
    assert rd_u(dut, "int_prng_ready") == 1, "PRNG not ready after init"

    async def int_step(x):
        await FallingEdge(dut.clk)
        wr(dut, "i_int_x", x)
        wr(dut, "i_int_valid", 1)
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        wr(dut, "i_int_valid", 0)
        lat = 0
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            lat += 1
            if rd_u(dut, "o_int_valid"):
                break
            assert lat < 64
        return (rd_s(dut, "o_int_q", 11), rd_s(dut, "o_int_shat", 32),
                (rd_s(dut, "o_int_a1", 13), rd_s(dut, "o_int_a2", 13),
                 rd_u(dut, "o_int_delta"), rd_s(dut, "o_int_s1", 32),
                 rd_s(dut, "o_int_s2", 32)))

    xs = excitation(1300)
    reloaded = False
    for n, x in enumerate(xs):
        if n == 600:
            anchor = 150 << ADPCM_DELTA_FRAC_BITS
            enc_m.relock_reset(anchor)
            await FallingEdge(dut.clk)
            wr(dut, "i_int_anchor", anchor)
            wr(dut, "i_int_anchor_valid", 1)
            wr(dut, "i_int_relock", 1)
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            wr(dut, "i_int_relock", 0)
            wr(dut, "i_int_anchor_valid", 0)
            reloaded = True
        t = tpdf_draw(prng)
        q_ref, sh_ref = enc_m.encode_step(x, t)
        q, sh, st = await int_step(x)
        assert q == q_ref, f"T4[{n}] q {q} != {q_ref} (PRNG reseeded on C3?)"
        assert sh == sh_ref, f"T4[{n}] sh {sh} != {sh_ref}"
        assert st == model_state(enc_m), f"T4[{n}] state mismatch"
    assert reloaded
    LOG.info("T4 PASS: internal tpdf_prng bit-exact vs TpdfPrng across C3 relock")


@cocotb.test()
async def test_t5_directed_corners(dut):
    await start_and_reset(dut)
    g = BL.index(1)
    q, sh, st, _ = await enc_step(dut, g, 0, 0)
    m = AdpcmFixed(1)
    qr, shr = m.encode_step(0, 0)
    assert q == qr == 1 and sh == shr == 1, f"B=1 mid-rise tie: q={q} sh={sh}"
    for B in (2, 3, 10):
        g = BL.index(B)
        m = AdpcmFixed(B)
        x = 1
        t = 0
        qr, shr = m.encode_step(x, t)
        q, sh, _, _ = await enc_step(dut, g, x, t)
        assert q == qr and sh == shr, f"B={B} tie mismatch"
    g = BL.index(10)
    m = AdpcmFixed(10)
    big = (1 << 35) - 1
    await relock(dut, g, big)
    m.relock_reset(big)
    assert get_field(dut, "o_enc_delta", g, 35) == m.D == m.d_max
    await relock(dut, g, 0)
    m.relock_reset(0)
    assert get_field(dut, "o_enc_delta", g, 35) == m.D == m.d_min
    LOG.info("T5 PASS: B=1 N=0 mid-rise, GAP-1 ties, anchor/D clamps exact")
