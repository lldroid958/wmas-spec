# =============================================================================
# tb/test_plc_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS v6.3 C §9/§10 (M2 Band 0 PLC). Imports PlcStateMachine DIRECTLY from
# reference/wmas_ref/codec_decode.py (no re-modeling of the reference).
# Fixed-point contract (ASSUMPTION A-PLC-1..9, PLC not yet pinned in params):
#   PASS / Tier1 / Tier3 : bit-exact on the Q25.6 grid (raw == 64*model).
#   Tier2 / micro-fade   : |raw - 64*model| <= 0.5 + 1e-5 raw LSB
#                          (one GAP-1 RH_A rounding + float64 noise).
# T1 reset/idle/latency=9/II=10 ; T2 good-frame passthrough ; T3 Tier1 (1-2
# losses, +-2^28 raw clamp) ; T4 Tier2 (3-10, gain fade, no-clamp above
# ceiling) ; T5 Tier3 (>10 silence) ; T6 recovery micro-fade (a=1..12) ;
# T7 loss-during-fade re-trigger ; T8 D5 b0_en=0 with garbage payload ;
# T9 randomized soak + mid-stream sync reset + coverage gates.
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
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "codec_decode.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.codec_decode import (PlcStateMachine, PLC_FRAME_SAMPLES,
                                   PLC_TIER1_MAX_FRAMES, PLC_TIER2_MAX_FRAMES,
                                   CLIP_CEILING_LSB)

LOG = logging.getLogger("wmas.tb.plc")
CLK_NS = 10
LAT = 9                      # accept -> o_valid, all modes
II = 10                      # min accept-to-accept
NS = PLC_FRAME_SAMPLES       # 6
XW = 31
FW = NS * XW                 # 186
NL = 2                       # wrapper lanes
CLIP_RAW = int(CLIP_CEILING_LSB) * 64          # 2^28
TOL_RAW = 0.5 + 1e-5
RAW_MIN, RAW_MAX = -(1 << 30), (1 << 30) - 64

_shadow = {}
GEN = 0


class _Cyc:
    n = 0


CYC = _Cyc()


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


def s31(u):
    return u - (1 << 31) if u & (1 << 30) else u


def pack6(xs):
    v = 0
    for i, x in enumerate(xs):
        v |= (int(x) & ((1 << 31) - 1)) << (31 * i)
    return v


def unpack6(u):
    return [s31((u >> (31 * i)) & ((1 << 31) - 1)) for i in range(NS)]


async def _tick(dut, gen):
    while gen == GEN:
        await RisingEdge(dut.clk)
        if gen != GEN:
            break
        CYC.n += 1


async def start_and_reset(dut):
    global GEN
    GEN += 1
    CYC.n = 0
    _shadow.clear()
    cocotb.start_soon(Clock(dut.clk, CLK_NS, "ns").start())
    cocotb.start_soon(_tick(dut, GEN))
    for name in ("i_valid", "i_b0_en", "i_x_flat"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert rd_u(dut, "o_valid") == 0, "o_valid not cleared in reset"
        assert rd_u(dut, "o_busy") == 0, "o_busy not cleared in reset"
        assert rd_u(dut, "o_x_flat") == 0, "o_x_flat not cleared in reset"
        assert rd_u(dut, "o_tier") == 0 and rd_u(dut, "o_lost_frames") == 0
        assert rd_u(dut, "o_relock") == 0
    await FallingEdge(dut.clk)
    wr(dut, "rst_n", 1)
    await FallingEdge(dut.clk)


async def reset_pulse(dut):
    await FallingEdge(dut.clk)
    wr(dut, "i_valid", 0)
    wr(dut, "rst_n", 0)
    for _ in range(2):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert rd_u(dut, "o_valid") == 0 and rd_u(dut, "o_busy") == 0
    await FallingEdge(dut.clk)
    wr(dut, "rst_n", 1)
    await FallingEdge(dut.clk)


class RefLane:
    """Thin classification wrapper around the frozen float reference."""

    def __init__(self):
        self.sm = PlcStateMachine()

    def reset(self):
        self.sm.reset()

    def step(self, b0_en, raw):
        lost_before = self.sm.lost_frames
        rem_before = self.sm._relock_remaining   # classification only
        if b0_en:
            ref = self.sm.update(True, [v / 64.0 for v in raw])
            cat = "fade" if (lost_before > 0 or rem_before > 0) else "exact"
            trig = lost_before > 0
        else:
            ref = self.sm.update(False)
            cat = "t2" if self.sm.tier == 2 else "exact"
            trig = False
        return ref, cat, trig, self.sm.tier, min(self.sm.lost_frames, 65535)


def new_stats():
    return {"exact": 0, "t2": 0, "fade": 0, "clamp": 0, "relocks": 0,
            "tier3": 0, "maxerr": 0.0}


def check(tag, n, g, got, ref, cat, tier, lost, trig, rt, rl, rr, stats):
    assert rt == tier, f"{tag}[{n}] lane{g} tier {rt} != {tier}"
    assert rl == lost, f"{tag}[{n}] lane{g} lost {rl} != {lost}"
    assert rr == (1 if trig else 0), f"{tag}[{n}] lane{g} relock {rr} != {trig}"
    stats["relocks"] += rr
    stats["tier3"] += (tier == 3)
    for i in range(NS):
        assert RAW_MIN <= got[i] <= (1 << 30) - 1, f"{tag}[{n}] lane{g} range"
        e = abs(got[i] - 64.0 * ref[i])
        if cat == "exact":
            assert got[i] == 64.0 * ref[i], \
                f"{tag}[{n}] lane{g}[{i}] exact {got[i]} != {64.0*ref[i]}"
        else:
            assert e <= TOL_RAW, \
                f"{tag}[{n}] lane{g}[{i}] {cat} err {e} > {TOL_RAW}"
        stats[cat] += 1
        stats["maxerr"] = max(stats["maxerr"], e)
        if abs(got[i]) == CLIP_RAW:
            stats["clamp"] += 1


async def pair_step(dut, ev0, ev1, refs, stats, tag, n, expect_lat=LAT):
    """ev = (b0_en, raw6) or None (lane idle). One frame, both lanes lockstep."""
    await FallingEdge(dut.clk)
    for g, ev in enumerate((ev0, ev1)):
        if ev is None:
            set_field(dut, "i_valid", g, 1, 0)
        else:
            b0, raw = ev
            set_field(dut, "i_x_flat", g, FW, pack6(raw))
            set_field(dut, "i_b0_en", g, 1, b0)
            set_field(dut, "i_valid", g, 1, 1)
    await RisingEdge(dut.clk)          # accept edge
    await ReadOnly()
    acc = CYC.n
    await FallingEdge(dut.clk)
    for g, ev in enumerate((ev0, ev1)):
        if ev is not None:
            set_field(dut, "i_valid", g, 1, 0)
    lat = 0
    done = [ev is None for ev in (ev0, ev1)]
    outs = [None, None]
    while not all(done):
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        for g, ev in enumerate((ev0, ev1)):
            if not done[g] and get_field(dut, "o_valid", g, 1):
                done[g] = True
                outs[g] = (unpack6(get_field(dut, "o_x_flat", g, FW)),
                           get_field(dut, "o_tier", g, 2),
                           get_field(dut, "o_lost_frames", g, 16),
                           get_field(dut, "o_relock", g, 1),
                           CYC.n - acc)
        assert lat < 40, f"{tag}[{n}] timeout"
    for g, ev in enumerate((ev0, ev1)):
        if ev is None:
            continue
        b0, raw = ev
        ref, cat, trig, tier, lost = refs[g].step(b0, raw)
        xs, rt, rl, rr, lg = outs[g]
        assert lg == expect_lat, f"{tag}[{n}] lane{g} latency {lg} != {expect_lat}"
        check(tag, n, g, xs, ref, cat, tier, lost, trig, rt, rl, rr, stats)
    return outs, acc


def rnd_frame(rng, extreme=False):
    if extreme:
        pool = [RAW_MIN, RAW_MAX, CLIP_RAW, -CLIP_RAW, CLIP_RAW + 1,
                -CLIP_RAW - 1, 0, 64, -64, 1, -1]
        return [rng.choice(pool) for _ in range(NS)]
    return [rng.randrange(RAW_MIN, RAW_MAX + 1) for _ in range(NS)]


A6 = [100000 * 64, -200000 * 64, 3000000 * 64, -CLIP_RAW, CLIP_RAW - 64, 0]
B6 = [200000 * 64, -100000 * 64, 3500000 * 64, -CLIP_RAW, CLIP_RAW - 64, 64 * 64]
C6 = [-500000 * 64, 500000 * 64, -3000000 * 64, CLIP_RAW, -CLIP_RAW + 64, -64 * 64]


@cocotb.test()
async def test_t1_reset_latency_throughput(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    # idle gaps: no strobe -> no output, no state advance
    for n in range(5):
        await pair_step(dut, None, None, refs, st, "T1idle", n)
    assert rd_u(dut, "o_lost_frames") == 0
    # back-to-back passthrough: latency 9, accept-to-accept II 10
    rng = random.Random(7)
    accs, valids = [], []
    for n in range(12):
        f0, f1 = rnd_frame(rng), rnd_frame(rng, extreme=True)
        outs, acc = await pair_step(dut, (1, f0), (1, f1), refs, st, "T1", n)
        accs.append(acc)
        valids.append(acc + LAT)
    for k in range(1, len(accs)):
        assert accs[k] - accs[k - 1] == II, "II != 10"
        assert valids[k] - valids[k - 1] == II, "o_valid period != 10"
    LOG.info("T1 PASS: latency=%d clk, II=%d clk, reset/idle clean", LAT, II)


@cocotb.test()
async def test_t2_good_frame_passthrough(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    rng = random.Random(11)
    for n in range(200):
        await pair_step(dut, (1, rnd_frame(rng)),
                        (1, rnd_frame(rng, extreme=True)), refs, st, "T2", n)
    assert st["exact"] == 200 * 2 * NS and st["relocks"] == 0
    LOG.info("T2 PASS: 400 frames bit-exact passthrough")


@cocotb.test()
async def test_t3_tier1_extrapolation_clamp(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    # clamp-forcing history: 2*last - prev beyond +-2^28 raw
    big_p = [RAW_MAX] * NS
    big_n = [RAW_MIN] * NS
    for tag, hist in (("pos", (big_n, big_p)), ("neg", (big_p, big_n))):
        await reset_pulse(dut)
        for r in refs:
            r.reset()
        await pair_step(dut, (1, hist[0]), (1, hist[0]), refs, st, "T3h", 0)
        await pair_step(dut, (1, hist[1]), (1, hist[1]), refs, st, "T3h", 1)
        o1, _ = await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T3a", 2)
        o2, _ = await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T3b", 3)
        assert o1[0][1] == 1 and o1[0][2] == 1
        assert o2[0][1] == 1 and o2[0][2] == 2
        assert o1[0][0] == o2[0][0], "Tier1 must repeat for lost=1 and lost=2"
        want = CLIP_RAW if tag == "pos" else -CLIP_RAW
        assert all(v == want for v in o1[0][0]), "Tier1 clamp to +-2^28 raw"
        await pair_step(dut, (1, C6), (1, C6), refs, st, "T3r", 4)
        await pair_step(dut, (1, B6), (1, B6), refs, st, "T3r", 5)
    assert st["clamp"] >= 2 * NS
    LOG.info("T3 PASS: Tier1 1-2 losses, +-2^28 raw clamp exact (%d hits)", st["clamp"])


@cocotb.test()
async def test_t4_tier2_fade(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    await pair_step(dut, (1, A6), (1, A6), refs, st, "T4h", 0)
    await pair_step(dut, (1, B6), (1, B6), refs, st, "T4h", 1)
    await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T4a", 2)
    await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T4a", 3)
    mags = []
    for n in range(3, 11):                      # lost = 3..10
        o, _ = await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T4", n)
        assert o[0][1] == 2 and o[0][2] == n
        mags.append(abs(o[0][0][0]))
    assert all(mags[k] > mags[k + 1] for k in range(len(mags) - 1)), "gain not fading"
    # Tier-2 above ceiling: model does NOT clamp tier 2 (A-PLC-7)
    await reset_pulse(dut)
    for r in refs:
        r.reset()
    big = [8000000 * 64] * NS                   # > 2^22 x-LSB
    await pair_step(dut, (1, big), (1, big), refs, st, "T4b", 0)
    await pair_step(dut, (1, big), (1, big), refs, st, "T4b", 1)
    for n in range(3):
        await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T4b", n + 2)
    o, _ = await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T4b", 5)
    assert all(abs(v) > CLIP_RAW for v in o[0][0]), "Tier2 must NOT clamp (model)"
    assert st["t2"] > 0 and st["maxerr"] <= TOL_RAW
    LOG.info("T4 PASS: Tier2 3-10 fade, maxerr=%.6f raw LSB", st["maxerr"])


@cocotb.test()
async def test_t5_tier3_silence(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    await pair_step(dut, (1, A6), (1, A6), refs, st, "T5h", 0)
    await pair_step(dut, (1, B6), (1, B6), refs, st, "T5h", 1)
    for n in range(1, 41):
        o, _ = await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T5", n)
        if n > PLC_TIER2_MAX_FRAMES:
            assert o[0][1] == 3 and o[0][0] == [0] * NS, "Tier3 must be silence"
    # recovery ramp from silence: raw divisible by 12 -> bit-exact a/12 sequence
    new = [12 * 100000] * NS
    o1, _ = await pair_step(dut, (1, new), (1, new), refs, st, "T5r", 41)
    o2, _ = await pair_step(dut, (1, new), (1, new), refs, st, "T5r", 42)
    assert o1[0][0] == [(i + 1) * 100000 for i in range(NS)], "fade1 a=1..6"
    assert o2[0][0] == [(7 + i) * 100000 for i in range(NS)], "fade2 a=7..12"
    assert o1[0][3] == 1 and o2[0][3] == 0, "relock only on first valid"
    o3, _ = await pair_step(dut, (1, new), (1, new), refs, st, "T5r", 43)
    assert o3[0][0] == new, "must fully resume after 2 fade frames"
    assert st["tier3"] >= 30 * 2
    LOG.info("T5 PASS: Tier3 >10 silence; exact a/12 recovery ramp")


@cocotb.test()
async def test_t6_recovery_microfade(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    for burst in (1, 2, 3, 5, 10, 11, 15):
        await reset_pulse(dut)
        for r in refs:
            r.reset()
        await pair_step(dut, (1, A6), (1, A6), refs, st, "T6h", 0)
        await pair_step(dut, (1, B6), (1, B6), refs, st, "T6h", 1)
        for k in range(burst):
            await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T6l", k)
        o1, _ = await pair_step(dut, (1, C6), (1, C6), refs, st, "T6f", 0)
        o2, _ = await pair_step(dut, (1, B6), (1, B6), refs, st, "T6f", 1)
        o3, _ = await pair_step(dut, (1, A6), (1, A6), refs, st, "T6p", 2)
        assert o1[0][3] == 1 and o2[0][3] == 0 and o3[0][3] == 0
        assert o2[0][0][NS - 1] == B6[NS - 1], "a=12 sample must equal new frame"
        assert o3[0][0] == A6, "passthrough after fade"
    assert st["fade"] >= 7 * 2 * 2 * NS
    LOG.info("T6 PASS: micro-fade after bursts 1..15, maxerr=%.6f raw", st["maxerr"])


@cocotb.test()
async def test_t7_loss_during_fade_retrigger(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    await pair_step(dut, (1, A6), (1, A6), refs, st, "T7", 0)
    await pair_step(dut, (1, B6), (1, B6), refs, st, "T7", 1)
    await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T7", 2)
    o1, _ = await pair_step(dut, (1, C6), (1, C6), refs, st, "T7", 3)   # fade1
    await pair_step(dut, (0, [0] * NS), (0, [0] * NS), refs, st, "T7", 4)  # lost mid-fade
    o2, _ = await pair_step(dut, (1, B6), (1, B6), refs, st, "T7", 5)   # re-trigger
    o3, _ = await pair_step(dut, (1, C6), (1, C6), refs, st, "T7", 6)   # fade2
    o4, _ = await pair_step(dut, (1, A6), (1, A6), refs, st, "T7", 7)   # pass
    assert o1[0][3] == 1 and o2[0][3] == 1, "re-lock must re-pulse o_relock"
    assert o3[0][3] == 0 and o4[0][3] == 0
    assert o4[0][0] == A6
    LOG.info("T7 PASS: loss during pending fade re-triggers full 12-sample fade")


@cocotb.test()
async def test_t8_d5_b0_en_trigger(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    rng = random.Random(99)
    await pair_step(dut, (1, A6), (1, A6), refs, st, "T8", 0)
    await pair_step(dut, (1, B6), (1, B6), refs, st, "T8", 1)
    # b0_en=0 with GARBAGE payload: data must be ignored (D5 / header-CRC fail)
    for n in range(1, 13):
        garbage0, garbage1 = rnd_frame(rng), rnd_frame(rng, extreme=True)
        o, _ = await pair_step(dut, (0, garbage0), (0, garbage1), refs, st, "T8", n + 1)
        exp_tier = 1 if n <= 2 else (2 if n <= 10 else 3)
        assert o[0][1] == exp_tier and o[1][1] == exp_tier
        assert o[0][2] == n and o[1][2] == n
    o, _ = await pair_step(dut, (1, C6), (1, C6), refs, st, "T8r", 14)
    assert o[0][3] == 1 and o[1][3] == 1
    LOG.info("T8 PASS: D5 b0_en=0 triggers tiers, payload ignored, relock on resume")


@cocotb.test()
async def test_t9_random_soak_reset_coverage(dut):
    await start_and_reset(dut)
    refs = [RefLane(), RefLane()]
    st = new_stats()
    rng0, rng1 = random.Random(0xB0C0), random.Random(0xB0C1)
    for n in range(1200):
        if n == 600:
            await reset_pulse(dut)
            for r in refs:
                r.reset()
        ev = []
        for rng in (rng0, rng1):
            if (800 <= n < 815) or (rng.random() < 0.35):
                ev.append((0, rnd_frame(rng, extreme=True)))   # garbage on loss
            else:
                ev.append((1, rnd_frame(rng, extreme=(rng.random() < 0.25))))
        await pair_step(dut, ev[0], ev[1], refs, st, "T9", n)
    assert st["exact"] > 0 and st["t2"] > 0 and st["fade"] > 0
    assert st["clamp"] > 0 and st["relocks"] > 0 and st["tier3"] > 0
    assert st["maxerr"] <= TOL_RAW
    LOG.info("T9 PASS: 2400 frames soak; %s", st)
