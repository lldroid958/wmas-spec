# =============================================================================
# tb/test_cmfb_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS v6.3-rev1.12, C §3/§3.1, E §2-3 (M2-COD-1 / M2-LAT-1).
# Imports CmfbFixed DIRECTLY from reference/wmas_ref/cmfb.py (no re-modeling).
#   T1 reset/idle/pulse/busy-gating + exact cycle latencies (325 / 343 clk)
#   T2 exact 47-sample impulse group delay (RTL cascade, bit-exact vs model)
#   T3 M2-COD-1 5-tone NPR gate < -80 dB (1/4/9/15/21 kHz, amp 2^21, skip 240)
#   T4 bit-exact equality vs CmfbFixed on 64 random 24-sample 25-bit frames
#   T5 directed GAP-1 ties, saturation corners, random 25-bit synthesis stress
#   T6 back-to-back streaming: frame period = latency + 1 clk, bit-exact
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
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "cmfb.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.cmfb import CmfbFixed, cmfb_coeff_q17  # direct reference import

LOG = logging.getLogger("wmas.tb.cmfb")
CLK_NS = 10                      # sim clock; DUT is fully synchronous
FCLK_MHZ = 96.0                  # ASSUMPTION A2: reporting clock (M2-LAT-1)
LAT_A, LAT_S = 325, 343          # exact accept-edge -> o_valid-edge latencies
LO, HI = -(1 << 24), (1 << 24) - 1
MASK25 = (1 << 25) - 1
H_Q17 = cmfb_coeff_q17()


def wr(dut, name, value, width=None):
    v = int(value)
    if width is not None:
        v &= (1 << width) - 1
    getattr(dut, name).value = v


def rd_u(dut, name):
    try:
        return int(getattr(dut, name).value)
    except ValueError as exc:
        raise AssertionError(f"{name} is X/Z: {exc}") from exc


def pack25(vals):
    v = 0
    for i, x in enumerate(vals):
        v |= (int(x) & MASK25) << (25 * i)
    return v


def unpack25(flat, n=24):
    out = []
    for i in range(n):
        raw = (flat >> (25 * i)) & MASK25
        out.append(raw - (1 << 25) if raw & (1 << 24) else raw)
    return out


def sb_pack(sb):                 # 4x6 -> flat, band-major
    return pack25([sb[b][j] for b in range(4) for j in range(6)])


def sb_unpack(flat):             # flat -> 4x6
    v = unpack25(flat, 24)
    return [v[6 * b:6 * b + 6] for b in range(4)]


async def start_and_reset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, "ns").start())
    for name, w in (("i_ana_valid", 1), ("i_ana_x_flat", 600),
                    ("i_syn_valid", 1), ("i_syn_sb_flat", 600)):
        wr(dut, name, 0, w)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(dut.clk)
        await ReadOnly()
        for v in ("o_ana_valid", "o_ana_busy", "o_syn_valid", "o_syn_busy"):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
        assert rd_u(dut, "o_ana_sb_flat") == 0, "o_ana_sb_flat not cleared"
        assert rd_u(dut, "o_syn_x_flat") == 0, "o_syn_x_flat not cleared"
    await FallingEdge(dut.clk)
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(dut.clk)


async def run_ana(dut, x24):
    """Drive one analysis frame; return (4x6 subband frame, latency in clk)."""
    await FallingEdge(dut.clk)
    assert rd_u(dut, "o_ana_busy") == 0, "analysis busy before drive"
    wr(dut, "i_ana_valid", 1)
    wr(dut, "i_ana_x_flat", pack25(x24), 600)
    await RisingEdge(dut.clk)                    # E0: accept edge
    await FallingEdge(dut.clk)
    wr(dut, "i_ana_valid", 0)
    lat = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "o_ana_valid"):
            break
        assert lat < 2000, "analysis timeout"
    assert rd_u(dut, "o_ana_busy") == 0, "busy not cleared at o_valid"
    return sb_unpack(rd_u(dut, "o_ana_sb_flat")), lat


async def run_syn(dut, sb):
    """Drive one synthesis frame; return (24-sample frame, latency in clk)."""
    await FallingEdge(dut.clk)
    assert rd_u(dut, "o_syn_busy") == 0, "synthesis busy before drive"
    wr(dut, "i_syn_valid", 1)
    wr(dut, "i_syn_sb_flat", sb_pack(sb), 600)
    await RisingEdge(dut.clk)                    # E0: accept edge
    await FallingEdge(dut.clk)
    wr(dut, "i_syn_valid", 0)
    lat = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "o_syn_valid"):
            break
        assert lat < 2000, "synthesis timeout"
    assert rd_u(dut, "o_syn_busy") == 0, "busy not cleared at o_valid"
    return unpack25(rd_u(dut, "o_syn_x_flat")), lat


async def cascade(dut, model, x24, tag):
    """RTL ana->syn vs CmfbFixed ana->syn, bit-exact at both stages."""
    sb_rtl, la = await run_ana(dut, x24)
    sb_ref = model.analyze_frame(x24)
    assert sb_rtl == sb_ref, f"{tag} analysis mismatch:\n{sb_rtl}\n{sb_ref}"
    y_rtl, ls = await run_syn(dut, sb_rtl)
    y_ref = model.synthesize_frame(sb_ref)
    assert y_rtl == y_ref, f"{tag} synthesis mismatch:\n{y_rtl}\n{y_ref}"
    return y_rtl, la, ls


@cocotb.test()
async def test_t1_reset_latency_handshake(dut):
    """Reset state, exact 325/343-clk latencies, 1-clk pulse, busy gating."""
    await start_and_reset(dut)
    for _ in range(4):
        await RisingEdge(dut.clk)
        await ReadOnly()
        for v in ("o_ana_valid", "o_syn_valid", "o_ana_busy", "o_syn_busy"):
            assert rd_u(dut, v) == 0, f"spurious {v} while idle"

    sb, la = await run_ana(dut, [0] * 24)
    assert la == LAT_A, f"analysis latency {la} != {LAT_A}"
    assert sb == [[0] * 6 for _ in range(4)]
    y, ls = await run_syn(dut, sb)
    assert ls == LAT_S, f"synthesis latency {ls} != {LAT_S}"
    assert y == [0] * 24

    # o_valid is exactly a 1-cycle pulse
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert rd_u(dut, "o_ana_valid") == 0 and rd_u(dut, "o_syn_valid") == 0

    # i_valid while busy is ignored (ASSUMPTION A5): garbage mid-frame request
    await FallingEdge(dut.clk)
    wr(dut, "i_ana_valid", 1)
    wr(dut, "i_ana_x_flat", pack25([1 << 16] + [0] * 23), 600)
    await RisingEdge(dut.clk)                    # accept
    await FallingEdge(dut.clk)
    wr(dut, "i_ana_x_flat", pack25([LO] * 24), 600)   # garbage while busy
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    wr(dut, "i_ana_valid", 0)
    lat = 0
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "o_ana_valid"):
            break
        assert lat < 2000
    got = sb_unpack(rd_u(dut, "o_ana_sb_flat"))
    ref = CmfbFixed().analyze_frame([1 << 16] + [0] * 23)
    assert got == ref, "mid-frame garbage request was not ignored"
    # directed GAP-1 tie: h_q17[0][0] = -1 (odd) -> RH_A(-+0.5) = -+1
    assert got[0][0] == -1, f"RH_A tie: {got[0][0]} != -1"

    LOG.info("T1 PASS: LAT_A=%d clk (%.2f us @96MHz), LAT_S=%d clk (%.2f us)",
             LAT_A, LAT_A / FCLK_MHZ, LAT_S, LAT_S / FCLK_MHZ)


@cocotb.test()
async def test_t2_impulse_group_delay_47(dut):
    """Exact 47-sample group delay through the RTL cascade (and bit-exact)."""
    await start_and_reset(dut)
    model = CmfbFixed()
    y = []
    frames = [[1 << 23] + [0] * 23] + [[0] * 24 for _ in range(3)]
    for k, f in enumerate(frames):
        yy, _, _ = await cascade(dut, model, f, f"T2 frame {k}")
        y.extend(yy)
    peak = max(range(len(y)), key=lambda i: abs(y[i]))
    assert peak == 47, f"impulse peak at {peak}, expected 47"
    LOG.info("T2 PASS: impulse peak index = %d (value %d), exact 47-sample delay",
             peak, y[peak])


@cocotb.test()
async def test_t3_npr_gate(dut):
    """M2-COD-1: 5-tone NPR < -80 dB (amp 2^21, skip 240), bit-exact vs model."""
    await start_and_reset(dut)
    model = CmfbFixed()
    freqs = [1000, 4000, 9000, 15000, 21000]
    amp = 2097152
    n_frames, skip = 30, 240
    n_samp = n_frames * 24
    x = [int(round(sum(amp * math.sin(2.0 * math.pi * f * n / 48000.0)
                       for f in freqs))) for n in range(n_samp)]
    y = []
    for k in range(n_frames):
        yy, _, _ = await cascade(dut, model, x[24 * k:24 * k + 24], f"T3 f{k}")
        y.extend(yy)
    err_p = sum((y[i] - x[i - 47]) ** 2 for i in range(skip, n_samp))
    sig_p = sum(x[i - 47] ** 2 for i in range(skip, n_samp))
    npr_db = 10.0 * math.log10(err_p / sig_p)
    assert npr_db < -80.0, f"NPR {npr_db:.2f} dB >= -80 dB"
    LOG.info("T3 PASS: M2-COD-1 NPR = %.2f dB (< -80 dB), %d frames bit-exact",
             npr_db, n_frames)


@cocotb.test()
async def test_t4_random_bit_exact(dut):
    """64 seeded random 24-sample frames, full 25-bit M/S range, bit-exact."""
    await start_and_reset(dut)
    model = CmfbFixed()
    rng = random.Random(0xC0FFEE)
    n = 64
    for k in range(n):
        frame = [rng.randint(LO, HI) for _ in range(24)]
        await cascade(dut, model, frame, f"T4 frame {k}")
    LOG.info("T4 PASS: %d random 25-bit frames bit-exact (analysis+synthesis)", n)


def _ana_sat_frames(a):
    """3-frame stimulus aligning all 48 taps of band 0 at global s=48."""
    x = [0] * 72
    for m in range(1, 49):
        h = H_Q17[0][48 - m]
        x[m] = a if h > 0 else (-a if h < 0 else 0)
    return [x[0:24], x[24:48], x[48:72]]


def _syn_sat_frame(a):
    """Subband frame aligning phase t=0 of output j=5 (partial 24-tap sum)."""
    sb = [[0] * 6 for _ in range(4)]
    for b in range(4):
        for i in range(6):
            h = H_Q17[b][27 + 4 * i]
            sb[b][i] = a if h > 0 else (-a if h < 0 else 0)
    return sb


@cocotb.test()
async def test_t5_rounding_saturation_corners(dut):
    """Directed GAP-1 ties + both saturation rails + random 25-bit synthesis."""
    await start_and_reset(dut)
    model = CmfbFixed()
    n_sat = 0

    directed = [[0] * 24, [LO] * 24, [HI] * 24,
                [LO if (i & 1) else HI for i in range(24)]]
    for amp in (1, -1, 1 << 16, -(1 << 16), 3 << 16, -(3 << 16), HI, LO):
        for pos in (0, 4, 20):
            f = [0] * 24
            f[pos] = amp
            directed.append(f)
    for k, f in enumerate(directed):
        sb, _ = await run_ana(dut, f)
        ref = model.analyze_frame(f)
        assert sb == ref, f"T5 ana #{k} mismatch"
        n_sat += sum(v in (LO, HI) for row in sb for v in row)
        y, _ = await run_syn(dut, sb)
        yref = model.synthesize_frame(ref)
        assert y == yref, f"T5 syn #{k} mismatch"
        n_sat += sum(v in (LO, HI) for v in y)

    # RH_A tie checks: impulse +-2^16 at s=0 hits odd h_q17[0][0] = -1 (fresh reset)
    for amp, want in ((1 << 16, -1), (-(1 << 16), 1)):
        await FallingEdge(dut.clk)
        wr(dut, "rst_n", 0, 1)
        for _ in range(3):
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        wr(dut, "rst_n", 1, 1)
        await FallingEdge(dut.clk)
        model = CmfbFixed()
        f = [amp] + [0] * 23
        sb, _ = await run_ana(dut, f)
        ref = model.analyze_frame(f)
        assert sb == ref and sb[0][0] == want, f"T5 RH_A tie {amp}: {sb[0][0]}"

    # sign-aligned saturation stimuli (both rails, both banks; use +-HI so -a fits 25s)
    for a in (HI, -HI):
        for k, f in enumerate(_ana_sat_frames(a)):
            sb, _ = await run_ana(dut, f)
            ref = model.analyze_frame(f)
            assert sb == ref, f"T5 ana-sat {a} #{k}"
            n_sat += sum(v in (LO, HI) for row in sb for v in row)
            y, _ = await run_syn(dut, sb)
            yref = model.synthesize_frame(ref)
            assert y == yref, f"T5 ana-sat syn {a} #{k}"
        sbf = _syn_sat_frame(a)
        y, _ = await run_syn(dut, sbf)
        yref = model.synthesize_frame(sbf)
        assert y == yref, f"T5 syn-sat {a}"
        n_sat += sum(v in (LO, HI) for v in y)

    # random full-range 25-bit subband frames straight into synthesis
    rng = random.Random(9)
    for k in range(32):
        sbf = [[rng.randint(LO, HI) for _ in range(6)] for _ in range(4)]
        y, _ = await run_syn(dut, sbf)
        yref = model.synthesize_frame(sbf)
        assert y == yref, f"T5 rand-syn #{k}"
        n_sat += sum(v in (LO, HI) for v in y)

    assert n_sat > 0, "saturation logic never exercised"
    LOG.info("T5 PASS: directed ties/corners + %d saturated samples clipped exactly", n_sat)


@cocotb.test()
async def test_t6_back_to_back_stream(dut):
    """i_valid held high: one frame per LAT+1 clk, all outputs bit-exact."""
    await start_and_reset(dut)
    model = CmfbFixed()
    rng = random.Random(77)
    n = 8
    frames = [[rng.randint(LO, HI) for _ in range(24)] for _ in range(n)]
    sbs = [model.analyze_frame(f) for f in frames]

    await FallingEdge(dut.clk)
    wr(dut, "i_ana_valid", 1)
    wr(dut, "i_ana_x_flat", pack25(frames[0]), 600)
    await RisingEdge(dut.clk)                    # accept frame 0
    lat = 0
    done = 0
    periods = []
    while done < n:
        await RisingEdge(dut.clk)
        await ReadOnly()
        lat += 1
        if rd_u(dut, "o_ana_valid"):
            got = sb_unpack(rd_u(dut, "o_ana_sb_flat"))
            assert got == sbs[done], f"T6 frame {done} mismatch"
            periods.append(lat)
            lat = 0
            done += 1
            if done < n:
                await FallingEdge(dut.clk)
                wr(dut, "i_ana_x_flat", pack25(frames[done]), 600)
    await FallingEdge(dut.clk)
    wr(dut, "i_ana_valid", 0)
    assert periods[0] == LAT_A, f"T6 first latency {periods[0]}"
    assert all(p == LAT_A + 1 for p in periods[1:]), f"T6 periods {periods}"
    LOG.info("T6 PASS: %d streamed frames, period %d clk (%.2f us/frame @96MHz)",
             n, LAT_A + 1, (LAT_A + 1) / FCLK_MHZ)
