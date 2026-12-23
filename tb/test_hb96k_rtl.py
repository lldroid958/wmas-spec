# =============================================================================
# tb/test_hb96k_rtl.py — self-checking cocotb TB (cocotb 2.x, Icarus -g2012)
# WMAS Area 4: hb96k_decim2 / hb96k_interp2 vs reference/wmas_ref/halfband_96k.py.
# Imports the reference model DIRECTLY (no re-modeling of the filter).
#   T1: RTL coefficient-literal cross-check vs symmetric_pairs() + impulse at
#       n=0 AND n=1 (covers all 47 taps) + DC +1.0/-1.0 full-scale step unity
#       gain + mid-stream reset, all sample-by-sample vs the reference push().
#   T2: RTL loopback decim -> interp impulse: exact 46-sample @96k round-trip
#       peak, exact mirror about 46, 23-sample one-way symmetry.
#   T3: GAP-1 +/-0.5 LSB ties (both signs, half-away vs half-even discriminating),
#       +/-1 LSB around ties via q0*(-43)+q4*(+1)=+1, sign-aligned full-scale
#       saturation boundary vectors (+8388607 / -8388608) for both cores.
#   T4: randomized fuzz (816 random 24-bit samples) incl. 48-sample 500 us
#       frame boundaries, boundary-value injection, random idle gaps,
#       back-to-back 1-sample/clk bursts, and 100/200 clk-per-sample pacing
#       (9.6 MSPS numerology: 4800 clk per 500 us superframe).
# =============================================================================
import logging
import os
import re
import sys

import numpy as np

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge
from cocotb.utils import get_sim_time


def _spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else []
    cands += [os.path.join(here, ".."), os.path.join(here, "..", "wmas-spec"), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "reference", "wmas_ref", "halfband_96k.py")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")


ROOT = _spec_root()
sys.path.insert(0, os.path.join(ROOT, "reference"))
from wmas_ref.halfband_96k import (  # direct reference import
    AUDIO_BITS,
    CENTER,
    N_TAPS,
    RECOMMENDED_FRAC,
    HalfBandDecim2,
    HalfBandInterp2,
    design_halfband_47,
    quantize_coeffs,
    symmetric_pairs,
)

LOG = logging.getLogger("wmas.tb.hb96k")
CLK_NS = 10
FRAC = RECOMMENDED_FRAC                          # 19 (Q1.19)
Q = quantize_coeffs(design_halfband_47(), FRAC)
PAIRS, CENTER_Q = symmetric_pairs(Q)             # 12 x (k, q[k]) + q[23]
G24 = Q[0::2]                                    # interpolator even branch
LO, HI = -(1 << 23), (1 << 23) - 1
A = HI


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


def rd_s(dut, name, width=24):
    v = rd_u(dut, name)
    return v - (1 << width) if v >= (1 << (width - 1)) else v


def gap1(acc, shift):
    """Independent GAP-1 formula for directed expected values (not the DUT path)."""
    mag = (abs(int(acc)) + (1 << (shift - 1))) >> shift
    y = -mag if acc < 0 else mag
    return max(LO, min(HI, y))


def fresh_dec():
    return HalfBandDecim2(Q, FRAC)


def fresh_itp():
    return HalfBandInterp2(Q, FRAC)


async def _reset_outputs_zero(dut):
    for v in ("dec_out_valid", "dec_out_sample", "itp_out_valid", "itp_out_even",
              "itp_out_odd", "lb_out_valid", "lb_out_even", "lb_out_odd"):
        assert rd_u(dut, v) == 0, f"{v} not cleared in reset"


async def do_reset(dut):
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    for n in ("dec_in_valid", "dec_in_sample", "itp_in_valid", "itp_in_sample"):
        wr(dut, n, 0)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(clk)
        await ReadOnly()
        await _reset_outputs_zero(dut)
    await FallingEdge(clk)
    wr(dut, "rst_n", 1, 1)
    await FallingEdge(clk)


async def start_and_reset(dut):
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    await do_reset(dut)


async def push_dec(dut, x, n, tag, read_loop=True):
    """Push one 96k sample; check even-phase emit, 1-clk pulses, loopback pair.

    Accept edge E: decimator registers y (out_valid high during [E, E+1)).
    E+1: loopback interpolator accepts y; its pair is readable after E+1.
    """
    clk = sig(dut, "clk")
    expect = 1 if (n % 2 == 0) else 0
    await FallingEdge(clk)
    wr(dut, "dec_in_sample", x, 24)
    wr(dut, "dec_in_valid", 1, 1)
    await RisingEdge(clk)                        # accept edge E
    await ReadOnly()
    assert rd_u(dut, "lb_out_valid") == 0, f"{tag}: lb valid not a 1-clk pulse"
    v = rd_u(dut, "dec_out_valid")
    assert v == expect, f"{tag}: dec_out_valid {v} != phase {expect} at n={n}"
    y = rd_s(dut, "dec_out_sample") if v else None
    await FallingEdge(clk)
    wr(dut, "dec_in_valid", 0, 1)
    lb = None
    if read_loop:
        await RisingEdge(clk)                    # E+1: loopback accepts y
        await ReadOnly()
        assert rd_u(dut, "dec_out_valid") == 0, f"{tag}: dec valid not a 1-clk pulse"
        lv = rd_u(dut, "lb_out_valid")
        assert lv == expect, f"{tag}: lb_out_valid {lv} != {expect} at n={n}"
        if lv:
            lb = (rd_s(dut, "lb_out_even"), rd_s(dut, "lb_out_odd"))
        await FallingEdge(clk)
    return y, lb


async def push_itp(dut, x, tag):
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "itp_in_sample", x, 24)
    wr(dut, "itp_in_valid", 1, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "itp_out_valid") == 1, f"{tag}: itp_out_valid not set"
    e, o = rd_s(dut, "itp_out_even"), rd_s(dut, "itp_out_odd")
    await FallingEdge(clk)
    wr(dut, "itp_in_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "itp_out_valid") == 0, f"{tag}: itp valid not a 1-clk pulse"
    await FallingEdge(clk)
    return e, o


async def run_dec_stream(dut, xs, tag):
    """Fresh-reset decimator stream, sample-by-sample vs a fresh reference."""
    ref = fresh_dec()
    ys = []
    for n, x in enumerate(xs):
        y, _ = await push_dec(dut, int(x), n, f"{tag}/n={n}", read_loop=False)
        exp = ref.push(int(x))
        assert (y is None) == (exp is None), f"{tag}: phase mismatch at n={n}"
        if exp is not None:
            assert y == exp, f"{tag}: dec y[{n // 2}] = {y} != ref {exp}"
            ys.append(y)
    return ys


async def run_itp_stream(dut, xs, tag):
    ref = fresh_itp()
    z = []
    for m, x in enumerate(xs):
        e, o = await push_itp(dut, int(x), f"{tag}/m={m}")
        assert (e, o) == ref.push(int(x)), f"{tag}: itp pair mismatch at m={m}"
        z.extend((e, o))
    return z


async def dec_burst(dut, xs, tag):
    """Back-to-back: in_valid high every clock (1 sample/clk acceptance)."""
    clk = sig(dut, "clk")
    ys = []
    await FallingEdge(clk)
    for k, x in enumerate(xs):
        wr(dut, "dec_in_sample", x, 24)
        wr(dut, "dec_in_valid", 1, 1)
        await RisingEdge(clk)
        await ReadOnly()
        v = rd_u(dut, "dec_out_valid")
        assert v == (1 if k % 2 == 0 else 0), f"{tag}: phase wrong at k={k}"
        if v:
            ys.append(rd_s(dut, "dec_out_sample"))
        await FallingEdge(clk)
    wr(dut, "dec_in_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "dec_out_valid") == 0, f"{tag}: valid not a 1-clk pulse"
    await FallingEdge(clk)
    return ys


async def itp_burst(dut, xs, tag):
    clk = sig(dut, "clk")
    z = []
    await FallingEdge(clk)
    for k, x in enumerate(xs):
        wr(dut, "itp_in_sample", x, 24)
        wr(dut, "itp_in_valid", 1, 1)
        await RisingEdge(clk)
        await ReadOnly()
        assert rd_u(dut, "itp_out_valid") == 1, f"{tag}: valid not set at k={k}"
        z.extend((rd_s(dut, "itp_out_even"), rd_s(dut, "itp_out_odd")))
        await FallingEdge(clk)
    wr(dut, "itp_in_valid", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd_u(dut, "itp_out_valid") == 0, f"{tag}: valid not a 1-clk pulse"
    await FallingEdge(clk)
    return z


async def push_dec_paced(dut, x, gap):
    """One dec push with exactly `gap` clocks between accept edges."""
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "dec_in_sample", x, 24)
    wr(dut, "dec_in_valid", 1, 1)
    await RisingEdge(clk)
    t = float(get_sim_time("ns"))
    await ReadOnly()
    y = rd_s(dut, "dec_out_sample") if rd_u(dut, "dec_out_valid") else None
    await FallingEdge(clk)
    wr(dut, "dec_in_valid", 0, 1)
    for _ in range(gap - 1):
        await RisingEdge(clk)
    return y, t


async def push_itp_paced(dut, x, gap):
    clk = sig(dut, "clk")
    await FallingEdge(clk)
    wr(dut, "itp_in_sample", x, 24)
    wr(dut, "itp_in_valid", 1, 1)
    await RisingEdge(clk)
    t = float(get_sim_time("ns"))
    await ReadOnly()
    assert rd_u(dut, "itp_out_valid") == 1
    pair = (rd_s(dut, "itp_out_even"), rd_s(dut, "itp_out_odd"))
    await FallingEdge(clk)
    wr(dut, "itp_in_valid", 0, 1)
    for _ in range(gap - 1):
        await RisingEdge(clk)
    return pair, t


@cocotb.test()
async def test_t1_impulse_step_dc(dut):
    """T1: coeff cross-check, 47-tap impulse (n=0 and n=1), DC unity, reset."""
    # Runtime coefficient cross-check: RTL source literals vs symmetric_pairs().
    pat = re.compile(r"(\d+)\s*:\s*hb96k_pair_coeff\s*=\s*(-?)20'sd(\d+)\s*;")
    for fname in ("hb96k_decim2.sv", "hb96k_interp2.sv"):
        with open(os.path.join(ROOT, "rtl", fname)) as f:
            txt = f.read()
        found = {int(k): (-int(v) if s else int(v)) for k, s, v in pat.findall(txt)}
        assert len(found) == 12, f"{fname}: expected 12 pair literals, got {len(found)}"
        for j, (_, v) in enumerate(PAIRS):
            assert found[j] == v, f"{fname}: pair {j} {found[j]} != ref {v}"
        assert re.search(r"HB_FRAC\s*=\s*19\b", txt), f"{fname}: HB_FRAC != 19"
    assert CENTER_Q == (1 << (FRAC - 1)) == 262144
    LOG.info("T1: RTL coefficient literals == reference symmetric_pairs (12 pairs, Q1.19)")

    await start_and_reset(dut)

    # Decimator impulse at n=0: exercises even-index taps q[0], q[2], ..., q[46].
    ys = await run_dec_stream(dut, [A] + [0] * 119, "T1/dec_imp0")
    exp0 = [gap1(int(Q[2 * m]) * A, FRAC) if 2 * m < N_TAPS else 0 for m in range(60)]
    assert ys == exp0, "T1: dec impulse n=0 != structural tap expectation"
    assert all(ys[m] == ys[23 - m] for m in range(24)), "T1: one-way symmetry"
    assert max(i for i, v in enumerate(ys) if v) == 23
    assert all(v == 0 for v in ys[24:])

    # Decimator impulse at n=1: exercises odd-index taps (incl. center at m=12).
    await do_reset(dut)
    ys = await run_dec_stream(dut, [0, A] + [0] * 118, "T1/dec_imp1")
    exp1 = [gap1(int(Q[2 * m - 1]) * A, FRAC) if 1 <= 2 * m - 1 < N_TAPS else 0
            for m in range(60)]
    assert ys == exp1, "T1: dec impulse n=1 != structural tap expectation"

    # Interpolator impulse: even branch g[k], odd branch exact delay 11 @48k.
    await do_reset(dut)
    zi = await run_itp_stream(dut, [A] + [0] * 59, "T1/itp_imp")
    exp_even = [gap1(int(G24[m]) * A, FRAC - 1) if m < 24 else 0 for m in range(60)]
    assert zi[0::2] == exp_even
    assert zi[1::2] == [A if m == 11 else 0 for m in range(60)]
    assert all(zi[23 - d] == zi[23 + d] for d in range(24)), "T1: itp mirror @23"

    # DC unity gain: +1.0 / -1.0 full-scale steps and a small constant.
    for c in (HI, LO, 1234567):
        await do_reset(dut)
        ys = await run_dec_stream(dut, [c] * 120, f"T1/dec_dc{c}")
        assert all(v == c for v in ys[23:]), f"T1: dec DC steady-state != {c}"
        await do_reset(dut)
        zi = await run_itp_stream(dut, [c] * 60, f"T1/itp_dc{c}")
        assert all(v == c for v in zi[46:]), f"T1: itp DC steady-state != {c}"

    # Mid-stream reset: history/phase cleared -> fresh impulse response.
    await do_reset(dut)
    ys = await run_dec_stream(dut, [A] + [0] * 59, "T1/dec_post_reset")
    assert ys[0] == gap1(int(Q[0]) * A, FRAC)
    LOG.info("T1 PASS: coeffs, impulse n=0/n=1, DC +/-FS unity, reset — bit-exact")


@cocotb.test()
async def test_t2_roundtrip_group_delay(dut):
    """T2: RTL loopback decim -> interp impulse, exact 46-sample @96k peak."""
    await start_and_reset(dut)
    ref_d, ref_i = fresh_dec(), fresh_itp()
    ys, z = [], []
    for n in range(120):
        x = A if n == 0 else 0
        y, lb = await push_dec(dut, x, n, f"T2/n={n}", read_loop=True)
        exp = ref_d.push(x)
        assert (y is None) == (exp is None), f"T2: phase mismatch at n={n}"
        if exp is not None:
            assert y == exp, f"T2: dec mismatch at n={n}"
            ys.append(y)
            ez = ref_i.push(exp)
            assert lb == ez, f"T2: loopback pair {lb} != ref {ez} at n={n}"
            z.extend(lb)
    assert len(z) == 120
    peak = max(range(len(z)), key=lambda i: z[i])
    assert peak == 46, f"T2: round-trip peak at {peak}, expected exactly 46"
    assert all(z[46 - d] == z[46 + d] for d in range(47)), "T2: mirror about 46"
    assert all(v == 0 for v in z[93:]), "T2: support tail not zero"
    assert all(ys[m] == ys[23 - m] for m in range(24)), "T2: one-way symmetry"
    LOG.info("T2 PASS: RTL loopback round-trip peak exactly 46 samples @96k "
             "(479.167 us), mirror exact")


@cocotb.test()
async def test_t3_ties_and_saturation(dut):
    """T3: GAP-1 +/-0.5 LSB ties both signs, +/-1 LSB boundaries, +/-FS sat."""
    await start_and_reset(dut)

    # Dec center-only ties: impulse v at n=23 -> acc = v*2^18 at n=46 (m=23).
    # Odd v gives exact +/-0.5, +/-1.5, ... ties; v=1 -> 1 and v=5 -> 3
    # discriminate half-away-from-zero vs half-even (which would give 0 / 2).
    for v in (1, -1, 3, -3, 5, -5, 7, -7, HI, -HI, LO):
        await do_reset(dut)
        xs = [0] * 23 + [v] + [0] * 36
        ys = await run_dec_stream(dut, xs, f"T3/dec_tie_v{v}")
        away = (abs(v) + 1) // 2 if v % 2 else abs(v) // 2
        away = -away if v < 0 else away
        assert ys[23] == gap1(v * (1 << 18), FRAC) == away, f"T3: tie v={v}"

    # Dec tie +/-1 LSB: q0*(-43) + q4*(+1) = +1 (and mirror) around v*2^18.
    for v in (1, -1):
        for delta, (a, b) in ((1, (-43, 1)), (-1, (43, -1))):
            await do_reset(dut)
            xs = [0] * 60
            xs[23], xs[42], xs[46] = v, b, a
            ys = await run_dec_stream(dut, xs, f"T3/dec_tie1_v{v}_d{delta}")
            acc = v * (1 << 18) + int(Q[0]) * a + int(Q[4]) * b
            assert acc == v * (1 << 18) + delta
            assert ys[23] == gap1(acc, FRAC), f"T3: dec tie+/-1 v={v} d={delta}"

    # Dec coarse tie offset via q[22] (x[24] lands on k=22 at n=46).
    for v in (1, -1):
        for u in (1, -1):
            await do_reset(dut)
            xs = [0] * 60
            xs[23], xs[24] = v, u
            ys = await run_dec_stream(dut, xs, f"T3/dec_tieq22_v{v}_u{u}")
            assert ys[23] == gap1(v * (1 << 18) + int(Q[22]) * u, FRAC)

    # Interp ties: u at m=0 -> even[11] = g11*u/2^18; g11 = 165519 (odd) gives
    # exact .5 fractions. u=393216 -> 248279 (half-even would give 248278).
    for u in (131072, 393216, -131072, -393216):
        await do_reset(dut)
        zi = await run_itp_stream(dut, [u] + [0] * 59, f"T3/itp_tie_u{u}")
        assert zi[22] == gap1(int(G24[11]) * u, FRAC - 1), f"T3: itp tie u={u}"
        assert zi[23] == u, "T3: odd branch must be the exact delayed copy"

    # Interp tie +/-1 LSB at m=11: g0*(-43) + g2*(+1) = +1 (and mirror).
    for u in (131072, -131072):
        for delta, (a, b) in ((1, (-43, 1)), (-1, (43, -1))):
            await do_reset(dut)
            xs = [0] * 60
            xs[0], xs[9], xs[11] = u, b, a
            zi = await run_itp_stream(dut, xs, f"T3/itp_tie1_u{u}_d{delta}")
            acc = int(G24[11]) * u + int(G24[0]) * a + int(G24[2]) * b
            assert acc == int(G24[11]) * u + delta
            assert zi[22] == gap1(acc, FRAC - 1), f"T3: itp tie+/-1 u={u} d={delta}"

    # Dec full-scale saturation: sign-aligned worst case |acc| = 2^23*sum|q|.
    signs = np.sign(Q).astype(np.int64)
    for want, sgn in ((HI, +1), (LO, -1)):
        await do_reset(dut)
        xs = [0] * 60
        for j in range(N_TAPS):
            s = int(signs[N_TAPS - 1 - j]) * sgn
            xs[j] = HI if s > 0 else (LO if s < 0 else 0)
        ys = await run_dec_stream(dut, xs, f"T3/dec_sat{want}")
        assert ys[23] == want, f"T3: dec saturation != {want}"
        assert all(LO <= y <= HI for y in ys)

    # Interp full-scale saturation on the even branch (post-shift mag > 2^23-1).
    gs = np.sign(G24).astype(np.int64)
    for want, sgn in ((HI, +1), (LO, -1)):
        await do_reset(dut)
        xs = [0] * 30
        for m in range(24):
            s = int(gs[23 - m]) * sgn
            xs[m] = HI if s > 0 else (LO if s < 0 else 0)
        zi = await run_itp_stream(dut, xs, f"T3/itp_sat{want}")
        assert zi[46] == want, f"T3: itp saturation != {want}"
    LOG.info("T3 PASS: +/-0.5 LSB ties (both signs), +/-1 LSB boundaries, "
             "+8388607/-8388608 saturation — bit-exact")


@cocotb.test()
async def test_t4_fuzz_frames_pacing(dut):
    """T4: 816 random samples, 48-sample frames, bursts, 100/200-clk pacing."""
    await start_and_reset(dut)
    rng = np.random.default_rng(0x96B47)
    ref_d, ref_lb, ref_i = fresh_dec(), fresh_itp(), fresh_itp()
    edges = (HI, LO, 0, 1, -1)
    n = ny = nz = n_itp = 0

    # 10 x 48-sample 500 us frames @96k through decim + RTL loopback.
    for fr in range(10):
        for k in range(48):
            x = int(edges[int(rng.integers(0, 5))]) if k == 0 \
                else int(rng.integers(LO, HI + 1))
            y, lb = await push_dec(dut, x, n, f"T4/fr{fr}/n{n}", read_loop=True)
            exp = ref_d.push(x)
            assert (y is None) == (exp is None), f"T4: phase mismatch n={n}"
            if exp is not None:
                assert y == exp, f"T4: dec mismatch n={n}: {y} != {exp}"
                ny += 1
                ez = ref_lb.push(exp)
                assert lb == ez, f"T4: loopback mismatch n={n}: {lb} != {ez}"
                nz += 2
            n += 1
            for _ in range(int(rng.integers(0, 3))):    # random idle gaps
                await RisingEdge(sig(dut, "clk"))
        assert n % 48 == 0 and ny % 24 == 0 and nz % 48 == 0, "T4: frame slip"
    assert (n, ny, nz) == (480, 240, 480)

    # Standalone interpolator fuzz: 10 x 24-sample frames @48k.
    for fr in range(10):
        for k in range(24):
            x = int(edges[int(rng.integers(0, 5))]) if k == 0 \
                else int(rng.integers(LO, HI + 1))
            e, o = await push_itp(dut, x, f"T4/itp/fr{fr}/m{n_itp}")
            assert (e, o) == ref_i.push(x), f"T4: itp mismatch m={n_itp}"
            n_itp += 1
        assert n_itp % 24 == 0
    assert n_itp == 240

    # Back-to-back bursts: in_valid high every clock (1 sample/clk acceptance).
    await do_reset(dut)
    xb = rng.integers(LO, HI + 1, 96, dtype=np.int64).tolist()
    ref_d2 = fresh_dec()
    exp_ys = [v for v in (ref_d2.push(int(v)) for v in xb) if v is not None]
    ys = await dec_burst(dut, xb, "T4/burst_dec")
    assert ys == exp_ys, "T4: back-to-back dec burst mismatch"
    await do_reset(dut)
    ref_i2 = fresh_itp()
    exp_z = []
    for v in exp_ys:
        exp_z.extend(ref_i2.push(int(v)))
    z = await itp_burst(dut, exp_ys, "T4/burst_itp")
    assert z == exp_z, "T4: back-to-back itp burst mismatch"

    # Frame pacing: 100 clk per 96k sample, 200 clk per 48k sample.
    # ASSUMPTION: TB clock is 10 ns for sim speed; the cycle counts are the
    # 9.6 MSPS numerology invariant (48 x 100 = 24 x 200 = 4800 clk = 500 us).
    await do_reset(dut)
    ref_d3 = fresh_dec()
    xp = rng.integers(LO, HI + 1, 48, dtype=np.int64).tolist()
    ts, ys = [], []
    for x in xp:
        y, t = await push_dec_paced(dut, int(x), 100)
        ts.append(t)
        exp = ref_d3.push(int(x))
        assert (y is None) == (exp is None)
        if exp is not None:
            assert y == exp
            ys.append(y)
    assert len(ys) == 24
    for a, b in zip(ts, ts[1:]):
        assert round((b - a) / CLK_NS) == 100, "T4: dec pacing != 100 clk/sample"
    assert round((ts[-1] - ts[0]) / CLK_NS) == 47 * 100

    await do_reset(dut)
    ref_i3 = fresh_itp()
    yp = rng.integers(LO, HI + 1, 24, dtype=np.int64).tolist()
    ts = []
    for x in yp:
        pair, t = await push_itp_paced(dut, int(x), 200)
        ts.append(t)
        assert pair == ref_i3.push(int(x))
    for a, b in zip(ts, ts[1:]):
        assert round((b - a) / CLK_NS) == 200, "T4: itp pacing != 200 clk/sample"
    assert round((ts[-1] - ts[0]) / CLK_NS) == 23 * 200   # 24 x 200 = 4800 clk
    LOG.info("T4 PASS: 816 random samples bit-exact; 48-sample frame boundaries, "
             "1-sample/clk bursts, 100/200-clk pacing OK")
