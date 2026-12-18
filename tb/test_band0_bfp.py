# test_band0_bfp.py — cocotb self-checking TB for tpdf_prng + band0_bfp_enc.
# Consumes the FROZEN golden vectors read-only:
#   reference/vectors/band0_bfp_boundaries.json   (100 vectors, zero dither)
#   reference/vectors/band0_bfp_tpdf_vectors.json ( 16 vectors, stream_id 0)
# Asserts bit-exact e_b and every q, exact Q16 dither fractions, PRNG seed /
# 16-draw warm-up / free-run (no reseed), x_hat reconstruction, 3/5/10-cycle latency.
import json
import os
import random
from fractions import Fraction

import cocotb
from cocotb.triggers import FallingEdge

HERE = os.path.dirname(os.path.abspath(__file__))
VEC_DIR = os.environ.get("WMAS_VECTORS", os.path.join(HERE, "..", "reference", "vectors"))
M32 = 0xFFFFFFFF


# ---- mirror of frozen reference/wmas_ref (validated against the repo model) ----
def derive_stream_seed(base=0x12345678, sid=0):
    z = ((base & M32) + ((sid & M32) * 0x9E3779B9)) & M32
    z ^= z >> 16; z = (z * 0x85EBCA6B) & M32
    z ^= z >> 13; z = (z * 0xC2B2AE35) & M32
    z ^= z >> 16
    return 0x9E3779B9 if z == 0 else z


def xs32(s):
    s ^= (s << 13) & M32
    s ^= s >> 17
    s ^= (s << 5) & M32
    return s & M32


class RefPrng:
    def __init__(self, sid=0):
        self.state = derive_stream_seed(0x12345678, sid)
        for _ in range(16):                      # tpdf_prng_warmup_draws
            self.state = xs32(self.state)

    def u16(self):
        self.state = xs32(self.state)
        return (self.state >> 16) & 0xFFFF

    def tpdf_q16(self):                          # exact Q16 integer variate
        return self.u16() + self.u16() - 65536


def ref_round(x: Fraction) -> int:               # GAP-1: half away from zero
    n, d = x.numerator, x.denominator
    q, _ = divmod(abs(n) * 2 + d, 2 * d)
    return q if n >= 0 else -q


def ref_encode(x, dither=None):
    if dither is None:
        dither = [Fraction(0)] * 6
    p = max(abs(v) for v in x)
    e = 0
    for ee in range(16):
        if (p << ee) <= (32767 << 9):
            e = ee
    q = [max(-32768, min(32767, ref_round(Fraction(v) * Fraction(2) ** (e - 9) + d)))
         for v, d in zip(x, dither)]
    return e, q


def s25(v):
    return v - (1 << 25) if v & (1 << 24) else v


def s16(v):
    return v - (1 << 16) if v & (1 << 15) else v


def load(name):
    with open(os.path.join(VEC_DIR, name), encoding="utf-8") as fh:
        return json.load(fh)


async def reset(dut):
    dut.rst_n.value = 0
    for sig in ("init_start_z", "init_start_d", "init_start_p",
                "in_valid_z", "in_valid_d", "draw_stb_p", "pair_stb_p"):
        getattr(dut, sig).value = 0
    for _ in range(4):
        await FallingEdge(dut.clk)
    dut.rst_n.value = 1
    await FallingEdge(dut.clk)


async def prng_init(dut, start_sig, sid_sig, ready_sig, sid):
    getattr(dut, start_sig).value = 1
    getattr(dut, sid_sig).value = sid
    await FallingEdge(dut.clk)
    getattr(dut, start_sig).value = 0
    while int(getattr(dut, ready_sig).value) != 1:
        await FallingEdge(dut.clk)


async def send_frame(dut, suf, x, exp_e, exp_q, tag):
    """Drive 6 samples, collect e_b + 6 q, check bit-exactness and latency.
    Sampling/driving at FallingEdge: values are stable mid-cycle; a sample is
    accepted at the next posedge when in_valid && in_ready. Latency contract:
    eb_valid +3, first out_valid +5, out_last +10 cycles after last accept."""
    iv = getattr(dut, "in_valid_" + suf)
    idat = getattr(dut, "in_data_" + suf)
    ir = getattr(dut, "in_ready_" + suf)
    ebv = getattr(dut, "eb_valid_" + suf)
    ebo = getattr(dut, "eb_o_" + suf)
    ov = getattr(dut, "out_valid_" + suf)
    od = getattr(dut, "out_data_" + suf)
    ol = getattr(dut, "out_last_" + suf)
    k, nq, tick = 0, 0, 0
    got_q, got_e = [], -1
    t_last = t_eb = t_first = t_outlast = None
    iv.value = 0
    while nq < 6:
        await FallingEdge(dut.clk)
        tick += 1
        if int(ebv.value):
            got_e = int(ebo.value); t_eb = tick
        if int(ov.value):
            got_q.append(s16(int(od.value)))
            if t_first is None:
                t_first = tick
            if int(ol.value):
                t_outlast = tick
                assert len(got_q) == 6, f"{tag}: out_last early"
            nq += 1
        if k < 6:
            iv.value = 1
            idat.value = x[k] & 0x1FFFFFF
            if int(ir.value):                  # accepted at the upcoming posedge
                k += 1
                if k == 6:
                    t_last = tick
        else:
            iv.value = 0
        assert tick < 200, f"{tag}: timeout"
    iv.value = 0
    assert got_e == exp_e, f"{tag}: e_b {got_e} != {exp_e}"
    assert got_q == exp_q, f"{tag}: q {got_q} != {exp_q} (x={x})"
    assert (t_eb - t_last, t_first - t_last, t_outlast - t_last) == (3, 5, 10), \
        f"{tag}: latency {(t_eb - t_last, t_first - t_last, t_outlast - t_last)} != (3,5,10)"


@cocotb.test()
async def test_prng_seed_warmup_and_variates(dut):
    await reset(dut)
    bnd, tp = load("band0_bfp_boundaries.json"), load("band0_bfp_tpdf_vectors.json")
    assert tp["prng"] == "xorshift32" and tp["shifts"] == [13, 17, 5]
    assert tp["warmup_draws"] == 16 and tp["stream_id"] == 0
    assert tp["slice"] == "upper_16_bits_q16"
    assert tp["reset_cadence"] == "never_reseed_in_operation"
    assert bnd["rounding"] == tp["rounding"] == "half_away_from_zero"

    # seed derivation + 16-draw warm-up for all 8 DL stream ids
    for sid in range(8):
        await prng_init(dut, "init_start_p", "sid_p", "init_done_p", sid)
        ref = RefPrng(sid)
        assert int(dut.state_o_p.value) == ref.state, f"sid {sid} post-warmup state"

    # sid 0: all 96 variates must equal the frozen JSON dither fractions exactly
    await prng_init(dut, "init_start_p", "sid_p", "init_done_p", 0)
    for vi, v in enumerate(tp["vectors"]):
        for kk in range(6):
            dut.pair_stb_p.value = 1
            await FallingEdge(dut.clk)           # posedge sampled pair_stb_p=1 -> tpdf_valid_p=1
            dut.pair_stb_p.value = 0
            assert int(dut.tpdf_valid_p.value) == 1
            got = int(dut.tpdf_q16_p.value)
            got -= (1 << 17) if got & (1 << 16) else 0
            exp = Fraction(v["dither"][kk]) * 65536
            assert exp.denominator == 1 and got == int(exp), \
                f"variate {vi}/{kk}: {got} != {exp}"


@cocotb.test()
async def test_boundary_vectors_zero_dither(dut):
    await reset(dut)
    doc = load("band0_bfp_boundaries.json")
    assert len(doc["vectors"]) == 100
    for vi, v in enumerate(doc["vectors"]):
        await send_frame(dut, "z", v["x"], v["e_b"], v["q"], f"bnd[{vi}]")
        xh = [Fraction(q) * Fraction(2) ** (9 - v["e_b"]) for q in v["q"]]
        assert [str(t) for t in xh] == v["x_hat"], f"bnd[{vi}] x_hat"
    dut._log.info("100/100 boundary vectors bit-exact (e_b, q, x_hat, latency 3/5/10)")


@cocotb.test()
async def test_tpdf_vectors_free_running(dut):
    await reset(dut)
    doc = load("band0_bfp_tpdf_vectors.json")
    assert len(doc["vectors"]) == 16
    await prng_init(dut, "init_start_d", "sid_d", "prng_ready_d", 0)  # init ONCE
    ref = RefPrng(0)
    for vi, v in enumerate(doc["vectors"]):
        dith = [Fraction(ref.tpdf_q16(), 65536) for _ in range(6)]
        assert [str(d) for d in dith] == v["dither"], f"tpdf[{vi}] dither stream"
        await send_frame(dut, "d", v["x"], v["e_b"], v["q"], f"tpdf[{vi}]")
        xh = [Fraction(q) * Fraction(2) ** (9 - v["e_b"]) for q in v["q"]]
        assert [str(t) for t in xh] == v["x_hat"], f"tpdf[{vi}] x_hat"
        assert int(dut.prng_state_d.value) == ref.state, f"tpdf[{vi}] PRNG lockstep"
    dut._log.info("16/16 TPDF vectors bit-exact; PRNG free-ran across all frames (no reseed)")


@cocotb.test()
async def test_random_stress(dut):
    n = int(os.environ.get("STRESS", "500"))
    await reset(dut)
    rng = random.Random(42)
    await prng_init(dut, "init_start_d", "sid_d", "prng_ready_d", 0)
    ref = RefPrng(0)
    for f in range(n):
        x = [rng.randint(-(2**24), 2**24 - 1) for _ in range(6)]
        e, q = ref_encode(x)                                   # zero-dither DUT
        await send_frame(dut, "z", x, e, q, f"stress0[{f}]")
        dith = [Fraction(ref.tpdf_q16(), 65536) for _ in range(6)]
        e, q = ref_encode(x, dith)                             # dithered DUT
        await send_frame(dut, "d", x, e, q, f"stress1[{f}]")
    dut._log.info("%d random frames bit-exact on both DUTs", n)
