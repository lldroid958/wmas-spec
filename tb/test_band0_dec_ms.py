# =============================================================================
# tb/test_band0_dec_ms.py — self-checking cocotb TB (cocotb 1.x / 2.x, Icarus)
# WMAS v6.3-rev1-m2-freeze, C §2/§4/§5.1/§8. Integer/Fraction arithmetic only.
#   T1 reset/idle/bubble + measured cycle latencies (1/1/2)
#   T2 Band 0 decode vs BOTH golden JSONs (100+16), single-shot + streamed,
#      Mid AND Side instances, bit-exact vs the JSON x_hat rationals
#   T3 M/S forward->inverse lossless corner grid incl. +/-2^23
#   T4 direct inverse rounding (half-away) + sat24 + flags (ASSUMPTION A2)
#   T5 seeded random stress: streamed round-trips, random inverse, B0 frames
# =============================================================================
import json, logging, os, random
from fractions import Fraction
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

LOG = logging.getLogger("wmas.tb")
CLK_NS = 10
B0_LAT, INV_LAT, RT_LAT = 1, 1, 2
PCM24_MIN, PCM24_MAX = -(1 << 23), (1 << 23) - 1
PCM16_MIN, PCM16_MAX = -(1 << 15), (1 << 15) - 1
FRAC_BITS = 6                      # Q25.6: raw = x_hat * 64

def wr(dut, name, value, width=None):
    v = int(value)
    if width is not None: v &= (1 << width) - 1
    getattr(dut, name).value = v

def rd_u(dut, name):
    try: return int(getattr(dut, name).value)      # unsigned bit pattern
    except ValueError as exc: raise AssertionError(f"{name} is X/Z: {exc}") from exc

def rd_s(dut, name, width):
    raw = rd_u(dut, name)
    return raw - (1 << width) if raw & (1 << (width - 1)) else raw

def pack_q(qs):
    assert len(qs) == 6
    return sum((int(q) & 0xFFFF) << (16 * n) for n, q in enumerate(qs))

def unpack_x(flat):
    out = []
    for n in range(6):
        raw = (flat >> (31 * n)) & 0x7FFFFFFF
        out.append(raw - (1 << 31) if raw & (1 << 30) else raw)
    return out

def spec_root():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = ([os.environ["WMAS_SPEC_ROOT"]] if os.environ.get("WMAS_SPEC_ROOT") else [])
    cands += [os.path.join(here, "..", "wmas-spec"), os.path.join(here, ".."), here]
    for c in cands:
        if os.path.isfile(os.path.join(c, "reference", "vectors", "band0_bfp_boundaries.json")):
            return os.path.abspath(c)
    raise RuntimeError("wmas-spec checkout not found; set WMAS_SPEC_ROOT")

def load_golden():
    base = os.path.join(spec_root(), "reference", "vectors")
    b = json.load(open(os.path.join(base, "band0_bfp_boundaries.json"), encoding="utf-8"))
    t = json.load(open(os.path.join(base, "band0_bfp_tpdf_vectors.json"), encoding="utf-8"))
    assert b["rounding"] == t["rounding"] == "half_away_from_zero"
    assert t["prng"] == "xorshift32" and t["slice"] == "upper_16_bits_q16"
    assert len(b["vectors"]) == 100 and len(t["vectors"]) == 16   # ECO tripwire
    return b["vectors"] + t["vectors"]

def b0_expect_fx(e, qs):
    """Exact expected Q25.6 raw words, cross-checked against exact Fractions."""
    assert 0 <= e <= 15
    out = []
    for q in qs:
        assert PCM16_MIN <= q <= PCM16_MAX
        fx = q << (15 - e)
        assert Fraction(fx, 1 << FRAC_BITS) == Fraction(q) * Fraction(2) ** (9 - e)
        assert -(1 << 30) <= fx <= (1 << 30) - 1
        out.append(fx)
    return out

def round_half_away(v):
    n, d = v.numerator, v.denominator
    q = (2 * abs(n) + d) // (2 * d)
    return q if n >= 0 else -q

def inv_model(m, s):
    """Independent Fraction model of ASSUMPTION A2 (half-away + sat24)."""
    res = []
    for tot in (m + s, m - s):
        exact = Fraction(tot, 2)
        rounded = round_half_away(exact)
        sat = rounded > PCM24_MAX or rounded < PCM24_MIN
        res.append((max(PCM24_MIN, min(PCM24_MAX, rounded)), int(sat),
                    int(exact.denominator != 1)))
    return res

async def start_and_reset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, units="ns").start())
    for name, w in (("i_b0_valid",1),("i_ms_valid",1),("i_inv_valid",1),("i_e_b_m",4),
                    ("i_e_b_s",4),("i_qm_flat",96),("i_qs_flat",96),("i_l",24),("i_r",24),
                    ("i_m_hat",25),("i_s_hat",25)):
        wr(dut, name, 0, w)
    wr(dut, "rst_n", 0, 1)
    for _ in range(3):
        await RisingEdge(dut.clk); await ReadOnly()
        for v in ("o_b0_valid","o_fwd_valid","o_rt_valid","o_inv_valid"):
            assert rd_u(dut, v) == 0, f"{v} not cleared in reset"
    await FallingEdge(dut.clk); wr(dut, "rst_n", 1, 1)
    await FallingEdge(dut.clk)

def drive_b0(dut, vm, vs=None):
    vs = vm if vs is None else vs
    wr(dut,"i_b0_valid",1); wr(dut,"i_e_b_m",vm["e_b"],4); wr(dut,"i_e_b_s",vs["e_b"],4)
    wr(dut,"i_qm_flat",pack_q(vm["q"]),96); wr(dut,"i_qs_flat",pack_q(vs["q"]),96)

def check_b0(dut, vm, vs, tag):
    for flat_name, vec in (("o_xhat_m_flat",vm),("o_xhat_s_flat",vs)):
        got = unpack_x(rd_u(dut, flat_name))
        exp = b0_expect_fx(vec["e_b"], vec["q"])
        assert got == exp, f"{tag} {flat_name}: got {got} exp {exp}"
        for n, s in enumerate(vec["x_hat"]):          # bit-exact vs golden JSON
            assert Fraction(got[n], 1 << FRAC_BITS) == Fraction(s), \
                f"{tag}[{n}]: {got[n]}/64 != golden {s}"

def drive_idle(dut):
    wr(dut,"i_b0_valid",0); wr(dut,"i_ms_valid",0); wr(dut,"i_inv_valid",0)

async def one_b0(dut, vm, vs, tag):
    await FallingEdge(dut.clk); drive_b0(dut, vm, vs)
    await RisingEdge(dut.clk); await ReadOnly()        # capture edge E1
    assert rd_u(dut,"o_b0_valid") == 1, f"{tag}: valid missing at +1"
    check_b0(dut, vm, vs, tag)
    await FallingEdge(dut.clk); wr(dut,"i_b0_valid",0)
    await RisingEdge(dut.clk); await ReadOnly()
    assert rd_u(dut,"o_b0_valid") == 0, f"{tag}: valid bubble missing"

async def one_rt(dut, l, r, tag):
    await FallingEdge(dut.clk)
    wr(dut,"i_ms_valid",1); wr(dut,"i_l",l,24); wr(dut,"i_r",r,24)
    await RisingEdge(dut.clk); await ReadOnly()        # E1: forward
    assert rd_u(dut,"o_fwd_valid") == 1, f"{tag}: fwd valid"
    assert rd_s(dut,"o_m",25) == l + r and rd_s(dut,"o_s",25) == l - r, f"{tag}: M/S"
    assert rd_u(dut,"o_rt_valid") == 0, f"{tag}: rt valid early"
    await RisingEdge(dut.clk); await ReadOnly()        # E2: inverse
    assert rd_u(dut,"o_rt_valid") == 1, f"{tag}: rt valid at +2"
    assert rd_s(dut,"o_l_hat",24) == l and rd_s(dut,"o_r_hat",24) == r, f"{tag}: L/R"
    for f in ("o_rt_l_sat","o_rt_r_sat","o_rt_l_half","o_rt_r_half"):
        assert rd_u(dut,f) == 0, f"{tag}: lossy flag {f} on lossless pair"
    await FallingEdge(dut.clk); wr(dut,"i_ms_valid",0)

async def one_inv(dut, m, s, tag):
    (el,els,elh),(er,ers,erh) = inv_model(m, s)
    await FallingEdge(dut.clk)
    wr(dut,"i_inv_valid",1); wr(dut,"i_m_hat",m,25); wr(dut,"i_s_hat",s,25)
    await RisingEdge(dut.clk); await ReadOnly()
    assert rd_u(dut,"o_inv_valid") == 1, f"{tag}: inv valid"
    assert rd_s(dut,"o_l_hat_d",24) == el, f"{tag}: L != {el} (m={m},s={s})"
    assert rd_s(dut,"o_r_hat_d",24) == er, f"{tag}: R != {er} (m={m},s={s})"
    assert rd_u(dut,"o_inv_l_sat") == els and rd_u(dut,"o_inv_r_sat") == ers, f"{tag}: sat flags"
    assert rd_u(dut,"o_inv_l_half") == elh and rd_u(dut,"o_inv_r_half") == erh, f"{tag}: half flags"
    await FallingEdge(dut.clk); wr(dut,"i_inv_valid",0)

@cocotb.test()
async def test_t1_reset_latency(dut):
    """Reset clears valids; measured latencies are exactly 1/1/2 clocks."""
    await start_and_reset(dut)
    for _ in range(4):
        await RisingEdge(dut.clk); await ReadOnly()
        for v in ("o_b0_valid","o_fwd_valid","o_rt_valid","o_inv_valid"):
            assert rd_u(dut,v) == 0
    vec = {"e_b":9,"q":[1,-2,3,-4,5,-6],"x_hat":["1","-2","3","-4","5","-6"]}
    await FallingEdge(dut.clk); drive_b0(dut, vec)
    lat = None
    for k in range(1,5):
        await RisingEdge(dut.clk); await ReadOnly()
        if rd_u(dut,"o_b0_valid"): lat = k; break
    assert lat == B0_LAT, f"B0 latency {lat} != {B0_LAT}"
    check_b0(dut, vec, vec, "T1")
    await FallingEdge(dut.clk); drive_idle(dut)
    await FallingEdge(dut.clk)
    wr(dut,"i_ms_valid",1); wr(dut,"i_l",1234567,24); wr(dut,"i_r",-7654321,24)
    lat = None
    for k in range(1,6):
        await RisingEdge(dut.clk); await ReadOnly()
        if rd_u(dut,"o_rt_valid"): lat = k; break
    assert lat == RT_LAT, f"RT latency {lat} != {RT_LAT}"
    assert rd_s(dut,"o_l_hat",24) == 1234567 and rd_s(dut,"o_r_hat",24) == -7654321
    await FallingEdge(dut.clk); drive_idle(dut)
    LOG.info("T1 PASS: latencies B0=%d inverse=%d round-trip=%d clocks", B0_LAT, INV_LAT, RT_LAT)

@cocotb.test()
async def test_t2_band0_golden_vectors(dut):
    """All 116 golden vectors bit-exact: single-shot, then 1 frame/cycle stream."""
    await start_and_reset(dut)
    vectors = load_golden(); n = len(vectors)
    for i, v in enumerate(vectors):                    # Mid=v[i], Side=v[i+1]
        await one_b0(dut, v, vectors[(i+1) % n], f"T2 single #{i}")
    for i in range(n + B0_LAT + 2):                    # back-to-back streaming
        await FallingEdge(dut.clk)
        if i < n: drive_b0(dut, vectors[i], vectors[(i+1) % n])
        else: wr(dut,"i_b0_valid",0)
        await RisingEdge(dut.clk); await ReadOnly()
        j = i - (B0_LAT - 1)
        if 0 <= j < n:
            assert rd_u(dut,"o_b0_valid") == 1, f"T2 stream #{j} valid"
            check_b0(dut, vectors[j], vectors[(j+1) % n], f"T2 stream #{j}")
        else:
            assert rd_u(dut,"o_b0_valid") == 0, "T2 stream spurious valid"
    LOG.info("T2 PASS: %d golden vectors single-shot + streamed (Mid+Side)", n)

@cocotb.test()
async def test_t3_ms_roundtrip_corners(dut):
    """Lossless forward->inverse over the 24-bit corner grid incl. +/-2^23."""
    await start_and_reset(dut)
    corners = [PCM24_MIN, PCM24_MIN+1, -(1<<22), -1, 0, 1, (1<<22), PCM24_MAX-1, PCM24_MAX]
    pairs = [(l,r) for l in corners for r in corners]
    pairs += [(PCM24_MIN,PCM24_MAX),(PCM24_MAX,PCM24_MIN),(PCM24_MIN,PCM24_MIN),(PCM24_MAX,PCM24_MAX)]
    for k,(l,r) in enumerate(pairs):
        await one_rt(dut, l, r, f"T3 #{k} L={l} R={r}")
    LOG.info("T3 PASS: %d corner round-trips incl. +/-2^23 extremes", len(pairs))

@cocotb.test()
async def test_t4_inverse_round_sat(dut):
    """Directed rounding/saturation per ASSUMPTION A2 vs Fraction model."""
    await start_and_reset(dut)
    M_MAX, M_MIN = (1<<24)-1, -(1<<24)
    cases = [(1,0),(-1,0),(3,0),(-3,0),(0,1),(0,-1),(1,1),(-1,-1),(5,2),(-5,2),(5,-2),(-5,-2),
             (M_MAX,M_MAX),(M_MIN,M_MIN),(M_MAX,M_MIN),(M_MIN,M_MAX),(M_MAX,0),(0,M_MAX),
             (M_MIN,0),(0,M_MIN),(M_MAX,M_MAX-1),(M_MIN,M_MIN+1),((1<<23),(1<<23)),
             (-(1<<23),-(1<<23)),((1<<23)-1,(1<<23)-1),(-(1<<23),(1<<23)-1)]
    for k,(m,s) in enumerate(cases):
        await one_inv(dut, m, s, f"T4 #{k}")
    LOG.info("T4 PASS: %d directed rounding/saturation cases + flags", len(cases))

@cocotb.test()
async def test_t5_random_stress(dut):
    """Seeded stress: streamed M/S round-trips, random inverse, random B0."""
    await start_and_reset(dut)
    rng = random.Random(0xC0FFEE); n = 2048
    frames = [(rng.randint(PCM24_MIN,PCM24_MAX), rng.randint(PCM24_MIN,PCM24_MAX)) for _ in range(n)]
    for i in range(n + RT_LAT + 2):                    # streamed, 1 pair/cycle
        await FallingEdge(dut.clk)
        if i < n:
            wr(dut,"i_ms_valid",1); wr(dut,"i_l",frames[i][0],24); wr(dut,"i_r",frames[i][1],24)
        else: wr(dut,"i_ms_valid",0)
        await RisingEdge(dut.clk); await ReadOnly()
        if i < n:                                      # forward tap: latency 1
            assert rd_u(dut,"o_fwd_valid") == 1
            l,r = frames[i]
            assert rd_s(dut,"o_m",25) == l+r and rd_s(dut,"o_s",25) == l-r, f"T5 fwd #{i}"
        else: assert rd_u(dut,"o_fwd_valid") == 0
        j = i - (RT_LAT - 1)                           # inverse tap: latency 2
        if 0 <= j < n:
            assert rd_u(dut,"o_rt_valid") == 1, f"T5 rt valid #{j}"
            l,r = frames[j]
            assert rd_s(dut,"o_l_hat",24) == l and rd_s(dut,"o_r_hat",24) == r, f"T5 rt #{j}"
            for f in ("o_rt_l_sat","o_rt_r_sat","o_rt_l_half","o_rt_r_half"):
                assert rd_u(dut,f) == 0, f"T5 flag {f} #{j}"
        else: assert rd_u(dut,"o_rt_valid") == 0, "T5 spurious rt valid"
    for k in range(n):                                 # random 25-bit inverse
        await one_inv(dut, rng.randint(-(1<<24),(1<<24)-1),
                           rng.randint(-(1<<24),(1<<24)-1), f"T5 inv #{k}")
    grid = [(e,q) for e in range(16)                   # exhaustive e x extreme q
            for q in (PCM16_MIN,PCM16_MIN+1,-1,0,1,PCM16_MAX-1,PCM16_MAX)]
    for k,(e,q) in enumerate(grid):
        qs = [q, -q if q != PCM16_MIN else PCM16_MAX, 0, 1, -1, q]
        vec = {"e_b":e,"q":qs,"x_hat":[str(Fraction(v)*Fraction(2)**(9-e)) for v in qs]}
        await one_b0(dut, vec, vec, f"T5 grid #{k}")
    for k in range(n):                                 # random B0 frames
        e = rng.randint(0,15); qs = [rng.randint(PCM16_MIN,PCM16_MAX) for _ in range(6)]
        vec = {"e_b":e,"q":qs,"x_hat":[str(Fraction(v)*Fraction(2)**(9-e)) for v in qs]}
        await one_b0(dut, vec, vec, f"T5 b0 #{k}")
    LOG.info("T5 PASS: %d streamed RT + %d random inverse + %d grid + %d random B0",
             n, n, len(grid), n)
