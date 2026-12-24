"""M2-PHY-UL self-checking TB: unified ul_ctrl_sync_top (ul_sync_est +
ul_ta_ctrl + ul_pc_fsm) against reference/wmas_ref/phy_ctrl_ta.py.

cocotb 1.x/2.x compatible: getattr(dut, ...), int(sig.value), positional
Timer/Clock units, cocotb.start_soon (no fork, no .integer, no units=).

T1 reset & idle : ta_samples=0, tx_erp_dbm_q8=+11.0 dBm (2816 Q8),
                  tpc_cmd=00, ta_adj_dir=00, no spurious out_valid.
T2 Symbol-9->TA : synthetic delayed comb-6 ZC-90 bursts, mic_sel 0..5.
                  Cycle-accurate done->valid coupling (ta_out_valid pulses
                  exactly 1 clk after done, exactly once per burst), W1
                  Q10.6->whole-sample rounding, tracking policy from the
                  frozen phy_ctrl_ta constants, absolute-map tie-in via
                  timing_advance_samples, W3 override-mux policy sweep.
T3 D4 PC sweep  : deadband -56.0/-55.0/-54.0 dBm (+-1 LSB Q8 probes),
                  step up/down, +11.0/-19.0 dBm rails (pre-clamp cmd),
                  reset_erp, 1 dB/frame slew, randomized fuzz; every frame
                  bit-exact vs ul_power_control_step (model fed rx_q8/256.0).

Reference-model interface conventions (mirrored from the RTL ASSUMPTIONs):
  * Q8 dBm: the model is fed rx_q8 / 256.0 (exact binary fraction), so the
    float model and the integer RTL see the identical measurement value.
  * tpc_cmd / ta_adj_dir: 2-bit two's-complement of the PRE-clamp decision
    (P1/P2, T3): 01=+1, 00=hold, 11=-1; 10 never emitted.
  * ASSUMPTION W1 mirror: timing_err_samples = sat8(round_half_away(tau/64)),
    identical to ul_sync_est.rha_sh(tau,6) + phy_ctrl_ta._round_half_away.
  * ASSUMPTION T1/T2/T3 mirror (ul_ta_ctrl.sv): |err| <= 1 holds (inclusive),
    else +-1 sample step, clamp [0,7], pre-clamp direction.
"""
import os
import sys
import math
import cmath
import random
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "reference"))
sys.path.insert(0, str(HERE))

from wmas_ref import phy_ctrl_ta as pc   # noqa: E402  frozen reference
from wmas_ref import zc_sync as zs       # noqa: E402  frozen reference
import gen_sync_coeffs as gen            # noqa: E402  ROM helper (A13)

gen.write_all(os.getcwd())  # ul_phasor.mem / ul_pilot.mem for $readmemh (A13)

CLK_NS = 10
CPS = 10          # clks/sample, must match ul_ctrl_sync_top CPS parameter
Q = 256           # Q8 scale: value = dBm * 256
FUZZ_FRAMES = int(os.environ.get("WMAS_TB_FUZZ_FRAMES", "200"))


def sig(dut, name):
    return getattr(dut, name)


def rd(dut, name):
    return int(sig(dut, name).value)


def rd_s(dut, name, w):
    v = rd(dut, name)
    return v - (1 << w) if (v >> (w - 1)) & 1 else v


def wr(dut, name, val, w):
    sig(dut, name).value = int(val) & ((1 << w) - 1)


def rha(x):
    return int(math.floor(x + 0.5)) if x >= 0 else int(math.ceil(x - 0.5))


def rha_shift(v, s):
    """ASSUMPTION W1 mirror: round-half-away-from-zero arithmetic shift,
    identical to ul_sync_est.rha_sh and the ul_ctrl_sync_top tau rounding."""
    h = 1 << (s - 1)
    return (v + h) >> s if v >= 0 else -((-v + h) >> s)


def q11(x):
    return max(-2048, min(2047, rha(x * 2048)))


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
    """ASSUMPTION T1/T2/T3 mirror (ul_ta_ctrl.sv): the policy constants are
    the frozen phy_ctrl_ta values; the per-frame tracking law is the
    documented D4-style deadband + +-1 step + clamp, pre-clamp direction."""
    db = pc.TA_TRACKING_ERROR_SAMPLES
    if err > db:
        d = pc.TA_RESOLUTION_SAMPLES
    elif err < -db:
        d = -pc.TA_RESOLUTION_SAMPLES
    else:
        d = 0
    return max(0, min(pc.TA_MAX_SAMPLES, ta + d)), d & 0b11


# ---------------- synthetic Symbol-9 comb-6 stimulus ----------------
def tone_bins(m):
    js = list(range(-15, 0)) + list(range(1, 16)) if m == 0 else list(range(-15, 15))
    return [6 * j + m for j in js]


_SYM_CACHE = {}


def ul_symbol():
    """All-6-mic comb-6 ZC-90 Symbol-9 (256-IFFT + 20-CP), disjoint bins."""
    if "sym" not in _SYM_CACHE:
        grid = [0j] * 256
        P = zs.zc90_sequence(7)
        for m in range(6):
            for k, b in enumerate(tone_bins(m)):
                grid[b % 256] = P[k]
        td = [sum(grid[k] * cmath.exp(2j * math.pi * k * n / 256)
                  for k in range(256)) / 256 for n in range(256)]
        _SYM_CACHE["sym"] = td[-20:] + td
    return _SYM_CACHE["sym"]


_RX_CACHE = {}


def ul_rx_codes(dly, snr_db=30.0, amp=0.25):
    """Delayed (dly>0) / advanced (dly<0) single-tap burst, q11 codes."""
    key = (dly, snr_db, amp)
    if key in _RX_CACHE:
        return _RX_CACHE[key]
    sym = ul_symbol()
    g = amp / max(abs(x) for x in sym)
    s = [x * g for x in sym]
    if dly >= 0:
        y = ([0j] * dly + s)[:len(s)]
    else:
        y = s[-dly:] + [0j] * (-dly)
    ps = sum(abs(x) ** 2 for x in y[20:276]) / 256
    sigma = math.sqrt(ps / 2 / 10 ** (snr_db / 10))
    rng = random.Random(97 + dly)
    y = [v + complex(rng.gauss(0, sigma), rng.gauss(0, sigma)) for v in y]
    codes = [(q11(v.real), q11(v.imag)) for v in y]
    _RX_CACHE[key] = codes
    return codes


# ---------------- reset / idle helpers ----------------
async def init(dut):
    for n, w in (("sample_en", 1), ("sym_start", 1), ("s_i", 12), ("s_q", 12),
                 ("mic_sel", 3), ("tone_idx", 5), ("ta_err_ovr_en", 1),
                 ("ta_ovr_valid", 1), ("ta_err_ovr", 8), ("pc_valid", 1),
                 ("reset_erp", 1), ("rx_power_dbm_q8", 16)):
        wr(dut, n, 0, w)
    wr(dut, "rst_n", 0, 1)
    cocotb.start_soon(Clock(sig(dut, "clk"), CLK_NS, "ns").start())
    for _ in range(4):
        await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1, 1)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()


async def idle(dut, n=4):
    """All strobes low: out_valid stays 0 and all state outputs hold."""
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "pc_valid", 0, 1)
    wr(dut, "reset_erp", 0, 1)
    wr(dut, "ta_err_ovr_en", 0, 1)
    wr(dut, "ta_ovr_valid", 0, 1)
    wr(dut, "sample_en", 0, 1)
    wr(dut, "sym_start", 0, 1)
    prev = None
    for _ in range(n):
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        assert rd(dut, "pc_out_valid") == 0
        assert rd(dut, "ta_out_valid") == 0
        assert rd(dut, "done") == 0
        cur = (rd_s(dut, "tx_erp_dbm_q8", 16), rd(dut, "tpc_cmd"),
               rd(dut, "ta_samples"), rd(dut, "ta_adj_dir"))
        if prev is not None:
            assert cur == prev, "state changed while idle"
        prev = cur


# ---------------- T1 ----------------
@cocotb.test()
async def t1_reset_idle(dut):
    """T1: reset values (+11.0 dBm = 2816 Q8) and idle hold."""
    await init(dut)
    assert pc.UL_PC_MAX_ERP_DBM == 11.0 and pc.UL_PC_MIN_ERP_DBM == -19.0
    assert pc.UL_PC_TARGET_DBM == -55.0 and pc.UL_PC_DEADBAND_DB == 1.0
    assert pc.TA_MAX_SAMPLES == 7 and pc.TA_TRACKING_ERROR_SAMPLES == 1
    assert rd(dut, "ta_samples") == 0
    assert rd_s(dut, "tx_erp_dbm_q8", 16) == 2816 == int(pc.UL_PC_MAX_ERP_DBM * Q)
    assert rd(dut, "tpc_cmd") == 0b00
    assert rd(dut, "ta_adj_dir") == 0b00
    assert rd(dut, "ta_out_valid") == 0 and rd(dut, "pc_out_valid") == 0
    assert rd(dut, "busy") == 0 and rd(dut, "done") == 0 and rd(dut, "est_valid") == 0
    assert rd_s(dut, "tau_q106", 16) == 0 and rd(dut, "est_ta_samples") == 0
    assert rd_s(dut, "timing_err_samples", 8) == 0
    await idle(dut, 6)


# ---------------- T2 ----------------
async def ul_burst(dut, codes, m):
    """Stream one Symbol-9 at CPS clks/sample with a cycle-accurate
    done->TA monitor. Returns (tau_q106, est_ta_samples, (ta, dir))."""
    clk = sig(dut, "clk")
    st = {"prev_done": 0, "done_n": 0, "upd_n": 0, "tau": None,
          "est_ta": None, "upd": None, "ta_hold": None, "dir_hold": None}

    def mon():
        dv = rd(dut, "done")
        tv = rd(dut, "ta_out_valid")
        assert rd(dut, "pc_out_valid") == 0, "PC strobed during T2 burst"
        assert tv == st["prev_done"], \
            "ta_out_valid must pulse exactly 1 clk after done (W2)"
        if dv:
            st["done_n"] += 1
            st["tau"] = rd_s(dut, "tau_q106", 16)
            st["est_ta"] = rd(dut, "est_ta_samples")
        if tv:
            st["upd_n"] += 1
            st["upd"] = (rd(dut, "ta_samples"), rd(dut, "ta_adj_dir"))
            st["ta_hold"], st["dir_hold"] = st["upd"]
        else:
            if st["ta_hold"] is None:
                st["ta_hold"] = rd(dut, "ta_samples")
                st["dir_hold"] = rd(dut, "ta_adj_dir")
            assert rd(dut, "ta_samples") == st["ta_hold"], "TA changed without strobe"
            assert rd(dut, "ta_adj_dir") == st["dir_hold"], "dir changed without strobe"
        st["prev_done"] = dv

    await FallingEdge(clk)
    wr(dut, "mic_sel", m, 3)
    wr(dut, "sample_en", 0, 1)
    wr(dut, "sym_start", 0, 1)
    for _ in range(CPS):
        await FallingEdge(clk)
        await RisingEdge(clk)
        await ReadOnly()
        mon()
    for idx, (a, b) in enumerate(codes):
        for c in range(CPS):
            await FallingEdge(clk)
            if c == 0:
                wr(dut, "s_i", a, 12)
                wr(dut, "s_q", b, 12)
                wr(dut, "sample_en", 1, 1)
                wr(dut, "sym_start", 1 if idx == 0 else 0, 1)
            else:
                wr(dut, "sample_en", 0, 1)
                wr(dut, "sym_start", 0, 1)
            await RisingEdge(clk)
            await ReadOnly()
            mon()
    await FallingEdge(clk)
    wr(dut, "sample_en", 0, 1)
    wr(dut, "sym_start", 0, 1)
    await RisingEdge(clk)
    await ReadOnly()
    assert rd(dut, "busy") == 1 and rd(dut, "est_valid") == 0
    for _ in range(400):
        await FallingEdge(clk)
        await RisingEdge(clk)
        await ReadOnly()
        mon()
        if st["upd"] is not None:
            break
    assert st["done_n"] == 1, "expected exactly one done pulse per burst"
    assert st["upd_n"] == 1 and st["upd"] is not None, "done did not strobe TA"
    await FallingEdge(clk)
    await RisingEdge(clk)
    await ReadOnly()
    mon()
    assert st["upd_n"] == 1 and rd(dut, "ta_out_valid") == 0
    assert rd(dut, "est_valid") == 1 and rd(dut, "busy") == 0
    return st["tau"], st["est_ta"], st["upd"]


@cocotb.test()
async def t2_symbol9_to_ta(dut):
    """T2: delayed comb-6 bursts (mic 0..5) -> done -> TA, vs phy_ctrl_ta."""
    await init(dut)
    # absolute-map tie-in: integer sample delays are exactly the golden map
    for dly in range(8):
        dist = dly * pc.SPEED_OF_LIGHT_M_PER_S / (2.0 * pc.F_S_HZ)
        assert pc.timing_advance_samples(dist) == dly
    assert abs(pc.TA_MAX_RANGE_M -
               7 * pc.SPEED_OF_LIGHT_M_PER_S / (2.0 * pc.F_S_HZ)) < 0.05
    erp0 = rd_s(dut, "tx_erp_dbm_q8", 16)
    ta = 0
    # (mic_sel, delay samples, frames): hold, deadband edge, +2 ramp, ramp to
    # the 7 clamp, pinned-high, then an advanced burst for the negative path.
    plan = [(0, 0, 2), (1, 1, 2), (2, 2, 3), (3, 3, 6),
            (4, 7, 2), (5, 5, 2), (0, -3, 2)]
    for m, dly, frames in plan:
        codes = ul_rx_codes(dly)
        for f in range(frames):
            tau, est_ta, upd = await ul_burst(dut, codes, m)
            assert abs(tau - 64 * dly) <= 16, \
                f"m={m} dly={dly}: tau {tau / 64:.3f} samples vs {dly}"
            err = rha_shift(tau, 6)
            assert err == dly, f"m={m} dly={dly}: rounded err {err}"
            err8 = max(-128, min(127, err))
            assert rd_s(dut, "timing_err_samples", 8) == err8  # W1 rounding
            assert est_ta == max(0, min(pc.TA_MAX_SAMPLES, err))
            exp = ta_ref(ta, err8)
            assert upd == exp, f"m={m} dly={dly} f={f}: TA {upd} != ref {exp}"
            ta = upd[0]
        cocotb.log.info("T2 mic=%d dly=%+d x%d -> ta=%d dir=%s OK",
                        m, dly, frames, ta, format(upd[1], "02b"))
    assert ta == 5  # pinned at 7, then two -3 steps down
    # H readout passthrough smoke (X would raise under COCOTB_RESOLVE_X)
    await FallingEdge(sig(dut, "clk"))
    for k in range(30):
        wr(dut, "tone_idx", k, 5)
        await Timer(1, "ns")
        rd_s(dut, "h_i", 24)
        rd_s(dut, "h_q", 24)
    # PC untouched throughout T2 (pc_valid never raised)
    assert rd_s(dut, "tx_erp_dbm_q8", 16) == erp0 == 2816
    assert rd(dut, "tpc_cmd") == 0
    # ---- W3 override mux: directed policy / clamp / deadband sweep ----
    last_err8 = rd_s(dut, "timing_err_samples", 8)

    async def ovr(err):
        nonlocal ta
        await FallingEdge(sig(dut, "clk"))
        wr(dut, "ta_err_ovr_en", 1, 1)
        wr(dut, "ta_ovr_valid", 1, 1)
        wr(dut, "ta_err_ovr", err, 8)
        await RisingEdge(sig(dut, "clk"))
        await ReadOnly()
        assert rd(dut, "ta_out_valid") == 1
        assert rd(dut, "pc_out_valid") == 0 and rd(dut, "done") == 0
        got = (rd(dut, "ta_samples"), rd(dut, "ta_adj_dir"))
        exp = ta_ref(ta, err)
        assert got == exp, f"ovr err={err}: {got} != {exp}"
        assert rd_s(dut, "timing_err_samples", 8) == last_err8  # pre-mux obs
        ta = got[0]

    for _ in range(9):
        await ovr(-3)          # 5 -> 0 then pinned, dir 11 (pre-clamp)
    assert ta == 0
    for _ in range(2):
        await ovr(-128)        # extreme negative, pinned at 0
    for err in (-1, 0, 1):
        await ovr(err)         # inclusive +-1 deadband hold
    assert ta == 0
    await ovr(2)
    assert ta == 1
    await ovr(-2)
    assert ta == 0
    for _ in range(8):
        await ovr(127)         # ramp to 7, pinned, dir 01 (pre-clamp)
    assert ta == pc.TA_MAX_SAMPLES
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "ta_err_ovr_en", 0, 1)
    wr(dut, "ta_ovr_valid", 0, 1)
    await idle(dut)


# ---------------- T3 ----------------
async def pc_frame(dut, rx_q8, reset_erp=0):
    """One D4 update. Drive at FallingEdge, sample at RisingEdge+ReadOnly.
    Consecutive calls keep pc_valid high: 1 update/clk."""
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "pc_valid", 1, 1)
    wr(dut, "reset_erp", reset_erp, 1)
    wr(dut, "rx_power_dbm_q8", rx_q8, 16)
    await RisingEdge(sig(dut, "clk"))
    await ReadOnly()
    assert rd(dut, "pc_out_valid") == 1
    assert rd(dut, "ta_out_valid") == 0, "TA strobed without done/override"
    assert rd(dut, "ta_samples") == 0 and rd(dut, "ta_adj_dir") == 0
    assert rd(dut, "busy") == 0 and rd(dut, "done") == 0
    return rd_s(dut, "tx_erp_dbm_q8", 16), rd(dut, "tpc_cmd")


def pc_check(got, erp, rx_q8, label, reset_erp=0):
    erp_q8, cmd = got
    if reset_erp:
        exp_erp, exp_cmd = pc.UL_PC_MAX_ERP_DBM, 0b00
    else:
        exp_erp, exp_cmd = pc_ref(erp, rx_q8 / Q)
    assert erp_q8 == int(round(exp_erp * Q)), \
        f"{label}: ERP {erp_q8 / Q} dBm != ref {exp_erp} dBm (rx={rx_q8 / Q})"
    assert cmd == exp_cmd, f"{label}: tpc_cmd {cmd:02b} != ref {exp_cmd:02b}"
    assert pc.UL_PC_MIN_ERP_DBM <= erp_q8 / Q <= pc.UL_PC_MAX_ERP_DBM
    if not reset_erp:
        assert abs(erp_q8 / Q - erp) <= pc.UL_PC_STEP_DB * pc.UL_PC_MAX_STEPS_PER_CMD
    return exp_erp


@cocotb.test()
async def t3_pc_d4_sweep(dut):
    """T3: D4 deadband/rails/reset/slew/fuzz, bit-exact every frame."""
    assert FUZZ_FRAMES >= 50, "set WMAS_TB_FUZZ_FRAMES >= 50"
    await init(dut)
    erp = pc.UL_PC_MAX_ERP_DBM
    # seed ERP to -4 dBm (mid-range, no clamp interference)
    for i in range(15):
        rx = int(-20 * Q)
        erp = pc_check(await pc_frame(dut, rx), erp, rx, f"T3 seed[{i}]")
    assert erp == -4.0
    # deadband boundaries: inclusive hold at exactly +-1.0 dB error
    for i, (rx_dbm, want) in enumerate(
            [(-56.1, +1), (-56.0, 0), (-55.0, 0), (-54.0, 0), (-53.9, -1)]):
        rx_q8 = int(round(rx_dbm * Q))
        err = pc.UL_PC_TARGET_DBM - rx_q8 / Q
        side = 1 if err > pc.UL_PC_DEADBAND_DB else (
            -1 if err < -pc.UL_PC_DEADBAND_DB else 0)
        assert side == want, f"Q8 quantization changed {rx_dbm} dBm intent"
        before = erp
        erp = pc_check(await pc_frame(dut, rx_q8), erp, rx_q8, f"T3 db[{i}]")
        assert erp - before == want * pc.UL_PC_STEP_DB
    # +-1 LSB Q8 probes around the inclusive hold boundaries
    for rx_q8, want_cmd in [(-56 * Q - 1, 0b01), (-56 * Q, 0b00),
                            (-54 * Q, 0b00), (-54 * Q + 1, 0b11)]:
        got = await pc_frame(dut, rx_q8)
        erp = pc_check(got, erp, rx_q8, f"T3 lsb {rx_q8}")
        assert got[1] == want_cmd
    # +11.0 dBm rail: pre-clamp cmd stays 01 while ERP pinned (P2).
    # From the post-sweep ERP it first ramps n_to_rail frames, then pins.
    rx_up = int(-70 * Q)
    n_to_rail = int(round((pc.UL_PC_MAX_ERP_DBM - erp) / pc.UL_PC_STEP_DB))
    for i in range(40):
        got = await pc_frame(dut, rx_up)
        erp = pc_check(got, erp, rx_up, f"T3 up[{i}]")
        assert got[1] == 0b01
        if i >= n_to_rail:
            assert erp == pc.UL_PC_MAX_ERP_DBM
    # -19.0 dBm rail
    rx_dn = int(-20 * Q)
    for i in range(60):
        got = await pc_frame(dut, rx_dn)
        erp = pc_check(got, erp, rx_dn, f"T3 dn[{i}]")
        assert got[1] == 0b11
        if i >= 30:
            assert erp == pc.UL_PC_MIN_ERP_DBM
    # 1 dB/frame back-to-back slew -19 -> +11 (1 update/clk)
    rx_up2 = int(-100 * Q)
    n = int(pc.UL_PC_RANGE_DB / pc.UL_PC_STEP_DB)   # 30
    prev = erp
    deltas = []
    for i in range(n):
        got = await pc_frame(dut, rx_up2)
        erp = pc_check(got, erp, rx_up2, f"T3 slew[{i}]")
        deltas.append(erp - prev)
        prev = erp
    assert erp == pc.UL_PC_MAX_ERP_DBM
    assert all(d == pc.UL_PC_STEP_DB for d in deltas), "1 dB/frame violated"
    frame_rate = pc.F_S_HZ / pc.SUPERFRAME_SAMPLES   # 2000 frames/s
    slew = sum(deltas) / (n / frame_rate)
    assert frame_rate == 2000.0 and slew >= pc.UL_PC_SLEW_DB_PER_S
    cocotb.log.info("T3 slew: %d dB in %.1f ms -> %.0f dB/s >= %.0f dB/s",
                    int(sum(deltas)), 1e3 * n / frame_rate, slew,
                    pc.UL_PC_SLEW_DB_PER_S)
    # reset_erp reseed mid-ramp (P3)
    erp = pc_check(await pc_frame(dut, rx_dn), erp, rx_dn, "T3 pre-reset")
    assert erp == 10.0
    got = await pc_frame(dut, rx_up, reset_erp=1)
    erp = pc_check(got, erp, rx_up, "T3 reset", reset_erp=1)
    assert erp == pc.UL_PC_MAX_ERP_DBM and got[1] == 0b00
    await idle(dut)
    # randomized fuzz, bit-exact every frame (scheduled resets guarantee P3)
    rng = random.Random(0xC7157)
    spikes = [-56 * Q, -54 * Q, -56 * Q - 1, -54 * Q + 1, -55 * Q,
              -100 * Q, -20 * Q]
    n_cmd = {0: 0, 1: 0, 3: 0}
    n_reset = 0
    for i in range(FUZZ_FRAMES):
        rx_q8 = rng.choice(spikes) if rng.random() < 0.25 else \
            rng.randint(-110 * Q, -20 * Q)
        reset = 1 if (i in (7, FUZZ_FRAMES // 2) or rng.random() < 0.02) else 0
        got = await pc_frame(dut, rx_q8, reset)
        erp = pc_check(got, erp, rx_q8, f"T3 fuzz[{i}]", reset)
        n_cmd[got[1]] += 1
        n_reset += reset
    assert n_reset >= 2, "reset_erp not exercised"
    assert all(v > 0 for v in n_cmd.values()), f"cmd coverage gap: {n_cmd}"
    cocotb.log.info("T3 fuzz: %d frames up/hold/down=%d/%d/%d resets=%d",
                    FUZZ_FRAMES, n_cmd[1], n_cmd[0], n_cmd[3], n_reset)
    await idle(dut)
