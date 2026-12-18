"""M2 self-checking TB: imports the frozen reference models directly and asserts
cycle-by-cycle / bit-exact equality against the RTL (E §3, M2-COEX-1 / M2-PHY-2 /
M2-CTRL-1). cocotb 1.x/2.x compatible: getattr(dut, ...), int(sig.value),
positional Timer/Clock units, cocotb.start_soon (no fork, no .integer, no units=).

Coverage:
  * 6 full 4800-sample superframes (default; WMAS_TB_FRAMES overrides), every cycle
    checked against phy_ctrl_ta.tdd_phase_code and coex_gating.mesh_tx_enable for
    all 3 devices x 2 modes, plus the dev_sel/ext_rx mux (all 6 combos).
  * 1 full superframe with sample_en stalls; align/frame-counter-load hooks.
  * Exhaustive 100-frame alloc sweep (n=0..799 both DL modes, u=0..499 UL):
    pair/mic lists AND cluster/slot owner ports vs phy_alloc.py, bijection per
    symbol, 10-symbol 10-pair rotation, frame-aligned 8-pair completeness and
    PREREQ-1 8-frame cross-frame rotation, pilot/control/cluster bin partitions.
    (WMAS_TB_OWNER_STRIDE>1 subsamples only the owner-port sweep for quick runs.)
  * CRC-16-CCITT-FALSE check value, directed+random payloads vs ctrl_plane.py,
    single-bit-error detection over all 58 covered bits, tail exclusion.
"""
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "reference"))
sys.path.insert(0, str(ROOT))

from wmas_ref import coex_gating as cg      # noqa: E402
from wmas_ref import phy_alloc as pa        # noqa: E402
from wmas_ref import phy_ctrl_ta as pc      # noqa: E402
from wmas_ref import ctrl_plane as cp       # noqa: E402

SF = cg.SUPERFRAME_SAMPLES  # 4800


def sig(dut, name):
    return getattr(dut, name)


def rd(dut, name):
    return int(sig(dut, name).value)


def wr(dut, name, val):
    sig(dut, name).value = int(val)


def unpack_bins(val, n, width=9):
    out = []
    for i in range(n):
        v = (val >> (width * i)) & ((1 << width) - 1)
        if v >= (1 << (width - 1)):
            v -= 1 << width
        out.append(v)
    return out


def timing_mirror(i):
    """Documented RTL conventions (ASSUMPTION A2/A3/A4 in tdd_timing_gen.sv)."""
    if i <= 275:
        return dict(sym=0, off=i, s=0, t=0, dls=1, dld=0, g1=0, uls=0, uld=0, g2=0)
    if i <= 2483:
        s = (i - 276) // 276
        return dict(sym=1 + s, off=(i - 276) % 276, s=s, t=0, dls=0, dld=1,
                    g1=0, uls=0, uld=0, g2=0)
    if i <= 2813:
        return dict(sym=8, off=i - 2484, s=0, t=0, dls=0, dld=0, g1=1, uls=0, uld=0, g2=0)
    if i <= 3089:
        return dict(sym=9, off=i - 2814, s=0, t=0, dls=0, dld=0, g1=0, uls=1, uld=0, g2=0)
    if i <= 4469:
        t = (i - 3090) // 276
        return dict(sym=10 + t, off=(i - 3090) % 276, s=0, t=t, dls=0, dld=0,
                    g1=0, uls=0, uld=1, g2=0)
    return dict(sym=14, off=i - 4470, s=0, t=0, dls=0, dld=0, g1=0, uls=0, uld=0, g2=1)


DEV_NAME = {0: "beltpack", 1: "mic", 2: "base"}


def check_timing_cycle(dut, k, dev, ext):
    i = k % SF
    m = timing_mirror(i)
    assert rd(dut, "sample_idx") == i, f"sample_idx at k={k}"
    assert rd(dut, "frame_count") == k // SF, f"frame_count at k={k}"
    assert rd(dut, "tdd_phase") == pc.tdd_phase_code(i), f"tdd_phase at i={i}"
    # per-device gating outputs: bit-exact vs coex_gating.py, every cycle
    assert rd(dut, "mesh_tx_enable_bp") == int(cg.mesh_tx_enable(i, "baseline", "beltpack"))
    assert rd(dut, "mesh_tx_enable_mic") == int(cg.mesh_tx_enable(i, "baseline", "mic"))
    assert rd(dut, "mesh_tx_enable_mic_ext") == int(cg.mesh_tx_enable(i, "extended_rx", "mic"))
    assert rd(dut, "mesh_tx_enable_base") == int(cg.mesh_tx_enable(i, "baseline", "base"))
    mode = "extended_rx" if ext else "baseline"
    assert rd(dut, "mesh_tx_enable") == int(cg.mesh_tx_enable(i, mode, DEV_NAME[dev])), \
        f"muxed mesh_tx_enable i={i} dev={dev} ext={ext}"
    # symbol alignment / flags (documented conventions)
    assert rd(dut, "sym_idx") == m["sym"]
    assert rd(dut, "sym_sample_idx") == m["off"]
    assert rd(dut, "dl_data_sym") == m["s"]
    assert rd(dut, "ul_data_sym") == m["t"]
    assert rd(dut, "dl_sync_active") == m["dls"]
    assert rd(dut, "dl_data_active") == m["dld"]
    assert rd(dut, "dl_active") == (m["dls"] | m["dld"])
    assert rd(dut, "ul_sync_active") == m["uls"]
    assert rd(dut, "ul_data_active") == m["uld"]
    assert rd(dut, "ul_active") == (m["uls"] | m["uld"])
    assert rd(dut, "guard1_active") == m["g1"]
    assert rd(dut, "guard2_active") == m["g2"]
    assert rd(dut, "guard_active") == (m["g1"] | m["g2"])
    assert rd(dut, "ta_active") == (m["g1"] | m["g2"])   # A2
    assert rd(dut, "frame_tick") == int(i == 0)          # A4
    assert rd(dut, "sym_tick") == int(m["off"] == 0 and not (m["g1"] or m["g2"]))


async def reset_dut(dut):
    for name in ("sample_en", "align_pulse", "frame_cnt_load", "frame_cnt_load_val",
                 "dev_sel", "ext_rx", "mode_8pair", "dl_n", "ul_u", "dl_cluster_q",
                 "dl_pair_q", "dl_sym_q", "ul_slot_q", "ul_mic_q",
                 "crc_init", "crc_en", "crc_bit"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1)


@cocotb.test()
async def test_superframes_cycle_exact(dut):
    """M2-COEX-1: full superframes, every cycle, all devices/modes."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    frames = int(os.environ.get("WMAS_TB_FRAMES", "6"))
    combos = [(0, 0), (1, 0), (1, 1), (2, 0), (0, 1), (2, 1)]
    clk = sig(dut, "clk")
    k = 0
    for f in range(frames):
        dev, ext = combos[f % len(combos)]
        wr(dut, "dev_sel", dev)
        wr(dut, "ext_rx", ext)
        for _ in range(SF):
            await FallingEdge(clk)          # outputs settled mid-cycle
            check_timing_cycle(dut, k, dev, ext)
            wr(dut, "sample_en", 1)
            await RisingEdge(clk)           # consume sample k
            k += 1
    dut._log.info("checked %d cycles (%d superframes) bit-exact", k, frames)


@cocotb.test()
async def test_sample_en_stall(dut):
    """sample_en=0 must freeze all state; one full superframe with stalls."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    clk = sig(dut, "clk")
    k = 0        # consumed samples
    cyc = 0
    while k < SF:
        await FallingEdge(clk)
        check_timing_cycle(dut, k, 0, 0)
        en = 0 if (cyc % 4 == 3) else 1
        wr(dut, "sample_en", en)
        await RisingEdge(clk)
        k += en
        cyc += 1
    dut._log.info("stall test: %d cycles for %d samples", cyc, k)


@cocotb.test()
async def test_align_and_frame_count_load(dut):
    """align_pulse re-phases to sample 0; frame counter load + natural wrap."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    clk = sig(dut, "clk")
    wr(dut, "sample_en", 1)
    for _ in range(1234):                    # advance to idx 1234
        await RisingEdge(clk)
    await FallingEdge(clk)
    assert rd(dut, "sample_idx") == 1234
    wr(dut, "align_pulse", 1)
    await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "align_pulse", 0)
    assert rd(dut, "sample_idx") == 0
    assert rd(dut, "tdd_phase") == pc.TDD_PHASE_DL_SYNC
    assert rd(dut, "frame_tick") == 1
    assert rd(dut, "frame_count") == 0       # align does not fabricate a frame
    wr(dut, "frame_cnt_load", 1)
    wr(dut, "frame_cnt_load_val", 0x00ABCDE0)
    await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "frame_cnt_load", 0)
    assert rd(dut, "frame_count") == 0x00ABCDE0
    for _ in range(SF - 1):                  # run from idx=1 to natural wrap at 0
        await RisingEdge(clk)
    await FallingEdge(clk)
    assert rd(dut, "sample_idx") == 0
    assert rd(dut, "frame_count") == 0x00ABCDE1


@cocotb.test()
async def test_alloc_bit_exact_100_frames(dut):
    """M2-PHY-2: exhaustive sweep vs phy_alloc.py, both DL modes + UL (no clock needed)."""
    for name in ("mode_8pair", "dl_n", "ul_u", "dl_cluster_q", "dl_pair_q",
                 "dl_sym_q", "ul_slot_q", "ul_mic_q"):
        wr(dut, name, 0)
    stride = int(os.environ.get("WMAS_TB_OWNER_STRIDE", "1"))
    rot10 = {p: set() for p in range(10)}
    xframe = {s: {p: set() for p in range(8)} for s in range(8)}
    for mode in (0, 1):
        wr(dut, "mode_8pair", mode)
        P = 10 if mode == 0 else 8
        for n in range(800):
            wr(dut, "dl_n", n)
            ref = pa.dl_assign_10pair(n) if mode == 0 else pa.dl_assign_8pair(n)
            inv = {j: p for p in ref for j in ref[p]}
            seen = []
            if n % 8 == 0:
                frame_rot = {p: set() for p in range(8)}
            for p in range(P):
                wr(dut, "dl_pair_q", p)
                await Timer(1, "ns")
                cs = [rd(dut, f"dl_pair_c{i}") for i in range(4)]
                if mode == 1:
                    assert rd(dut, "dl_pair_c4_valid") == 1
                    cs.append(rd(dut, "dl_pair_c4"))
                else:
                    assert rd(dut, "dl_pair_c4_valid") == 0
                assert cs == ref[p], f"mode={mode} n={n} p={p}: {cs} != {ref[p]}"
                seen += cs
                if mode == 0 and n < 10:
                    rot10[p].update(cs)
                if mode == 1:
                    frame_rot[p].update(cs)
                    xframe[n % 8][p].update(cs)
            assert sorted(seen) == list(range(40)), f"bijection fail mode={mode} n={n}"
            if mode == 1 and n % 8 == 7:   # frame-aligned 40-cluster completeness
                for p in range(8):
                    assert frame_rot[p] == set(range(40))
            if n % stride == 0:
                for j in range(40):
                    wr(dut, "dl_cluster_q", j)
                    await Timer(1, "ns")
                    assert rd(dut, "dl_pair_owner") == inv[j], f"owner mode={mode} n={n} j={j}"
    for p in range(10):                     # 10-symbol rotation completeness
        assert rot10[p] == set(range(40))
    for s in range(8):                      # PREREQ-1: 8-frame cross-frame rotation
        for p in range(8):
            assert xframe[s][p] == set(range(40))
    # UL: 100 frames
    slots = pa.ul_slots()
    for u in range(500):
        wr(dut, "ul_u", u)
        ref = pa.ul_assign_6mic(u)
        inv = {k: m for m in ref for k in ref[m]}
        seen = []
        for m in range(6):
            wr(dut, "ul_mic_q", m)
            await Timer(1, "ns")
            ks = [rd(dut, f"ul_mic_k{i}") for i in range(5)]
            assert ks == ref[m], f"u={u} m={m}"
            seen += ks
        assert sorted(seen) == list(range(30))
        if u % stride == 0:
            for k in range(30):
                wr(dut, "ul_slot_q", k)
                await Timer(1, "ns")
                assert rd(dut, "ul_mic_owner") == inv[k], f"ul owner u={u} k={k}"
                assert unpack_bins(rd(dut, "ul_slot_bins"), 6) == slots[k]
    # DL partition: pilots (sorted), control, cluster bins for every (s, j)
    for s in range(8):
        wr(dut, "dl_sym_q", s)
        pilots, ctrl_ref, clusters_ref = pa.dl_partition(s)
        for j in range(40):
            wr(dut, "dl_cluster_q", j)
            await Timer(1, "ns")
            assert unpack_bins(rd(dut, "dl_pilot_bins"), 14) == pilots, f"pilots s={s}"
            assert unpack_bins(rd(dut, "dl_ctrl_bins"), 10) == ctrl_ref, f"ctrl s={s}"
            assert unpack_bins(rd(dut, "dl_cluster_bins"), 4) == clusters_ref[j], f"clus s={s} j={j}"
    dut._log.info("alloc sweep bit-exact: 800 DL symbols x 2 modes, 500 UL symbols, 320 partitions")


async def crc_compute(dut, bits):
    clk = sig(dut, "clk")
    wr(dut, "crc_en", 0)
    wr(dut, "crc_init", 1)
    await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "crc_init", 0)
    for b in bits:
        wr(dut, "crc_bit", b)
        wr(dut, "crc_en", 1)
        await RisingEdge(clk)
    await FallingEdge(clk)
    wr(dut, "crc_en", 0)
    return rd(dut, "crc")


@cocotb.test()
async def test_crc16_bit_exact(dut):
    """M2-CTRL-1: CRC-16-CCITT-FALSE vs ctrl_plane.py / codec_decode.crc_bits."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    check_bits = [(ch >> i) & 1 for ch in b"123456789" for i in range(7, -1, -1)]
    assert await crc_compute(dut, check_bits) == cp.CTRL_CRC_CHECK == 0x29B1
    rng = random.Random(12345)
    cases = [(0, 0, 0, 0, 0), (1, 2, 3, 4, 0), (15, 15, 4095, 15, (1 << 34) - 1),
             (5, 6, 100, 0, 0)]
    cases += [(rng.randrange(16), rng.randrange(16), rng.randrange(4096),
               rng.randrange(16), rng.randrange(1 << 34)) for _ in range(20)]
    for e, ne, ad, mi, res in cases:
        bits = cp.pack_dl_control(e, ne, ad, mi, res)
        covered = bits[0:24] + bits[40:74]          # header + reserved; CRC+tail excluded
        expect = cp.dl_control_crc(e, ne, ad, mi, res)
        assert expect == sum(b << (15 - i) for i, b in enumerate(bits[24:40]))
        assert await crc_compute(dut, covered) == expect, (e, ne, ad, mi, res)
    # every single covered-bit error must change the CRC (reference test parity)
    e, ne, ad, mi, res = 3, 4, 500, 7, 0x123456789 & ((1 << 34) - 1)
    bits = cp.pack_dl_control(e, ne, ad, mi, res)
    covered = bits[0:24] + bits[40:74]
    good = await crc_compute(dut, covered)
    for i in range(58):
        bad = covered[:]
        bad[i] ^= 1
        assert await crc_compute(dut, bad) != good, f"bit {i} not detected"
    # tail bits (74..79) are outside coverage by construction: CRC over covered only
    assert await crc_compute(dut, covered) == good


@cocotb.test()
async def test_params_mirror(dut):
    """Guard against a stale checkout: reference constants == params (as upstream tests)."""
    from tools.params import load_params
    p = load_params(str(ROOT))
    assert cg.SUPERFRAME_SAMPLES == p["superframe_samples"]["value"] == 4800
    assert cg.SETUP_MARGIN_SAMPLES == p["coex_setup_samples"]["value"] == 2
    assert cg.UHF_RX_WINDOWS[("beltpack", "baseline")] == (
        p["dl_sync_start_sample"]["value"], p["dl_data_end_sample"]["value"])
    assert cg.UHF_RX_WINDOWS[("mic", "baseline")] == (
        p["dl_sync_start_sample"]["value"], p["dl_sync_end_sample"]["value"])
    assert cg.UHF_RX_WINDOWS[("base", "baseline")] == (
        p["ul_sync_start_sample"]["value"], p["ul_data_end_sample"]["value"])
    for name in ("tdd_phase_code_dl_sync", "tdd_phase_code_dl_data_first",
                 "tdd_phase_code_dl_data_last", "tdd_phase_code_guard",
                 "tdd_phase_code_ul_sync", "tdd_phase_code_ul_data_first",
                 "tdd_phase_code_ul_data_last"):
        assert getattr(pc, name.replace("tdd_phase_code_", "TDD_PHASE_").upper()) == \
            p[name]["value"], name
