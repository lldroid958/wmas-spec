"""M2-PHY-2 self-checking TB: rtl/phy_alloc_top.sv (tdd_timing_gen + phy_alloc_map).

Imports the frozen reference models directly and asserts bit-exact equality
against reference/wmas_ref/phy_alloc.py and coex_gating.py (E §3, M2-PHY-2):

  T1  2 full 4800-sample superframes, mode_8pair=0. Every DL/UL data symbol is
      fully swept: all 10 pair->cluster lists, all 40 cluster->owner ports +
      cluster bins + pilot/control partitions, all 6 mic->slot lists, all 30
      slot->owner ports + slot bins, vs phy_alloc.py. Every sample checks the
      timing observability bus, the dl_n=8f+s / ul_u=5f+t glue, and
      dl_alloc_valid / ul_alloc_valid (both 0 during sync/guard). A rotating
      held query is re-checked on every data sample between symbol sweeps.
  T2  mode_8pair=1, frame_count loaded to 0x00ABCDE3 then 8 natural frames
      (>= 4 required): PREREQ-1 cross-frame rotation bit-exact vs
      dl_assign_8pair at large 24-bit frame counts; every pair's cluster list
      differs between consecutive frames (period != 1); 8-frame completeness
      (each pair owns all 40 clusters across 8 frames at fixed s).
  T3  one superframe: all four per-device mesh_tx_enable outputs checked every
      sample vs coex_gating.py; at every coex_gating.boundary_vectors() phase
      (Guard1/Guard2 edges included) the dev_sel/ext_rx mux is spot-checked for
      all 6 device/mode combos plus the explicit boundary-vector expectations.

Query sweeps stall sample_en (timing ASSUMPTION A1: sample_en=0 freezes all
state) so Timer-based combinational settles never consume a sample.
cocotb 1.x/2.x compatible: getattr(dut, ...), int(sig.value), positional
Timer/Clock units, cocotb.start_soon (no fork, no .integer, no units=).
"""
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

SF = cg.SUPERFRAME_SAMPLES                  # 4800
SYM = pc.SYM_SAMPLES                        # 276
DL_DATA_START = pc.DL_DATA_START            # 276
UL_DATA_START = pc.UL_DATA_START            # 3090

DEV_NAME = {0: "beltpack", 1: "mic", 2: "base"}
DEV_SEL = {"beltpack": 0, "mic": 1, "base": 2}

SLOTS = pa.ul_slots()                       # static 30 x 6-bin UL partition
_DL_REF = {}
_UL_REF = {}
_PART = {}


def sig(dut, name):
    return getattr(dut, name)


def rd(dut, name):
    return int(sig(dut, name).value)


def wr(dut, name, val):
    sig(dut, name).value = int(val)


def unpack_bins(val, n, width=9):
    """Packed little-endian signed 9-bit FFT bins (phy_alloc_map convention)."""
    out = []
    for i in range(n):
        v = (val >> (width * i)) & ((1 << width) - 1)
        if v >= (1 << (width - 1)):
            v -= 1 << width
        out.append(v)
    return out


def dl_ref(mode, n):
    key = (mode, n)
    if key not in _DL_REF:
        a = pa.dl_assign_8pair(n) if mode else pa.dl_assign_10pair(n)
        _DL_REF[key] = (a, {j: p for p in a for j in a[p]})
    return _DL_REF[key]


def ul_ref(u):
    if u not in _UL_REF:
        a = pa.ul_assign_6mic(u)
        _UL_REF[u] = (a, {k: m for m in a for k in a[m]})
    return _UL_REF[u]


def part(s):
    if s not in _PART:
        _PART[s] = pa.dl_partition(s)
    return _PART[s]


def timing_mirror(i):
    """Documented RTL conventions (ASSUMPTION A2/A3/A4 in tdd_timing_gen.sv)."""
    if i <= pc.DL_SYNC_END:
        return dict(s=0, t=0, dld=0, uld=0, g1=0, g2=0, off=i)
    if i <= pc.DL_DATA_END:
        return dict(s=(i - pc.DL_DATA_START) // SYM, t=0, dld=1, uld=0,
                    g1=0, g2=0, off=(i - pc.DL_DATA_START) % SYM)
    if i <= pc.GUARD1_END:
        return dict(s=0, t=0, dld=0, uld=0, g1=1, g2=0, off=i - pc.GUARD1_START)
    if i <= pc.UL_SYNC_END:
        return dict(s=0, t=0, dld=0, uld=0, g1=0, g2=0, off=i - pc.UL_SYNC_START)
    if i <= pc.UL_DATA_END:
        return dict(s=0, t=(i - pc.UL_DATA_START) // SYM, dld=0, uld=1,
                    g1=0, g2=0, off=(i - pc.UL_DATA_START) % SYM)
    return dict(s=0, t=0, dld=0, uld=0, g1=0, g2=1, off=i - pc.GUARD2_START)


async def reset_dut(dut):
    for name in ("sample_en", "align_pulse", "frame_cnt_load", "frame_cnt_load_val",
                 "dev_sel", "ext_rx", "mode_8pair", "dl_pair_idx", "dl_cluster_idx",
                 "ul_mic_idx", "ul_slot_idx"):
        wr(dut, name, 0)
    wr(dut, "rst_n", 0)
    for _ in range(3):
        await RisingEdge(sig(dut, "clk"))
    await FallingEdge(sig(dut, "clk"))
    wr(dut, "rst_n", 1)


async def sweep_dl_symbol(dut, mode, n, s):
    """Full bit-exact DL query sweep at global symbol (n, s); timing stalled."""
    wr(dut, "sample_en", 0)                 # freeze sample_idx during settles (A1)
    assign, inv = dl_ref(mode, n)
    pilots, ctrl, clusters = part(s)
    P = 8 if mode else 10
    seen = []
    rtl = {}
    for p in range(P):
        wr(dut, "dl_pair_idx", p)
        await Timer(1, "ns")
        cs = [rd(dut, f"dl_pair_c{i}") for i in range(4)]
        if mode:
            assert rd(dut, "dl_pair_c4_valid") == 1, f"c4_valid n={n}"
            cs.append(rd(dut, "dl_pair_c4"))
        else:
            assert rd(dut, "dl_pair_c4_valid") == 0, f"c4_valid n={n}"
        assert cs == assign[p], f"mode={mode} n={n} p={p}: {cs} != {assign[p]}"
        rtl[p] = cs
        seen += cs
    assert sorted(seen) == list(range(40)), f"DL bijection fail mode={mode} n={n}"
    for j in range(40):
        wr(dut, "dl_cluster_idx", j)
        await Timer(1, "ns")
        assert rd(dut, "dl_pair_owner") == inv[j], f"owner mode={mode} n={n} j={j}"
        assert unpack_bins(rd(dut, "dl_cluster_bins"), 4) == clusters[j], \
            f"cluster bins mode={mode} n={n} j={j}"
    assert unpack_bins(rd(dut, "dl_pilot_bins"), 14) == pilots, f"pilots s={s}"
    assert unpack_bins(rd(dut, "dl_ctrl_bins"), 10) == ctrl, f"ctrl s={s}"
    # leave a deterministic rotating held query for the per-sample checks
    wr(dut, "dl_pair_idx", n % P)
    wr(dut, "dl_cluster_idx", n % 40)
    await Timer(1, "ns")
    return rtl


async def sweep_ul_symbol(dut, u):
    """Full bit-exact UL query sweep at global symbol u; timing stalled."""
    wr(dut, "sample_en", 0)
    assign, inv = ul_ref(u)
    seen = []
    for m in range(6):
        wr(dut, "ul_mic_idx", m)
        await Timer(1, "ns")
        ks = [rd(dut, f"ul_mic_k{i}") for i in range(5)]
        assert ks == assign[m], f"u={u} m={m}: {ks} != {assign[m]}"
        seen += ks
    assert sorted(seen) == list(range(30)), f"UL bijection fail u={u}"
    for k in range(30):
        wr(dut, "ul_slot_idx", k)
        await Timer(1, "ns")
        assert rd(dut, "ul_mic_owner") == inv[k], f"ul owner u={u} k={k}"
        assert unpack_bins(rd(dut, "ul_slot_bins"), 6) == SLOTS[k], f"slot bins k={k}"
    wr(dut, "ul_mic_idx", u % 6)
    wr(dut, "ul_slot_idx", u % 30)
    await Timer(1, "ns")


def check_held_dl(dut, mode, n, s):
    """Per-sample re-check of the held query (inputs unchanged, no settle)."""
    assign, inv = dl_ref(mode, n)
    P = 8 if mode else 10
    p, j = n % P, n % 40
    cs = [rd(dut, f"dl_pair_c{i}") for i in range(4)]
    if mode:
        cs.append(rd(dut, "dl_pair_c4"))
    assert cs == assign[p], f"held pair mode={mode} n={n} p={p}"
    assert rd(dut, "dl_pair_owner") == inv[j], f"held owner mode={mode} n={n} j={j}"
    assert unpack_bins(rd(dut, "dl_cluster_bins"), 4) == part(s)[2][j], \
        f"held cluster bins mode={mode} n={n} j={j}"


def check_held_ul(dut, u):
    assign, inv = ul_ref(u)
    m, k = u % 6, u % 30
    ks = [rd(dut, f"ul_mic_k{i}") for i in range(5)]
    assert ks == assign[m], f"held mic u={u} m={m}"
    assert rd(dut, "ul_mic_owner") == inv[k], f"held ul owner u={u} k={k}"
    assert unpack_bins(rd(dut, "ul_slot_bins"), 6) == SLOTS[k], f"held slot bins k={k}"


async def sweep_superframes(dut, mode, frames, frame_base=0, collect=False):
    """Step frames full superframes; check every sample + sweep every symbol."""
    clk = sig(dut, "clk")
    wr(dut, "mode_8pair", mode)
    wr(dut, "dev_sel", 0)                   # beltpack baseline for the mux check
    wr(dut, "ext_rx", 0)
    maps = {}
    k = 0
    for _ in range(frames * SF):
        await FallingEdge(clk)              # sample k settled mid-cycle
        i = k % SF
        f = frame_base + k // SF
        m = timing_mirror(i)
        s, t = m["s"], m["t"]
        n, u = 8 * f + s, 5 * f + t         # s/t read 0 when inactive (A9)
        assert rd(dut, "sample_idx") == i, f"sample_idx k={k}"
        assert rd(dut, "frame_count") == f, f"frame_count k={k}"
        assert rd(dut, "tdd_phase") == pc.tdd_phase_code(i), f"tdd_phase i={i}"
        assert rd(dut, "dl_data_sym") == s, f"dl_data_sym i={i}"
        assert rd(dut, "ul_data_sym") == t, f"ul_data_sym i={i}"
        assert rd(dut, "dl_data_active") == m["dld"], f"dl_data_active i={i}"
        assert rd(dut, "ul_data_active") == m["uld"], f"ul_data_active i={i}"
        assert rd(dut, "guard1_active") == m["g1"], f"guard1_active i={i}"
        assert rd(dut, "guard2_active") == m["g2"], f"guard2_active i={i}"
        assert rd(dut, "frame_tick") == int(i == 0), f"frame_tick i={i}"
        assert rd(dut, "sym_tick") == int(m["off"] == 0 and not (m["g1"] or m["g2"])), \
            f"sym_tick i={i}"
        # wrapper glue: global data-symbol counters (27-bit, B §14 sized)
        assert rd(dut, "dl_n") == n, f"dl_n k={k} != {n}"
        assert rd(dut, "ul_u") == u, f"ul_u k={k} != {u}"
        # qualifiers: both 0 during sync/guard, exactly one region active otherwise
        assert rd(dut, "dl_alloc_valid") == m["dld"], f"dl_alloc_valid i={i}"
        assert rd(dut, "ul_alloc_valid") == m["uld"], f"ul_alloc_valid i={i}"
        # coex passthrough (dev_sel=0, ext_rx=0 -> beltpack baseline)
        assert rd(dut, "mesh_tx_enable") == int(cg.mesh_tx_enable(i, "baseline", "beltpack")), \
            f"mesh_tx_enable i={i}"
        if m["dld"]:
            if (i - DL_DATA_START) % SYM == 0:
                rtl = await sweep_dl_symbol(dut, mode, n, s)
                if collect:
                    maps[(k // SF, s)] = rtl
            check_held_dl(dut, mode, n, s)
        elif m["uld"]:
            if (i - UL_DATA_START) % SYM == 0:
                await sweep_ul_symbol(dut, u)
            check_held_ul(dut, u)
        wr(dut, "sample_en", 1)
        await RisingEdge(clk)               # consume sample k
        k += 1
    return maps


@cocotb.test()
async def test_t1_10pair_6mic_superframe_sweep(dut):
    """T1: 2 full superframes, mode_8pair=0, bit-exact vs phy_alloc.py."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    await sweep_superframes(dut, mode=0, frames=2)
    dut._log.info("T1: 9600 samples bit-exact; 16 DL + 10 UL symbols fully swept, "
                  "valids 0 in sync/guard")


@cocotb.test()
async def test_t2_8pair_prereq1_cross_frame_rotation(dut):
    """T2: PREREQ-1 rotation, 8 frames from a loaded 24-bit frame base."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    clk = sig(dut, "clk")
    base = 0x00ABCDE3                       # base % 8 == 3: exercises the f mod 8 term
    wr(dut, "frame_cnt_load", 1)
    wr(dut, "frame_cnt_load_val", base)
    await RisingEdge(clk)                   # sample_en=0: load without consuming
    await FallingEdge(clk)
    wr(dut, "frame_cnt_load", 0)
    assert rd(dut, "frame_count") == base
    frames = 8                              # >= 4 required; 8 proves the full period
    maps = await sweep_superframes(dut, mode=1, frames=frames,
                                   frame_base=base, collect=True)
    # period != 1: every pair's cluster list differs between consecutive frames
    for fr in range(frames - 1):
        for s in range(8):
            a, b = maps[(fr, s)], maps[(fr + 1, s)]
            assert a != b, f"8-pair assignment locked at period 1 (frame {fr}, s={s})"
            for p in range(8):
                assert a[p] != b[p], f"pair {p} unchanged frame {fr}->{fr + 1} s={s}"
    # PREREQ-1 completeness: across 8 frames each pair owns all 40 clusters at fixed s
    for s in range(8):
        for p in range(8):
            union = set()
            for fr in range(frames):
                union |= set(maps[(fr, s)][p])
            assert union == set(range(40)), f"PREREQ-1 completeness s={s} p={p}"
    dut._log.info("T2: 8 frames from frame_count=0x%06X bit-exact; period!=1, "
                  "8-frame completeness", base)


@cocotb.test()
async def test_t3_mesh_tx_enable_guard_boundaries(dut):
    """T3: coex gating vs coex_gating.py incl. Guard1/Guard2 boundary vectors."""
    cocotb.start_soon(Clock(sig(dut, "clk"), 10, "ns").start())
    await reset_dut(dut)
    clk = sig(dut, "clk")
    by_phase = {}
    for phase, mode, dev, exp in cg.boundary_vectors():
        by_phase.setdefault(phase, []).append((mode, dev, exp))
    checked = 0
    for i in range(SF):
        await FallingEdge(clk)
        assert rd(dut, "sample_idx") == i, f"sample_idx i={i}"
        assert rd(dut, "mesh_tx_enable_bp") == int(cg.mesh_tx_enable(i, "baseline", "beltpack")), i
        assert rd(dut, "mesh_tx_enable_mic") == int(cg.mesh_tx_enable(i, "baseline", "mic")), i
        assert rd(dut, "mesh_tx_enable_mic_ext") == int(cg.mesh_tx_enable(i, "extended_rx", "mic")), i
        assert rd(dut, "mesh_tx_enable_base") == int(cg.mesh_tx_enable(i, "baseline", "base")), i
        if i in by_phase:
            wr(dut, "sample_en", 0)         # stall for combinational mux spot checks
            m = timing_mirror(i)
            assert rd(dut, "guard1_active") == m["g1"], f"guard1_active i={i}"
            assert rd(dut, "guard2_active") == m["g2"], f"guard2_active i={i}"
            assert rd(dut, "dl_alloc_valid") == m["dld"], f"dl_alloc_valid i={i}"
            assert rd(dut, "ul_alloc_valid") == m["uld"], f"ul_alloc_valid i={i}"
            for dev in (0, 1, 2):           # all 6 device/mode mux combos
                for ext in (0, 1):
                    wr(dut, "dev_sel", dev)
                    wr(dut, "ext_rx", ext)
                    await Timer(1, "ns")
                    mode = "extended_rx" if ext else "baseline"
                    assert rd(dut, "mesh_tx_enable") == int(cg.mesh_tx_enable(i, mode, DEV_NAME[dev])), \
                        f"mux i={i} dev={dev} ext={ext}"
            for mode, dev, exp in by_phase[i]:   # explicit frozen boundary vectors
                wr(dut, "dev_sel", DEV_SEL[dev])
                wr(dut, "ext_rx", int(mode == "extended_rx"))
                await Timer(1, "ns")
                assert rd(dut, "mesh_tx_enable") == int(exp), \
                    f"boundary vector i={i} mode={mode} dev={dev}"
                checked += 1
            wr(dut, "dev_sel", 0)
            wr(dut, "ext_rx", 0)
            await Timer(1, "ns")
        wr(dut, "sample_en", 1)
        await RisingEdge(clk)
    assert checked == len(cg.boundary_vectors())
    dut._log.info("T3: %d boundary vectors + 6-combo mux spot checks + "
                  "4800-sample raw-enable sweep", checked)
