# Qwen Task 26 — `M2-PHY-2` Unified `phy_alloc_top` RTL (`tdd_timing_gen` + `phy_alloc_map` Integration)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

On `main`, `rtl/tdd_timing_gen.sv` (superframe sample counter, `tdd_phase[3:0]`, `frame_count[23:0]`, `dl_data_sym`, `ul_data_sym`, `mesh_tx_enable`) and `rtl/phy_alloc_map.sv` (DL 10-pair / 8-pair `PREREQ-1` cluster mapper + UL 6-mic slot mapper) exist as separate modules.
Still missing is a **unified `phy_alloc_top.sv` subsystem wrapper** (`M2-PHY-2`) that wires `tdd_timing_gen` directly to `phy_alloc_map` and drives real-time per-symbol subcarrier/cluster/slot allocations across multi-frame superframe boundaries—verified bit-exact against `reference/wmas_ref/phy_alloc.py` (`dl_cluster_map`, `ul_slot_map`).

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/tdd_timing_gen.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/phy_alloc_map.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/phy_alloc.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/phy_timing.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/tdd_timing_gen.sv`, `rtl/phy_alloc_map.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/phy_alloc_top.sv`)

Instantiate `tdd_timing_gen` and `phy_alloc_map` directly (do **not** duplicate superframe timing or cluster-bijection math):

1. **Timing & Coexistence Core (`tdd_timing_gen`):**
   - Exposes `sample_en`, `align_pulse`, `frame_cnt_load`, `frame_cnt_load_val[23:0]`, `dev_sel[1:0]`, `ext_rx`.
   - Routes `frame_count`, `dl_data_sym`, `ul_data_sym`, `dl_data_active`, `ul_data_active`, `tdd_phase`, `frame_tick`, `sym_tick`, `mesh_tx_enable` cleanly to the allocator and top-level observability ports.
2. **Cluster & Slot Mapper (`phy_alloc_map`):**
   - Exposes `mode_8pair`, `dl_pair_idx`, `dl_cluster_idx`, `ul_mic_idx`, `ul_slot_idx`, and all `phy_alloc_map` mapped outputs (e.g., DL cluster bin/pilot-stagger index and UL slot bin index, matching `rtl/phy_alloc_map.sv` port names/widths exactly).
   - Gates/qualifies `dl_alloc_valid` with `dl_data_active` and `ul_alloc_valid` with `ul_data_active` (`// ASSUMPTION:` document any pipeline/combinational alignment between `tdd_timing_gen` and `phy_alloc_map`).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/phy_alloc_top.sv`
2. `tb/tb_phy_alloc_top.sv`
3. `tb/phy_alloc_top.mk`
4. `tb/test_phy_alloc_top_rtl.py`
   - Self-checking cocotb testbench comparing **bit-for-bit** against `reference/wmas_ref/phy_alloc.py`:
     - **T1 (10-Pair DL & 6-Mic UL Superframe Sweep):** Step `tdd_timing_gen` across `2` full superframes (`2 * 4800` samples) in `mode_8pair = 0`; at every `dl_data_active` / `ul_data_active` symbol, verify all `(pair, cluster)` and `(mic, slot)` outputs match `phy_alloc.py` bit-for-bit and `dl_alloc_valid`/`ul_alloc_valid` are `0` during sync/guard intervals.
     - **T2 (8-Pair `PREREQ-1` Cross-Frame Rotation):** Set `mode_8pair = 1` and sweep across `>= 4` frames (`frame_count` advancing via natural wrap or `frame_cnt_load`); verify cross-frame owner rotation matches `phy_alloc.py` bit-for-bit (and differs between consecutive frames, i.e., period != 1).
     - **T3 (`mesh_tx_enable` Coexistence Check):** Spot-check `mesh_tx_enable` at Guard 1 / Guard 2 boundaries against `reference/wmas_ref/coex_gating.py`.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Tag any assumption not fixed by `phy_alloc.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end of your response:
  ```powershell
  make -C tb -f phy_alloc_top.mk
  ```
