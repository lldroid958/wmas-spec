# Qwen Task 7 — M2/M4 Closed-Loop UL Power Control (`D4`) & Timing Advance RTL + Testbench

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench code** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

Checking `rtl/` and all open `m2/rtl-*` branches:
- `rtl/tdd_timing_gen.sv` already implements `tdd_phase[3:0]`, superframe wrap (`4800`), and `mesh_tx_enable` blanking.
- **Not yet implemented in `rtl/` or any branch:**
  - **UL closed-loop power control (`D4`, `B §12`):** target `-55.0 dBm`, deadband `±1.0 dB`, step `1.0 dB`, range `30.0 dB` (`ul_erp_dbm = +11.0 dBm` down to `ul_pc_min_erp_dbm = -19.0 dBm`), `1` step/command max, `2`-bit TPC command field, `>= 20.0 dB/s` slew.
  - **UL timing advance (`B §13`):** `1`-sample resolution (`104.167 ns`), clamped to `[0, 7]` samples (`ta_max_samples = 7`, `109.3 m` max one-way range), `±1`-sample tracking.

Before writing any code, **read these files from the public repo**:
- `reference/wmas_ref/phy_ctrl_ta.py` (bit-exact golden target)
- `reference/tests/test_phy_ctrl_ta.py`
- `params/phy_ctrl_ta.yaml`
- `rtl/tdd_timing_gen.sv` and `rtl/remap_fsm.sv` (match repo RTL style and reset conventions)
- `tb/remap_limiter.mk` and `tb/test_remap_limiter.py` (match repo cocotb TB conventions)

> **Do NOT overlap with Tasks 1–6 or any unmerged branch.** Do NOT modify `rtl/tdd_timing_gen.sv` or `spec/`/`params/`.

---

## 2. Exact Bit-Exact Target (`reference/wmas_ref/phy_ctrl_ta.py`)

Match the exact functions, command encodings, clamping, and deadband boundaries in `reference/wmas_ref/phy_ctrl_ta.py`. **If any summary below differs from `phy_ctrl_ta.py`, `phy_ctrl_ta.py` wins.**

1. **UL Power Control (`ul_pc_fsm.sv`):**
   - Inputs: `valid` strobe (once per superframe), signed fixed-point `rx_power_dbm_q8` (matching integer/Q8 scaling of your documented interface), optional `reset_erp` to nominal `+11.0 dBm`.
   - Computes TPC command (`2` bits: hold / step-up / step-down — match `phy_ctrl_ta.py` exact encoding), enforces `±1.0 dB` deadband, clamps ERP to `[-19.0, +11.0] dBm`, enforces `max_steps_per_cmd = 1`.
   - Outputs: `tpc_cmd[1:0]`, `tx_erp_dbm_q8` (or signed integer dB if exact integer steps suffice—state clearly), `out_valid`.
2. **UL Timing Advance (`ul_ta_ctrl.sv`):**
   - Inputs: `valid` strobe, signed `timing_err_samples` (from Symbol 9 comb-6 estimator).
   - Tracks and clamps `ta_samples[2:0]` within `[0, 7]` (`ta_max_samples = 7`), applies deadband `±1` sample if specified in `phy_ctrl_ta.py`, increments/decrements by at most `1` sample per update.
   - Outputs: `ta_samples[2:0]`, `ta_adj_dir[1:0]`, `out_valid`.

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of:

1. `rtl/ul_pc_fsm.sv`
2. `rtl/ul_ta_ctrl.sv`
3. `tb/tb_ul_pc_ta_top.sv` + `tb/ul_pc_ta.mk` + `tb/test_ul_pc_ta_rtl.py`
   - Self-checking cocotb tests comparing directly against `reference/wmas_ref/phy_ctrl_ta.py`:
     - **T1:** Deadband boundary sweep (`-56.1`, `-56.0`, `-55.0`, `-54.0`, `-53.9 dBm`) verifying exact hold vs step-up/down transitions.
     - **T2:** Upper/lower clamp saturation (`+11.0 dBm` max, `-19.0 dBm` min) under prolonged step-up / step-down commands.
     - **T3:** Slew-rate check: verify `>= 20.0 dB/s` achievable slew at `2000` frames/s (`1 dB/frame`).
     - **T4:** Timing advance ramp `0 -> 7 -> 0` with out-of-range error injections (`-10`, `+10`) proving clamp to `[0, 7]` and `1`-sample step limit.
     - **T5:** Randomized fuzz (`300+` frames) comparing RTL outputs step-for-step against `phy_ctrl_ta.py`.

---

## 4. Strict Icarus Verilog 12 Compatibility Rules

- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- **Synchronous, active-low `rst_n`**.
- **No unpacked array `localparam`s**.
- Explicit signed bit widths and casts (no 1-bit signed literal bugs).
- Mark every interface/encoding choice not fixed in prose with `// ASSUMPTION:`.
- Include the exact verification command (`make -C tb -f ul_pc_ta.mk`) at the end.
