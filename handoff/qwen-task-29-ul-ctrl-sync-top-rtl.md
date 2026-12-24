# Qwen Task 29 — `M2-PHY-UL` Unified `ul_ctrl_sync_top` RTL (`ul_sync_est` + `ul_pc_fsm` + `ul_ta_ctrl` Integration)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

On `main`, the uplink receiver/control blocks exist as separate modules:
- `rtl/ul_sync_est.sv`: Symbol-9 comb-6 estimator outputting `tau_q106` (`Q10.6` samples), `ta_samples` (`0..7`), `cfo_df_q15` (`Q1.15` df), `snr_q88` (`Q8.8` dB), `done`, `est_valid`, and per-tone `h_i`/`h_q`.
- `rtl/ul_ta_ctrl.sv`: B §13 UL timing-advance tracking (`timing_err_samples` -> `ta_samples`, `ta_adj_dir`, `out_valid`).
- `rtl/ul_pc_fsm.sv`: D4 closed-loop UL power control (`rx_power_dbm_q8` -> `tpc_cmd`, `tx_erp_dbm_q8`, `out_valid`).

Still missing is a **unified `ul_ctrl_sync_top.sv` subsystem wrapper** that wires `ul_sync_est`'s Symbol-9 `done` pulse and quantized `tau_q106` timing residual directly into `ul_ta_ctrl`, alongside `ul_pc_fsm` for per-frame closed-loop UL power and timing control—verified bit-exact against `reference/wmas_ref/phy_ctrl_ta.py`.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ul_sync_est.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ul_ta_ctrl.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ul_pc_fsm.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/phy_ctrl_ta.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/phy_sync.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/ul_pc_ta.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/ul_sync_est.sv`, `rtl/ul_ta_ctrl.sv`, `rtl/ul_pc_fsm.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/ul_ctrl_sync_top.sv`)

Instantiate `ul_sync_est`, `ul_ta_ctrl`, and `ul_pc_fsm` directly (do **not** duplicate comb-6 estimation, TA deadband/clamp, or D4 TPC logic):

1. **Symbol-9 Estimator (`ul_sync_est`):**
   - Exposes `sample_en`, `sym_start`, `s_i`, `s_q`, `mic_sel[2:0]`, `tone_idx[4:0]`, and estimator outputs (`busy`, `done`, `est_valid`, `tau_q106`, `est_ta_samples`, `cfo_df_q15`, `snr_q88`, `h_i`, `h_q`).
   - Passes `NLANE`, `NTONE`, `CPS`, `F_PH`, `F_PIL` parameters through to `ul_sync_est`.
2. **Timing-Advance Tracker (`ul_ta_ctrl`):**
   - Converts `tau_q106` (signed `Q10.6` samples) into `signed [7:0] timing_err_samples` using explicit rounding/truncation (`// ASSUMPTION:` document exact `tau_q106` -> whole-sample `timing_err_samples` conversion and optional `ta_err_override` test mux if provided, or direct `ul_sync_est.done` -> `ul_ta_ctrl.valid` strobe).
   - Exposes `ta_samples[2:0]`, `ta_adj_dir[1:0]`, `ta_out_valid`.
3. **Closed-Loop Power Control (`ul_pc_fsm`):**
   - Exposes `pc_valid`, `reset_erp`, `rx_power_dbm_q8[15:0]`, `tpc_cmd[1:0]`, `tx_erp_dbm_q8[15:0]`, `pc_out_valid` (`// ASSUMPTION:` document whether `pc_valid` is driven externally or optionally coupled to `ul_sync_est.done`).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/ul_ctrl_sync_top.sv`
2. `tb/tb_ul_ctrl_sync_top.sv`
3. `tb/ul_ctrl_sync_top.mk` (must invoke `python3 $(CURDIR)/gen_sync_coeffs.py` just like `tb/phy_sync.mk` so `ul_phasor.mem` and `ul_pilot.mem` exist!)
4. `tb/test_ul_ctrl_sync_top_rtl.py`
   - Self-checking cocotb testbench verifying:
     - **T1 (Reset & Idle):** `ta_samples == 0`, `tx_erp_dbm_q8 == +11.0 dBm` (`2816`), `tpc_cmd == 2'b00`, `ta_adj_dir == 2'b00`.
     - **T2 (Symbol-9 Capture -> `ul_ta_ctrl` Update):** Feed a synthetic delayed Symbol-9 comb-6 ZC-90 burst (`mic_sel = 0..5`) into `ul_ctrl_sync_top`; verify `ul_sync_est.done` triggers `ul_ta_ctrl` and `ta_samples` / `ta_adj_dir` update consistently with `phy_ctrl_ta.py`.
     - **T3 (`ul_pc_fsm` Bit-Exact D4 Sweep):** Drive `rx_power_dbm_q8` across deadband boundaries (`-56.0`, `-55.0`, `-54.0` dBm), step-up/step-down, and `+11.0 / -19.0 dBm` clamp rails; verify `tpc_cmd` and `tx_erp_dbm_q8` match `reference/wmas_ref/phy_ctrl_ta.py::ul_power_control_step` bit-for-bit.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Tag any assumption not fixed by `phy_ctrl_ta.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end of your response:
  ```powershell
  make -C tb -f ul_ctrl_sync_top.mk
  ```
