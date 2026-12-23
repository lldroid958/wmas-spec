# Qwen Task 19 — Base-Station `96 kHz <-> 48 kHz` Half-Band + `LEX v1` LVDS Bridge Top RTL (Area 4 + Area 6)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

On `main`, the individual Area 4 (`47`-tap `96 kHz <-> 48 kHz` half-band bridge) and Area 6 (`LEX v1` LVDS expansion framer/deframer) RTL blocks are already merged:
- `rtl/hb96k_decim2.sv` & `rtl/hb96k_interp2.sv` (PR #56)
- `rtl/lvds_exp_framer.sv` & `rtl/lvds_exp_deframer.sv` (PR #55)
- `rtl/ctrl_crc16.sv`

Still missing is a **unified Base-Station / Endpoint `96 kHz <-> 48 kHz` + `LEX v1` LVDS Bridge Top (`rtl/hb96k_lvds_bridge_top.sv`)** that wires the stereo `96 kHz` host/dry-path audio, the `48 kHz` WMAS RF codec path, the `tdd_phase[3:0]` / `48`-sample (`500 us`) superframe counter, and the `LEX v1` LVDS framer/deframer together—with zero clock slip and bit-exact conformance to `reference/wmas_ref/halfband_96k.py` and `tools/budget_lvds_expansion.py`.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/hb96k_decim2.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/hb96k_interp2.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_framer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_deframer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/halfband_96k.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/budget_lvds_expansion.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/hb96k.mk` & `https://github.com/lldroid958/wmas-spec/blob/main/tb/lvds_exp.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/hb96k_decim2.sv`, `rtl/hb96k_interp2.sv`, `rtl/lvds_exp_framer.sv`, `rtl/lvds_exp_deframer.sv`, `rtl/ctrl_crc16.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/hb96k_lvds_bridge_top.sv`)

Instantiate the existing RTL modules directly (do **not** duplicate FIR or CRC logic):

1. **Stereo `96 kHz -> 48 kHz` Decimation Path (`2 x hb96k_decim2`):**
   - Accepts stereo `24`-bit signed `host_96k_l`, `host_96k_r` on `host_96k_valid` (`96 kHz` strobe).
   - Instantiates two `hb96k_decim2` cores (`ch0`, `ch1`) producing `rf_48k_tx_l`, `rf_48k_tx_r`, and `rf_48k_tx_valid` (`48 kHz` strobe, every even `96 kHz` sample).
2. **Stereo `48 kHz -> 96 kHz` Interpolation Path (`2 x hb96k_interp2`):**
   - Accepts stereo `24`-bit signed `rf_48k_rx_l`, `rf_48k_rx_r` on `rf_48k_rx_valid` (`48 kHz` strobe).
   - Instantiates two `hb96k_interp2` cores producing `host_96k_rx_even_{l,r}`, `host_96k_rx_odd_{l,r}`, and `host_96k_rx_valid`.
3. **Superframe & `tdd_phase[3:0]` Alignment Counter (`500 us` = `48` samples @ `96 kHz`):**
   - Tracks `sample_in_frame` (`0..47`) on `host_96k_valid` (or `0..23` on `48 kHz`), increments `frame_counter[23:0]` on wrap, and exposes `tdd_phase[3:0]` (`// ASSUMPTION:` document the exact `sample_in_frame -> tdd_phase[3:0]` mapping or accept `tdd_phase_in[3:0]` with internal `frame_counter`).
4. **LEX v1 LVDS Framer & Deframer (`lvds_exp_framer` + `lvds_exp_deframer`):**
   - Parameterized `LANES` (`1, 2, 4`, default `1`), `TELEM_BYTES` (default `8`), `ENDPOINT_TYPE` (default `2'd0` Base Station), `PROTOCOL_VERSION` (default `4'd1`), `CAPABILITY_MASK` (default `16'h0001`).
   - On `host_96k_valid` (when framer is not `busy`), launches a `LEX v1` frame carrying `{host_96k_l, host_96k_r}` + `tdd_phase` + `frame_counter` + `telem_tx` onto `lvds_tx_data[LANES-1:0]` / `lvds_tx_valid` (expose `tx_dropped` sticky/pulse flag if `host_96k_valid` arrives while `framer_busy == 1`).
   - Connects `lvds_rx_data[LANES-1:0]` / `lvds_rx_valid` to `lvds_exp_deframer`, exposing `rx_frame_valid`, `rx_crc_ok`, `rx_audio_l`, `rx_audio_r`, `rx_tdd_phase`, `rx_frame_counter`, and `rx_telem`.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/hb96k_lvds_bridge_top.sv`
2. `tb/tb_hb96k_lvds_bridge_top.sv`
3. `tb/hb96k_lvds_bridge.mk`
4. `tb/test_hb96k_lvds_bridge_rtl.py`
   - Self-checking cocotb testbench comparing **bit-for-bit** against `reference/wmas_ref/halfband_96k.py` and `tools/budget_lvds_expansion.py`:
     - **T1 (TX Decimation + LEX v1 Frame Check):** Drive `96 kHz` stereo ramp/impulse samples (spaced by enough `clk` cycles so `lvds_exp_framer` finishes each frame without `tx_dropped`); verify `rf_48k_tx_{l,r}` matches `HalfBandDecim2` bit-for-bit and `lvds_tx_data` matches `pack_frame()` bit-for-bit.
     - **T2 (Full LEX v1 Loopback + RX Interpolation):** Loop `lvds_tx_data -> lvds_rx_data` and `rf_48k_tx -> rf_48k_rx`; verify `rx_crc_ok == 1`, recovered `{rx_audio_l, rx_audio_r}` matches input stereo `96 kHz` samples, and `host_96k_rx_{even,odd}` matches `HalfBandInterp2(HalfBandDecim2(x))` bit-for-bit with exact `46`-sample round-trip group delay.
     - **T3 (Superframe & `tdd_phase` Wrap):** Run across `>= 2` full `500 us` frames (`96` samples @ `96 kHz`), verifying `frame_counter` increments every `48` samples and `rx_frame_counter` tracks cleanly.
     - **T4 (CRC Error Injection):** Flip `1` bit in `lvds_rx_data` mid-frame -> verify `rx_frame_valid == 1` and `rx_crc_ok == 0`.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Tag any interface/timing assumption not fixed by `halfband_96k.py` or `budget_lvds_expansion.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end of your response:
  ```powershell
  make -C tb -f hb96k_lvds_bridge.mk
  ```
