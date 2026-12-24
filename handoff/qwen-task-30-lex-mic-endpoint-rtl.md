# Qwen Task 30 — Area 6 Handheld Mic TX `Artix-7 35T` `LEX v1` Endpoint Wrapper (`rtl/lex_mic_endpoint.sv`)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` Area 6 ("Open Third-Party LVDS Expansion Ports on All FPGAs"):
- **1U Base Station (`Zynq-7020`):** Covered by `rtl/hb96k_lvds_bridge_top.sv` (Task 19, PR #61).
- **IEM RX Beltpack (`Artix-7 35T`, `ENDPOINT_TYPE = 1`):** Covered by `rtl/lex_ciem_endpoint.sv` (Task 25, PR #69).
- **Handheld Mic TX (`Artix-7 35T`, `ENDPOINT_TYPE = 2`):** **Not yet implemented.**

The Handheld Mic TX endpoint exposes an open `LEX v1` LVDS port on the mic's `Artix-7 35T` FPGA for external capsules/preamps, custom DSP, or diagnostic capture, with `48 kHz` / `96 kHz` mono audio TDM, `tdd_phase[3:0]` sync, capsule/diagnostic telemetry, and `DETECT` / `ext_port_enable` fail-safe isolation that keeps the internal mic TX audio path uninterrupted if an external accessory faults or mismatches `LEX v1` protocol/capability checks.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lex_ciem_endpoint.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_framer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_deframer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/budget_lvds_expansion.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/lex_ciem_endpoint.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Area 6)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/lvds_exp_framer.sv`, `rtl/lvds_exp_deframer.sv`, `rtl/lex_ciem_endpoint.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/lex_mic_endpoint.sv`)

Instantiate `rtl/lvds_exp_framer.sv` and `rtl/lvds_exp_deframer.sv` directly (do **not** duplicate CRC-16 or `LEX v1` framing/deframing logic):

1. **Mic TX `LEX v1` Identity & Mono Capsule Framing:**
   - Default `ENDPOINT_TYPE = 2'd2` (Handheld Mic TX `Artix-7 35T`), `PROTOCOL_VERSION = 4'd1`, `NSLOTS = 1` (or `2` with slot 1 zero-padded if `lvds_exp_framer` / `budget_lvds_expansion.py` requires `NSLOTS >= 1`; `// ASSUMPTION:` document slot mapping cleanly).
   - Accepts `24`-bit signed internal capsule PCM (`mic_adc_pcm[23:0]`, `mic_adc_valid`), `fs_mode` (`0 = 48 kHz`, `1 = 96 kHz`), `tdd_phase[3:0]`, `frame_seq`, and diagnostic/capsule telemetry (`TELEM_BYTES`).
   - Allows external DSP return (`ext_dsp_pcm[23:0]`, `ext_dsp_valid`) to feed the internal TX output (`mic_tx_out_pcm[23:0]`, `mic_tx_out_valid`) **only** when `link_up && !port_isolated && ext_dsp_enable`; otherwise seamlessly bypasses `mic_adc_pcm` so the wireless mic TX audio path never drops on accessory disconnect or fault (`// ASSUMPTION:` document 1-clk registered bypass/mux behavior).
2. **Accessory `DETECT` & Fail-Safe Isolation:**
   - `aux_pwr_enable` (if present for active capsule/preamp) and `lvds_tx_valid` deassert immediately on `!ext_port_enable`, `!accessory_detect`, or `aux_fault`, latching `port_isolated` until `fault_clear` (with `aux_fault == 0`).
   - Sticky isolation on `crc_ok` peer frames whose `PROTOCOL_VERSION` or `REQ_CAP_MASK` mismatches.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/lex_mic_endpoint.sv`
2. `tb/tb_lex_mic_endpoint.sv`
3. `tb/lex_mic_endpoint.mk`
4. `tb/test_lex_mic_endpoint_rtl.py`
   - Self-checking cocotb testbench verifying:
     - **T1 (Reset & Default Isolated Bypass):** On reset (`port_isolated == 1`), `lvds_tx_valid == 0`, `aux_pwr_enable == 0`, and `mic_tx_out_pcm` passes `mic_adc_pcm` undisturbed.
     - **T2 (Bit-Exact `LEX v1` Handshake & External DSP Return):** Clear isolation with `accessory_detect == 1`, exchange `LEX v1` frames (`ENDPOINT_TYPE = 2`) bit-exact against `tools/budget_lvds_expansion.py::pack_frame()` / `unpack_frame()`, assert `link_up == 1`, and verify `ext_dsp_pcm` routes to `mic_tx_out_pcm` when `ext_dsp_enable == 1`.
     - **T3 (Fault / Version-Mismatch Isolation & Seamless Mic Fallback):** Inject `aux_fault` and a `crc_ok` version-mismatch frame; verify `aux_pwr_enable` drops immediately, `port_isolated` latches `1`, and `mic_tx_out_pcm` falls back cleanly to internal `mic_adc_pcm` with zero dropped samples.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Tag any assumption not fixed by `budget_lvds_expansion.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end of your response:
  ```powershell
  make -C tb -f lex_mic_endpoint.mk
  ```
