# Qwen Task 22 — Unified `ctrl_plane_top` RTL (Remap FSM + Standby Selector + DL Control SC Packer/Unpacker)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

On `main`, the individual M2 Control Plane (`D §1–6`, `M2-CTRL-1`) RTL building blocks are already merged:
- `rtl/remap_fsm.sv` (EMA quality monitor, dwell & cooldown FSM)
- `rtl/ctrl_standby_sel.sv` (standby slot selector with `>= 2.0 MHz` separation)
- `rtl/ctrl_sc_pack.sv` (`28`-bit DL Control SC packer + CRC-16)
- `rtl/ctrl_sc_unpack.sv` (`28`-bit DL Control SC unpacker + CRC-16 check)
- `rtl/ctrl_crc16.sv`

Still missing is a **unified `ctrl_plane_top.sv` subsystem wrapper** that integrates `remap_fsm`, `ctrl_standby_sel`, `ctrl_sc_pack` (Base Station TX path), and `ctrl_sc_unpack` (Beltpack RX path) behind a clean frame-tick / superframe interface—and verifies bit-exact conformance against `reference/wmas_ref/ctrl_plane.py` (`M2-CTRL-1`).

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/remap_fsm.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_standby_sel.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_sc_pack.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_sc_unpack.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_crc16.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/ctrl_plane.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/ctrl_sc.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/remap_fsm.sv`, `rtl/ctrl_standby_sel.sv`, `rtl/ctrl_sc_pack.sv`, `rtl/ctrl_sc_unpack.sv`, `rtl/ctrl_crc16.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/ctrl_plane_top.sv`)

Instantiate the existing RTL modules directly (do **not** duplicate CRC-16, EMA, or standby-selection logic):

1. **TX Control Decision & Packing Path (Base Station):**
   - Accepts per-frame link quality metric + `frame_tick` strobe, active channel/slot state, standby candidate bitmap/metrics, `remap_enable`, and `frame_seq` / `epoch` inputs.
   - Instantiates `remap_fsm` and `ctrl_standby_sel` so that when `remap_fsm` triggers a remap event, the selected standby slot (`>= 2.0 MHz` separation) and updated control fields feed `ctrl_sc_pack` to emit the packed `28`-bit payload + `16`-bit CRC (`44`-bit DL Control SC frame, matching `ctrl_sc_pack.sv` port widths exactly).
   - Exposes `tx_sc_bits`, `tx_sc_valid`, `remap_triggered`, `selected_standby_slot`, and `fsm_state` / `cooldown_active` observability ports.
2. **RX Control Unpacking & Validation Path (Endpoint):**
   - Accepts `rx_sc_bits` and `rx_sc_valid`, instantiates `ctrl_sc_unpack`, and exposes `rx_payload_valid`, `rx_crc_ok`, and decoded control fields matching `ctrl_sc_unpack.sv`.
3. **Parameterization & Assumptions:**
   - Expose clean top-level parameters matching the sub-modules (`// ASSUMPTION:` document any tie-off or handshake glue between `remap_fsm`, `ctrl_standby_sel`, and `ctrl_sc_pack` that is not fixed by `ctrl_plane.py`).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/ctrl_plane_top.sv`
2. `tb/tb_ctrl_plane_top.sv`
3. `tb/ctrl_plane_top.mk`
4. `tb/test_ctrl_plane_top_rtl.py`
   - Self-checking cocotb testbench comparing **bit-for-bit** against `reference/wmas_ref/ctrl_plane.py`:
     - **T1 (Nominal Hold & TX/RX Loopback):** Drive high-quality frames; verify `remap_fsm` holds, `ctrl_sc_pack -> ctrl_sc_unpack` loopback yields `rx_crc_ok == 1` and bit-exact payload match against `ctrl_plane.py`.
     - **T2 (Degraded Link Remap Trigger + Standby Selection):** Inject degraded quality frames exceeding dwell threshold; verify `remap_triggered` fires on the exact frame matching `RemapStateMachine`, `ctrl_standby_sel` picks the exact `select_standby_slot()` index (`>= 2.0 MHz` separation), and `tx_sc_bits` carries the new slot.
     - **T3 (Cooldown Enforcement):** Immediately inject another degraded burst during cooldown; verify `remap_triggered` is suppressed until cooldown expires.
     - **T4 (CRC-16 Error Injection):** Flip 1 bit on `rx_sc_bits`; verify `rx_payload_valid == 1` and `rx_crc_ok == 0`.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Tag any glue/handshake assumption not fixed by `ctrl_plane.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end of your response:
  ```powershell
  make -C tb -f ctrl_plane_top.mk
  ```
