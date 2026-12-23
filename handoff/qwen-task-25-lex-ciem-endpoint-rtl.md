# Qwen Task 25 — CIEM `LEX v1` Endpoint Wrapper & `5V` Aux-Power Interlock RTL (Area 6)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

On `main`, the `LEX v1` LVDS expansion framer/deframer (`rtl/lvds_exp_framer.sv`, `rtl/lvds_exp_deframer.sv`, PR #55) and the Area 6 `5V` aux power warning / CIEM `LEX v1` alignment (`eco/BACKLOG.adoc` Area 6) are established.
Still missing is a **stage-endpoint `LEX v1` wrapper (`rtl/lex_ciem_endpoint.sv`)** tailored for the IEM RX Beltpack (`ENDPOINT_TYPE=1`) and Handheld Mic TX (`ENDPOINT_TYPE=2`) `Artix-7 35T` FPGAs that:
- Instantiates `lvds_exp_framer` and `lvds_exp_deframer` directly (no duplicated CRC-16 or framing logic).
- Enforces the **Area 6 `5V` aux-power safety interlock** (`aux_5v_fault`, `aux_5v_enable`, `port_isolated`) so an over-current fault or protocol-version/capability mismatch isolates the external LVDS port while keeping internal `48 kHz` / `96 kHz` audio uninterrupted.
- Tracks link-ready / capability negotiation state against peer `LEX v1` frames.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_framer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/lvds_exp_deframer.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_crc16.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/budget_lvds_expansion.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/lvds_exp.mk`
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Area 6)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/lvds_exp_framer.sv`, `rtl/lvds_exp_deframer.sv`, `rtl/ctrl_crc16.sv`, or `reference/vectors/*.json`.

---

## 2. Architecture & Functional Requirements (`rtl/lex_ciem_endpoint.sv`)

1. **Direct Submodule Instantiation:**
   - Instantiate `lvds_exp_framer` and `lvds_exp_deframer` with parameterized `LANES` (`1, 2, 4`, default `1`), `TELEM_BYTES` (default `8`), `ENDPOINT_TYPE` (default `2'd1` IEM RX Beltpack), `PROTOCOL_VERSION` (default `4'd1`), and `CAPABILITY_MASK` (default `16'h0003`).
2. **`5V` Aux-Power & Port-Isolation Interlock:**
   - Inputs: `ext_port_enable`, `aux_5v_fault` (active-high fault from load switch / eFuse), `fault_clear`.
   - Outputs: `aux_5v_enable` (deasserted immediately on `aux_5v_fault` or `!ext_port_enable`), `port_isolated` (latched sticky until `fault_clear` when `aux_5v_fault == 1`), `link_up` (asserted once a valid `rx_crc_ok` frame with matching `PROTOCOL_VERSION` is received and `!port_isolated`).
   - When `port_isolated == 1`, gate `lvds_tx_valid` to `0` (`lvds_tx_data` forced idle `0`) and ignore incoming `lvds_rx_valid` while internal `audio_in_{l,r}` / `audio_bypass_{l,r}` continue undisturbed.
3. **Audio & Sync Interface:**
   - Accepts `audio_tx_{l,r}` (`24`-bit signed), `audio_tx_valid`, `tdd_phase[3:0]`, `frame_counter[23:0]`, and `telem_tx`.
   - Exposes `rx_frame_valid`, `rx_crc_ok`, `rx_version_ok`, `rx_audio_{l,r}`, `rx_tdd_phase`, `rx_frame_counter`, `rx_telem`, and `rx_peer_cap_mask`.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/lex_ciem_endpoint.sv`
2. `tb/tb_lex_ciem_endpoint.sv`
3. `tb/lex_ciem_endpoint.mk`
4. `tb/test_lex_ciem_endpoint_rtl.py`
   - Self-checking cocotb testbench comparing **bit-for-bit** against `tools/budget_lvds_expansion.py`:
     - **T1 (Normal Loopback & Capability Handshake):** Enable port, loop TX -> RX; verify `aux_5v_enable == 1`, `port_isolated == 0`, `link_up == 1`, `rx_crc_ok == 1`, and `lvds_tx_data` matches `pack_frame()` bit-for-bit.
     - **T2 (`5V` Aux-Power Fault Isolation & Recovery):** Pulse `aux_5v_fault = 1`; verify `aux_5v_enable == 0`, `port_isolated == 1`, `link_up == 0`, and `lvds_tx_valid == 0` even while `audio_tx_valid` pulses; then assert `fault_clear` and verify clean recovery.
     - **T3 (Protocol Version Mismatch):** Inject a valid-CRC frame with `PROTOCOL_VERSION != 1`; verify `rx_crc_ok == 1`, `rx_version_ok == 0`, and `link_up` remains `0`.
     - **T4 (CRC-16 Error Injection):** Flip 1 bit on `lvds_rx_data`; verify `rx_frame_valid == 1` and `rx_crc_ok == 0`.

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
  make -C tb -f lex_ciem_endpoint.mk
  ```
