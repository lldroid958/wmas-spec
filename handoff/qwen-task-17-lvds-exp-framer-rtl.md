# Qwen Task 17 — LVDS Expansion LEX v1 Framer / Deframer RTL (Area 6)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `handoff/README.md` Section 2 (**Optional follow-on RTL / ECO work — Area 6**) and PR #52 (`tools/budget_lvds_expansion.py`):

- Task 15 (`tools/budget_lvds_expansion.py`) defined the **LEX v1** ("LVDS Expansion") versioned frame protocol for all three WMAS FPGAs (`Zynq-7020` base station, `Artix-7 35T` IEM RX beltpack, `Artix-7 35T` Mic TX handheld), reusing `params/ctrl_plane.yaml` CRC-16-CCITT-FALSE (`0x1021`, init `0xFFFF`).
- The next step is the **synthesizable SystemVerilog framer & deframer RTL + cocotb testbench** matching `tools/budget_lvds_expansion.py` bit-for-bit and reusing `rtl/ctrl_crc16.sv`.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/budget_lvds_expansion.py` (**bit-exact LEX v1 golden target**)
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/tests/test_budget_lvds_expansion.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_crc16.sv` (reuse this module — **do NOT duplicate a second CRC engine**)
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_sc_pack.sv` & `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_sc_unpack.sv` (match repo `ctrl_crc16` wrapper & SV style)
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/ctrl_sc.mk` & `https://github.com/lldroid958/wmas-spec/blob/main/tb/test_ctrl_sc_rtl.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `rtl/ctrl_crc16.sv`, or `reference/vectors/*.json`.

---

## 2. Exact Bit-Exact Target (`tools/budget_lvds_expansion.py`)

Your RTL must match the **LEX v1** frame pack/unpack functions in `tools/budget_lvds_expansion.py` **bit-for-bit**:

1. **Frame layout & field widths:**
   - Match the exact preamble, `protocol_version` (`4`-bit), `endpoint_type`, `capability_mask` (`16`-bit), `tdd_phase` (`4`-bit), `frame_counter` (`24`-bit), `24`-bit PCM audio slots (`2` channels stereo by default), optional telemetry/CSI bytes (configurable fixed/parameterized length `TELEM_BYTES`, default `0` or `4` bytes—check `budget_lvds_expansion.py` default), and **CRC-16-CCITT-FALSE** (`poly 0x1021`, `init 0xFFFF`, `xorout 0x0000`, MSB-first).
   - **Check `tools/budget_lvds_expansion.py` directly** for exact bit ordering, byte/MSB order, and exact CRC coverage (preamble excluded vs. included!). `tools/budget_lvds_expansion.py` wins on every bit position.
2. **Framer (`rtl/lvds_exp_framer.sv`):**
   - Instantiates `rtl/ctrl_crc16.sv` directly (no duplicate CRC logic).
   - Accepts header fields (`protocol_version`, `endpoint_type`, `capability_mask`, `tdd_phase`, `frame_counter`), `24`-bit audio samples (`ch0`, `ch1`), and optional telemetry payload on `start` pulse.
   - Outputs serialized `1`-bit (or `N`-lane, parameterized `LANES = 1, 2`) frame stream + `frame_sync` / `out_valid` + `busy` flag (or packed frame word + serial shift output, matching `budget_lvds_expansion.py` bit order).
3. **Deframer (`rtl/lvds_exp_deframer.sv`):**
   - Instantiates `rtl/ctrl_crc16.sv` directly (no duplicate CRC logic).
   - Synchronizes to the LEX v1 preamble on incoming serial data, extracts all header fields, audio samples, telemetry, `rx_crc`, `calc_crc`, and asserts `crc_ok` + `frame_valid` pulse.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/lvds_exp_framer.sv`
2. `rtl/lvds_exp_deframer.sv`
3. `tb/tb_lvds_exp_top.sv`
4. `tb/lvds_exp.mk`
5. `tb/test_lvds_exp_rtl.py`
   - Self-checking cocotb testbench comparing **bit-for-bit** against `tools/budget_lvds_expansion.py`:
     - **T1 (Known vectors):** Pack nominal `base_zynq7020`, `iem_artix35t`, and `mic_artix35t` frames in `lvds_exp_framer` -> bit-exact match with `tools/budget_lvds_expansion.py`.
     - **T2 (Loopback):** `lvds_exp_framer -> lvds_exp_deframer` (including preamble search with leading idle/garbage bits) recovers all fields and `24`-bit audio samples with `crc_ok == 1`.
     - **T3 (CRC error detection):** Flip 1 bit in header, audio, telemetry, or CRC -> `crc_ok == 0` while `frame_valid` still pulses.
     - **T4 (Randomized fuzz):** `100+` random frames across `tdd_phase = 0..15`, `frame_counter`, and `24`-bit signed audio matching Python bit-for-bit.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them).
- Do not modify `rtl/ctrl_crc16.sv`.
- Tag any interface/lane-muxing assumption not fixed by `budget_lvds_expansion.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end:
  ```powershell
  make -C tb -f lvds_exp.mk
  ```
