# Qwen Task 15 — Open Third-Party LVDS Expansion Protocol, `Artix-7 35T` Pin/Power/Coex Budget & Frame Serializer (Area 6)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate FPGA pin counts, battery currents, or test results—only report numbers computed by your code, and clearly tag all non-repo hardware/IC estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 6: Open Third-Party LVDS Expansion Ports on All FPGAs — Post-M2 / Hardware & Dev Kit**) and `spec/sections/a-system.adoc` §2:

- **All three FPGAs in the WMAS system** SHALL expose LVDS expansion ports open to third-party developers with a development kit:
  1. **1U Base Station (`Zynq-7020`):** Extends the planned `96 kHz` LVDS TDM bridge (`Area 4`) into a documented, open third-party LVDS interface.
  2. **IEM RX Beltpack (`Artix-7 35T`):** Exposes an open LVDS port (e.g., external spatial/binaural DSP, custom DACs, telemetry/recording, accessory modules).
  3. **Handheld Mic TX (`Artix-7 35T`):** Exposes an open LVDS port (e.g., external capsules/preamps, custom DSP, diagnostic capture).
- **Architectural constraints from `eco/BACKLOG.adoc` Area 6:**
  - **Protocol-first boundary:** Versioned link protocol (clocking, framing, protocol version, device/capability ID, CRC protection) rather than exposing raw FPGA pinouts.
  - **Electrical isolation & protection:** Dedicated LVDS buffers/drivers and ESD protection at every external connector.
  - **Three open pre-PCB gates:**
    1. `Artix-7 35T` I/O bank & `LVDS_25` HR pair budget alongside `AD9364`, `ES9038Q2M` / `PCM1865`, `SKY13351`, and `nRF52840`.
    2. Battery & RF coexistence on stage endpoints (`3,500 mAh` `18650` cell budget + LVDS emissions vs. UHF `614–694 MHz` & `2.4 GHz` antennas).
    3. Exposed interface contract (`48 kHz` / `96 kHz` audio TDM, `tdd_phase[3:0]` / `40.000 MHz` sync, telemetry/CSI) + dev kit validation.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Area 4 + Area 6)
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/a-system.adoc` (§2 Architecture, §6.1 Clocking)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml` (`f_s`, `audio_fs_hz`, `superframe_us`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_ctrl_ta.yaml` (`tdd_phase_bits`, `frame_counter_bits`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml` (`ctrl_crc_poly`, `ctrl_crc_init`)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:**
> - `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`
> - Every non-repo hardware parameter (Xilinx `XC7A35T` package I/O counts, `AD9364`/`ES9038Q2M`/`PCM1865` pin counts, LVDS driver `mW` per pair, `18650` nominal voltage/runtime baseline) MUST be tagged `# ASSUMPTION:`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) LVDS expansion protocol model, `Artix-7 35T` / `Zynq-7020` pin & power budget checker, and deterministic frame serializer/deserializer + unit test suite** that:

1. **Defines & implements a versioned LVDS Expansion Frame Serializer/Deserializer:**
   - **Link clock & TDM geometry:** supports `48 kHz` and `96 kHz` audio modes locked to `40.000 MHz` (`clock_ref_hz`) or `9.600 MHz` (`f_s`), with `48 kHz` = `200` `f_s` clocks/sample (`PHY-07`) and `96 kHz` = `100` `f_s` clocks/sample.
   - **Frame header & fields:** sync preamble, `protocol_version` (`4`-bit), `endpoint_type` (`Base / IEM_RX / Mic_TX`), `capability_mask` (`16`-bit), `tdd_phase[3:0]` (`tdd_phase_bits = 4`), `frame_counter` (`frame_counter_bits = 24`), `24`-bit stereo/mono PCM audio slots (`48/96 kHz`), optional telemetry/CSI payload, and **CRC-16-CCITT** (`0x1021`, init `0xFFFF`, matching `params/ctrl_plane.yaml`!).
   - **Bit-rate & lane-count calculator:** computes aggregate serialized Mbps, required LVDS data lanes (`1, 2, 4` lanes) at a target LVDS line rate (e.g., `96 / 192 / 384 Mbps`), and serialization latency (`us`) vs. `total_iem_fast` (`2.16 ms`) / `limit_ms` (`3.00 ms`).
   - **Round-trip pack/unpack + CRC error-injection check:** verifies bit-exact serialization, deserialization, and 1-bit/burst CRC-16 detection.
2. **Evaluates Pre-PCB Gate 1 — `Artix-7 35T` & `Zynq-7020` I/O Bank & Pin Budget:**
   - Models `XC7A35T` (`# ASSUMPTION:` e.g., `FTG256` `170` user I/O / `CSG325` `150` user I/O, HR bank `LVDS_25` differential pair limits) and `XC7Z020` (`CLG400`/`CLG484`).
   - Tallies existing committed pins (`AD9364` CMOS/LVDS data+ctrl, `ES9038Q2M` I2S/I2C or `PCM1865` I2S/SPI, `SKY13351` RF switch, `nRF52840` UART/SPI/coex `mesh_tx_enable`) vs. proposed LVDS expansion pairs (`CLK`, `SYNC/FRAME`, `TX_DATA[0..N-1]`, `RX_DATA[0..N-1]`, `DETECT/FAULT`) + external LVDS buffer/ESD isolation boundary.
   - Reports remaining spare single-ended & differential pairs and flags `PASS` / `FAIL` if any bank/package overflows.
3. **Evaluates Pre-PCB Gate 2 — Battery (`3,500 mAh` `18650`) & RF Coexistence Harmonics:**
   - Computes incremental LVDS driver/buffer + isolator power (`mW`, `# ASSUMPTION:` configurable per-lane `TIA/EIA-644` `3.5 mA` @ `2.5 V` + buffer quiescent) and resulting runtime delta on a `3,500 mAh` (`~12.6 Wh` `# ASSUMPTION:`) `18650` cell.
   - Checks LVDS bit-clock harmonics (`k * f_lvds_clk` and `k * (f_lvds_clk / 2)` NRZ fundamental) against the UHF band (`470–694 MHz`, specifically `614–694 MHz`) and `2.4 GHz` ISM (`2400–2483.5 MHz`) to flag risky LVDS clock frequencies that land inside active UHF or `2.4 GHz` channels!

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/budget_lvds_expansion.py`
   - Clean CLI (`--target {all,base_zynq7020,iem_artix35t,mic_artix35t}`, `--audio-fs {48000,96000}`, `--lanes {1,2,4}`, `--out-json`, `--out-csv`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_budget_lvds_expansion.py` (using Python `unittest`)
   - Tests:
     - Frame serializer/deserializer bit-exact round-trip (`48 kHz` and `96 kHz`, preserving `tdd_phase[3:0]`, `frame_counter`, `protocol_version`, `capability_mask`, and `24`-bit audio samples).
     - CRC-16-CCITT (`0x1021`, init `0xFFFF`) parity and single-bit corruption detection.
     - `Artix-7 35T` (`IEM_RX` and `Mic_TX`) and `Zynq-7020` pin/pair budget accounting (`spare_diff_pairs >= 0` check, plus overflow detection test).
     - Harmonic coexistence checker (flags an LVDS clock whose harmonic lands in `614–694 MHz` or `2400–2483.5 MHz`, passes a clean harmonic-avoiding clock).
     - Battery runtime delta sanity check (`power_with_lvds_mw > power_base_mw`, `runtime_with_lvds_h < runtime_base_h`).
     - Zero YAML fallback count (`fallback_count == 0`).

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml`).
2. **Assumptions:** Every non-repo FPGA pin count, IC power number, LVDS driver current, and battery voltage MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/budget_lvds_expansion.py reference/tests/test_budget_lvds_expansion.py
   python -m unittest reference/tests/test_budget_lvds_expansion.py -v
   python tools/budget_lvds_expansion.py --target all --audio-fs 96000 --lanes 2 --out-json build/lvds_expansion.json --out-csv build/lvds_expansion.csv
   ```
