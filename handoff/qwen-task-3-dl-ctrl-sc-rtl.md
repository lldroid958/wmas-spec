# Qwen Task 3 — M2 Control Plane DL Control SC Packer/Unpacker & Standby Selector (`M2-CTRL-1` Completion)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench code** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

Checking what is already merged on `main` and what is in progress on unmerged branches:
- **Already merged in `rtl/`:**
  - `rtl/ctrl_crc16.sv` — serial CRC-16-CCITT-FALSE engine (`poly 0x1021`, `init 0xFFFF`, `xorout 0x0000`, MSB-first)
  - `rtl/remap_fsm.sv` — autonomous remap EMA (`49/50`, `Q8.16`) + dwell/cooldown FSM
- **In progress on unmerged branches (DO NOT touch or duplicate):**
  - `m2/rtl-phy-sync` (DL ZC-184 correlator & UL comb-6 estimator)
  - `m2/rtl-plc` (Band 0 tiered PLC)
  - `m2/rtl-subband-codec` (Mode 0 subband codec wrapper)
- **Still MISSING for `M2-CTRL-1` (`spec/sections/e-verification.adoc` §2–3):**
  - **80-bit DL Control SC packetizer / depacketizer** wrapping `rtl/ctrl_crc16.sv`
  - **Standby-slot selector** enforcing `>= 16.0 MHz` separation from the primary slot (`select_standby_slot`)

Before writing any code, **read these files from the public repo**:
- `reference/wmas_ref/ctrl_plane.py` (bit-exact golden target)
- `reference/tests/test_ctrl_plane.py`
- `params/ctrl_plane.yaml`
- `rtl/ctrl_crc16.sv` (reuse this module — **do NOT duplicate a second CRC engine**)
- `rtl/codec_pack_tx.sv` / `rtl/codec_unpack_rx.sv` (match repo RTL coding style & handshake conventions)
- `tb/codec_pack.mk` / `tb/test_codec_pack_rtl.py` (match repo cocotb TB conventions)

---

## 2. Exact Bit-Exact Target (`reference/wmas_ref/ctrl_plane.py`)

Your RTL must match `reference/wmas_ref/ctrl_plane.py` **bit-for-bit**:

- **Total DL Control SC payload:** `80` bits (`10` control SCs x `8` DL data symbols x `2` bits/QPSK x `R=1/2`)
- **MSB-first transmission order (`D §2`):**
  1. `epoch` — `4` bits (`[79:76]`)
  2. `next_epoch` — `4` bits (`[75:72]`)
  3. `activation_delta` — `12` bits (`[71:60]`)
  4. `map_id` — `4` bits (`[59:56]`)
  5. `reserved` — `34` bits (`[55:22]`, normally transmitted `0`)
  6. `crc16` — `16` bits (`[21:6]`, CRC-16-CCITT-FALSE computed over the `58` covered bits `[79:22]`)
  7. `tail` — `6` bits (`[5:0]`, zero tail bits for convolutional FEC termination)
- **Check exact `pack` / `unpack` field widths and CRC coverage against `reference/wmas_ref/ctrl_plane.py`!** If `ctrl_plane.py` places `reserved` or `tail` differently from the summary above, **`ctrl_plane.py` wins**.
- **Standby slot selector:** Match `select_standby_slot` in `reference/wmas_ref/ctrl_plane.py`:
  - Minimum separation `REMAP_STANDBY_MIN_SEP_MHZ = 16.0 MHz` from the primary slot center frequency.
  - Deterministic tie-breaking identical to `ctrl_plane.py` (check the Python code directly).

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of:

1. `rtl/ctrl_sc_pack.sv`
   - Instantiates `ctrl_crc16` directly (no duplicate CRC logic).
   - Accepts `(epoch[3:0], next_epoch[3:0], activation_delta[11:0], map_id[3:0], reserved[33:0])` on `start` pulse.
   - Outputs packed `80`-bit frame `payload[79:0]` + `valid` pulse (and `busy` flag).
   - Explicitly forces tail bits to `6'd0`.
2. `rtl/ctrl_sc_unpack.sv`
   - Instantiates `ctrl_crc16` directly (no duplicate CRC logic).
   - Accepts `80`-bit `payload[79:0]` on `start` pulse.
   - Outputs decoded header fields, `reserved[33:0]`, `rx_crc[15:0]`, `calc_crc[15:0]`, `crc_ok`, `tail_zero_ok`, and `valid` pulse.
3. `rtl/ctrl_standby_sel.sv`
   - Purely combinational or single-cycle registered module (state which) matching `select_standby_slot` for a fixed-size candidate table (e.g. parameter `MAX_CANDS = 8` or `16`).
   - Enforces `|cand_freq_khz - primary_freq_khz| >= 16000` (using integer kHz or MHz scaled cleanly so no floating point is used).
   - Outputs `sel_idx`, `sel_valid` (`0` if no candidate meets the `16.0 MHz` separation gate).
4. `tb/tb_ctrl_sc_top.sv` + `tb/ctrl_sc.mk` + `tb/test_ctrl_sc_rtl.py`
   - Self-checking cocotb testbench comparing **cycle-by-cycle / frame-by-frame** against `reference/wmas_ref/ctrl_plane.py`:
     - **T1:** Known header vectors (including all-zero, max-value, alternating bits) pack -> match `pack_dl_control(...)` bit-for-bit.
     - **T2:** Loopback `ctrl_sc_pack -> ctrl_sc_unpack` recovers exact fields with `crc_ok == 1` and `tail_zero_ok == 1`.
     - **T3:** Single-bit flip in each of the 4 regions (`header`, `reserved`, `crc16`, `tail`) -> `crc_ok == 0` for header/reserved/crc flips, `tail_zero_ok == 0` for tail flips.
     - **T4:** Randomized fuzz (`200+` random frames) matching `pack_dl_control` / `unpack_dl_control`.
     - **T5:** `ctrl_standby_sel` matches `select_standby_slot` on nominal, boundary (`15.999` vs `16.000 MHz`), tie-break, and no-valid-candidate cases.

---

## 4. Strict Icarus Verilog 12 Compatibility Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**. Follow these rules strictly (learned from PR #31/#32):

- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- **Synchronous, active-low `rst_n`** (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them; use packed vectors or `function`s).
- **Avoid subtle signed 1-bit literal sign-extension** (always size and cast explicitly).
- Mark any interface/timing choice not fixed by prose with `// ASSUMPTION:`.
- Do not modify `rtl/ctrl_crc16.sv`.
- Include the exact verification command (`make -C tb -f ctrl_sc.mk` or similar) at the end.
