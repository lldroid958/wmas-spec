# Qwen Task 16 — Synchronous 96 kHz / 48 kHz 47-Tap Half-Band Bridge RTL (Area 4)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable SystemVerilog + cocotb testbench files** in your response. **Every file, lint check, and simulation result will be executed and verified locally in this repository with Icarus Verilog 12 + cocotb** before anything is accepted or merged. Do **not** fabricate simulation outputs—only report results if you actually ran Icarus/cocotb, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `handoff/README.md` Section 2 (**Optional follow-on RTL / ECO work — Area 4**) and `eco/BACKLOG.adoc` (**Area 4: Synchronous 96 kHz / 48 kHz Zynq FPGA Bridge**):

- PR #45 merged the bit-exact Python fixed-point reference model `reference/wmas_ref/halfband_96k.py` (`47`-tap symmetric half-band FIR, `Q1.19` default `RECOMMENDED_FRAC = 19`, `24`-bit signed audio, GAP-1 round half-away-from-zero + saturation).
- The next step is the **synthesizable SystemVerilog RTL + cocotb testbench** implementing the decimator (`96 kHz -> 48 kHz`) and interpolator (`48 kHz -> 96 kHz`) cores bit-for-bit against `HalfBandDecim2` and `HalfBandInterp2`.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/halfband_96k.py` (**bit-exact golden target**)
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/tests/test_halfband_96k.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ctrl_sc_pack.sv` (match repo SV style & `default_nettype` guards)
- `https://github.com/lldroid958/wmas-spec/blob/main/tb/ctrl_sc.mk` & `https://github.com/lldroid958/wmas-spec/blob/main/tb/test_ctrl_sc_rtl.py` (match repo cocotb TB conventions)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `freeze/`, `reference/`, or `reference/vectors/*.json`.

---

## 2. Exact Bit-Exact Target (`reference/wmas_ref/halfband_96k.py`)

Your RTL must match `HalfBandDecim2` and `HalfBandInterp2` with `q = quantize_coeffs(design_halfband_47(beta=9.2), frac_bits=19)` **bit-for-bit**:

1. **Symmetric 47-tap `Q1.19` coefficients (`AUDIO_BITS = 24`, `FRAC_BITS = 19`):**
   - `N_TAPS = 47`, `CENTER = 23`, `q[23] = 2**18 = 262144` (`0.5` in `Q1.19`).
   - Even offsets from center (`2, 4, ..., 22`) are `0`.
   - `12` unique symmetric pairs `q[0], q[2], ..., q[22]` (`20`-bit signed `Q1.19`), mirrored at `q[46-k]`.
   - Use `emit_sv_coeffs(...)` or embed the exact `12` `Q1.19` pair constants from `halfband_96k.py` (cross-checked in cocotb at runtime).
2. **GAP-1 rounding + saturation (`_round_sat`):**
   - Round half-away-from-zero: `mag = (|acc| + (1 << (shift - 1))) >> shift`, `y = (acc < 0) ? -mag : mag`.
   - Saturate to signed `24`-bit `[-8388608, +8388607]`.
   - Decimator uses `shift = 19` (`FRAC_BITS`); interpolator even branch uses `shift = 18` (`FRAC_BITS - 1`), odd branch outputs `x[m - 11]` directly with zero rounding.
3. **Decimator (`hb96k_decim2.sv`):**
   - Accepts `24`-bit signed `in_sample` on `in_valid` pulse (`96 kHz` rate).
   - Emits `24`-bit signed `out_sample` + `out_valid` pulse on **even** input sample indices (`n % 2 == 0`), matching `HalfBandDecim2.push()` (one-way group delay `23` samples @ `96 kHz`).
   - Uses pre-adder symmetry (`x[n-k] + x[n-(46-k)]`) for the `12` pairs + exact shift (`x[n-23] <<< 18`) for the center tap.
4. **Interpolator (`hb96k_interp2.sv`):**
   - Accepts `24`-bit signed `in_sample` on `in_valid` pulse (`48 kHz` rate).
   - Emits `out_even` (`24`-bit signed), `out_odd` (`24`-bit signed, exact delayed `x[m-11]`), and `out_valid` pulse matching `HalfBandInterp2.push()` (round-trip with `hb96k_decim2` = `46` samples @ `96 kHz`).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of:

1. `rtl/hb96k_decim2.sv`
2. `rtl/hb96k_interp2.sv`
3. `tb/tb_hb96k_top.sv`
4. `tb/hb96k.mk`
5. `tb/test_hb96k_rtl.py`
   - Self-checking cocotb testbench comparing **sample-by-sample** against `reference/wmas_ref/halfband_96k.py`:
     - **T1 (Impulse & step response):** Verify exact `47`-tap impulse response of `hb96k_decim2` and `hb96k_interp2`, and DC unity gain (`+1.0` / `-1.0` full-scale step steady-state).
     - **T2 (Round-trip group delay):** Loopback `hb96k_decim2 -> hb96k_interp2` on an impulse and verify exact `46`-sample (`@ 96 kHz`) round-trip peak position.
     - **T3 (GAP-1 rounding ties & saturation):** Directed `±0.5 LSB` tie cases (positive and negative) and full-scale `±8388607 / -8388608` saturation boundary vectors.
     - **T4 (Randomized fuzz):** `200+` random `24`-bit samples (including `48`-sample `500 us` frame boundaries) matching `HalfBandDecim2.push()` and `HalfBandInterp2.push()` bit-for-bit.

---

## 4. Strict Icarus Verilog 12 & Repo Rules

This repo simulates with **Icarus Verilog 12 (`iverilog -g2012`)**:
- Start every `.sv` file with `` `default_nettype none `` and end with `` `default_nettype wire ``.
- Synchronous, active-low `rst_n` (`always @(posedge clk) if (!rst_n) ...`).
- **Do NOT use unpacked array `localparam`s** (Icarus 12 rejects them; use `function`s or packed vectors).
- Avoid subtle `1`-bit literal sign-extension; size and cast signed operands explicitly (`$signed(...)`).
- Tag any interface/latency choice not fixed by `halfband_96k.py` with `// ASSUMPTION:`.
- Concurrency safety: depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
- Include the exact verification command at the end:
  ```powershell
  make -C tb -f hb96k.mk
  ```
