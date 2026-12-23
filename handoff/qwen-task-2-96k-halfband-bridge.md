# Qwen Task 2 — Synchronous 47-Tap Half-Band FIR Bridge (`96 kHz <-> 48 kHz`) Fixed-Point Design & Reference Model (Area 4)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus your design notes and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate filter plots, stopband measurements, or test results—only report numbers if you actually ran the code, and label them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 4: Synchronous 96 kHz / 48 kHz Zynq FPGA Bridge & Three-Tier Host Architecture**) and `reports/WMAS-NOTE-96K-BRIDGE.adoc`:

- The WMAS RF physical layer and hybrid sub-band codec stay strictly at **`48.000 kHz`** (`24` samples per `500.00 us` TDD superframe).
- To interface with a `96.000 kHz` Artix-7 dry-path FPGA + Merging VAD Premium / LiveProfessor host, the Zynq-7020 adds a **synchronous `2:1` decimator (DL) and `1:2` interpolator (UL)** using a linear-phase symmetric **`47`-tap half-band FIR filter**:
  - **Filter length:** `N = 47` taps (`M = 46`, center tap index `23`)
  - **Stopband attenuation target:** `> 80 dB`
  - **Zero-valued odd offsets from center:** only `12` unique non-zero symmetric tap pairs (`12` `DSP48E1` MACs per output sample)
  - **Deterministic group delay:**
    - One-way: `(47 - 1) / (2 * 96,000 Hz) = 23 / 96,000 = 239.583 us` (`0.240 ms`)
    - Round-trip: `479.167 us` (`0.479 ms`)
  - **Zero clock-slip alignment:** `9.600 MSPS / 96 kHz = 100` exact clocks per audio sample; `48` samples @ `96 kHz` = `500.00 us` exact, aligned to `tdd_phase[3:0] == 0` with zero ASRC.

Before writing any code, **read these files from the public repo**:
- `reports/WMAS-NOTE-96K-BRIDGE.adoc`
- `eco/BACKLOG.adoc` (Area 4)
- `params/phy_numerology.yaml` (`f_s`, `audio_fs_hz`, `superframe_samples`, `frames_per_s`)
- `params/latency_budget.yaml`

> **Do NOT modify or duplicate:**
> - `rtl/` or any `m2/rtl-*` branch
> - `spec/`, `params/`, `freeze/`, or `reference/vectors/*.json`
> - Do NOT propose moving the RF PHY or codec off `48 kHz`.

---

## 2. Objective

Deliver a **pure-Python fixed-point reference model, coefficient quantization study, and comprehensive unit test suite** for the synchronous `47`-tap half-band FIR bridge (`96 kHz -> 48 kHz` decimator + `48 kHz -> 96 kHz` interpolator), confirming:

1. **Floating-point prototype design:**
   - Windowed-sinc (e.g. Kaiser) and/or Parks-McClellan (remez, if `scipy` is optional/available—prefer pure `numpy` Kaiser with clear fallback so it runs without extra deps!).
   - Verify exact half-band symmetry:
     - `h[23] == 0.5` (exact center tap)
     - Every even offset `k != 0` from center (`h[23 ± 2m]`, `m = 1..11`) is identically `0.0` (forcing the exact half-band property).
     - `sum(h) == 1.0` (unity DC gain for decimator; `2x` gain compensation for `1:2` zero-stuffing interpolator).
   - Measure and report: passband edge (in kHz, target `>= 20.0 kHz` flat), passband ripple (dB), transition width, stopband edge, worst-case stopband attenuation (dB, target `> 80 dB`).
2. **Fixed-point coefficient quantization study:**
   - Sweep coefficient fractional widths: `Q1.15`, `Q1.17`, `Q1.19`, `Q1.23` (or signed 16/18/20/24-bit).
   - Report the minimum bit width that preserves `> 80 dB` stopband attenuation and keeps passband ripple within `±0.01 dB` (or state exact achieved values).
   - Specify **accumulator bit width** for `24`-bit signed audio input (`ms_input_bits = 24`) with worst-case growth / guard bits so overflow is mathematically impossible.
   - Specify **rounding and saturation** behavior (match repository convention: round half-away-from-zero per `GAP-1`, saturate cleanly to `[-2^23, 2^23 - 1]`).
3. **Round-trip (`96k -> 48k -> 96k`) & TDD alignment verification:**
   - Impulse response test proving exact one-way delay = `23` samples @ `96 kHz` (`239.583 us`) and round-trip delay = `46` samples @ `96 kHz` (`479.167 us`).
   - Full-scale multi-tone / sine sweep (`20 Hz..20 kHz`) SQNR and THD+N sanity check in both float and fixed-point.
   - Alias-rejection test (`28 kHz..48 kHz` tone injected at `96 kHz` -> confirm attenuation `> 80 dB` after `2:1` decimation).
   - TDD frame-boundary counter verification: `48` samples @ `96 kHz` <-> `24` samples @ `48 kHz` <-> `4800` samples @ `9.600 MSPS` with zero drift/slip over `2000` frames (`1.0 s`).

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `reference/wmas_ref/halfband_96k.py`
   - Pure `numpy` (or stdlib + `numpy`) implementation:
     - `design_halfband_47(beta=...) -> np.ndarray` (float64 taps, exact half-band zeros forced)
     - `quantize_coeffs(h, frac_bits) -> np.ndarray` (int64 fixed-point taps + exact non-zero unique symmetric pair extractor for `12` MACs)
     - `HalfBandDecim2` (bit-exact stateful streaming `96 kHz -> 48 kHz`, `2:1`)
     - `HalfBandInterp2` (bit-exact stateful streaming `48 kHz -> 96 kHz`, `1:2` with `2x` gain compensation)
     - `analyze_response(h, fs=96000.0)` returning passband ripple, stopband attenuation, DC gain, group delay, and MAC count.
     - Optional helper `emit_sv_coeffs(q_taps, frac_bits)` returning a clean SystemVerilog `localparam`/`function` snippet (Icarus Verilog 12 compatible: **no unpacked array localparams**).
2. `reference/tests/test_halfband_96k.py` (using Python `unittest`)
   - Tests:
     - Tap count `== 47`, exact half-band zero property, symmetric pairs `== 12` (11 non-zero outer pairs + center tap `0.5`).
     - Stopband attenuation `> 80 dB` (float and recommended fixed-point width).
     - Impulse delay == `23` samples @ `96 kHz` one-way, `46` samples round-trip.
     - Zero-slip frame alignment over `2000` TDD frames (`48 @ 96k == 24 @ 48k == 4800 @ 9.6M`).
     - Alias rejection test and DC/passband gain test.
     - Quantization sweep test checking that each width reported in your table runs cleanly.

---

## 4. Constraints & Repo Conventions

- **Clearly label assumptions** (e.g. Kaiser `beta`, passband edge definition `20 kHz` vs `22 kHz`, rounding mode) with `# ASSUMPTION:`.
- **Keep dependencies minimal:** Python stdlib + `numpy` only (no hard dependency on `scipy`).
- **Include verification commands** at the end so we can immediately drop in both files and run `python -m unittest reference/tests/test_halfband_96k.py` here.
