# Qwen Task 9 — Bands 1–3 ADPCM Stress, `C3` Sync-Reset Transient & `D5` Partial-Decode Quality Harness

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python code blocks** (plus your engineering findings and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate SQNR/NMSE numbers—only report numbers if you actually ran the code, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `spec/sections/e-verification.adoc` (`M1-COD-2`, `M1-COD-3`, `M2-COD-1 / M2-COD-2`) and `params/codec_adpcm.yaml`:

- The `M1-COD-2` verification report originally used a prototype block-DCT splitter; the full **`L=48` NPR CMFB filterbank + `alpha=1` Bands 1–3 ADPCM + `C3` 100-frame sync reset + `D5` partial-decode gating** pipeline is now implemented in `reference/wmas_ref/`.
- Key open/deferred audio-quality checks before subjective M2/M3 listening tests:
  - Quantifying **Bands 1–3 ADPCM error/relock transients** across `C3` synchronized periodic resets (`100` frames = `50 ms` = `600` subband samples @ `12 kHz`).
  - Verifying **zero-on-relock convergence** (`~5 ms` / `60` samples partial; `~43 ms` / `516` samples full @ `12 kHz`) under realistic worst-case audio stimuli (high-frequency chirps, drum transients, step impulse, broadband pink noise, near-full-scale multi-tone).
  - Measuring objective **NMSE / SNR improvement of `D5` partial decode** (`0.90 / 0.80 / 0.60` quality thresholds) vs. hard muting when burst RF frame erasures (`1, 2, 5, 10` consecutive frames) hit Bands 1–3 while Band 0 survives.

Before writing code, **read these files from the public repo**:
- `reference/wmas_ref/cmfb.py`
- `reference/wmas_ref/adpcm.py`
- `reference/wmas_ref/codec_decode.py`
- `reference/wmas_ref/tpdf_prng.py`
- `params/codec_adpcm.yaml`
- `params/codec_cmfb.yaml`
- `params/codec_decode.yaml`

> **Do NOT overlap with Tasks 1–8 or `m2/rtl-subband-codec` / `m2/rtl-plc`.**
> - Reuse the exact `reference/wmas_ref/` modules — do **not** re-implement CMFB or ADPCM from scratch.
> - Do NOT touch `spec/`, `params/`, `rtl/`, or `freeze/`.

---

## 2. Objective

Deliver a **pure-Python (stdlib + `numpy` only) objective audio-quality & stress harness** running real stimuli through the **normative `reference/wmas_ref/` pipeline**:

1. **Deterministic Stress Signal Suite (`48 kHz`, `24`-bit signed scale):**
   - `hf_chirp`: linear/log sweep across `6–22 kHz` (stresses Bands 1–3 predictor & stability triangle)
   - `transient_burst`: sparse high-crest impulses / snare-like attack (stresses Jayant step adaptation & `Delta_max`)
   - `pink_noise`: broadband `-3 dB/oct` noise at `-12 dBFS` RMS (checks steady-state perceptual balance & `GAP-9` `±1.0 * Delta` dither)
   - `multitone`: dense harmonic tone bank spanning `200 Hz..20 kHz`
   - `silence_low_level`: `-60 dBFS` sine (checks idle-tone / limit-cycle suppression under `GAP-9` dither)
2. **Three Stress Experiments:**
   - **Experiment A — Steady-State & `C3` Reset Transient:** Compare back-to-back with `C3` periodic reset (`100` frames) enabled vs. disabled. Measure peak error spike (dBFS), RMS error around the reset boundary (`±20` samples), and overall subband SQNR (dB).
   - **Experiment B — Erasure & Zero-on-Relock Convergence:** Inject packet loss bursts of `1`, `2`, `5`, and `10` consecutive frames (`0.5..5.0 ms`) and measure decoder-to-encoder tracking error decay at `5 ms` (`60` smp) and `43 ms` (`516` smp) @ `12 kHz`.
   - **Experiment C — `D5` Partial Decode vs. Hard Mute:** Sweep link quality metric across `[0.50, 0.60, 0.70, 0.80, 0.90, 0.95]` and measure objective NMSE/SNR gain of `D5` partial decode over muting Bands 1–3.
3. **Optional WAV export** (stdlib `wave` module only) for quick human listening checks during M2/M3!

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `tools/stress_adpcm_d5.py`
   - Reuses `reference/wmas_ref/{cmfb,adpcm,codec_decode,tpdf_prng}.py` directly.
   - CLI flags:
     - `--signal {hf_chirp,transient_burst,pink_noise,multitone,silence_low_level,all}`
     - `--experiment {reset,relock,d5,all}`
     - `--duration-ms` (default `250`)
     - `--seed`
     - `--out-csv` (optional)
     - `--wav-dir` (optional; saves reference/decoded/error WAVs using stdlib `wave` for listening)
     - `--quick` (`< 10 s`)
   - Outputs structured summary table covering `signal`, `band`, `sqnr_db`, `c3_peak_err_dbfs`, `relock_5ms_err_db`, `relock_43ms_err_db`, and `d5_gain_vs_mute_db`.
2. `reference/tests/test_stress_adpcm_d5.py` (using Python `unittest`)
   - Tests (`< 10 s`):
     - Every stress signal generator produces finite, non-clipping `24`-bit signed integer samples with exact requested length.
     - No-erasure `C3` reset test confirms encoder/decoder state stays strictly locked (zero drift after reset boundary).
     - Relock test confirms tracking error decays after an erasure burst (`err_43ms <= err_0ms`).
     - `D5` threshold test confirms partial-decode gating transitions at the exact `params/codec_adpcm.yaml` boundaries (`0.90 / 0.80 / 0.60`).
     - Determinism under fixed `--seed`.

---

## 4. Constraints & Repo Conventions

- **Use exact repo APIs:** Read the actual signatures in `reference/wmas_ref/cmfb.py`, `adpcm.py`, `codec_decode.py`, and `tpdf_prng.py` before writing calls. Do not guess function names!
- **Mark any assumption** (e.g., exact bit-allocation mapping for Bands 1–3, pink noise filter coeffs, error-window definition) with `# ASSUMPTION:`.
- **No `scipy` hard dependency:** stdlib + `numpy` only.
- **Include verification commands** at the end.
