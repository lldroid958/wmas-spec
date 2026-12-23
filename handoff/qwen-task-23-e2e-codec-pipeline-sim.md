# Qwen Task 23 — End-to-End Subband Codec Pipeline (`CMFB` + `BFP` + `ADPCM` + `D5`) & `M2-COD-1/2` Gate Simulator

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

On `main`, the individual normative codec stages are implemented in `reference/wmas_ref/`:
- `cmfb.py` (`L=48` 4-band CMFB analysis/synthesis, `0.979 ms` group delay, `NPR < -70 dB`)
- `band0_bfp.py` & `tpdf_prng.py` (16-bit Band 0 BFP + `xorshift32` TPDF dither + `GAP-1` rounding)
- `adpcm.py` (Bands 1–3 ADPCM with `C1` Jayant tables, `C2` 1-bit mid-rise, `C3` 200-frame sync reset, `GAP-9` full-LSB dither)
- `codec_pack.py` & `codec_decode.py` (bit packing, Band 0 CRC-8 `C4` safety gating, `D5` partial-decode thresholds `Q1/Q2/Q3`, hard clipper)

However, `M1-COD-2` in `spec/sections/e-verification.adoc` §1 notes that the original M1 report used a prototype block-DCT splitter, whereas `M2-COD-1 / M2-COD-2` require verifying the **full end-to-end 48 kHz stereo audio -> `L=48` CMFB -> BFP+ADPCM -> bit-pack -> band-erasure channel -> `codec_decode` -> `L=48` CMFB synthesis -> hard-limiter** pipeline against `params/sqnr_baseline.csv` and `params/verif_gates.yaml`.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/cmfb.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/band0_bfp.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/adpcm.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/codec_pack.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/codec_decode.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/sqnr_baseline.csv`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/bit_budget.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) end-to-end codec pipeline & verification harness** (`tools/sim_e2e_codec_pipeline.py`) + unit tests (`reference/tests/test_sim_e2e_codec_pipeline.py`) that:

1. **Loads `params/*.yaml` and `params/sqnr_baseline.csv` with zero silent fallbacks (`fallback_count == 0`).**
2. **Runs the true `L=48` CMFB + BFP + ADPCM + Pack/Decode + Hard-Clipper chain** using `reference/wmas_ref/` directly (no reimplementation of codec math):
   - **Test A (Tone & Multi-Sine SQNR Sweep):** Sweeps Band 0 and wideband frequencies (`100 Hz`–`20 kHz`) across `400`+ frames (`200+ ms`), measures delay-aligned SQNR (accounting for `L=48` CMFB group delay), and checks against `sqnr_requirement_db` (`>= 80 dB` Band 0) and `params/sqnr_baseline.csv`.
   - **Test B (`C3` 200-Frame Sync-Reset Continuity):** Runs across `>= 450` frames (`> 2` `C3` sync-reset boundaries) and verifies glitch-free resynchronization after an injected mid-stream packet loss.
   - **Test C (`C4` Band 0 CRC-8 & `D5` Partial-Decode Erasures):** Injects Band 0 CRC errors and Bands 1–3 erasures (`Q1/Q2/Q3` thresholds), verifying zero hard-clipper overshoot (`<= 2^23 - 1` / `[-1.0, +1.0)`), Band 0 concealment, and `D5` partial-decode NMSE improvement.
   - **Test D (Full-Scale `2^24` Peak & Saturation Check):** Exercises `GAP-4` positive full-scale clamping without wraparound.
3. **Emits structured artifacts:**
   - `--out-json build/e2e_codec_report.json`
   - `--out-md build/e2e_codec_report.md`

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/sim_e2e_codec_pipeline.py`
   - Clean CLI (`--frames`, `--seed`, `--out-json`, `--out-md`).
   - Zero silent YAML/CSV fallbacks (`fallback_count == 0`).
2. `reference/tests/test_sim_e2e_codec_pipeline.py` (using Python `unittest`)
   - Tests:
     - End-to-end `L=48` CMFB + Band 0 BFP achieves `>= sqnr_requirement_db` on `1 kHz` sine after group-delay alignment.
     - `C3` 200-frame sync-reset recovers cleanly after an injected frame loss.
     - `C4` Band 0 CRC error injection triggers Band 0 concealment and zero hard-clipper overshoot.
     - `D5` partial decode (`Q1/Q2/Q3`) lowers reconstruction NMSE vs. full erasure.
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless via `tools.params`).
2. **Assumptions:** Any non-repo stimulus amplitude, erasure schedule, or NMSE threshold MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/sim_e2e_codec_pipeline.py reference/tests/test_sim_e2e_codec_pipeline.py
   python -m unittest reference/tests/test_sim_e2e_codec_pipeline.py -v
   python tools/sim_e2e_codec_pipeline.py --frames 450 --seed 42 --out-json build/e2e_codec_report.json --out-md build/e2e_codec_report.md
   ```
