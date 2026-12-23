# Qwen Task 27 — `M2-PHY-1` Beltpack DFT CP-Windowed Channel Smoother & Staggered Pilot Estimator

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `spec/sections/e-verification.adoc` §2 (`M2-PHY-1`):
> "beltpack DFT CP-windowed channel smoother (`[0..cp_samples-1]` support + Symbol 0 init + `+3`-bin staggered pilot refinement, NMSE `<= -24.0 dB` up to `250 ns` at `K=0 dB`)"

On `main`, `reference/wmas_ref/zc_sync.py` implements ZC-184 generation and acquisition, and `reference/wmas_ref/phy_alloc.py` implements the `+3`-bin staggered DL pilot schedule, **but there is no standalone `M2-PHY-1` / `SR-1` channel-estimation & DFT CP-smoother simulator** verifying the `<= dl_nmse_gate_db` (`-24.0 dB`) gate across `0..250 ns` RMS delay spread under `K = 0 dB` Rician/Rayleigh multipath.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/zc_sync.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/phy_alloc.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/e-verification.adoc` (§2)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) `M2-PHY-1` DL channel-estimation simulator** (`tools/sim_dl_ch_est_cp_smoother.py`) + unit tests (`reference/tests/test_sim_dl_ch_est_cp_smoother.py`) that:

1. **Loads `params/*.yaml` with zero silent fallbacks (`fallback_count == 0`):**
   - Reads `n_fft`, `cp_samples`, `zc_len`, `dl_pilot_stagger_step`, `dl_nmse_gate_db`, `dl_est_tau_rms_max_ns`, and sample rate (`9.600 MSPS`) from `params/`.
2. **Models the Two-Stage Beltpack Channel Estimator:**
   - **Stage 1 (Symbol 0 Init):** Estimates full-band frequency response across active bins `±1..±92` from Symbol 0 `ZC-184` (`zc_sync.py`) + DFT CP-windowing (`[0..cp_samples-1]` time-domain truncation, zeroing out-of-CP noise taps).
   - **Stage 2 (`+3`-Bin Staggered Pilot Refinement):** Tracks Symbols `1..8` using the `+3`-bin staggered pilot bins (`phy_alloc.py`), blending/updating the CP-windowed channel estimate across the frame.
   - **Channel Model:** Generates frequency-selective multipath taps (exponential PDP, `K = 0 dB` Rician/Rayleigh, `# ASSUMPTION:` explicitly tagged) across `tau_rms` in `[25, 100, 250, 500]` ns and high/nominal RF SNR (`30–42 dB`).
3. **Verifies `M2-PHY-1` / `SR-1` Gates & Emits Artifacts:**
   - Confirms CP-windowed smoothing improves NMSE vs. raw unsmoothed LS.
   - Confirms `tau_rms <= 250 ns` (`dl_est_tau_rms_max_ns`) at nominal SNR meets `NMSE <= dl_nmse_gate_db` (`-24.0 dB`), while excess delay spread beyond CP support (`# ASSUMPTION:` e.g. `tau_rms > 1000 ns` / ISI-exceeding-CP stress) triggers `FAIL`.
   - Emits `--out-json build/dl_ch_est_cp_smoother_report.json` and `--out-md build/dl_ch_est_cp_smoother_report.md`.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/sim_dl_ch_est_cp_smoother.py`
   - Clean CLI (`--trials`, `--seed`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_sim_dl_ch_est_cp_smoother.py` (using Python `unittest`)
   - Tests:
     - DFT CP-windowed smoothing reduces NMSE relative to raw unsmoothed LS on Symbol 0 ZC-184.
     - `tau_rms = 250 ns` at `K = 0 dB` meets `NMSE <= dl_nmse_gate_db` (`-24.0 dB`) with `+3`-bin staggered pilot refinement.
     - Excess delay spread exceeding CP support degrades NMSE above gate (`FAIL`).
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless via `tools.params`).
2. **Assumptions:** Every non-repo PDP/SNR/blending parameter MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/sim_dl_ch_est_cp_smoother.py reference/tests/test_sim_dl_ch_est_cp_smoother.py
   python -m unittest reference/tests/test_sim_dl_ch_est_cp_smoother.py -v
   python tools/sim_dl_ch_est_cp_smoother.py --trials 200 --seed 42 --out-json build/dl_ch_est_cp_smoother_report.json --out-md build/dl_ch_est_cp_smoother_report.md
   ```
