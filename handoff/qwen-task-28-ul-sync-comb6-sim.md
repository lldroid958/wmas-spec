# Qwen Task 28 — `UL-SYNC-COMB6` / `M2-PHY-1` Uplink Symbol-9 Comb-6 6-Mic Channel Estimator & Timing/CFO Sensitivity Simulator

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `spec/sections/e-verification.adoc` §1–2 (`UL-SYNC-COMB6` & `M2-PHY-1`):
> `UL-SYNC-COMB6`: "Verify 6-mic comb-6 ZC-90 pilots (30 tones/mic, {p_ul_sync_comb_spacing_khz} kHz spacing) under mandatory DCXO pre-lock (<= ±{p_cfo_dcxo_bound_df} df, << {p_cfo_steady_state_ppm} ppm) achieve two-ray multipath NMSE < {p_ul_sync_nmse_gate_db} dB and 0-sample timing error."
> `M2-PHY-1`: "...and `ul_sync_est` (Symbol 9 comb-6 unwrapped-phase channel estimator, `< {p_ul_sync_nmse_gate_db} dB` NMSE)."

On `main`, `reference/wmas_ref/zc_sync.py` implements UL Symbol 9 comb-6 ZC-90 generation and `rtl/ul_sync_est.sv` implements the M2 RTL estimator, while Task 27 (`tools/sim_dl_ch_est_cp_smoother.py`) covers the **downlink** ZC-184 + staggered pilot CP smoother. However, there is **no standalone Python simulator** in `tools/` for `UL-SYNC-COMB6` validating 6-mic simultaneous comb-6 FDMA separation, unwrapped-phase timing estimation, Van de Beek CP CFO estimation, and two-ray / exponential-PDP multipath NMSE `< ul_sync_nmse_gate_db` (`-20 dB`) across `±cfo_dcxo_bound_df` and `0..ta_max_samples` arrival offsets.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/zc_sync.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/rtl/ul_sync_est.sv`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_ctrl_ta.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/e-verification.adoc` (§1–2)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) `UL-SYNC-COMB6` simulator** (`tools/sim_ul_sync_comb6.py`) + unit tests (`reference/tests/test_sim_ul_sync_comb6.py`) that:

1. **Loads `params/*.yaml` with zero silent fallbacks (`fallback_count == 0`):**
   - Reads `n_fft`, `cp_samples`, `ul_zc_len`, `ul_comb`, `ul_sync_tones_per_mic`, `ul_sync_nmse_gate_db`, `cfo_dcxo_bound_df`, `ta_max_samples`, `ta_tracking_error_samples`, `ul_snr_db`, and `sample_rate_hz` (or `9.6e6` if derived from `phy_numerology.yaml` — check exact key names in `params/`) via `tools.params.load_params()`.
2. **Models Simultaneous 6-Mic Comb-6 Symbol 9 Reception:**
   - Generates Symbol 9 time-domain waveforms for all `6` mics (`m = 0..5`) using `zc_sync.py` (`b = 6j + m`, `m=0` skips DC bin `0`), each with independent fractional/integer timing offset `tau_m`, residual CFO `df_m` (within `±cfo_dcxo_bound_df`), and two-ray / exponential-PDP multipath (`# ASSUMPTION:` explicitly tagged).
   - Sums all 6 mics + AWGN at nominal `ul_snr_db` (`48.1 dB`) and stress SNR points.
3. **Implements & Verifies the `ul_sync_est` Estimator Pipeline:**
   - Per-mic `30`-tone LS channel estimate `H_hat[m, k]`, adjacent-tone unwrapped-phase timing estimate `tau_hat_m` (and quantized `ta_samples`), CP-correlator CFO estimate `cfo_hat_m`, and per-mic SNR estimate.
   - Verifies:
     - Two-ray multipath (`0..200 ns` delay) under DCXO pre-lock (`|df| <= cfo_dcxo_bound_df`) achieves `NMSE < ul_sync_nmse_gate_db` (`-20 dB`) and `|tau_hat - tau_true| <= ta_tracking_error_samples` (`0`-sample integer error at nominal SNR).
     - Adjacent-mic cross-talk / inter-carrier interference under excess CFO (`|df| > cfo_dcxo_bound_df`, `# ASSUMPTION:` stress case) degrades NMSE / triggers `FAIL`.
   - Emits `--out-json build/ul_sync_comb6_report.json` and `--out-md build/ul_sync_comb6_report.md`.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/sim_ul_sync_comb6.py`
   - Clean CLI (`--trials`, `--seed`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_sim_ul_sync_comb6.py` (using Python `unittest`)
   - Tests:
     - All 6 mics (`m=0..5`) achieve `NMSE < ul_sync_nmse_gate_db` (`-20 dB`) and `0`-sample integer timing error under two-ray multipath at nominal `ul_snr_db` and DCXO pre-lock (`|df| <= 0.02` df and `<= cfo_dcxo_bound_df`).
     - Timing offset sweep across `0..ta_max_samples` (`0..7` samples) tracks within `±ta_tracking_error_samples`.
     - Excess CFO stress (`|df| > cfo_dcxo_bound_df`) degrades orthogonality and raises NMSE above nominal.
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless via `tools.params`).
2. **Assumptions:** Every non-repo channel/SNR/CFO stress parameter MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/sim_ul_sync_comb6.py reference/tests/test_sim_ul_sync_comb6.py
   python -m unittest reference/tests/test_sim_ul_sync_comb6.py -v
   python tools/sim_ul_sync_comb6.py --trials 100 --seed 42 --out-json build/ul_sync_comb6_report.json --out-md build/ul_sync_comb6_report.md
   ```
