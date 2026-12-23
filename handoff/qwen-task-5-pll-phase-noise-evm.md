# Qwen Task 5 — `M3-CLK-1` Option A/B Jitter-Cleaning PLL Phase-Noise → EVM & Residual CFO Budget Model (Area 1 / `RK-8`)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python code blocks** (plus your engineering analysis and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate datasheet curves or measured lab values—clearly label example phase-noise profiles as `# ASSUMPTION: illustrative profile` until bench measurements replace them.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 1: Oscillator Residual CFO & Phase Noise** & **Area 5: Cross-Project Master Clock Tree**) and `spec/sections/e-verification.adoc` (**`M3-CLK-1`**):

- WMAS requires a **Single Clock Master**:
  - **Option A:** Base station acts as IEEE 1588 PTPv2 GM (clean local `40.000 MHz` XO).
  - **Option B:** Venue PTP GM + `2500/3` fractional-N PLL + **mandatory jitter-cleaning PLL/VCXO** ahead of AD9361 `CLKIN` -> `40.000 MHz`.
- Key repo parameters (`params/phy_numerology.yaml`, `params/link_budget.yaml`, `params/reconciliation.yaml`):
  - `clock_ref_hz = 40_000_000 Hz` (`audio_fs_hz * pll_ratio`)
  - `f_s = 9_600_000 Hz`, `scs = 37_500 Hz`, `fft_n = 256`
  - `dl_evm_floor_db = -34.0 dB` (combined TX/RX EVM budget)
  - `dl_snr_nominal_db = 42.4 dB` (thermal nominal @ 50 m)
  - `dl_est_nmse_200ns_k0_db = -51.5 dB` (DFT smoother) -> `dl_sinr_dft_ceiling_db = 33.3 dB`
  - `dl_nmse_gate_db = -33.0 dB` (SR-1 gate) -> `dl_sinr_sr1_gate_db = 30.2 dB`
  - `cfo_steady_state_ppm = 0.01 ppm`
  - UHF carrier band: `614–698 MHz` (use `650 MHz` nominal from `params/link_budget.yaml` `dl_fspl_50m_db` note, and allow CLI override)
- Before writing code, **read these files from the public repo**:
  - `params/link_budget.yaml`
  - `params/phy_numerology.yaml`
  - `params/reconciliation.yaml` (`CLK-01..CLK-06`, `LINK-05`, `LINK-12`)
  - `eco/BACKLOG.adoc` (Area 1 & Area 5)

> **Do NOT overlap with Tasks 1–4:**
> - Pure phase-noise / jitter / clock-tree EVM budget tool.
> - Do NOT touch `spec/`, `params/`, `rtl/`, or `freeze/`.

---

## 2. Objective

Deliver a **pure-Python (stdlib + `numpy` only) phase-noise PSD integration & EVM/SINR budget model** that links `CLKIN` / LO phase noise directly to WMAS OFDM EVM floor (`-34.0 dB`) and effective SINR (`33.3 dB` ceiling / `30.2 dB` SR-1 gate):

1. **Piecewise-Linear SSB Phase-Noise Profile Integration (`L(f)` in `dBc/Hz`):**
   - Integrate `L(f)` log-linearly over `[f_low, f_high]` (e.g. `10 Hz..10 MHz` and OFDM-relevant `scs/100..f_s/2` split: Common Phase Error `CPE` below symbol rate vs. Inter-Carrier Interference `ICI` above symbol rate).
   - Output:
     - Integrated RMS phase error `phi_rms_rad` and `phi_rms_deg`
     - Integrated RMS time jitter `t_jitter_fs` at `f_ref = 40 MHz` and scaled to `f_carrier = 650 MHz` (`20*log10(f_carrier / f_ref)` = `+24.2 dB` ideal PLL multiplication noise floor)
     - Residual EVM floor contribution from LO phase noise: `EVM_pn_dB ≈ 20 * log10(phi_rms_rad)` (plus separate **CPE-removed ICI-only EVM** when pilot-based CPE tracking is active!)
2. **Option A vs. Option B (No Cleaner vs. With Jitter Cleaner) Comparison:**
   - Include 3 clearly labeled **illustrative** profiles (`# ASSUMPTION: illustrative, replace with M3-CLK-1 bench sweeps`):
     - `option_a_clean_xo`: low-phase-noise local 40 MHz oscillator
     - `option_b_raw_fracn`: venue PTP + fractional-N PLL without jitter cleaner (demonstrating how broadband/spur noise threatens `-34.0 dB` EVM)
     - `option_b_cleaned`: Option B with narrow-loop jitter-cleaning VCXO (e.g. `10–50 Hz` loop BW blending PTP wander + clean VCXO high-offset floor)
3. **Combined EVM & Effective SINR Margin Budget:**
   - Given other EVM terms (TX PA nonlinearity, ADC/DAC quantization, I/Q imbalance, LO phase noise), compute combined `EVM_total_dB`.
   - Plug into the exact `LINK-05` / `LINK-12` formula:
     `SINR_eff = -10 * log10(10^(-SNR_thermal/10) + 10^(EVM_total/10) + 10^(NMSE_est/10))`
   - Solve for the **maximum allowable LO phase noise RMS degrees / jitter fs** such that `EVM_pn` consumes no more than a configurable fraction (e.g. `25%` or `50%`) of the `-34.0 dB` EVM budget.
4. **Residual CFO Check:**
   - Compute frequency offset in Hz and fraction of `scs` (`37.5 kHz`) at `650 MHz` for `cfo_steady_state_ppm` (`0.01 ppm`), `cfo_dcxo_bound_df` (`0.25 df`), and `cfo_acq_bound_df` (`0.50 df`).

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `tools/budget_pll_evm.py`
   - CLI flags:
     - `--carrier-mhz` (default `650.0`)
     - `--profile {option_a,option_b_raw,option_b_cleaned,all}`
     - `--profile-json` (optional user-supplied bench measurement JSON `[[offset_hz, dbc_hz], ...]`)
     - `--evm-share` (default `0.25` — max fraction of `-34.0 dB` EVM variance allowed for phase noise)
     - `--out-json` (optional)
   - Reads WMAS parameters directly from `params/*.yaml` (no magic numbers diverging from repo).
2. `reference/tests/test_budget_pll_evm.py` (using Python `unittest`)
   - Tests (`< 3 s`):
     - Analytic white/flat phase-noise sanity check: flat `-100 dBc/Hz` over `10 kHz` bandwidth gives exact known `phi_rms_rad = sqrt(2 * 10^(-10) * 10^4)` within `1e-4`.
     - Carrier frequency scaling check: `40 MHz -> 650 MHz` increases SSB phase noise by exact `20 * log10(650/40)` dB.
     - SINR formula check reproduces `LINK-05` (`30.2 dB`) and `LINK-12` (`33.3 dB`) within `0.1 dB`.
     - Budget check: `option_b_cleaned` outperforms `option_b_raw` on integrated RMS jitter and ICI-only EVM.
     - JSON loader round-trip check.

---

## 4. Constraints & Repo Conventions

- **No fabricated datasheet numbers:** Tag every built-in profile as `# ASSUMPTION: illustrative profile for budgeting — replace with M3-CLK-1 bench data`.
- **No `scipy` hard dependency:** stdlib + `numpy` only.
- **Include verification commands** at the end so we can immediately run `unittest` and the CLI report here.
