# Qwen Task 12 — RF Front-End Linearity, Blocker/IMD3 Desense & `D6` PA ACLR Budget Model (Area 1)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate datasheet specs, measured ACLR values, or test results—only report numbers computed from documented equations and clearly flag all placeholder RF front-end assumptions with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 1: RF Front-End Linearity, Selectivity & Oscillator Impairment** — currently has **zero** modeling tool in the repo or in any open PR `#33`–`#44`), `params/link_budget.yaml`, `params/system_requirements.yaml`, and `spec/sections/e-verification.adoc` (`M3-RF-1`, `D6`):

- OFDM DSP cannot recover signals clipped or intermodulated in the analog front end.
- `M3-RF-1` bench testing needs a concrete analytical budget linking:
  - Receiver noise floor (`dl_noise_floor_dbm = -99.5 dBm` @ `6.90 MHz`, `ul_noise_floor_dbm = -108.2 dBm` @ `0.9375 MHz`, `NF = 6.1 dB`),
  - LNA / SAW / AD936x cascade **NF**, **Gain**, **IIP3**, and **P1dB** overload limits,
  - **Strong nearby transmitters** (adjacent-channel / out-of-band blockers, 2-tone **IMD3** falling on-channel, and co-located `2.4 GHz` `+20 dBm` EIRP control mesh),
  - **Adjacent-channel selectivity (ACS)** & blocker rejection required so receiver desense stays `<= 1.0 dB` (`m3_desense_max_db = 1.0 dB`) and combined **effective SINR** stays above `dl_req_esn0_deff5_db = 27.4 dB` (10-pair) / `dl_req_esn0_deff6_db = 24.1 dB` (8-pair),
  - **`D6` PA ACLR / spectral-mask headroom** at `IMDA TS SRD Issue 1 Rev 3` power limits (`27d: 614–698 MHz <= 50 mW ERP / +19.15 dBm EIRP`, `27a: 470–534 MHz <= 50 mW ERP`, `534–614 MHz <= 10 mW ERP`).
- Exact **SINR accounting** (`eco/BACKLOG.adoc` Area 3) must reproduce `LINK-05` (`30.2 dB` at `-33 dB` SR-1 NMSE gate) and `LINK-12` (`33.3 dB` with `-51.5 dB` DFT CP-windowed smoother) when blocker/IMD3 noise is zero.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/params/link_budget.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/system_requirements.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml` (`active_sc_dl`, `scs`, `tv_channel_mhz`, `occupied_bw_mhz`, `ul_occupied_bw_mhz`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml` (`m3_desense_max_db`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/reconciliation.yaml` (`LINK-01` through `LINK-21`)
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Guiding Principle + Area 1 + Area 3)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:**
> - `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`
> - Do NOT invent measured AD9361/AD9364/SAW datasheet values without explicitly tagging them `# ASSUMPTION:` (placeholder profiles for bench planning).

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) RF front-end linearity, blocker/IMD3 desense, and `D6` PA ACLR budget model + unit test suite** that:

1. **Implements exact Friis NF & cascade IIP3 / P1dB math:**
   - Ordered stage chain (e.g., `Antenna/Switch -> SAW/BPF -> LNA -> Attenuator/AGC -> AD936x Mixer/RX`).
   - Supports arbitrary user-supplied JSON stage profiles plus 2–3 clearly labeled `# ASSUMPTION:` placeholder profiles (`baseline_eval`, `saw_protected`, `high_linearity_lna`).
   - Computes total gain (dB), cascade NF (dB), cascade IIP3 (dBm), cascade P1dB (dBm, `IIP3 - 9.6 dB` default or explicit per-stage), thermal noise floor over DL `6.90 MHz` and UL `0.9375 MHz` occupied BW, and SFDR (dB).
2. **Evaluates realistic interference / blocker scenarios (Area 1):**
   - **2-tone IMD3:** given two equal-power blockers at `f_b` each (dBm at antenna port), compute input-referred IMD3 product power `P_IMD3 = 3 * P_blocker - 2 * IIP3_cascade` (with optional front-end filter attenuation `A_filt` before the nonlinear stage), resulting noise-floor rise (desense, dB), and **maximum tolerable blocker power** for `<= 1.0 dB` desense (`m3_desense_max_db`).
   - **P1dB / AGC compression:** compute headroom to input P1dB for strong nearby transmitters (in-band wireless mic at `1 m` / `2 m` / `5 m` via FSPL, out-of-band DTT/LTE tower, and co-located `2.4 GHz` `+20 dBm` EIRP mesh with explicit isolation sweep `20..60 dB`).
   - **Reciprocal mixing / ACS check:** given a blocker offset (`±8 MHz`, `±16 MHz`, `±24 MHz`) and assumed filter/LO rejection, report required ACS (dB) to hold desense `<= 1.0 dB`.
3. **Couples directly to WMAS effective SINR accounting (`LINK-05` / `LINK-12`):**
   - Extends `1/SINR = 1/SNR_thermal + EVM^2 + NMSE_est + 1/SIR_IMD3 + 1/SIR_ACS` so users see physical RF SNR (`42.4 dB`), thermal+IMD3 desense (dB), and effective SINR ceiling simultaneously.
   - Verifies **exact parity** with zero blockers: `LINK-05 = 30.2 dB` (`-33 dB` SR-1 gate) and `LINK-12 = 33.3 dB` (`-51.5 dB` DFT smoother).
   - Flags `PASS` / `FAIL` against `dl_req_esn0_deff5_db` (`27.4 dB`, 10-pair) and `dl_req_esn0_deff6_db` (`24.1 dB`, 8-pair).
4. **`D6` PA ACLR & IMDA sub-band power-limit checker:**
   - Checks output power compliance across IMDA TS SRD Issue 1 Rev 3 bands (`27a: 470–534 MHz <= 50 mW ERP`, `534–614 MHz <= 10 mW ERP`, `27d: 614–698 MHz <= 50 mW ERP / +19.15 dBm EIRP`).
   - Computes required PA output back-off (OBO) from OFDM PAPR (`~9–11 dB` `# ASSUMPTION:` sweep) and adjacent-channel leakage power ratio (ACLR) margin against a configurable mask threshold (default placeholder clearly tagged `# ASSUMPTION:` pending ETSI EN 300 422-1 / `D6` bench measurement).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/budget_rf_linearity.py`
   - Clean CLI (`--profile {all,baseline_eval,saw_protected,high_linearity_lna}`, `--profile-json`, `--desense-limit-db`, `--fail-on-violation`, `--out-json`, `--out-csv`).
   - Zero silent YAML fallbacks: read live values from `params/{link_budget,system_requirements,phy_numerology,verif_gates}.yaml` (handling `{value: X, ...}` flow dicts cleanly) and print `fallback_count`.
2. `reference/tests/test_budget_rf_linearity.py` (using Python `unittest`)
   - Tests:
     - Friis NF formula verified against hand-calculated 2-stage and 3-stage examples.
     - Cascade IIP3 formula verified against hand-calculated 2-stage and 3-stage examples.
     - 2-tone IMD3 slope check (`+1 dB` blocker -> `+3 dB` IMD3 product; solving for `1.0 dB` desense limit matches direct forward evaluation).
     - Exact zero-blocker parity with `LINK-05` (`30.2 dB`) and `LINK-12` (`33.3 dB`).
     - IMDA sub-band power limit checker (`650 MHz` @ `+17 dBm ERP` PASS; `580 MHz` @ `+17 dBm ERP` FAIL; `650 MHz` @ `+18 dBm ERP` FAIL).
     - `--profile-json` round-trip test.
     - Zero YAML fallback count (`fallback_count == 0`).

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml`).
2. **Assumptions:** Every non-repo RF component value (LNA NF/IIP3, SAW loss/rejection, AD936x NF/IIP3, OFDM PAPR, ACLR mask placeholder) MUST be tagged `# ASSUMPTION:` and clearly labeled as a placeholder for `M3-RF-1` bench calibration.
3. **No fabricated results:** State clearly what you actually ran vs. what still needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch (`#33`–`#44`). Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/budget_rf_linearity.py reference/tests/test_budget_rf_linearity.py
   python -m unittest reference/tests/test_budget_rf_linearity.py -v
   python tools/budget_rf_linearity.py --profile all --out-json build/rf_linearity.json --out-csv build/rf_linearity.csv
   ```
