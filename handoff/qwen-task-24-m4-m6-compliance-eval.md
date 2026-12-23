# Qwen Task 24 — `M4` / `M6` Live Link Matrix, `D2` Venue `B_c` Sounding & Regulatory Compliance Evaluator

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `spec/sections/e-verification.adoc` §5–6 (`M4` Hardware Bring-Up & `M6` WMAS Workbench) and `spec/sections/a-system.adoc` (`IMDA TS SRD`, `D2` venue `B_c`, `D4` UL power control, `RK-7` 4th-harmonic overlap):

- Existing tools cover RF PER vs. SNR (`sim_m3_per_snr.py`), PLL EVM (`budget_pll_evm.py`), RF linearity (`budget_rf_linearity.py`), `2.4 GHz` coexistence (`sim_coex_2p4ghz.py`), and `M5` mesh rendezvous (`sim_m5_mesh_rendezvous.py`).
- Still missing is an **`M4` / `M6` Workbench Telemetry & Compliance Evaluator** that ingests synthetic or bench-captured link-matrix telemetry (UHF channel, `B_c` coherence bandwidth / `tau_rms` delay spread, UL power-control slew `D4`, UL timing-advance tracking error, Regime 1/2/3 TDD turnaround, and `IMDA 27d` / `2.4 GHz` EIRP limits) and produces a pass/fail compliance matrix.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/params/system_requirements.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/link_budget.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_ctrl_ta.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/e-verification.adoc` (§5–6)
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/a-system.adoc`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) `M4`/`M6` compliance & venue-sounding evaluator** (`tools/eval_m4_m6_compliance.py`) + unit tests (`reference/tests/test_eval_m4_m6_compliance.py`) that:

1. **Loads `params/*.yaml` with zero silent fallbacks (`fallback_count == 0`):**
   - Reads `uhf_eirp_dbm`, `dl_est_tau_rms_max_ns`, `dl_nmse_gate_db`, `ul_pc_slew_db_per_s`, `ta_tracking_error_samples`, `turnaround_relock_us`, and regulatory/frequency bounds from `params/`.
2. **Evaluates `M4` & `M6` Gate Vectors (both nominal pass & injected violation scenarios):**
   - **`D2` Venue Sounding (`B_c` & `tau_rms`):** Computes `B_c ≈ 1 / (5 * tau_rms)` (`# ASSUMPTION:` classical 0.5-correlation approximation) and flags venues exceeding `dl_est_tau_rms_max_ns` (`250 ns`).
   - **`M4` Closed-Loop Control Gates:** Checks UL power-control slew (`>= ul_pc_slew_db_per_s`), UL TA tracking error (`<= ±ta_tracking_error_samples`), and Regime 1 TDD turnaround relock (`<= turnaround_relock_us`).
   - **Regulatory & `RK-7` Harmonic Guard:** Checks UHF EIRP (`<= uhf_eirp_dbm`), `2.4 GHz` mesh EIRP, and flags `614–620.875 MHz` channels whose 4th harmonic (`2456–2483.5 MHz`) overlaps `2.4 GHz` ISM (`RK-7` advisory).
   - **Live Link Matrix Summary:** Aggregates per-link pass/fail status across a simulated multi-beltpack/mic show (`--links`, default `16`).
3. **Emits structured artifacts:**
   - `--out-json build/m4_m6_compliance_report.json`
   - `--out-md build/m4_m6_compliance_report.md`

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/eval_m4_m6_compliance.py`
   - Clean CLI (`--links`, `--seed`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_eval_m4_m6_compliance.py` (using Python `unittest`)
   - Tests:
     - Nominal `M4`/`M6` show profile passes all `D2`, `D4`, `TA`, turnaround, and EIRP gates.
     - Injected `tau_rms > dl_est_tau_rms_max_ns`, slow UL PC slew, excess TA error, and EIRP over-limit each trigger explicit `FAIL` flags.
     - `614–620.875 MHz` UHF channels trigger the `RK-7` 4th-harmonic `2.4 GHz` overlap warning while `650 MHz` does not.
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless via `tools.params`).
2. **Assumptions:** Every non-repo formula or synthetic bench telemetry value MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Depend only on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/eval_m4_m6_compliance.py reference/tests/test_eval_m4_m6_compliance.py
   python -m unittest reference/tests/test_eval_m4_m6_compliance.py -v
   python tools/eval_m4_m6_compliance.py --links 16 --seed 42 --out-json build/m4_m6_compliance_report.json --out-md build/m4_m6_compliance_report.md
   ```
