# Qwen Task 1 — Three-Condition PER vs. Physical RF Input SNR Simulation Harness (`M3-RF-1` / Area 3)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus your assumptions and expected output format) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate benchmark or simulation outputs—only report numbers if you actually ran the code, and clearly label them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 3: Experimental Validation & SINR Accounting**) and `spec/sections/e-verification.adoc` (**`M3-RF-1`**):

- The WMAS DL link budget (`params/reconciliation.yaml`, `LINK-01..LINK-21`) distinguishes:
  - **Physical RF input SNR (thermal nominal at 50 m):** `42.4 dB` (`dl_snr_nominal_db`)
  - **Combined RF/PHY EVM floor:** `-34.0 dB` (`dl_evm_floor_db`)
  - **DFT CP-windowed channel estimation NMSE (200 ns, K = 0 dB):** `dl_est_nmse_200ns_k0_db` (ceiling **effective SINR** = `33.3 dB`, `dl_sinr_dft_ceiling_db`)
  - **SR-1 gate NMSE:** `dl_nmse_gate_db` (gate **effective SINR** = `30.2 dB`, `dl_sinr_sr1_gate_db`)
- Before writing any code, **read these files from the public repo**:
  - `params/link_budget.yaml`
  - `params/phy_numerology.yaml`
  - `params/bit_budget.yaml`
  - `params/reconciliation.yaml` (lines 137–158, `LINK-01..LINK-21`)
  - `reference/wmas_ref/phy_alloc.py`
  - `reference/wmas_ref/zc_sync.py`
  - `eco/BACKLOG.adoc` (Area 2 & Area 3)

> **Do NOT modify or duplicate:**
> - `rtl/` or any `m2/rtl-*` branch (`m2/rtl-phy-sync`, `m2/rtl-plc`, `m2/rtl-subband-codec`)
> - `spec/`, `params/`, `freeze/`, or `reference/vectors/*.json`

---

## 2. Objective

Deliver a **pure-Python, deterministic, seeded simulation harness** that measures **Downlink Packet Error Rate (PER) vs. physical RF input SNR** under three isolated channel regimes, while explicitly tracking and reporting **effective SINR** alongside **physical RF SNR**.

### Three Isolated Regimes (Required)
1. **Regime 1 — AWGN only:**
   - Flat channel, thermal AWGN sweep.
   - Include optional toggle for the `-34.0 dB` EVM impairment floor so users can see the thermal-only curve vs. the hardware-limited curve.
2. **Regime 2 — Frequency-selective multipath:**
   - Exponentially decaying multipath channel with configurable RMS delay spread up to `dl_est_tau_rms_max_ns` (`200 ns`, Rician `K = 0 dB`).
   - Compare ideal CSI vs. DFT CP-windowed estimator (`reference/wmas_ref/zc_sync.py` conventions, `[0..cp_samples-1]` support + `+2`-bin staggered pilots across the 8 DL data symbols).
3. **Regime 3 — Multipath + moving body shadowing:**
   - Combine Regime 2 with time-varying body shadowing parameterized around `dl_body_loss_db` (state your shadowing model—e.g. correlated log-normal or two-state Markov fading—as an explicit `ASSUMPTION`).

### Operating Modes to Compare
- **10-pair `R=3/4` 16-QAM** (`clusters_per_pair_10 = 4`, `128` data subcarriers per frame -> `384` info bits, `0` spare bits)
- **8-pair `R=2/3` 16-QAM** (`clusters_per_pair_8 = 5`, `160` data subcarriers per frame -> `426` info bits, `42` spare bits, using `PREREQ-1` rotation from `reference/wmas_ref/phy_alloc.py`)

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files** (standard library + `numpy` only; note if `scipy` is avoided so it runs cleanly anywhere):

1. `tools/sim_m3_per_snr.py` (or `reference/sim_m3_per_snr.py` — state your path clearly)
   - Reads parameters directly from `params/*.yaml` (using `tools/params.py` if available, with no silently hard-coded magic numbers diverging from `params/`).
   - CLI flags:
     - `--regime {awgn,multipath,multipath_shadow,all}`
     - `--mode {10pair,8pair,both}`
     - `--snr-min`, `--snr-max`, `--snr-step` (physical RF input SNR in dB)
     - `--frames` (number of Monte Carlo superframes per SNR point)
     - `--seed` (deterministic PRNG seed)
     - `--out-csv` (optional path to write results CSV)
     - `--evm-floor-db` (default from `params/link_budget.yaml`)
     - `--quick` (fast smoke-test preset that finishes in < 10 s locally)
   - Outputs per SNR point:
     - `regime`, `mode`, `rf_snr_db`, `eff_sinr_db`, `est_nmse_db`, `ber`, `per`, `frames_run`, `frame_errors`
   - Clearly separates **physical RF SNR** from **effective SINR** (`1/SINR = 1/SNR_thermal + 10^(EVM_dB/10) + NMSE_est`) in both stdout summary and CSV columns.
   - Clearly marks any modeling approximation (e.g., soft-LLR K=7 Viterbi proxy vs. exact punctured K=7 Viterbi, interleaver structure, shadowing correlation time) with `# ASSUMPTION:` comments.
2. `reference/tests/test_sim_m3_per_snr.py` (using Python `unittest`)
   - Fast unit tests (< 5 s total) verifying:
     - Effective SINR helper reproduces `LINK-05` (`30.2 dB` @ SR-1 gate) and `LINK-12` (`33.3 dB` @ DFT ceiling) within `0.1 dB`.
     - Determinism: identical `--seed` produces identical PER/BER results.
     - Monotonicity sanity: higher SNR does not catastrophically increase PER; 8-pair `R=2/3` requires less SNR than 10-pair `R=3/4` at high error rates.
     - Zero-noise sanity: at very high SNR with ideal CSI and no EVM floor, `0` frame errors.
     - Output CSV schema matches documented columns.

---

## 4. Constraints & Repo Conventions

- **No silent approximations:** Label every model choice not fixed in `spec/` with `# ASSUMPTION:`.
- **Use exact repo APIs:** Reuse `dl_assign_10pair`, `dl_assign_8pair`, `dl_partition` from `reference/wmas_ref/phy_alloc.py` (do not re-implement rotation formulas incorrectly).
- **One clear summary table at the end:** Include the exact command(s) we should run to verify your code locally (e.g. `python -m unittest ...` and `python ... --quick`).
