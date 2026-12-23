# Qwen Task 6 — Downlink `2x2` CDD / SFBC Transmit Diversity vs. Switched `D=1` Analysis & Simulator (Area 2)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python code blocks** (plus your engineering comparison notes and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate PER gains or diversity orders—only report numbers if you actually ran the code, and clearly mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 2: Downlink Diversity, Coding & Adaptive Resource Allocation**) and `spec/sections/e-verification.adoc` (**`M3-RF-1`**):

- Today, UL uses `2x2` MRC (`ul_rx_div_gain_db = 4.5 dB`), whereas DL relies on **switched beltpack RX diversity (`D=1`, `dl_rx_div_gain_db = 1.5 dB`)**.
- Because DL has weaker spatial diversity than UL, `eco/BACKLOG.adoc` and `B §8` list **base-station `2x2` CDD (Cyclic Delay Diversity) and `2x2` Alamouti SFBC (Space-Frequency Block Coding)** as pre-freeze trade options to raise effective diversity order `d_eff` against severe multipath fades and correlated shadowing across beltpack antennas.
- Exact WMAS DL OFDM grid (`params/phy_numerology.yaml` & `reference/wmas_ref/phy_alloc.py`):
  - `fft_n = 256`, `cp_samples = 20`, `scs = 37.5 kHz`, `active_sc_dl = 184`
  - `pilots_dl = 14` (`+2`-bin stagger per DL data symbol across `8` symbols)
  - `control_sc = 10`
  - `data_sc_dl = 160` -> `40` clusters of **`cluster_size_dl = 4` contiguous subcarriers** (exact multiple of `2` for Alamouti SFBC pairs inside every cluster!)
- Before writing code, **read these files from the public repo**:
  - `reference/wmas_ref/phy_alloc.py`
  - `params/phy_numerology.yaml`
  - `params/link_budget.yaml` (`dl_rx_div_gain_db`, `ul_rx_div_gain_db`, `dl_req_esn0_deff5_db`, `dl_req_esn0_deff6_db`, `dl_est_tau_rms_max_ns`)
  - `eco/BACKLOG.adoc` (Area 2)

> **Do NOT overlap with Tasks 1–5:**
> - Task 1 covers the **single-TX `D=1` baseline three-regime PER vs. RF SNR harness**.
> - This task specifically compares **`1x1` SISO / `1x2` switched `D=1` vs. `2x2` CDD vs. `2x2` Alamouti SFBC** at equal total TX EIRP (keeping Singapore IMDA `+19.15 dBm` EIRP / `+17 dBm` ERP total transmit power constant — `-3 dB` per TX antenna!).
> - Do NOT touch `spec/`, `params/`, `rtl/`, or `freeze/`.

---

## 2. Objective

Deliver a **pure-Python (stdlib + `numpy` only) OFDM transmit-diversity comparison simulator** mapped onto the exact WMAS `4`-SC cluster grid:

1. **Equal-Total-Power Transmit Modes:**
   - `siso`: `1` TX antenna, `1` RX antenna (baseline reference)
   - `switched_d1`: `1` TX antenna, `2` RX antennas with best-antenna selection per frame (models current `D=1` beltpack switched diversity; report correlation parameter `rho_rx`)
   - `cdd_2x1` / `cdd_2x2`: `2` TX antennas (`P/2` each) with cyclic delay `delta_tau` (default: sweep `delta_tau in {1, 2, 4}` samples and check **CP consumption** against `cp_samples = 20` and `200 ns` RMS delay spread!)
   - `sfbc_2x1` / `sfbc_2x2`: `2` TX antennas (`P/2` each) Alamouti pair-wise **inside each 4-SC cluster** (`(sc0, sc1)` and `(sc2, sc3)`), quantifying:
     - **Frequency-selectivity mismatch degradation** (`|H[sc0] - H[sc1]| != 0`) across RMS delay spreads `0 ns`, `50 ns`, `100 ns`, and `200 ns` (`dl_est_tau_rms_max_ns`)!
     - **Pilot overhead impact:** `2x` orthogonal pilots (e.g. FDM/CDM across TX0 & TX1) vs. shared-pilot CDD.
2. **Metrics Reported per Mode & Channel:**
   - Effective post-combining **SNR CDF** (`p10`, `p50`, `p90`, and **outage probability at threshold**)
   - Uncoded **16-QAM symbol/bit error rate** (fast, exact, deterministic — zero FEC confounding) across `Es/N0`
   - **Extracted empirical diversity slope** (`d_eff` proxy from high-SNR log-BER slope)
   - **SFBC inter-subcarrier leakage / non-orthogonality penalty (dB)** vs. `tau_rms`
   - **CDD CP-margin check:** `tau_max + delta_tau <= cp_samples` boolean flag

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `tools/compare_dl_tx_div.py`
   - Reuses `dl_partition`, `dl_assign_10pair`, `dl_assign_8pair` from `reference/wmas_ref/phy_alloc.py`.
   - CLI flags:
     - `--mode {siso,switched_d1,cdd,sfbc,all}`
     - `--rx-ant {1,2}`
     - `--tau-rms-ns` (default `100.0`; supports sweep `--tau-sweep 0,50,100,200`)
     - `--cdd-delay-samples` (default `2`)
     - `--rho-rx` (RX antenna correlation `0.0..1.0`, default `0.3`)
     - `--snr-min`, `--snr-max`, `--snr-step`
     - `--frames`, `--seed`
     - `--out-csv` (optional)
     - `--quick` (`< 10 s` smoke test)
   - Prints a crisp comparison table covering **effective SNR percentiles, uncoded 16-QAM BER, outage @ target, SFBC penalty vs `tau_rms`, and CDD CP-margin status**.
2. `reference/tests/test_compare_dl_tx_div.py` (using Python `unittest`)
   - Tests (`< 5 s`):
     - **Equal-power conservation:** total TX power for `2x` modes equals `1x` SISO within `1e-12`.
     - **Alamouti orthogonality on flat channel (`tau_rms = 0`):** exact zero inter-symbol interference between TX0 and TX1 symbols within each `(sc0, sc1)` cluster pair, and exact MRC-like SNR sum `(|h0|^2 + |h1|^2)/2`.
     - **Cluster alignment:** every WMAS DL cluster (`cluster_size_dl = 4`) partitions cleanly into `2` Alamouti pairs with no orphan subcarriers.
     - **Diversity benefit sanity:** under uncorrelated Rayleigh fading (`rho_rx = 0`, `tau_rms = 0`), `sfbc_2x1` achieves strictly lower high-SNR outage/BER than `siso`.
     - **SFBC frequency-selectivity check:** non-orthogonality error grows monotonically as `tau_rms` increases from `0 ns` to `200 ns`.
     - **Determinism under fixed `--seed`.**

---

## 4. Constraints & Repo Conventions

- **No silent approximations:** Tag assumptions (e.g. PDP tap spacing, RX correlation model, ideal vs estimated CSI for Alamouti) with `# ASSUMPTION:`.
- **No `scipy` hard dependency:** stdlib + `numpy` only.
- **Include verification commands** at the end so we can immediately run `unittest` and `--quick` here.
