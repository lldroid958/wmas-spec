# Qwen Task 14 — Cross-Project `spec.lock` Manifest, UL/DL Latency Reconciliation & `RK-7` 4th-Harmonic Venue Planner (Area 5 + GAP-5)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate checksums, latency numbers, or test results—only report values computed by your code, and clearly label any unexecuted outputs as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 5: Cross-Project Coexistence & System-Wide Integration**) and `GAP-5` (`params/reconciliation.yaml` `LAT-16`):

Four sister projects (`Quad-Link` Hybrid RF Video, `mixer-control`, `diy-aes67-mixer`, and `wmas-spec`) share numeric budgets and RF/clock constraints, with three concrete integration gaps currently open:

1. **Pinned cross-project `spec.lock` (GAP):** No shared `spec.lock` manifest currently pins all four projects to a single WMAS parameter snapshot (`tools/export_json.py` produces `build/export/params.json` with `params_sha256`, but there is no cross-project lockfile generator/verifier that extracts and hashes the shared RF, latency, clock, coexistence, and control-plane contract).
2. **UL radio latency & TDD frame-alignment boundary + `GAP-5` (`LAT-16`) (GAP):** `spec/sections/a-system.adoc` §6.0 and `params/latency_budget.yaml` model `dl_airtime_ms = 0.230 ms` (`8 x 28.75 us`) inside `stage_decode_*` and reuse IEM stage rows for Mic (`total_mic_spec = 2.67 ms`, `total_mic_fast = 2.01 ms`), which triggers `LAT-16` (`known_issue`: implied `stage_out_mic_spec = -0.028 ms`). The table does **not** separately tabulate UL OFDMA airtime (`5 x 28.75 us = 143.75 us` data, or `172.50 us` incl. UL Sync), TDD frame-alignment wait (`0 ms` when phase-locked vs. up to `0.50 ms` free-running), or the post-M2 `GAP-5` resolution sensitivity (`stage_out_mic_spec = 0.120 ms` -> `total_mic_spec = 2.818 ms`, `free_mic_spec_026 = 3.318 ms`).
3. **Lower-band UHF 4th-harmonic overlap into 2.4 GHz (`RK-7`):** The 4th harmonic of `614–620.875 MHz` (`2456–2483.5 MHz`) lands inside the `2.4 GHz` ISM band, overlapping both the WMAS `2.4 GHz` control mesh and `Quad-Link` `2.4-A/B` FHSS channels (`5.40 MHz` OBW, `7+8` ch FHSS). Venue planners need a deterministic checker that flags exact harmonic-to-ISM channel collisions.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/export_json.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/params.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/latency_budget.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/coex_windows.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/reconciliation.yaml` (`LAT-01`..`LAT-16`, `PHY-01`..`PHY-09`, `COEX-01`..`COEX-04`)
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (`GAP-5` + Area 5)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:**
> - `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`
> - Do NOT edit `tools/export_json.py` or `params/latency_budget.yaml` (`GAP-5` stays deferred post-M2; your tool reports the current baseline AND the `GAP-5` sensitivity projection side-by-side).

---

## 2. Objective

Deliver a **pure-Python (`stdlib` only, or `stdlib` + `numpy`) cross-project `spec.lock` generator/verifier, UL/DL latency reconciliation sheet, and `RK-7` 4th-harmonic venue checker + unit test suite** that:

1. **Generates and verifies `spec.lock` JSON (`--mode lock` / `--verify-lock`):**
   - Loads `params/*.yaml` directly via `tools/params.py` (or identical zero-fallback parser, `fallback_count == 0`).
   - Computes the exact canonical `params_sha256` matching `tools/export_json.py` (`build/export/params.json`).
   - Emits a structured `spec.lock` JSON pinning the shared cross-project contract across all 4 sibling projects (`wmas-spec`, `Quad-Link`, `mixer-control`, `diy-aes67-mixer`): RF/UHF band & power limits, `tdd_phase[3:0]` & coexistence blanking (`coex_setup_samples = 2`, `208.33 ns`), `40.000 MHz` / `48 kHz` / `96 kHz` clock-master contract (`pll_ratio = 2500/3`), DL/UL latency budgets, and control-plane separation boundaries.
   - `--verify-lock <path>` checks a `spec.lock` file against the live repo `params/` and exits non-zero with a clear diff if any pinned value or `params_sha256` drifted.
2. **Generates the Cross-Project UL/DL Latency Reconciliation Sheet (`--mode latency`):**
   - Reproduces all `LAT-01`..`LAT-15` values from `params/latency_budget.yaml` and explicitly surfaces the `LAT-16` (`GAP-5`) `-0.028 ms` anomaly.
   - Computes and tabulates:
     - **DL airtime:** `n_sym_dl_data * sym_period_us = 8 * 28.75 = 230.0 us` (`0.230 ms`), plus DL Sync + Data = `9 * 28.75 = 258.75 us`.
     - **UL OFDMA airtime:** `n_sym_ul_data * sym_period_us = 5 * 28.75 = 143.75 us` (`0.14375 ms`), plus UL Sync + Data = `6 * 28.75 = 172.50 us` (`0.17250 ms`).
     - **TDD frame-alignment wait:** `0.000 ms` (phase-locked Option A/B) vs. `0.000–0.500 ms` (`superframe_us = 500 us`, free-running / unaligned host).
     - **`GAP-5` sensitivity projection:** `stage_out_mic_spec = 0.120 ms` (`# ASSUMPTION: upper bound of 0.01–0.12 ms Dante TX packetization`) -> `total_mic_spec = 2.818 ms`, `free_mic_spec_026 = 3.318 ms`.
3. **Evaluates `RK-7` 4th-Harmonic Overlap into `2.4 GHz` ISM (`--mode rk7`):**
   - Given a UHF TV channel center or range (sweeping `470–694 MHz` in `8 MHz` channels, plus the explicit `614–620.875 MHz` `RK-7` edge), computes `4 * [f_low, f_high]` and checks overlap with:
     - `2400–2483.5 MHz` ISM band,
     - `Quad-Link` `2.4-A/B` FHSS channels (`5.40 MHz` OBW, `7+8` channels `# ASSUMPTION:` configurable center grid),
     - WMAS `2.4 GHz` mesh (`nRF52840 + nRF21540`).
   - Outputs per-UHF-channel collision flags, overlap bandwidth (MHz), and recommended `2.4 GHz` exclusion channels for venue frequency planning.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/gen_spec_lock.py`
   - Clean CLI (`--mode {all,lock,latency,rk7}`, `--verify-lock <path>`, `--out-lock`, `--out-csv`, `--out-json`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_gen_spec_lock.py` (using Python `unittest`)
   - Tests:
     - `params_sha256` parity with `tools/export_json.py` logic.
     - `spec.lock` round-trip generation and `--verify-lock` pass on clean lock, plus fail-fast detection when a pinned parameter or hash is mutated.
     - Latency reconciliation parity (`total_iem_spec == 2.82`, `total_iem_fast == 2.16`, `ul_data_airtime_us == 143.75`, `ul_total_airtime_us == 172.50`, `LAT-16` implied `-0.028 ms`, `GAP-5` projection `2.818 ms`).
     - `RK-7` 4th-harmonic check (`614–620.875 MHz` -> `2456–2483.5 MHz` flagged as ISM overlap; `650–658 MHz` -> `2600–2632 MHz` flagged as clean/no ISM overlap).
     - Zero YAML fallback count (`fallback_count == 0`).

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib only (or stdlib + `numpy`; no `scipy`, no `pyyaml`).
2. **Assumptions:** Tag every non-repo value (e.g., `Quad-Link` `2.4-A/B` exact center-frequency grid if modeled, `GAP-5` `0.120 ms` projection) with `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/gen_spec_lock.py reference/tests/test_gen_spec_lock.py
   python -m unittest reference/tests/test_gen_spec_lock.py -v
   python tools/gen_spec_lock.py --mode all --out-lock build/spec.lock.json --out-csv build/latency_rk7.csv --out-json build/cross_project_report.json
   python tools/gen_spec_lock.py --verify-lock build/spec.lock.json
   ```
