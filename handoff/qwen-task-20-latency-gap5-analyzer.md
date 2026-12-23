# Qwen Task 20 — End-to-End DL/UL Radio Latency & `GAP-5` (`LAT-16`) Sensitivity Analyzer (Area 5 + GAP-5)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**GAP-5** and **Area 5: UL radio latency & TDD frame-alignment boundary**):

- `params/latency_budget.yaml` and `spec/sections/a-system.adoc` §6.0 publish the DL/UL stage table (`2.82 ms` spec / `2.16 ms` fast IEM; `2.67 ms` spec / `2.01 ms` fast Mic, phase-locked), modeling `dl_airtime_ms = 0.230 ms` (`8 x 28.75 us`) inside `stage_decode_*`.
- **Two open analytical gaps remain for the shared `diy-aes67-mixer` / Zynq latency sheet and post-M2 `GAP-5` ECO:**
  1. **UL OFDMA airtime & TDD alignment boundary:** The table does not separately tabulate UL OFDMA airtime (`5 x 28.75 us = 143.75 us` data, `6 x 28.75 us = 172.50 us` incl. UL Sync), the TDD frame-alignment wait (`0.000 ms` phase-locked vs. `[0, 0.500] ms` free-running), or the Area 4 `96 kHz` 47-tap half-band bridge (`46 / 96000 s = 0.479 ms` round-trip, `23 / 96000 s = 0.240 ms` one-way).
  2. **`GAP-5` (`LAT-16` known issue):** `total_mic_spec` (`2.67 ms`) implies `stage_out_mic_spec = -0.028 ms` under stage equality (`LAT-16` warning in `params/reconciliation.yaml`). Before a post-M2 ECO is drafted, we need a deterministic sensitivity sweep over candidate `stage_out_mic_spec` values (`0.012 ms` fast, `0.060 ms` mid, `0.120 ms` conservative Dante TX upper bound) showing exact `total_mic_spec`, `free_mic_spec_026`, `LAT-15`, `LAT-16`, and `LAT-17` values.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/params/latency_budget.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/reconciliation.yaml` (`LAT-01..LAT-16`)
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/params.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (`GAP-5`, Area 4, Area 5)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) latency & `GAP-5` sensitivity analyzer** (`tools/analyze_latency_budget.py`) + unit tests (`reference/tests/test_analyze_latency_budget.py`) that:

1. **Loads `params/*.yaml` with zero silent fallbacks (`fallback_count == 0`):**
   - Uses `tools.params.load_params()` (or strict YAML loader over `params/latency_budget.yaml`, `params/phy_numerology.yaml`, `params/codec_cmfb.yaml`) and records `fallback_count == 0`.
2. **Computes exact DL & UL radio stage breakdowns:**
   - **DL:** `n_sym_dl_data * sym_period_us` (`230.00 us` data) and `(n_sym_dl_sync + n_sym_dl_data) * sym_period_us` (`258.75 us` DL slot).
   - **UL:** `n_sym_ul_data * sym_period_us` (`143.75 us` data) and `(n_sym_ul_sync + n_sym_ul_data) * sym_period_us` (`172.50 us` UL slot).
   - **TDD frame-alignment wait:** `0.000 ms` (Option A/B phase-locked) vs. `[0.000, superframe_us / 1000.0]` (`0.500 ms` worst-case free-running, plus `asrc_penalty = 0.50 ms` Option C).
   - **Area 4 `96 kHz` half-band bridge:** one-way `23 / 96000 s` (`0.23958 ms`) and round-trip `46 / 96000 s` (`0.47917 ms`), verifying fast IEM + bridge remains `< limit_ms` (`3.00 ms`).
3. **Models `GAP-5` (`LAT-16`) root cause & ECO candidate sweep:**
   - Reproduces the exact current implied `stage_out_mic_spec = total_mic_spec - (total_iem_spec - stage_out_iem_spec)` (`-0.028 ms`, `LAT-16` fail).
   - Sweeps candidate `stage_out_mic_spec` values (`[0.012, 0.060, 0.120]` ms, plus CLI `--mic-out-candidates`) and outputs updated `total_mic_spec`, `free_mic_spec_026`, `limit_ms` margin, and `LAT-16 >= 0` pass/fail.
4. **Emits structured artifacts:**
   - `--out-json build/latency_gap5_report.json`
   - `--out-md build/latency_gap5_report.md` (stage breakdown table + `GAP-5` ECO candidate matrix).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/analyze_latency_budget.py`
   - Clean CLI (`--mic-out-candidates`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_analyze_latency_budget.py` (using Python `unittest`)
   - Tests:
     - Exact DL (`230.00 us` / `258.75 us`) and UL (`143.75 us` / `172.50 us`) airtime from `params/phy_numerology.yaml`.
     - Baseline `GAP-5` reproduces implied `stage_out_mic_spec < 0` (`-0.028 ms` within `1e-4`), and candidate `0.120 ms` yields `LAT-16 >= 0` (`total_mic_spec == 2.818 ms`, `free_mic_spec_026 == 3.318 ms`).
     - Fast IEM + `96 kHz` half-band one-way/round-trip remains `< 3.00 ms` (`limit_ms`), while free-running Option C ASRC exceeds `limit_ms` on spec-allowance path.
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless already imported via `tools.params`).
2. **Assumptions:** Every non-repo estimate MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/analyze_latency_budget.py reference/tests/test_analyze_latency_budget.py
   python -m unittest reference/tests/test_analyze_latency_budget.py -v
   python tools/analyze_latency_budget.py --out-json build/latency_gap5_report.json --out-md build/latency_gap5_report.md
   ```
