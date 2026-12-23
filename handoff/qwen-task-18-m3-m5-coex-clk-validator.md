# Qwen Task 18 — M3/M5 Quad-Link `2.4-A/B` FHSS Sweep & Master Clock Tree Validator (Area 5)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `handoff/README.md` Section 2 (**M3 / M5 Test Plan Updates — Area 5**) and `eco/BACKLOG.adoc` (**Area 5: Cross-Project Coexistence & System-Wide Integration**):

- `params/coex_windows.yaml` and `spec/sections/d-control-plane.adoc` §9.3 already define `tdd_phase[3:0]` / `mesh_tx_enable` blanking (`2`-sample / `208.3 ns` setup margin) and `< 1 dB` desense (`M3-RF-1`, `M5`), and `tools/sim_coex_2p4ghz.py` models `2.4 GHz` coexistence.
- `spec/sections/a-system.adoc` §6.1 commits to Single Clock Master (**Option A**: base as PTP GM, or **Option B**: venue PTP Master + `2500/3` fractional-N PLL + mandatory jitter cleaner -> `40.000 MHz`) and prohibits free-running **Option C** ASRC (`0.50 ms`), while `diy-aes67-mixer` (`96 kHz` LVDS / `47`-tap half-band bridge) must lock to this same clock domain with zero clock slip.
- Still missing is a **deterministic M3/M5 acceptance-test vector generator & Master Clock Tree validator** that unifies:
  1. The joint **Master Clock Tree** (`40.000 MHz` -> `9.600 MSPS` `f_s`, `48 kHz` / `96 kHz` TDM dividers `200` / `100`, Option A vs. Option B `2500/3` PLL vs. prohibited Option C ASRC, and zero-slip verification across the `500 us` superframe).
  2. The **M3-RF-1 / M5 Quad-Link `2.4-A/B` FHSS sweep matrix** (burst-loss, hop-reliability, `< 1 dB` desense gate, and `208.3 ns` blanking setup margin) emitting structured JSON + Markdown test-plan artifacts.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/params/coex_windows.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/sim_coex_2p4ghz.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/tools/gen_spec_lock.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Area 4 & Area 5)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) M3/M5 coexistence & Master Clock Tree validator** (`tools/validate_m3_m5_coex_clk.py`) + unit tests (`reference/tests/test_validate_m3_m5_coex_clk.py`) that:

1. **Models & validates the Cross-Project Master Clock Tree (`M3-CLK-1`):**
   - Reads `clock_ref_hz` (`40.000 MHz`), `f_s` (`9.600 MSPS`), `audio_fs_hz` (`48000 Hz`), `superframe_us` (`500 us`), and bridge `96000 Hz` mode from `params/*.yaml` (zero silent fallbacks: `fallback_count == 0`).
   - Verifies exact integer clock ratios: `9.600 MSPS / 48 kHz = 200`, `9.600 MSPS / 96 kHz = 100`, `48 samples @ 96 kHz / 500 us`, `24 samples @ 48 kHz / 500 us`, and Option B `2500/3` fractional-N PLL ratio (`48 kHz * 2500 / 3 = 40.000 MHz`).
   - Evaluates **Option A** (Base PTP GM), **Option B** (Venue PTP + `2500/3` PLL + jitter cleaner), and **Option C** (free-running ASRC — explicitly flagged `PROHIBITED` per `A §6.1`) for clock slip (`ppm` / `samples/hour`) and latency impact.
2. **Generates & evaluates the M3-RF-1 / M5 Quad-Link `2.4-A/B` FHSS Sweep Matrix:**
   - Reads `params/coex_windows.yaml` and `params/verif_gates.yaml` (`fallback_count == 0`).
   - Parameterizes Quad-Link `2.4-A` (`7` ch) and `2.4-B` (`8` ch) (`5.40 MHz` OBW `# ASSUMPTION:` if not in `params/*.yaml`, cross-checked against `sim_coex_2p4ghz.py`) across:
     - Blanking **ON** (`tdd_phase[3:0]` / `mesh_tx_enable`, `2`-sample / `208.3 ns` setup margin) vs. **OFF** (unblanked baseline).
     - Hop-dwell / burst-duration sweeps and interferer power offsets.
     - Evaluates pass/fail against the `< 1.0 dB` desense gate (`M3-RF-1` / `M5`) and packet-loss ceiling.
3. **Emits structured artifacts:**
   - `--out-json build/m3_m5_coex_clk_report.json` (machine-readable clock tree + sweep matrix + pass/fail gates).
   - `--out-md build/m3_m5_coex_clk_report.md` (human-readable Master Clock Tree ASCII/Mermaid summary + M3-RF-1 / M5 sweep procedure table).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/validate_m3_m5_coex_clk.py`
   - Clean CLI (`--mode {all,clock_tree,coex_sweep}`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_validate_m3_m5_coex_clk.py` (using Python `unittest`)
   - Tests:
     - Exact integer clock ratios (`200`, `100`, `2500/3` PLL -> `40.000 MHz`, `0` clock slip for Option A/B).
     - Option C ASRC is explicitly rejected / flagged `PROHIBITED`.
     - Blanking ON passes `< 1.0 dB` desense gate under nominal Quad-Link `2.4-A/B` FHSS sweep while an intentionally unblanked / high-desense stress case is flagged `FAIL`.
     - JSON and Markdown report generation succeeds and contains required schema keys.
     - Zero YAML fallback count (`fallback_count == 0`).

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml`).
2. **Assumptions:** Every non-repo RF/FHSS/IC estimate MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/validate_m3_m5_coex_clk.py reference/tests/test_validate_m3_m5_coex_clk.py
   python -m unittest reference/tests/test_validate_m3_m5_coex_clk.py -v
   python tools/validate_m3_m5_coex_clk.py --mode all --out-json build/m3_m5_coex_clk_report.json --out-md build/m3_m5_coex_clk_report.md
   ```
