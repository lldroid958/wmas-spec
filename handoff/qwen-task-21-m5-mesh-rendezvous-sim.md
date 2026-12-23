# Qwen Task 21 — M5 `2.4 GHz` Mesh Rendezvous, `Map 0` Split-Brain Fallback & `D7` Mic Preload Simulator (Area 5 + M5)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python files** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate test outputs—only report numbers computed by your code, and clearly tag all non-repo estimates with `# ASSUMPTION:`.

---

## 1. Context & Why This Task Exists

From `spec/sections/e-verification.adoc` §6 (**M5 Control-Plane Mesh**) and `spec/sections/d-control-plane.adoc` §4–6:

- `reference/wmas_ref/ctrl_plane.py` models the in-band Sub-GHz DL Control SC (`RemapStateMachine`, `select_standby_slot`, CRC-16), and `tools/sim_coex_2p4ghz.py` / `tools/validate_m3_m5_coex_clk.py` model `2.4 GHz` RF desense and FHSS sweeps.
- Still missing is an **M5 `2.4 GHz` Control-Plane Mesh protocol & reliability simulator** covering the four normative M5 verification gates in `E §6`:
  1. Deterministic `Map 0` (`ctrl_default_map_id = 0`) **split-brain fallback** when mesh epochs diverge or partition occurs.
  2. `STATE_REQ` / `STATE_RESP` **rendezvous recovery** after total link loss.
  3. `>= 99.9%` (`m5_hop_delivery_pct`) **hop delivery reliability** across `2.4 GHz` mesh retries constrained to `mesh_tx_enable` blanking windows (`params/coex_windows.yaml`).
  4. **`D7` mic preload lead** (`d7_mesh_preload_lead_frames = 100` frames / `50 ms`) and `5.75%` vs. `51.75%` mic DL RX duty cycle trade-off.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/coex_windows.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/ctrl_plane.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/coex_gating.py`
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/e-verification.adoc` (§6)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:** `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) M5 control-plane mesh simulator** (`tools/sim_m5_mesh_rendezvous.py`) + unit tests (`reference/tests/test_sim_m5_mesh_rendezvous.py`) that:

1. **Loads `params/*.yaml` with zero silent fallbacks (`fallback_count == 0`):**
   - Reads `ctrl_default_map_id`, `d7_mesh_preload_lead_frames`, `m5_hop_delivery_pct`, `remap_dwell_frames`, `remap_cooldown_frames`, and `params/coex_windows.yaml` blanking parameters.
2. **Simulates M5 Mesh Scenarios (deterministic seeded Monte Carlo + directed state machine checks):**
   - **Scenario A (Split-Brain `Map 0` Fallback):** Injects epoch/map-ID mismatch between Base Station and a subset of endpoints; verifies deterministic fallback to `ctrl_default_map_id` (`0`) within bounded timeout.
   - **Scenario B (`STATE_REQ` / `STATE_RESP` Rendezvous):** Simulates total link loss followed by recovery; verifies all endpoints re-synchronize epoch and map state via `STATE_REQ` / `STATE_RESP`.
   - **Scenario C (Hop Delivery Reliability under `mesh_tx_enable` Gating):** Simulates `N` hop announcements (`--trials`, default `2000`) across `2.4 GHz` packet-error rates (`PER_mesh`, `# ASSUMPTION:` explicitly tagged) with bounded retries inside valid `mesh_tx_enable` windows, verifying nominal regime meets `>= m5_hop_delivery_pct` (`99.9%`) and high-PER stress regime triggers `FAIL`.
   - **Scenario D (`D7` Mic Preload Lead & RX Duty):** Verifies `d7_mesh_preload_lead_frames` (`100` frames / `50 ms`) delivers preload before hop activation and tabulates `5.75%` vs. `51.75%` mic DL RX duty cycle.
3. **Emits structured artifacts:**
   - `--out-json build/m5_mesh_report.json`
   - `--out-md build/m5_mesh_report.md`

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/sim_m5_mesh_rendezvous.py`
   - Clean CLI (`--trials`, `--seed`, `--out-json`, `--out-md`).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_sim_m5_mesh_rendezvous.py` (using Python `unittest`)
   - Tests:
     - Split-brain epoch divergence deterministically converges to `Map 0` (`ctrl_default_map_id == 0`).
     - `STATE_REQ` / `STATE_RESP` rendezvous recovers full fleet sync after total link loss.
     - Nominal `2.4 GHz` mesh hop delivery achieves `>= 99.9%` (`m5_hop_delivery_pct`), while an injected high-PER / jammed stress case is flagged `FAIL`.
     - `D7` preload lead (`100` frames / `50 ms`) completes prior to hop activation.
     - JSON & Markdown output generation succeeds with required schema keys and `fallback_count == 0`.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml` unless via `tools.params`).
2. **Assumptions:** Every non-repo `2.4 GHz` mesh PER / retry / slot-timing estimate MUST be tagged `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/sim_m5_mesh_rendezvous.py reference/tests/test_sim_m5_mesh_rendezvous.py
   python -m unittest reference/tests/test_sim_m5_mesh_rendezvous.py -v
   python tools/sim_m5_mesh_rendezvous.py --trials 2000 --seed 42 --out-json build/m5_mesh_report.json --out-md build/m5_mesh_report.md
   ```
