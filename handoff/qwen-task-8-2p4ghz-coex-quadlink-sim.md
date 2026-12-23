# Qwen Task 8 — Cross-Project `2.4 GHz` Coexistence & Quad-Link `2.4-A/B` FHSS Interference Simulator (Area 5 / `M3-RF-1` / `M5`)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python code blocks** (plus your engineering matrix and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate collision rates or desense numbers—only report numbers if you actually ran the code, and mark them as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 5: Cross-Project Coexistence & System-Wide Integration**) and `spec/sections/e-verification.adoc` (**`M3-RF-1` / `M5`**):

- WMAS operates a `2.4 GHz` mesh control plane gated to TDD quiet windows (`mesh_tx_enable` with `coex_setup_samples = 2` / `208.3 ns` setup margin ahead of Guard 1 and Guard 2 transitions).
- **GAP flagged in Area 5:** Neither `M3-RF-1` nor `M5` explicitly injects **Quad-Link `2.4-A/B` FHSS video traffic** (`5.40 MHz` OBW, `7 + 8` channels FHSS) to quantify:
  - Time-frequency collision probability between Quad-Link FHSS hops and WMAS `2.4 GHz` mesh packets / `D7` `50 ms` preload lead (`100` frames).
  - Effective **hop-delivery reliability vs. `M5` gate (`> 99%`, `m5_hop_delivery_pct`)** under active Quad-Link FHSS bursts.
  - **`RK-7` lower-band UHF 4th-harmonic overlap:** `4 x (614–620.875 MHz) = 2456–2483.5 MHz` landing directly inside the upper `2.4 GHz` ISM band (`2400–2483.5 MHz`) — compute which ISM/FHSS channels overlap and flag them in a machine-readable **2.4 GHz Coexistence Matrix**.

Before writing code, **read these files from the public repo**:
- `eco/BACKLOG.adoc` (Area 5)
- `params/coex_windows.yaml`
- `params/phy_numerology.yaml`
- `params/ctrl_plane.yaml` (`d7_mesh_preload_lead_frames`, `ctrl_band_ghz` / `verif_gates.yaml`)
- `params/verif_gates.yaml`
- `reference/wmas_ref/coex_gating.py`

> **Do NOT overlap with Tasks 1–7.** Do NOT touch `spec/`, `params/`, `rtl/`, or `freeze/`.

---

## 2. Objective

Deliver a **pure-Python (stdlib + `numpy` only) discrete-event time-frequency coexistence simulator & matrix generator** that models:

1. **WMAS `2.4 GHz` Mesh Timing (from `params/coex_windows.yaml` & `coex_gating.py`):**
   - Exact `4800`-sample (`500 us`) superframe schedule:
     - DL Sync (`0..275`), DL Data (`276..2483`), Guard 1 (`2484..2813`), UL Sync (`2814..3089`), UL Data (`3090..4469`), Guard 2 (`4470..4799`)
     - `mesh_tx_enable` blanking with `2`-sample (`208.3 ns`) setup lead
     - `D7` preload window (`100` frames = `50 ms`) and configurable retry count / packet airtime
2. **Quad-Link `2.4-A/B` FHSS Traffic Generator:**
   - `5.40 MHz` OBW, `7 + 8` channels across `2400–2483.5 MHz` (parameterized center frequencies and hop dwell time; label any unspecified Quad-Link timing details clearly with `# ASSUMPTION:`).
   - Support duty-cycle sweep (`10%`, `25%`, `50%`, `75%`, `100%` video load).
3. **`RK-7` 4th-Harmonic Frequency-Plan Overlap Checker:**
   - Given a UHF operating channel (`8.0 MHz` wide inside `614–698 MHz`), compute `4 * [f_low, f_high]` and report exact MHz overlap with:
     - `2400–2483.5 MHz` ISM band
     - Each WMAS `2.4 GHz` mesh channel
     - Each Quad-Link `2.4-A/B` FHSS channel
4. **Metrics & Export:**
   - Per-channel collision probability (`time_overlap AND freq_overlap`)
   - **D7 `50 ms` preload delivery probability** (with `0, 1, 2, 3` retransmissions) vs `m5_hop_delivery_pct` gate
   - Worst-case burst loss duration (frames)
   - CSV/JSON **Coexistence Matrix** output suitable for direct inclusion in `M3-RF-1` and `M5` bench test plans.

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `tools/sim_coex_2p4ghz.py`
   - Reuses `params/coex_windows.yaml` and `reference/wmas_ref/coex_gating.py` where applicable.
   - CLI flags:
     - `--uhf-ch-start-mhz` (default `614.0`; also test clean channel e.g. `650.0`)
     - `--quadlink-duty` (e.g. `0.5` or sweep `0.1,0.25,0.5,0.75,1.0`)
     - `--retries` (default `2`)
     - `--frames` (number of `500 us` superframes to simulate)
     - `--seed`
     - `--out-json` / `--out-csv` (optional)
     - `--quick` (`< 10 s`)
2. `reference/tests/test_sim_coex_2p4ghz.py` (using Python `unittest`)
   - Tests (`< 5 s`):
     - `RK-7` exact check: `614–620.875 MHz` 4th harmonic equals `[2456.0, 2483.5] MHz` and overlaps ISM band; `650–658 MHz` (`2600–2632 MHz`) has `0.0 MHz` ISM overlap.
     - Zero-duty Quad-Link check: `0` collisions and `100%` D7 preload delivery.
     - Monotonicity: collision rate increases monotonically with Quad-Link duty cycle; retries monotonically improve delivery.
     - Setup-margin check: `mesh_tx_enable` blanking respects the `2`-sample (`208.3 ns`) guard lead.
     - Determinism under fixed `--seed`.

---

## 4. Constraints & Repo Conventions

- **No fabricated Quad-Link specs:** Use only the values stated in `eco/BACKLOG.adoc` Area 5 (`5.40 MHz` OBW, `7+8` ch FHSS) and explicitly mark hop-rate/channel-grid/dwell-time choices with `# ASSUMPTION:`.
- **No `scipy` hard dependency:** stdlib + `numpy` only.
- **Include verification commands** at the end.
