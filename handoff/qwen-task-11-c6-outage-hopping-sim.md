# Qwen Task 11 — `C6` Correlated Outage, Burst-Error & Standby-Slot Hopping Simulator (Area 2)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate simulation curves, outage rates, or test results—only report numbers if you actually ran the code, and clearly label any unexecuted numbers as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 2: Downlink Diversity, Coding & Adaptive Resource Allocation** — bullet *"Long interference bursts & correlated band-wide fades"*), `spec/sections/d-control-plane.adoc` (§1–6), and `spec/sections/e-verification.adoc` (`M3-RF-1`, `M5`):

- The `C6` show-hour correlated outage gate requires **`<= 1` outage event lasting `> 2 ms` per show-hour** (`7,200,000` TDD frames at `2,000` frames/s, `500 us` per frame) at `50 m`, alongside `frame_loss_target = 1.0e-7`.
- Autonomous frame-level remapping (`RemapStateMachine` in `reference/wmas_ref/ctrl_plane.py`) monitors an EMA of reported DL SNR (`remap_ema_lambda = 0.98`, `Q8.16` fixed-point `49/50`) and swaps from the primary `8 MHz` slot to a preloaded standby slot (`>= 16.0 MHz` away) when smoothed SNR drops below `SNR_primary - 3.0 dB` (`remap_swap_offset_db = -3.0`), enforces a `100`-frame (`50 ms`) minimum dwell (`remap_dwell_frames`), returns after `SNR_primary + 1.0 dB` (`remap_return_offset_db`), and enforces a `100`-frame (`50 ms`) cooldown (`remap_cooldown_frames`).
- D7 mesh preload requires `100` frames (`50 ms`) lead time (`d7_mesh_preload_lead_frames`), with `m5_hop_delivery_pct = 99.9%` delivery target and deterministic **`Map 0`** (`ctrl_default_map_id = 0`) split-brain fallback.
- **Open gap:** No simulator yet evaluates how **burst errors exceeding interleaver depth**, **correlated band-wide fading / body shadowing**, and **finite hop preload lead / delivery reliability** interact with `RemapStateMachine` to affect the `C6` show-hour outage budget (`> 2 ms` = `> 4` consecutive lost frames).

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/ctrl_plane.py` (**reuse `RemapStateMachine` and `select_standby_slot` directly—do not reimplement!**)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/system_requirements.yaml` (`frame_loss_target`, `outage_event_duration_ms`, `outage_events_max_per_show_hour`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/link_budget.yaml` (`dl_snr_nominal_db`, `dl_body_loss_db`, `dl_sinr_dft_ceiling_db`, `dl_sinr_sr1_gate_db`, `dl_req_esn0_deff5_db`, `dl_req_esn0_deff6_db`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml` (`frames_per_s`, `superframe_us`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/verif_gates.yaml` (`m5_hop_delivery_pct`)
- `https://github.com/lldroid958/wmas-spec/blob/main/spec/sections/d-control-plane.adoc`
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:**
> - `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`
> - Do NOT alter `reference/wmas_ref/ctrl_plane.py`.
> - Parameter sweeps are **read-only trade studies**; do not propose silently editing `params/ctrl_plane.yaml`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) `C6` correlated-outage and standby-slot hopping simulator + unit test suite** that:

1. **Reuses `reference/wmas_ref/ctrl_plane.py` directly** (`RemapStateMachine`, `select_standby_slot`, and `params/*.yaml` read-only loader with zero silent fallbacks).
2. **Models realistic correlated disruption regimes** over long frame sequences (with deterministic `np.random.default_rng` seeding and fast vectorized or hybrid event-driven stepping so a `--quick` run finishes in `< 5 s` and a full `1`-show-hour equivalent analysis or importance-sampled rate estimate finishes cleanly):
   - **Regime A — Interferer burst hitting primary slot only** (standby slot clean, `>= 16 MHz` away): burst durations `0.5, 1, 2, 5, 10, 50, 200, 500 ms`, depths `5, 10, 15, 25 dB`.
   - **Regime B — Correlated band-wide shadowing / body blockage** (affects both primary and standby slots simultaneously, e.g., Gilbert-Elliott two-state Markov chain or AR(1) log-normal shadow model with tunable correlation time `tau_corr_ms`).
   - **Regime C — Interferer burst + imperfect D7 preload / split-brain fallback:** tests `m5_hop_delivery_pct = 99.9%` (and degraded `95%`, `99%` sweeps) plus `Map 0` fallback when control-plane preload misses the `100`-frame lead.
   - **Regime D — Hopping-policy sensitivity (read-only trade study):** compares baseline (`ema_lambda = 0.98`, `swap = -3.0 dB`, `dwell = 100`, `cooldown = 100`) against faster/slower EMA (`0.90, 0.95, 0.98, 0.99`) and swap thresholds (`-1.5, -3.0, -5.0 dB`) on:
     - Detection-to-swap latency (frames & ms)
     - Outage event count `> 2 ms` per show-hour (`C6` gate `<= 1`)
     - Worst-case burst outage duration (ms)
     - False-swap / ping-pong rate under benign noise fluctuations
     - Total active dwell fraction on standby slot
3. **Tracks exact `C6` metrics:**
   - A frame is declared "lost" using a clearly documented analytic/threshold mapping from effective SINR to frame error probability (tagged `# ASSUMPTION:`). Distinguish **physical RF SNR**, **effective SINR**, and **frame-loss probability** (per `eco/BACKLOG.adoc` Area 3).
   - Count contiguous runs of lost frames: any run with length `> ceil(outage_event_duration_ms / 0.5)` (`> 4` frames = `> 2.0 ms`) is one `C6` outage event.
   - Report `outage_events_per_show_hour`, `p99_outage_ms`, `max_outage_ms`, `mean_swap_latency_ms`, `false_swaps_per_hour`, and `total_fer`.
4. **Exports structured output:** CSV and/or JSON summary tables with full parameter provenance (`yaml_fallbacks == 0`).

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/sim_c6_outage_hopping.py`
   - Clean CLI (`--mode {all,burst,shadow,preload,sweep}`, `--quick`, `--seed`, `--hours`, `--out-csv`, `--out-json`).
   - Reuses `wmas_ref.ctrl_plane.RemapStateMachine` (ensure `reference/` is added to `sys.path` cleanly if invoked from repo root, matching existing `tools/` scripts).
   - Zero silent YAML fallbacks: parse `{value: X, ...}` flow dicts properly from `params/*.yaml` and report `fallback_count`.
2. `reference/tests/test_sim_c6_outage_hopping.py` (using Python `unittest`)
   - Tests:
     - `RemapStateMachine` integration parity (swap triggers below `SNR_primary - 3.0 dB`, respects `100`-frame dwell and `100`-frame cooldown, returns above `SNR_primary + 1.0 dB`).
     - `C6` outage run-length counter edge cases (`4` frames == `2.0 ms` is NOT `> 2 ms`; `5` frames == `2.5 ms` IS `1` outage event; two separated bursts == `2` events).
     - Clean channel sanity check: `0` outage events and `0` false swaps under benign nominal SNR.
     - Single-band interferer vs. band-wide correlated fade monotonicity (standby-slot hopping reduces outage for Regime A, cannot eliminate simultaneous fade in Regime B).
     - Deterministic reproducibility under fixed `--seed`.
     - Zero YAML fallback count (`fallback_count == 0`).
     - Quick CLI smoke test writing CSV/JSON with expected schema.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml`, no `matplotlib`).
2. **Assumptions:** Tag every modeling assumption (e.g., logistic/threshold FER mapping, Gilbert-Elliott transition rates, shadow correlation time, single-frame detection overhead) with `# ASSUMPTION:`.
3. **No fabricated results:** Clearly state what you actually executed vs. what needs local execution here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch (`#33`–`#44`). Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/sim_c6_outage_hopping.py reference/tests/test_sim_c6_outage_hopping.py
   python -m unittest reference/tests/test_sim_c6_outage_hopping.py -v
   python tools/sim_c6_outage_hopping.py --mode all --quick --out-csv build/c6_quick.csv --out-json build/c6_quick.json
   ```
