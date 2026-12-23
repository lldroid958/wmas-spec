# Qwen Task 13 — Adaptive Frequency & Resource Allocation Trade Study (Area 2)

> **Public Repository URL:** `https://github.com/lldroid958/wmas-spec`
> **Raw File Base URL:** `https://raw.githubusercontent.com/lldroid958/wmas-spec/main/`
> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable code blocks** (plus design notes, assumptions, and verification commands) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate simulation curves, BER/FER numbers, or test results—only report numbers computed by your code, and clearly label any unexecuted numbers as unverified until rerun here.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 2: Downlink Diversity, Coding & Adaptive Resource Allocation** — bullet *"Adaptive frequency and resource allocation"*):

- The committed M1/M2 baseline (`reference/wmas_ref/phy_alloc.py`, `spec/sections/b-phy.adoc` §5–7) uses **static bijective cluster rotation** across `40` DL data clusters (`cluster_size_dl = 4` subcarriers/cluster, `160` data subcarriers/symbol, `8` DL data symbols/frame):
  - **Mode 0 (10-pair nominal):** `dl_assign_10pair(n)` gives each pair `4` clusters/symbol (`128` REs/frame, `16-QAM`, `r = 3/4` -> `384` info bits/frame, `0` spare bits).
  - **Mode 1 (8-pair fallback):** `dl_assign_8pair(n)` gives each pair `5` clusters/symbol (`160` REs/frame, `16-QAM`, `r = 2/3` -> `426` info bits/frame, `42` spare bits; or `r = 3/4` -> `480` info bits/frame).
- **Open trade-study gap:** Explore dynamically reducing reliance on degraded subcarriers/clusters, redistributing payload across healthier frequency regions, or adapting coding rates/modulation from channel estimates (per ETSI WMAS guidance), and quantify the **control-plane overhead** (vs. the `80`-bit DL Control SC budget in `params/ctrl_plane.yaml`), **latency** (vs. `3.00 ms` `RQ-11`), and **beltpack RX power/duty** against static bijective rotation.

### Read These Files From the Public Repo First
- `https://github.com/lldroid958/wmas-spec/blob/main/reference/wmas_ref/phy_alloc.py` (**reuse `dl_partition`, `dl_assign_10pair`, `dl_assign_8pair` directly—do not reimplement!**)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/phy_numerology.yaml`
- `https://github.com/lldroid958/wmas-spec/blob/main/params/ctrl_plane.yaml` (`control_sc`, `ctrl_payload_bits`, `ctrl_header_bits`, `ctrl_crc_bits`, `ctrl_reserved_bits`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/link_budget.yaml` (`dl_snr_nominal_db`, `dl_req_esn0_deff5_db`, `dl_req_esn0_deff6_db`, `dl_sinr_dft_ceiling_db`)
- `https://github.com/lldroid958/wmas-spec/blob/main/params/latency_budget.yaml` (`limit_ms`, `total_iem_fast`, `total_iem_spec`)
- `https://github.com/lldroid958/wmas-spec/blob/main/eco/BACKLOG.adoc` (Area 2)
- `https://github.com/lldroid958/wmas-spec/blob/main/AGENTS.md`

> **Do NOT modify:**
> - `spec/`, `params/`, `rtl/`, `freeze/`, or `reference/vectors/*.json`
> - Do NOT alter `reference/wmas_ref/phy_alloc.py`.
> - Adaptive schemes are **post-M2 trade studies**; do not propose silently editing `params/`.

---

## 2. Objective

Deliver a **pure-Python (`stdlib` + `numpy`) adaptive frequency & resource allocation trade-study simulator + unit test suite** that:

1. **Reuses `reference/wmas_ref/phy_alloc.py` directly** (`dl_partition`, `dl_assign_10pair`, `dl_assign_8pair`) and loads `params/*.yaml` with **zero silent fallbacks** (`fallback_count == 0`).
2. **Models realistic frequency-selective & narrowband-interferer channels** over the `40` DL clusters (`184` active bins @ `37.5 kHz` SCS = `6.90 MHz`):
   - **Channel A:** Flat AWGN (baseline sanity check).
   - **Channel B:** Frequency-selective multipath (`tau_rms = 200 ns` and `500 ns` tapped-delay-line profiles, deterministic `np.random.default_rng` seeding).
   - **Channel C:** Multipath + narrowband interferer(s) hitting `1..4` contiguous clusters (`1.5–6 MHz` notch / interferer).
   - **Channel D:** Multi-user heterogeneous fading (pairs at different distances/body-shadowing states).
3. **Compares 4 allocation policies head-to-head:**
   - **Policy 1 — Static Bijective Rotation (Baseline):** `dl_assign_10pair` / `dl_assign_8pair` from `phy_alloc.py`, `0` dynamic signaling bits.
   - **Policy 2 — CSI Cluster Masking (Blacklist Worst-K Clusters):** drops the `K` lowest-SINR clusters (`K in {2, 4, 8}`) and redistributes remaining clusters across active pairs (Mode 1 `8`-pair or punctured `10`-pair).
   - **Policy 3 — Per-Pair Adaptive MCS (`QPSK r=3/4`, `16-QAM r=2/3`, `16-QAM r=3/4`):** assigns higher-rate MCS to high-SINR pairs to free clusters for deep-fade pairs while maintaining `>= 384` info bits/frame per active pair.
   - **Policy 4 — Waterfilling / Best-Cluster Greedy Assignment:** assigns each pair its highest-SINR clusters subject to per-pair bit-rate target (`384` info bits/frame).
4. **Quantifies the 4-way trade-off (`eco/BACKLOG.adoc` Area 2):**
   - **Effective SINR & outage/FER proxy** (distinguishing physical SNR vs. effective post-combining/effective-codeword SINR, tagged `# ASSUMPTION:` for any EESM/MI-ESM mapping).
   - **Control-plane overhead:** exact signaling bits/frame required to encode cluster bitmaps / MCS indices vs. `ctrl_reserved_bits` (`34` bits) and `ctrl_payload_bits` (`80` bits) in `params/ctrl_plane.yaml`, plus update cadence (`1` frame vs. `5` ms / `10` frames).
   - **Latency impact:** CSI feedback delay (UL turnaround `>= 1` frame = `0.50 ms` `# ASSUMPTION:`) vs. `3.00 ms` `RQ-11` ceiling (`total_iem_spec = 2.82 ms`, `total_iem_fast = 2.16 ms`).
   - **Beltpack RX power/duty impact:** whether adaptive allocation allows a beltpack to decode fewer clusters/symbols or requires always-on control-plane / CSI measurement overhead.

---

## 3. Exact Deliverables (Return in Your Response)

Return the exact intended file path and complete contents of **2 Python files**:

1. `tools/study_adaptive_alloc.py`
   - Clean CLI (`--mode {all,10pair,8pair}`, `--quick`, `--seed`, `--trials`, `--out-csv`, `--out-json`).
   - Imports `wmas_ref.phy_alloc` cleanly (adding `reference/` to `sys.path` when run from repo root).
   - Zero silent YAML fallbacks (`fallback_count == 0`).
2. `reference/tests/test_study_adaptive_alloc.py` (using Python `unittest`)
   - Tests:
     - Exact reuse & parity with `wmas_ref.phy_alloc.dl_assign_10pair` and `dl_assign_8pair` (`40` clusters partitioned cleanly, no collisions).
     - Flat AWGN sanity check: static rotation and adaptive policies achieve equal effective SINR with zero signaling advantage needed.
     - Narrowband interferer monotonicity: cluster masking / adaptive allocation improves worst-pair effective SINR over static rotation when `2..4` clusters are notched.
     - Control-plane bit-budget accounting: verifies signaling bit counts against `ctrl_reserved_bits` (`34`) and `ctrl_payload_bits` (`80`) and flags overflow when full per-cluster bitmap exceeds a single `80`-bit DL Control SC frame.
     - Deterministic reproducibility under fixed `--seed`.
     - Zero YAML fallback count (`fallback_count == 0`).
     - Quick CLI smoke test writing CSV/JSON.

---

## 4. Instructions & Repo Conventions

1. **Dependencies:** Python stdlib + `numpy` only (no `scipy`, no `pyyaml`, no `matplotlib`).
2. **Assumptions:** Tag every modeling assumption (EESM `beta` factor, channel delay profile, UL CSI feedback lag, RX symbol-gating energy model) with `# ASSUMPTION:`.
3. **No fabricated results:** State clearly what you actually executed vs. what needs local verification here.
4. **Concurrency safety:** Do not reference, import, or depend on any unmerged PR branch or other concurrent Qwen task. Only depend on `main` (`https://github.com/lldroid958/wmas-spec/tree/main`).
5. **Verification commands to include at the end of your response:**
   ```powershell
   python -m py_compile tools/study_adaptive_alloc.py reference/tests/test_study_adaptive_alloc.py
   python -m unittest reference/tests/test_study_adaptive_alloc.py -v
   python tools/study_adaptive_alloc.py --mode all --quick --out-csv build/adaptive_alloc_quick.csv --out-json build/adaptive_alloc_quick.json
   ```
