# Qwen Task 4 — Short-Block FEC Trade Study: Punctured `K=7` Convolutional vs. Short LDPC / CRC-Aided Polar (Area 2)

> **Access & Delivery Model:** You have **read-only** access to the public `wmas-spec` repository (no write/push access). Return **complete, runnable Python code blocks** (plus your engineering trade notes and assumptions) in your response. **Every file, test result, and numerical claim you produce will be executed and verified locally in this repository** before anything is accepted or merged. Do **not** fabricate BER/FER curves or hardware cycle counts—only report numbers if you actually ran the code, and mark any unrun results clearly as unverified.

---

## 1. Context & Why This Task Exists

From `eco/BACKLOG.adoc` (**Area 2: Downlink Diversity, Coding & Adaptive Resource Allocation**) and `spec/sections/e-verification.adoc` (**`M3-RF-1`**):

- WMAS currently uses **punctured `K=7` convolutional coding** (`~400`-bit DL blocks; exact `dl_required_bits_total = 384` bits incl. `6` tail bits):
  - **10-pair `R=3/4` 16-QAM:** `128` data SCs/frame -> `512` coded bits -> `384` info bits (`0` spare bits).
  - **8-pair `R=2/3` 16-QAM:** `160` data SCs/frame -> `640` coded bits -> `426` info bits (`42` spare bits; `0.5 dB` padding credit, `dl_pad_credit_8pair_db`).
  - **Decode budget:** `dec_fast` = `35 us` (from `params/latency_budget.yaml` / `verif_gates.yaml`).
  - **Link-budget baseline (`params/link_budget.yaml`):**
    - `dl_req_esn0_deff5_db = 27.4 dB` (`d_eff = 5`, `+2.0 dB` impl allowance)
    - `dl_req_esn0_deff6_db = 24.1 dB` (`d_eff = 6`, `+2.0 dB` impl allowance)
    - `dl_sinr_dft_ceiling_db = 33.3 dB` (`+5.9 dB` margin at `d_eff = 5`)
- Before writing code, **read these files from the public repo**:
  - `params/bit_budget.yaml`
  - `params/link_budget.yaml`
  - `params/latency_budget.yaml`
  - `params/verif_gates.yaml`
  - `eco/BACKLOG.adoc` (Area 2)

> **Do NOT overlap with Tasks 1–3:**
> - Do NOT build the three-regime multipath/shadowing PER harness (that is Task 1).
> - Focus specifically on **AWGN + independent-block-fading FEC coding gain**, **puncturing/short-block behavior**, and **decoder latency/complexity within the `35 us` budget**.
> - Do NOT touch `spec/`, `params/`, `rtl/`, or `freeze/`.

---

## 2. Objective

Deliver a **pure-Python (stdlib + `numpy` only) short-block FEC evaluation & trade-study tool** comparing:

1. **Baseline: Punctured `K=7` (`G = [171_8, 133_8]`) Convolutional Code + Soft-Decision Viterbi**
   - Support `R = 1/2` (mother code), `R = 2/3` (8-pair), and `R = 3/4` (10-pair) with explicit, documented puncturing patterns.
   - Verify exact encoded/decoded bit lengths for `384`-bit DL frame (`378` data + `6` tail bits -> `384` info bits).
2. **Candidate A: Short-Block Polar Code (or CRC-Aided Polar `CA-Polar`, `N = 512` / `N = 640` rate-matched)**
   - Implement a clean, exact successive-cancellation (SC) or small-list SCL (`L = 4` or `L = 8`) decoder using Arikan construction / Bhattacharyya parameters (no external library dependency).
   - Compare block error rate (BLER) vs `Eb/N0` / `Es/N0` against `K=7` at the exact WMAS block length (`K = 384` or `378 + CRC`).
3. **Candidate B: Analytical / Complexity Trade Model (Optional LDPC Prototype)**
   - If you include a short regular/irregular LDPC prototype (e.g. small QC-LDPC with min-sum BP), keep it self-contained in `numpy`; otherwise provide an honest **analytic normal-approximation (Polyanskiy-Poor-Verdú finite-blocklength) bound** showing how far each real code sits from the finite-blocklength limit at `K = 384`, `N = 512` (`R=3/4`) and `N = 640` (`R=2/3`), **clearly separating simulated curves from analytic bounds**.
4. **Hardware Feasibility Table (Zynq-7020 / Artix-7 35T):**
   - Estimate decoder cycle count, BRAM/LUT/DSP footprint class, and worst-case latency vs the `35 us` budget at a stated clock (e.g. `100 MHz` = `3500` cycles, `200 MHz` = `7000` cycles), marking estimates as `# ASSUMPTION:` / analytic until synthesized.

---

## 3. Exact Deliverables (Return in Your Response)

Provide the exact intended path and full contents of **2 Python files**:

1. `tools/study_dl_fec_short_block.py`
   - Clean CLI:
     - `--code {k7,polar,both}`
     - `--rate {r34,r23,both}`
     - `--ebn0-min`, `--ebn0-max`, `--ebn0-step`
     - `--frames`, `--seed`
     - `--out-csv` (optional)
     - `--quick` (smoke test finishing in `< 10 s`)
   - Computes and prints:
     - Simulated BLER/BER for each code/rate
     - Finite-blocklength PPV normal-approximation benchmark at the same `(K, N)`
     - Latency/complexity summary vs `35 us` (`dec_fast`)
2. `reference/tests/test_study_dl_fec_short_block.py` (using Python `unittest`)
   - Tests (`< 5 s`):
     - `K=7` encoder/decoder noiseless round-trip at `R=1/2`, `R=2/3`, `R=3/4` for `384`-bit frames (`0` errors).
     - `K=7` corrects injected single-bit flips in coded LLRs (`0` info errors).
     - Polar encoder/decoder noiseless round-trip at `K=384, N=512` (`0` errors).
     - Finite-blocklength PPV bound helper is strictly monotonic with SNR.
     - Determinism under fixed `--seed`.

---

## 4. Constraints & Repo Conventions

- **No silent approximations:** Tag every assumption (puncturing pattern, SCL list size, CRC polynomial, clock freq estimate) with `# ASSUMPTION:`.
- **No `scipy` hard dependency:** stdlib + `numpy` only.
- **Include verification commands** at the end so we can immediately run `unittest` and `--quick` here.
