# WMAS Spec — Handoff & Backlog Execution Tracker

> **Repository:** `https://github.com/lldroid958/wmas-spec`
> **Last Updated:** 2026-12-24
> **Purpose:** Central tracker for all external agent (Qwen) handoff briefs, local verification status, and PRs against `eco/BACKLOG.adoc`.

---

## 1. Handoff Task Status

| Task | Title / Scope | Backlog Area | Brief | Primary Deliverables | Status | PR |
|---|---|---|---|---|---|---|
| **Task 32** | Single-event CDC handshake | Area 7 | [qwen-task-32-cdc-event.md](qwen-task-32-cdc-event.md) | rtl/cdc_event.sv, tb/tb_cdc_event.sv, tb/test_cdc_event.py | **HANDOFF READY** | — |
| **Task 33** | Dual-clock sample FIFO | Area 7 | [qwen-task-33-cdc-fifo.md](qwen-task-33-cdc-fifo.md) | rtl/cdc_fifo.sv, tb/tb_cdc_fifo.sv, tb/test_cdc_fifo.py | **HANDOFF READY** | — |
| **Task 34** | Vivado CDC report collection | Area 7 | [qwen-task-34-cdc-reports.md](qwen-task-34-cdc-reports.md) | tools/cdc_reports.tcl, tb/test_cdc_reports.py | **HANDOFF READY** | — |
| **Task 1** | `M3-RF-1` three-condition DL PER vs. RF SNR harness | Area 3 | [qwen-task-1-m3-rf-per-sim.md](qwen-task-1-m3-rf-per-sim.md) | `tools/sim_m3_per_snr.py`, `reference/tests/test_sim_m3_per_snr.py` | **MERGED** | [#44](https://github.com/lldroid958/wmas-spec/pull/44) |
| **Task 2 / 10** | `47`-tap half-band `96 kHz <-> 48 kHz` fixed-point model | Area 4 | [qwen-task-2-96k-halfband-bridge.md](qwen-task-2-96k-halfband-bridge.md) / [qwen-task-10-96k-halfband-bridge.md](qwen-task-10-96k-halfband-bridge.md) | `reference/wmas_ref/halfband_96k.py`, `reference/tests/test_halfband_96k.py` | **MERGED** | [#45](https://github.com/lldroid958/wmas-spec/pull/45) |
| **Task 3** | DL Control SC packer/unpacker & standby selector RTL | M2 / D §5–6 | [qwen-task-3-dl-ctrl-sc-rtl.md](qwen-task-3-dl-ctrl-sc-rtl.md) | `rtl/ctrl_sc_pack.sv`, `rtl/ctrl_sc_unpack.sv`, `rtl/ctrl_standby_sel.sv`, `tb/test_ctrl_sc_rtl.py` | **MERGED** | [#39](https://github.com/lldroid958/wmas-spec/pull/39) |
| **Task 4** | Short-block DL FEC trade study (`K=7` CC vs. CA-Polar / LDPC) | Area 2 | [qwen-task-4-dl-fec-trade-study.md](qwen-task-4-dl-fec-trade-study.md) | `tools/study_dl_fec_short_block.py`, `reference/tests/test_study_dl_fec_short_block.py` | **MERGED** | [#41](https://github.com/lldroid958/wmas-spec/pull/41) |
| **Task 5** | `M3-CLK-1` PLL phase-noise to EVM / SINR budget model | Area 1 | [qwen-task-5-pll-phase-noise-evm.md](qwen-task-5-pll-phase-noise-evm.md) | `tools/budget_pll_evm.py`, `reference/tests/test_budget_pll_evm.py` | **MERGED** | [#40](https://github.com/lldroid958/wmas-spec/pull/40) |
| **Task 6** | DL `2x2` CDD/SFBC vs. switched `D=1` diversity comparison | Area 2 | [qwen-task-6-2x2-cdd-sfbc-diversity.md](qwen-task-6-2x2-cdd-sfbc-diversity.md) | `tools/compare_dl_tx_div.py`, `reference/tests/test_compare_dl_tx_div.py` | **MERGED** | [#42](https://github.com/lldroid958/wmas-spec/pull/42) |
| **Task 7** | UL power control FSM & timing advance controller RTL | M2 / B §12–15 | [qwen-task-7-ul-power-control-ta-rtl.md](qwen-task-7-ul-power-control-ta-rtl.md) | `rtl/ul_pc_fsm.sv`, `rtl/ul_ta_ctrl.sv`, `tb/test_ul_pc_ta_rtl.py` | **MERGED** | [#38](https://github.com/lldroid958/wmas-spec/pull/38) |
| **Task 8** | `2.4 GHz` coexistence with Quad-Link `2.4-A/B` FHSS simulator | Area 5 | [qwen-task-8-2p4ghz-coex-quadlink-sim.md](qwen-task-8-2p4ghz-coex-quadlink-sim.md) | `tools/sim_coex_2p4ghz.py`, `reference/tests/test_sim_coex_2p4ghz.py` | **MERGED** | [#37](https://github.com/lldroid958/wmas-spec/pull/37) |
| **Task 9** | ADPCM stress, `C3` sync-reset & `D5` audio quality harness | C §5.2 / D5 | [qwen-task-9-adpcm-d5-audio-stress.md](qwen-task-9-adpcm-d5-audio-stress.md) | `tools/stress_adpcm_d5.py`, `reference/tests/test_stress_adpcm_d5.py` | **MERGED** | [#43](https://github.com/lldroid958/wmas-spec/pull/43) |
| **Task 11** | `C6` correlated-outage, burst-error & standby-slot hopping sim | Area 2 | [qwen-task-11-c6-outage-hopping-sim.md](qwen-task-11-c6-outage-hopping-sim.md) | `tools/sim_c6_outage_hopping.py`, `reference/tests/test_sim_c6_outage_hopping.py` | **MERGED** | [#49](https://github.com/lldroid958/wmas-spec/pull/49) |
| **Task 12** | RF front-end linearity, blocker/IMD3 desense & `D6` PA ACLR | Area 1 | [qwen-task-12-rf-linearity-blocker-budget.md](qwen-task-12-rf-linearity-blocker-budget.md) | `tools/budget_rf_linearity.py`, `reference/tests/test_budget_rf_linearity.py` | **MERGED** | [#48](https://github.com/lldroid958/wmas-spec/pull/48) |
| **Task 13** | Adaptive frequency & resource allocation trade study | Area 2 | [qwen-task-13-adaptive-alloc-study.md](qwen-task-13-adaptive-alloc-study.md) | `tools/study_adaptive_alloc.py`, `reference/tests/test_study_adaptive_alloc.py` | **MERGED** | [#50](https://github.com/lldroid958/wmas-spec/pull/50) |
| **Task 14** | Cross-project `spec.lock`, UL/DL latency & `RK-7` 4th-harmonic | Area 5 + GAP-5 | [qwen-task-14-cross-project-spec-lock.md](qwen-task-14-cross-project-spec-lock.md) | `tools/gen_spec_lock.py`, `reference/tests/test_gen_spec_lock.py` | **MERGED** | [#53](https://github.com/lldroid958/wmas-spec/pull/53) |
| **Task 15** | Open LVDS expansion protocol, `Artix-7 35T` pin/power/coex | Area 6 | [qwen-task-15-lvds-expansion-budget.md](qwen-task-15-lvds-expansion-budget.md) | `tools/budget_lvds_expansion.py`, `reference/tests/test_budget_lvds_expansion.py` | **MERGED** | [#52](https://github.com/lldroid958/wmas-spec/pull/52) |
| **Task 16** | `47`-tap half-band `96 kHz <-> 48 kHz` bridge RTL (`Q1.19`) | Area 4 | [qwen-task-16-96k-halfband-rtl.md](qwen-task-16-96k-halfband-rtl.md) | `rtl/hb96k_decim2.sv`, `rtl/hb96k_interp2.sv`, `tb/test_hb96k_rtl.py` | **MERGED** | [#56](https://github.com/lldroid958/wmas-spec/pull/56) |
| **Task 17** | LVDS expansion LEX v1 framer/deframer RTL (`Area 6`) | Area 6 | [qwen-task-17-lvds-exp-framer-rtl.md](qwen-task-17-lvds-exp-framer-rtl.md) | `rtl/lvds_exp_framer.sv`, `rtl/lvds_exp_deframer.sv`, `tb/test_lvds_exp_rtl.py` | **MERGED** | [#55](https://github.com/lldroid958/wmas-spec/pull/55) |
| **Task 18** | M3/M5 Quad-Link `2.4-A/B` FHSS sweep & Master Clock Tree validator | Area 5 | [qwen-task-18-m3-m5-coex-clk-validator.md](qwen-task-18-m3-m5-coex-clk-validator.md) | `tools/validate_m3_m5_coex_clk.py`, `reference/tests/test_validate_m3_m5_coex_clk.py` | **MERGED** | [#54](https://github.com/lldroid958/wmas-spec/pull/54) |
| **Task 19** | Base-Station `96 kHz <-> 48 kHz` Half-Band + `LEX v1` LVDS bridge top RTL | Area 4 + Area 6 | [qwen-task-19-hb96k-lvds-bridge-rtl.md](qwen-task-19-hb96k-lvds-bridge-rtl.md) | `rtl/hb96k_lvds_bridge_top.sv`, `tb/test_hb96k_lvds_bridge_rtl.py` | **MERGED** | [#61](https://github.com/lldroid958/wmas-spec/pull/61) |
| **Task 20** | End-to-end DL/UL radio latency & `GAP-5` (`LAT-16`) sensitivity analyzer | Area 5 + GAP-5 | [qwen-task-20-latency-gap5-analyzer.md](qwen-task-20-latency-gap5-analyzer.md) | `tools/analyze_latency_budget.py`, `reference/tests/test_analyze_latency_budget.py` | **MERGED** | [#60](https://github.com/lldroid958/wmas-spec/pull/60) |
| **Task 21** | M5 `2.4 GHz` mesh rendezvous, `Map 0` fallback & `D7` preload simulator | Area 5 + M5 | [qwen-task-21-m5-mesh-rendezvous-sim.md](qwen-task-21-m5-mesh-rendezvous-sim.md) | `tools/sim_m5_mesh_rendezvous.py`, `reference/tests/test_sim_m5_mesh_rendezvous.py` | **MERGED** | [#59](https://github.com/lldroid958/wmas-spec/pull/59) |
| **Task 22** | Unified `ctrl_plane_top` RTL (`remap_fsm` + standby sel + SC pack/unpack) | M2 / D §1–6 | [qwen-task-22-ctrl-plane-top-rtl.md](qwen-task-22-ctrl-plane-top-rtl.md) | `rtl/ctrl_plane_top.sv`, `tb/tb_ctrl_plane_top.sv`, `tb/ctrl_plane_top.mk`, `tb/test_ctrl_plane_top_rtl.py` | **MERGED** | [#66](https://github.com/lldroid958/wmas-spec/pull/66) |
| **Task 23** | End-to-end `L=48` CMFB + BFP + ADPCM + `D5` codec pipeline simulator | M2-COD-1/2 | [qwen-task-23-e2e-codec-pipeline-sim.md](qwen-task-23-e2e-codec-pipeline-sim.md) | `tools/sim_e2e_codec_pipeline.py`, `reference/tests/test_sim_e2e_codec_pipeline.py` | **MERGED** | [#67](https://github.com/lldroid958/wmas-spec/pull/67) |
| **Task 24** | `M4`/`M6` live link matrix, `D2` `B_c` sounding & compliance evaluator | M4 / M6 / D2 | [qwen-task-24-m4-m6-compliance-eval.md](qwen-task-24-m4-m6-compliance-eval.md) | `tools/eval_m4_m6_compliance.py`, `reference/tests/test_eval_m4_m6_compliance.py` | **MERGED** | [#64](https://github.com/lldroid958/wmas-spec/pull/64) |
| **Task 25** | CIEM `LEX v1` endpoint wrapper & `5V` aux-power interlock RTL | Area 6 | [qwen-task-25-lex-ciem-endpoint-rtl.md](qwen-task-25-lex-ciem-endpoint-rtl.md) | `rtl/lex_ciem_endpoint.sv`, `tb/tb_lex_ciem_endpoint.sv`, `tb/lex_ciem_endpoint.mk`, `tb/test_lex_ciem_endpoint_rtl.py` | **MERGED** | [#69](https://github.com/lldroid958/wmas-spec/pull/69) |
| **Task 26** | `M2-PHY-2` unified `phy_alloc_top` RTL (`tdd_timing_gen` + `phy_alloc_map`) | M2-PHY-2 | [qwen-task-26-phy-alloc-top-rtl.md](qwen-task-26-phy-alloc-top-rtl.md) | `rtl/phy_alloc_top.sv`, `tb/tb_phy_alloc_top.sv`, `tb/phy_alloc_top.mk`, `tb/test_phy_alloc_top_rtl.py` | **MERGED** | [#70](https://github.com/lldroid958/wmas-spec/pull/70) |
| **Task 27** | `M2-PHY-1` beltpack DFT CP-windowed channel smoother & pilot estimator | M2-PHY-1 | [qwen-task-27-dl-ch-est-cp-smoother.md](qwen-task-27-dl-ch-est-cp-smoother.md) | `tools/sim_dl_ch_est_cp_smoother.py`, `reference/tests/test_sim_dl_ch_est_cp_smoother.py` | **MERGED** | [#68](https://github.com/lldroid958/wmas-spec/pull/68) |
| **Task 28** | `UL-SYNC-COMB6` / `M2-PHY-1` 6-mic Symbol-9 comb-6 channel & timing/CFO sim | M2-PHY-1 / UL | [qwen-task-28-ul-sync-comb6-sim.md](qwen-task-28-ul-sync-comb6-sim.md) | `tools/sim_ul_sync_comb6.py`, `reference/tests/test_sim_ul_sync_comb6.py` | **MERGED** | [#73](https://github.com/lldroid958/wmas-spec/pull/73) |
| **Task 29** | `M2-PHY-UL` unified `ul_ctrl_sync_top` RTL (`ul_sync_est` + `ul_pc_fsm` + `ul_ta_ctrl`) | M2-PHY-UL / B §12–13 | [qwen-task-29-ul-ctrl-sync-top-rtl.md](qwen-task-29-ul-ctrl-sync-top-rtl.md) | `rtl/ul_ctrl_sync_top.sv`, `tb/tb_ul_ctrl_sync_top.sv`, `tb/ul_ctrl_sync_top.mk`, `tb/test_ul_ctrl_sync_top_rtl.py` | **MERGED** | [#74](https://github.com/lldroid958/wmas-spec/pull/74) |
| **Task 30** | Handheld Mic TX `Artix-7 35T` `LEX v1` endpoint wrapper RTL | Area 6 | [qwen-task-30-lex-mic-endpoint-rtl.md](qwen-task-30-lex-mic-endpoint-rtl.md) | `rtl/lex_mic_endpoint.sv`, `tb/tb_lex_mic_endpoint.sv`, `tb/lex_mic_endpoint.mk`, `tb/test_lex_mic_endpoint_rtl.py` | **MERGED** | [#75](https://github.com/lldroid958/wmas-spec/pull/75) |
| **Task 31** | Per-clock POR and PLL reset bridge RTL | Area 7 | [qwen-task-31-reset-bridge-rtl.md](qwen-task-31-reset-bridge-rtl.md) | `rtl/reset_bridge.sv`, `tb/tb_reset_bridge.sv`, `tb/reset_bridge.mk`, `tb/test_reset_bridge_rtl.py` | **HANDOFF READY** | — |

---

## 2. Remaining Post-M2 / Hardware-Gated Items (Not Yet Handed Off)

- **Optional follow-on RTL / ECO work (software-implementable once gated decisions settle):**
  - **96 kHz Half-Band Bridge RTL (`Area 4`):** `47`-tap symmetric half-band FIR in SystemVerilog + cocotb testbench (extending PR #45's Python fixed-point model).
  - **LVDS Expansion RTL & Dev Kit (`Area 6`):** SystemVerilog framer/deframer (`lvds_exp_framer.sv`) once Task 15's protocol and pre-PCB connector/pinout choices are approved.
  - **`GAP-5` (`LAT-16` known issue) ECO:** Deferred post-M2 freeze; requires `M3-LAT-2` mic output-stage measurement / human decision before editing `spec/` and `params/`.
  - **M3 / M5 Test Plan Updates (`Area 5`):** Updating `M3-RF-1` and `M5` procedures for Quad-Link `2.4-A/B` FHSS burst sweeps and co-owning the Master Clock Tree diagram.
  - **FPGA Top-Level CDC/RDC Prep (`Area 7`):** `xpm_cdc_*` / async-FIFO wrapper templates for `LEX v1` / audio / `AD936x` boundaries, `.xdc` clock-constraint templates, and a batch Vivado `report_cdc` / `report_clock_interaction` check script.
- **Hardware / Lab / Regulatory / v7 Gates (cannot be delegated as pure software tasks):**
  - Physical bench characterization: `M3-RF-1`, `M3-CLK-1`, `M3-LAT-2`, `M4`, `M5`.
  - M3-gated architecture decisions: `D1`, `D2` (venue `B_c` sounding), `D6` (PA ACLR), `D7` (mic `5.75%` vs. `51.75%` duty).
  - Full FPGA top-level Vivado CDC/RDC & timing signoff (`Area 7`) once board pinouts and PLL/MMCM clocking are finalized.
  - IMDA regulatory items 2–4 (`RQ-16`, `RQ-17`, `RQ-18` in `spec/sections/a-system.adoc`).
  - Hot-standby second `AD9361` (`RQ-22`), deferred to `v7`.

---

## 3. Handoff & Verification Rules

1. **Read-only external access:** External agents read `https://github.com/lldroid958/wmas-spec` (`main` only) and return complete, runnable files.
2. **Assumptions & zero fallbacks:** All non-repo estimates must be tagged `# ASSUMPTION:`, and `params/*.yaml` loaders must use zero silent fallbacks (`fallback_count == 0`).
3. **Local verification before PR:** Every returned deliverable must pass `py_compile`, `python -m unittest`, CLI smoke execution, and `python tools/derive_check.py` locally on a clean branch from `origin/main` before opening a PR.
4. **Protected layers:** Handoff tasks must never modify `spec/`, `params/`, `rtl/` (unless explicitly an RTL task), `freeze/`, or `reference/vectors/*.json` without a formal ECO.
