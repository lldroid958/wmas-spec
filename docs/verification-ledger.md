# Verification ledger

The owner is the test module that makes the checks.
Read the owner, its harness and all related shard inputs before editing.
Each cocotb row also includes the dependencies in its matching tb/<name>.mk.
All current evidence is simulation or Tcl harness evidence. No formal proofs or Verilator shards are registered.
Record proof input changes, sources, evidence and reviewer sign-off here before merge.

| Shard | Engine | Owner | Additional inputs |
| --- | --- | --- | --- |
| rtl:adpcm | cocotb | tb/test_adpcm_rtl.py |  |
| rtl:band0_dec_ms | cocotb | tb/test_band0_dec_ms.py |  |
| rtl:band0_enc | cocotb | tb/test_band0_bfp.py |  |
| rtl:cmfb | cocotb | tb/test_cmfb_rtl.py |  |
| rtl:codec_pack | cocotb | tb/test_codec_pack_rtl.py |  |
| rtl:ctrl_plane_top | cocotb | tb/test_ctrl_plane_top_rtl.py |  |
| rtl:ctrl_sc | cocotb | tb/test_ctrl_sc_rtl.py |  |
| rtl:hb96k | cocotb | tb/test_hb96k_rtl.py |  |
| rtl:hb96k_lvds_bridge | cocotb | tb/test_hb96k_lvds_bridge_rtl.py |  |
| rtl:lex_ciem_endpoint | cocotb | tb/test_lex_ciem_endpoint_rtl.py |  |
| rtl:lex_mic_endpoint | cocotb | tb/test_lex_mic_endpoint_rtl.py |  |
| rtl:lvds_exp | cocotb | tb/test_lvds_exp_rtl.py |  |
| rtl:phy_alloc_top | cocotb | tb/test_phy_alloc_top_rtl.py |  |
| rtl:phy_sync | cocotb | tb/test_phy_sync_rtl.py |  |
| rtl:phy_timing | cocotb | tb/test_phy_timing.py |  |
| rtl:plc | cocotb | tb/test_plc_rtl.py |  |
| rtl:remap_limiter | cocotb | tb/test_remap_limiter.py |  |
| rtl:reset_bridge | cocotb | tb/test_reset_bridge_rtl.py |  |
| rtl:subband_codec | cocotb | tb/test_subband_codec_rtl.py |  |
| rtl:ul_ctrl_sync_top | cocotb | tb/test_ul_ctrl_sync_top_rtl.py |  |
| rtl:ul_pc_ta | cocotb | tb/test_ul_pc_ta_rtl.py |  |
| rtl:cdc_event | icarus | tb/test_cdc_event.py | tb/tb_cdc_event.sv rtl/cdc_event.sv |
| rtl:cdc_level | icarus | tb/test_cdc_level.py | tb/tb_cdc_level.sv rtl/cdc_level.sv |
| rtl:cdc_stream | icarus | tb/test_cdc_stream.py | tb/tb_cdc_stream.sv rtl/cdc_fifo.sv rtl/cdc_stream.sv |
| rtl:cdc_fifo | icarus | tb/test_cdc_fifo.py | tb/tb_cdc_fifo.sv rtl/cdc_fifo.sv |
| rtl:event_pause | icarus | tb/test_event_pause.py | tb/tb_event_pause.sv rtl/cdc_event.sv |
| rtl:fifo_min | icarus | tb/test_fifo_min.py | tb/tb_fifo_min.sv rtl/cdc_fifo.sv |
| rtl:reset_pair | icarus | tb/test_reset_pair.py | tb/tb_reset_pair.sv rtl/reset_bridge.sv |
| rtl:stream_stall | icarus | tb/test_stream_stall.py | tb/tb_stream_stall.sv rtl/cdc_fifo.sv rtl/cdc_stream.sv |
| rtl:clock_constraints | tcl | tb/test_clock_constraints.py | tools/clock_constraints.tcl |
| rtl:cdc_reports | tcl | tb/test_cdc_reports.py | tools/cdc_reports.tcl |
| rtl:level_pause | icarus | tb/test_level_pause.py | tb/tb_level_pause.sv rtl/cdc_level.sv |
| rtl:stream_width | icarus | tb/test_stream_width.py | tb/tb_stream_width.sv rtl/cdc_fifo.sv rtl/cdc_stream.sv |
| rtl:ms_roundtrip | icarus | tb/test_ms_roundtrip.py | tb/tb_ms_roundtrip.sv rtl/ms_forward_25bit.sv rtl/ms_inverse_25bit.sv |
| rtl:limiter_recovery | icarus | tb/test_limiter_recovery.py | tb/tb_limiter_recovery.sv rtl/safety_limiter_clip.sv |
| rtl:ctrl_sc_roundtrip | icarus | tb/test_ctrl_sc_roundtrip.py | tb/tb_ctrl_sc_roundtrip.sv rtl/ctrl_crc16.sv rtl/ctrl_sc_pack.sv rtl/ctrl_sc_unpack.sv |
| rtl:tpdf_prng_edges | icarus | tb/test_tpdf_prng_edges.py | tb/tb_tpdf_prng_edges.sv rtl/tpdf_prng.sv |
| rtl:remap_fsm_edges | icarus | tb/test_remap_fsm_edges.py | tb/tb_remap_fsm_edges.sv rtl/remap_fsm.sv |
| rtl:ctrl_standby_sel_edges | icarus | tb/test_ctrl_standby_sel_edges.py | tb/tb_ctrl_standby_sel_edges.sv rtl/ctrl_standby_sel.sv |
| rtl:plc_band0_edges | icarus | tb/test_plc_band0_edges.py | tb/tb_plc_band0_edges.sv rtl/plc_band0.sv |
| rtl:tdd_timing_edges | icarus | tb/test_tdd_timing_edges.py | tb/tb_tdd_timing_edges.sv rtl/tdd_timing_gen.sv |
| rtl:ul_pc_fsm_edges | icarus | tb/test_ul_pc_fsm_edges.py | tb/tb_ul_pc_fsm_edges.sv rtl/ul_pc_fsm.sv |
| rtl:ul_ta_ctrl_edges | icarus | tb/test_ul_ta_ctrl_edges.py | tb/tb_ul_ta_ctrl_edges.sv rtl/ul_ta_ctrl.sv |
| rtl:phy_alloc_map_edges | icarus | tb/test_phy_alloc_map_edges.py | tb/tb_phy_alloc_map_edges.sv rtl/phy_alloc_map.sv |
| rtl:lvds_exp_edges | icarus | tb/test_lvds_exp_edges.py | tb/tb_lvds_exp_edges.sv rtl/ctrl_crc16.sv rtl/lvds_exp_framer.sv rtl/lvds_exp_deframer.sv |
| rtl:ctrl_crc16_edges | icarus | tb/test_ctrl_crc16_edges.py | tb/tb_ctrl_crc16_edges.sv rtl/ctrl_crc16.sv |
| rtl:dl_sync_corr_edges | icarus | tb/test_dl_sync_corr_edges.py | tb/tb_dl_sync_corr_edges.sv rtl/dl_sync_corr.sv |
| rtl:ul_sync_est_edges | icarus | tb/test_ul_sync_est_edges.py | tb/tb_ul_sync_est_edges.sv rtl/ul_sync_est.sv |
| rtl:codec_pack_edges | icarus | tb/test_codec_pack_edges.py | tb/tb_codec_pack_edges.sv rtl/codec_pack_tx.sv rtl/codec_unpack_rx.sv |
| rtl:adpcm_edges | icarus | tb/test_adpcm_edges.py | tb/tb_adpcm_edges.sv rtl/tpdf_prng.sv rtl/adpcm_dec.sv rtl/adpcm_enc.sv |
| rtl:band0_bfp_edges | icarus | tb/test_band0_bfp_edges.py | tb/tb_band0_bfp_edges.sv rtl/tpdf_prng.sv rtl/band0_bfp_enc.sv rtl/band0_bfp_dec.sv |
| rtl:cmfb_edges | icarus | tb/test_cmfb_edges.py | tb/tb_cmfb_edges.sv rtl/cmfb_analysis.sv rtl/cmfb_synthesis.sv |
| rtl:hb96k_edges | icarus | tb/test_hb96k_edges.py | tb/tb_hb96k_edges.sv rtl/hb96k_decim2.sv rtl/hb96k_interp2.sv |
| rtl:wmas_base_top | icarus | tb/test_wmas_base_top.py | tb/tb_wmas_base_top.sv rtl/wmas_base_zynq7020_top.sv |
| rtl:wmas_iem_top | icarus | tb/test_wmas_iem_top.py | tb/tb_wmas_iem_top.sv rtl/wmas_iem_artix35t_top.sv |
| rtl:wmas_mic_top | icarus | tb/test_wmas_mic_top.py | tb/tb_wmas_mic_top.sv rtl/wmas_mic_artix35t_top.sv |
| rtl:wmas_endpoint_constraints | tcl | tb/test_wmas_endpoint_constraints.py | tools/wmas_endpoint_constraints.tcl tools/clock_constraints.tcl tools/cdc_reports.tcl constraints/wmas_endpoints_template.xdc |
| rtl:phy_qam_interleave | icarus | tb/test_phy_qam_interleave.py | tb/tb_phy_qam_interleave.sv rtl/phy_qam_mod.sv rtl/phy_qam_demap_llr.sv rtl/phy_interleaver.sv |
| rtl:phy_fec_k7 | icarus | tb/test_phy_fec_k7.py | tb/tb_phy_fec_k7.sv rtl/phy_conv_enc_k7.sv rtl/phy_viterbi_k7.sv |
| rtl:phy_eq_mrc | icarus | tb/test_phy_eq_mrc.py | tb/tb_phy_eq_mrc.sv rtl/phy_dl_ch_est_smoother.sv rtl/phy_eq_1tap.sv rtl/phy_ul_mrc_2x2.sv |
