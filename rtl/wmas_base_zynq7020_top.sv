// =============================================================================
// rtl/wmas_base_zynq7020_top.sv -- Area 7 pre-bitstream unified FPGA top-level
// integration wrapper for the 1U Base Station (Zynq-7020).
//
// Instantiates existing rtl/*.sv subsystems unchanged behind structural
// CDC/RDC primitives (reset_bridge, cdc_event, cdc_fifo, cdc_level, cdc_stream):
//   * clk_fabric domain (40.000 MHz ref / PLL-derived folded fabric clock
//     running 9.60 MSPS via sample_en):
//       - phy_alloc_top     (tdd_timing_gen + phy_alloc_map, dev_sel=2 base)
//       - ctrl_plane_top    (remap_fsm + standby sel + DL ctrl SC pack/unpack)
//       - ul_ctrl_sync_top  (Symbol-9 comb-6 est + TA ctrl + D4 PC FSM)
//       - wmas_subband_enc  (Mode 0 DL stereo subband encoder slice)
//   * clk_audio domain (96 kHz / 48 kHz host bridge processing clock):
//       - hb96k_lvds_bridge_top (ENDPOINT_TYPE=0, stereo 96k<->48k + LEX v1)
//   * clk_lex domain (external LEX v1 LVDS expansion interface clock):
//       - CDC-buffered TX/RX word streams, control snapshots, event pulses,
//         and quasi-static status flags.
//
// Clock/reset assumptions:
// # ASSUMPTION: clk_fabric (nominal 96.0 MHz folded from 40.000 MHz ref /
//   M3-CLK-1 PLL for 9.60 MSPS @ 10 clk/sample), clk_audio (96 kHz/48 kHz host
//   bridge domain), and clk_lex (external LEX v1 LVDS word clock) are treated
//   as mutually asynchronous at top-level CDC/RDC boundaries.
// # ASSUMPTION: por_n (active-low) and pll_locked_* (active-high) are clean,
//   deglitched asynchronous sources; each domain receives its own reset_bridge.
// # ASSUMPTION: coordinated flush inputs (fab_flush, aud_flush, lex_flush)
//   must follow the cdc_fifo/cdc_stream contract: quiesce traffic, assert all
//   domain flushes with all clocks running, release write domain first.
// # ASSUMPTION: sample_en must be held low during coordinated flush/restart so
//   frame_tick strobes and telemetry snapshots do not fire while any dst
//   domain is still in reset (cdc_event no-accept-during-flush rule).
// # ASSUMPTION: AUDIO_FIFO_DEPTH=16, LEX_FIFO_DEPTH=16, META_FIFO_DEPTH=8, and
//   CDC_SYNC_STAGES=2 are integration defaults, not params/*.yaml values.
// # ASSUMPTION: one wmas_subband_enc instance represents a single Mode 0 DL
//   stereo-pair encoder slice; 10-pair (or 8-pair fallback) channelization is
//   above/outside this integration wrapper.
// # ASSUMPTION: mesh_tx_enable_base changes at most twice per superframe
//   (~172.5 us minimum interval >> clk_lex period), so cdc_level is safe when
//   clk_lex is actively running at word rate.
// # ASSUMPTION: rx_telem / ctrl snapshot CDC carries {frame_count[15:0],
//   tdd_phase[3:0], ta_samples[2:0], tpc_cmd[1:0], fsm_state,
//   selected_standby_slot[IDX_W-1:0], selected_standby_valid,
//   remap_no_candidate, 1'b0} (width 29 + IDX_W) from clk_fabric to clk_lex.
//
// No timing exceptions or vendor primitives are instantiated here; run Vivado
// report_cdc / report_clock_interaction (tools/cdc_reports.tcl) with top-level
// constraints (tools/wmas_endpoint_constraints.tcl) before bitstream build.
// =============================================================================
`default_nettype none
module wmas_base_zynq7020_top #(
    parameter integer LANES            = 1,
    parameter integer TELEM_BYTES      = 8,
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,
    parameter [15:0]  CAPABILITY_MASK  = 16'h0001,
    parameter integer MAX_CANDS        = 8,
    parameter integer IDX_W            = 3,
    parameter integer FREQ_W           = 24,
    parameter [FREQ_W-1:0] MIN_SEP_KHZ = 24'd16000,
    parameter integer NLANE_UL         = 3,
    parameter integer NTONE_UL         = 30,
    parameter integer CPS_UL           = 10,
    parameter         F_PH             = "ul_phasor.mem",
    parameter         F_PIL            = "ul_pilot.mem",
    parameter integer AUDIO_FIFO_DEPTH = 16,  // # ASSUMPTION: power of 2 >= 2
    parameter integer LEX_FIFO_DEPTH   = 16,  // # ASSUMPTION: power of 2 >= 2
    parameter integer META_FIFO_DEPTH  = 8,   // # ASSUMPTION: power of 2 >= 2
    parameter integer CDC_SYNC_STAGES  = 2    // # ASSUMPTION: >= 2
) (
    // ---- Asynchronous clocks & reset/PLL-lock sources ----
    input  wire                         clk_fabric,
    input  wire                         clk_audio,
    input  wire                         clk_lex,
    input  wire                         por_n,
    input  wire                         pll_locked_fabric,
    input  wire                         pll_locked_audio,
    input  wire                         pll_locked_lex,
    // ---- Synchronized reset observability (per domain) ----
    output wire                         rst_n_fabric,
    output wire                         rst_n_audio,
    output wire                         rst_n_lex,
    // ---- Coordinated FIFO/stream flush (synchronous to own domain) ----
    input  wire                         fab_flush,
    input  wire                         aud_flush,
    input  wire                         lex_flush,

    // ---- Fabric / RF domain: PHY allocation & TDD timing ----
    input  wire                         sample_en,
    input  wire                         align_pulse,
    input  wire                         frame_cnt_load,
    input  wire [23:0]                  frame_cnt_load_val,
    input  wire                         mode_8pair,
    input  wire [3:0]                   dl_pair_idx,
    input  wire [5:0]                   dl_cluster_idx,
    input  wire [2:0]                   ul_mic_idx,
    input  wire [4:0]                   ul_slot_idx,
    output wire [12:0]                  sample_idx,
    output wire [3:0]                   tdd_phase,
    output wire [23:0]                  frame_count,
    output wire                         frame_tick,
    output wire                         dl_alloc_valid,
    output wire                         ul_alloc_valid,
    output wire [3:0]                   dl_pair_owner,
    output wire [2:0]                   ul_mic_owner,
    output wire                         mesh_tx_enable_base,

    // ---- Fabric / RF domain: Control plane ----
    input  wire                         remap_enable,
    input  wire [3:0]                   epoch,
    input  wire                         fsm_init_start,
    input  wire signed [15:0]           primary_snr_q88,
    input  wire                         ctrl_snr_ovr_en,
    input  wire signed [15:0]           ctrl_snr_ovr_q88,
    input  wire [FREQ_W-1:0]            primary_freq_khz,
    input  wire [MAX_CANDS*FREQ_W-1:0]  cand_freq_khz,
    input  wire [MAX_CANDS-1:0]         cand_valid,
    input  wire [3:0]                   active_map_id,
    input  wire [3:0]                   remap_map_id,
    input  wire [11:0]                  remap_activation_delta,
    input  wire                         rx_sc_valid,
    input  wire [79:0]                  rx_sc_bits,
    output wire                         tx_sc_valid,
    output wire [79:0]                  tx_sc_bits,
    output wire                         remap_triggered,
    output wire                         return_triggered,
    output wire                         fsm_out_valid,
    output wire                         fsm_state,
    output wire [IDX_W-1:0]             selected_standby_slot,
    output wire                         selected_standby_valid,
    output wire                         remap_no_candidate,
    output wire                         rx_payload_valid,
    output wire                         rx_crc_ok,

    // ---- Fabric / RF domain: UL sync / TA / D4 power control ----
    input  wire                         ul_sym_start,
    input  wire signed [11:0]           ul_s_i,
    input  wire signed [11:0]           ul_s_q,
    input  wire [2:0]                   ul_mic_sel,
    input  wire [4:0]                   ul_tone_idx,
    input  wire                         ta_err_ovr_en,
    input  wire                         ta_ovr_valid,
    input  wire signed [7:0]            ta_err_ovr,
    input  wire                         pc_valid,
    input  wire                         reset_erp,
    input  wire signed [15:0]           rx_power_dbm_q8,
    output wire                         ul_est_done,
    output wire signed [15:0]           ul_snr_q88,
    output wire [2:0]                   ta_samples,
    output wire [1:0]                   ta_adj_dir,
    output wire                         ta_out_valid,
    output wire [1:0]                   tpc_cmd,
    output wire signed [15:0]           tx_erp_dbm_q8,
    output wire                         pc_out_valid,

    // ---- Fabric / RF domain: DL Mode 0 subband encoder slice ----
    input  wire                         enc_pad42,
    input  wire                         enc_anchor_ovr,
    input  wire [13:0]                  enc_anchor_val,
    output wire                         enc_in_ready,
    output wire                         enc_tx_busy,
    output wire                         enc_tx_bit,
    output wire                         enc_tx_bit_valid,
    output wire [8:0]                   enc_tx_bit_idx,
    output wire                         enc_tx_last,
    output wire                         enc_frame_done,
    output wire [6:0]                   enc_frame_idx,

    // ---- Fabric / RF domain: 48 kHz stereo RF RX -> audio bridge CDC ----
    input  wire                         rf_rx_48k_valid,
    input  wire [23:0]                  rf_rx_48k_l,
    input  wire [23:0]                  rf_rx_48k_r,
    output wire                         rf_rx_48k_ready,

    // ---- Fabric / RF domain: control snapshot FIFO + CDC status ----
    input  wire                         ctrl_snap_push,
    output wire                         ctrl_snap_w_full,
    output wire                         ft_cdc_drop_sticky,
    output wire                         remap_cdc_drop_sticky,
    output wire                         fab_bridge_tx_drop_sticky,
    output wire                         fab_lex_rx_crc_ok,

    // ---- Audio domain (clk_audio): 96 kHz host audio <-> half-band bridge ----
    input  wire                         host_96k_valid,
    input  wire [23:0]                  host_96k_l,
    input  wire [23:0]                  host_96k_r,
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx,
    output wire                         host_96k_rx_valid,
    output wire [23:0]                  host_96k_rx_even_l,
    output wire [23:0]                  host_96k_rx_odd_l,
    output wire [23:0]                  host_96k_rx_even_r,
    output wire [23:0]                  host_96k_rx_odd_r,
    output wire                         aud_bridge_tx_drop_sticky,
    output wire                         aud_tx_cdc_drop_sticky,
    output wire                         aud_frame_tick,
    output wire                         aud_fsm_state,
    output wire                         aud_lex_rx_frame_valid,
    output wire                         aud_lex_rx_crc_ok,
    output wire [23:0]                  aud_lex_rx_audio_l,
    output wire [23:0]                  aud_lex_rx_audio_r,

    // ---- External LEX v1 domain (clk_lex) ----
    output wire                         lex_tx_valid,
    input  wire                         lex_tx_ready,
    output wire                         lex_tx_frame_sync,
    output wire [LANES-1:0]             lex_tx_data,
    input  wire                         lex_rx_valid,
    output wire                         lex_rx_ready,
    input  wire [LANES-1:0]             lex_rx_data,
    input  wire                         lex_snap_rd_en,
    output wire                         lex_snap_empty,
    output wire [28+IDX_W:0]            lex_snap_data,
    output wire                         lex_remap_pulse,
    output wire                         lex_fab_pll_locked,
    output wire                         lex_mesh_tx_enable_base
);
  localparam integer TELEM_W     = (TELEM_BYTES > 0) ? (TELEM_BYTES * 8) : 2;
  localparam integer SNAP_W      = 29 + IDX_W;

  // ===========================================================================
  // 1. Per-domain async-assert / sync-release reset bridges (Area 7 RDC)
  // ===========================================================================
  reset_bridge u_rst_fabric (
      .clk        (clk_fabric),
      .por_n      (por_n),
      .pll_locked (pll_locked_fabric),
      .rst_n      (rst_n_fabric)
  );

  reset_bridge u_rst_audio (
      .clk        (clk_audio),
      .por_n      (por_n),
      .pll_locked (pll_locked_audio),
      .rst_n      (rst_n_audio)
  );

  reset_bridge u_rst_lex (
      .clk        (clk_lex),
      .por_n      (por_n),
      .pll_locked (pll_locked_lex),
      .rst_n      (rst_n_lex)
  );

  // ===========================================================================
  // 2. clk_fabric domain: PHY allocation, control plane, UL sync, DL encoder
  // ===========================================================================
  wire        phy_frame_tick_lvl;
  wire        phy_frame_tick_pulse = sample_en && phy_frame_tick_lvl;
  wire        ctrl_tx_busy_unused;
  wire        ctrl_rx_busy_unused;
  wire        ul_busy_unused;
  wire        ul_est_valid_unused;
  wire signed [15:0] ctrl_snr_mux = ctrl_snr_ovr_en ? ctrl_snr_ovr_q88 : ul_snr_q88;

  phy_alloc_top u_phy_alloc (
      .clk                    (clk_fabric),
      .rst_n                  (rst_n_fabric),
      .sample_en              (sample_en),
      .align_pulse            (align_pulse),
      .frame_cnt_load         (frame_cnt_load),
      .frame_cnt_load_val     (frame_cnt_load_val),
      .dev_sel                (2'd2),                 // 1U Base Station
      .ext_rx                 (1'b0),
      .sample_idx             (sample_idx),
      .tdd_phase              (tdd_phase),
      .sym_idx                (),
      .sym_sample_idx         (),
      .dl_data_sym            (),
      .ul_data_sym            (),
      .dl_sync_active         (),
      .dl_data_active         (),
      .dl_active              (),
      .ul_sync_active         (),
      .ul_data_active         (),
      .ul_active              (),
      .guard1_active          (),
      .guard2_active          (),
      .guard_active           (),
      .ta_active              (),
      .frame_tick             (phy_frame_tick_lvl),
      .sym_tick               (),
      .frame_count            (frame_count),
      .mesh_tx_enable         (),
      .mesh_tx_enable_bp      (),
      .mesh_tx_enable_mic     (),
      .mesh_tx_enable_mic_ext (),
      .mesh_tx_enable_base    (mesh_tx_enable_base),
      .mode_8pair             (mode_8pair),
      .dl_pair_idx            (dl_pair_idx),
      .dl_cluster_idx         (dl_cluster_idx),
      .ul_mic_idx             (ul_mic_idx),
      .ul_slot_idx            (ul_slot_idx),
      .dl_n                   (),
      .ul_u                   (),
      .dl_alloc_valid         (dl_alloc_valid),
      .ul_alloc_valid         (ul_alloc_valid),
      .dl_pair_owner          (dl_pair_owner),
      .ul_mic_owner           (ul_mic_owner),
      .dl_pair_c0             (),
      .dl_pair_c1             (),
      .dl_pair_c2             (),
      .dl_pair_c3             (),
      .dl_pair_c4             (),
      .dl_pair_c4_valid       (),
      .ul_mic_k0              (),
      .ul_mic_k1              (),
      .ul_mic_k2              (),
      .ul_mic_k3              (),
      .ul_mic_k4              (),
      .dl_pilot_bins          (),
      .dl_ctrl_bins           (),
      .dl_cluster_bins        (),
      .ul_slot_bins           ()
  );

  assign frame_tick = phy_frame_tick_pulse;

  ctrl_plane_top #(
      .MAX_CANDS   (MAX_CANDS),
      .IDX_W       (IDX_W),
      .FREQ_W      (FREQ_W),
      .MIN_SEP_KHZ (MIN_SEP_KHZ)
  ) u_ctrl_plane (
      .clk                      (clk_fabric),
      .rst_n                    (rst_n_fabric),
      .frame_tick               (phy_frame_tick_pulse),
      .remap_enable             (remap_enable),
      .frame_seq                (frame_count),
      .epoch                    (epoch),
      .fsm_init_start           (fsm_init_start),
      .primary_snr_q88          (primary_snr_q88),
      .snr_q88                  (ctrl_snr_mux),
      .primary_freq_khz         (primary_freq_khz),
      .cand_freq_khz            (cand_freq_khz),
      .cand_valid               (cand_valid),
      .active_map_id            (active_map_id),
      .remap_map_id             (remap_map_id),
      .remap_activation_delta   (remap_activation_delta),
      .tx_busy                  (ctrl_tx_busy_unused),
      .tx_dropped               (),
      .tx_drop_sticky           (),
      .tx_sc_valid              (tx_sc_valid),
      .tx_sc_bits               (tx_sc_bits),
      .tx_frame_seq             (),
      .remap_triggered          (remap_triggered),
      .return_triggered         (return_triggered),
      .fsm_out_valid            (fsm_out_valid),
      .fsm_state                (fsm_state),
      .cooldown_active          (),
      .cooldown_cnt             (),
      .standby_cnt              (),
      .ema_q816                 (),
      .selected_standby_slot    (selected_standby_slot),
      .selected_standby_freq_khz(),
      .selected_standby_valid   (selected_standby_valid),
      .standby_sel_valid        (),
      .remap_no_candidate       (remap_no_candidate),
      .rx_sc_valid              (rx_sc_valid),
      .rx_sc_bits               (rx_sc_bits),
      .rx_busy                  (ctrl_rx_busy_unused),
      .rx_dropped               (),
      .rx_drop_sticky           (),
      .rx_payload_valid         (rx_payload_valid),
      .rx_crc_ok                (rx_crc_ok),
      .rx_tail_zero_ok          (),
      .rx_epoch                 (),
      .rx_next_epoch            (),
      .rx_activation_delta      (),
      .rx_map_id                (),
      .rx_reserved              (),
      .rx_tail                  (),
      .rx_crc                   (),
      .rx_calc_crc              ()
  );

  ul_ctrl_sync_top #(
      .NLANE (NLANE_UL),
      .NTONE (NTONE_UL),
      .CPS   (CPS_UL),
      .F_PH  (F_PH),
      .F_PIL (F_PIL)
  ) u_ul_ctrl_sync (
      .clk                (clk_fabric),
      .rst_n              (rst_n_fabric),
      .sample_en          (sample_en),
      .sym_start          (ul_sym_start),
      .s_i                (ul_s_i),
      .s_q                (ul_s_q),
      .mic_sel            (ul_mic_sel),
      .busy               (ul_busy_unused),
      .done               (ul_est_done),
      .est_valid          (ul_est_valid_unused),
      .tau_q106           (),
      .est_ta_samples     (),
      .cfo_df_q15         (),
      .snr_q88            (ul_snr_q88),
      .tone_idx           (ul_tone_idx),
      .h_i                (),
      .h_q                (),
      .ta_err_ovr_en      (ta_err_ovr_en),
      .ta_ovr_valid       (ta_ovr_valid),
      .ta_err_ovr         (ta_err_ovr),
      .timing_err_samples (),
      .ta_samples         (ta_samples),
      .ta_adj_dir         (ta_adj_dir),
      .ta_out_valid       (ta_out_valid),
      .pc_valid           (pc_valid),
      .reset_erp          (reset_erp),
      .rx_power_dbm_q8    (rx_power_dbm_q8),
      .tpc_cmd            (tpc_cmd),
      .tx_erp_dbm_q8      (tx_erp_dbm_q8),
      .pc_out_valid       (pc_out_valid)
  );

  // Audio TX stream crossing (clk_audio -> clk_fabric) into DL encoder.
  wire        aud_tx_cdc_valid;
  wire [47:0] aud_tx_cdc_data;
  wire signed [23:0] enc_in_l = aud_tx_cdc_data[47:24];
  wire signed [23:0] enc_in_r = aud_tx_cdc_data[23:0];

  wmas_subband_enc u_codec_enc (
      .clk            (clk_fabric),
      .rst_n          (rst_n_fabric),
      .i_valid        (aud_tx_cdc_valid),
      .i_l            (enc_in_l),
      .i_r            (enc_in_r),
      .o_in_ready     (enc_in_ready),
      .i_pad42        (enc_pad42),
      .i_anchor_ovr   (enc_anchor_ovr),
      .i_anchor_val   (enc_anchor_val),
      .o_tx_busy      (enc_tx_busy),
      .o_tx_bit       (enc_tx_bit),
      .o_tx_bit_valid (enc_tx_bit_valid),
      .o_tx_bit_idx   (enc_tx_bit_idx),
      .o_tx_last      (enc_tx_last),
      .o_busy         (),
      .o_frame_done   (enc_frame_done),
      .o_frame_idx    (enc_frame_idx),
      .o_anchor_dbg   ()
  );

  // ===========================================================================
  // 3. clk_audio domain: 96 kHz <-> 48 kHz half-band bridge + LEX v1 framer
  // ===========================================================================
  wire             hb_rf48_tx_valid;
  wire [23:0]      hb_rf48_tx_l;
  wire [23:0]      hb_rf48_tx_r;
  wire             hb_rf48_rx_valid;
  wire [47:0]      hb_rf48_rx_data;
  wire             hb_lvds_tx_valid;
  wire             hb_lvds_tx_sync;
  wire [LANES-1:0] hb_lvds_tx_data;
  wire             hb_lvds_rx_valid;
  wire             hb_lvds_rx_ready;
  wire [LANES-1:0] hb_lvds_rx_data;
  wire             hb_rx_crc_ok_w;
  wire             hb_tx_drop_sticky_w;
  wire [TELEM_W-1:0] hb_rx_telem_unused;

  hb96k_lvds_bridge_top #(
      .LANES            (LANES),
      .TELEM_BYTES      (TELEM_BYTES),
      .ENDPOINT_TYPE    (2'd0),
      .PROTOCOL_VERSION (PROTOCOL_VERSION),
      .CAPABILITY_MASK  (CAPABILITY_MASK)
  ) u_hb96k_bridge (
      .clk                (clk_audio),
      .rst_n              (rst_n_audio),
      .host_96k_valid     (host_96k_valid),
      .host_96k_l         (host_96k_l),
      .host_96k_r         (host_96k_r),
      .rf_48k_tx_valid    (hb_rf48_tx_valid),
      .rf_48k_tx_l        (hb_rf48_tx_l),
      .rf_48k_tx_r        (hb_rf48_tx_r),
      .rf_48k_rx_valid    (hb_rf48_rx_valid),
      .rf_48k_rx_l        (hb_rf48_rx_data[47:24]),
      .rf_48k_rx_r        (hb_rf48_rx_data[23:0]),
      .host_96k_rx_valid  (host_96k_rx_valid),
      .host_96k_rx_even_l (host_96k_rx_even_l),
      .host_96k_rx_odd_l  (host_96k_rx_odd_l),
      .host_96k_rx_even_r (host_96k_rx_even_r),
      .host_96k_rx_odd_r  (host_96k_rx_odd_r),
      .sample_in_frame    (),
      .frame_counter      (),
      .tdd_phase          (),
      .telem_tx           (telem_tx),
      .framer_busy        (),
      .tx_dropped         (),
      .tx_drop_sticky     (hb_tx_drop_sticky_w),
      .lvds_tx_valid      (hb_lvds_tx_valid),
      .lvds_tx_frame_sync (hb_lvds_tx_sync),
      .lvds_tx_data       (hb_lvds_tx_data),
      .lvds_rx_valid      (hb_lvds_rx_valid),
      .lvds_rx_data       (hb_lvds_rx_data),
      .lvds_rx_ready      (hb_lvds_rx_ready),
      .rx_frame_valid     (aud_lex_rx_frame_valid),
      .rx_crc_ok          (hb_rx_crc_ok_w),
      .rx_len_match       (),
      .rx_audio_l         (aud_lex_rx_audio_l),
      .rx_audio_r         (aud_lex_rx_audio_r),
      .rx_tdd_phase       (),
      .rx_frame_counter   (),
      .rx_telem           (hb_rx_telem_unused),
      .rx_protocol_version(),
      .rx_endpoint_type   (),
      .rx_fs_mode         (),
      .rx_lanes_log2      (),
      .rx_reserved        (),
      .rx_capability_mask (),
      .rx_n_audio_slots   (),
      .rx_telem_len       (),
      .rx_crc             (),
      .rx_calc_crc        ()
  );

  assign aud_bridge_tx_drop_sticky = hb_tx_drop_sticky_w;
  assign aud_lex_rx_crc_ok         = hb_rx_crc_ok_w;

  // ===========================================================================
  // 4. Structural CDC bridges (cdc_stream, cdc_fifo, cdc_event, cdc_level)
  // ===========================================================================

  // 4a. Audio TX stream: clk_audio -> clk_fabric (hb96k 48k TX -> subband enc)
  wire aud_tx_cdc_s_ready;
  reg  aud_tx_cdc_drop_r;
  always @(posedge clk_audio) begin
    if (!rst_n_audio)
      aud_tx_cdc_drop_r <= 1'b0;
    else if (hb_rf48_tx_valid && !aud_tx_cdc_s_ready)
      aud_tx_cdc_drop_r <= 1'b1;
  end
  assign aud_tx_cdc_drop_sticky = aud_tx_cdc_drop_r;

  cdc_stream #(
      .DATA_W (48),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_aud_tx_stream (
      .w_clk   (clk_audio),
      .w_rst_n (rst_n_audio),
      .w_flush (aud_flush),
      .s_valid (hb_rf48_tx_valid),
      .s_ready (aud_tx_cdc_s_ready),
      .s_data  ({hb_rf48_tx_l, hb_rf48_tx_r}),
      .r_clk   (clk_fabric),
      .r_rst_n (rst_n_fabric),
      .r_flush (fab_flush),
      .m_valid (aud_tx_cdc_valid),
      .m_ready (enc_in_ready),
      .m_data  (aud_tx_cdc_data)
  );

  // 4b. Audio RX stream: clk_fabric -> clk_audio (48k RF RX -> hb96k interp)
  // # ASSUMPTION: hb96k_interp2 is a non-backpressured continuous sink (m_ready=1).
  cdc_stream #(
      .DATA_W (48),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_aud_rx_stream (
      .w_clk   (clk_fabric),
      .w_rst_n (rst_n_fabric),
      .w_flush (fab_flush),
      .s_valid (rf_rx_48k_valid),
      .s_ready (rf_rx_48k_ready),
      .s_data  ({rf_rx_48k_l, rf_rx_48k_r}),
      .r_clk   (clk_audio),
      .r_rst_n (rst_n_audio),
      .r_flush (aud_flush),
      .m_valid (hb_rf48_rx_valid),
      .m_ready (1'b1),
      .m_data  (hb_rf48_rx_data)
  );

  // 4c. LEX v1 TX word stream: clk_audio -> clk_lex
  wire [LANES:0] lex_tx_cdc_m_data;
  wire           lex_tx_cdc_s_ready_unused;
  cdc_stream #(
      .DATA_W (LANES + 1),
      .DEPTH  (LEX_FIFO_DEPTH)
  ) u_cdc_lex_tx_stream (
      .w_clk   (clk_audio),
      .w_rst_n (rst_n_audio),
      .w_flush (aud_flush),
      .s_valid (hb_lvds_tx_valid),
      .s_ready (lex_tx_cdc_s_ready_unused),
      .s_data  ({hb_lvds_tx_sync, hb_lvds_tx_data}),
      .r_clk   (clk_lex),
      .r_rst_n (rst_n_lex),
      .r_flush (lex_flush),
      .m_valid (lex_tx_valid),
      .m_ready (lex_tx_ready),
      .m_data  (lex_tx_cdc_m_data)
  );
  assign lex_tx_frame_sync = lex_tx_valid ? lex_tx_cdc_m_data[LANES] : 1'b0;
  assign lex_tx_data       = lex_tx_cdc_m_data[LANES-1:0];

  // 4d. LEX v1 RX word stream: clk_lex -> clk_audio
  cdc_stream #(
      .DATA_W (LANES),
      .DEPTH  (LEX_FIFO_DEPTH)
  ) u_cdc_lex_rx_stream (
      .w_clk   (clk_lex),
      .w_rst_n (rst_n_lex),
      .w_flush (lex_flush),
      .s_valid (lex_rx_valid),
      .s_ready (lex_rx_ready),
      .s_data  (lex_rx_data),
      .r_clk   (clk_audio),
      .r_rst_n (rst_n_audio),
      .r_flush (aud_flush),
      .m_valid (hb_lvds_rx_valid),
      .m_ready (hb_lvds_rx_ready),
      .m_data  (hb_lvds_rx_data)
  );

  // 4e. Control/telemetry snapshot FIFO: clk_fabric -> clk_lex
  wire [SNAP_W-1:0] ctrl_snap_word = {
      frame_count[15:0],
      tdd_phase,
      ta_samples,
      tpc_cmd,
      fsm_state,
      selected_standby_slot,
      selected_standby_valid,
      remap_no_candidate,
      1'b0
  };
  wire ctrl_snap_w_en = (ctrl_snap_push || fsm_out_valid) && !ctrl_snap_w_full;
  cdc_fifo #(
      .DATA_W (SNAP_W),
      .DEPTH  (META_FIFO_DEPTH)
  ) u_cdc_telem_fifo (
      .w_clk   (clk_fabric),
      .w_rst_n (rst_n_fabric),
      .w_flush (fab_flush),
      .w_en    (ctrl_snap_w_en),
      .w_data  (ctrl_snap_word),
      .w_full  (ctrl_snap_w_full),
      .r_clk   (clk_lex),
      .r_rst_n (rst_n_lex),
      .r_flush (lex_flush),
      .r_en    (lex_snap_rd_en),
      .r_data  (lex_snap_data),
      .r_empty (lex_snap_empty)
  );

  // 4f. Pending-latched event bridges (stallable cdc_event contract)
  reg  ft_pend_r, ft_drop_r;
  wire ft_src_ready;
  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      ft_pend_r <= 1'b0;
      ft_drop_r <= 1'b0;
    end else begin
      if (phy_frame_tick_pulse) begin
        if (ft_pend_r && !ft_src_ready)
          ft_drop_r <= 1'b1;
        ft_pend_r <= 1'b1;
      end else if (ft_pend_r && ft_src_ready) begin
        ft_pend_r <= 1'b0;
      end
    end
  end
  assign ft_cdc_drop_sticky = ft_drop_r;

  cdc_event #(
      .SYNC_STAGES (CDC_SYNC_STAGES)
  ) u_cdc_frame_tick_aud (
      .src_clk   (clk_fabric),
      .src_rst_n (rst_n_fabric),
      .src_valid (ft_pend_r),
      .src_ready (ft_src_ready),
      .dst_clk   (clk_audio),
      .dst_rst_n (rst_n_audio),
      .dst_pulse (aud_frame_tick)
  );

  reg  rm_pend_r, rm_drop_r;
  wire rm_src_ready;
  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      rm_pend_r <= 1'b0;
      rm_drop_r <= 1'b0;
    end else begin
      if (remap_triggered) begin
        if (rm_pend_r && !rm_src_ready)
          rm_drop_r <= 1'b1;
        rm_pend_r <= 1'b1;
      end else if (rm_pend_r && rm_src_ready) begin
        rm_pend_r <= 1'b0;
      end
    end
  end
  assign remap_cdc_drop_sticky = rm_drop_r;

  cdc_event #(
      .SYNC_STAGES (CDC_SYNC_STAGES)
  ) u_cdc_remap_evt_lex (
      .src_clk   (clk_fabric),
      .src_rst_n (rst_n_fabric),
      .src_valid (rm_pend_r),
      .src_ready (rm_src_ready),
      .dst_clk   (clk_lex),
      .dst_rst_n (rst_n_lex),
      .dst_pulse (lex_remap_pulse)
  );

  // 4g. Quasi-static status level synchronizers (cdc_level)
  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_fsm_state_aud (
      .dst_clk     (clk_audio),
      .dst_rst_n   (rst_n_audio),
      .level_async (fsm_state),
      .level_sync  (aud_fsm_state)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_tx_drop_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (hb_tx_drop_sticky_w),
      .level_sync  (fab_bridge_tx_drop_sticky)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_lex_rx_crc_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (hb_rx_crc_ok_w),
      .level_sync  (fab_lex_rx_crc_ok)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_fab_lock_lex (
      .dst_clk     (clk_lex),
      .dst_rst_n   (rst_n_lex),
      .level_async (pll_locked_fabric),
      .level_sync  (lex_fab_pll_locked)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_coex_en_lex (
      .dst_clk     (clk_lex),
      .dst_rst_n   (rst_n_lex),
      .level_async (mesh_tx_enable_base),
      .level_sync  (lex_mesh_tx_enable_base)
  );

endmodule
`default_nettype wire
