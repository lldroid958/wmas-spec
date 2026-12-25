// =============================================================================
// rtl/wmas_iem_artix35t_top.sv -- Area 7 pre-bitstream unified FPGA top-level
// integration wrapper for the IEM RX Beltpack (Artix-7 35T).
//
// Instantiates existing rtl/*.sv subsystems unchanged behind structural
// CDC/RDC primitives (reset_bridge, cdc_event, cdc_fifo, cdc_level, cdc_stream):
//   * clk_fabric domain (40.000 MHz ref / PLL-derived folded fabric clock
//     running 9.60 MSPS via sample_en):
//       - dl_sync_corr      (Symbol-0 ZC-184 matched filter correlator)
//       - phy_alloc_top     (tdd_timing_gen + phy_alloc_map, dev_sel=0 beltpack)
//       - ctrl_plane_top    (DL ctrl SC unpack/monitor)
//       - wmas_subband_dec  (Mode 0 DL stereo decoder + safety limiters)
//       - 24-sample PCM serializer feeding clk_audio via cdc_stream
//   * clk_audio domain (ES9038Q2M / 48 kHz or 96 kHz audio domain):
//       - receives decoded 24-bit stereo PCM stream from clk_fabric
//       - drives stereo audio stream to lex_ciem_endpoint via cdc_stream
//   * clk_lex domain (external LEX v1 LVDS expansion interface clock):
//       - lex_ciem_endpoint (ENDPOINT_TYPE=1, Area 6 5V aux-power interlock)
//       - immediate combinational aux_5v_enable kill stays local in clk_lex
//
// Clock/reset assumptions:
// # ASSUMPTION: clk_fabric (nominal 96.0 MHz folded from 40.000 MHz ref /
//   DCXO PLL for 9.60 MSPS @ 10 clk/sample), clk_audio (48/96 kHz DAC domain),
//   and clk_lex (external LEX v1 LVDS word clock) are treated as mutually
//   asynchronous at top-level CDC/RDC boundaries.
// # ASSUMPTION: por_n (active-low) and pll_locked_* (active-high) are clean,
//   deglitched asynchronous sources; each domain receives its own reset_bridge.
// # ASSUMPTION: coordinated flush inputs (fab_flush, aud_flush, lex_flush)
//   follow the cdc_fifo/cdc_stream contract (all clocks running, write domain
//   releases first). Hold sample_en low during flush/restart.
// # ASSUMPTION: AUDIO_FIFO_DEPTH=16, META_FIFO_DEPTH=8, CDC_SYNC_STAGES=2 are
//   integration defaults, not params/*.yaml values.
// # ASSUMPTION: coherent {frame_count[23:0], tdd_phase[3:0]} metadata crosses
//   from clk_fabric to clk_lex via cdc_fifo and updates a clk_lex holding
//   register on pop; aux_5v_fault/port_isolated/link_up stay immediate on the
//   clk_lex side and cross back to clk_fabric via cdc_level for telemetry only.
// # ASSUMPTION: dec_ser_ovr_sticky flags if a second decoded 24-sample frame
//   completes before the prior frame finishes serializing into cdc_stream.
//
// No timing exceptions or vendor primitives are instantiated here; run Vivado
// report_cdc / report_clock_interaction (tools/cdc_reports.tcl) with top-level
// constraints (tools/wmas_endpoint_constraints.tcl) before bitstream build.
// =============================================================================
`default_nettype none
module wmas_iem_artix35t_top #(
    parameter integer LANES            = 1,
    parameter integer TELEM_BYTES      = 8,
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,
    parameter [15:0]  CAPABILITY_MASK  = 16'h0003,
    parameter [15:0]  REQ_CAP_MASK     = 16'h0001,
    parameter integer MAX_CANDS        = 8,
    parameter integer IDX_W            = 3,
    parameter integer FREQ_W           = 24,
    parameter [FREQ_W-1:0] MIN_SEP_KHZ = 24'd16000,
    parameter integer NLANES_DL        = 26,
    parameter integer TAPS_DL          = 256,
    parameter integer CPS_DL           = 10,
    parameter         F_U7             = "dl_coeff_u7.mem",
    parameter         F_U13            = "dl_coeff_u13.mem",
    parameter integer AUDIO_FIFO_DEPTH = 16,  // # ASSUMPTION: power of 2 >= 2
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

    // ---- Fabric / RF domain: DL Symbol-0 sync correlator ----
    input  wire                         sample_en,
    input  wire                         dl_root_sel,
    input  wire signed [11:0]           dl_s_i,
    input  wire signed [11:0]           dl_s_q,
    input  wire                         dl_search_restart,
    input  wire [32:0]                  dl_thresh_mag2,
    input  wire [3:0]                   dl_rel_shift,
    input  wire [31:0]                  dl_nominal_start,
    output wire                         dl_metric_valid,
    output wire                         dl_det_pulse,
    output wire                         dl_peak_valid,
    output wire [31:0]                  dl_peak_idx,
    output wire signed [15:0]           dl_timing_off,

    // ---- Fabric / RF domain: PHY allocation & TDD timing ----
    input  wire                         align_pulse_ovr_en,
    input  wire                         align_pulse_ovr,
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
    output wire [3:0]                   dl_pair_owner,
    output wire                         mesh_tx_enable_bp,

    // ---- Fabric / RF domain: Control plane ----
    input  wire                         remap_enable,
    input  wire [3:0]                   epoch,
    input  wire                         fsm_init_start,
    input  wire signed [15:0]           primary_snr_q88,
    input  wire signed [15:0]           snr_q88,
    input  wire [FREQ_W-1:0]            primary_freq_khz,
    input  wire [MAX_CANDS*FREQ_W-1:0]  cand_freq_khz,
    input  wire [MAX_CANDS-1:0]         cand_valid,
    input  wire [3:0]                   active_map_id,
    input  wire [3:0]                   remap_map_id,
    input  wire [11:0]                  remap_activation_delta,
    input  wire                         rx_sc_valid,
    input  wire [79:0]                  rx_sc_bits,
    output wire                         remap_triggered,
    output wire                         fsm_state,
    output wire                         rx_payload_valid,
    output wire                         rx_crc_ok,
    output wire [3:0]                   rx_map_id,
    output wire [11:0]                  rx_activation_delta,

    // ---- Fabric / RF domain: DL Mode 0 subband decoder ----
    input  wire                         dec_rx_start,
    input  wire                         dec_rx_pad42,
    input  wire                         dec_rx_bit,
    input  wire                         dec_rx_bit_valid,
    input  wire [7:0]                   dec_q1,
    input  wire [7:0]                   dec_q2,
    input  wire [7:0]                   dec_q3,
    input  wire                         dec_plc_valid,
    input  wire [149:0]                 dec_plc_b0_mid,
    input  wire [149:0]                 dec_plc_b0_side,
    output wire                         dec_plc_req,
    output wire                         dec_rx_valid,
    output wire [4:0]                   dec_crc_ok,
    output wire                         dec_frame_ok,
    output wire                         dec_frame_valid,
    output wire                         dec_ser_ovr_sticky,

    // ---- Fabric / RF domain: CDC observability / metadata push ----
    input  wire                         sync_meta_push,
    output wire                         sync_meta_w_full,
    output wire                         dl_det_cdc_drop_sticky,
    output wire                         remap_cdc_drop_sticky,
    output wire                         fab_lex_port_isolated,
    output wire                         fab_lex_link_up,
    output wire                         fab_aux_5v_fault,

    // ---- Audio domain (clk_audio): DAC stream & optional LEX audio feed ----
    output wire                         aud_out_valid,
    input  wire                         aud_out_ready,
    output wire signed [23:0]           aud_out_l,
    output wire signed [23:0]           aud_out_r,
    input  wire                         fs_mode_aud,
    input  wire                         lex_aud_in_valid,
    output wire                         lex_aud_in_ready,
    input  wire signed [23:0]           lex_aud_in_l,
    input  wire signed [23:0]           lex_aud_in_r,
    output wire                         aud_dl_det_pulse,
    output wire                         aud_fsm_state,

    // ---- External LEX v1 domain (clk_lex) + Area 6 5V aux-power interlock ----
    input  wire                         ext_port_enable,
    input  wire                         aux_5v_fault,
    input  wire                         fault_clear,
    output wire                         aux_5v_enable,
    output wire                         port_isolated,
    output wire                         link_up,
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx,
    output wire signed [23:0]           audio_bypass_l,
    output wire signed [23:0]           audio_bypass_r,
    output wire                         audio_bypass_valid,
    output wire                         lvds_tx_valid,
    output wire                         lvds_tx_frame_sync,
    output wire [LANES-1:0]             lvds_tx_data,
    output wire                         tx_busy,
    input  wire                         lvds_rx_valid,
    input  wire [LANES-1:0]             lvds_rx_data,
    output wire                         lvds_rx_ready,
    output wire                         rx_frame_valid,
    output wire                         lex_rx_crc_ok,
    output wire                         rx_version_ok,
    output wire                         rx_cap_ok,
    output wire signed [23:0]           rx_audio_l,
    output wire signed [23:0]           rx_audio_r,
    output wire                         lex_remap_pulse
);
  localparam integer META_W = 28; // {frame_count[23:0], tdd_phase[3:0]}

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
  // 2. clk_fabric domain: DL sync, PHY alloc, control plane, subband decoder
  // ===========================================================================
  dl_sync_corr #(
      .NLANES (NLANES_DL),
      .TAPS   (TAPS_DL),
      .CPS    (CPS_DL),
      .F_U7   (F_U7),
      .F_U13  (F_U13)
  ) u_dl_sync (
      .clk            (clk_fabric),
      .rst_n          (rst_n_fabric),
      .sample_en      (sample_en),
      .root_sel       (dl_root_sel),
      .s_i            (dl_s_i),
      .s_q            (dl_s_q),
      .search_restart (dl_search_restart),
      .thresh_mag2    (dl_thresh_mag2),
      .rel_shift      (dl_rel_shift),
      .nominal_start  (dl_nominal_start),
      .metric_valid   (dl_metric_valid),
      .corr_i         (),
      .corr_q         (),
      .mag2           (),
      .sample_idx     (),
      .win_start      (),
      .det_flag       (),
      .det_pulse      (dl_det_pulse),
      .peak_mag2      (),
      .peak_idx       (dl_peak_idx),
      .peak_valid     (dl_peak_valid),
      .timing_off     (dl_timing_off)
  );

  wire phy_align_pulse = align_pulse_ovr_en ? align_pulse_ovr : dl_det_pulse;
  wire phy_frame_tick_lvl;
  wire phy_frame_tick_pulse = sample_en && phy_frame_tick_lvl;

  phy_alloc_top u_phy_alloc (
      .clk                    (clk_fabric),
      .rst_n                  (rst_n_fabric),
      .sample_en              (sample_en),
      .align_pulse            (phy_align_pulse),
      .frame_cnt_load         (frame_cnt_load),
      .frame_cnt_load_val     (frame_cnt_load_val),
      .dev_sel                (2'd0),                 // IEM RX beltpack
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
      .mesh_tx_enable_bp      (mesh_tx_enable_bp),
      .mesh_tx_enable_mic     (),
      .mesh_tx_enable_mic_ext (),
      .mesh_tx_enable_base    (),
      .mode_8pair             (mode_8pair),
      .dl_pair_idx            (dl_pair_idx),
      .dl_cluster_idx         (dl_cluster_idx),
      .ul_mic_idx             (ul_mic_idx),
      .ul_slot_idx            (ul_slot_idx),
      .dl_n                   (),
      .ul_u                   (),
      .dl_alloc_valid         (dl_alloc_valid),
      .ul_alloc_valid         (),
      .dl_pair_owner          (dl_pair_owner),
      .ul_mic_owner           (),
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
      .snr_q88                  (snr_q88),
      .primary_freq_khz         (primary_freq_khz),
      .cand_freq_khz            (cand_freq_khz),
      .cand_valid               (cand_valid),
      .active_map_id            (active_map_id),
      .remap_map_id             (remap_map_id),
      .remap_activation_delta   (remap_activation_delta),
      .tx_busy                  (),
      .tx_dropped               (),
      .tx_drop_sticky           (),
      .tx_sc_valid              (),
      .tx_sc_bits               (),
      .tx_frame_seq             (),
      .remap_triggered          (remap_triggered),
      .return_triggered         (),
      .fsm_out_valid            (),
      .fsm_state                (fsm_state),
      .cooldown_active          (),
      .cooldown_cnt             (),
      .standby_cnt              (),
      .ema_q816                 (),
      .selected_standby_slot    (),
      .selected_standby_freq_khz(),
      .selected_standby_valid   (),
      .standby_sel_valid        (),
      .remap_no_candidate       (),
      .rx_sc_valid              (rx_sc_valid),
      .rx_sc_bits               (rx_sc_bits),
      .rx_busy                  (),
      .rx_dropped               (),
      .rx_drop_sticky           (),
      .rx_payload_valid         (rx_payload_valid),
      .rx_crc_ok                (rx_crc_ok),
      .rx_tail_zero_ok          (),
      .rx_epoch                 (),
      .rx_next_epoch            (),
      .rx_activation_delta      (rx_activation_delta),
      .rx_map_id                (rx_map_id),
      .rx_reserved              (),
      .rx_tail                  (),
      .rx_crc                   (),
      .rx_calc_crc              ()
  );

  wire [575:0] dec_l_flat;
  wire [575:0] dec_r_flat;

  wmas_subband_dec u_codec_dec (
      .clk           (clk_fabric),
      .rst_n         (rst_n_fabric),
      .i_rx_start    (dec_rx_start),
      .i_rx_pad42    (dec_rx_pad42),
      .i_rx_bit      (dec_rx_bit),
      .i_rx_bit_valid(dec_rx_bit_valid),
      .i_q1          (dec_q1),
      .i_q2          (dec_q2),
      .i_q3          (dec_q3),
      .o_rx_busy     (),
      .o_rx_valid    (dec_rx_valid),
      .o_crc_ok      (dec_crc_ok),
      .o_frame_ok    (dec_frame_ok),
      .o_b0_en       (),
      .o_b1_en       (),
      .o_b2_en       (),
      .o_b3_en       (),
      .i_plc_valid   (dec_plc_valid),
      .i_plc_b0_mid  (dec_plc_b0_mid),
      .i_plc_b0_side (dec_plc_b0_side),
      .o_plc_req     (dec_plc_req),
      .o_valid       (dec_frame_valid),
      .o_l_flat      (dec_l_flat),
      .o_r_flat      (dec_r_flat),
      .o_busy        (),
      .o_frame_idx   (),
      .o_anchor_dbg  ()
  );

  // 24-sample stereo PCM serializer (clk_fabric -> u_cdc_aud_out_stream).
  reg [575:0] dec_l_buf_r, dec_r_buf_r;
  reg [4:0]   dec_ser_idx_r;
  reg         dec_ser_active_r;
  reg         dec_ser_ovr_r;
  wire        aud_out_s_ready;

  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      dec_l_buf_r      <= 576'd0;
      dec_r_buf_r      <= 576'd0;
      dec_ser_idx_r    <= 5'd0;
      dec_ser_active_r <= 1'b0;
      dec_ser_ovr_r    <= 1'b0;
    end else begin
      if (dec_frame_valid) begin
        if (!dec_ser_active_r) begin
          dec_l_buf_r      <= dec_l_flat;
          dec_r_buf_r      <= dec_r_flat;
          dec_ser_idx_r    <= 5'd0;
          dec_ser_active_r <= 1'b1;
        end else begin
          dec_ser_ovr_r    <= 1'b1;
        end
      end else if (dec_ser_active_r && aud_out_s_ready) begin
        if (dec_ser_idx_r == 5'd23) begin
          dec_ser_idx_r    <= 5'd0;
          dec_ser_active_r <= 1'b0;
        end else begin
          dec_ser_idx_r    <= dec_ser_idx_r + 5'd1;
        end
      end
    end
  end
  assign dec_ser_ovr_sticky = dec_ser_ovr_r;

  wire [23:0] dec_ser_l = dec_l_buf_r[24*dec_ser_idx_r +: 24];
  wire [23:0] dec_ser_r = dec_r_buf_r[24*dec_ser_idx_r +: 24];

  // ===========================================================================
  // 3. Structural CDC bridges (cdc_stream, cdc_fifo, cdc_event, cdc_level)
  // ===========================================================================

  // 3a. Decoded stereo PCM stream: clk_fabric -> clk_audio (DAC output)
  wire [47:0] aud_out_m_data;
  cdc_stream #(
      .DATA_W (48),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_aud_out_stream (
      .w_clk   (clk_fabric),
      .w_rst_n (rst_n_fabric),
      .w_flush (fab_flush),
      .s_valid (dec_ser_active_r),
      .s_ready (aud_out_s_ready),
      .s_data  ({dec_ser_l, dec_ser_r}),
      .r_clk   (clk_audio),
      .r_rst_n (rst_n_audio),
      .r_flush (aud_flush),
      .m_valid (aud_out_valid),
      .m_ready (aud_out_ready),
      .m_data  (aud_out_m_data)
  );
  assign aud_out_l = $signed(aud_out_m_data[47:24]);
  assign aud_out_r = $signed(aud_out_m_data[23:0]);

  // 3b. Stereo audio stream: clk_audio -> clk_lex (lex_ciem_endpoint TX feed)
  wire        lex_aud_m_valid;
  wire [47:0] lex_aud_m_data;
  cdc_stream #(
      .DATA_W (48),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_lex_aud_stream (
      .w_clk   (clk_audio),
      .w_rst_n (rst_n_audio),
      .w_flush (aud_flush),
      .s_valid (lex_aud_in_valid),
      .s_ready (lex_aud_in_ready),
      .s_data  ({lex_aud_in_l, lex_aud_in_r}),
      .r_clk   (clk_lex),
      .r_rst_n (rst_n_lex),
      .r_flush (lex_flush),
      .m_valid (lex_aud_m_valid),
      .m_ready (1'b1),
      .m_data  (lex_aud_m_data)
  );

  // 3c. Coherent {frame_count, tdd_phase} metadata FIFO: clk_fabric -> clk_lex
  wire [META_W-1:0] meta_w_data = {frame_count, tdd_phase};
  wire              meta_w_en   = (sync_meta_push || phy_frame_tick_pulse) && !sync_meta_w_full;
  wire [META_W-1:0] meta_r_data;
  wire              meta_r_empty;

  cdc_fifo #(
      .DATA_W (META_W),
      .DEPTH  (META_FIFO_DEPTH)
  ) u_cdc_sync_meta_fifo (
      .w_clk   (clk_fabric),
      .w_rst_n (rst_n_fabric),
      .w_flush (fab_flush),
      .w_en    (meta_w_en),
      .w_data  (meta_w_data),
      .w_full  (sync_meta_w_full),
      .r_clk   (clk_lex),
      .r_rst_n (rst_n_lex),
      .r_flush (lex_flush),
      .r_en    (!meta_r_empty),
      .r_data  (meta_r_data),
      .r_empty (meta_r_empty)
  );

  reg [23:0] lex_fc_hold_r;
  reg [3:0]  lex_phase_hold_r;
  always @(posedge clk_lex) begin
    if (!rst_n_lex) begin
      lex_fc_hold_r    <= 24'd0;
      lex_phase_hold_r <= 4'd0;
    end else if (!meta_r_empty) begin
      lex_fc_hold_r    <= meta_r_data[27:4];
      lex_phase_hold_r <= meta_r_data[3:0];
    end
  end

  // 3d. Pending-latched event bridges (stallable cdc_event contract)
  reg  det_pend_r, det_drop_r;
  wire det_src_ready;
  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      det_pend_r <= 1'b0;
      det_drop_r <= 1'b0;
    end else begin
      if (dl_det_pulse) begin
        if (det_pend_r && !det_src_ready)
          det_drop_r <= 1'b1;
        det_pend_r <= 1'b1;
      end else if (det_pend_r && det_src_ready) begin
        det_pend_r <= 1'b0;
      end
    end
  end
  assign dl_det_cdc_drop_sticky = det_drop_r;

  cdc_event #(
      .SYNC_STAGES (CDC_SYNC_STAGES)
  ) u_cdc_dl_det_aud (
      .src_clk   (clk_fabric),
      .src_rst_n (rst_n_fabric),
      .src_valid (det_pend_r),
      .src_ready (det_src_ready),
      .dst_clk   (clk_audio),
      .dst_rst_n (rst_n_audio),
      .dst_pulse (aud_dl_det_pulse)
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

  // 3e. Quasi-static status level synchronizers (cdc_level)
  wire lex_fs_mode;
  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_fs_mode_lex (
      .dst_clk     (clk_lex),
      .dst_rst_n   (rst_n_lex),
      .level_async (fs_mode_aud),
      .level_sync  (lex_fs_mode)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_iso_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (port_isolated),
      .level_sync  (fab_lex_port_isolated)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_link_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (link_up),
      .level_sync  (fab_lex_link_up)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_fault_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (aux_5v_fault),
      .level_sync  (fab_aux_5v_fault)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_fsm_state_aud (
      .dst_clk     (clk_audio),
      .dst_rst_n   (rst_n_audio),
      .level_async (fsm_state),
      .level_sync  (aud_fsm_state)
  );

  // ===========================================================================
  // 4. clk_lex domain: CIEM LEX v1 endpoint with Area 6 5V aux-power interlock
  // ===========================================================================
  wire signed [23:0] lex_tx_l = $signed(lex_aud_m_data[47:24]);
  wire signed [23:0] lex_tx_r = $signed(lex_aud_m_data[23:0]);

  lex_ciem_endpoint #(
      .LANES            (LANES),
      .TELEM_BYTES      (TELEM_BYTES),
      .ENDPOINT_TYPE    (2'd1),                 // IEM RX beltpack
      .PROTOCOL_VERSION (PROTOCOL_VERSION),
      .CAPABILITY_MASK  (CAPABILITY_MASK),
      .REQ_CAP_MASK     (REQ_CAP_MASK)
  ) u_lex_ciem (
      .clk               (clk_lex),
      .rst_n             (rst_n_lex),
      .ext_port_enable   (ext_port_enable),
      .aux_5v_fault      (aux_5v_fault),
      .fault_clear       (fault_clear),
      .aux_5v_enable     (aux_5v_enable),
      .port_isolated     (port_isolated),
      .link_up           (link_up),
      .audio_tx_l        (lex_tx_l),
      .audio_tx_r        (lex_tx_r),
      .audio_tx_valid    (lex_aud_m_valid),
      .fs_mode           (lex_fs_mode),
      .tdd_phase         (lex_phase_hold_r),
      .frame_counter     (lex_fc_hold_r),
      .telem_tx          (telem_tx),
      .audio_bypass_l    (audio_bypass_l),
      .audio_bypass_r    (audio_bypass_r),
      .audio_bypass_valid(audio_bypass_valid),
      .lvds_tx_valid     (lvds_tx_valid),
      .lvds_tx_frame_sync(lvds_tx_frame_sync),
      .lvds_tx_data      (lvds_tx_data),
      .tx_busy           (tx_busy),
      .lvds_rx_valid     (lvds_rx_valid),
      .lvds_rx_data      (lvds_rx_data),
      .lvds_rx_ready     (lvds_rx_ready),
      .rx_frame_valid    (rx_frame_valid),
      .rx_crc_ok         (lex_rx_crc_ok),
      .rx_version_ok     (rx_version_ok),
      .rx_cap_ok         (rx_cap_ok),
      .rx_audio_l        (rx_audio_l),
      .rx_audio_r        (rx_audio_r),
      .rx_tdd_phase      (),
      .rx_frame_counter  (),
      .rx_telem          (),
      .rx_peer_cap_mask  (),
      .rx_crc            (),
      .rx_calc_crc       ()
  );

endmodule
`default_nettype wire
