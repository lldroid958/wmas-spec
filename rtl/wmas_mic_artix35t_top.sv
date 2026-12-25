// =============================================================================
// rtl/wmas_mic_artix35t_top.sv -- Area 7 pre-bitstream unified FPGA top-level
// integration wrapper for the Handheld Mic TX (Artix-7 35T).
//
// Instantiates existing rtl/*.sv subsystems unchanged behind structural
// CDC/RDC primitives (reset_bridge, cdc_event, cdc_fifo, cdc_level, cdc_stream):
//   * clk_fabric domain (40.000 MHz ref / PLL-derived folded fabric clock
//     running 9.60 MSPS via sample_en):
//       - tdd_timing_gen   (dev_sel=1 mic, ext_rx selectable for D7)
//       - phy_alloc_map    (wired via dl_n=8f+s, ul_u=5f+t glue)
//       - wmas_subband_enc (Mode 0 subband encoder slice, mono capsule on L, R=0)
//   * clk_audio domain (PCM1865 capsule ADC 48 kHz / 96 kHz clock domain):
//       - streams 24-bit signed mono capsule samples to clk_lex via cdc_stream
//   * clk_lex domain (external LEX v1 LVDS expansion interface clock):
//       - lex_mic_endpoint (ENDPOINT_TYPE=2, Area 6 DETECT / aux-power interlock)
//       - zero-drop 1-clk substitution mux streams back to clk_fabric encoder
//         via cdc_stream; immediate combinational aux_pwr_enable kill stays local
//
// Clock/reset assumptions:
// # ASSUMPTION: clk_fabric (nominal 96.0 MHz folded from 40.000 MHz ref /
//   DCXO PLL for 9.60 MSPS @ 10 clk/sample), clk_audio (48/96 kHz ADC domain),
//   and clk_lex (external LEX v1 LVDS word clock) are treated as mutually
//   asynchronous at top-level CDC/RDC boundaries.
// # ASSUMPTION: por_n (active-low) and pll_locked_* (active-high) are clean,
//   deglitched asynchronous sources; each domain receives its own reset_bridge.
// # ASSUMPTION: coordinated flush inputs (fab_flush, aud_flush, lex_flush)
//   follow the cdc_fifo/cdc_stream contract (all clocks running, write domain
//   releases first). Hold sample_en low during flush/restart.
// # ASSUMPTION: AUDIO_FIFO_DEPTH=16, META_FIFO_DEPTH=8, CDC_SYNC_STAGES=2 are
//   integration defaults, not params/*.yaml values.
// # ASSUMPTION: wmas_subband_enc is stereo (L,R); handheld mic mono capsule
//   audio drives i_l while i_r is tied to 24'sd0 for integration wrap.
// # ASSUMPTION: mesh_tx_enable changes at most twice per superframe (~28.75 us
//   minimum RX window >> clk_lex period), so cdc_level is safe when clk_lex
//   runs at word rate.
// # ASSUMPTION: coherent {frame_count[23:0], tdd_phase[3:0]} metadata crosses
//   from clk_fabric to clk_lex via cdc_fifo into a clk_lex holding register.
//
// No timing exceptions or vendor primitives are instantiated here; run Vivado
// report_cdc / report_clock_interaction (tools/cdc_reports.tcl) with top-level
// constraints (tools/wmas_endpoint_constraints.tcl) before bitstream build.
// =============================================================================
`default_nettype none
module wmas_mic_artix35t_top #(
    parameter integer LANES            = 1,
    parameter integer TELEM_BYTES      = 8,
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,
    parameter [15:0]  CAPABILITY_MASK  = 16'h0037,
    parameter [15:0]  REQ_CAP_MASK     = 16'h0001,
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

    // ---- Fabric / RF domain: TDD timing & PHY allocation map ----
    input  wire                         sample_en,
    input  wire                         align_pulse,
    input  wire                         frame_cnt_load,
    input  wire [23:0]                  frame_cnt_load_val,
    input  wire                         ext_rx,
    input  wire                         mode_8pair,
    input  wire [3:0]                   dl_pair_idx,
    input  wire [5:0]                   dl_cluster_idx,
    input  wire [2:0]                   ul_mic_idx,
    input  wire [4:0]                   ul_slot_idx,
    output wire [12:0]                  sample_idx,
    output wire [3:0]                   tdd_phase,
    output wire [23:0]                  frame_count,
    output wire                         frame_tick,
    output wire                         ul_data_active,
    output wire [2:0]                   ul_mic_owner,
    output wire [53:0]                  ul_slot_bins,
    output wire                         mesh_tx_enable,

    // ---- Fabric / RF domain: Subband encoder (mono L, R=0) ----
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

    // ---- Fabric / RF domain: CDC observability / metadata push ----
    input  wire                         sync_meta_push,
    output wire                         sync_meta_w_full,
    output wire                         ft_cdc_drop_sticky,
    output wire                         fdone_cdc_drop_sticky,
    output wire                         fab_lex_port_isolated,
    output wire                         fab_lex_link_up,
    output wire                         fab_aux_fault,
    output wire                         fab_accessory_detect,

    // ---- Audio domain (clk_audio): mono capsule ADC input ----
    input  wire signed [23:0]           mic_adc_pcm,
    input  wire                         mic_adc_valid,
    output wire                         mic_adc_ready,
    input  wire                         fs_mode_aud,
    output wire                         aud_frame_tick,

    // ---- External LEX v1 domain (clk_lex) + Area 6 DETECT/aux-power interlock ----
    input  wire                         ext_port_enable,
    input  wire                         accessory_detect,
    input  wire                         aux_fault,
    input  wire                         fault_clear,
    output wire                         aux_pwr_enable,
    output wire                         port_isolated,
    output wire                         link_up,
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx,
    input  wire                         ext_dsp_enable,
    input  wire signed [23:0]           ext_dsp_pcm,
    input  wire                         ext_dsp_valid,
    output wire                         lex_tx_to_enc_drop_sticky,
    output wire                         lvds_tx_valid,
    output wire                         lvds_tx_frame_sync,
    output wire [LANES-1:0]             lvds_tx_data,
    output wire                         tx_busy,
    input  wire                         lvds_rx_valid,
    input  wire [LANES-1:0]             lvds_rx_data,
    output wire                         lvds_rx_ready,
    output wire                         rx_frame_valid,
    output wire                         rx_crc_ok,
    output wire                         rx_version_ok,
    output wire                         rx_cap_ok,
    output wire signed [23:0]           rx_audio,
    output wire                         lex_enc_frame_done,
    output wire                         lex_mesh_tx_enable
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
  // 2. clk_fabric domain: tdd_timing_gen, phy_alloc_map, wmas_subband_enc
  // ===========================================================================
  wire [2:0] dl_data_sym_w;
  wire [2:0] ul_data_sym_w;
  wire       tdd_frame_tick_lvl;
  wire       tdd_frame_tick_pulse = sample_en && tdd_frame_tick_lvl;

  tdd_timing_gen u_tdd_timing (
      .clk                    (clk_fabric),
      .rst_n                  (rst_n_fabric),
      .sample_en              (sample_en),
      .align_pulse            (align_pulse),
      .frame_cnt_load         (frame_cnt_load),
      .frame_cnt_load_val     (frame_cnt_load_val),
      .dev_sel                (2'd1),                 // Handheld Mic TX
      .ext_rx                 (ext_rx),
      .sample_idx             (sample_idx),
      .tdd_phase              (tdd_phase),
      .sym_idx                (),
      .sym_sample_idx         (),
      .dl_data_sym            (dl_data_sym_w),
      .ul_data_sym            (ul_data_sym_w),
      .dl_sync_active         (),
      .dl_data_active         (),
      .dl_active              (),
      .ul_sync_active         (),
      .ul_data_active         (ul_data_active),
      .ul_active              (),
      .guard1_active          (),
      .guard2_active          (),
      .guard_active           (),
      .ta_active              (),
      .frame_tick             (tdd_frame_tick_lvl),
      .sym_tick               (),
      .frame_count            (frame_count),
      .mesh_tx_enable         (mesh_tx_enable),
      .mesh_tx_enable_bp      (),
      .mesh_tx_enable_mic     (),
      .mesh_tx_enable_mic_ext (),
      .mesh_tx_enable_base    ()
  );

  assign frame_tick = tdd_frame_tick_pulse;

  // Global symbol-counter glue (mirrors rtl/phy_alloc_top.sv).
  wire [26:0] dl_n_w = {frame_count, dl_data_sym_w};
  wire [26:0] fc27_w = {3'd0, frame_count};
  wire [26:0] ul_u_w = (fc27_w << 2) + fc27_w + {24'd0, ul_data_sym_w};

  phy_alloc_map u_phy_alloc_map (
      .mode_8pair      (mode_8pair),
      .dl_n            (dl_n_w),
      .ul_u            (ul_u_w),
      .dl_cluster_q    (dl_cluster_idx),
      .dl_pair_owner   (),
      .ul_slot_q       (ul_slot_idx),
      .ul_mic_owner    (ul_mic_owner),
      .dl_pair_q       (dl_pair_idx),
      .dl_pair_c0      (),
      .dl_pair_c1      (),
      .dl_pair_c2      (),
      .dl_pair_c3      (),
      .dl_pair_c4      (),
      .dl_pair_c4_valid(),
      .ul_mic_q        (ul_mic_idx),
      .ul_mic_k0       (),
      .ul_mic_k1       (),
      .ul_mic_k2       (),
      .ul_mic_k3       (),
      .ul_mic_k4       (),
      .dl_sym_q        (dl_data_sym_w),
      .dl_pilot_bins   (),
      .dl_ctrl_bins    (),
      .dl_cluster_bins (),
      .ul_slot_bins    (ul_slot_bins)
  );

  // Audio stream arriving from clk_lex substitution mux -> subband encoder.
  wire        enc_stream_valid;
  wire [23:0] enc_stream_data;
  wire signed [23:0] enc_in_l = $signed(enc_stream_data);

  wmas_subband_enc u_codec_enc (
      .clk            (clk_fabric),
      .rst_n          (rst_n_fabric),
      .i_valid        (enc_stream_valid),
      .i_l            (enc_in_l),
      .i_r            (24'sd0),                       // mono capsule on L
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
  // 3. Structural CDC bridges (cdc_stream, cdc_fifo, cdc_event, cdc_level)
  // ===========================================================================

  // 3a. Capsule ADC stream: clk_audio -> clk_lex
  wire        adc_lex_valid;
  wire [23:0] adc_lex_data;
  cdc_stream #(
      .DATA_W (24),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_adc_to_lex (
      .w_clk   (clk_audio),
      .w_rst_n (rst_n_audio),
      .w_flush (aud_flush),
      .s_valid (mic_adc_valid),
      .s_ready (mic_adc_ready),
      .s_data  (mic_adc_pcm),
      .r_clk   (clk_lex),
      .r_rst_n (rst_n_lex),
      .r_flush (lex_flush),
      .m_valid (adc_lex_valid),
      .m_ready (1'b1),
      .m_data  (adc_lex_data)
  );

  // 3b. LEX substitution-mux TX feed: clk_lex -> clk_fabric (wmas_subband_enc)
  wire signed [23:0] mic_tx_out_pcm;
  wire               mic_tx_out_valid;
  wire               lex_to_enc_s_ready;
  reg                lex_to_enc_drop_r;
  always @(posedge clk_lex) begin
    if (!rst_n_lex)
      lex_to_enc_drop_r <= 1'b0;
    else if (mic_tx_out_valid && !lex_to_enc_s_ready)
      lex_to_enc_drop_r <= 1'b1;
  end
  assign lex_tx_to_enc_drop_sticky = lex_to_enc_drop_r;

  cdc_stream #(
      .DATA_W (24),
      .DEPTH  (AUDIO_FIFO_DEPTH)
  ) u_cdc_lex_to_enc (
      .w_clk   (clk_lex),
      .w_rst_n (rst_n_lex),
      .w_flush (lex_flush),
      .s_valid (mic_tx_out_valid),
      .s_ready (lex_to_enc_s_ready),
      .s_data  (mic_tx_out_pcm),
      .r_clk   (clk_fabric),
      .r_rst_n (rst_n_fabric),
      .r_flush (fab_flush),
      .m_valid (enc_stream_valid),
      .m_ready (enc_in_ready),
      .m_data  (enc_stream_data)
  );

  // 3c. Coherent {frame_count, tdd_phase} metadata FIFO: clk_fabric -> clk_lex
  wire [META_W-1:0] meta_w_data = {frame_count, tdd_phase};
  wire              meta_w_en   = (sync_meta_push || tdd_frame_tick_pulse) && !sync_meta_w_full;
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
  reg  ft_pend_r, ft_drop_r;
  wire ft_src_ready;
  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      ft_pend_r <= 1'b0;
      ft_drop_r <= 1'b0;
    end else begin
      if (tdd_frame_tick_pulse) begin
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

  reg  fd_pend_r, fd_drop_r;
  wire fd_src_ready;
  always @(posedge clk_fabric) begin
    if (!rst_n_fabric) begin
      fd_pend_r <= 1'b0;
      fd_drop_r <= 1'b0;
    end else begin
      if (enc_frame_done) begin
        if (fd_pend_r && !fd_src_ready)
          fd_drop_r <= 1'b1;
        fd_pend_r <= 1'b1;
      end else if (fd_pend_r && fd_src_ready) begin
        fd_pend_r <= 1'b0;
      end
    end
  end
  assign fdone_cdc_drop_sticky = fd_drop_r;

  cdc_event #(
      .SYNC_STAGES (CDC_SYNC_STAGES)
  ) u_cdc_frame_done_lex (
      .src_clk   (clk_fabric),
      .src_rst_n (rst_n_fabric),
      .src_valid (fd_pend_r),
      .src_ready (fd_src_ready),
      .dst_clk   (clk_lex),
      .dst_rst_n (rst_n_lex),
      .dst_pulse (lex_enc_frame_done)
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
      .level_async (aux_fault),
      .level_sync  (fab_aux_fault)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_det_fab (
      .dst_clk     (clk_fabric),
      .dst_rst_n   (rst_n_fabric),
      .level_async (accessory_detect),
      .level_sync  (fab_accessory_detect)
  );

  cdc_level #(.STAGES(CDC_SYNC_STAGES)) u_cdc_mesh_en_lex (
      .dst_clk     (clk_lex),
      .dst_rst_n   (rst_n_lex),
      .level_async (mesh_tx_enable),
      .level_sync  (lex_mesh_tx_enable)
  );

  // ===========================================================================
  // 4. clk_lex domain: Handheld Mic TX LEX v1 endpoint + DETECT/aux interlock
  // ===========================================================================
  wire signed [23:0] mic_adc_lex_pcm = $signed(adc_lex_data);

  lex_mic_endpoint #(
      .LANES            (LANES),
      .TELEM_BYTES      (TELEM_BYTES),
      .ENDPOINT_TYPE    (2'd2),                 // Handheld Mic TX
      .PROTOCOL_VERSION (PROTOCOL_VERSION),
      .CAPABILITY_MASK  (CAPABILITY_MASK),
      .REQ_CAP_MASK     (REQ_CAP_MASK)
  ) u_lex_mic (
      .clk               (clk_lex),
      .rst_n             (rst_n_lex),
      .ext_port_enable   (ext_port_enable),
      .accessory_detect  (accessory_detect),
      .aux_fault         (aux_fault),
      .fault_clear       (fault_clear),
      .aux_pwr_enable    (aux_pwr_enable),
      .port_isolated     (port_isolated),
      .link_up           (link_up),
      .mic_adc_pcm       (mic_adc_lex_pcm),
      .mic_adc_valid     (adc_lex_valid),
      .fs_mode           (lex_fs_mode),
      .tdd_phase         (lex_phase_hold_r),
      .frame_seq         (lex_fc_hold_r),
      .telem_tx          (telem_tx),
      .ext_dsp_enable    (ext_dsp_enable),
      .ext_dsp_pcm       (ext_dsp_pcm),
      .ext_dsp_valid     (ext_dsp_valid),
      .mic_tx_out_pcm    (mic_tx_out_pcm),
      .mic_tx_out_valid  (mic_tx_out_valid),
      .lvds_tx_valid     (lvds_tx_valid),
      .lvds_tx_frame_sync(lvds_tx_frame_sync),
      .lvds_tx_data      (lvds_tx_data),
      .tx_busy           (tx_busy),
      .lvds_rx_valid     (lvds_rx_valid),
      .lvds_rx_data      (lvds_rx_data),
      .lvds_rx_ready     (lvds_rx_ready),
      .rx_frame_valid    (rx_frame_valid),
      .rx_crc_ok         (rx_crc_ok),
      .rx_version_ok     (rx_version_ok),
      .rx_cap_ok         (rx_cap_ok),
      .rx_len_match      (),
      .rx_endpoint_type  (),
      .rx_fs_mode        (),
      .rx_audio          (rx_audio),
      .rx_tdd_phase      (),
      .rx_frame_seq      (),
      .rx_telem          (),
      .rx_peer_cap_mask  (),
      .rx_crc            (),
      .rx_calc_crc       ()
  );

endmodule
`default_nettype wire
