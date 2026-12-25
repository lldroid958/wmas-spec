// =============================================================================
// tb/tb_wmas_iem_top.sv -- Area 7 standalone Icarus integration smoke TB for
// rtl/wmas_iem_artix35t_top.sv (IEM RX Beltpack, Artix-7 35T).
//
// Verifies:
//   * Multi-domain reset recovery (async assert with clocks stopped,
//     independent 2-edge sync release, single-domain PLL lock drop/recovery)
//   * Area 6 5V aux-power safety interlock (reset isolated, fault_clear arm,
//     combinational kill on aux_5v_fault, recovery + cdc_level telemetry)
//   * End-to-end CDC handshakes across all 5 primitives:
//       - cdc_fifo  : coherent {frame_count, tdd_phase} (fabric->lex)
//       - cdc_level : fs_mode_aud (aud->lex), port_isolated/aux_5v_fault (lex->fab),
//                     fsm_state (fab->aud)
//       - cdc_stream: lex_aud_in (audio->lex) exact bypass check,
//                     wmas_subband_dec 24-sample serializer (fabric->audio)
//                     with aud_out_ready backpressure
//       - cdc_event : remap_triggered (fabric->lex)
//   * Zero X-propagation on control outputs
//
// # ASSUMPTION: TB-only non-harmonic clock periods (10 / 14 / 22 ns) exercise
//   asynchronous CDC behavior; not repo parameters.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_wmas_iem_top;
  localparam integer LANES       = 1;
  localparam integer TELEM_BYTES = 8;
  localparam integer MAX_CANDS   = 8;
  localparam integer IDX_W       = 3;
  localparam integer FREQ_W      = 24;

  reg clk_fabric = 1'b0;
  reg clk_audio  = 1'b0;
  reg clk_lex    = 1'b0;
  reg en_fab     = 1'b0;
  reg en_aud     = 1'b0;
  reg en_lex     = 1'b0;

  reg por_n             = 1'b1;
  reg pll_locked_fabric = 1'b1;
  reg pll_locked_audio  = 1'b1;
  reg pll_locked_lex    = 1'b1;

  wire rst_n_fabric, rst_n_audio, rst_n_lex;

  reg fab_flush = 1'b0;
  reg aud_flush = 1'b0;
  reg lex_flush = 1'b0;

  reg         sample_en         = 1'b0;
  reg         dl_root_sel       = 1'b0;
  reg  signed [11:0] dl_s_i     = 12'sd0;
  reg  signed [11:0] dl_s_q     = 12'sd0;
  reg         dl_search_restart = 1'b0;
  reg  [32:0] dl_thresh_mag2    = 33'd1000000;
  reg  [3:0]  dl_rel_shift      = 4'd7;
  reg  [31:0] dl_nominal_start  = 32'd0;
  wire        dl_metric_valid, dl_det_pulse, dl_peak_valid;
  wire [31:0] dl_peak_idx;
  wire signed [15:0] dl_timing_off;

  reg         align_pulse_ovr_en = 1'b1;
  reg         align_pulse_ovr    = 1'b0;
  reg         frame_cnt_load     = 1'b0;
  reg  [23:0] frame_cnt_load_val = 24'd0;
  reg         mode_8pair         = 1'b0;
  reg  [3:0]  dl_pair_idx        = 4'd0;
  reg  [5:0]  dl_cluster_idx     = 6'd0;
  reg  [2:0]  ul_mic_idx         = 3'd0;
  reg  [4:0]  ul_slot_idx        = 5'd0;
  wire [12:0] sample_idx;
  wire [3:0]  tdd_phase;
  wire [23:0] frame_count;
  wire        frame_tick, dl_alloc_valid;
  wire [3:0]  dl_pair_owner;
  wire        mesh_tx_enable_bp;

  reg                        remap_enable           = 1'b0;
  reg  [3:0]                 epoch                  = 4'd0;
  reg                        fsm_init_start         = 1'b0;
  reg  signed [15:0]         primary_snr_q88        = 16'sd0;
  reg  signed [15:0]         snr_q88                = 16'sd0;
  reg  [FREQ_W-1:0]          primary_freq_khz       = 24'd620000;
  reg  [MAX_CANDS*FREQ_W-1:0] cand_freq_khz         = {(MAX_CANDS*FREQ_W){1'b0}};
  reg  [MAX_CANDS-1:0]       cand_valid             = {MAX_CANDS{1'b0}};
  reg  [3:0]                 active_map_id          = 4'd1;
  reg  [3:0]                 remap_map_id           = 4'd2;
  reg  [11:0]                remap_activation_delta = 12'd4;
  reg                        rx_sc_valid            = 1'b0;
  reg  [79:0]                rx_sc_bits             = 80'd0;
  wire                       remap_triggered, fsm_state, rx_payload_valid, rx_crc_ok;
  wire [3:0]                 rx_map_id;
  wire [11:0]                rx_activation_delta;

  reg          dec_rx_start     = 1'b0;
  reg          dec_rx_pad42     = 1'b0;
  reg          dec_rx_bit       = 1'b0;
  reg          dec_rx_bit_valid = 1'b0;
  reg  [7:0]   dec_q1           = 8'hFF;
  reg  [7:0]   dec_q2           = 8'hFF;
  reg  [7:0]   dec_q3           = 8'hFF;
  reg          dec_plc_valid    = 1'b0;
  reg  [149:0] dec_plc_b0_mid   = 150'd0;
  reg  [149:0] dec_plc_b0_side  = 150'd0;
  wire         dec_plc_req, dec_rx_valid, dec_frame_ok, dec_frame_valid, dec_ser_ovr_sticky;
  wire [4:0]   dec_crc_ok;

  reg  sync_meta_push = 1'b0;
  wire sync_meta_w_full, dl_det_cdc_drop_sticky, remap_cdc_drop_sticky;
  wire fab_lex_port_isolated, fab_lex_link_up, fab_aux_5v_fault;

  wire               aud_out_valid;
  reg                aud_out_ready = 1'b0;
  wire signed [23:0] aud_out_l, aud_out_r;
  reg                fs_mode_aud      = 1'b0;
  reg                lex_aud_in_valid = 1'b0;
  wire               lex_aud_in_ready;
  reg  signed [23:0] lex_aud_in_l     = 24'sd0;
  reg  signed [23:0] lex_aud_in_r     = 24'sd0;
  wire               aud_dl_det_pulse, aud_fsm_state;

  reg                        ext_port_enable = 1'b0;
  reg                        aux_5v_fault    = 1'b0;
  reg                        fault_clear     = 1'b0;
  wire                       aux_5v_enable, port_isolated, link_up;
  reg  [TELEM_BYTES*8-1:0]   telem_tx        = 64'hA5A5_0102_0304_0506;
  wire signed [23:0]         audio_bypass_l, audio_bypass_r;
  wire                       audio_bypass_valid;
  wire                       lvds_tx_valid, lvds_tx_frame_sync, tx_busy;
  wire [LANES-1:0]           lvds_tx_data;
  reg                        lvds_rx_valid = 1'b0;
  reg  [LANES-1:0]           lvds_rx_data  = {LANES{1'b0}};
  wire                       lvds_rx_ready, rx_frame_valid, lex_rx_crc_ok;
  wire                       rx_version_ok, rx_cap_ok;
  wire signed [23:0]         rx_audio_l, rx_audio_r;
  wire                       lex_remap_pulse;

  wmas_iem_artix35t_top #(
      .LANES       (LANES),
      .TELEM_BYTES (TELEM_BYTES),
      .MAX_CANDS   (MAX_CANDS),
      .IDX_W       (IDX_W),
      .FREQ_W      (FREQ_W)
  ) dut (
      .clk_fabric            (clk_fabric),
      .clk_audio             (clk_audio),
      .clk_lex               (clk_lex),
      .por_n                 (por_n),
      .pll_locked_fabric     (pll_locked_fabric),
      .pll_locked_audio      (pll_locked_audio),
      .pll_locked_lex        (pll_locked_lex),
      .rst_n_fabric          (rst_n_fabric),
      .rst_n_audio           (rst_n_audio),
      .rst_n_lex             (rst_n_lex),
      .fab_flush             (fab_flush),
      .aud_flush             (aud_flush),
      .lex_flush             (lex_flush),
      .sample_en             (sample_en),
      .dl_root_sel           (dl_root_sel),
      .dl_s_i                (dl_s_i),
      .dl_s_q                (dl_s_q),
      .dl_search_restart     (dl_search_restart),
      .dl_thresh_mag2        (dl_thresh_mag2),
      .dl_rel_shift          (dl_rel_shift),
      .dl_nominal_start      (dl_nominal_start),
      .dl_metric_valid       (dl_metric_valid),
      .dl_det_pulse          (dl_det_pulse),
      .dl_peak_valid         (dl_peak_valid),
      .dl_peak_idx           (dl_peak_idx),
      .dl_timing_off         (dl_timing_off),
      .align_pulse_ovr_en    (align_pulse_ovr_en),
      .align_pulse_ovr       (align_pulse_ovr),
      .frame_cnt_load        (frame_cnt_load),
      .frame_cnt_load_val    (frame_cnt_load_val),
      .mode_8pair            (mode_8pair),
      .dl_pair_idx           (dl_pair_idx),
      .dl_cluster_idx        (dl_cluster_idx),
      .ul_mic_idx            (ul_mic_idx),
      .ul_slot_idx           (ul_slot_idx),
      .sample_idx            (sample_idx),
      .tdd_phase             (tdd_phase),
      .frame_count           (frame_count),
      .frame_tick            (frame_tick),
      .dl_alloc_valid        (dl_alloc_valid),
      .dl_pair_owner         (dl_pair_owner),
      .mesh_tx_enable_bp     (mesh_tx_enable_bp),
      .remap_enable          (remap_enable),
      .epoch                 (epoch),
      .fsm_init_start        (fsm_init_start),
      .primary_snr_q88       (primary_snr_q88),
      .snr_q88               (snr_q88),
      .primary_freq_khz      (primary_freq_khz),
      .cand_freq_khz         (cand_freq_khz),
      .cand_valid            (cand_valid),
      .active_map_id         (active_map_id),
      .remap_map_id          (remap_map_id),
      .remap_activation_delta(remap_activation_delta),
      .rx_sc_valid           (rx_sc_valid),
      .rx_sc_bits            (rx_sc_bits),
      .remap_triggered       (remap_triggered),
      .fsm_state             (fsm_state),
      .rx_payload_valid      (rx_payload_valid),
      .rx_crc_ok             (rx_crc_ok),
      .rx_map_id             (rx_map_id),
      .rx_activation_delta   (rx_activation_delta),
      .dec_rx_start          (dec_rx_start),
      .dec_rx_pad42          (dec_rx_pad42),
      .dec_rx_bit            (dec_rx_bit),
      .dec_rx_bit_valid      (dec_rx_bit_valid),
      .dec_q1                (dec_q1),
      .dec_q2                (dec_q2),
      .dec_q3                (dec_q3),
      .dec_plc_valid         (dec_plc_valid),
      .dec_plc_b0_mid        (dec_plc_b0_mid),
      .dec_plc_b0_side       (dec_plc_b0_side),
      .dec_plc_req           (dec_plc_req),
      .dec_rx_valid          (dec_rx_valid),
      .dec_crc_ok            (dec_crc_ok),
      .dec_frame_ok          (dec_frame_ok),
      .dec_frame_valid       (dec_frame_valid),
      .dec_ser_ovr_sticky    (dec_ser_ovr_sticky),
      .sync_meta_push        (sync_meta_push),
      .sync_meta_w_full      (sync_meta_w_full),
      .dl_det_cdc_drop_sticky(dl_det_cdc_drop_sticky),
      .remap_cdc_drop_sticky (remap_cdc_drop_sticky),
      .fab_lex_port_isolated (fab_lex_port_isolated),
      .fab_lex_link_up       (fab_lex_link_up),
      .fab_aux_5v_fault      (fab_aux_5v_fault),
      .aud_out_valid         (aud_out_valid),
      .aud_out_ready         (aud_out_ready),
      .aud_out_l             (aud_out_l),
      .aud_out_r             (aud_out_r),
      .fs_mode_aud           (fs_mode_aud),
      .lex_aud_in_valid      (lex_aud_in_valid),
      .lex_aud_in_ready      (lex_aud_in_ready),
      .lex_aud_in_l          (lex_aud_in_l),
      .lex_aud_in_r          (lex_aud_in_r),
      .aud_dl_det_pulse      (aud_dl_det_pulse),
      .aud_fsm_state         (aud_fsm_state),
      .ext_port_enable       (ext_port_enable),
      .aux_5v_fault          (aux_5v_fault),
      .fault_clear           (fault_clear),
      .aux_5v_enable         (aux_5v_enable),
      .port_isolated         (port_isolated),
      .link_up               (link_up),
      .telem_tx              (telem_tx),
      .audio_bypass_l        (audio_bypass_l),
      .audio_bypass_r        (audio_bypass_r),
      .audio_bypass_valid    (audio_bypass_valid),
      .lvds_tx_valid         (lvds_tx_valid),
      .lvds_tx_frame_sync    (lvds_tx_frame_sync),
      .lvds_tx_data          (lvds_tx_data),
      .tx_busy               (tx_busy),
      .lvds_rx_valid         (lvds_rx_valid),
      .lvds_rx_data          (lvds_rx_data),
      .lvds_rx_ready         (lvds_rx_ready),
      .rx_frame_valid        (rx_frame_valid),
      .lex_rx_crc_ok         (lex_rx_crc_ok),
      .rx_version_ok         (rx_version_ok),
      .rx_cap_ok             (rx_cap_ok),
      .rx_audio_l            (rx_audio_l),
      .rx_audio_r            (rx_audio_r),
      .lex_remap_pulse       (lex_remap_pulse)
  );

  always #5  clk_fabric = en_fab ? ~clk_fabric : clk_fabric;
  always #7  clk_audio  = en_aud ? ~clk_audio  : clk_audio;
  always #11 clk_lex    = en_lex ? ~clk_lex    : clk_lex;

  integer bypass_cnt    = 0;
  integer aud_out_cnt   = 0;
  integer dec_frame_cnt = 0;
  integer lex_remap_cnt = 0;
  integer cov_reset     = 0;
  integer cov_lock_drop = 0;
  integer cov_interlock = 0;
  integer cov_no_x      = 0;
  integer cov_meta      = 0;

  reg signed [23:0] got_byp_l = 24'sd0;
  reg signed [23:0] got_byp_r = 24'sd0;

  always @(posedge clk_lex) begin
    if (rst_n_lex) begin
      if (audio_bypass_valid) begin
        bypass_cnt = bypass_cnt + 1;
        got_byp_l  = audio_bypass_l;
        got_byp_r  = audio_bypass_r;
      end
      if (lex_remap_pulse) lex_remap_cnt = lex_remap_cnt + 1;
    end
  end

  always @(posedge clk_fabric) begin
    if (rst_n_fabric && dec_frame_valid) dec_frame_cnt = dec_frame_cnt + 1;
  end

  always @(posedge clk_audio) begin
    if (rst_n_audio && aud_out_valid && aud_out_ready) begin
      aud_out_cnt = aud_out_cnt + 1;
      if (^aud_out_l === 1'bx || ^aud_out_r === 1'bx)
        $fatal(1, "FAIL: X on aud_out PCM when aud_out_valid");
    end
  end

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  task automatic check_no_x_ctrl;
    begin
      check(rst_n_fabric !== 1'bx && rst_n_audio !== 1'bx && rst_n_lex !== 1'bx, "X on rst_n");
      check(dl_metric_valid !== 1'bx && dl_det_pulse !== 1'bx && dl_peak_valid !== 1'bx, "X on dl_sync");
      check(^sample_idx !== 1'bx && ^tdd_phase !== 1'bx && ^frame_count !== 1'bx, "X on timing");
      check(frame_tick !== 1'bx && dl_alloc_valid !== 1'bx && mesh_tx_enable_bp !== 1'bx, "X on phy_alloc");
      check(remap_triggered !== 1'bx && fsm_state !== 1'bx && rx_payload_valid !== 1'bx, "X on ctrl");
      check(dec_plc_req !== 1'bx && dec_rx_valid !== 1'bx && dec_frame_valid !== 1'bx, "X on dec ctrl");
      check(dec_ser_ovr_sticky !== 1'bx && sync_meta_w_full !== 1'bx, "X on ser/meta ctrl");
      check(fab_lex_port_isolated !== 1'bx && fab_lex_link_up !== 1'bx && fab_aux_5v_fault !== 1'bx, "X on fab cdc lvls");
      check(aud_out_valid !== 1'bx && lex_aud_in_ready !== 1'bx, "X on aud stream ctrl");
      check(aud_dl_det_pulse !== 1'bx && aud_fsm_state !== 1'bx, "X on aud evt/lvl");
      check(aux_5v_enable !== 1'bx && port_isolated !== 1'bx && link_up !== 1'bx, "X on interlock");
      check(audio_bypass_valid !== 1'bx && lvds_tx_valid !== 1'bx && lvds_tx_frame_sync !== 1'bx, "X on lex tx");
      check(lvds_rx_ready !== 1'bx && rx_frame_valid !== 1'bx && lex_remap_pulse !== 1'bx, "X on lex rx/evt");
      cov_no_x = cov_no_x + 1;
    end
  endtask

  initial begin
    #250000;
    $fatal(1, "FAIL: watchdog timeout");
  end

  integer i;

  initial begin
    // ---- Phase 1: Async reset assertion with all clocks stopped -----------
    #2;
    por_n             = 1'b0;
    pll_locked_fabric = 1'b0;
    pll_locked_audio  = 1'b0;
    pll_locked_lex    = 1'b0;
    #1;
    check(rst_n_fabric === 1'b0 && rst_n_audio === 1'b0 && rst_n_lex === 1'b0,
          "async reset assert with clocks stopped");

    #8;
    en_fab = 1'b1;
    en_aud = 1'b1;
    en_lex = 1'b1;
    repeat (6) @(posedge clk_lex);

    @(negedge clk_lex);
    por_n             = 1'b1;
    pll_locked_fabric = 1'b1;
    pll_locked_audio  = 1'b1;
    pll_locked_lex    = 1'b1;
    repeat (6) @(posedge clk_lex);
    check(rst_n_fabric === 1'b1 && rst_n_audio === 1'b1 && rst_n_lex === 1'b1,
          "all reset bridges released");
    cov_reset = cov_reset + 1;
    check_no_x_ctrl();

    // ---- Phase 2: Area 6 5V aux-power interlock + cdc_level telemetry -----
    check(port_isolated === 1'b1 && aux_5v_enable === 1'b0 && link_up === 1'b0,
          "resets isolated with 5V rail off");
    repeat (6) @(posedge clk_fabric);
    check(fab_lex_port_isolated === 1'b1, "fab_lex_port_isolated synced 1");

    // Arm port with fault_clear while healthy.
    @(negedge clk_lex);
    ext_port_enable = 1'b1;
    aux_5v_fault    = 1'b0;
    fault_clear     = 1'b1;
    @(posedge clk_lex);
    @(negedge clk_lex);
    fault_clear = 1'b0;
    check(port_isolated === 1'b0 && aux_5v_enable === 1'b1, "5V rail enabled after arm");
    repeat (6) @(posedge clk_fabric);
    check(fab_lex_port_isolated === 1'b0, "fab_lex_port_isolated synced 0");

    // Immediate combinational kill on aux_5v_fault before next clk_lex edge.
    #1;
    aux_5v_fault = 1'b1;
    #1;
    check(aux_5v_enable === 1'b0, "aux_5v_enable killed combinationally");
    @(posedge clk_lex); #1;
    check(port_isolated === 1'b1, "port_isolated latched on fault");
    repeat (6) @(posedge clk_fabric);
    check(fab_aux_5v_fault === 1'b1 && fab_lex_port_isolated === 1'b1,
          "fault and isolation synced to fabric");
    @(negedge clk_lex);
    aux_5v_fault = 1'b0;
    fault_clear  = 1'b1;
    @(posedge clk_lex);
    @(negedge clk_lex);
    fault_clear = 1'b0;
    check(port_isolated === 1'b0 && aux_5v_enable === 1'b1, "5V rail recovered");
    cov_interlock = cov_interlock + 1;

    // Single-domain PLL lock drop on clk_audio only.
    @(negedge clk_audio);
    pll_locked_audio = 1'b0;
    #1;
    check(rst_n_audio === 1'b0 && rst_n_fabric === 1'b1 && rst_n_lex === 1'b1,
          "single-domain audio lock drop");
    repeat (4) @(posedge clk_audio);
    @(negedge clk_audio);
    pll_locked_audio = 1'b1;
    repeat (6) @(posedge clk_audio);
    check(rst_n_audio === 1'b1, "rst_n_audio recovered");
    cov_lock_drop = cov_lock_drop + 1;

    // ---- Phase 3: cdc_level fs_mode + cdc_fifo sync metadata --------------
    @(negedge clk_audio);
    fs_mode_aud = 1'b1;
    repeat (6) @(posedge clk_lex);
    check(dut.lex_fs_mode === 1'b1, "fs_mode synced audio->lex");

    @(negedge clk_fabric);
    frame_cnt_load     = 1'b1;
    frame_cnt_load_val = 24'h123456;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    frame_cnt_load = 1'b0;
    sync_meta_push = 1'b1;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    sync_meta_push = 1'b0;
    repeat (8) @(posedge clk_lex);
    check(dut.lex_fc_hold_r === 24'h123456 && dut.lex_phase_hold_r === 4'd0,
          "coherent {frame_count, tdd_phase} crossed fabric->lex");
    cov_meta = cov_meta + 1;

    // ---- Phase 4: cdc_stream audio -> lex (exact bypass sample) -----------
    @(negedge clk_audio);
    check(lex_aud_in_ready === 1'b1, "lex_aud_in_ready high");
    lex_aud_in_valid = 1'b1;
    lex_aud_in_l     = 24'sh0A5A5A;
    lex_aud_in_r     = -24'sd12345;
    @(posedge clk_audio);
    @(negedge clk_audio);
    lex_aud_in_valid = 1'b0;
    repeat (8) @(posedge clk_lex);
    check(bypass_cnt == 1, "audio crossed audio->lex bypass");
    check(got_byp_l === 24'sh0A5A5A && got_byp_r === -24'sd12345,
          "bypass stereo sample bit-exact");

    // ---- Phase 5: wmas_subband_dec -> serializer -> cdc_stream (fab->aud) -
    // Feed a 384-bit all-zero frame (triggers CRC-fail fallback path cleanly
    // and emits a full 24-sample stereo frame through the CDC stream).
    @(negedge clk_fabric);
    dec_rx_start = 1'b1;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    dec_rx_start = 1'b0;
    for (i = 0; i < 384; i = i + 1) begin
      dec_rx_bit       = 1'b0;
      dec_rx_bit_valid = 1'b1;
      @(posedge clk_fabric);
      @(negedge clk_fabric);
    end
    dec_rx_bit_valid = 1'b0;

    // Hold aud_out_ready low briefly to test backpressure, then drain all 24.
    repeat (1400) @(posedge clk_fabric);
    check(dec_frame_cnt == 1, "wmas_subband_dec emitted decoded frame");
    check(dec_ser_ovr_sticky === 1'b0, "no serializer overrun");
    repeat (8) @(posedge clk_audio);
    check(aud_out_valid === 1'b1, "aud_out_valid held under backpressure");
    @(negedge clk_audio);
    aud_out_ready = 1'b1;
    repeat (80) @(posedge clk_audio);
    check(aud_out_cnt == 24, "all 24 decoded stereo samples crossed fab->aud");

    // ---- Phase 6: ctrl_plane_top remap -> cdc_event (lex) + cdc_level (aud)
    cand_freq_khz[0 +: FREQ_W] = 24'd640000;
    cand_valid[0]              = 1'b1;
    @(negedge clk_fabric);
    frame_cnt_load     = 1'b1;
    frame_cnt_load_val = 24'd0;
    fsm_init_start     = 1'b1;
    primary_snr_q88    = 16'sd5120;
    remap_enable       = 1'b1;
    snr_q88            = -16'sd2560;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    frame_cnt_load = 1'b0;
    fsm_init_start = 1'b0;
    // Feed 6 frame_tick strobes with low SNR (-10.0 dB vs +20.0 dB seed;
    // EMA drops ~0.6 dB/frame, crossing t_swap = +17.0 dB on frame 6).
    for (i = 0; i < 10; i = i + 1) begin
      @(negedge clk_fabric);
      align_pulse_ovr = 1'b1;
      sample_en       = 1'b1;
      @(posedge clk_fabric);
      @(negedge clk_fabric);
      align_pulse_ovr = 1'b0;
      sample_en       = 1'b0;
      repeat (65) @(posedge clk_fabric);
    end
    repeat (20) @(posedge clk_lex);
    check(fsm_state === 1'b1 && aud_fsm_state === 1'b1, "fsm_state synced to aud");
    check(lex_remap_cnt >= 1, "lex_remap_pulse crossed fab->lex");
    check(dl_det_cdc_drop_sticky === 1'b0 && remap_cdc_drop_sticky === 1'b0,
          "no cdc_event drops");
    check_no_x_ctrl();

    $display("COVERAGE: reset=%0d lock_drop=%0d interlock=%0d no_x=%0d meta=%0d bypass=%0d dec_frames=%0d aud_out=%0d lex_remap=%0d",
             cov_reset, cov_lock_drop, cov_interlock, cov_no_x, cov_meta,
             bypass_cnt, dec_frame_cnt, aud_out_cnt, lex_remap_cnt);
    $display("PASS: tb_wmas_iem_top all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
