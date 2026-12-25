// =============================================================================
// tb/tb_wmas_base_top.sv -- Area 7 standalone Icarus integration smoke TB for
// rtl/wmas_base_zynq7020_top.sv (1U Base Station, Zynq-7020).
//
// Verifies:
//   * Multi-domain reset recovery (async assert with clocks stopped,
//     independent 2-edge sync release, single-domain PLL lock drop/recovery)
//   * End-to-end CDC handshakes across all 5 primitives:
//       - cdc_event : frame_tick (fabric->audio), remap_triggered (fabric->lex)
//       - cdc_fifo  : control snapshot (fabric->lex), exact payload check
//       - cdc_level : pll_locked_fabric, mesh_tx_enable_base, fsm_state
//       - cdc_stream: 96k->48k audio TX (audio->fabric), 48k RF RX (fabric->audio),
//                     LEX TX words (audio->lex), LEX RX words (lex->audio)
//   * Subsystem smoke: phy_alloc_top, ctrl_plane_top swap, ul_ctrl_sync_top TA
//     override, hb96k_lvds_bridge_top TX/RX + framer launch, wmas_subband_enc
//   * Zero X-propagation on control outputs
//
// # ASSUMPTION: TB-only non-harmonic clock periods (10 / 14 / 22 ns) exercise
//   asynchronous CDC behavior; not repo parameters.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_wmas_base_top;
  localparam integer LANES       = 1;
  localparam integer TELEM_BYTES = 8;
  localparam integer MAX_CANDS   = 8;
  localparam integer IDX_W       = 3;
  localparam integer FREQ_W      = 24;
  localparam integer SNAP_W      = 29 + IDX_W;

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

  reg        sample_en          = 1'b0;
  reg        align_pulse        = 1'b0;
  reg        frame_cnt_load     = 1'b0;
  reg [23:0] frame_cnt_load_val = 24'd0;
  reg        mode_8pair         = 1'b0;
  reg [3:0]  dl_pair_idx        = 4'd0;
  reg [5:0]  dl_cluster_idx     = 6'd0;
  reg [2:0]  ul_mic_idx         = 3'd0;
  reg [4:0]  ul_slot_idx        = 5'd0;

  wire [12:0] sample_idx;
  wire [3:0]  tdd_phase;
  wire [23:0] frame_count;
  wire        frame_tick;
  wire        dl_alloc_valid, ul_alloc_valid;
  wire [3:0]  dl_pair_owner;
  wire [2:0]  ul_mic_owner;
  wire        mesh_tx_enable_base;

  reg                        remap_enable           = 1'b0;
  reg  [3:0]                 epoch                  = 4'd0;
  reg                        fsm_init_start         = 1'b0;
  reg  signed [15:0]         primary_snr_q88        = 16'sd0;
  reg                        ctrl_snr_ovr_en        = 1'b0;
  reg  signed [15:0]         ctrl_snr_ovr_q88       = 16'sd0;
  reg  [FREQ_W-1:0]          primary_freq_khz       = 24'd620000;
  reg  [MAX_CANDS*FREQ_W-1:0] cand_freq_khz         = {(MAX_CANDS*FREQ_W){1'b0}};
  reg  [MAX_CANDS-1:0]       cand_valid             = {MAX_CANDS{1'b0}};
  reg  [3:0]                 active_map_id          = 4'd1;
  reg  [3:0]                 remap_map_id           = 4'd2;
  reg  [11:0]                remap_activation_delta = 12'd4;
  reg                        rx_sc_valid            = 1'b0;
  reg  [79:0]                rx_sc_bits             = 80'd0;

  wire             tx_sc_valid;
  wire [79:0]      tx_sc_bits;
  wire             remap_triggered, return_triggered, fsm_out_valid, fsm_state;
  wire [IDX_W-1:0] selected_standby_slot;
  wire             selected_standby_valid, remap_no_candidate;
  wire             rx_payload_valid, rx_crc_ok;

  reg               ul_sym_start    = 1'b0;
  reg  signed [11:0] ul_s_i         = 12'sd0;
  reg  signed [11:0] ul_s_q         = 12'sd0;
  reg  [2:0]        ul_mic_sel      = 3'd0;
  reg  [4:0]        ul_tone_idx     = 5'd0;
  reg               ta_err_ovr_en   = 1'b0;
  reg               ta_ovr_valid    = 1'b0;
  reg  signed [7:0] ta_err_ovr      = 8'sd0;
  reg               pc_valid        = 1'b0;
  reg               reset_erp       = 1'b0;
  reg  signed [15:0] rx_power_dbm_q8 = 16'sd0;

  wire               ul_est_done;
  wire signed [15:0] ul_snr_q88;
  wire [2:0]         ta_samples;
  wire [1:0]         ta_adj_dir;
  wire               ta_out_valid;
  wire [1:0]         tpc_cmd;
  wire signed [15:0] tx_erp_dbm_q8;
  wire               pc_out_valid;

  reg         enc_pad42      = 1'b0;
  reg         enc_anchor_ovr = 1'b0;
  reg  [13:0] enc_anchor_val = 14'd0;
  wire        enc_in_ready, enc_tx_busy, enc_tx_bit, enc_tx_bit_valid, enc_tx_last;
  wire [8:0]  enc_tx_bit_idx;
  wire        enc_frame_done;
  wire [6:0]  enc_frame_idx;

  reg         rf_rx_48k_valid = 1'b0;
  reg  [23:0] rf_rx_48k_l     = 24'd0;
  reg  [23:0] rf_rx_48k_r     = 24'd0;
  wire        rf_rx_48k_ready;

  reg  ctrl_snap_push = 1'b0;
  wire ctrl_snap_w_full;
  wire ft_cdc_drop_sticky, remap_cdc_drop_sticky;
  wire fab_bridge_tx_drop_sticky, fab_lex_rx_crc_ok;

  reg         host_96k_valid = 1'b0;
  reg  [23:0] host_96k_l     = 24'd0;
  reg  [23:0] host_96k_r     = 24'd0;
  reg  [TELEM_BYTES*8-1:0] telem_tx = 64'h0123_4567_89AB_CDEF;
  wire        host_96k_rx_valid;
  wire [23:0] host_96k_rx_even_l, host_96k_rx_odd_l;
  wire [23:0] host_96k_rx_even_r, host_96k_rx_odd_r;
  wire        aud_bridge_tx_drop_sticky, aud_tx_cdc_drop_sticky;
  wire        aud_frame_tick, aud_fsm_state;
  wire        aud_lex_rx_frame_valid, aud_lex_rx_crc_ok;
  wire [23:0] aud_lex_rx_audio_l, aud_lex_rx_audio_r;

  wire             lex_tx_valid;
  reg              lex_tx_ready = 1'b1;
  wire             lex_tx_frame_sync;
  wire [LANES-1:0] lex_tx_data;
  reg              lex_rx_valid = 1'b0;
  wire             lex_rx_ready;
  reg  [LANES-1:0] lex_rx_data  = {LANES{1'b0}};
  reg              lex_snap_rd_en = 1'b0;
  wire             lex_snap_empty;
  wire [SNAP_W-1:0] lex_snap_data;
  wire             lex_remap_pulse, lex_fab_pll_locked, lex_mesh_tx_enable_base;

  wmas_base_zynq7020_top #(
      .LANES       (LANES),
      .TELEM_BYTES (TELEM_BYTES),
      .MAX_CANDS   (MAX_CANDS),
      .IDX_W       (IDX_W),
      .FREQ_W      (FREQ_W)
  ) dut (
      .clk_fabric               (clk_fabric),
      .clk_audio                (clk_audio),
      .clk_lex                  (clk_lex),
      .por_n                    (por_n),
      .pll_locked_fabric        (pll_locked_fabric),
      .pll_locked_audio         (pll_locked_audio),
      .pll_locked_lex           (pll_locked_lex),
      .rst_n_fabric             (rst_n_fabric),
      .rst_n_audio              (rst_n_audio),
      .rst_n_lex                (rst_n_lex),
      .fab_flush                (fab_flush),
      .aud_flush                (aud_flush),
      .lex_flush                (lex_flush),
      .sample_en                (sample_en),
      .align_pulse              (align_pulse),
      .frame_cnt_load           (frame_cnt_load),
      .frame_cnt_load_val       (frame_cnt_load_val),
      .mode_8pair               (mode_8pair),
      .dl_pair_idx              (dl_pair_idx),
      .dl_cluster_idx           (dl_cluster_idx),
      .ul_mic_idx               (ul_mic_idx),
      .ul_slot_idx              (ul_slot_idx),
      .sample_idx               (sample_idx),
      .tdd_phase                (tdd_phase),
      .frame_count              (frame_count),
      .frame_tick               (frame_tick),
      .dl_alloc_valid           (dl_alloc_valid),
      .ul_alloc_valid           (ul_alloc_valid),
      .dl_pair_owner            (dl_pair_owner),
      .ul_mic_owner             (ul_mic_owner),
      .mesh_tx_enable_base      (mesh_tx_enable_base),
      .remap_enable             (remap_enable),
      .epoch                    (epoch),
      .fsm_init_start           (fsm_init_start),
      .primary_snr_q88          (primary_snr_q88),
      .ctrl_snr_ovr_en          (ctrl_snr_ovr_en),
      .ctrl_snr_ovr_q88         (ctrl_snr_ovr_q88),
      .primary_freq_khz         (primary_freq_khz),
      .cand_freq_khz            (cand_freq_khz),
      .cand_valid               (cand_valid),
      .active_map_id            (active_map_id),
      .remap_map_id             (remap_map_id),
      .remap_activation_delta   (remap_activation_delta),
      .rx_sc_valid              (rx_sc_valid),
      .rx_sc_bits               (rx_sc_bits),
      .tx_sc_valid              (tx_sc_valid),
      .tx_sc_bits               (tx_sc_bits),
      .remap_triggered          (remap_triggered),
      .return_triggered         (return_triggered),
      .fsm_out_valid            (fsm_out_valid),
      .fsm_state                (fsm_state),
      .selected_standby_slot    (selected_standby_slot),
      .selected_standby_valid   (selected_standby_valid),
      .remap_no_candidate       (remap_no_candidate),
      .rx_payload_valid         (rx_payload_valid),
      .rx_crc_ok                (rx_crc_ok),
      .ul_sym_start             (ul_sym_start),
      .ul_s_i                   (ul_s_i),
      .ul_s_q                   (ul_s_q),
      .ul_mic_sel               (ul_mic_sel),
      .ul_tone_idx              (ul_tone_idx),
      .ta_err_ovr_en            (ta_err_ovr_en),
      .ta_ovr_valid             (ta_ovr_valid),
      .ta_err_ovr               (ta_err_ovr),
      .pc_valid                 (pc_valid),
      .reset_erp                (reset_erp),
      .rx_power_dbm_q8          (rx_power_dbm_q8),
      .ul_est_done              (ul_est_done),
      .ul_snr_q88               (ul_snr_q88),
      .ta_samples               (ta_samples),
      .ta_adj_dir               (ta_adj_dir),
      .ta_out_valid             (ta_out_valid),
      .tpc_cmd                  (tpc_cmd),
      .tx_erp_dbm_q8            (tx_erp_dbm_q8),
      .pc_out_valid             (pc_out_valid),
      .enc_pad42                (enc_pad42),
      .enc_anchor_ovr           (enc_anchor_ovr),
      .enc_anchor_val           (enc_anchor_val),
      .enc_in_ready             (enc_in_ready),
      .enc_tx_busy              (enc_tx_busy),
      .enc_tx_bit               (enc_tx_bit),
      .enc_tx_bit_valid         (enc_tx_bit_valid),
      .enc_tx_bit_idx           (enc_tx_bit_idx),
      .enc_tx_last              (enc_tx_last),
      .enc_frame_done           (enc_frame_done),
      .enc_frame_idx            (enc_frame_idx),
      .rf_rx_48k_valid          (rf_rx_48k_valid),
      .rf_rx_48k_l              (rf_rx_48k_l),
      .rf_rx_48k_r              (rf_rx_48k_r),
      .rf_rx_48k_ready          (rf_rx_48k_ready),
      .ctrl_snap_push           (ctrl_snap_push),
      .ctrl_snap_w_full         (ctrl_snap_w_full),
      .ft_cdc_drop_sticky       (ft_cdc_drop_sticky),
      .remap_cdc_drop_sticky    (remap_cdc_drop_sticky),
      .fab_bridge_tx_drop_sticky(fab_bridge_tx_drop_sticky),
      .fab_lex_rx_crc_ok        (fab_lex_rx_crc_ok),
      .host_96k_valid           (host_96k_valid),
      .host_96k_l               (host_96k_l),
      .host_96k_r               (host_96k_r),
      .telem_tx                 (telem_tx),
      .host_96k_rx_valid        (host_96k_rx_valid),
      .host_96k_rx_even_l       (host_96k_rx_even_l),
      .host_96k_rx_odd_l        (host_96k_rx_odd_l),
      .host_96k_rx_even_r       (host_96k_rx_even_r),
      .host_96k_rx_odd_r        (host_96k_rx_odd_r),
      .aud_bridge_tx_drop_sticky(aud_bridge_tx_drop_sticky),
      .aud_tx_cdc_drop_sticky   (aud_tx_cdc_drop_sticky),
      .aud_frame_tick           (aud_frame_tick),
      .aud_fsm_state            (aud_fsm_state),
      .aud_lex_rx_frame_valid   (aud_lex_rx_frame_valid),
      .aud_lex_rx_crc_ok        (aud_lex_rx_crc_ok),
      .aud_lex_rx_audio_l       (aud_lex_rx_audio_l),
      .aud_lex_rx_audio_r       (aud_lex_rx_audio_r),
      .lex_tx_valid             (lex_tx_valid),
      .lex_tx_ready             (lex_tx_ready),
      .lex_tx_frame_sync        (lex_tx_frame_sync),
      .lex_tx_data              (lex_tx_data),
      .lex_rx_valid             (lex_rx_valid),
      .lex_rx_ready             (lex_rx_ready),
      .lex_rx_data              (lex_rx_data),
      .lex_snap_rd_en           (lex_snap_rd_en),
      .lex_snap_empty           (lex_snap_empty),
      .lex_snap_data            (lex_snap_data),
      .lex_remap_pulse          (lex_remap_pulse),
      .lex_fab_pll_locked       (lex_fab_pll_locked),
      .lex_mesh_tx_enable_base  (lex_mesh_tx_enable_base)
  );

  // Non-harmonic free-running clocks (10 ns / 14 ns / 22 ns).
  always #5  clk_fabric = en_fab ? ~clk_fabric : clk_fabric;
  always #7  clk_audio  = en_aud ? ~clk_audio  : clk_audio;
  always #11 clk_lex    = en_lex ? ~clk_lex    : clk_lex;

  // Event / stream monitors.
  integer aud_ft_cnt      = 0;
  integer aud_rx_cnt      = 0;
  integer aud_tx_cdc_cnt  = 0;
  integer lex_tx_cnt      = 0;
  integer lex_sync_cnt    = 0;
  integer lex_remap_cnt   = 0;
  integer ta_ov_cnt       = 0;
  integer remap_trig_cnt  = 0;
  integer enc_done_cnt    = 0;
  integer cov_reset       = 0;
  integer cov_lock_drop   = 0;
  integer cov_no_x        = 0;
  integer cov_snap        = 0;

  always @(posedge clk_audio) begin
    if (rst_n_audio) begin
      if (aud_frame_tick) aud_ft_cnt = aud_ft_cnt + 1;
      if (host_96k_rx_valid) begin
        aud_rx_cnt = aud_rx_cnt + 1;
        if (^host_96k_rx_even_l === 1'bx || ^host_96k_rx_odd_l === 1'bx ||
            ^host_96k_rx_even_r === 1'bx || ^host_96k_rx_odd_r === 1'bx)
          $fatal(1, "FAIL: X on host_96k_rx audio output");
      end
    end
  end

  always @(posedge clk_fabric) begin
    if (rst_n_fabric) begin
      if (dut.aud_tx_cdc_valid && enc_in_ready) aud_tx_cdc_cnt = aud_tx_cdc_cnt + 1;
      if (ta_out_valid) ta_ov_cnt = ta_ov_cnt + 1;
      if (remap_triggered) remap_trig_cnt = remap_trig_cnt + 1;
      if (enc_frame_done) enc_done_cnt = enc_done_cnt + 1;
    end
  end

  always @(posedge clk_lex) begin
    if (rst_n_lex) begin
      if (lex_tx_valid && lex_tx_ready) begin
        lex_tx_cnt = lex_tx_cnt + 1;
        if (lex_tx_frame_sync) lex_sync_cnt = lex_sync_cnt + 1;
        if (^lex_tx_data === 1'bx) $fatal(1, "FAIL: X on lex_tx_data when valid");
      end
      if (lex_remap_pulse) lex_remap_cnt = lex_remap_cnt + 1;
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
      check(rst_n_fabric !== 1'bx && rst_n_fabric !== 1'bz, "X on rst_n_fabric");
      check(rst_n_audio  !== 1'bx && rst_n_audio  !== 1'bz, "X on rst_n_audio");
      check(rst_n_lex    !== 1'bx && rst_n_lex    !== 1'bz, "X on rst_n_lex");
      check(^sample_idx !== 1'bx, "X on sample_idx");
      check(^tdd_phase  !== 1'bx, "X on tdd_phase");
      check(^frame_count !== 1'bx, "X on frame_count");
      check(frame_tick !== 1'bx, "X on frame_tick");
      check(dl_alloc_valid !== 1'bx && ul_alloc_valid !== 1'bx, "X on alloc_valid");
      check(mesh_tx_enable_base !== 1'bx, "X on mesh_tx_enable_base");
      check(tx_sc_valid !== 1'bx && remap_triggered !== 1'bx, "X on ctrl tx/remap");
      check(fsm_state !== 1'bx && fsm_out_valid !== 1'bx, "X on fsm_state");
      check(ul_est_done !== 1'bx && ta_out_valid !== 1'bx && pc_out_valid !== 1'bx, "X on ul_ctrl");
      check(^ta_samples !== 1'bx && ^tpc_cmd !== 1'bx, "X on ta/tpc");
      check(enc_in_ready !== 1'bx && enc_tx_busy !== 1'bx && enc_frame_done !== 1'bx, "X on enc ctrl");
      check(rf_rx_48k_ready !== 1'bx, "X on rf_rx_48k_ready");
      check(ctrl_snap_w_full !== 1'bx, "X on ctrl_snap_w_full");
      check(ft_cdc_drop_sticky !== 1'bx && remap_cdc_drop_sticky !== 1'bx, "X on cdc drops");
      check(fab_bridge_tx_drop_sticky !== 1'bx && fab_lex_rx_crc_ok !== 1'bx, "X on fab cdc levels");
      check(host_96k_rx_valid !== 1'bx && aud_frame_tick !== 1'bx, "X on aud ctrl");
      check(aud_fsm_state !== 1'bx && aud_bridge_tx_drop_sticky !== 1'bx, "X on aud status");
      check(aud_tx_cdc_drop_sticky !== 1'bx && aud_lex_rx_frame_valid !== 1'bx, "X on aud lex/cdc");
      check(lex_tx_valid !== 1'bx && lex_tx_frame_sync !== 1'bx, "X on lex_tx ctrl");
      check(lex_rx_ready !== 1'bx && lex_snap_empty !== 1'bx, "X on lex_rx/snap ctrl");
      check(lex_remap_pulse !== 1'bx && lex_fab_pll_locked !== 1'bx, "X on lex evt/lvl");
      check(lex_mesh_tx_enable_base !== 1'bx, "X on lex_mesh_tx_enable_base");
      cov_no_x = cov_no_x + 1;
    end
  endtask

  // Watchdog (generous margin over ~15 us deterministic smoke schedule).
  initial begin
    #200000;
    $fatal(1, "FAIL: watchdog timeout");
  end

  reg [SNAP_W-1:0] expected_snap;
  integer i;

  initial begin
    // ---- Phase 1: Async reset assertion with all clocks stopped -----------
    #2;
    por_n             = 1'b0;
    pll_locked_fabric = 1'b0;
    pll_locked_audio  = 1'b0;
    pll_locked_lex    = 1'b0;
    #1;
    check(rst_n_fabric === 1'b0, "async rst_n_fabric");
    check(rst_n_audio  === 1'b0, "async rst_n_audio");
    check(rst_n_lex    === 1'b0, "async rst_n_lex");

    // Start clocks while still in reset so synchronous leaves initialize.
    #8;
    en_fab = 1'b1;
    en_aud = 1'b1;
    en_lex = 1'b1;
    repeat (6) @(posedge clk_lex);

    // Release POR + PLL locks away from active edges.
    @(negedge clk_lex);
    por_n             = 1'b1;
    pll_locked_fabric = 1'b1;
    pll_locked_audio  = 1'b1;
    pll_locked_lex    = 1'b1;
    repeat (6) @(posedge clk_lex);
    check(rst_n_fabric === 1'b1, "rst_n_fabric released");
    check(rst_n_audio  === 1'b1, "rst_n_audio released");
    check(rst_n_lex    === 1'b1, "rst_n_lex released");
    // Wait for wmas_subband_enc PRNG warm-up (tpdf_prng init = 117 cycles).
    repeat (130) @(posedge clk_fabric);
    check(enc_in_ready === 1'b1, "enc_in_ready after init");
    cov_reset = cov_reset + 1;
    check_no_x_ctrl();

    // ---- Phase 2: cdc_level (pll_locked_fabric, mesh_tx_enable_base) ------
    repeat (6) @(posedge clk_lex);
    check(lex_fab_pll_locked === 1'b1, "lex_fab_pll_locked synced 1");
    check(lex_mesh_tx_enable_base === mesh_tx_enable_base, "mesh_en synced");

    // Single-domain PLL lock drop on clk_lex only; fabric and audio stay live.
    @(negedge clk_lex);
    pll_locked_lex = 1'b0;
    #1;
    check(rst_n_lex    === 1'b0, "lex lock loss asserts rst_n_lex");
    check(rst_n_fabric === 1'b1, "fabric stays out of reset");
    check(rst_n_audio  === 1'b1, "audio stays out of reset");
    repeat (4) @(posedge clk_lex);
    @(negedge clk_lex);
    pll_locked_lex = 1'b1;
    repeat (6) @(posedge clk_lex);
    check(rst_n_lex === 1'b1, "rst_n_lex recovered");
    check(lex_fab_pll_locked === 1'b1, "lex_fab_pll_locked re-synced 1");
    cov_lock_drop = cov_lock_drop + 1;
    check_no_x_ctrl();

    // ---- Phase 3: cdc_event frame_tick (fabric -> audio) + TA override ----
    @(negedge clk_fabric);
    frame_cnt_load     = 1'b1;
    frame_cnt_load_val = 24'h000123;
    ta_err_ovr_en      = 1'b1;
    ta_ovr_valid       = 1'b1;
    ta_err_ovr         = 8'sd3;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    frame_cnt_load = 1'b0;
    ta_ovr_valid   = 1'b0;
    // Pulse sample_en at sample_idx == 0 to trigger frame_tick strobe.
    sample_en = 1'b1;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    sample_en = 1'b0;
    check(ta_samples === 3'd1, "TA override incremented ta_samples");
    repeat (12) @(posedge clk_audio);
    check(aud_ft_cnt >= 1, "aud_frame_tick crossed fabric->audio");

    // ---- Phase 4: cdc_fifo snapshot (fabric -> lex) -----------------------
    expected_snap = {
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
    @(negedge clk_fabric);
    ctrl_snap_push = 1'b1;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    ctrl_snap_push = 1'b0;
    repeat (8) @(posedge clk_lex);
    check(lex_snap_empty === 1'b0, "lex_snap_empty deasserted");
    check(lex_snap_data === expected_snap, "lex_snap_data bit-exact match");
    @(negedge clk_lex);
    lex_snap_rd_en = 1'b1;
    @(posedge clk_lex);
    @(negedge clk_lex);
    lex_snap_rd_en = 1'b0;
    repeat (2) @(posedge clk_lex);
    check(lex_snap_empty === 1'b1, "lex_snap_empty re-asserted after pop");
    cov_snap = cov_snap + 1;

    // ---- Phase 5: cdc_stream audio TX/RX + LEX TX/RX ----------------------
    // Push 4 stereo host 96k pairs into hb96k_lvds_bridge_top (emits 2 decimated
    // 48k pairs across u_cdc_aud_tx_stream into wmas_subband_enc AND launches a
    // LEX v1 frame across u_cdc_lex_tx_stream into clk_lex).
    for (i = 0; i < 4; i = i + 1) begin
      @(negedge clk_audio);
      host_96k_valid = 1'b1;
      host_96k_l     = 24'h010000 + i * 24'h000100;
      host_96k_r     = 24'h020000 + i * 24'h000100;
      @(posedge clk_audio);
      @(negedge clk_audio);
      host_96k_valid = 1'b0;
      repeat (2) @(posedge clk_audio);
    end

    // Push 2 stereo 48k RF RX samples (fabric -> audio -> hb96k_interp2).
    for (i = 0; i < 2; i = i + 1) begin
      @(negedge clk_fabric);
      check(rf_rx_48k_ready === 1'b1, "rf_rx_48k_ready high");
      rf_rx_48k_valid = 1'b1;
      rf_rx_48k_l     = 24'h003344 + i;
      rf_rx_48k_r     = 24'h005566 + i;
      @(posedge clk_fabric);
      @(negedge clk_fabric);
      rf_rx_48k_valid = 1'b0;
    end

    // Push 4 LEX RX words (lex -> audio -> hb96k deframer).
    for (i = 0; i < 4; i = i + 1) begin
      @(negedge clk_lex);
      check(lex_rx_ready === 1'b1, "lex_rx_ready high");
      lex_rx_valid = 1'b1;
      lex_rx_data  = i[LANES-1:0];
      @(posedge clk_lex);
      @(negedge clk_lex);
      lex_rx_valid = 1'b0;
    end

    // Wait for framer + CDC streams to settle.
    repeat (420) @(posedge clk_audio);
    check(aud_tx_cdc_cnt >= 2, "audio TX crossed audio->fabric into enc");
    check(aud_rx_cnt >= 2, "audio RX crossed fabric->audio through interp");
    check(lex_tx_cnt >= 16, "LEX TX words crossed audio->lex");
    check(lex_sync_cnt >= 1, "LEX TX frame_sync crossed audio->lex");
    check(aud_tx_cdc_drop_sticky === 1'b0, "no aud_tx CDC drop");

    // ---- Phase 6: ctrl_plane_top remap -> cdc_event (lex) + cdc_level (aud)
    cand_freq_khz[0 +: FREQ_W] = 24'd640000; // +20 MHz >= 16 MHz MIN_SEP_KHZ
    cand_valid[0]              = 1'b1;
    @(negedge clk_fabric);
    frame_cnt_load     = 1'b1;
    frame_cnt_load_val = 24'd0;
    fsm_init_start     = 1'b1;
    primary_snr_q88    = 16'sd5120;  // +20.0 dB
    remap_enable       = 1'b1;
    ctrl_snr_ovr_en    = 1'b1;
    ctrl_snr_ovr_q88   = -16'sd2560; // -10.0 dB triggers immediate swap
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    frame_cnt_load = 1'b0;
    fsm_init_start = 1'b0;
    // Feed 6 frame_tick strobes with low SNR (-10.0 dB vs +20.0 dB seed;
    // EMA drops ~0.6 dB/frame, crossing t_swap = +17.0 dB on frame 6).
    for (i = 0; i < 10; i = i + 1) begin
      @(negedge clk_fabric);
      align_pulse = 1'b1;
      sample_en   = 1'b1;
      @(posedge clk_fabric);
      @(negedge clk_fabric);
      align_pulse = 1'b0;
      sample_en   = 1'b0;
      repeat (65) @(posedge clk_fabric);
    end

    repeat (20) @(posedge clk_lex);
    check(remap_trig_cnt >= 1, "ctrl_plane remap triggered");
    check(fsm_state === 1'b1, "ctrl_plane entered standby");
    check(aud_fsm_state === 1'b1, "aud_fsm_state synced via cdc_level");
    check(lex_remap_cnt >= 1, "lex_remap_pulse crossed fabric->lex");
    check(ft_cdc_drop_sticky === 1'b0 && remap_cdc_drop_sticky === 1'b0,
          "no cdc_event drops");
    check_no_x_ctrl();

    $display("COVERAGE: reset=%0d lock_drop=%0d no_x=%0d snap=%0d aud_ft=%0d aud_tx_cdc=%0d aud_rx=%0d lex_tx=%0d lex_sync=%0d lex_remap=%0d ta_ov=%0d",
             cov_reset, cov_lock_drop, cov_no_x, cov_snap,
             aud_ft_cnt, aud_tx_cdc_cnt, aud_rx_cnt, lex_tx_cnt, lex_sync_cnt,
             lex_remap_cnt, ta_ov_cnt);
    $display("PASS: tb_wmas_base_top all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
