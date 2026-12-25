// =============================================================================
// tb/tb_wmas_mic_top.sv -- Area 7 standalone Icarus integration smoke TB for
// rtl/wmas_mic_artix35t_top.sv (Handheld Mic TX, Artix-7 35T).
//
// Verifies:
//   * Multi-domain reset recovery (async assert with clocks stopped,
//     independent 2-edge sync release, single-domain PLL lock drop/recovery)
//   * Area 6 DETECT / aux-power safety interlock (reset isolated, fault_clear
//     arm, combinational kill on hot-unplug & aux_fault, cdc_level telemetry)
//   * End-to-end CDC handshakes across all 5 primitives:
//       - cdc_stream: dual-hop capsule PCM (audio->lex->fabric->wmas_subband_enc)
//                     including zero-drop bypass while isolated
//       - cdc_fifo  : coherent {frame_count, tdd_phase} (fabric->lex)
//       - cdc_event : frame_tick (fabric->audio), enc_frame_done (fabric->lex)
//       - cdc_level : fs_mode_aud, port_isolated, aux_fault, accessory_detect,
//                     mesh_tx_enable
//   * Zero X-propagation on control outputs
//
// # ASSUMPTION: TB-only non-harmonic clock periods (10 / 14 / 22 ns) exercise
//   asynchronous CDC behavior; not repo parameters.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_wmas_mic_top;
  localparam integer LANES       = 1;
  localparam integer TELEM_BYTES = 8;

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

  reg         sample_en          = 1'b0;
  reg         align_pulse        = 1'b0;
  reg         frame_cnt_load     = 1'b0;
  reg  [23:0] frame_cnt_load_val = 24'd0;
  reg         ext_rx             = 1'b0;
  reg         mode_8pair         = 1'b0;
  reg  [3:0]  dl_pair_idx        = 4'd0;
  reg  [5:0]  dl_cluster_idx     = 6'd0;
  reg  [2:0]  ul_mic_idx         = 3'd0;
  reg  [4:0]  ul_slot_idx        = 5'd0;

  wire [12:0] sample_idx;
  wire [3:0]  tdd_phase;
  wire [23:0] frame_count;
  wire        frame_tick, ul_data_active;
  wire [2:0]  ul_mic_owner;
  wire [53:0] ul_slot_bins;
  wire        mesh_tx_enable;

  reg         enc_pad42      = 1'b0;
  reg         enc_anchor_ovr = 1'b0;
  reg  [13:0] enc_anchor_val = 14'd0;
  wire        enc_in_ready, enc_tx_busy, enc_tx_bit, enc_tx_bit_valid, enc_tx_last;
  wire [8:0]  enc_tx_bit_idx;
  wire        enc_frame_done;
  wire [6:0]  enc_frame_idx;

  reg  sync_meta_push = 1'b0;
  wire sync_meta_w_full, ft_cdc_drop_sticky, fdone_cdc_drop_sticky;
  wire fab_lex_port_isolated, fab_lex_link_up, fab_aux_fault, fab_accessory_detect;

  reg  signed [23:0] mic_adc_pcm   = 24'sd0;
  reg                mic_adc_valid = 1'b0;
  wire               mic_adc_ready;
  reg                fs_mode_aud   = 1'b0;
  wire               aud_frame_tick;

  reg                        ext_port_enable  = 1'b0;
  reg                        accessory_detect = 1'b0;
  reg                        aux_fault        = 1'b0;
  reg                        fault_clear      = 1'b0;
  wire                       aux_pwr_enable, port_isolated, link_up;
  reg  [TELEM_BYTES*8-1:0]   telem_tx         = 64'h55AA_1122_3344_5566;
  reg                        ext_dsp_enable   = 1'b0;
  reg  signed [23:0]         ext_dsp_pcm      = 24'sd0;
  reg                        ext_dsp_valid    = 1'b0;
  wire                       lex_tx_to_enc_drop_sticky;
  wire                       lvds_tx_valid, lvds_tx_frame_sync, tx_busy;
  wire [LANES-1:0]           lvds_tx_data;
  reg                        lvds_rx_valid = 1'b0;
  reg  [LANES-1:0]           lvds_rx_data  = {LANES{1'b0}};
  wire                       lvds_rx_ready, rx_frame_valid, rx_crc_ok;
  wire                       rx_version_ok, rx_cap_ok;
  wire signed [23:0]         rx_audio;
  wire                       lex_enc_frame_done, lex_mesh_tx_enable;

  wmas_mic_artix35t_top #(
      .LANES       (LANES),
      .TELEM_BYTES (TELEM_BYTES)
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
      .ext_rx                   (ext_rx),
      .mode_8pair               (mode_8pair),
      .dl_pair_idx              (dl_pair_idx),
      .dl_cluster_idx           (dl_cluster_idx),
      .ul_mic_idx               (ul_mic_idx),
      .ul_slot_idx              (ul_slot_idx),
      .sample_idx               (sample_idx),
      .tdd_phase                (tdd_phase),
      .frame_count              (frame_count),
      .frame_tick               (frame_tick),
      .ul_data_active           (ul_data_active),
      .ul_mic_owner             (ul_mic_owner),
      .ul_slot_bins             (ul_slot_bins),
      .mesh_tx_enable           (mesh_tx_enable),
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
      .sync_meta_push           (sync_meta_push),
      .sync_meta_w_full         (sync_meta_w_full),
      .ft_cdc_drop_sticky       (ft_cdc_drop_sticky),
      .fdone_cdc_drop_sticky    (fdone_cdc_drop_sticky),
      .fab_lex_port_isolated    (fab_lex_port_isolated),
      .fab_lex_link_up          (fab_lex_link_up),
      .fab_aux_fault            (fab_aux_fault),
      .fab_accessory_detect     (fab_accessory_detect),
      .mic_adc_pcm              (mic_adc_pcm),
      .mic_adc_valid            (mic_adc_valid),
      .mic_adc_ready            (mic_adc_ready),
      .fs_mode_aud              (fs_mode_aud),
      .aud_frame_tick           (aud_frame_tick),
      .ext_port_enable          (ext_port_enable),
      .accessory_detect         (accessory_detect),
      .aux_fault                (aux_fault),
      .fault_clear              (fault_clear),
      .aux_pwr_enable           (aux_pwr_enable),
      .port_isolated            (port_isolated),
      .link_up                  (link_up),
      .telem_tx                 (telem_tx),
      .ext_dsp_enable           (ext_dsp_enable),
      .ext_dsp_pcm              (ext_dsp_pcm),
      .ext_dsp_valid            (ext_dsp_valid),
      .lex_tx_to_enc_drop_sticky(lex_tx_to_enc_drop_sticky),
      .lvds_tx_valid            (lvds_tx_valid),
      .lvds_tx_frame_sync       (lvds_tx_frame_sync),
      .lvds_tx_data             (lvds_tx_data),
      .tx_busy                  (tx_busy),
      .lvds_rx_valid            (lvds_rx_valid),
      .lvds_rx_data             (lvds_rx_data),
      .lvds_rx_ready            (lvds_rx_ready),
      .rx_frame_valid           (rx_frame_valid),
      .rx_crc_ok                (rx_crc_ok),
      .rx_version_ok            (rx_version_ok),
      .rx_cap_ok                (rx_cap_ok),
      .rx_audio                 (rx_audio),
      .lex_enc_frame_done       (lex_enc_frame_done),
      .lex_mesh_tx_enable       (lex_mesh_tx_enable)
  );

  always #5  clk_fabric = en_fab ? ~clk_fabric : clk_fabric;
  always #7  clk_audio  = en_aud ? ~clk_audio  : clk_audio;
  always #11 clk_lex    = en_lex ? ~clk_lex    : clk_lex;

  integer aud_ft_cnt      = 0;
  integer enc_accept_cnt  = 0;
  integer enc_tx_bit_cnt  = 0;
  integer enc_done_cnt    = 0;
  integer lex_fdone_cnt   = 0;
  integer cov_reset       = 0;
  integer cov_lock_drop   = 0;
  integer cov_interlock   = 0;
  integer cov_no_x        = 0;
  integer cov_meta        = 0;

  always @(posedge clk_audio) begin
    if (rst_n_audio && aud_frame_tick) aud_ft_cnt = aud_ft_cnt + 1;
  end

  always @(posedge clk_fabric) begin
    if (rst_n_fabric) begin
      if (dut.enc_stream_valid && enc_in_ready) enc_accept_cnt = enc_accept_cnt + 1;
      if (enc_tx_bit_valid) enc_tx_bit_cnt = enc_tx_bit_cnt + 1;
      if (enc_frame_done)   enc_done_cnt   = enc_done_cnt + 1;
    end
  end

  always @(posedge clk_lex) begin
    if (rst_n_lex && lex_enc_frame_done) lex_fdone_cnt = lex_fdone_cnt + 1;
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
      check(^sample_idx !== 1'bx && ^tdd_phase !== 1'bx && ^frame_count !== 1'bx, "X on timing");
      check(frame_tick !== 1'bx && ul_data_active !== 1'bx && mesh_tx_enable !== 1'bx, "X on tdd ctrl");
      check(^ul_mic_owner !== 1'bx && ^ul_slot_bins !== 1'bx, "X on phy_alloc_map");
      check(enc_in_ready !== 1'bx && enc_tx_busy !== 1'bx && enc_frame_done !== 1'bx, "X on enc ctrl");
      check(sync_meta_w_full !== 1'bx && ft_cdc_drop_sticky !== 1'bx && fdone_cdc_drop_sticky !== 1'bx, "X on fab cdc");
      check(fab_lex_port_isolated !== 1'bx && fab_lex_link_up !== 1'bx, "X on fab lex status");
      check(fab_aux_fault !== 1'bx && fab_accessory_detect !== 1'bx, "X on fab fault/det");
      check(mic_adc_ready !== 1'bx && aud_frame_tick !== 1'bx, "X on aud ctrl");
      check(aux_pwr_enable !== 1'bx && port_isolated !== 1'bx && link_up !== 1'bx, "X on interlock");
      check(lex_tx_to_enc_drop_sticky !== 1'bx && lvds_tx_valid !== 1'bx, "X on lex tx ctrl");
      check(lvds_tx_frame_sync !== 1'bx && lvds_rx_ready !== 1'bx, "X on lex tx/rx");
      check(rx_frame_valid !== 1'bx && lex_enc_frame_done !== 1'bx && lex_mesh_tx_enable !== 1'bx, "X on lex evt/lvl");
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
    // Wait for wmas_subband_enc PRNG warm-up (tpdf_prng init = 117 cycles).
    repeat (130) @(posedge clk_fabric);
    // Toggle ul_slot_idx once after time 0 so Icarus evaluates phy_alloc_map's
    // combinational always @* block (declaration-time init does not trigger it).
    @(negedge clk_fabric);
    ul_slot_idx = 5'd1;
    @(negedge clk_fabric);
    ul_slot_idx = 5'd0;
    @(posedge clk_fabric);
    check(enc_in_ready === 1'b1, "enc_in_ready after PRNG init");
    cov_reset = cov_reset + 1;
    check_no_x_ctrl();

    // ---- Phase 2: Area 6 DETECT / aux-power interlock + cdc_level ---------
    check(port_isolated === 1'b1 && aux_pwr_enable === 1'b0 && link_up === 1'b0,
          "resets isolated with aux rail off");
    repeat (6) @(posedge clk_fabric);
    check(fab_lex_port_isolated === 1'b1, "fab_lex_port_isolated synced 1");

    @(negedge clk_lex);
    ext_port_enable  = 1'b1;
    accessory_detect = 1'b1;
    aux_fault        = 1'b0;
    fault_clear      = 1'b1;
    @(posedge clk_lex);
    @(negedge clk_lex);
    fault_clear = 1'b0;
    check(port_isolated === 1'b0 && aux_pwr_enable === 1'b1, "aux rail enabled");
    repeat (6) @(posedge clk_fabric);
    check(fab_lex_port_isolated === 1'b0 && fab_accessory_detect === 1'b1,
          "armed status synced to fabric");

    // Hot-unplug combinational kill before next clk_lex edge.
    #1;
    accessory_detect = 1'b0;
    #1;
    check(aux_pwr_enable === 1'b0, "aux_pwr_enable killed on hot-unplug");
    @(posedge clk_lex); #1;
    check(port_isolated === 1'b1, "isolated latched on unplug");
    // Re-plug + aux_fault combinational kill check.
    @(negedge clk_lex);
    accessory_detect = 1'b1;
    fault_clear      = 1'b1;
    @(posedge clk_lex);
    @(negedge clk_lex);
    fault_clear = 1'b0;
    check(aux_pwr_enable === 1'b1, "aux rail re-armed after re-plug");
    #1;
    aux_fault = 1'b1;
    #1;
    check(aux_pwr_enable === 1'b0, "aux_pwr_enable killed on aux_fault");
    repeat (6) @(posedge clk_fabric);
    check(fab_aux_fault === 1'b1, "aux_fault synced to fabric");
    @(negedge clk_lex);
    aux_fault = 1'b0;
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

    // ---- Phase 3: cdc_level + cdc_fifo + cdc_event (frame_tick) -----------
    @(negedge clk_audio);
    fs_mode_aud = 1'b1;
    repeat (6) @(posedge clk_lex);
    check(dut.lex_fs_mode === 1'b1, "fs_mode synced audio->lex");
    check(lex_mesh_tx_enable === mesh_tx_enable, "mesh_tx_enable synced fab->lex");

    @(negedge clk_fabric);
    frame_cnt_load     = 1'b1;
    frame_cnt_load_val = 24'h055AA1;
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    frame_cnt_load = 1'b0;
    sync_meta_push = 1'b1;
    sample_en      = 1'b1; // triggers frame_tick pulse at sample_idx == 0
    @(posedge clk_fabric);
    @(negedge clk_fabric);
    sync_meta_push = 1'b0;
    sample_en      = 1'b0;
    repeat (12) @(posedge clk_lex);
    check(dut.lex_fc_hold_r === 24'h055AA1 && dut.lex_phase_hold_r === 4'd0,
          "coherent metadata crossed fabric->lex");
    check(aud_ft_cnt >= 1, "aud_frame_tick crossed fabric->audio");
    cov_meta = cov_meta + 1;

    // ---- Phase 4: Dual-hop cdc_stream (audio->lex->fabric->enc) + fdone ---
    // Note: port_isolated is still 1 from aux_fault clear above, proving the
    // internal capsule TX path drops ZERO samples even while isolated!
    for (i = 0; i < 24; i = i + 1) begin
      @(negedge clk_audio);
      check(mic_adc_ready === 1'b1, "mic_adc_ready high");
      mic_adc_valid = 1'b1;
      mic_adc_pcm   = $signed(24'd1000 * (i + 1));
      @(posedge clk_audio);
      @(negedge clk_audio);
      mic_adc_valid = 1'b0;
      repeat (3) @(posedge clk_audio);
    end

    // Wait for wmas_subband_enc (~848 fabric clks) + cdc_event back to clk_lex.
    repeat (1200) @(posedge clk_fabric);
    repeat (12) @(posedge clk_lex);
    check(enc_accept_cnt == 24, "all 24 mono samples crossed aud->lex->fab");
    check(enc_tx_bit_cnt >= 384, "encoder emitted full 384-bit Mode 0 block");
    check(enc_done_cnt == 1, "enc_frame_done pulsed in fabric");
    check(lex_fdone_cnt >= 1, "lex_enc_frame_done crossed fabric->lex");
    check(lex_tx_to_enc_drop_sticky === 1'b0, "no lex->enc CDC drop");
    check(ft_cdc_drop_sticky === 1'b0 && fdone_cdc_drop_sticky === 1'b0,
          "no cdc_event drops");
    check_no_x_ctrl();

    $display("COVERAGE: reset=%0d lock_drop=%0d interlock=%0d no_x=%0d meta=%0d aud_ft=%0d enc_acc=%0d enc_bits=%0d enc_done=%0d lex_fdone=%0d",
             cov_reset, cov_lock_drop, cov_interlock, cov_no_x, cov_meta,
             aud_ft_cnt, enc_accept_cnt, enc_tx_bit_cnt, enc_done_cnt, lex_fdone_cnt);
    $display("PASS: tb_wmas_mic_top all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
