// =============================================================================
// tb_lvds_exp_top.sv — cocotb flat-port wrapper for lvds_exp_framer /
// lvds_exp_deframer (Area 6, LEX v1).  Verification wrapper: wiring only.
// Four profiles exercise LANES 1/2, stereo (NSLOTS=2) / mic mono (NSLOTS=1),
// and TELEM_BYTES 8 / 0:
//   a: LANES=1 NSLOTS=2 TELEM_BYTES=8   (stereo, serial)
//   b: LANES=2 NSLOTS=2 TELEM_BYTES=8   (stereo, 2-lane)
//   c: LANES=2 NSLOTS=1 TELEM_BYTES=8   (mic mono, 2-lane)
//   d: LANES=1 NSLOTS=2 TELEM_BYTES=0   (stereo, no telemetry)
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_lvds_exp_top (
    input  wire        clk,
    input  wire        rst_n,

    // ---- profile a framer (LANES=1, NSLOTS=2, TELEM_BYTES=8) ----
    input  wire        fa_start,
    input  wire [3:0]  fa_version,
    input  wire [1:0]  fa_endpoint,
    input  wire        fa_fs_mode,
    input  wire [15:0] fa_cap,
    input  wire [3:0]  fa_phase,
    input  wire [23:0] fa_fc,
    input  wire [47:0] fa_audio,
    input  wire [63:0] fa_telem,
    output wire        fa_busy,
    output wire        fa_out_valid,
    output wire        fa_frame_sync,
    output wire [0:0]  fa_out_data,
    // ---- profile a deframer ----
    input  wire        da_in_valid,
    input  wire [0:0]  da_in_data,
    output wire        da_in_ready,
    output wire        da_frame_valid,
    output wire        da_crc_ok,
    output wire        da_len_match,
    output wire [3:0]  da_version,
    output wire [1:0]  da_endpoint,
    output wire        da_fs_mode,
    output wire [1:0]  da_lanes_log2,
    output wire [2:0]  da_reserved,
    output wire [15:0] da_cap,
    output wire [3:0]  da_phase,
    output wire [23:0] da_fc,
    output wire [7:0]  da_nslots,
    output wire [7:0]  da_tlen,
    output wire [47:0] da_audio,
    output wire [63:0] da_telem,
    output wire [15:0] da_rx_crc,
    output wire [15:0] da_calc_crc,

    // ---- profile b framer (LANES=2, NSLOTS=2, TELEM_BYTES=8) ----
    input  wire        fb_start,
    input  wire [3:0]  fb_version,
    input  wire [1:0]  fb_endpoint,
    input  wire        fb_fs_mode,
    input  wire [15:0] fb_cap,
    input  wire [3:0]  fb_phase,
    input  wire [23:0] fb_fc,
    input  wire [47:0] fb_audio,
    input  wire [63:0] fb_telem,
    output wire        fb_busy,
    output wire        fb_out_valid,
    output wire        fb_frame_sync,
    output wire [1:0]  fb_out_data,
    // ---- profile b deframer ----
    input  wire        db_in_valid,
    input  wire [1:0]  db_in_data,
    output wire        db_in_ready,
    output wire        db_frame_valid,
    output wire        db_crc_ok,
    output wire        db_len_match,
    output wire [3:0]  db_version,
    output wire [1:0]  db_endpoint,
    output wire        db_fs_mode,
    output wire [1:0]  db_lanes_log2,
    output wire [2:0]  db_reserved,
    output wire [15:0] db_cap,
    output wire [3:0]  db_phase,
    output wire [23:0] db_fc,
    output wire [7:0]  db_nslots,
    output wire [7:0]  db_tlen,
    output wire [47:0] db_audio,
    output wire [63:0] db_telem,
    output wire [15:0] db_rx_crc,
    output wire [15:0] db_calc_crc,

    // ---- profile c framer (LANES=2, NSLOTS=1, TELEM_BYTES=8) ----
    input  wire        fc_start,
    input  wire [3:0]  fc_version,
    input  wire [1:0]  fc_endpoint,
    input  wire        fc_fs_mode,
    input  wire [15:0] fc_cap,
    input  wire [3:0]  fc_phase,
    input  wire [23:0] fc_fc,
    input  wire [23:0] fc_audio,
    input  wire [63:0] fc_telem,
    output wire        fc_busy,
    output wire        fc_out_valid,
    output wire        fc_frame_sync,
    output wire [1:0]  fc_out_data,
    // ---- profile c deframer ----
    input  wire        dc_in_valid,
    input  wire [1:0]  dc_in_data,
    output wire        dc_in_ready,
    output wire        dc_frame_valid,
    output wire        dc_crc_ok,
    output wire        dc_len_match,
    output wire [3:0]  dc_version,
    output wire [1:0]  dc_endpoint,
    output wire        dc_fs_mode,
    output wire [1:0]  dc_lanes_log2,
    output wire [2:0]  dc_reserved,
    output wire [15:0] dc_cap,
    output wire [3:0]  dc_phase,
    output wire [23:0] dc_fc,
    output wire [7:0]  dc_nslots,
    output wire [7:0]  dc_tlen,
    output wire [23:0] dc_audio,
    output wire [63:0] dc_telem,
    output wire [15:0] dc_rx_crc,
    output wire [15:0] dc_calc_crc,

    // ---- profile d framer (LANES=1, NSLOTS=2, TELEM_BYTES=0) ----
    input  wire        fd_start,
    input  wire [3:0]  fd_version,
    input  wire [1:0]  fd_endpoint,
    input  wire        fd_fs_mode,
    input  wire [15:0] fd_cap,
    input  wire [3:0]  fd_phase,
    input  wire [23:0] fd_fc,
    input  wire [47:0] fd_audio,
    input  wire [1:0]  fd_telem,        // dummy (TELEM_BYTES=0)
    output wire        fd_busy,
    output wire        fd_out_valid,
    output wire        fd_frame_sync,
    output wire [0:0]  fd_out_data,
    // ---- profile d deframer ----
    input  wire        dd_in_valid,
    input  wire [0:0]  dd_in_data,
    output wire        dd_in_ready,
    output wire        dd_frame_valid,
    output wire        dd_crc_ok,
    output wire        dd_len_match,
    output wire [3:0]  dd_version,
    output wire [1:0]  dd_endpoint,
    output wire        dd_fs_mode,
    output wire [1:0]  dd_lanes_log2,
    output wire [2:0]  dd_reserved,
    output wire [15:0] dd_cap,
    output wire [3:0]  dd_phase,
    output wire [23:0] dd_fc,
    output wire [7:0]  dd_nslots,
    output wire [7:0]  dd_tlen,
    output wire [47:0] dd_audio,
    output wire [1:0]  dd_telem,        // dummy (TELEM_BYTES=0)
    output wire [15:0] dd_rx_crc,
    output wire [15:0] dd_calc_crc
);

  // ---------------- profile a ----------------
  lvds_exp_framer #(.LANES(1), .NSLOTS(2), .TELEM_BYTES(8)) u_fa (
      .clk(clk), .rst_n(rst_n), .start(fa_start),
      .protocol_version(fa_version), .endpoint_type(fa_endpoint), .fs_mode(fa_fs_mode),
      .capability_mask(fa_cap), .tdd_phase(fa_phase), .frame_counter(fa_fc),
      .audio_slots(fa_audio), .telem_data(fa_telem),
      .busy(fa_busy), .out_valid(fa_out_valid), .frame_sync(fa_frame_sync), .out_data(fa_out_data)
  );
  lvds_exp_deframer #(.LANES(1), .NSLOTS(2), .TELEM_BYTES(8)) u_da (
      .clk(clk), .rst_n(rst_n), .in_valid(da_in_valid), .in_data(da_in_data), .in_ready(da_in_ready),
      .frame_valid(da_frame_valid), .crc_ok(da_crc_ok), .len_match(da_len_match),
      .protocol_version(da_version), .endpoint_type(da_endpoint), .fs_mode(da_fs_mode),
      .lanes_log2(da_lanes_log2), .reserved(da_reserved), .capability_mask(da_cap),
      .tdd_phase(da_phase), .frame_counter(da_fc), .n_audio_slots(da_nslots), .telem_len(da_tlen),
      .audio_slots(da_audio), .telem_data(da_telem), .rx_crc(da_rx_crc), .calc_crc(da_calc_crc)
  );

  // ---------------- profile b ----------------
  lvds_exp_framer #(.LANES(2), .NSLOTS(2), .TELEM_BYTES(8)) u_fb (
      .clk(clk), .rst_n(rst_n), .start(fb_start),
      .protocol_version(fb_version), .endpoint_type(fb_endpoint), .fs_mode(fb_fs_mode),
      .capability_mask(fb_cap), .tdd_phase(fb_phase), .frame_counter(fb_fc),
      .audio_slots(fb_audio), .telem_data(fb_telem),
      .busy(fb_busy), .out_valid(fb_out_valid), .frame_sync(fb_frame_sync), .out_data(fb_out_data)
  );
  lvds_exp_deframer #(.LANES(2), .NSLOTS(2), .TELEM_BYTES(8)) u_db (
      .clk(clk), .rst_n(rst_n), .in_valid(db_in_valid), .in_data(db_in_data), .in_ready(db_in_ready),
      .frame_valid(db_frame_valid), .crc_ok(db_crc_ok), .len_match(db_len_match),
      .protocol_version(db_version), .endpoint_type(db_endpoint), .fs_mode(db_fs_mode),
      .lanes_log2(db_lanes_log2), .reserved(db_reserved), .capability_mask(db_cap),
      .tdd_phase(db_phase), .frame_counter(db_fc), .n_audio_slots(db_nslots), .telem_len(db_tlen),
      .audio_slots(db_audio), .telem_data(db_telem), .rx_crc(db_rx_crc), .calc_crc(db_calc_crc)
  );

  // ---------------- profile c (mic mono) ----------------
  lvds_exp_framer #(.LANES(2), .NSLOTS(1), .TELEM_BYTES(8)) u_fc (
      .clk(clk), .rst_n(rst_n), .start(fc_start),
      .protocol_version(fc_version), .endpoint_type(fc_endpoint), .fs_mode(fc_fs_mode),
      .capability_mask(fc_cap), .tdd_phase(fc_phase), .frame_counter(fc_fc),
      .audio_slots(fc_audio), .telem_data(fc_telem),
      .busy(fc_busy), .out_valid(fc_out_valid), .frame_sync(fc_frame_sync), .out_data(fc_out_data)
  );
  lvds_exp_deframer #(.LANES(2), .NSLOTS(1), .TELEM_BYTES(8)) u_dc (
      .clk(clk), .rst_n(rst_n), .in_valid(dc_in_valid), .in_data(dc_in_data), .in_ready(dc_in_ready),
      .frame_valid(dc_frame_valid), .crc_ok(dc_crc_ok), .len_match(dc_len_match),
      .protocol_version(dc_version), .endpoint_type(dc_endpoint), .fs_mode(dc_fs_mode),
      .lanes_log2(dc_lanes_log2), .reserved(dc_reserved), .capability_mask(dc_cap),
      .tdd_phase(dc_phase), .frame_counter(dc_fc), .n_audio_slots(dc_nslots), .telem_len(dc_tlen),
      .audio_slots(dc_audio), .telem_data(dc_telem), .rx_crc(dc_rx_crc), .calc_crc(dc_calc_crc)
  );

  // ---------------- profile d (no telemetry) ----------------
  lvds_exp_framer #(.LANES(1), .NSLOTS(2), .TELEM_BYTES(0)) u_fd (
      .clk(clk), .rst_n(rst_n), .start(fd_start),
      .protocol_version(fd_version), .endpoint_type(fd_endpoint), .fs_mode(fd_fs_mode),
      .capability_mask(fd_cap), .tdd_phase(fd_phase), .frame_counter(fd_fc),
      .audio_slots(fd_audio), .telem_data(fd_telem),
      .busy(fd_busy), .out_valid(fd_out_valid), .frame_sync(fd_frame_sync), .out_data(fd_out_data)
  );
  lvds_exp_deframer #(.LANES(1), .NSLOTS(2), .TELEM_BYTES(0)) u_dd (
      .clk(clk), .rst_n(rst_n), .in_valid(dd_in_valid), .in_data(dd_in_data), .in_ready(dd_in_ready),
      .frame_valid(dd_frame_valid), .crc_ok(dd_crc_ok), .len_match(dd_len_match),
      .protocol_version(dd_version), .endpoint_type(dd_endpoint), .fs_mode(dd_fs_mode),
      .lanes_log2(dd_lanes_log2), .reserved(dd_reserved), .capability_mask(dd_cap),
      .tdd_phase(dd_phase), .frame_counter(dd_fc), .n_audio_slots(dd_nslots), .telem_len(dd_tlen),
      .audio_slots(dd_audio), .telem_data(dd_telem), .rx_crc(dd_rx_crc), .calc_crc(dd_calc_crc)
  );

endmodule
`default_nettype wire
