// =============================================================================
// tb_hb96k_lvds_bridge_top.sv — cocotb flat-port wrapper for
// rtl/hb96k_lvds_bridge_top.sv (Area 4 + Area 6). Verification wrapper: wiring
// only, no glue logic. LANES / TELEM_BYTES / ENDPOINT_TYPE / PROTOCOL_VERSION /
// CAPABILITY_MASK are passed straight through (mk -P overrides).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_hb96k_lvds_bridge_top #(
    parameter integer LANES            = 1,
    parameter integer TELEM_BYTES      = 8,
    parameter [1:0]   ENDPOINT_TYPE    = 2'd0,
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,
    parameter [15:0]  CAPABILITY_MASK  = 16'h0001
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        host_96k_valid,
    input  wire [23:0] host_96k_l,
    input  wire [23:0] host_96k_r,
    output wire        rf_48k_tx_valid,
    output wire [23:0] rf_48k_tx_l,
    output wire [23:0] rf_48k_tx_r,
    input  wire        rf_48k_rx_valid,
    input  wire [23:0] rf_48k_rx_l,
    input  wire [23:0] rf_48k_rx_r,
    output wire        host_96k_rx_valid,
    output wire [23:0] host_96k_rx_even_l,
    output wire [23:0] host_96k_rx_odd_l,
    output wire [23:0] host_96k_rx_even_r,
    output wire [23:0] host_96k_rx_odd_r,
    output wire [5:0]  sample_in_frame,
    output wire [23:0] frame_counter,
    output wire [3:0]  tdd_phase,
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx,
    output wire        framer_busy,
    output wire        tx_dropped,
    output wire        tx_drop_sticky,
    output wire        lvds_tx_valid,
    output wire        lvds_tx_frame_sync,
    output wire [LANES-1:0] lvds_tx_data,
    input  wire        lvds_rx_valid,
    input  wire [LANES-1:0] lvds_rx_data,
    output wire        lvds_rx_ready,
    output wire        rx_frame_valid,
    output wire        rx_crc_ok,
    output wire        rx_len_match,
    output wire [23:0] rx_audio_l,
    output wire [23:0] rx_audio_r,
    output wire [3:0]  rx_tdd_phase,
    output wire [23:0] rx_frame_counter,
    output wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] rx_telem,
    output wire [3:0]  rx_protocol_version,
    output wire [1:0]  rx_endpoint_type,
    output wire        rx_fs_mode,
    output wire [1:0]  rx_lanes_log2,
    output wire [2:0]  rx_reserved,
    output wire [15:0] rx_capability_mask,
    output wire [7:0]  rx_n_audio_slots,
    output wire [7:0]  rx_telem_len,
    output wire [15:0] rx_crc,
    output wire [15:0] rx_calc_crc
);
  hb96k_lvds_bridge_top #(
      .LANES(LANES), .TELEM_BYTES(TELEM_BYTES),
      .ENDPOINT_TYPE(ENDPOINT_TYPE), .PROTOCOL_VERSION(PROTOCOL_VERSION),
      .CAPABILITY_MASK(CAPABILITY_MASK)
  ) u_dut (
      .clk(clk), .rst_n(rst_n),
      .host_96k_valid(host_96k_valid), .host_96k_l(host_96k_l), .host_96k_r(host_96k_r),
      .rf_48k_tx_valid(rf_48k_tx_valid), .rf_48k_tx_l(rf_48k_tx_l), .rf_48k_tx_r(rf_48k_tx_r),
      .rf_48k_rx_valid(rf_48k_rx_valid), .rf_48k_rx_l(rf_48k_rx_l), .rf_48k_rx_r(rf_48k_rx_r),
      .host_96k_rx_valid(host_96k_rx_valid),
      .host_96k_rx_even_l(host_96k_rx_even_l), .host_96k_rx_odd_l(host_96k_rx_odd_l),
      .host_96k_rx_even_r(host_96k_rx_even_r), .host_96k_rx_odd_r(host_96k_rx_odd_r),
      .sample_in_frame(sample_in_frame), .frame_counter(frame_counter), .tdd_phase(tdd_phase),
      .telem_tx(telem_tx), .framer_busy(framer_busy),
      .tx_dropped(tx_dropped), .tx_drop_sticky(tx_drop_sticky),
      .lvds_tx_valid(lvds_tx_valid), .lvds_tx_frame_sync(lvds_tx_frame_sync),
      .lvds_tx_data(lvds_tx_data),
      .lvds_rx_valid(lvds_rx_valid), .lvds_rx_data(lvds_rx_data), .lvds_rx_ready(lvds_rx_ready),
      .rx_frame_valid(rx_frame_valid), .rx_crc_ok(rx_crc_ok), .rx_len_match(rx_len_match),
      .rx_audio_l(rx_audio_l), .rx_audio_r(rx_audio_r),
      .rx_tdd_phase(rx_tdd_phase), .rx_frame_counter(rx_frame_counter), .rx_telem(rx_telem),
      .rx_protocol_version(rx_protocol_version), .rx_endpoint_type(rx_endpoint_type),
      .rx_fs_mode(rx_fs_mode), .rx_lanes_log2(rx_lanes_log2), .rx_reserved(rx_reserved),
      .rx_capability_mask(rx_capability_mask), .rx_n_audio_slots(rx_n_audio_slots),
      .rx_telem_len(rx_telem_len), .rx_crc(rx_crc), .rx_calc_crc(rx_calc_crc)
  );
endmodule
`default_nettype wire
