// =============================================================================
// tb_codec_pack_top.sv — cocotb flat-port wrapper for codec_pack_tx + codec_unpack_rx.
// Verification wrapper: no glue logic beyond wiring (same convention as
// tb_cmfb_top.sv).  The Python TB collects the TX serial stream, checks it
// bit-for-bit against pack_dl_mode0(), optionally corrupts it, and re-drives
// it into the RX exactly like the sequential reference calls.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_codec_pack_top (
    input  wire        clk,
    input  wire        rst_n,
    // codec_pack_tx
    input  wire        tx_start,
    input  wire        tx_pad42,
    input  wire [3:0]  tx_mode_id,
    input  wire [13:0] tx_anchor_val,
    input  wire [3:0]  tx_b0_mid_e,
    input  wire [95:0] tx_b0_mid_q,
    input  wire [3:0]  tx_b0_side_e,
    input  wire [95:0] tx_b0_side_q,
    input  wire [59:0] tx_b1_mid_q,
    input  wire [35:0] tx_b1_side_q,
    input  wire [17:0] tx_b2_mid_q,
    input  wire [11:0] tx_b2_side_q,
    output wire        tx_busy,
    output wire        tx_bit,
    output wire        tx_bit_valid,
    output wire [8:0]  tx_bit_idx,
    output wire        tx_last,
    // codec_unpack_rx
    input  wire        rx_start,
    input  wire        rx_pad42,
    input  wire        rx_bit,
    input  wire        rx_bit_valid,
    input  wire [7:0]  rx_q1,
    input  wire [7:0]  rx_q2,
    input  wire [7:0]  rx_q3,
    output wire        rx_busy,
    output wire        rx_valid,
    output wire [3:0]  rx_mode_id,
    output wire [13:0] rx_anchor_val,
    output wire [3:0]  rx_b0_mid_e,
    output wire [95:0] rx_b0_mid_q,
    output wire [3:0]  rx_b0_side_e,
    output wire [95:0] rx_b0_side_q,
    output wire [59:0] rx_b1_mid_q,
    output wire [35:0] rx_b1_side_q,
    output wire [17:0] rx_b2_mid_q,
    output wire [11:0] rx_b2_side_q,
    output wire [4:0]  rx_crc_ok,
    output wire        rx_frame_ok,
    output wire        rx_b0_en,
    output wire        rx_b1_en,
    output wire        rx_b2_en,
    output wire        rx_b3_en
);
    codec_pack_tx u_tx (
        .clk          (clk),
        .rst_n        (rst_n),
        .i_start      (tx_start),
        .i_pad42      (tx_pad42),
        .i_mode_id    (tx_mode_id),
        .i_anchor_val (tx_anchor_val),
        .i_b0_mid_e   (tx_b0_mid_e),
        .i_b0_mid_q   (tx_b0_mid_q),
        .i_b0_side_e  (tx_b0_side_e),
        .i_b0_side_q  (tx_b0_side_q),
        .i_b1_mid_q   (tx_b1_mid_q),
        .i_b1_side_q  (tx_b1_side_q),
        .i_b2_mid_q   (tx_b2_mid_q),
        .i_b2_side_q  (tx_b2_side_q),
        .o_busy       (tx_busy),
        .o_bit        (tx_bit),
        .o_bit_valid  (tx_bit_valid),
        .o_bit_idx    (tx_bit_idx),
        .o_last       (tx_last)
    );

    codec_unpack_rx u_rx (
        .clk          (clk),
        .rst_n        (rst_n),
        .i_start      (rx_start),
        .i_pad42      (rx_pad42),
        .i_bit        (rx_bit),
        .i_bit_valid  (rx_bit_valid),
        .i_q1         (rx_q1),
        .i_q2         (rx_q2),
        .i_q3         (rx_q3),
        .o_busy       (rx_busy),
        .o_valid      (rx_valid),
        .o_mode_id    (rx_mode_id),
        .o_anchor_val (rx_anchor_val),
        .o_b0_mid_e   (rx_b0_mid_e),
        .o_b0_mid_q   (rx_b0_mid_q),
        .o_b0_side_e  (rx_b0_side_e),
        .o_b0_side_q  (rx_b0_side_q),
        .o_b1_mid_q   (rx_b1_mid_q),
        .o_b1_side_q  (rx_b1_side_q),
        .o_b2_mid_q   (rx_b2_mid_q),
        .o_b2_side_q  (rx_b2_side_q),
        .o_crc_ok     (rx_crc_ok),
        .o_frame_ok   (rx_frame_ok),
        .o_b0_en      (rx_b0_en),
        .o_b1_en      (rx_b1_en),
        .o_b2_en      (rx_b2_en),
        .o_b3_en      (rx_b3_en)
    );
endmodule
`default_nettype wire
