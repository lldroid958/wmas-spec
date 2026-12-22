// =============================================================================
// Verification wrapper (no glue logic beyond wiring; invents no unspecified
// behavior). Two independent DUTs: wmas_subband_enc and wmas_subband_dec.
// The Python TB shuttles the 384/426-bit serial block from TX to RX exactly like
// tb_codec_pack_top.sv, so it can inject CRC bit-flips and D5 confidence codes.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_subband_codec_top (
    input  wire               clk,
    input  wire               rst_n,
    // ---- encoder ----
    input  wire               enc_valid,
    input  wire signed [23:0] enc_l,
    input  wire signed [23:0] enc_r,
    output wire               enc_in_ready,
    input  wire               enc_pad42,
    input  wire               enc_anchor_ovr,
    input  wire        [13:0] enc_anchor_val,
    output wire               enc_tx_busy,
    output wire               enc_tx_bit,
    output wire               enc_tx_bit_valid,
    output wire        [8:0]  enc_tx_bit_idx,
    output wire               enc_tx_last,
    output wire               enc_busy,
    output wire               enc_frame_done,
    output wire        [6:0]  enc_frame_idx,
    output wire        [13:0] enc_anchor_dbg,
    // ---- decoder ----
    input  wire               dec_rx_start,
    input  wire               dec_rx_pad42,
    input  wire               dec_rx_bit,
    input  wire               dec_rx_bit_valid,
    input  wire        [7:0]  dec_q1,
    input  wire        [7:0]  dec_q2,
    input  wire        [7:0]  dec_q3,
    output wire               dec_rx_busy,
    output wire               dec_rx_valid,
    output wire        [4:0]  dec_crc_ok,
    output wire               dec_frame_ok,
    output wire               dec_b0_en,
    output wire               dec_b1_en,
    output wire               dec_b2_en,
    output wire               dec_b3_en,
    input  wire               dec_plc_valid,
    input  wire        [149:0] dec_plc_b0_mid,
    input  wire        [149:0] dec_plc_b0_side,
    output wire               dec_plc_req,
    output wire               dec_valid,
    output wire        [575:0] dec_l_flat,
    output wire        [575:0] dec_r_flat,
    output wire               dec_busy,
    output wire        [6:0]  dec_frame_idx,
    output wire        [13:0] dec_anchor_dbg
);
    wmas_subband_enc u_enc (
        .clk(clk), .rst_n(rst_n),
        .i_valid(enc_valid), .i_l(enc_l), .i_r(enc_r), .o_in_ready(enc_in_ready),
        .i_pad42(enc_pad42), .i_anchor_ovr(enc_anchor_ovr), .i_anchor_val(enc_anchor_val),
        .o_tx_busy(enc_tx_busy), .o_tx_bit(enc_tx_bit), .o_tx_bit_valid(enc_tx_bit_valid),
        .o_tx_bit_idx(enc_tx_bit_idx), .o_tx_last(enc_tx_last),
        .o_busy(enc_busy), .o_frame_done(enc_frame_done),
        .o_frame_idx(enc_frame_idx), .o_anchor_dbg(enc_anchor_dbg));

    wmas_subband_dec u_dec (
        .clk(clk), .rst_n(rst_n),
        .i_rx_start(dec_rx_start), .i_rx_pad42(dec_rx_pad42),
        .i_rx_bit(dec_rx_bit), .i_rx_bit_valid(dec_rx_bit_valid),
        .i_q1(dec_q1), .i_q2(dec_q2), .i_q3(dec_q3),
        .o_rx_busy(dec_rx_busy), .o_rx_valid(dec_rx_valid), .o_crc_ok(dec_crc_ok),
        .o_frame_ok(dec_frame_ok), .o_b0_en(dec_b0_en), .o_b1_en(dec_b1_en),
        .o_b2_en(dec_b2_en), .o_b3_en(dec_b3_en),
        .i_plc_valid(dec_plc_valid), .i_plc_b0_mid(dec_plc_b0_mid),
        .i_plc_b0_side(dec_plc_b0_side), .o_plc_req(dec_plc_req),
        .o_valid(dec_valid), .o_l_flat(dec_l_flat), .o_r_flat(dec_r_flat),
        .o_busy(dec_busy), .o_frame_idx(dec_frame_idx), .o_anchor_dbg(dec_anchor_dbg));
endmodule
`default_nettype wire
