// tb_remap_limiter_top.sv — cocotb flat port wrapper for remap_fsm + safety_limiter_clip.
`timescale 1ns/1ps
`default_nettype none
module tb_remap_limiter_top (
    input  wire               clk,
    input  wire               rst_n,
    // remap_fsm
    input  wire               remap_init_start,
    input  wire signed [15:0] primary_snr_q88,
    input  wire               remap_in_valid,
    input  wire signed [15:0] snr_q88,
    output wire               remap_out_valid,
    output wire signed [23:0] ema_q816,
    output wire               mode,
    output wire [15:0]        standby_cnt,
    output wire [7:0]         cooldown_cnt,
    // safety_limiter_clip
    input  wire               lim_in_valid,
    input  wire signed [23:0] l_in,
    output wire               lim_in_ready,
    output wire               lim_out_valid,
    output wire signed [23:0] y_out,
    output wire [23:0]        gain_q123
);
    remap_fsm u_remap (
        .clk             (clk),
        .rst_n           (rst_n),
        .init_start      (remap_init_start),
        .primary_snr_q88 (primary_snr_q88),
        .in_valid        (remap_in_valid),
        .snr_q88         (snr_q88),
        .out_valid       (remap_out_valid),
        .ema_q816        (ema_q816),
        .mode            (mode),
        .standby_cnt     (standby_cnt),
        .cooldown_cnt    (cooldown_cnt)
    );

    safety_limiter_clip #(.W(24)) u_limiter (
        .clk       (clk),
        .rst_n     (rst_n),
        .in_valid  (lim_in_valid),
        .l_in      (l_in),
        .in_ready  (lim_in_ready),
        .out_valid (lim_out_valid),
        .y_out     (y_out),
        .gain_q123 (gain_q123)
    );
endmodule
`default_nettype wire
