// =============================================================================
// Verification wrapper (no glue logic beyond wiring; invents no unspecified
// behavior). Path C: Mid+Side band0_bfp_dec (1 clk). Path A: forward->inverse
// loopback (2 clk). Path B: direct inverse for rounding/saturation corners
// (1 clk). Band-0 Q25.6 -> 25-bit re-quantization before inverse M/S belongs
// to the synthesis-CMFB/output stage and is intentionally NOT modeled here.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_band0_dec_ms_top (
    input  wire                clk,
    input  wire                rst_n,
    // Path C: Band 0 BFP decode, Mid + Side (1-clk latency)
    input  wire                i_b0_valid,
    input  wire [3:0]          i_e_b_m,
    input  wire [3:0]          i_e_b_s,
    input  wire [95:0]         i_qm_flat,
    input  wire [95:0]         i_qs_flat,
    output wire                o_b0_valid,
    output wire [185:0]        o_xhat_m_flat,
    output wire [185:0]        o_xhat_s_flat,
    // Path A: forward -> inverse round-trip (2-clk latency)
    input  wire                i_ms_valid,
    input  wire signed [23:0]  i_l,
    input  wire signed [23:0]  i_r,
    output wire                o_fwd_valid,   // 1-clk tap
    output wire signed [24:0]  o_m,
    output wire signed [24:0]  o_s,
    output wire                o_rt_valid,    // 2-clk tap
    output wire signed [23:0]  o_l_hat,
    output wire signed [23:0]  o_r_hat,
    output wire                o_rt_l_sat,
    output wire                o_rt_r_sat,
    output wire                o_rt_l_half,
    output wire                o_rt_r_half,
    // Path B: direct inverse (1-clk latency)
    input  wire                i_inv_valid,
    input  wire signed [24:0]  i_m_hat,
    input  wire signed [24:0]  i_s_hat,
    output wire                o_inv_valid,
    output wire signed [23:0]  o_l_hat_d,
    output wire signed [23:0]  o_r_hat_d,
    output wire                o_inv_l_sat,
    output wire                o_inv_r_sat,
    output wire                o_inv_l_half,
    output wire                o_inv_r_half
);
    band0_bfp_dec u_b0_mid (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_b0_valid), .i_e_b(i_e_b_m), .i_q_flat(i_qm_flat),
        .o_valid(o_b0_valid), .o_xhat_flat(o_xhat_m_flat));
    band0_bfp_dec u_b0_side (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_b0_valid), .i_e_b(i_e_b_s), .i_q_flat(i_qs_flat),
        .o_valid(), .o_xhat_flat(o_xhat_s_flat));
    ms_forward_25bit u_fwd (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_ms_valid), .i_l(i_l), .i_r(i_r),
        .o_valid(o_fwd_valid), .o_m(o_m), .o_s(o_s));
    ms_inverse_25bit u_inv_rt (
        .clk(clk), .rst_n(rst_n),
        .i_valid(o_fwd_valid), .i_m_hat(o_m), .i_s_hat(o_s),
        .o_valid(o_rt_valid), .o_l_hat(o_l_hat), .o_r_hat(o_r_hat),
        .o_l_sat(o_rt_l_sat), .o_r_sat(o_rt_r_sat),
        .o_l_half(o_rt_l_half), .o_r_half(o_rt_r_half));
    ms_inverse_25bit u_inv_direct (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_inv_valid), .i_m_hat(i_m_hat), .i_s_hat(i_s_hat),
        .o_valid(o_inv_valid), .o_l_hat(o_l_hat_d), .o_r_hat(o_r_hat_d),
        .o_l_sat(o_inv_l_sat), .o_r_sat(o_inv_r_sat),
        .o_l_half(o_inv_l_half), .o_r_half(o_inv_r_half));
endmodule
`default_nettype wire
