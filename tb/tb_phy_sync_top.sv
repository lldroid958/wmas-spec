// Flat cocotb wrapper for M2 DL/UL sync DUTs (E §3).
`timescale 1ns/1ps
`default_nettype none
module tb_phy_sync_top (
    input  wire               clk,
    input  wire               rst_n,
    // DL
    input  wire               dl_sample_en,
    input  wire               dl_root_sel,
    input  wire signed [11:0] dl_s_i,
    input  wire signed [11:0] dl_s_q,
    input  wire               dl_search_restart,
    input  wire [32:0]        dl_thresh_mag2,
    input  wire [3:0]         dl_rel_shift,
    input  wire [31:0]        dl_nominal_start,
    output wire               dl_metric_valid,
    output wire signed [31:0] dl_corr_i,
    output wire signed [31:0] dl_corr_q,
    output wire [32:0]        dl_mag2,
    output wire [31:0]        dl_sample_idx,
    output wire [31:0]        dl_win_start,
    output wire               dl_det_flag,
    output wire               dl_det_pulse,
    output wire [32:0]        dl_peak_mag2,
    output wire [31:0]        dl_peak_idx,
    output wire               dl_peak_valid,
    output wire signed [15:0] dl_timing_off,
    // UL
    input  wire               ul_sample_en,
    input  wire               ul_sym_start,
    input  wire signed [11:0] ul_s_i,
    input  wire signed [11:0] ul_s_q,
    input  wire [2:0]         ul_mic_sel,
    output wire               ul_busy,
    output wire               ul_done,
    output wire               ul_est_valid,
    output wire signed [15:0] ul_tau_q106,
    output wire [3:0]         ul_ta_samples,
    output wire signed [15:0] ul_cfo_df_q15,
    output wire signed [15:0] ul_snr_q88,
    input  wire [4:0]         ul_tone_idx,
    output wire signed [23:0] ul_h_i,
    output wire signed [23:0] ul_h_q
);
    dl_sync_corr u_dl (
        .clk(clk), .rst_n(rst_n), .sample_en(dl_sample_en), .root_sel(dl_root_sel),
        .s_i(dl_s_i), .s_q(dl_s_q), .search_restart(dl_search_restart),
        .thresh_mag2(dl_thresh_mag2), .rel_shift(dl_rel_shift),
        .nominal_start(dl_nominal_start),
        .metric_valid(dl_metric_valid), .corr_i(dl_corr_i), .corr_q(dl_corr_q),
        .mag2(dl_mag2), .sample_idx(dl_sample_idx), .win_start(dl_win_start),
        .det_flag(dl_det_flag), .det_pulse(dl_det_pulse),
        .peak_mag2(dl_peak_mag2), .peak_idx(dl_peak_idx), .peak_valid(dl_peak_valid),
        .timing_off(dl_timing_off)
    );
    ul_sync_est u_ul (
        .clk(clk), .rst_n(rst_n), .sample_en(ul_sample_en), .sym_start(ul_sym_start),
        .s_i(ul_s_i), .s_q(ul_s_q), .mic_sel(ul_mic_sel),
        .busy(ul_busy), .done(ul_done), .est_valid(ul_est_valid),
        .tau_q106(ul_tau_q106), .ta_samples(ul_ta_samples),
        .cfo_df_q15(ul_cfo_df_q15), .snr_q88(ul_snr_q88),
        .tone_idx(ul_tone_idx), .h_i(ul_h_i), .h_q(ul_h_q)
    );
endmodule
`default_nettype wire
