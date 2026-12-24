// tb_ul_ctrl_sync_top.sv — cocotb flat port wrapper for ul_ctrl_sync_top
// (ul_sync_est + ul_ta_ctrl + ul_pc_fsm). ROM files ul_phasor.mem /
// ul_pilot.mem are generated into the run dir by ul_ctrl_sync_top.mk.
`timescale 1ns/1ps
`default_nettype none
module tb_ul_ctrl_sync_top (
    input  wire               clk,
    input  wire               rst_n,
    // ul_sync_est stimulus / readout
    input  wire               sample_en,
    input  wire               sym_start,
    input  wire signed [11:0] s_i,
    input  wire signed [11:0] s_q,
    input  wire [2:0]         mic_sel,
    output wire               busy,
    output wire               done,
    output wire               est_valid,
    output wire signed [15:0] tau_q106,
    output wire [3:0]         est_ta_samples,
    output wire signed [15:0] cfo_df_q15,
    output wire signed [15:0] snr_q88,
    input  wire [4:0]         tone_idx,
    output wire signed [23:0] h_i,
    output wire signed [23:0] h_q,
    // TA test override (W3)
    input  wire               ta_err_ovr_en,
    input  wire               ta_ovr_valid,
    input  wire signed [7:0]  ta_err_ovr,
    // ul_ta_ctrl
    output wire signed [7:0]  timing_err_samples,
    output wire [2:0]         ta_samples,
    output wire [1:0]         ta_adj_dir,
    output wire               ta_out_valid,
    // ul_pc_fsm
    input  wire               pc_valid,
    input  wire               reset_erp,
    input  wire signed [15:0] rx_power_dbm_q8,
    output wire [1:0]         tpc_cmd,
    output wire signed [15:0] tx_erp_dbm_q8,
    output wire               pc_out_valid
);
    ul_ctrl_sync_top #(
        .NLANE (3),
        .NTONE (30),
        .CPS   (10),
        .F_PH  ("ul_phasor.mem"),
        .F_PIL ("ul_pilot.mem")
    ) u_dut (
        .clk                (clk),
        .rst_n              (rst_n),
        .sample_en          (sample_en),
        .sym_start          (sym_start),
        .s_i                (s_i),
        .s_q                (s_q),
        .mic_sel            (mic_sel),
        .busy               (busy),
        .done               (done),
        .est_valid          (est_valid),
        .tau_q106           (tau_q106),
        .est_ta_samples     (est_ta_samples),
        .cfo_df_q15         (cfo_df_q15),
        .snr_q88            (snr_q88),
        .tone_idx           (tone_idx),
        .h_i                (h_i),
        .h_q                (h_q),
        .ta_err_ovr_en      (ta_err_ovr_en),
        .ta_ovr_valid       (ta_ovr_valid),
        .ta_err_ovr         (ta_err_ovr),
        .timing_err_samples (timing_err_samples),
        .ta_samples         (ta_samples),
        .ta_adj_dir         (ta_adj_dir),
        .ta_out_valid       (ta_out_valid),
        .pc_valid           (pc_valid),
        .reset_erp          (reset_erp),
        .rx_power_dbm_q8    (rx_power_dbm_q8),
        .tpc_cmd            (tpc_cmd),
        .tx_erp_dbm_q8      (tx_erp_dbm_q8),
        .pc_out_valid       (pc_out_valid)
    );
endmodule
`default_nettype wire
