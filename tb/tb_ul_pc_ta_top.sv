// tb_ul_pc_ta_top.sv — cocotb flat port wrapper for ul_pc_fsm + ul_ta_ctrl.
`timescale 1ns/1ps
`default_nettype none
module tb_ul_pc_ta_top (
    input  wire               clk,
    input  wire               rst_n,
    // ul_pc_fsm (D4, B §12)
    input  wire               pc_valid,
    input  wire               pc_reset_erp,
    input  wire signed [15:0] rx_power_dbm_q8,
    output wire [1:0]         tpc_cmd,
    output wire signed [15:0] tx_erp_dbm_q8,
    output wire               pc_out_valid,
    // ul_ta_ctrl (B §13)
    input  wire               ta_valid,
    input  wire signed [7:0]  timing_err_samples,
    output wire [2:0]         ta_samples,
    output wire [1:0]         ta_adj_dir,
    output wire               ta_out_valid
);
    ul_pc_fsm u_pc (
        .clk             (clk),
        .rst_n           (rst_n),
        .valid           (pc_valid),
        .reset_erp       (pc_reset_erp),
        .rx_power_dbm_q8 (rx_power_dbm_q8),
        .tpc_cmd         (tpc_cmd),
        .tx_erp_dbm_q8   (tx_erp_dbm_q8),
        .out_valid       (pc_out_valid)
    );

    ul_ta_ctrl u_ta (
        .clk                (clk),
        .rst_n              (rst_n),
        .valid              (ta_valid),
        .timing_err_samples (timing_err_samples),
        .ta_samples         (ta_samples),
        .ta_adj_dir         (ta_adj_dir),
        .out_valid          (ta_out_valid)
    );
endmodule
`default_nettype wire
