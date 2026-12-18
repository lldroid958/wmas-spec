// =============================================================================
// Verification wrapper (no glue logic beyond wiring; invents no unspecified
// behavior). Two independent DUTs: cmfb_analysis and cmfb_synthesis. The
// Python TB shuttles subband frames between them exactly like the sequential
// CmfbFixed.analyze_frame() / synthesize_frame() calls in the reference tests.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_cmfb_top (
    input  wire         clk,
    input  wire         rst_n,
    // analysis bank
    input  wire         i_ana_valid,
    input  wire [599:0] i_ana_x_flat,
    output wire         o_ana_valid,
    output wire         o_ana_busy,
    output wire [599:0] o_ana_sb_flat,
    // synthesis bank
    input  wire         i_syn_valid,
    input  wire [599:0] i_syn_sb_flat,
    output wire         o_syn_valid,
    output wire         o_syn_busy,
    output wire [599:0] o_syn_x_flat
);
    cmfb_analysis u_ana (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_ana_valid), .i_x_flat(i_ana_x_flat),
        .o_valid(o_ana_valid), .o_busy(o_ana_busy), .o_sb_flat(o_ana_sb_flat));
    cmfb_synthesis u_syn (
        .clk(clk), .rst_n(rst_n),
        .i_valid(i_syn_valid), .i_sb_flat(i_syn_sb_flat),
        .o_valid(o_syn_valid), .o_busy(o_syn_busy), .o_x_flat(o_syn_x_flat));
endmodule
`default_nettype wire
