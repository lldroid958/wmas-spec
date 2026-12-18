// =============================================================================
// Verification wrapper (no glue logic beyond wiring; invents no unspecified
// behavior). Two independent PLC lanes (Mid / Side) to prove per-stream state
// independence. Flat packed buses follow the tb_adpcm_top.sv convention
// (cocotb getattr).
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_plc_top (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [1:0]   i_valid,
    input  wire [1:0]   i_b0_en,
    input  wire [371:0] i_x_flat,       // 2 * 186 (6 * 31s Q25.6 per lane)
    output wire [1:0]   o_busy,
    output wire [1:0]   o_valid,
    output wire [371:0] o_x_flat,       // 2 * 186
    output wire [3:0]   o_tier,         // 2 * 2
    output wire [31:0]  o_lost_frames,  // 2 * 16
    output wire [1:0]   o_relock
);

    genvar g;
    generate
        for (g = 0; g < 2; g = g + 1) begin : g_lane
            plc_band0 u_plc (
                .clk(clk), .rst_n(rst_n),
                .i_valid(i_valid[g]),
                .i_b0_en(i_b0_en[g]),
                .i_x_flat(i_x_flat[g*186 +: 186]),
                .o_busy(o_busy[g]),
                .o_valid(o_valid[g]),
                .o_x_flat(o_x_flat[g*186 +: 186]),
                .o_tier(o_tier[g*2 +: 2]),
                .o_lost_frames(o_lost_frames[g*16 +: 16]),
                .o_relock(o_relock[g])
            );
        end
    endgenerate

endmodule
`default_nettype wire
