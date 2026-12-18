// tb_band0_bfp_top.sv — DUT wrapper for cocotb (no stimulus; Python drives everything)
`timescale 1ns/1ps
module tb_band0_bfp_top;
    reg clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    reg         init_start_z = 0, init_start_d = 0, init_start_p = 0;
    reg  [31:0] sid_z = 0, sid_d = 0, sid_p = 0;
    reg         in_valid_z = 0, in_valid_d = 0;
    reg  signed [24:0] in_data_z = 0, in_data_d = 0;
    wire        in_ready_z, in_ready_d, prng_ready_z, prng_ready_d;
    wire        eb_valid_z, eb_valid_d, out_valid_z, out_valid_d, out_last_z, out_last_d;
    wire [3:0]  eb_o_z, eb_o_d;
    wire signed [15:0] out_data_z, out_data_d;
    wire [31:0] prng_state_z, prng_state_d;
    reg         draw_stb_p = 0, pair_stb_p = 0;
    wire        init_done_p, busy_p, tpdf_valid_p;
    wire signed [16:0] tpdf_q16_p;
    wire [31:0] state_o_p;

    band0_bfp_enc #(.DITHER_EN(0)) u_enc_zero (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_z), .init_stream_id(sid_z),
        .prng_ready(prng_ready_z), .in_valid(in_valid_z), .in_ready(in_ready_z),
        .in_data(in_data_z), .eb_valid(eb_valid_z), .eb_o(eb_o_z),
        .out_valid(out_valid_z), .out_data(out_data_z), .out_last(out_last_z),
        .prng_state_o(prng_state_z));

    band0_bfp_enc #(.DITHER_EN(1)) u_enc_dith (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_d), .init_stream_id(sid_d),
        .prng_ready(prng_ready_d), .in_valid(in_valid_d), .in_ready(in_ready_d),
        .in_data(in_data_d), .eb_valid(eb_valid_d), .eb_o(eb_o_d),
        .out_valid(out_valid_d), .out_data(out_data_d), .out_last(out_last_d),
        .prng_state_o(prng_state_d));

    tpdf_prng u_prng (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_p), .init_stream_id(sid_p),
        .init_done(init_done_p), .busy(busy_p), .draw_stb(draw_stb_p), .pair_stb(pair_stb_p),
        .tpdf_q16(tpdf_q16_p), .tpdf_valid(tpdf_valid_p), .state_o(state_o_p));
endmodule
