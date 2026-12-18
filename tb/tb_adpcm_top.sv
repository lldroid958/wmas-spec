// =============================================================================
// Verification wrapper (no glue logic beyond wiring; invents no unspecified
// behavior). Seven EXT_TPDF lanes B in {1,2,3,4,6,7,10}, each = adpcm_enc +
// standalone adpcm_dec for the lock check, plus one internal-PRNG encoder lane
// (B=10, EXT_TPDF=0) to prove tpdf_prng integration and C3 PRNG free-run.
// Flat packed buses follow the tb_cmfb_top.sv convention (cocotb getattr).
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_adpcm_top (
    input  wire         clk,
    input  wire         rst_n,
    // ---- EXT lanes (7) : encoder stimulus -----------------------------------
    input  wire [6:0]   i_enc_valid,
    input  wire [174:0] i_enc_x,          // 7 * 25
    input  wire [118:0] i_enc_tpdf,       // 7 * 17
    input  wire [6:0]   i_enc_relock,
    input  wire [6:0]   i_enc_anchor_valid,
    input  wire [244:0] i_enc_anchor,     // 7 * 35
    // ---- EXT lanes : standalone decoder stimulus ----------------------------
    input  wire [6:0]   i_dec_valid,
    input  wire [76:0]  i_dec_q,          // 7 * 11
    input  wire [6:0]   i_dec_relock,
    input  wire [6:0]   i_dec_anchor_valid,
    input  wire [244:0] i_dec_anchor,
    // ---- EXT lanes : encoder outputs ----------------------------------------
    output wire [6:0]   o_enc_busy,
    output wire [6:0]   o_enc_valid,
    output wire [76:0]  o_enc_q,          // 7 * 11 (sign-extended)
    output wire [223:0] o_enc_shat,       // 7 * 32
    output wire [90:0]  o_enc_a1,         // 7 * 13
    output wire [90:0]  o_enc_a2,
    output wire [244:0] o_enc_delta,      // 7 * 35
    output wire [223:0] o_enc_s1,
    output wire [223:0] o_enc_s2,
    output wire [76:0]  o_enc_prev_q,
    // ---- EXT lanes : decoder outputs ----------------------------------------
    output wire [6:0]   o_dec_busy,
    output wire [6:0]   o_dec_valid,
    output wire [223:0] o_dec_shat,
    output wire [90:0]  o_dec_a1,
    output wire [90:0]  o_dec_a2,
    output wire [244:0] o_dec_delta,
    output wire [223:0] o_dec_s1,
    output wire [223:0] o_dec_s2,
    output wire [76:0]  o_dec_prev_q,
    // ---- internal-PRNG lane (B=10) ------------------------------------------
    input  wire         int_init_start,
    input  wire [31:0]  int_stream_id,
    output wire         int_prng_ready,
    output wire [31:0]  int_prng_state,
    input  wire         i_int_valid,
    input  wire [24:0]  i_int_x,
    input  wire         i_int_relock,
    input  wire         i_int_anchor_valid,
    input  wire [34:0]  i_int_anchor,
    output wire         o_int_busy,
    output wire         o_int_valid,
    output wire [10:0]  o_int_q,
    output wire [31:0]  o_int_shat,
    output wire [12:0]  o_int_a1,
    output wire [12:0]  o_int_a2,
    output wire [34:0]  o_int_delta,
    output wire [31:0]  o_int_s1,
    output wire [31:0]  o_int_s2
);

    function automatic integer bl_val(input integer idx);
        begin
            case (idx)
                0: bl_val = 1;
                1: bl_val = 2;
                2: bl_val = 3;
                3: bl_val = 4;
                4: bl_val = 6;
                5: bl_val = 7;
                default: bl_val = 10;
            endcase
        end
    endfunction

    genvar g;
    generate
        for (g = 0; g < 7; g = g + 1) begin : g_lane
            localparam integer BL_G = bl_val(g);
            localparam integer QW   = BL_G + 1;

            wire signed [QW-1:0] enc_q_w, enc_pq_w, dec_pq_w;
            wire signed [31:0]   enc_sh_w, enc_s1_w, enc_s2_w;
            wire signed [31:0]   dec_sh_w, dec_s1_w, dec_s2_w;
            wire signed [12:0]   enc_a1_w, enc_a2_w, dec_a1_w, dec_a2_w;
            wire        [34:0]   enc_d_w, dec_d_w;

            adpcm_enc #(.BITS(BL_G), .EXT_TPDF(1), .X_BITS(25)) u_enc (
                .clk(clk), .rst_n(rst_n),
                .init_start(1'b0), .init_stream_id(32'd0),
                .prng_ready(), .prng_state_o(),
                .i_tpdf_q16(i_enc_tpdf[g*17 +: 17]),
                .i_valid(i_enc_valid[g]),
                .i_x(i_enc_x[g*25 +: 25]),
                .o_busy(o_enc_busy[g]),
                .relock_reset(i_enc_relock[g]),
                .anchor_valid(i_enc_anchor_valid[g]),
                .anchor_delta_q10(i_enc_anchor[g*35 +: 35]),
                .o_valid(o_enc_valid[g]),
                .o_q(enc_q_w), .o_shat(enc_sh_w),
                .o_a1(enc_a1_w), .o_a2(enc_a2_w), .o_delta(enc_d_w),
                .o_s1(enc_s1_w), .o_s2(enc_s2_w), .o_prev_q(enc_pq_w)
            );

            adpcm_dec #(.BITS(BL_G)) u_dec (
                .clk(clk), .rst_n(rst_n),
                .i_valid(i_dec_valid[g]),
                .i_q(i_dec_q[g*11 +: QW]),
                .o_busy(o_dec_busy[g]),
                .relock_reset(i_dec_relock[g]),
                .anchor_valid(i_dec_anchor_valid[g]),
                .anchor_delta_q10(i_dec_anchor[g*35 +: 35]),
                .o_valid(o_dec_valid[g]),
                .o_shat(dec_sh_w),
                .o_a1(dec_a1_w), .o_a2(dec_a2_w), .o_delta(dec_d_w),
                .o_s1(dec_s1_w), .o_s2(dec_s2_w), .o_prev_q(dec_pq_w)
            );

            assign o_enc_q[g*11 +: 11]      = {{(11-QW){enc_q_w[QW-1]}}, enc_q_w};
            assign o_enc_shat[g*32 +: 32]   = enc_sh_w;
            assign o_enc_a1[g*13 +: 13]     = enc_a1_w;
            assign o_enc_a2[g*13 +: 13]     = enc_a2_w;
            assign o_enc_delta[g*35 +: 35]  = enc_d_w;
            assign o_enc_s1[g*32 +: 32]     = enc_s1_w;
            assign o_enc_s2[g*32 +: 32]     = enc_s2_w;
            assign o_enc_prev_q[g*11 +: 11] = {{(11-QW){enc_pq_w[QW-1]}}, enc_pq_w};

            assign o_dec_shat[g*32 +: 32]   = dec_sh_w;
            assign o_dec_a1[g*13 +: 13]     = dec_a1_w;
            assign o_dec_a2[g*13 +: 13]     = dec_a2_w;
            assign o_dec_delta[g*35 +: 35]  = dec_d_w;
            assign o_dec_s1[g*32 +: 32]     = dec_s1_w;
            assign o_dec_s2[g*32 +: 32]     = dec_s2_w;
            assign o_dec_prev_q[g*11 +: 11] = {{(11-QW){dec_pq_w[QW-1]}}, dec_pq_w};
        end
    endgenerate

    adpcm_enc #(.BITS(10), .EXT_TPDF(0), .X_BITS(25)) u_enc_int (
        .clk(clk), .rst_n(rst_n),
        .init_start(int_init_start), .init_stream_id(int_stream_id),
        .prng_ready(int_prng_ready), .prng_state_o(int_prng_state),
        .i_tpdf_q16(17'sd0),
        .i_valid(i_int_valid), .i_x(i_int_x),
        .o_busy(o_int_busy),
        .relock_reset(i_int_relock),
        .anchor_valid(i_int_anchor_valid),
        .anchor_delta_q10(i_int_anchor),
        .o_valid(o_int_valid), .o_q(o_int_q), .o_shat(o_int_shat),
        .o_a1(o_int_a1), .o_a2(o_int_a2), .o_delta(o_int_delta),
        .o_s1(o_int_s1), .o_s2(o_int_s2), .o_prev_q()
    );

endmodule
`default_nettype wire
