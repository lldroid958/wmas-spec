// =============================================================================
// WMAS v6.3-rev1-m2-freeze | C §2/§4: 25-bit lossless Joint M/S forward.
//   M = L + R, S = L - R ; L,R 24s [-2^23,2^23-1] -> M,S 25s [-2^24,2^24-1].
// Bit-exact vs reference/wmas_ref/cmfb.py::ms_forward_25bit (integer add/sub).
// Range proof: M in [-2^24, 2^24-2], S in [-2^24+1, 2^24-1] -> no overflow,
// no saturation. ASSUMPTION A1: C §2 prose "[-2^24,+2^24]" is read as the
// 25-bit two's-complement range; +2^24 is unrepresentable and never produced.
// Latency: 1 clk. Throughput 1/cycle. Sync active-low reset. Hold when !valid.
// Verilog-2001 subset, Icarus -g2012 friendly.
// =============================================================================
`default_nettype none
module ms_forward_25bit (
    input  wire               clk,
    input  wire               rst_n,      // synchronous, active-low
    input  wire               i_valid,
    input  wire signed [23:0] i_l,
    input  wire signed [23:0] i_r,
    output reg                o_valid,
    output reg  signed [24:0] o_m,        // M = L + R
    output reg  signed [24:0] o_s         // S = L - R
);
    // Sign-extend to 25 bits so add/sub cannot wrap.
    wire signed [24:0] l_ext = {i_l[23], i_l};
    wire signed [24:0] r_ext = {i_r[23], i_r};
    wire signed [24:0] m_c   = l_ext + r_ext;
    wire signed [24:0] s_c   = l_ext - r_ext;

    always @(posedge clk) begin
        if (!rst_n) begin
            o_valid <= 1'b0;
            o_m     <= 25'sd0;
            o_s     <= 25'sd0;
        end else begin
            o_valid <= i_valid;
            if (i_valid) begin
                o_m <= m_c;
                o_s <= s_c;
            end
        end
    end
endmodule
`default_nettype wire
