// =============================================================================
// WMAS v6.3-rev1-m2-freeze | C §2/§4: inverse Joint M/S.
//   L_hat = (M_hat + S_hat)/2, R_hat = (M_hat - S_hat)/2 ; 25s -> 24s.
// Lossless for every encoder-reachable pair (M+S=2L, M-S=2R are even, in range)
// -> matches cmfb.py::ms_inverse_25bit exactly on the lossless path.
// ASSUMPTION A2 (candidate ECO, see report): for arbitrary/corrupted inputs
//   rounding   = round half-away-from-zero (frozen GAP-1 tie rule, C §5.1),
//   saturation = clamp to 24-bit PCM [-2^23, 2^23-1].
// The C §12 limiter/hard clipper (+/-4194304 LSB) is a SEPARATE downstream
// output stage and is NOT applied here (it would break losslessness for
// |L| > 2^22). o_*_half / o_*_sat flag every lossy event.
// Width proof: sum/diff in 27 bits. M+S in [-2^25,2^25-2], M-S in
// [-2^25+1,2^25-1]; the +1 rounding bias needs 27 bits because M-S can be
// exactly 2^25-1 (26 bits would wrap there). After >>>1: [-2^24, 2^24].
// Latency: 1 clk. Throughput 1/cycle. Sync active-low reset.
// =============================================================================
`default_nettype none
module ms_inverse_25bit (
    input  wire               clk,
    input  wire               rst_n,      // synchronous, active-low
    input  wire               i_valid,
    input  wire signed [24:0] i_m_hat,
    input  wire signed [24:0] i_s_hat,
    output reg                o_valid,
    output reg  signed [23:0] o_l_hat,
    output reg  signed [23:0] o_r_hat,
    output reg                o_l_sat,    // L path clamped this cycle
    output reg                o_r_sat,    // R path clamped this cycle
    output reg                o_l_half,   // (M+S) odd: half-LSB rounded
    output reg                o_r_half    // (M-S) odd: half-LSB rounded
);
    localparam signed [26:0] LIM_MAX =  27'sd8388607;   //  2^23 - 1
    localparam signed [26:0] LIM_MIN = -27'sd8388608;   // -2^23

    // 27-bit sum/difference: exact, cannot overflow.
    wire signed [26:0] m27   = {i_m_hat[24], i_m_hat[24], i_m_hat};
    wire signed [26:0] s27   = {i_s_hat[24], i_s_hat[24], i_s_hat};
    wire signed [26:0] sum27 = m27 + s27;
    wire signed [26:0] dif27 = m27 - s27;

    // Divide by 2, round half-away-from-zero:
    //   v >= 0 : (v+1) >>> 1  (ties up;  v+1 <= 2^25 fits 27 bits)
    //   v <  0 :  v    >>> 1  (arithmetic shift = floor, ties down)
    wire signed [26:0] sum_rnd = (sum27 + (sum27[26] ? 27'sd0 : 27'sd1)) >>> 1;
    wire signed [26:0] dif_rnd = (dif27 + (dif27[26] ? 27'sd0 : 27'sd1)) >>> 1;

    // Saturate to the 24-bit PCM range.
    wire               l_sat_c = (sum_rnd > LIM_MAX) || (sum_rnd < LIM_MIN);
    wire               r_sat_c = (dif_rnd > LIM_MAX) || (dif_rnd < LIM_MIN);
    wire signed [23:0] l_sat_v = (sum_rnd > LIM_MAX) ? 24'sh7FFFFF :
                                 (sum_rnd < LIM_MIN) ? 24'sh800000 :
                                                       sum_rnd[23:0];
    wire signed [23:0] r_sat_v = (dif_rnd > LIM_MAX) ? 24'sh7FFFFF :
                                 (dif_rnd < LIM_MIN) ? 24'sh800000 :
                                                       dif_rnd[23:0];

    always @(posedge clk) begin
        if (!rst_n) begin
            o_valid  <= 1'b0;
            o_l_hat  <= 24'sd0;
            o_r_hat  <= 24'sd0;
            o_l_sat  <= 1'b0;
            o_r_sat  <= 1'b0;
            o_l_half <= 1'b0;
            o_r_half <= 1'b0;
        end else begin
            o_valid <= i_valid;
            if (i_valid) begin
                o_l_hat  <= l_sat_v;
                o_r_hat  <= r_sat_v;
                o_l_sat  <= l_sat_c;
                o_r_sat  <= r_sat_c;
                o_l_half <= sum27[0];
                o_r_half <= dif27[0];
            end
        end
    end
endmodule
`default_nettype wire
