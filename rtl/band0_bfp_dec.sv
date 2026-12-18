// =============================================================================
// WMAS v6.3-rev1-m2-freeze | C §5.1/§8: Band 0 stateless BFP decoder, 6 samples.
//   x_hat[n] = q_0[n] * 2^(9 - e_b), e_b 4u {0..15}, q 16s.
// Bit-exact vs band0_bfp.py::decode and BOTH golden JSONs (100 + 16 vectors).
// Output format (ASSUMPTION A3): six 31-bit SIGNED Q25.6 words (6 fractional
// bits), value = raw/64; raw = sext31(q) << (15 - e_b). Exact for all e_b/q:
// |raw| <= 2^30 fits 31s; integer part covers +/-2^24, finest LSB 2^-6.
// No rounding, no saturation, no inter-frame state (stateless per C §5.1).
// e_b is a 4-bit port -> the model's out-of-range ValueError is unreachable.
// Packing: i_q_flat[16n+:16]=q[n] (q0 at [15:0]); o_xhat_flat[31n+:31]=x[n].
// Latency: 1 clk per 6-sample frame. Throughput 1 frame/cycle. Sync reset.
// =============================================================================
`default_nettype none
module band0_bfp_dec (
    input  wire         clk,
    input  wire         rst_n,          // synchronous, active-low
    input  wire         i_valid,
    input  wire [3:0]   i_e_b,          // unsigned exponent 0..15
    input  wire [95:0]  i_q_flat,       // {q5,q4,q3,q2,q1,q0}, 16s each
    output reg          o_valid,
    output reg  [185:0] o_xhat_flat     // {x5..x0}, 31s Q25.6 each (raw = x*64)
);
    wire [3:0] sh = 4'd15 - i_e_b;      // 15 - e_b, always 0..15

    wire signed [15:0] q0 = i_q_flat[15:0];
    wire signed [15:0] q1 = i_q_flat[31:16];
    wire signed [15:0] q2 = i_q_flat[47:32];
    wire signed [15:0] q3 = i_q_flat[63:48];
    wire signed [15:0] q4 = i_q_flat[79:64];
    wire signed [15:0] q5 = i_q_flat[95:80];

    // Sign-extend q to 31 bits, then shift left by (15 - e_b).
    // Left shift discards only redundant sign bits (|q| <= 2^15, sh <= 15).
    function automatic signed [30:0] bfp_scale;
        input signed [15:0] q;
        input        [3:0]  s;
        begin
            bfp_scale = {{15{q[15]}}, q} <<< s;
        end
    endfunction

    wire [185:0] xhat_c = { bfp_scale(q5, sh), bfp_scale(q4, sh),
                            bfp_scale(q3, sh), bfp_scale(q2, sh),
                            bfp_scale(q1, sh), bfp_scale(q0, sh) };

    always @(posedge clk) begin
        if (!rst_n) begin
            o_valid     <= 1'b0;
            o_xhat_flat <= 186'd0;
        end else begin
            o_valid <= i_valid;
            if (i_valid) o_xhat_flat <= xhat_c;
        end
    end
endmodule
`default_nettype wire
