// =============================================================================
// WMAS v6.3-rev1.12 | C §3 / §3.1: M2 fixed-point L=48, M=4 CMFB ANALYSIS bank.
//   24-sample 48 kHz frame (25-bit signed M/S) -> 4 bands x 6 subband samples
//   (25-bit signed integer LSB). Bit-exact vs CmfbFixed.analyze_frame() in
//   reference/wmas_ref/cmfb.py (frozen Q1.17 coefficients, 48-bit accumulator,
//   single GAP-1 RH_A rounding, [-2^24, 2^24-1] saturation).
//
// Microarchitecture (ASSUMPTION A1/A3, see tb/test_cmfb_rtl.py header):
//   * 4 time-division-multiplexed MAC lanes (one per band) -> 4 DSP48E1
//     (25x18 signed multiply, 48-bit P accumulate). 48 tap cycles per
//     decimated output slot, 6 slots/frame.
//   * in_buf[0..47] newest-first shift register, exactly the model's in_buf.
//   * Frame-parallel flat buses (ASSUMPTION A1): sample s at i_x_flat[25*s+:25];
//     subband out[b][j] at o_sb_flat[25*(6*b+j)+:25] (band-major, model layout).
//   * i_valid accepted only while !o_busy (ASSUMPTION A5); o_valid is a 1-cycle
//     pulse; o_sb_flat holds until the next frame completes.
// Latency: 325 clk from accept edge to o_valid edge; frame period 326 clk.
//   325 clk = 3.39 us @ 96 MHz << 20 us M2-LAT-1 encode budget (E §2-3).
// Worst-case |acc| = 2^24 * 205847 = 2^41.65 < 2^47: 48-bit acc never overflows
// for legal 25-bit inputs (params/reconciliation.yaml CMFB-05/06).
// Sync active-low reset. No BRAM, no SRL (dynamic-indexed history).
// =============================================================================
`default_nettype none
module cmfb_analysis (
    input  wire         clk,
    input  wire         rst_n,          // synchronous, active-low
    input  wire         i_valid,        // frame request; ignored while o_busy
    input  wire [599:0] i_x_flat,       // 24 x 25s, sample s at [25*s +: 25]
    output reg          o_valid,        // 1-cycle pulse: frame complete
    output wire         o_busy,
    output wire [599:0] o_sb_flat       // 4x6 x 25s, out[b][j] at [25*(6*b+j) +: 25]
);
    localparam [2:0] ST_IDLE  = 3'd0,
                     ST_PUSH  = 3'd1,
                     ST_MAC   = 3'd2,
                     ST_DRAIN = 3'd3,
                     ST_WB    = 3'd4,
                     ST_FIN   = 3'd5;

    reg [2:0] state;
    reg       busy_r;
    assign o_busy = busy_r;

    reg signed [24:0] x_f    [0:23];    // latched input frame
    reg signed [24:0] in_buf [0:47];    // newest-first history (model in_buf)
    reg signed [24:0] out_sb [0:23];    // out[b][j] at index 6*b + j
    reg [4:0] s_cnt;                    // input sample index 0..23
    reg [2:0] out_j;                    // subband column 0..5
    reg [5:0] n_cnt;                    // tap index 0..47

    // DSP48E1 operand registers (shared sample A port, per-band B port)
    reg signed [24:0] a_r;
    reg signed [17:0] b0_r, b1_r, b2_r, b3_r;
    (* use_dsp = "yes" *) reg signed [47:0] acc0, acc1, acc2, acc3;

    // Frozen Q1.17 analysis coefficients h_q17[k][n] = cmfb_coeff_q17()
    // (reference/wmas_ref/cmfb.py, ECO v6.3-rev1.12). 18-bit signed, |h| < 2^17.
    // The synthesis bank reuses this table time-reversed (index 47-n), C §3.1.
    function automatic signed [17:0] cmfb_h(input [1:0] k, input [5:0] n);
        begin
            case ({k, n})
                8'd0: cmfb_h = -18'sd1;
                8'd1: cmfb_h = -18'sd1;
                8'd2: cmfb_h = 18'sd2;
                8'd3: cmfb_h = 18'sd9;
                8'd4: cmfb_h = 18'sd33;
                8'd5: cmfb_h = 18'sd89;
                8'd6: cmfb_h = 18'sd171;
                8'd7: cmfb_h = 18'sd231;
                8'd8: cmfb_h = 18'sd194;
                8'd9: cmfb_h = 18'sd58;
                8'd10: cmfb_h = 18'sd0;
                8'd11: cmfb_h = 18'sd348;
                8'd12: cmfb_h = 18'sd1320;
                8'd13: cmfb_h = 18'sd2652;
                8'd14: cmfb_h = 18'sd3526;
                8'd15: cmfb_h = 18'sd3079;
                8'd16: cmfb_h = 18'sd1335;
                8'd17: cmfb_h = -18'sd158;
                8'd18: cmfb_h = 18'sd1191;
                8'd19: cmfb_h = 18'sd7330;
                8'd20: cmfb_h = 18'sd17669;
                8'd21: cmfb_h = 18'sd28506;
                8'd22: cmfb_h = 18'sd34599;
                8'd23: cmfb_h = 18'sd32194;
                8'd24: cmfb_h = 18'sd21512;
                8'd25: cmfb_h = 18'sd6882;
                8'd26: cmfb_h = -18'sd5670;
                8'd27: cmfb_h = -18'sd11806;
                8'd28: cmfb_h = -18'sd10970;
                8'd29: cmfb_h = -18'sd5990;
                8'd30: cmfb_h = -18'sd793;
                8'd31: cmfb_h = 18'sd1998;
                8'd32: cmfb_h = 18'sd2057;
                8'd33: cmfb_h = 18'sd701;
                8'd34: cmfb_h = -18'sd527;
                8'd35: cmfb_h = -18'sd882;
                8'd36: cmfb_h = -18'sd522;
                8'd37: cmfb_h = 18'sd2;
                8'd38: cmfb_h = 18'sd292;
                8'd39: cmfb_h = 18'sd291;
                8'd40: cmfb_h = 18'sd154;
                8'd41: cmfb_h = 18'sd34;
                8'd42: cmfb_h = -18'sd18;
                8'd43: cmfb_h = -18'sd22;
                8'd44: cmfb_h = -18'sd14;
                8'd45: cmfb_h = -18'sd8;
                8'd46: cmfb_h = -18'sd4;
                8'd47: cmfb_h = -18'sd2;
                8'd64: cmfb_h = -18'sd2;
                8'd65: cmfb_h = -18'sd2;
                8'd66: cmfb_h = 18'sd4;
                8'd67: cmfb_h = 18'sd17;
                8'd68: cmfb_h = 18'sd8;
                8'd69: cmfb_h = -18'sd75;
                8'd70: cmfb_h = -18'sd145;
                8'd71: cmfb_h = 18'sd54;
                8'd72: cmfb_h = 18'sd343;
                8'd73: cmfb_h = 18'sd165;
                8'd74: cmfb_h = -18'sd1;
                8'd75: cmfb_h = 18'sd615;
                8'd76: cmfb_h = 18'sd310;
                8'd77: cmfb_h = -18'sd2248;
                8'd78: cmfb_h = -18'sd2990;
                8'd79: cmfb_h = 18'sd722;
                8'd80: cmfb_h = 18'sd2357;
                8'd81: cmfb_h = -18'sd449;
                8'd82: cmfb_h = 18'sd3393;
                8'd83: cmfb_h = 18'sd12940;
                8'd84: cmfb_h = 18'sd4146;
                8'd85: cmfb_h = -18'sd24166;
                8'd86: cmfb_h = -18'sd29331;
                8'd87: cmfb_h = 18'sd7554;
                8'd88: cmfb_h = 18'sd37976;
                8'd89: cmfb_h = 18'sd19599;
                8'd90: cmfb_h = -18'sd16147;
                8'd91: cmfb_h = -18'sd20843;
                8'd92: cmfb_h = -18'sd2574;
                8'd93: cmfb_h = 18'sd5078;
                8'd94: cmfb_h = 18'sd672;
                8'd95: cmfb_h = 18'sd469;
                8'd96: cmfb_h = 18'sd3632;
                8'd97: cmfb_h = 18'sd1998;
                8'd98: cmfb_h = -18'sd1502;
                8'd99: cmfb_h = -18'sd1557;
                8'd100: cmfb_h = -18'sd122;
                8'd101: cmfb_h = -18'sd2;
                8'd102: cmfb_h = -18'sd247;
                8'd103: cmfb_h = 18'sd68;
                8'd104: cmfb_h = 18'sd273;
                8'd105: cmfb_h = 18'sd97;
                8'd106: cmfb_h = -18'sd50;
                8'd107: cmfb_h = -18'sd39;
                8'd108: cmfb_h = -18'sd3;
                8'd109: cmfb_h = 18'sd7;
                8'd110: cmfb_h = 18'sd4;
                8'd111: cmfb_h = 18'sd0;
                8'd128: cmfb_h = 18'sd0;
                8'd129: cmfb_h = 18'sd4;
                8'd130: cmfb_h = -18'sd7;
                8'd131: cmfb_h = -18'sd3;
                8'd132: cmfb_h = 18'sd39;
                8'd133: cmfb_h = -18'sd50;
                8'd134: cmfb_h = -18'sd97;
                8'd135: cmfb_h = 18'sd273;
                8'd136: cmfb_h = -18'sd68;
                8'd137: cmfb_h = -18'sd247;
                8'd138: cmfb_h = 18'sd2;
                8'd139: cmfb_h = -18'sd122;
                8'd140: cmfb_h = 18'sd1557;
                8'd141: cmfb_h = -18'sd1502;
                8'd142: cmfb_h = -18'sd1998;
                8'd143: cmfb_h = 18'sd3632;
                8'd144: cmfb_h = -18'sd469;
                8'd145: cmfb_h = 18'sd672;
                8'd146: cmfb_h = -18'sd5078;
                8'd147: cmfb_h = -18'sd2574;
                8'd148: cmfb_h = 18'sd20843;
                8'd149: cmfb_h = -18'sd16147;
                8'd150: cmfb_h = -18'sd19599;
                8'd151: cmfb_h = 18'sd37976;
                8'd152: cmfb_h = -18'sd7554;
                8'd153: cmfb_h = -18'sd29331;
                8'd154: cmfb_h = 18'sd24166;
                8'd155: cmfb_h = 18'sd4146;
                8'd156: cmfb_h = -18'sd12940;
                8'd157: cmfb_h = 18'sd3393;
                8'd158: cmfb_h = 18'sd449;
                8'd159: cmfb_h = 18'sd2357;
                8'd160: cmfb_h = -18'sd722;
                8'd161: cmfb_h = -18'sd2990;
                8'd162: cmfb_h = 18'sd2248;
                8'd163: cmfb_h = 18'sd310;
                8'd164: cmfb_h = -18'sd615;
                8'd165: cmfb_h = -18'sd1;
                8'd166: cmfb_h = -18'sd165;
                8'd167: cmfb_h = 18'sd343;
                8'd168: cmfb_h = -18'sd54;
                8'd169: cmfb_h = -18'sd145;
                8'd170: cmfb_h = 18'sd75;
                8'd171: cmfb_h = 18'sd8;
                8'd172: cmfb_h = -18'sd17;
                8'd173: cmfb_h = 18'sd4;
                8'd174: cmfb_h = 18'sd2;
                8'd175: cmfb_h = -18'sd2;
                8'd192: cmfb_h = -18'sd2;
                8'd193: cmfb_h = 18'sd4;
                8'd194: cmfb_h = -18'sd8;
                8'd195: cmfb_h = 18'sd14;
                8'd196: cmfb_h = -18'sd22;
                8'd197: cmfb_h = 18'sd18;
                8'd198: cmfb_h = 18'sd34;
                8'd199: cmfb_h = -18'sd154;
                8'd200: cmfb_h = 18'sd291;
                8'd201: cmfb_h = -18'sd292;
                8'd202: cmfb_h = 18'sd2;
                8'd203: cmfb_h = 18'sd522;
                8'd204: cmfb_h = -18'sd882;
                8'd205: cmfb_h = 18'sd527;
                8'd206: cmfb_h = 18'sd701;
                8'd207: cmfb_h = -18'sd2057;
                8'd208: cmfb_h = 18'sd1998;
                8'd209: cmfb_h = 18'sd793;
                8'd210: cmfb_h = -18'sd5990;
                8'd211: cmfb_h = 18'sd10970;
                8'd212: cmfb_h = -18'sd11806;
                8'd213: cmfb_h = 18'sd5670;
                8'd214: cmfb_h = 18'sd6882;
                8'd215: cmfb_h = -18'sd21512;
                8'd216: cmfb_h = 18'sd32194;
                8'd217: cmfb_h = -18'sd34599;
                8'd218: cmfb_h = 18'sd28506;
                8'd219: cmfb_h = -18'sd17669;
                8'd220: cmfb_h = 18'sd7330;
                8'd221: cmfb_h = -18'sd1191;
                8'd222: cmfb_h = -18'sd158;
                8'd223: cmfb_h = -18'sd1335;
                8'd224: cmfb_h = 18'sd3079;
                8'd225: cmfb_h = -18'sd3526;
                8'd226: cmfb_h = 18'sd2652;
                8'd227: cmfb_h = -18'sd1320;
                8'd228: cmfb_h = 18'sd348;
                8'd229: cmfb_h = 18'sd0;
                8'd230: cmfb_h = 18'sd58;
                8'd231: cmfb_h = -18'sd194;
                8'd232: cmfb_h = 18'sd231;
                8'd233: cmfb_h = -18'sd171;
                8'd234: cmfb_h = 18'sd89;
                8'd235: cmfb_h = -18'sd33;
                8'd236: cmfb_h = 18'sd9;
                8'd237: cmfb_h = -18'sd2;
                8'd238: cmfb_h = -18'sd1;
                8'd239: cmfb_h = 18'sd1;
                default: cmfb_h = 18'sd0;
            endcase
        end
    endfunction

    // GAP-1 round half-away-from-zero, applied exactly once to the full-precision
    // integer sum, then saturate to [-2^24, 2^24-1] (C §3.1; bit-exact vs
    // _rh_a_div(acc, 2^17) followed by _sat_25s in cmfb.py):
    //   RH_A(v / 2^17) = sign(v) * floor((|v| + 2^16) / 2^17)
    function automatic signed [24:0] rh_a_sat25(input signed [51:0] v);
        reg signed [52:0] vs;
        reg signed [52:0] mag;
        reg signed [52:0] rnd;
        reg signed [52:0] q;
        begin
            vs  = v;                              // sign-extend 52 -> 53
            mag = (vs < 0) ? -vs : vs;            // |v| (worst case < 2^44)
            rnd = (mag + 53'sd65536) >>> 17;      // floor((|v| + 2^16) / 2^17)
            q   = (vs < 0) ? -rnd : rnd;          // single RH_A rounding
            if (q > 53'sd16777215)       rh_a_sat25 = 25'sh0FFFFFF;  // +2^24 - 1
            else if (q < -53'sd16777216) rh_a_sat25 = 25'sh1000000;  // -2^24
            else                         rh_a_sat25 = q[24:0];
        end
    endfunction

    genvar g;
    generate
        for (g = 0; g < 24; g = g + 1) begin : g_pack
            assign o_sb_flat[25*g +: 25] = out_sb[g];
        end
    endgenerate

    always @(posedge clk) begin : p_main
        integer i;
        if (!rst_n) begin
            state   <= ST_IDLE;
            busy_r  <= 1'b0;
            o_valid <= 1'b0;
            s_cnt   <= 5'd0;
            out_j   <= 3'd0;
            n_cnt   <= 6'd0;
            a_r     <= 25'sd0;
            b0_r    <= 18'sd0;
            b1_r    <= 18'sd0;
            b2_r    <= 18'sd0;
            b3_r    <= 18'sd0;
            acc0    <= 48'sd0;
            acc1    <= 48'sd0;
            acc2    <= 48'sd0;
            acc3    <= 48'sd0;
            for (i = 0; i < 48; i = i + 1) in_buf[i] <= 25'sd0;
            for (i = 0; i < 24; i = i + 1) begin
                x_f[i]    <= 25'sd0;
                out_sb[i] <= 25'sd0;
            end
        end else begin
            o_valid <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (i_valid) begin
                        for (i = 0; i < 24; i = i + 1)
                            x_f[i] <= i_x_flat[25*i +: 25];
                        s_cnt  <= 5'd0;
                        out_j  <= 3'd0;
                        busy_r <= 1'b1;
                        state  <= ST_PUSH;
                    end
                end
                ST_PUSH: begin
                    // in_buf = [x[s]] + in_buf[:-1]  (model push)
                    for (i = 47; i > 0; i = i - 1) in_buf[i] <= in_buf[i-1];
                    in_buf[0] <= x_f[s_cnt];
                    acc0 <= 48'sd0; acc1 <= 48'sd0;
                    acc2 <= 48'sd0; acc3 <= 48'sd0;
                    a_r  <= 25'sd0;
                    b0_r <= 18'sd0; b1_r <= 18'sd0;
                    b2_r <= 18'sd0; b3_r <= 18'sd0;
                    n_cnt <= 6'd0;
                    if (s_cnt[1:0] == 2'b00) begin      // s mod 4 == 0: decimate
                        s_cnt <= s_cnt + 5'd1;
                        state <= ST_MAC;
                    end else if (s_cnt == 5'd23) begin
                        state <= ST_FIN;
                    end else begin
                        s_cnt <= s_cnt + 5'd1;
                    end
                end
                ST_MAC: begin
                    // load tap n_cnt operands; accumulate previous tap product
                    a_r  <= in_buf[n_cnt];
                    b0_r <= cmfb_h(2'd0, n_cnt);
                    b1_r <= cmfb_h(2'd1, n_cnt);
                    b2_r <= cmfb_h(2'd2, n_cnt);
                    b3_r <= cmfb_h(2'd3, n_cnt);
                    acc0 <= acc0 + a_r * b0_r;
                    acc1 <= acc1 + a_r * b1_r;
                    acc2 <= acc2 + a_r * b2_r;
                    acc3 <= acc3 + a_r * b3_r;
                    if (n_cnt == 6'd47) state <= ST_DRAIN;
                    else n_cnt <= n_cnt + 6'd1;
                end
                ST_DRAIN: begin
                    // final tap product (operands registered, MAC pipeline drain)
                    acc0 <= acc0 + a_r * b0_r;
                    acc1 <= acc1 + a_r * b1_r;
                    acc2 <= acc2 + a_r * b2_r;
                    acc3 <= acc3 + a_r * b3_r;
                    state <= ST_WB;
                end
                ST_WB: begin
                    // full-precision sum -> single GAP-1 RH_A + sat25 per band
                    out_sb[6*0 + out_j] <= rh_a_sat25({{4{acc0[47]}}, acc0});
                    out_sb[6*1 + out_j] <= rh_a_sat25({{4{acc1[47]}}, acc1});
                    out_sb[6*2 + out_j] <= rh_a_sat25({{4{acc2[47]}}, acc2});
                    out_sb[6*3 + out_j] <= rh_a_sat25({{4{acc3[47]}}, acc3});
                    out_j <= out_j + 3'd1;
                    state <= ST_PUSH;
                end
                ST_FIN: begin
                    o_valid <= 1'b1;
                    busy_r  <= 1'b0;
                    state   <= ST_IDLE;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
