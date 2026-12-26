// =============================================================================
// phy_qam_demap_llr.sv -- WMAS M2 channel-weighted max-log soft-LLR demapper
// Spec context: spec/sections/b-phy.adoc Sec 8 (soft-input erasure-aware
//               Viterbi, LLR scaled by |H_k|^2) and Sec 9 (UL QPSK R=3/4).
//
// Algorithm (division-free matched-filter max-log LLR):
//   Given received symbol y = rx_i + j*rx_q and channel estimate H = h_i + j*h_q
//   (both signed Q2.14, 1.0 = 16384):
//     g   = |H|^2   = h_i^2 + h_q^2              (Q4.28, rounded to Q4.14)
//     yt  = H^* * y = (h_i*rx_i + h_q*rx_q) + j*(h_i*rx_q - h_q*rx_i) (Q4.28)
//   For 1D odd integer level k in {-7,-5,-3,-1,+1,+3,+5,+7} with unit spacing d:
//     |y - H*k*d|^2 = |y|^2 + d * (g*d*k^2 - 2*yt*k)
//     metric(k)     = (g_q14 * d) * k^2 - 2 * yt * k
//     raw_llr(b)    = ((min_{b=1} metric - min_{b=0} metric) * d)
//   Positive LLR favors bit 0; negative LLR favors bit 1; 0 denotes erasure.
//   Magnitude scales naturally with |H|^2 (g=0 yields exact LLR=0 erasure).
//
// ASSUMPTION: spec/sections/b-phy.adoc does not freeze LLR bit width, fixed-
//   point scale, rounding, or Gray table. Defaults match phy_qam_mod.sv:
//   * LLR_W = 8 signed symmetric [-(2^(LLR_W-1)-1), +(2^(LLR_W-1)-1)],
//     i.e. [-127, +127]; setting LLR_W=3 yields symmetric 3-bit [-3, +3] LLRs
//     aligned with b-phy.adoc Sec 8 Viterbi input.
//   * LLR_SHIFT = 23 (applied after the 2^-14 d_q alignment): at |H|=1.0 and
//     gain_shift=0, ideal QPSK -> +/-64, 16-QAM -> +/-13,+/-51, 64-QAM ->
//     +/-3..+/-49. gain_shift (0..7) applies left-shift scaling for 1/sigma^2.
//   * Symmetric round-half-away-from-zero before symmetric saturation so
//     LLR(-y) == -LLR(+y) for every input.
//   * llr_vec packs bit k at [k*LLR_W +: LLR_W], matching phy_qam_mod.sym_bits.
//     Unused upper bit lanes are forced to 0; mod_sel=2'd3 yields out_valid=0.
//
// Latency: 2 clock cycles (Stage 1: MF + |H|^2; Stage 2: max-log + scale/sat).
// Synchronous active-low rst_n. Icarus Verilog 12.0 (-g2012 -Wall) compatible.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module phy_qam_demap_llr #(
    parameter integer LLR_W     = 8,
    parameter integer LLR_SHIFT = 23
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   in_valid,
    input  wire [1:0]             mod_sel,     // 0: QPSK, 1: 16-QAM, 2: 64-QAM, 3: reserved
    input  wire [2:0]             gain_shift,  // 0..7 extra left-shift (1/sigma^2 scaling)
    input  wire signed [15:0]     rx_i,        // Q2.14
    input  wire signed [15:0]     rx_q,        // Q2.14
    input  wire signed [15:0]     h_i,         // Q2.14
    input  wire signed [15:0]     h_q,         // Q2.14
    output reg                    out_valid,
    output reg  [1:0]             mod_sel_out,
    output reg  [5:0]             hard_bits,   // 1 if LLR < 0 else 0
    output reg  [6*LLR_W-1:0]     llr_vec      // bit k at [k*LLR_W +: LLR_W]
);
  localparam [1:0] MOD_QPSK  = 2'd0;
  localparam [1:0] MOD_16QAM = 2'd1;
  localparam [1:0] MOD_64QAM = 2'd2;

  localparam [14:0] QPSK_D  = 15'd11585;
  localparam [14:0] QAM16_D = 15'd5181;
  localparam [14:0] QAM64_D = 15'd2528;

  localparam [55:0] MAX_LLR_56 = (56'd1 << (LLR_W - 1)) - 56'd1;
  localparam integer BASE_RSHIFT = LLR_SHIFT + 14;

  // ---- Stage 1: matched filter yt = H^* * y and channel power g = |H|^2 ----
  wire signed [32:0] hi_s  = {{17{h_i[15]}},  h_i};
  wire signed [32:0] hq_s  = {{17{h_q[15]}},  h_q};
  wire signed [32:0] rxi_s = {{17{rx_i[15]}}, rx_i};
  wire signed [32:0] rxq_s = {{17{rx_q[15]}}, rx_q};

  wire signed [31:0] hi_sq_s = {{16{h_i[15]}}, h_i} * {{16{h_i[15]}}, h_i};
  wire signed [31:0] hq_sq_s = {{16{h_q[15]}}, h_q} * {{16{h_q[15]}}, h_q};
  wire [31:0]        g_full  = hi_sq_s + hq_sq_s;
  wire [31:0]        g_rnd   = g_full + 32'd8192;
  wire [17:0]        g_q14_w = g_rnd[31:14];

  wire signed [32:0] yt_i_w = (hi_s * rxi_s) + (hq_s * rxq_s);
  wire signed [32:0] yt_q_w = (hi_s * rxq_s) - (hq_s * rxi_s);

  reg                s1_valid;
  reg [1:0]          s1_mod;
  reg [2:0]          s1_gshift;
  reg [17:0]         s1_g_q14;
  reg signed [32:0]  s1_yt_i;
  reg signed [32:0]  s1_yt_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      s1_valid  <= 1'b0;
      s1_mod    <= 2'd0;
      s1_gshift <= 3'd0;
      s1_g_q14  <= 18'd0;
      s1_yt_i   <= 33'sd0;
      s1_yt_q   <= 33'sd0;
    end else begin
      if (in_valid && (mod_sel != 2'd3)) begin
        s1_valid  <= 1'b1;
        s1_mod    <= mod_sel;
        s1_gshift <= gain_shift;
        s1_g_q14  <= g_q14_w;
        s1_yt_i   <= yt_i_w;
        s1_yt_q   <= yt_q_w;
      end else begin
        s1_valid  <= 1'b0;
        s1_mod    <= 2'd0;
        s1_gshift <= 3'd0;
        s1_g_q14  <= 18'd0;
        s1_yt_i   <= 33'sd0;
        s1_yt_q   <= 33'sd0;
      end
    end
  end

  // ---- Stage 2 helpers (pure combinational functions, no array deps) -------
  function automatic signed [39:0] smin2(
      input signed [39:0] a,
      input signed [39:0] b
  );
    begin
      smin2 = (a < b) ? a : b;
    end
  endfunction

  function automatic signed [39:0] smin4(
      input signed [39:0] a,
      input signed [39:0] b,
      input signed [39:0] c,
      input signed [39:0] d
  );
    begin
      smin4 = smin2(smin2(a, b), smin2(c, d));
    end
  endfunction

  function automatic signed [LLR_W-1:0] scale_sat_llr(
      input signed [40:0] diff_in,
      input [14:0]        d_unit,
      input [2:0]         gshift
  );
    reg signed [55:0] diff_ext;
    reg signed [55:0] d_ext;
    reg signed [55:0] prod;
    reg               neg;
    reg [55:0]        abs_p;
    reg [5:0]         rshift;
    reg [55:0]        half;
    reg [55:0]        rnd_p;
    reg [55:0]        clp_p;
    reg [LLR_W-1:0]   mag_out;
    begin
      diff_ext = {{15{diff_in[40]}}, diff_in};
      d_ext    = {41'd0, d_unit};
      prod     = diff_ext * d_ext;
      neg      = prod[55];
      abs_p    = neg ? (~prod + 56'd1) : prod;
      if (BASE_RSHIFT > gshift)
        rshift = BASE_RSHIFT - gshift;
      else
        rshift = 6'd0;
      half     = (rshift > 6'd0) ? (56'd1 << (rshift - 6'd1)) : 56'd0;
      rnd_p    = (abs_p + half) >> rshift;
      clp_p    = (rnd_p > MAX_LLR_56) ? MAX_LLR_56 : rnd_p;
      mag_out  = clp_p[LLR_W-1:0];
      scale_sat_llr = neg ? (~mag_out + {{(LLR_W-1){1'b0}}, 1'b1}) : mag_out;
    end
  endfunction

  // ---- Stage 2: 1D exact max-log metrics matching phy_qam_mod Gray tables --
  // 16-QAM: 10->-3, 11->-1, 01->+1, 00->+3
  // 64-QAM: 100->-7, 101->-5, 111->-3, 110->-1, 010->+1, 011->+3, 001->+5, 000->+7
  reg [14:0]        d_q;
  reg [32:0]        gd_u;
  reg signed [39:0] gd_s;
  reg signed [39:0] yt_i_s, yt_q_s;
  reg signed [39:0] mi_m7, mi_m5, mi_m3, mi_m1, mi_p1, mi_p3, mi_p5, mi_p7;
  reg signed [39:0] mq_m7, mq_m5, mq_m3, mq_m1, mq_p1, mq_p3, mq_p5, mq_p7;
  reg signed [40:0] di0, di1, di2, dq0, dq1, dq2;
  reg signed [LLR_W-1:0] l0, l1, l2, l3, l4, l5;

  always @* begin
    case (s1_mod)
      MOD_QPSK:  d_q = QPSK_D;
      MOD_16QAM: d_q = QAM16_D;
      default:   d_q = QAM64_D;
    endcase

    gd_u   = {15'd0, s1_g_q14} * {18'd0, d_q};
    gd_s   = {7'd0, gd_u};
    yt_i_s = {{7{s1_yt_i[32]}}, s1_yt_i};
    yt_q_s = {{7{s1_yt_q[32]}}, s1_yt_q};

    // Axis I metrics: gd * k^2 - 2 * yt_i * k
    mi_m7 = (gd_s * 40'sd49) + (yt_i_s * 40'sd14);
    mi_m5 = (gd_s * 40'sd25) + (yt_i_s * 40'sd10);
    mi_m3 = (gd_s * 40'sd9)  + (yt_i_s * 40'sd6);
    mi_m1 =  gd_s            + (yt_i_s * 40'sd2);
    mi_p1 =  gd_s            - (yt_i_s * 40'sd2);
    mi_p3 = (gd_s * 40'sd9)  - (yt_i_s * 40'sd6);
    mi_p5 = (gd_s * 40'sd25) - (yt_i_s * 40'sd10);
    mi_p7 = (gd_s * 40'sd49) - (yt_i_s * 40'sd14);

    // Axis Q metrics: gd * k^2 - 2 * yt_q * k
    mq_m7 = (gd_s * 40'sd49) + (yt_q_s * 40'sd14);
    mq_m5 = (gd_s * 40'sd25) + (yt_q_s * 40'sd10);
    mq_m3 = (gd_s * 40'sd9)  + (yt_q_s * 40'sd6);
    mq_m1 =  gd_s            + (yt_q_s * 40'sd2);
    mq_p1 =  gd_s            - (yt_q_s * 40'sd2);
    mq_p3 = (gd_s * 40'sd9)  - (yt_q_s * 40'sd6);
    mq_p5 = (gd_s * 40'sd25) - (yt_q_s * 40'sd10);
    mq_p7 = (gd_s * 40'sd49) - (yt_q_s * 40'sd14);

    di2 = 41'sd0; di1 = 41'sd0; di0 = 41'sd0;
    dq2 = 41'sd0; dq1 = 41'sd0; dq0 = 41'sd0;
    l5 = {LLR_W{1'b0}}; l4 = {LLR_W{1'b0}}; l3 = {LLR_W{1'b0}};
    l2 = {LLR_W{1'b0}}; l1 = {LLR_W{1'b0}}; l0 = {LLR_W{1'b0}};

    case (s1_mod)
      MOD_QPSK: begin
        // bit1 = I, bit0 = Q; b=1 -> -1, b=0 -> +1
        di0 = {mi_m1[39], mi_m1} - {mi_p1[39], mi_p1};
        dq0 = {mq_m1[39], mq_m1} - {mq_p1[39], mq_p1};
        l1  = scale_sat_llr(di0, d_q, s1_gshift);
        l0  = scale_sat_llr(dq0, d_q, s1_gshift);
      end
      MOD_16QAM: begin
        // I: (bit3, bit2); Q: (bit1, bit0)
        // msb: b=1 {-3,-1}, b=0 {+1,+3}
        // lsb: b=1 {-1,+1}, b=0 {-3,+3}
        di1 = smin2(mi_m3, mi_m1) - smin2(mi_p1, mi_p3);
        di0 = smin2(mi_m1, mi_p1) - smin2(mi_m3, mi_p3);
        dq1 = smin2(mq_m3, mq_m1) - smin2(mq_p1, mq_p3);
        dq0 = smin2(mq_m1, mq_p1) - smin2(mq_m3, mq_p3);
        l3  = scale_sat_llr(di1, d_q, s1_gshift);
        l2  = scale_sat_llr(di0, d_q, s1_gshift);
        l1  = scale_sat_llr(dq1, d_q, s1_gshift);
        l0  = scale_sat_llr(dq0, d_q, s1_gshift);
      end
      MOD_64QAM: begin
        // I: (bit5, bit4, bit3); Q: (bit2, bit1, bit0)
        // b_top: b=1 {-7,-5,-3,-1}, b=0 {+1,+3,+5,+7}
        // b_mid: b=1 {-3,-1,+1,+3}, b=0 {-7,-5,+5,+7}
        // b_bot: b=1 {-5,-3,+3,+5}, b=0 {-7,-1,+1,+7}
        di2 = smin4(mi_m7, mi_m5, mi_m3, mi_m1) - smin4(mi_p1, mi_p3, mi_p5, mi_p7);
        di1 = smin4(mi_m3, mi_m1, mi_p1, mi_p3) - smin4(mi_m7, mi_m5, mi_p5, mi_p7);
        di0 = smin4(mi_m5, mi_m3, mi_p3, mi_p5) - smin4(mi_m7, mi_m1, mi_p1, mi_p7);
        dq2 = smin4(mq_m7, mq_m5, mq_m3, mq_m1) - smin4(mq_p1, mq_p3, mq_p5, mq_p7);
        dq1 = smin4(mq_m3, mq_m1, mq_p1, mq_p3) - smin4(mq_m7, mq_m5, mq_p5, mq_p7);
        dq0 = smin4(mq_m5, mq_m3, mq_p3, mq_p5) - smin4(mq_m7, mq_m1, mq_p1, mq_p7);
        l5  = scale_sat_llr(di2, d_q, s1_gshift);
        l4  = scale_sat_llr(di1, d_q, s1_gshift);
        l3  = scale_sat_llr(di0, d_q, s1_gshift);
        l2  = scale_sat_llr(dq2, d_q, s1_gshift);
        l1  = scale_sat_llr(dq1, d_q, s1_gshift);
        l0  = scale_sat_llr(dq0, d_q, s1_gshift);
      end
      default: begin
        l5 = {LLR_W{1'b0}}; l4 = {LLR_W{1'b0}}; l3 = {LLR_W{1'b0}};
        l2 = {LLR_W{1'b0}}; l1 = {LLR_W{1'b0}}; l0 = {LLR_W{1'b0}};
      end
    endcase
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      out_valid   <= 1'b0;
      mod_sel_out <= 2'd0;
      hard_bits   <= 6'd0;
      llr_vec     <= {(6*LLR_W){1'b0}};
    end else if (s1_valid) begin
      out_valid   <= 1'b1;
      mod_sel_out <= s1_mod;
      llr_vec     <= {l5, l4, l3, l2, l1, l0};
      hard_bits   <= {l5[LLR_W-1], l4[LLR_W-1], l3[LLR_W-1],
                      l2[LLR_W-1], l1[LLR_W-1], l0[LLR_W-1]};
    end else begin
      out_valid   <= 1'b0;
      mod_sel_out <= 2'd0;
      hard_bits   <= 6'd0;
      llr_vec     <= {(6*LLR_W){1'b0}};
    end
  end

endmodule
`default_nettype wire
