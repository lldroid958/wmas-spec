// =============================================================================
// hb96k_interp2.sv — WMAS Area 4: synchronous 48 kHz -> 96 kHz half-band
// interpolator (1:2, 2x gain realized in the output shift, not doubled coeffs).
// Bit-exact target: reference/wmas_ref/halfband_96k.py::HalfBandInterp2.push()
//   q = quantize_coeffs(design_halfband_47(beta=9.2), frac_bits=19)  (Q1.19)
//
// Even branch: g[k] = q[2k] is a symmetric 24-tap filter (g[k] = g[23-k]),
//   so the SAME 12 pair coefficients as the decimator apply:
//   acc = sum_{j=0..11} c[j]*(x[m-j] + x[m-(23-j)])
//   z[2m]   = GAP-1 round-half-away-from-zero(acc / 2^18), saturate to int24.
// Odd branch: z[2m+1] = x[m-11] exactly (center q[23] = 2^18, zero rounding).
//
// Widths: |acc| <= 2^23*sum|g| = 2^23*279768 < 2^42; post-shift magnitude can
//   reach 8952576 > 2^23-1, so saturation is reachable and required.
//   48-bit accumulator aligns with DSP48E1 P (44 bits provably suffice).
//
// ASSUMPTION: interface latency is not fixed by the model: in_valid is a
//   1-cycle pulse (back-to-back allowed, max 1 sample/clk, no backpressure);
//   outputs register on the accept edge, so out_valid pulses exactly 1 clk
//   later with out_even = z[2m] and out_odd = z[2m+1] presented IN PARALLEL
//   (one pulse per 48 kHz input, not a serialized 2x-rate stream). Outputs
//   hold until the next pair. Reset clears history/outputs; first sample
//   after reset deassertion is m = 0. Ports carry raw int24 bit patterns.
// NOTE (implementation): same DSP48E1 B-port caveat as hb96k_decim2 (20-bit
//   Q1.19 coeffs vs 18-bit B port); serial 13-cycle MAC is the area alternative.
// =============================================================================
`default_nettype none
module hb96k_interp2 (
    input  wire        clk,
    input  wire        rst_n,          // synchronous, active-low
    input  wire        in_valid,       // 48 kHz sample strobe (1-cycle pulse)
    input  wire [23:0] in_sample,      // int24 two's complement
    output wire        out_valid,      // 1-cycle pulse per accepted input
    output wire [23:0] out_even,       // z[2m]   (filtered branch, int24)
    output wire [23:0] out_odd         // z[2m+1] (exact x[m-11], int24)
);
  localparam integer HB_PAIRS = 12;
  localparam integer HB_FRAC  = 19;    // Q1.19; even-branch shift = HB_FRAC-1
  localparam integer HB_HIST  = 23;    // 24-tap even branch -> 23 history

  // c[j] = q[2j] = g[j] = g[23-j], Q1.19. Identical to hb96k_decim2 pairs.
  // Cross-checked at runtime by tb/test_hb96k_rtl.py against symmetric_pairs().
  function automatic signed [19:0] hb96k_pair_coeff(input integer j);
    case (j)
       0: hb96k_pair_coeff = -20'sd5;
       1: hb96k_pair_coeff = 20'sd55;
       2: hb96k_pair_coeff = -20'sd214;
       3: hb96k_pair_coeff = 20'sd598;
       4: hb96k_pair_coeff = -20'sd1387;
       5: hb96k_pair_coeff = 20'sd2833;
       6: hb96k_pair_coeff = -20'sd5291;
       7: hb96k_pair_coeff = 20'sd9294;
       8: hb96k_pair_coeff = -20'sd15800;
       9: hb96k_pair_coeff = 20'sd27121;
      10: hb96k_pair_coeff = -20'sd51651;
      11: hb96k_pair_coeff = 20'sd165519;
      default: hb96k_pair_coeff = 20'sd0;
    endcase
  endfunction

  // GAP-1: round half away from zero, then saturate to signed 24-bit.
  // Generic for any 48-bit acc and shift >= 1 (49-bit signed y, no truncation).
  function automatic signed [23:0] hb96k_round_sat24(
      input signed [47:0] acc, input integer shift);
    reg               neg;
    reg [47:0]        abs_acc;
    reg [47:0]        mag;
    reg signed [48:0] y;
    begin
      neg     = acc[47];
      abs_acc = neg ? (~acc + 48'd1) : acc;
      mag     = (abs_acc + (48'd1 << (shift - 1))) >> shift;
      y       = neg ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
      if (y > 49'sd8388607)       hb96k_round_sat24 = 24'sh7FFFFF;  // +2^23-1
      else if (y < -49'sd8388608) hb96k_round_sat24 = 24'sh800000;  // -2^23
      else                        hb96k_round_sat24 = y[23:0];
    end
  endfunction

  reg signed [23:0] hist [0:HB_HIST-1];  // hist[i] = x[m-1-i] (pre-edge state)
  reg signed [23:0] out_even_r;
  reg signed [23:0] out_odd_r;
  reg               out_valid_r;

  integer i, j;
  reg signed [23:0] xa, xb;
  reg signed [24:0] pre;
  reg signed [19:0] cj;
  reg signed [47:0] cw, pw, acc_v;

  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < HB_HIST; i = i + 1) hist[i] <= 24'sd0;
      out_even_r  <= 24'sd0;
      out_odd_r   <= 24'sd0;
      out_valid_r <= 1'b0;
    end else begin
      out_valid_r <= 1'b0;               // default: out_valid is a 1-cycle pulse
      if (in_valid) begin
        acc_v = 48'sd0;
        for (j = 0; j < HB_PAIRS; j = j + 1) begin
          xa  = (j == 0) ? $signed(in_sample) : hist[j-1];      // x[m-j]
          xb  = hist[HB_HIST-1-j];                              // x[m-(23-j)]
          pre = $signed({xa[23], xa}) + $signed({xb[23], xb});  // 25-bit, exact
          cj  = hb96k_pair_coeff(j);
          cw  = {{28{cj[19]}}, cj};                             // 48-bit sext
          pw  = {{23{pre[24]}}, pre};                           // 48-bit sext
          acc_v = acc_v + cw * pw;                              // exact in 48b
        end
        out_even_r <= hb96k_round_sat24(acc_v, HB_FRAC-1);      // 2x gain shift
        out_odd_r  <= hist[10];                                 // exact x[m-11]
        out_valid_r <= 1'b1;
        for (i = HB_HIST-1; i > 0; i = i - 1) hist[i] <= hist[i-1];
        hist[0] <= $signed(in_sample);
      end
    end
  end

  assign out_valid = out_valid_r;
  assign out_even  = out_even_r;
  assign out_odd   = out_odd_r;
endmodule
`default_nettype wire
