// =============================================================================
// hb96k_decim2.sv — WMAS Area 4: synchronous 96 kHz -> 48 kHz half-band decimator.
// Bit-exact target: reference/wmas_ref/halfband_96k.py::HalfBandDecim2.push()
//   q = quantize_coeffs(design_halfband_47(beta=9.2), frac_bits=19)  (Q1.19)
//
// Structure (25 nonzero taps -> 12 symmetric pair MACs + 1 center shift-add):
//   acc = sum_{j=0..11} c[j]*(x[n-2j] + x[n-(46-2j)]) + (x[n-23] <<< 18)
//   y   = GAP-1 round-half-away-from-zero(acc / 2^19), saturate to int24.
//   Emits on EVEN input indices (n % 2 == 0): one-way group delay 23 @ 96 kHz,
//   round-trip with hb96k_interp2 = 46 samples @ 96 kHz.
//
// Widths (proven bound, halfband_96k.py header): pre-adder 25-bit signed
//   (|a+b| <= 2^24), coeff 20-bit signed Q1.19, |acc| <= 2^23*sum|q| =
//   2^23*821680 < 2^43 -> 44 bits suffice (25+FRAC); 48-bit accumulator used
//   to align with DSP48E1 P. sum(q) = 2^19 exactly -> DC gain exactly 1.0.
//
// ASSUMPTION: interface latency is not fixed by the model: in_valid is a
//   1-cycle pulse (back-to-back allowed, max 1 sample/clk, no backpressure);
//   the MAC is registered on the accept edge, so out_valid pulses exactly
//   1 clk after the accept edge of an even-index sample and out_sample holds
//   until the next output. Reset clears history/phase/outputs; the first
//   sample after reset deassertion is index n = 0 (even phase). Ports carry
//   raw two's-complement int24 bit patterns.
// NOTE (implementation): Q1.19 coeffs are 20-bit > DSP48E1 18-bit B port; each
//   pair MAC needs a B-port split (2 DSP48E1) or fabric mults. At 100 clk per
//   96k sample, a serial 13-cycle MAC engine (1 DSP/core) is the area-optimal
//   ECO alternative; this parallel form is chosen for bit-exact simplicity.
// =============================================================================
`default_nettype none
module hb96k_decim2 (
    input  wire        clk,
    input  wire        rst_n,          // synchronous, active-low
    input  wire        in_valid,       // 96 kHz sample strobe (1-cycle pulse)
    input  wire [23:0] in_sample,      // int24 two's complement
    output wire        out_valid,      // 1-cycle pulse, even input indices only
    output wire [23:0] out_sample      // int24 two's complement, 48 kHz stream
);
  localparam integer HB_PAIRS = 12;
  localparam integer HB_FRAC  = 19;    // Q1.19
  localparam integer HB_HIST  = 46;    // N_TAPS-1

  // 12 unique symmetric pair coefficients c[j] = q[2j] = q[46-2j], Q1.19.
  // Cross-checked at runtime by tb/test_hb96k_rtl.py against symmetric_pairs().
  // Icarus 12 safe: function/case, sized signed literals, no unpacked localparam.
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
  // Generic for any 48-bit acc and shift >= 1: 49-bit signed y never overflows
  // (mag < 2^47 for shift >= 1), so no intermediate truncation is possible.
  function automatic signed [23:0] hb96k_round_sat24(
      input signed [47:0] acc, input integer shift);
    reg               neg;
    reg [47:0]        abs_acc;
    reg [47:0]        mag;
    reg signed [48:0] y;
    begin
      neg     = acc[47];
      abs_acc = neg ? (~acc + 48'd1) : acc;              // |acc|, unsigned bits
      mag     = (abs_acc + (48'd1 << (shift - 1))) >> shift;
      y       = neg ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
      if (y > 49'sd8388607)       hb96k_round_sat24 = 24'sh7FFFFF;  // +2^23-1
      else if (y < -49'sd8388608) hb96k_round_sat24 = 24'sh800000;  // -2^23
      else                        hb96k_round_sat24 = y[23:0];
    end
  endfunction

  reg signed [23:0] hist [0:HB_HIST-1];  // hist[i] = x[n-1-i] (pre-edge state)
  reg               phase_r;             // n % 2 (0 = even -> emit)
  reg signed [23:0] out_sample_r;
  reg               out_valid_r;

  integer i, j;
  reg signed [23:0] xa, xb;
  reg signed [24:0] pre;
  reg signed [19:0] cj;
  reg signed [47:0] cw, pw, x48, acc_v;

  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < HB_HIST; i = i + 1) hist[i] <= 24'sd0;
      phase_r      <= 1'b0;
      out_sample_r <= 24'sd0;
      out_valid_r  <= 1'b0;
    end else begin
      out_valid_r <= 1'b0;               // default: out_valid is a 1-cycle pulse
      if (in_valid) begin
        // Pre-adder symmetry MAC; reads see pre-edge hist (NBA semantics).
        acc_v = 48'sd0;
        for (j = 0; j < HB_PAIRS; j = j + 1) begin
          xa  = (j == 0) ? $signed(in_sample) : hist[2*j-1];    // x[n-2j]
          xb  = hist[HB_HIST-1-2*j];                            // x[n-(46-2j)]
          pre = $signed({xa[23], xa}) + $signed({xb[23], xb});  // 25-bit, exact
          cj  = hb96k_pair_coeff(j);
          cw  = {{28{cj[19]}}, cj};                             // 48-bit sext
          pw  = {{23{pre[24]}}, pre};                           // 48-bit sext
          acc_v = acc_v + cw * pw;                              // exact in 48b
        end
        x48   = hist[22];                                       // x[n-23], sext
        acc_v = acc_v + (x48 <<< 18);                           // center 0.5 tap
        if (!phase_r) begin
          out_sample_r <= hb96k_round_sat24(acc_v, HB_FRAC);
          out_valid_r  <= 1'b1;
        end
        for (i = HB_HIST-1; i > 0; i = i - 1) hist[i] <= hist[i-1];
        hist[0] <= $signed(in_sample);
        phase_r <= ~phase_r;
      end
    end
  end

  assign out_valid  = out_valid_r;
  assign out_sample = out_sample_r;
endmodule
`default_nettype wire
