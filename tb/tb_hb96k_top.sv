// =============================================================================
// tb_hb96k_top.sv — cocotb flat-port wrapper for hb96k_decim2 / hb96k_interp2
// (WMAS Area 4). Verification wrapper: no glue logic beyond wiring.
// u_loop is a third interpolator instance wired directly to the decimator
// outputs (dec_out_valid -> in_valid, dec_out_sample -> in_sample) so T2
// measures a true RTL->RTL round-trip. ASSUMPTION: this adds 1 clk of pipeline
// on top of the decimator's 1 clk; the sample-domain round-trip group delay
// remains exactly 46 samples @ 96 kHz as fixed by halfband_96k.py.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_hb96k_top (
    input  wire        clk,
    input  wire        rst_n,
    // hb96k_decim2 (96 kHz in, 48 kHz out)
    input  wire        dec_in_valid,
    input  wire [23:0] dec_in_sample,
    output wire        dec_out_valid,
    output wire [23:0] dec_out_sample,
    // hb96k_interp2 standalone (48 kHz in, parallel 96 kHz pair out)
    input  wire        itp_in_valid,
    input  wire [23:0] itp_in_sample,
    output wire        itp_out_valid,
    output wire [23:0] itp_out_even,
    output wire [23:0] itp_out_odd,
    // loopback: decim -> interp (wiring only)
    output wire        lb_out_valid,
    output wire [23:0] lb_out_even,
    output wire [23:0] lb_out_odd
);
  hb96k_decim2 u_dec (
      .clk        (clk),
      .rst_n      (rst_n),
      .in_valid   (dec_in_valid),
      .in_sample  (dec_in_sample),
      .out_valid  (dec_out_valid),
      .out_sample (dec_out_sample)
  );

  hb96k_interp2 u_itp (
      .clk       (clk),
      .rst_n     (rst_n),
      .in_valid  (itp_in_valid),
      .in_sample (itp_in_sample),
      .out_valid (itp_out_valid),
      .out_even  (itp_out_even),
      .out_odd   (itp_out_odd)
  );

  hb96k_interp2 u_loop (
      .clk       (clk),
      .rst_n     (rst_n),
      .in_valid  (dec_out_valid),
      .in_sample (dec_out_sample),
      .out_valid (lb_out_valid),
      .out_even  (lb_out_even),
      .out_odd   (lb_out_odd)
  );
endmodule
`default_nettype wire
