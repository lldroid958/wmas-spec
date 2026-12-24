// =============================================================================
// tb/tb_reset_bridge.sv -- cocotb flat-port wrapper for reset_bridge
// (Area 7, Qwen Task 31).  Verification wrapper: wiring plus one synchronous
// consumer counter per clock to demonstrate reset observation behavior.
// Two independent clocks (clk_a, clk_b) share por_n / pll_locked; each has
// its own reset_bridge instance (one instance per destination clock).
// # ASSUMPTION: 16-bit test counters use the same synchronous active-low reset style as rtl/ leaves:
// first increment lands on the THIRD healthy edge after release.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_reset_bridge (
    input  wire        clk_a,
    input  wire        clk_b,
    input  wire        por_n,
    input  wire        pll_locked,
    output wire        rst_n_a,
    output wire        rst_n_b,
    // ASSUMPTION: 16-bit free-running consumer counters, wide enough that
    // no test window wraps; width is a TB choice, not a repo parameter.
    output wire [15:0] cnt_a,
    output wire [15:0] cnt_b
);
  reset_bridge u_bridge_a (
      .clk        (clk_a),
      .por_n      (por_n),
      .pll_locked (pll_locked),
      .rst_n      (rst_n_a)
  );

  reset_bridge u_bridge_b (
      .clk        (clk_b),
      .por_n      (por_n),
      .pll_locked (pll_locked),
      .rst_n      (rst_n_b)
  );

  reg [15:0] cnt_a_q;
  reg [15:0] cnt_b_q;

  always @(posedge clk_a) begin
    if (!rst_n_a)
      cnt_a_q <= 16'd0;
    else
      cnt_a_q <= cnt_a_q + 16'd1;
  end

  always @(posedge clk_b) begin
    if (!rst_n_b)
      cnt_b_q <= 16'd0;
    else
      cnt_b_q <= cnt_b_q + 16'd1;
  end

  assign cnt_a = cnt_a_q;
  assign cnt_b = cnt_b_q;
endmodule
`default_nettype wire
