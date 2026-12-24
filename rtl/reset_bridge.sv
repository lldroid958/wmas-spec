// =============================================================================
// rtl/reset_bridge.sv -- per-clock async-assert / sync-release reset bridge
// (Area 7 RDC prep, Qwen Task 31 prototype).  One instance per destination
// clock domain; drives the synchronous active-low rst_n used by all rtl/
// leaf modules.
//
// Behavior:
//   * Assertion is ASYNCHRONOUS: whenever por_n is low OR pll_locked is low,
//     both pipeline stages clear immediately, including with clk stopped.
//   * Release is SYNCHRONOUS: ones shift in only on rising clk edges while
//     both sources are healthy.  rst_n rises just after the SECOND healthy
//     rising edge; a synchronous consumer (if (!rst_n) ...) first runs on
//     the THIRD healthy edge because it samples the pre-edge rst_n.
//   * Synchronous consumers need a running clock edge to observe reset
//     release; with clk stopped, rst_n stays asserted (safe) but consumers
//     hold their previous state until the clock restarts.
//
// # ASSUMPTION: fixed two-stage release pipeline and active-high pll_locked.
//   The integrator supplies clean, deglitched reset sources meeting device
//   minimum pulse widths; no input filtering is done here.
// # ASSUMPTION: por_n and pll_locked are level signals asynchronous to clk;
//   only their release is synchronized by this bridge.
//
// Integration concerns flagged for human review (NOT signed off here):
//   * The combined async clear (arst) may use a LUT on FPGA; a glitch on
//     por_n/pll_locked can spuriously assert reset.  Source conditioning and
//     any ASYNC_REG placement / false-path or max-delay constraints on the
//     arst->CLR path are top-level integration work (Area 7 gate).
//   * No metastability, timing, or CDC/RDC signoff is claimed by this
//     prototype; run Vivado report_cdc / report_clock_interaction at top
//     level before bitstream.
// =============================================================================
`default_nettype none
module reset_bridge (
    input  wire clk,
    input  wire por_n,       // async POR, active-low, clean source assumed
    input  wire pll_locked,  // PLL lock, active-high, clean source assumed
    output wire rst_n        // async-assert / sync-release domain reset
);
  // Combined async clear: high whenever either source is unhealthy.
  wire arst = (~por_n) | (~pll_locked);

  // Two-stage release pipeline, no logic between stages, no initial-state
  // dependency (async clear defines the reset state, no initial blocks).
  (* ASYNC_REG = "TRUE" *) reg [1:0] release_q;

  always @(posedge clk or posedge arst) begin
    if (arst)
      release_q <= 2'b00;
    else
      release_q <= {release_q[0], 1'b1};
  end

  assign rst_n = release_q[1];
endmodule
`default_nettype wire
