// =============================================================================
// cdc_level.sv — WMAS Area 7 single-bit status level synchronizer (Task 35).
//
// Purpose: bring ONE quasi-static asynchronous status bit (level_async) into
//   the dst_clk domain as level_sync through a STAGES-deep ASYNC_REG chain.
//   Level-only: no handshake, no payload, no src clock port. The source must
//   hold level_async stable long enough (>= one dst_clk period plus margin)
//   for the destination to sample it; a slowly changing status flag is the
//   intended use.
//
// Structure: the entire destination chain sync_r is marked ASYNC_REG and
//   only its last stage drives level_sync. Intermediate stages have no
//   fanout, so placement tools can pack the chain into adjacent flops and
//   no logic observes a potentially metastable intermediate stage.
//
// Reset: dst_rst_n is synchronous, active-low, and must already be
//   synchronized to dst_clk by the integrator; it clears the whole chain
//   to 0. While in reset, level_sync reads 0 regardless of level_async.
//   After release the chain refills: level_sync reflects a stable
//   level_async on the STAGES-th sampling edge in RTL simulation.
//   Hardware capture near a clock edge has uncertain latency.
//
// Scope exclusions (why this module is deliberately narrow):
//   * Pulses: a pulse narrower than one dst_clk period can fall entirely
//     between destination edges and be lost. Single-cycle events MUST use
//     the toggle handshake bridge (rtl/cdc_event.sv) or a pulse stretcher,
//     not this level synchronizer.
//   * Multi-bit buses: replicating this cell per bit lets each bit resolve
//     metastability independently, so the destination can observe a word
//     that never existed at the source. Coherent buses MUST use a
//     Gray-coded async FIFO (rtl/cdc_fifo.sv) or a handshake with data held
//     stable (BACKLOG Area 7 item 3).
//   * Reset distribution: dst_rst_n must already be a clean synchronous
//     reset. Async-assert / sync-deassert reset bridges for POR/button/PLL
//     locked sources are provided by rtl/reset_bridge.sv; a plain level
//     synchronizer is not a reset bridge (reset-to-0 output and purely
//     clock-synchronous assertion are wrong for reset fanout).
//
// # ASSUMPTION: STAGES default 2 (>= 2 required) is a design choice, not a
//   params/ value; 2 is the minimum metastability-hardened chain depth.
// # ASSUMPTION: level_async is quasi-static (stable for >= one dst_clk
//   period around each sampling edge); no repo parameter defines a minimum
//   source hold time.
//
// Synthesizable, portable SystemVerilog; the ASYNC_REG attribute is a
// placement hint honored by Xilinx tools and ignored elsewhere — no vendor
// primitives or libraries are instantiated.
// =============================================================================
`default_nettype none
module cdc_level #(
    parameter integer STAGES = 2   // # ASSUMPTION: >= 2; default 2 (not a params value)
) (
    input  wire dst_clk,
    input  wire dst_rst_n,   // synchronous, active-low, dst_clk domain
    input  wire level_async, // one stable asynchronous status bit
    output wire level_sync   // synchronized level, dst_clk domain
);

    // synthesis translate_off
    initial begin
        if (STAGES < 2)
            $fatal(1, "cdc_level: STAGES must be >= 2 (got %0d)", STAGES);
    end
    // synthesis translate_on

    // Entire destination chain is ASYNC_REG; only the last stage fans out.
    (* ASYNC_REG = "TRUE" *) reg [STAGES-1:0] sync_r;

    assign level_sync = sync_r[STAGES-1];

    always @(posedge dst_clk) begin
        if (!dst_rst_n)
            sync_r <= {STAGES{1'b0}};
        else
            sync_r <= {sync_r[STAGES-2:0], level_async};
    end

endmodule
`default_nettype wire
