// =============================================================================
// cdc_event.sv — WMAS Area 7 single-event CDC request/acknowledge toggle bridge.
//
// Purpose: transfer one event per accepted valid/ready handshake from a
//   stallable src_clk source to a dst_clk destination, emitting exactly one
//   1-cycle dst_pulse per accepted event. Event-only (no data payload).
//
// Protocol (two-phase toggle handshake):
//   * src accepts when src_valid && src_ready; req_tog_r toggles once.
//   * req_tog_r crosses to dst through a SYNC_STAGES ASYNC_REG chain; a
//     registered edge detector emits one dst_pulse; ack_tog_r then tracks
//     the synchronized request level back to src through a second
//     SYNC_STAGES ASYNC_REG chain.
//   * src_ready = (req_tog_r == synchronized ack): high when idle, low for
//     the whole round trip after an accept, so at most one event is in
//     flight and no event is duplicated or lost while the source stalls.
//
// Resets: local synchronous active-low per domain (src_rst_n / dst_rst_n),
//   all state to 0. No reset bridge is instantiated or assumed here; each
//   rst_n must already be synchronized to its own clock by the integrator
//   (Area 7 RDC item is a separate async-to-sync reset-bridge task).
//
// Coordinated flush / restart (both clocks MUST be running):
//   1. Stop accepting: hold src_valid = 0.
//   2. Assert BOTH src_rst_n = 0 and dst_rst_n = 0 while both clocks keep
//      toggling (synchronous resets need clock edges to take effect), and
//      hold them low for at least SYNC_STAGES+1 cycles of each domain so
//      both synchronizer chains and the toggle state fully clear.
//   3. Stagger release: release dst_rst_n first, wait >= SYNC_STAGES+1
//      dst_clk cycles, then release src_rst_n. dst comes up idle (req=ack=0)
//      before src can accept.
//   4. Keep src_valid = 0 until BOTH domains are out of reset. Accepting an
//      event while dst is still in reset latches a req toggle that dst's
//      reset-cleared chain would later see as a fresh edge -> a phantom
//      dst_pulse after restart. The no-accept-during-flush rule prevents it.
//   In-flight events at flush are discarded (expected flush semantics).
//
// # ASSUMPTION: SYNC_STAGES default 2 (>= 2 required) is a design choice, not a
//   params/ value; 2 is the minimum metastability-hardened chain depth.
// # ASSUMPTION: the flush stagger order (dst first) and the >= SYNC_STAGES+1
//   hold/release counts are integration choices, not repo parameters.
// # ASSUMPTION: src_valid follows standard valid/ready semantics — the source
//   holds it asserted until the accept edge; the bridge samples only on
//   src_valid && src_ready.
//
// Why an unstallable frame_tick needs additional buffering:
//   This bridge can only accept while idle (src_ready = 1). A fixed-rate,
//   single-cycle frame_tick cannot be stalled, so any tick arriving during
//   the round-trip busy window is dropped. The maximum sustainable event
//   rate is ~1 per (2*(SYNC_STAGES+1)) cycles of the slower domain. A
//   non-stallable strobe therefore needs an upstream elastic buffer — a
//   Gray-coded async FIFO (xpm_fifo_async) or an event counter/accumulator
//   CDC — to absorb ticks while the handshake is busy (BACKLOG Area 7 item 3).
//
// Usage: instantiate once per event stream; drive src_valid from the
//   stallable source, consume dst_pulse in dst_clk. Override SYNC_STAGES
//   (>= 2) for deeper chains. Synthesizable, portable SystemVerilog; the
//   ASYNC_REG attribute is a placement hint honored by Xilinx tools and
//   ignored elsewhere — no vendor primitives or libraries are instantiated.
// =============================================================================
`default_nettype none
module cdc_event #(
    parameter integer SYNC_STAGES = 2   // # ASSUMPTION: >= 2; default 2 (not a params value)
) (
    input  wire src_clk,
    input  wire src_rst_n,   // synchronous, active-low, src_clk domain
    input  wire src_valid,
    output wire src_ready,
    input  wire dst_clk,
    input  wire dst_rst_n,   // synchronous, active-low, dst_clk domain
    output wire dst_pulse    // exactly one 1-cycle pulse per accepted event
);

    // synthesis translate_off
    initial begin
        if (SYNC_STAGES < 2)
            $fatal(1, "cdc_event: SYNC_STAGES must be >= 2 (got %0d)", SYNC_STAGES);
    end
    // synthesis translate_on

    // ---- src_clk domain: request toggle + acknowledge synchronizer ----------
    reg                 req_tog_r, ack_tog_r;
    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] ack_sync_r;

    assign src_ready = (req_tog_r == ack_sync_r[SYNC_STAGES-1]);

    always @(posedge src_clk) begin
        if (!src_rst_n) begin
            req_tog_r  <= 1'b0;
            ack_sync_r <= {SYNC_STAGES{1'b0}};
        end else begin
            ack_sync_r <= {ack_sync_r[SYNC_STAGES-2:0], ack_tog_r};
            if (src_valid && src_ready)
                req_tog_r <= ~req_tog_r;
        end
    end

    // ---- dst_clk domain: request synchronizer + pulse + acknowledge ---------
    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] req_sync_r;

    reg                 dst_pulse_r;

    assign dst_pulse = dst_pulse_r;

    always @(posedge dst_clk) begin
        if (!dst_rst_n) begin
            req_sync_r  <= {SYNC_STAGES{1'b0}};
            ack_tog_r   <= 1'b0;
            dst_pulse_r <= 1'b0;
        end else begin
            req_sync_r  <= {req_sync_r[SYNC_STAGES-2:0], req_tog_r};
            ack_tog_r   <= req_sync_r[SYNC_STAGES-1];
            dst_pulse_r <= req_sync_r[SYNC_STAGES-1] ^ ack_tog_r;
        end
    end

endmodule
`default_nettype wire
