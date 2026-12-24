// =============================================================================
// rtl/cdc_stream.sv — Task 36 (eco/BACKLOG.adoc Area 7): ready/valid audio
// stream adapter around the Task 33 dual-clock FIFO (rtl/cdc_fifo.sv,
// instantiated UNCHANGED).
//
// Usage:
//   cdc_stream #(.DATA_W(24), .DEPTH(16)) u_stream (
//       .w_clk(wclk), .w_rst_n(wrst_n), .w_flush(wflush),
//       .s_valid(svalid), .s_ready(sready), .s_data(sdata),
//       .r_clk(rclk), .r_rst_n(rrst_n), .r_flush(rflush),
//       .m_valid(mvalid), .m_ready(mready), .m_data(mdata));
//
// Handshake mapping (LOCAL transfers only, one per local clock edge):
//   * Write (sink) side, w_clk domain:
//       s_ready = w_rst_n & ~w_flush & ~w_full
//       w_en    = s_valid & s_ready
//     A sink transfer (s_valid && s_ready at a rising w_clk edge) is EXACTLY
//     one FIFO write accept: s_ready already excludes w_full, so the FIFO
//     never sees an ignored write. s_data is forwarded bit-exact; the adapter
//     adds no register, no skid buffer and no latency.
//   * Read (source) side, r_clk domain:
//       m_valid = r_rst_n & ~r_flush & ~r_empty
//       r_en    = m_valid & m_ready
//     A source transfer (m_valid && m_ready at a rising r_clk edge) is EXACTLY
//     one FIFO pop. m_data is the FIFO head word (asynchronous memory read).
//   * Head preservation under stall: while m_valid == 1 and m_ready == 0,
//     r_en stays 0, so the FIFO holds its read pointer and m_data holds the
//     head word unchanged (cdc_fifo.sv backpressure contract). m_data is
//     UNSPECIFIED whenever m_valid == 0 (FIFO data is unspecified while
//     empty); consumers must qualify data with m_valid.
//   * Protocol rules: s_valid MUST NOT depend combinationally on s_ready;
//     once asserted, the upstream source SHOULD hold s_valid and s_data
//     stable until the accepting edge (standard valid/ready discipline).
//     s_ready MAY deassert without a transfer (full, reset or flush).
//     m_valid, once asserted, stays asserted until the transfer unless a
//     local reset or flush intervenes (the FIFO never retracts a head word).
//   * No combinational feedthrough: w_full and r_empty are registered inside
//     cdc_fifo, so there is NO combinational path s_valid -> m_valid nor
//     m_ready -> s_ready, and no new cross-domain path. Timing closure of
//     the Gray-pointer buses remains the cdc_fifo.sv physical contract.
//
// Reset / flush suppression (LOCAL, per domain):
//   * While w_rst_n == 0 or w_flush == 1, s_ready is forced 0: no sink
//     handshake and no FIFO write can occur in the write domain, regardless
//     of s_valid. While r_rst_n == 0 or r_flush == 1, m_valid is forced 0:
//     no source handshake and no FIFO pop can occur in the read domain,
//     regardless of m_ready. Suppression is combinational and immediate in
//     the local domain; it does NOT bridge the two domains.
//
// External quiescence and coordinated restart contract (INHERITED from
// rtl/cdc_fifo.sv — the adapter adds no reset bridge and no flush sequencer):
//   * w_rst_n / r_rst_n are LOCAL SYNCHRONOUS active-low resets. Deriving
//     them from external async reset sources is the integrator's job
//     (Area 7 reset bridge); this module assumes that has been done.
//   * Initial reset: assert both resets while BOTH clocks run, hold >= 2
//     cycles of the slower clock, release STAGGERED, WRITE DOMAIN FIRST.
//   * Coordinated flush: BOTH clocks MUST be running. The integrator MUST
//     quiesce external traffic first (hold s_valid and m_ready low
//     until both domains have completed their staggered release),
//     then assert w_flush and r_flush (each synchronous to its own clock)
//     and hold both for >= 2 cycles of the slower clock. Release STAGGERED,
//     WRITE DOMAIN FIRST: after w_flush deasserts, wait >= 2 r_clk edges
//     before deasserting r_flush (releasing the read side against stale
//     non-zero write Gray pointers could briefly present stale words).
//     The adapter guarantees w_en == 0 while w_flush == 1 and r_en == 0
//     while r_flush == 1, satisfying the FIFO's "no enables during flush"
//     requirement for its own domain; the cross-domain window between the
//     two flush assertions is covered by the external quiescence rule.
//   * Flush/reset DISCARD all stored and in-flight words. Upstream
//     scoreboards MUST be cleared by the integrator. After staggered
//     release both domains restart at pointer 0, full = 0, empty = 1;
//     s_ready returns 1 and m_valid stays 0 until a new write propagates
//     (2-FF Gray synchronizer latency; no fixed cross-domain latency
//     contract). Normal traffic may resume immediately after release.
//
// # ASSUMPTION: DATA_W default 24 and DEPTH default 16 mirror the
//   rtl/cdc_fifo.sv defaults (int24 audio sample word; bench-convenience
//   depth). No repo parameter fixes an audio stream FIFO depth; DEPTH must
//   be a power of two >= 2 and DATA_W >= 1 (enforced by cdc_fifo's time-0
//   $fatal guards, which propagate through this wrapper unchanged).
// # ASSUMPTION: port names s_* (sink) / m_* (source) follow the common
//   valid/ready stream convention; the repo fixes no stream port naming.
//
// Limitations:
//   * No almost-full/almost-empty, no packet mode, no error correction,
//     no reset bridge, no flush sequencer (see inherited contract above).
//   * Zero-delay simulation exercises ordering/flags/data only; CDC
//     metastability, bus skew and RDC signoff remain Area 7 gates.
// =============================================================================
`default_nettype none
module cdc_stream #(
    parameter integer DATA_W = 24,
    parameter integer DEPTH  = 16
) (
    // Write (sink) domain — local synchronous active-low reset
    input  wire              w_clk,
    input  wire              w_rst_n,
    input  wire              w_flush,   // synchronous active-high, coordinated
    input  wire              s_valid,
    output wire              s_ready,
    input  wire [DATA_W-1:0] s_data,
    // Read (source) domain — local synchronous active-low reset
    input  wire              r_clk,
    input  wire              r_rst_n,
    input  wire              r_flush,   // synchronous active-high, coordinated
    output wire              m_valid,
    input  wire              m_ready,
    output wire [DATA_W-1:0] m_data
);
  wire              w_full;
  wire              r_empty;
  wire [DATA_W-1:0] r_data;
  wire              w_en;
  wire              r_en;

  // Sink: ready only when the local domain is live and the FIFO can accept.
  assign s_ready = w_rst_n & ~w_flush & ~w_full;
  assign w_en    = s_valid & s_ready;

  // Source: valid only when the local domain is live and a head word exists.
  assign m_valid = r_rst_n & ~r_flush & ~r_empty;
  assign r_en    = m_valid & m_ready;

  // Head word passthrough: held by the FIFO while r_en == 0 (stall).
  assign m_data  = r_data;

  cdc_fifo #(
      .DATA_W (DATA_W),
      .DEPTH  (DEPTH)
  ) u_fifo (
      .w_clk   (w_clk),
      .w_rst_n (w_rst_n),
      .w_flush (w_flush),
      .w_en    (w_en),
      .w_data  (s_data),
      .w_full  (w_full),
      .r_clk   (r_clk),
      .r_rst_n (r_rst_n),
      .r_flush (r_flush),
      .r_en    (r_en),
      .r_data  (r_data),
      .r_empty (r_empty)
  );
endmodule
`default_nettype wire
