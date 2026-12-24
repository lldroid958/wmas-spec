// =============================================================================
// rtl/cdc_fifo.sv — Task 33 (eco/BACKLOG.adoc Area 7): dual-clock audio sample
// FIFO. Gray-pointer asynchronous FIFO (Cummings style) for multi-bit sample
// buses crossing asynchronous or mesochronous clock domains.
//
// Usage:
//   cdc_fifo #(.DATA_W(24), .DEPTH(16)) u_fifo (
//       .w_clk(wclk), .w_rst_n(wrst_n), .w_flush(wflush),
//       .w_en(wen), .w_data(wdata), .w_full(wfull),
//       .r_clk(rclk), .r_rst_n(rrst_n), .r_flush(rflush),
//       .r_en(ren), .r_data(rdata), .r_empty(rempty));
//   * Write side: present w_data and assert w_en for one w_clk cycle.
//     The word is accepted iff w_full == 0 at that rising edge; writes
//     attempted while w_full == 1 are ignored (no corruption, no pointer
//     movement). w_full is registered locally in the write domain.
//   * Read side: r_data is the FIFO head word and is valid whenever
//     r_empty == 0. Assert r_en for one r_clk cycle to pop; the pop takes
//     effect iff r_empty == 0 at that rising edge. Reads attempted while
//     r_empty == 1 are ignored.
//   * Backpressure: while r_en == 0 and r_empty == 0 r_data holds the head
//     word unchanged. Data is unspecified while empty.
//   * First word appears on r_data a few r_clk edges after the write accept
//     (2-FF Gray-pointer synchronizer latency); there is no fixed latency
//     contract between the domains.
//
// Reset / flush / restart contract (no reset bridge inside this module):
//   * w_rst_n and r_rst_n are LOCAL SYNCHRONOUS active-low resets, sampled
//     only by their own clock. The integrator must derive each from its own
//     domain's reset condition (an external async-to-sync reset bridge per
//     Area 7 is the integrator's responsibility, not this module's).
//   * Initial reset: assert both resets while BOTH clocks are running, hold
//     for at least 2 cycles of the slower clock, then release staggered,
//     write domain first. Simultaneous release is not required and not
//     assumed; the Gray synchronizers converge to empty either way.
//   * Coordinated flush (w_flush / r_flush, synchronous active-high in their
//     own domain): BOTH clocks MUST be running. Assert both flush inputs
//     (each synchronous to its own clock) and hold for at least 2 cycles of
//     the slower clock so both domains clear pointers, flags and
//     synchronizer state. Release STAGGERED, WRITE DOMAIN FIRST: releasing
//     the read domain while the write domain still holds stale non-zero
//     Gray pointers could briefly present stale words as valid. After the
//     write side releases, wait >= 2 r_clk edges before releasing the read
//     side. Keep w_en / r_en deasserted throughout the flush window.
//   * Flush DISCARDS all stored and in-flight words (scoreboards upstream
//     must be cleared by the integrator). Memory contents are not zeroed;
//     stale words become unreachable because both pointers restart at 0,
//     and no phantom transfer can occur: r_empty stays 1 until a new write
//     propagates, w_full stays 0 until DEPTH new writes accumulate.
//   * Restart conditions: after staggered release, both domains start from
//     bin/Gray pointer 0, full = 0, empty = 1. Normal traffic may resume
//     immediately; no additional handshake is required.
//
// Physical implementation constraints (documented here; NO .xdc shipped):
//   * The Gray pointer buses w_gray -> wq2_rgray and r_gray -> rq2_wgray
//     change at most ONE bit per source-clock increment. Place the 2-FF
//     synchronizer chains (marked (* ASYNC_REG = "TRUE" *)) close together
//     and constrain each bus with set_max_delay -datapath_only (or
//     set_bus_skew) equal to ONE period of the FASTER of the two clocks, so
//     all bits of a Gray word arrive within one destination sampling window.
//   * Do NOT use blanket set_false_path on these buses: unconstrained skew
//     can defeat the single-bit-change Gray guarantee.
//   * Mark the synchronizer flip-flops ASYNC_REG (attribute below) so the
//     tool keeps them adjacent and does not replicate/retire them; add
//     set_clock_groups -asynchronous between w_clk and r_clk at top level.
//   * The memory read is asynchronous (distributed-RAM style). For large
//     depths a registered-read variant would be needed; that changes the
//     head-valid contract above and is out of scope here.
//
// # ASSUMPTION: DATA_W default 24 matches the repo int24 audio sample word
//   (reference/wmas_ref/halfband_96k.py AUDIO_BITS = 24); the FIFO itself is
//   width-agnostic and carries raw bit patterns.
// # ASSUMPTION: DEPTH default 16 is a bench convenience; no repo parameter
//   fixes an audio FIFO depth. DEPTH must be a power of two >= 2.
// # ASSUMPTION: 2-FF synchronizer depth (SYNC_STAGES = 2) is the conventional
//   minimum for audio-rate clocks; MTBF signoff belongs to Area 7 signoff.
//
// Limitations:
//   * Illegal dimensions (DATA_W < 1, DEPTH < 2, DEPTH not a power of two)
//     are rejected at simulation time 0 via $fatal (Icarus-portable; the
//     repo uses runtime $fatal guards, e.g. rtl/plc_band0.sv). Synthesis
//     tools without elaboration checks will not catch them — lint the
//     parameters at integration.
//   * No almost-full/almost-empty, no packet mode, no error correction.
//   * Flush requires both clocks running; a stopped clock cannot flush its
//     domain (documented restart contract above).
// =============================================================================
`default_nettype none
module cdc_fifo #(
    parameter integer DATA_W = 24,
    parameter integer DEPTH  = 16
) (
    // Write domain (local synchronous active-low reset)
    input  wire              w_clk,
    input  wire              w_rst_n,
    input  wire              w_flush,   // synchronous active-high, coordinated
    input  wire              w_en,
    input  wire [DATA_W-1:0] w_data,
    output wire              w_full,
    // Read domain (local synchronous active-low reset)
    input  wire              r_clk,
    input  wire              r_rst_n,
    input  wire              r_flush,   // synchronous active-high, coordinated
    input  wire              r_en,
    output wire [DATA_W-1:0] r_data,
    output wire              r_empty
);
  localparam integer AW = (DEPTH <= 2) ? 1 : $clog2(DEPTH);
  localparam integer PW = AW + 1;              // extra wrap bit

  // ---- dual-port sample memory (async read -> head-valid contract) --------
  reg [DATA_W-1:0] mem [0:DEPTH-1];

  // ---- write-domain pointers ----------------------------------------------
  reg  [PW-1:0] w_bin, w_gray;
  wire [PW-1:0] w_bin_nxt  = w_bin + {{(PW-1){1'b0}}, (w_en & ~w_full)};
  wire [PW-1:0] w_gray_nxt = (w_bin_nxt >> 1) ^ w_bin_nxt;

  // ---- read-domain pointers -----------------------------------------------
  reg  [PW-1:0] r_bin, r_gray;
  wire [PW-1:0] r_bin_nxt  = r_bin + {{(PW-1){1'b0}}, (r_en & ~r_empty)};
  wire [PW-1:0] r_gray_nxt = (r_bin_nxt >> 1) ^ r_bin_nxt;

  // ---- Gray-pointer synchronizer chains (ASYNC_REG, see header) -----------
  (* ASYNC_REG = "TRUE" *) reg [PW-1:0] wq1_rgray, wq2_rgray;  // r->w
  (* ASYNC_REG = "TRUE" *) reg [PW-1:0] rq1_wgray, rq2_wgray;  // w->r

  always @(posedge w_clk) begin
    if (!w_rst_n || w_flush) begin
      wq1_rgray <= {PW{1'b0}};
      wq2_rgray <= {PW{1'b0}};
    end else begin
      wq1_rgray <= r_gray;
      wq2_rgray <= wq1_rgray;
    end
  end

  always @(posedge r_clk) begin
    if (!r_rst_n || r_flush) begin
      rq1_wgray <= {PW{1'b0}};
      rq2_wgray <= {PW{1'b0}};
    end else begin
      rq1_wgray <= w_gray;
      rq2_wgray <= rq1_wgray;
    end
  end

  // ---- local flags (registered, conservative CDC direction) ---------------
  // full: next write Gray equals read Gray with the two MSBs inverted.
  wire w_full_nxt = (w_gray_nxt ==
                     (wq2_rgray ^ {2'b11, {(PW-2){1'b0}}}));
  // empty: next read Gray equals the synchronized write Gray.
  wire r_empty_nxt = (r_gray_nxt == rq2_wgray);

  reg w_full_r, r_empty_r;

  always @(posedge w_clk) begin
    if (!w_rst_n || w_flush) begin
      w_bin    <= {PW{1'b0}};
      w_gray   <= {PW{1'b0}};
      w_full_r <= 1'b0;
    end else begin
      w_bin    <= w_bin_nxt;
      w_gray   <= w_gray_nxt;
      w_full_r <= w_full_nxt;
    end
  end

  always @(posedge r_clk) begin
    if (!r_rst_n || r_flush) begin
      r_bin     <= {PW{1'b0}};
      r_gray    <= {PW{1'b0}};
      r_empty_r <= 1'b1;
    end else begin
      r_bin     <= r_bin_nxt;
      r_gray    <= r_gray_nxt;
      r_empty_r <= r_empty_nxt;
    end
  end

  // ---- memory write / head read -------------------------------------------
  always @(posedge w_clk) begin
    if (w_en && !w_full_r && w_rst_n && !w_flush)
      mem[w_bin[AW-1:0]] <= w_data;
  end

  assign w_full  = w_full_r;
  assign r_empty = r_empty_r;
  assign r_data  = mem[r_bin[AW-1:0]];

  // ---- illegal-dimension rejection (simulation time 0) ---------------------
  initial begin
    if (DATA_W < 1)
      $fatal(1, "cdc_fifo: illegal DATA_W (%0d), must be >= 1", DATA_W);
    if (DEPTH < 2)
      $fatal(1, "cdc_fifo: illegal DEPTH (%0d), must be >= 2", DEPTH);
    if ((DEPTH & (DEPTH - 1)) != 0)
      $fatal(1, "cdc_fifo: illegal DEPTH (%0d), must be a power of two", DEPTH);
  end
endmodule
`default_nettype wire
