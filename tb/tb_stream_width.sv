// =============================================================================
// tb/tb_stream_width.sv — Task 43 (Area 7): cdc_stream DATA_W sweep bench.
//
// Sweeps DATA_W = {1, 17, 24, 33} at a fixed legal DEPTH (power of two >= 2).
// Per lane: all-zeros / all-ones, then repeated rounds of walking-one and
// walking-complement patterns, enough beats for >= 6 write/read pointer wraps
// even at DATA_W = 1. Deterministic LFSR-driven source bubbles (1..4 idle
// w_clk cycles per beat). Downstream ready (m_ready) is tied high; both
// clocks run continuously from time 0.
//
// Race-free discipline:
//   * Stimulus is driven with nonblocking assignments at posedge w_clk, so
//     the DUT always samples the pre-edge value; valid/data are held stable
//     until the accepting edge (standard valid/ready discipline).
//   * Monitors sample pre-edge values at posedge (DUT flags are NBA-updated
//     inside cdc_fifo, so active-region reads are deterministic).
//   * Reset releases occur on negedges, staggered write-domain-first, after
//     >= 2 cycles of the slower clock with both clocks running (cdc_fifo /
//     cdc_stream reset contract). Flushes are tied inactive.
//   * Scoreboard cross-domain safety: a word can only be popped >= 2 r_clk
//     edges after its write accept (2-FF Gray synchronizer), so the read
//     monitor never races the write monitor for the same entry, even at
//     coincident clock edges.
//
// Checks: exact bit-for-bit drain in order (full DATA_W !== compare, so the
// MSB of the 33-bit lane catches any 32-bit truncation), no extra beats,
// m_valid low after full drain, minimum wrap/bubble coverage, watchdog.
// Explicit "PASS" line on success; $fatal on any failure.
//
// # ASSUMPTION: DEPTH = 8 is a bench choice; no repo parameter fixes the
//   stream FIFO depth (cdc_fifo header says bench convenience). Legal:
//   power of two >= 2.
// # ASSUMPTION: w_clk period 10 ns, r_clk period 14 ns (asynchronous ratio,
//   write faster so the FIFO fills and s_ready backpressure is exercised).
//   No repo clock frequencies apply to this bench.
// # ASSUMPTION: 200 us watchdog is far above the expected < 10 us runtime.
// # ASSUMPTION: LFSR polynomial x^32 + x^22 + x^2 + x + 1 and per-lane seeds
//   are bench-only choices for deterministic bubble spacing.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_stream_width;

  localparam integer NUM_LANES = 4;
  localparam integer DEPTH     = 8;   // # ASSUMPTION: fixed legal bench depth

  // ---- free-running clocks (never stopped) --------------------------------
  reg w_clk = 1'b0;
  reg r_clk = 1'b0;
  always #5 w_clk = ~w_clk;   // # ASSUMPTION: 10 ns write clock
  always #7 r_clk = ~r_clk;   // # ASSUMPTION: 14 ns read clock (slower)

  // ---- reset: both asserted while clocks run, staggered release -----------
  reg w_rst_n = 1'b0;
  reg r_rst_n = 1'b0;
  initial begin
    repeat (6) @(posedge w_clk);          // 60 ns >= 2 slower-clock cycles
    @(negedge w_clk) w_rst_n = 1'b1;      // write domain releases first
    repeat (4) @(posedge r_clk);          // >= 2 r_clk edges after w release
    @(negedge r_clk) r_rst_n = 1'b1;
  end

  reg [NUM_LANES-1:0] done_a = {NUM_LANES{1'b0}};

  // Deterministic 32-bit Galois-style Fibonacci LFSR (never zero-seeded).
  function [31:0] lfsr_next(input [31:0] x);
    begin
      lfsr_next = {x[30:0], x[31] ^ x[21] ^ x[1] ^ x[0]};
    end
  endfunction

  genvar gi;
  generate
    for (gi = 0; gi < NUM_LANES; gi = gi + 1) begin : g_lane
      localparam integer W = (gi == 0) ? 1 :
                             (gi == 1) ? 17 :
                             (gi == 2) ? 24 : 33;
      localparam integer PAIR = 2 * W;
      // Rounds scaled so total beats >= 6 * DEPTH for every width (min 2
      // full walking rounds even for wide lanes).
      localparam integer RND =
          (((6 * DEPTH + PAIR - 1) / PAIR) < 2) ? 2
                                                : ((6 * DEPTH + PAIR - 1) / PAIR);
      localparam integer N_BEATS = 2 + PAIR * RND;  // all-0, all-1 + walks

      reg  [W-1:0] drv_data;
      reg          drv_valid;
      wire         s_ready_w;
      wire         m_valid_w;
      wire [W-1:0] m_data_w;

      cdc_stream #(.DATA_W(W), .DEPTH(DEPTH)) u_dut (
        .w_clk   (w_clk),
        .w_rst_n (w_rst_n),
        .w_flush (1'b0),
        .s_valid (drv_valid),
        .s_ready (s_ready_w),
        .s_data  (drv_data),
        .r_clk   (r_clk),
        .r_rst_n (r_rst_n),
        .r_flush (1'b0),
        .m_valid (m_valid_w),
        .m_ready (1'b1),          // downstream always ready (task contract)
        .m_data  (m_data_w)
      );

      // ---- scoreboard (written in w domain, read in r domain; safe because
      // a pop trails its write accept by >= 2 r_clk edges) -------------------
      reg [W-1:0] sb [0:N_BEATS-1];
      integer wr_cnt     = 0;
      integer rd_cnt     = 0;
      integer bubble_cnt = 0;
      integer stall_cnt  = 0;
      reg     driver_done = 1'b0;

      // ---- stimulus: deterministic bubbles + walking patterns -------------
      initial begin : drv
        integer i, p, gap;
        reg [31:0] lfsr;
        reg [W-1:0] pat;
        drv_valid = 1'b0;
        drv_data  = {W{1'b0}};
        // # ASSUMPTION: per-lane seeds derived from a fixed constant.
        lfsr = 32'h1234_5678 + gi * 32'h9E37_79B9;
        wait (w_rst_n === 1'b1);
        @(posedge w_clk);
        for (i = 0; i < N_BEATS; i = i + 1) begin
          lfsr = lfsr_next(lfsr);
          gap  = 1 + lfsr[1:0];          // 1..4 guaranteed bubble cycles
          repeat (gap) @(posedge w_clk);
          if (i == 0) begin
            pat = {W{1'b0}};             // all zeros
          end else if (i == 1) begin
            pat = {W{1'b1}};             // all ones (high-bit integrity)
          end else begin
            p = (i - 2) % PAIR;
            if (p < W) begin
              pat    = {W{1'b0}};        // walking one
              pat[p] = 1'b1;
            end else begin
              pat        = {W{1'b1}};    // walking complement
              pat[p - W] = 1'b0;
            end
          end
          drv_valid <= 1'b1;
          drv_data  <= pat;
          // Hold valid/data until the accepting edge (pre-edge sampling).
          @(posedge w_clk);
          while (!(drv_valid === 1'b1 && s_ready_w === 1'b1))
            @(posedge w_clk);
          drv_valid <= 1'b0;             // accepted at this edge
        end
        driver_done = 1'b1;
      end

      // ---- write-side monitor: scoreboard accepted beats ------------------
      always @(posedge w_clk) begin
        if (w_rst_n === 1'b1) begin
          if (drv_valid === 1'b1 && s_ready_w === 1'b1) begin
            if (wr_cnt >= N_BEATS)
              $fatal(1, "lane W=%0d: extra sink accept beyond %0d beats",
                     W, N_BEATS);
            sb[wr_cnt] = drv_data;
            wr_cnt = wr_cnt + 1;
          end else if (drv_valid === 1'b1) begin
            stall_cnt = stall_cnt + 1;   // backpressure (full) cycle
          end else begin
            bubble_cnt = bubble_cnt + 1; // source bubble cycle
          end
        end
      end

      // ---- read-side monitor: exact data, order, no extras ----------------
      always @(posedge r_clk) begin
        if (r_rst_n === 1'b1 && m_valid_w === 1'b1) begin
          if (rd_cnt >= wr_cnt)
            $fatal(1, "lane W=%0d: extra beat (rd=%0d wr=%0d)",
                   W, rd_cnt, wr_cnt);
          if (m_data_w !== sb[rd_cnt])
            $fatal(1, "lane W=%0d: beat %0d mismatch exp=%h got=%h",
                   W, rd_cnt, sb[rd_cnt], m_data_w);
          rd_cnt = rd_cnt + 1;
        end
      end

      // ---- end-of-test: exact drain, quiescence, coverage -----------------
      initial begin : chk
        wait (driver_done === 1'b1);
        while (rd_cnt < N_BEATS) @(posedge r_clk);
        if (wr_cnt != N_BEATS)
          $fatal(1, "lane W=%0d: accepted %0d beats, expected %0d",
                 W, wr_cnt, N_BEATS);
        repeat (40) begin
          @(posedge r_clk);
          if (m_valid_w !== 1'b0)
            $fatal(1, "lane W=%0d: m_valid asserted after full drain", W);
        end
        if (rd_cnt != N_BEATS)
          $fatal(1, "lane W=%0d: drained %0d beats, expected %0d",
                 W, rd_cnt, N_BEATS);
        if ((wr_cnt / DEPTH) < 6)
          $fatal(1, "lane W=%0d: only %0d pointer wraps (< 6)",
                 W, wr_cnt / DEPTH);
        if (bubble_cnt == 0)
          $fatal(1, "lane W=%0d: no source bubbles observed", W);
        $display("COV W=%0d beats=%0d wraps=%0d bubbles=%0d stalls=%0d",
                 W, rd_cnt, wr_cnt / DEPTH, bubble_cnt, stall_cnt);
        done_a[gi] = 1'b1;
      end
    end
  endgenerate

  // ---- watchdog ------------------------------------------------------------
  initial begin
    #200000;   // # ASSUMPTION: 200 us >> expected < 10 us runtime
    $fatal(1, "tb_stream_width: watchdog timeout (done_a=%b)", done_a);
  end

  // ---- explicit PASS --------------------------------------------------------
  initial begin
    wait (done_a == {NUM_LANES{1'b1}});
    $display("PASS: tb_stream_width DATA_W={1,17,24,33} DEPTH=%0d", DEPTH);
    $finish;
  end

endmodule
`default_nettype wire
