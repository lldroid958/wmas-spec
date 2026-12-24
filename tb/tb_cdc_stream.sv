// =============================================================================
// tb/tb_cdc_stream.sv — Task 36: standalone self-checking bench for
// rtl/cdc_stream (ready/valid adapter around rtl/cdc_fifo).
//
// Usage (from repository root):
//   iverilog -g2012 -s tb_cdc_stream -o cdc_stream.vvp \
//       rtl/cdc_fifo.sv rtl/cdc_stream.sv tb/tb_cdc_stream.sv
//   vvp cdc_stream.vvp [+rd_period=<ns>] [+rd_phase=<ns>] [+seed=<n>]
//   tb/test_cdc_stream.py wraps exactly this flow in a temporary directory.
//
// Plusargs (all optional):
//   +rd_period=<int ns>  read-clock period (default 10 = equal-rate clocks).
//                        < 10 -> read faster than write, > 10 -> read slower.
//   +rd_phase=<int ns>   read-clock start offset (default 3, mesochronous).
//   +seed=<int>          $urandom seed for gap/pacing randomization.
//
// Instances (both parameters exposed through the adapter):
//   u_dut: DATA_W=24, DEPTH=16   u_alt: DATA_W=8, DEPTH=4 (tight wrap).
//
// Checks:
//   * Ordered scoreboard: every sink handshake (s_valid && s_ready) pushes
//     the word; every source handshake (m_valid && m_ready) must return the
//     queue head. While m_valid == 1 the data must equal the head EVERY
//     r_clk cycle (covers head-hold under stall), and m_valid with an empty
//     scoreboard is a phantom-transfer fatal.
//   * Always-on suppression assertions (independent of scoreboard enable):
//     s_ready must be 0 while local w_rst_n == 0 or w_flush == 1; m_valid
//     must be 0 while local r_rst_n == 0 or r_flush == 1 — checked on every
//     local clock edge for BOTH instances, including during reset/flush
//     windows. Reset also exercises asserted s_valid / m_ready.
//   * Full stall: fill to DEPTH, s_ready must drop; held s_valid with a
//     poison word while full transfers nothing. Empty: held m_ready while
//     empty transfers nothing.
//   * Wraparound: > 3 x DEPTH words per instance with randomized gaps and
//     simultaneous independent writer/reader processes.
//   * Backpressure: head word and m_valid hold for 4 x DEPTH read cycles
//     while the writer fills the FIFO to full around the stalled reader.
//   * Queued flush: coordinated flush with words still queued, staggered
//     release (write first), idle window with NO phantom transfers, fresh
//     traffic on a fresh scoreboard. Queued local reset exercised likewise.
//
// Errors call $fatal (nonzero vvp exit). A global watchdog $fatal fires if
// the bench ever stalls. Success prints the marker line:
//   CDC_STREAM_TEST_PASS writes=<n> reads=<n> discarded=<n>
// which tb/test_cdc_stream.py requires in stdout together with exit code 0.
//
// # ASSUMPTION: write clock period 10 ns is a simulation convenience; the
//   repo fixes no TB clock for this module (tb_cdc_fifo.sv uses 10 ns).
// # ASSUMPTION: default read period 10 ns / phase 3 ns exercise the
//   equal-rate mesochronous case; unrelated clocks in BOTH speed orders are
//   swept by the Python wrapper via +rd_period (7 ns and 17 ns).
// # ASSUMPTION: DATA_W=8 / DEPTH=4 second instance is a bench choice to
//   prove parameter exposure and tight wraparound; no repo value fixes it.
// # ASSUMPTION: watchdog 5 ms sim time is far beyond any phase budget below;
//   it exists only to convert a hang into a fatal error.
// # ASSUMPTION: flush/reset hold = max(8, ...) write cycles guarantees >= 2
//   slower-clock edges for rd_period <= 20 ns (wrapper sweeps 7/10/17).
//
// Limitations:
//   * Zero-delay RTL simulation: functional pointer/flag/data ordering only,
//     NOT metastability or bus-skew effects (Area 7 physical signoff).
//   * Illegal-dimension rejection cannot be tested in this same simulation
//     ($fatal at time 0 would kill the bench); tb/test_cdc_stream.py
//     compiles separate wrapper tops for that check.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_cdc_stream;
  localparam integer DATA_W  = 24;
  localparam integer DEPTH   = 16;
  localparam integer ALT_W   = 8;
  localparam integer SMALL   = 4;
  localparam integer WCLK_NS = 10;

  integer rd_period = 10;
  integer rd_phase  = 3;
  integer seed      = 36;
  real    rd_half;

  initial begin
    if ($value$plusargs("rd_period=%d", rd_period)) begin
      if (rd_period < 2 || rd_period > 100)
        $fatal(1, "TB: +rd_period out of range [2,100] ns: %0d", rd_period);
    end
    if ($value$plusargs("rd_phase=%d", rd_phase)) begin
      if (rd_phase < 0 || rd_phase >= rd_period)
        $fatal(1, "TB: +rd_phase out of range [0,rd_period): %0d", rd_phase);
    end
    void'($value$plusargs("seed=%d", seed));
    $display("TB: rd_period=%0d ns rd_phase=%0d ns seed=%0d", rd_period, rd_phase, seed);
    void'($urandom(seed));
    rd_half = rd_period / 2.0;
  end

  // ---- clocks: independent periods + start offset --------------------------
  reg w_clk = 1'b0;
  always #(WCLK_NS / 2.0) w_clk = ~w_clk;

  reg r_clk = 1'b0;
  initial begin
    wait (rd_half > 0.0);
    #(rd_phase);
    forever #(rd_half) r_clk = ~r_clk;
  end

  // ---- DUT signals: main instance (24/16) -----------------------------------
  reg               w_rst_n = 1'b0, r_rst_n = 1'b0;
  reg               w_flush = 1'b0, r_flush = 1'b0;
  reg               s_valid = 1'b0, m_ready = 1'b0;
  reg  [DATA_W-1:0] s_data = {DATA_W{1'b0}};
  wire              s_ready, m_valid;
  wire [DATA_W-1:0] m_data;

  cdc_stream #(.DATA_W(DATA_W), .DEPTH(DEPTH)) u_dut (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(w_flush),
      .s_valid(s_valid), .s_ready(s_ready), .s_data(s_data),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(r_flush),
      .m_valid(m_valid), .m_ready(m_ready), .m_data(m_data));

  // ---- alt instance (8/4): parameter exposure + tight wrap ------------------
  reg              a_w_flush = 1'b0, a_r_flush = 1'b0;
  reg              a_s_valid = 1'b0, a_m_ready = 1'b0;
  reg  [ALT_W-1:0] a_s_data = {ALT_W{1'b0}};
  wire             a_s_ready, a_m_valid;
  wire [ALT_W-1:0] a_m_data;

  cdc_stream #(.DATA_W(ALT_W), .DEPTH(SMALL)) u_alt (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(a_w_flush),
      .s_valid(a_s_valid), .s_ready(a_s_ready), .s_data(a_s_data),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(a_r_flush),
      .m_valid(a_m_valid), .m_ready(a_m_ready), .m_data(a_m_data));

  // ---- scoreboard (24-bit words; alt instance zero-extended) ----------------
  reg [DATA_W-1:0] exp_q [0:4095];
  integer q_head = 0, q_tail = 0;
  integer discarded = 0, total_w = 0, total_r = 0;
  integer sel = 0;                  // 0 = u_dut (24/16), 1 = u_alt (8/4)
  reg     mon_en = 1'b0;

  function automatic integer q_count;
    q_count = q_tail - q_head;
  endfunction

  function automatic reg [DATA_W-1:0] q_front;
    q_front = exp_q[q_head];
  endfunction

  task automatic q_push(input reg [DATA_W-1:0] v);
    begin
      if (q_count() >= 4096) $fatal(1, "TB: scoreboard queue overflow");
      exp_q[q_tail] = v;
      q_tail = q_tail + 1;
    end
  endtask

  task automatic q_pop;
    begin
      if (q_count() <= 0) $fatal(1, "TB: phantom pop (scoreboard empty)");
      q_head = q_head + 1;
    end
  endtask

  task automatic q_clear;
    begin
      q_head = 0;
      q_tail = 0;
    end
  endtask

  // ---- DUT accessors (selected instance, alt zero-extended) ------------------
  function automatic reg f_ready(input integer s);
    f_ready = (s == 0) ? s_ready : a_s_ready;
  endfunction

  function automatic reg f_valid(input integer s);
    f_valid = (s == 0) ? m_valid : a_m_valid;
  endfunction

  function automatic reg [DATA_W-1:0] f_data(input integer s);
    f_data = (s == 0) ? m_data : {{(DATA_W-ALT_W){1'b0}}, a_m_data};
  endfunction

  task automatic drv_s(input integer s, input reg v, input reg [DATA_W-1:0] d);
    begin
      if (s == 0) begin s_valid = v; s_data = d; end
      else begin a_s_valid = v; a_s_data = d[ALT_W-1:0]; end
    end
  endtask

  task automatic drv_m(input integer s, input reg r);
    begin
      if (s == 0) m_ready = r;
      else a_m_ready = r;
    end
  endtask

  // ---- cycle helpers ----------------------------------------------------------
  task automatic wait_w(input integer n);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) @(posedge w_clk);
    end
  endtask

  task automatic wait_r(input integer n);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) @(posedge r_clk);
    end
  endtask

  // ---- always-on suppression assertions (both instances, every edge) ---------
  // Local reset or flush MUST force s_ready low / m_valid low regardless of
  // the far-side valid/ready. These run even during reset and flush windows.
  always @(posedge w_clk) begin
    if ((!w_rst_n || w_flush) && s_ready !== 1'b0)
      $fatal(1, "TB: s_ready active during local write reset/flush");
    if ((!w_rst_n || a_w_flush) && a_s_ready !== 1'b0)
      $fatal(1, "TB: alt s_ready active during local write reset/flush");
  end

  always @(posedge r_clk) begin
    if ((!r_rst_n || r_flush) && m_valid !== 1'b0)
      $fatal(1, "TB: m_valid active during local read reset/flush");
    if ((!r_rst_n || a_r_flush) && a_m_valid !== 1'b0)
      $fatal(1, "TB: alt m_valid active during local read reset/flush");
  end

  // ---- monitors: sample pre-edge stimulus/flags (NBA-safe) --------------------
  always @(posedge w_clk) begin
    if (mon_en) begin
      if (sel == 0) begin
        if (s_valid && s_ready) begin
          q_push(s_data);
          total_w = total_w + 1;
        end
      end else begin
        if (a_s_valid && a_s_ready) begin
          q_push({{(DATA_W-ALT_W){1'b0}}, a_s_data});
          total_w = total_w + 1;
        end
      end
    end
  end

  always @(posedge r_clk) begin
    if (mon_en) begin
      if (sel == 0) begin
        if (m_valid) begin
          if (q_count() == 0)
            $fatal(1, "TB: m_valid with empty scoreboard (phantom data)");
          if (m_data !== q_front())
            $fatal(1, "TB: head mismatch: got %h expected %h", m_data, q_front());
        end
        if (m_valid && m_ready) begin
          q_pop();
          total_r = total_r + 1;
        end
      end else begin
        if (a_m_valid) begin
          if (q_count() == 0)
            $fatal(1, "TB: alt m_valid with empty scoreboard (phantom data)");
          if (f_data(1) !== q_front())
            $fatal(1, "TB: head mismatch (alt): got %h expected %h",
                   f_data(1), q_front());
        end
        if (a_m_valid && a_m_ready) begin
          q_pop();
          total_r = total_r + 1;
        end
      end
    end
  end

  // ---- watchdog ----------------------------------------------------------------
  initial begin
    #5000000;
    $fatal(1, "TB: global watchdog timeout (bench stalled)");
  end

  // ---- reset: both clocks running, aggressive valid/ready, staggered release --
  task automatic do_reset;
    integer hold;
    begin
      mon_en = 1'b0;
      // Each synchronous control changes away from its sampling edge.
      fork
        begin @(negedge w_clk); w_rst_n = 1'b0; end
        begin @(negedge r_clk); r_rst_n = 1'b0; end
      join
      // Aggressive far-side handshake requests DURING reset: the suppression
      // assertions above must see s_ready == 0 and m_valid == 0 throughout.
      drv_s(0, 1'b1, 24'hDEADBE);
      drv_m(0, 1'b1);
      drv_s(1, 1'b1, 24'h0000A5);
      drv_m(1, 1'b1);
      w_flush = 1'b0; r_flush = 1'b0;
      a_w_flush = 1'b0; a_r_flush = 1'b0;
      hold = (rd_period > WCLK_NS) ? (2 * rd_period / WCLK_NS + 4) : 8;
      wait_w(hold);
      @(negedge w_clk);
      drv_s(0, 1'b0, {DATA_W{1'b0}});
      drv_m(0, 1'b0);
      drv_s(1, 1'b0, {DATA_W{1'b0}});
      drv_m(1, 1'b0);
      @(negedge w_clk);
      w_rst_n = 1'b1;                 // write domain releases first
      wait_w(2);
      @(negedge r_clk);
      r_rst_n = 1'b1;
      wait_w(4);
      wait_r(4);
      discarded = discarded + q_count();
      q_clear();
      if (f_ready(0) !== 1'b1 || f_ready(1) !== 1'b1)
        $fatal(1, "TB: s_ready not asserted after reset (FIFO not full)");
      if (f_valid(0) !== 1'b0 || f_valid(1) !== 1'b0)
        $fatal(1, "TB: m_valid asserted after reset (FIFO not empty)");
      mon_en = 1'b1;
    end
  endtask

  // ---- single-word drivers --------------------------------------------------------
  task automatic push_word(input integer s, input reg [DATA_W-1:0] v);
    begin
      @(negedge w_clk);
      while (!f_ready(s)) @(negedge w_clk);
      drv_s(s, 1'b1, v);
      @(posedge w_clk);               // accept edge (monitor samples pre-edge)
      @(negedge w_clk);
      drv_s(s, 1'b0, {DATA_W{1'b0}});
    end
  endtask

  task automatic pop_word(input integer s);
    begin
      @(negedge r_clk);
      if (f_valid(s) !== 1'b1)
        $fatal(1, "TB: pop_word while m_valid low");
      drv_m(s, 1'b1);
      @(posedge r_clk);               // pop edge (monitor checks head pre-edge)
      @(negedge r_clk);
      drv_m(s, 1'b0);
    end
  endtask

  task automatic fill_exact(input integer s, input integer depth);
    integer k;
    reg [DATA_W-1:0] v;
    begin
      for (k = 0; k < depth; k = k + 1) begin
        v = $urandom;
        if (s == 1) v = {{(DATA_W-ALT_W){1'b0}}, v[ALT_W-1:0]};
        push_word(s, v);
        if (k == depth - 1) begin
          if (f_ready(s) !== 1'b0)
            $fatal(1, "TB: s_ready still high on last fill word (not full)");
        end else begin
          if (f_ready(s) !== 1'b1)
            $fatal(1, "TB: s_ready dropped early at word %0d", k);
        end
      end
      if (q_count() != depth)
        $fatal(1, "TB: fill scoreboard count %0d != %0d", q_count(), depth);
    end
  endtask

  task automatic drain_all(input integer s);
    integer guard;
    begin
      guard = 0;
      while (f_valid(s) !== 1'b0) begin
        pop_word(s);
        guard = guard + 1;
        if (guard > 4096) $fatal(1, "TB: drain_all never reached empty");
      end
      if (q_count() != 0)
        $fatal(1, "TB: scoreboard not empty after drain (%0d left)", q_count());
    end
  endtask

  task automatic wait_valid(input integer s);
    integer guard;
    begin
      guard = 0;
      while (f_valid(s) !== 1'b1) begin
        wait_r(1);
        guard = guard + 1;
        if (guard > 2000) $fatal(1, "TB: wait_valid timeout");
      end
    end
  endtask

  task automatic wait_empty(input integer s);
    integer guard;
    begin
      guard = 0;
      while (f_valid(s) !== 1'b0) begin
        wait_r(1);
        guard = guard + 1;
        if (guard > 2000) $fatal(1, "TB: wait_empty timeout");
      end
    end
  endtask

  // ---- randomized concurrent traffic ----------------------------------------------
  task automatic writer_run(input integer s, input integer n);
    integer k, g;
    reg [DATA_W-1:0] v;
    begin
      for (k = 0; k < n; k = k + 1) begin
        v = $urandom;
        if (s == 1) v = {{(DATA_W-ALT_W){1'b0}}, v[ALT_W-1:0]};
        push_word(s, v);
        g = $urandom_range(0, 2);
        wait_w(g);
      end
    end
  endtask

  task automatic reader_run(input integer s, input integer n);
    integer k, g;
    begin
      for (k = 0; k < n; k = k + 1) begin
        wait_valid(s);
        pop_word(s);
        g = $urandom_range(0, 3);
        wait_r(g);
      end
    end
  endtask

  task automatic traffic(input integer s, input integer n);
    begin
      fork
        writer_run(s, n);
        reader_run(s, n);
      join
      wait_empty(s);
      wait_w(4);
      wait_r(4);
      if (q_count() != 0)
        $fatal(1, "TB: traffic scoreboard residue %0d", q_count());
      if (f_ready(s) !== 1'b1)
        $fatal(1, "TB: s_ready low after traffic drain (full set)");
    end
  endtask

  // ---- coordinated flush: both clocks running, staggered release -------------------
  task automatic do_flush(input integer s);
    integer hold;
    begin
      // External quiescence per the inherited contract.
      drv_s(s, 1'b0, {DATA_W{1'b0}});
      drv_m(s, 1'b0);
      wait_w(2);
      wait_r(2);
      mon_en = 1'b0;                  // flush window: flags transient by design
      fork
        begin
          @(negedge w_clk);
          if (s == 0) w_flush = 1'b1;
          else a_w_flush = 1'b1;
        end
        begin
          @(negedge r_clk);
          if (s == 0) r_flush = 1'b1;
          else a_r_flush = 1'b1;
        end
      join
      hold = (4 * rd_period / WCLK_NS);
      if (hold < 8) hold = 8;         // >= 2 slower-clock edges + margin
      wait_w(hold);                   // suppression assertions check every edge
      @(negedge w_clk);
      if (s == 0) w_flush = 1'b0;     // WRITE domain releases first
      else a_w_flush = 1'b0;
      wait_w(2);
      wait_r(3);                      // w_gray = 0 reaches rq2 before r release
      @(negedge r_clk);
      if (s == 0) r_flush = 1'b0;
      else a_r_flush = 1'b0;
      wait_w(2);
      wait_r(2);
      discarded = discarded + q_count();
      q_clear();                      // stored + in-flight words discarded
      if (f_ready(s) !== 1'b1 || f_valid(s) !== 1'b0)
        $fatal(1, "TB: flags wrong after flush release");
      mon_en = 1'b1;
    end
  endtask

  task automatic restart_idle_check(input integer s);
    integer k;
    begin
      for (k = 0; k < 24; k = k + 1) begin
        wait_w(1);
        if (f_valid(s) !== 1'b0)
          $fatal(1, "TB: phantom m_valid after restart (cycle %0d)", k);
        if (f_ready(s) !== 1'b1)
          $fatal(1, "TB: s_ready low after restart (phantom full)");
        if (q_count() != 0)
          $fatal(1, "TB: phantom scoreboard entry after restart");
      end
      wait_r(8);
      if (f_valid(s) !== 1'b0)
        $fatal(1, "TB: phantom m_valid after restart (read idle)");
    end
  endtask

  // ---- main sequence ----------------------------------------------------------------
  integer i;
  reg [DATA_W-1:0] head_snap, poison;

  initial begin
    do_reset();

    // P1: full stall + overflow poison, drain, empty + underflow.
    sel = 0;
    fill_exact(0, DEPTH);
    @(negedge w_clk);
    poison = ~exp_q[q_head];          // differs from the stored head word
    drv_s(0, 1'b1, poison);
    wait_w(3);                        // s_valid held while full: no transfer
    @(negedge w_clk);
    drv_s(0, 1'b0, {DATA_W{1'b0}});
    if (q_count() != DEPTH)
      $fatal(1, "TB: full-stall write corrupted scoreboard");
    drain_all(0);
    @(negedge r_clk);
    drv_m(0, 1'b1);
    wait_r(3);                        // m_ready held while empty: no transfer
    @(negedge r_clk);
    drv_m(0, 1'b0);
    if (q_count() != 0)
      $fatal(1, "TB: empty-stall read corrupted scoreboard");
    $display("TB: P1 full/empty stall PASS");

    // P2: wraparound, > 3 x DEPTH words with random idle gaps.
    traffic(0, 3 * DEPTH + 5);
    $display("TB: P2 wraparound PASS");

    // P3: simultaneous randomized traffic.
    traffic(0, 2 * DEPTH);
    $display("TB: P3 simultaneous traffic PASS");

    // P4: backpressure — head + m_valid hold while writer fills to full.
    for (i = 0; i < 4; i = i + 1) push_word(0, $urandom);
    wait_valid(0);
    @(negedge r_clk);                 // m_ready stays 0: stalled reader
    head_snap = f_data(0);
    fork
      begin : bp_writer
        integer k;
        for (k = 0; k < DEPTH - 4; k = k + 1) push_word(0, $urandom);
      end
      begin : bp_hold
        integer k;
        for (k = 0; k < 4 * DEPTH; k = k + 1) begin
          wait_r(1);
          if (f_valid(0) !== 1'b1)
            $fatal(1, "TB: m_valid dropped under backpressure");
          if (f_data(0) !== head_snap)
            $fatal(1, "TB: m_data changed under backpressure");
        end
      end
    join
    if (f_ready(0) !== 1'b0)
      $fatal(1, "TB: writer did not reach full around stalled reader");
    if (f_data(0) !== head_snap)
      $fatal(1, "TB: head lost while full under backpressure");
    drain_all(0);
    $display("TB: P4 backpressure head-hold PASS");

    // P5: queued flush, staggered restart, no phantoms, fresh scoreboard.
    fork
      writer_run(0, 2 * DEPTH);
      reader_run(0, DEPTH);
    join
    do_flush(0);
    restart_idle_check(0);
    traffic(0, 2 * DEPTH);
    $display("TB: P5 queued flush/restart PASS");

    // P6: alt DATA_W=8 / DEPTH=4 instance — tight wrap, stalls, flush.
    sel = 1;
    fill_exact(1, SMALL);
    @(negedge w_clk);
    drv_s(1, 1'b1, 24'h0000A5);
    wait_w(2);                        // poison while full: ignored
    @(negedge w_clk);
    drv_s(1, 1'b0, {DATA_W{1'b0}});
    if (q_count() != SMALL)
      $fatal(1, "TB: alt full-stall write corrupted scoreboard");
    drain_all(1);
    traffic(1, 3 * SMALL + 3);
    fork
      writer_run(1, 2 * SMALL);
      reader_run(1, SMALL);
    join
    do_flush(1);
    restart_idle_check(1);
    traffic(1, 2 * SMALL);
    sel = 0;
    $display("TB: P6 DATA_W=8 DEPTH=4 instance PASS");

    // P7: queued LOCAL RESET with aggressive valid/ready, fresh restart.
    fork
      writer_run(0, 2 * DEPTH);
      reader_run(0, DEPTH);
    join
    do_reset();                       // suppression assertions run throughout
    restart_idle_check(0);
    traffic(0, DEPTH);
    $display("TB: P7 queued reset/restart PASS");

    // Final idle: no phantom activity on either instance.
    mon_en = 1'b0;
    wait_w(10);
    wait_r(10);
    if (f_ready(0) !== 1'b1 || f_valid(0) !== 1'b0 ||
        f_ready(1) !== 1'b1 || f_valid(1) !== 1'b0)
      $fatal(1, "TB: flags wrong in final idle");
    if (total_w != total_r + discarded)
      $fatal(1, "TB: totals mismatch writes=%0d reads=%0d discarded=%0d",
             total_w, total_r, discarded);
    $display("CDC_STREAM_TEST_PASS writes=%0d reads=%0d discarded=%0d",
             total_w, total_r, discarded);
    $finish;
  end
endmodule
`default_nettype wire
