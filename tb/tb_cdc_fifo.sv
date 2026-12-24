// =============================================================================
// tb/tb_cdc_fifo.sv — Task 33: standalone self-checking bench for rtl/cdc_fifo.
//
// Usage (from repository root):
//   iverilog -g2012 -s tb_cdc_fifo -o cdc_fifo.vvp rtl/cdc_fifo.sv tb/tb_cdc_fifo.sv
//   vvp cdc_fifo.vvp [+rd_period=<ns>] [+rd_phase=<ns>] [+seed=<n>]
//   tb/test_cdc_fifo.py wraps exactly this flow in a temporary directory.
//
// Plusargs (all optional):
//   +rd_period=<int ns>  read-clock period (default 10 = equal-rate clocks).
//                        < 10 -> faster destination, > 10 -> slower destination.
//   +rd_phase=<int ns>   read-clock start offset (default 3, mesochronous offset).
//   +seed=<int>          $urandom seed for gap/pacing randomization.
//
// Checks (all phases, both DUT instances):
//   * Scoreboard: every accepted write is pushed to an expected queue; every
//     accepted pop must return the queue head (order + data integrity).
//   * Wraparound: > 3 x DEPTH words through DEPTH=16 and DEPTH=4 instances.
//   * Simultaneous traffic: independent randomized writer/reader processes.
//   * Full protection: write attempts while full are ignored (poison word
//     never appears later); empty protection: pops while empty are ignored.
//   * Backpressure: r_data holds the head word while r_en == 0, including
//     while the writer fills the FIFO to full around the stalled reader.
//   * Mid-transfer flush: coordinated flush with both clocks running,
//     staggered release (write domain first), then an idle window asserting
//     NO phantom transfers, then fresh traffic with a fresh scoreboard.
//   * Reset outputs/flags checked after every reset and flush.
//
// Errors call $fatal (nonzero vvp exit). A global watchdog $fatal fires if
// the bench ever stalls. Success prints the marker line:
//   CDC_FIFO_TEST_PASS writes=<n> reads=<n>
// which tb/test_cdc_fifo.py requires in stdout together with exit code 0.
//
// # ASSUMPTION: write clock period 10 ns is a simulation convenience; the repo
//   fixes no TB clock for this module (hb96k TB uses 10 ns similarly).
// # ASSUMPTION: default read period 10 ns / phase offset 3 ns exercise the
//   equal-rate mesochronous case; faster/slower destinations are swept by the
//   Python wrapper via +rd_period (7 ns and 17 ns).
// # ASSUMPTION: watchdog 5 ms sim time is far beyond any phase budget below;
//   it exists only to convert a hang into a fatal error.
// # ASSUMPTION: flush hold = max(8, 4*rd_period/10) write cycles guarantees
//   >= 2 slower-clock edges for rd_period <= 20 ns (wrapper sweeps 7/10/17).
//
// Limitations:
//   * Zero-delay RTL simulation: synchronizers are exercised functionally
//     (pointer ordering, flags, data), NOT metastability or bus-skew effects;
//     those belong to the Area 7 physical signoff documented in cdc_fifo.sv.
//   * Illegal-dimension rejection cannot be tested in this same simulation
//     ($fatal at time 0 would kill the bench); tb/test_cdc_fifo.py compiles
//     separate wrapper tops for that check.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_cdc_fifo;
  localparam integer DATA_W = 24;
  localparam integer DEPTH  = 16;
  localparam integer SMALL  = 4;
  localparam integer WCLK_NS = 10;

  integer rd_period = 10;
  integer rd_phase  = 3;
  integer seed      = 33;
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

  // ---- DUT signals ----------------------------------------------------------
  reg               w_rst_n = 1'b0, r_rst_n = 1'b0;
  reg               w_flush = 1'b0, r_flush = 1'b0;
  reg               w_en = 1'b0, r_en = 1'b0;
  reg  [DATA_W-1:0] w_data = {DATA_W{1'b0}};
  wire              w_full, r_empty;
  wire [DATA_W-1:0] r_data;

  reg               s_w_flush = 1'b0, s_r_flush = 1'b0;
  reg               s_w_en = 1'b0, s_r_en = 1'b0;
  reg  [DATA_W-1:0] s_w_data = {DATA_W{1'b0}};
  wire              s_w_full, s_r_empty;
  wire [DATA_W-1:0] s_r_data;

  cdc_fifo #(.DATA_W(DATA_W), .DEPTH(DEPTH)) u_dut (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(w_flush),
      .w_en(w_en), .w_data(w_data), .w_full(w_full),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(r_flush),
      .r_en(r_en), .r_data(r_data), .r_empty(r_empty));

  cdc_fifo #(.DATA_W(DATA_W), .DEPTH(SMALL)) u_small (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(s_w_flush),
      .w_en(s_w_en), .w_data(s_w_data), .w_full(s_w_full),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(s_r_flush),
      .r_en(s_r_en), .r_data(s_r_data), .r_empty(s_r_empty));

  // ---- scoreboard -----------------------------------------------------------
  reg [DATA_W-1:0] exp_q [0:4095];
  integer q_head = 0, q_tail = 0;
  integer discarded = 0, total_w = 0, total_r = 0;
  integer sel = 0;                  // 0 = u_dut (DEPTH 16), 1 = u_small (4)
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

  // ---- DUT accessors (selected instance) -------------------------------------
  function automatic reg f_full;
    input integer s;
    f_full = (s == 0) ? w_full : s_w_full;
  endfunction

  function automatic reg f_empty;
    input integer s;
    f_empty = (s == 0) ? r_empty : s_r_empty;
  endfunction

  function automatic reg [DATA_W-1:0] f_data;
    input integer s;
    f_data = (s == 0) ? r_data : s_r_data;
  endfunction

  task automatic drv_w(input integer s, input reg en, input reg [DATA_W-1:0] d);
    begin
      if (s == 0) begin w_en = en; w_data = d; end
      else begin s_w_en = en; s_w_data = d; end
    end
  endtask

  task automatic drv_r(input integer s, input reg en);
    begin
      if (s == 0) r_en = en;
      else s_r_en = en;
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

  // ---- monitors: sample pre-edge stimulus/flags (NBA-safe) --------------------
  always @(posedge w_clk) begin
    if (mon_en) begin
      if (sel == 0) begin
        if (w_en && !w_full) begin
          q_push(w_data);
          total_w = total_w + 1;
        end
      end else begin
        if (s_w_en && !s_w_full) begin
          q_push(s_w_data);
          total_w = total_w + 1;
        end
      end
    end
  end

  always @(posedge r_clk) begin
    if (mon_en) begin
      if (sel == 0) begin
        if (!r_empty) begin
          if (q_count() == 0)
            $fatal(1, "TB: non-empty with empty scoreboard (phantom data)");
          if (r_data !== q_front())
            $fatal(1, "TB: head mismatch: got %h expected %h", r_data, q_front());
        end
        if (r_en && !r_empty) begin
          q_pop();
          total_r = total_r + 1;
        end
      end else begin
        if (!s_r_empty) begin
          if (q_count() == 0)
            $fatal(1, "TB: non-empty with empty scoreboard (small)");
          if (s_r_data !== q_front())
            $fatal(1, "TB: head mismatch (small): got %h expected %h",
                   s_r_data, q_front());
        end
        if (s_r_en && !s_r_empty) begin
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

  // ---- reset: both clocks running, staggered release (write first) --------------
  task automatic do_reset;
    integer hold;
    begin
      mon_en = 1'b0;
      drv_w(0, 1'b0, {DATA_W{1'b0}});
      drv_r(0, 1'b0);
      drv_w(1, 1'b0, {DATA_W{1'b0}});
      drv_r(1, 1'b0);
      w_flush = 1'b0; r_flush = 1'b0;
      s_w_flush = 1'b0; s_r_flush = 1'b0;
      w_rst_n = 1'b0; r_rst_n = 1'b0;
      hold = (rd_period > WCLK_NS) ? (2 * rd_period / WCLK_NS + 4) : 8;
      wait_w(hold);
      @(negedge w_clk);
      w_rst_n = 1'b1;                 // write domain releases first
      wait_w(2);
      @(negedge r_clk);
      r_rst_n = 1'b1;
      wait_w(4);
      wait_r(4);
      q_clear();
      if (w_full !== 1'b0 || s_w_full !== 1'b0)
        $fatal(1, "TB: full not cleared after reset");
      if (r_empty !== 1'b1 || s_r_empty !== 1'b1)
        $fatal(1, "TB: empty not set after reset");
      mon_en = 1'b1;
    end
  endtask

  // ---- single-word drivers --------------------------------------------------------
  task automatic push_word(input integer s, input reg [DATA_W-1:0] v);
    begin
      @(negedge w_clk);
      while (f_full(s)) @(negedge w_clk);
      drv_w(s, 1'b1, v);
      @(posedge w_clk);               // accept edge (monitor samples pre-edge)
      @(negedge w_clk);
      drv_w(s, 1'b0, {DATA_W{1'b0}});
    end
  endtask

  task automatic pop_word(input integer s);
    begin
      @(negedge r_clk);
      if (f_empty(s) !== 1'b0)
        $fatal(1, "TB: pop_word while empty");
      drv_r(s, 1'b1);
      @(posedge r_clk);               // pop edge (monitor checks head pre-edge)
      @(negedge r_clk);
      drv_r(s, 1'b0);
    end
  endtask

  task automatic fill_exact(input integer s, input integer depth);
    integer k;
    reg [DATA_W-1:0] v;
    begin
      for (k = 0; k < depth; k = k + 1) begin
        v = $urandom;
        push_word(s, v);
        if (k == depth - 1) begin
          if (f_full(s) !== 1'b1)
            $fatal(1, "TB: full not asserted on last fill word");
        end else begin
          if (f_full(s) !== 1'b0)
            $fatal(1, "TB: full asserted early at word %0d", k);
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
      while (f_empty(s) !== 1'b1) begin
        pop_word(s);
        guard = guard + 1;
        if (guard > 4096) $fatal(1, "TB: drain_all never reached empty");
      end
      if (q_count() != 0)
        $fatal(1, "TB: scoreboard not empty after drain (%0d left)", q_count());
    end
  endtask

  task automatic wait_empty(input integer s);
    integer guard;
    begin
      guard = 0;
      while (f_empty(s) !== 1'b1) begin
        wait_r(1);
        guard = guard + 1;
        if (guard > 1000) $fatal(1, "TB: wait_empty timeout");
      end
    end
  endtask

  // ---- randomized concurrent traffic ----------------------------------------------
  task automatic writer_run(input integer s, input integer n);
    integer k, g;
    begin
      for (k = 0; k < n; k = k + 1) begin
        push_word(s, $urandom);
        g = $urandom_range(0, 2);
        wait_w(g);
      end
    end
  endtask

  task automatic reader_run(input integer s, input integer n);
    integer k, g, guard;
    begin
      for (k = 0; k < n; k = k + 1) begin
        guard = 0;
        while (f_empty(s) === 1'b1) begin
          wait_r(1);
          guard = guard + 1;
          if (guard > 2000) $fatal(1, "TB: reader_run starved");
        end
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
      if (f_full(s) !== 1'b0)
        $fatal(1, "TB: full set after traffic drain");
    end
  endtask

  // ---- coordinated flush: both clocks running, staggered release -------------------
  task automatic do_flush(input integer s);
    integer hold;
    begin
      drv_w(s, 1'b0, {DATA_W{1'b0}});
      drv_r(s, 1'b0);
      wait_w(2);
      wait_r(2);
      mon_en = 1'b0;                  // flush window: flags transient by design
      @(negedge w_clk);
      if (s == 0) begin w_flush = 1'b1; r_flush = 1'b1; end
      else begin s_w_flush = 1'b1; s_r_flush = 1'b1; end
      hold = (4 * rd_period / WCLK_NS);
      if (hold < 8) hold = 8;         // >= 2 slower-clock edges + margin
      wait_w(hold);
      if (f_full(s) !== 1'b0 || f_empty(s) !== 1'b1)
        $fatal(1, "TB: flags not cleared during flush");
      @(negedge w_clk);
      if (s == 0) w_flush = 1'b0;     // WRITE domain releases first
      else s_w_flush = 1'b0;
      wait_w(2);
      wait_r(3);                      // w_gray = 0 reaches rq2 before r release
      @(negedge r_clk);
      if (s == 0) r_flush = 1'b0;
      else s_r_flush = 1'b0;
      wait_w(2);
      wait_r(2);
      discarded = discarded + q_count();
      q_clear();                      // stored + in-flight words discarded
      if (f_full(s) !== 1'b0 || f_empty(s) !== 1'b1)
        $fatal(1, "TB: flags wrong after flush release");
      mon_en = 1'b1;
    end
  endtask

  task automatic restart_idle_check(input integer s);
    integer k;
    begin
      for (k = 0; k < 24; k = k + 1) begin
        wait_w(1);
        if (f_empty(s) !== 1'b1)
          $fatal(1, "TB: phantom non-empty after restart (cycle %0d)", k);
        if (f_full(s) !== 1'b0)
          $fatal(1, "TB: phantom full after restart");
        if (q_count() != 0)
          $fatal(1, "TB: phantom scoreboard entry after restart");
      end
      wait_r(8);
      if (f_empty(s) !== 1'b1)
        $fatal(1, "TB: phantom non-empty after restart (read idle)");
    end
  endtask

  // ---- main sequence ----------------------------------------------------------------
  integer i;
  reg [DATA_W-1:0] head_snap, poison;

  initial begin
    $display("TB: cdc_fifo bench start (rd_period=%0d ns rd_phase=%0d ns seed=%0d)",
             rd_period, rd_phase, seed);
    do_reset();

    // P1: fill to full, overflow protection, drain, underflow protection.
    sel = 0;
    fill_exact(0, DEPTH);
    @(negedge w_clk);
    poison = ~exp_q[q_head];          // differs from every stored word's head
    drv_w(0, 1'b1, poison);
    wait_w(3);                        // write attempts while full: ignored
    @(negedge w_clk);
    drv_w(0, 1'b0, {DATA_W{1'b0}});
    if (q_count() != DEPTH)
      $fatal(1, "TB: overflow attempt corrupted scoreboard");
    drain_all(0);
    @(negedge r_clk);
    drv_r(0, 1'b1);
    wait_r(3);                        // pop attempts while empty: ignored
    @(negedge r_clk);
    drv_r(0, 1'b0);
    if (q_count() != 0)
      $fatal(1, "TB: underflow attempt corrupted scoreboard");
    $display("TB: P1 full/empty protection PASS");

    // P2: wraparound, > 3 x DEPTH words with random idle gaps.
    traffic(0, 3 * DEPTH + 5);
    $display("TB: P2 wraparound PASS");

    // P3: simultaneous randomized traffic, writer faster than reader.
    traffic(0, 2 * DEPTH);
    $display("TB: P3 simultaneous traffic PASS");

    // P4: backpressure — head holds while reader stalls, writer fills to full.
    for (i = 0; i < 4; i = i + 1) push_word(0, $urandom);
    wait_r(4);
    head_snap = r_data;
    fork
      begin : bp_writer
        integer k;
        for (k = 0; k < DEPTH - 4; k = k + 1) push_word(0, $urandom);
      end
      begin : bp_hold
        integer k;
        for (k = 0; k < 4 * DEPTH; k = k + 1) begin
          wait_r(1);
          if (r_data !== head_snap)
            $fatal(1, "TB: r_data changed under backpressure");
        end
      end
    join
    if (w_full !== 1'b1)
      $fatal(1, "TB: writer did not reach full around stalled reader");
    if (r_data !== head_snap)
      $fatal(1, "TB: head lost while full under backpressure");
    drain_all(0);
    $display("TB: P4 backpressure PASS");

    // P5: mid-transfer flush, staggered restart, no phantom transfers.
    fork
      writer_run(0, 2 * DEPTH);
      reader_run(0, DEPTH);
    join
    do_flush(0);
    restart_idle_check(0);
    traffic(0, 2 * DEPTH);
    $display("TB: P5 flush/restart PASS");

    // P6: small DEPTH=4 instance — tight wraparound, protection, flush.
    sel = 1;
    fill_exact(1, SMALL);
    @(negedge w_clk);
    drv_w(1, 1'b1, 24'hA5A5A5);
    wait_w(2);
    @(negedge w_clk);
    drv_w(1, 1'b0, {DATA_W{1'b0}});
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
    $display("TB: P6 DEPTH=4 instance PASS");

    // Final idle: no phantom activity on either instance.
    mon_en = 1'b0;
    wait_w(10);
    wait_r(10);
    if (w_full !== 1'b0 || r_empty !== 1'b1 ||
        s_w_full !== 1'b0 || s_r_empty !== 1'b1)
      $fatal(1, "TB: flags wrong in final idle");
    if (total_w != total_r + discarded)
      $fatal(1, "TB: totals mismatch writes=%0d reads=%0d discarded=%0d", total_w, total_r, discarded);
    $display("CDC_FIFO_TEST_PASS writes=%0d reads=%0d discarded=%0d", total_w, total_r, discarded);
    $finish;
  end
endmodule
`default_nettype wire
