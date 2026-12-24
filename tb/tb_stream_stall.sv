// =============================================================================
// tb/tb_stream_stall.sv — Task 40 (eco/BACKLOG.adoc Area 7): stream
// backpressure through clock pauses for rtl/cdc_stream (ready/valid adapter
// around rtl/cdc_fifo, both instantiated UNCHANGED).
//
// Usage (from repository root):
//   iverilog -g2012 -s tb_stream_stall -o stream_stall.vvp \
//       rtl/cdc_fifo.sv rtl/cdc_stream.sv tb/tb_stream_stall.sv
//   vvp stream_stall.vvp [+rd_period=<ns>] [+rd_phase=<ns>] [+seed=<n>]
//   tb/test_stream_stall.py wraps exactly this flow in a temporary directory.
//
// Plusargs (all optional, same convention as tb/tb_cdc_stream.sv):
//   +rd_period=<int ns>  read-clock period (default 10 = equal-rate clocks).
//   +rd_phase=<int ns>   read-clock start offset (default 3, mesochronous).
//   +seed=<int>          $urandom seed for gap/pacing randomization.
//
// Clock pause model: each clock toggles only while its run flag is 1.
// A pause clears the run flag AT A NEGEDGE, so the clock is held LOW with
// no glitch; resume re-enables toggling (first new edge is a clean posedge).
// Reset and flush ALWAYS run with both clocks running (inherited contract).
//
// Checks (phases P1..P8, all with tagged samples {8'hA7, phase[3:0],
// seq[11:0]} and an ordered scoreboard):
//   P1 sustained sink stall: fill to DEPTH with m_ready == 0, s_ready must
//      drop exactly on the DEPTH-th word; held s_valid + poison word while
//      full transfers nothing (source hold); head data checked EVERY r_clk
//      cycle while stalled; ordered lossless drain afterwards.
//   P2 reader-clock pause under sustained stall: writer keeps attempting
//      writes while full; m_valid/m_data must stay frozen (sampled on
//      w_clk edges); resume, head intact, ordered lossless drain.
//   P3 reader-clock pause during normal flowing traffic: writer continues
//      to full around the paused reader; frozen head; resume; all words
//      returned in order, none lost.
//   P4 writer-clock pause during normal flowing traffic: reader drains to
//      empty, no phantom m_valid while the write clock is stopped; frozen
//      s_ready; resume; remaining words returned in order.
//   P5 resumed throughput: N back-to-back tagged words with s_valid and
//      m_ready held; wall-time for the N source transfers bounded by
//      N * max(clock periods) + margin (steady-state 1 word/slower-clock).
//   P6 wraparound: > 3 x DEPTH words, randomized gaps, concurrent traffic.
//   P7 queued coordinated flush (both clocks running, staggered write-first
//      release, idle phantom check, fresh scoreboard).
//   P8 queued local reset (both clocks running, aggressive valid/ready,
//      staggered write-first release, fresh scoreboard).
//
// Always-on assertions: s_ready == 0 during local write reset/flush,
// m_valid == 0 during local read reset/flush; m_valid may not retract
// without a transfer (monitored windows); m_valid with empty scoreboard is
// a phantom fatal; head data must equal the scoreboard head every valid
// read cycle. Coverage counters: stall cycles, source-hold cycles, head
// checks, valid-hold checks, pause-window checks, pause events, totals.
//
// Errors call $fatal (nonzero vvp exit). A global watchdog $fatal fires on
// any hang. Success prints the marker line:
//   STREAM_STALL_TEST_PASS writes=<n> reads=<n> discarded=<n> ...
// which tb/test_stream_stall.py requires in stdout together with exit 0.
//
// # ASSUMPTION: write clock period 10 ns is a simulation convenience; the
//   repo fixes no TB clock for this module (tb_cdc_fifo.sv uses 10 ns).
// # ASSUMPTION: default read period 10 ns / phase 3 ns exercise the
//   equal-rate mesochronous case; the Python wrapper sweeps 7/10/17 ns.
// # ASSUMPTION: tag byte 8'hA7 and the {tag, phase[3:0], seq[11:0]} sample
//   layout are bench choices; no repo value fixes a sample tag format.
// # ASSUMPTION: pause windows (4*DEPTH write cycles etc.) and the 32-word
//   pre-pause traffic budget are bench pacing choices, not RTL contracts.
// # ASSUMPTION: throughput bound N*max(period) + 16*max(period) ns allows
//   synchronizer fill latency and flag-update lag; no repo throughput
//   contract exists for this adapter.
// # ASSUMPTION: watchdog 10 ms sim time is far beyond any phase budget;
//   it exists only to convert a hang into a fatal error.
// # ASSUMPTION: flush/reset hold = max(8, ...) write cycles guarantees
//   >= 2 slower-clock edges for rd_period <= 20 ns (wrapper sweeps 7/17).
//
// Limitations:
//   * Zero-delay RTL simulation: functional ordering/flags/data only, NOT
//     metastability, bus skew or RDC effects (Area 7 physical signoff).
//   * Clock pause here is an ideal gated clock; real clock-gating cells,
//     pause/resume timing and reset-bridge behavior are unverified.
//   * Simulation cannot establish hardware signoff.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_stream_stall;
  localparam integer DATA_W  = 24;
  localparam integer DEPTH   = 16;
  localparam integer WCLK_NS = 10;
  localparam integer THR_N   = 64;   // # ASSUMPTION: throughput burst length

  integer rd_period = 10;
  integer rd_phase  = 3;
  integer seed      = 40;            // # ASSUMPTION: default seed (task 40)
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
    $display("TB: rd_period=%0d ns rd_phase=%0d ns seed=%0d",
             rd_period, rd_phase, seed);
    void'($urandom(seed));
    rd_half = rd_period / 2.0;
  end

  // ---- gated clocks: toggle only while run flag set -----------------------
  reg w_clk = 1'b0;
  reg w_run = 1'b1;
  always #(WCLK_NS / 2.0) if (w_run) w_clk = ~w_clk;

  reg r_clk = 1'b0;
  reg r_run = 1'b1;
  initial begin
    wait (rd_half > 0.0);
    #(rd_phase);
    forever #(rd_half) if (r_run) r_clk = ~r_clk;
  end

  // ---- DUT ------------------------------------------------------------------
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

  // ---- tagged sample generator ----------------------------------------------
  // # ASSUMPTION: {8'hA7, phase[3:0], seq[11:0]} tag layout (bench choice).
  integer seq = 0;
  function automatic reg [DATA_W-1:0] tag_word(input integer ph);
    reg [DATA_W-1:0] w;
    begin
      w = {8'hA7, ph[3:0], seq[11:0]};
      tag_word = w;
      seq = seq + 1;
    end
  endfunction

  // ---- ordered scoreboard -----------------------------------------------------
  reg [DATA_W-1:0] exp_q [0:4095];
  integer q_head = 0, q_tail = 0;
  integer total_w = 0, total_r = 0, discarded = 0;
  reg     mon_en = 1'b0;

  // coverage counters
  integer cov_stall = 0, cov_src_hold = 0, cov_head = 0, cov_vhold = 0;
  integer cov_pause_checks = 0, cov_rpause = 0, cov_wpause = 0;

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

  // ---- cycle helpers -----------------------------------------------------------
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

  // ---- always-on suppression assertions (every local edge) ----------------------
  always @(posedge w_clk) begin
    if ((!w_rst_n || w_flush) && s_ready !== 1'b0)
      $fatal(1, "TB: s_ready active during local write reset/flush");
  end

  always @(posedge r_clk) begin
    if ((!r_rst_n || r_flush) && m_valid !== 1'b0)
      $fatal(1, "TB: m_valid active during local read reset/flush");
  end

  // ---- monitors: sample pre-edge stimulus/flags (NBA-safe) -----------------------
  always @(posedge w_clk) begin
    if (mon_en) begin
      if (s_valid && !s_ready) cov_src_hold = cov_src_hold + 1;
      if (s_valid && s_ready) begin
        q_push(s_data);
        total_w = total_w + 1;
      end
    end
  end

  reg prev_valid = 1'b0, prev_xfer = 1'b0;
  always @(posedge r_clk) begin
    if (mon_en) begin
      if (m_valid && !m_ready) cov_stall = cov_stall + 1;
      if (m_valid) begin
        if (q_count() == 0)
          $fatal(1, "TB: m_valid with empty scoreboard (phantom data)");
        if (m_data !== q_front())
          $fatal(1, "TB: head mismatch: got %h expected %h", m_data, q_front());
        cov_head = cov_head + 1;
      end
      // m_valid must not retract without a transfer (no reset/flush here:
      // mon_en is 0 across those windows).
      if (prev_valid && !prev_xfer) begin
        if (!m_valid)
          $fatal(1, "TB: m_valid retracted without a transfer");
        cov_vhold = cov_vhold + 1;
      end
      if (m_valid && m_ready) begin
        q_pop();
        total_r = total_r + 1;
      end
      prev_valid = m_valid;
      prev_xfer  = m_valid && m_ready;
    end else begin
      prev_valid = 1'b0;
      prev_xfer  = 1'b0;
    end
  end

  // ---- watchdog -------------------------------------------------------------------
  initial begin
    #10000000;   // # ASSUMPTION: 10 ms sim-time watchdog (hang guard only)
    $fatal(1, "TB: global watchdog timeout (bench stalled)");
  end

  // ---- clock pause / resume (glitch-free: pause at negedge, clock held low) --------
  task automatic pause_reader;
    begin
      @(negedge r_clk);
      r_run = 1'b0;
      cov_rpause = cov_rpause + 1;
      #(2 * WCLK_NS);
      if (r_clk !== 1'b0)
        $fatal(1, "TB: r_clk not held low during reader pause");
    end
  endtask

  task automatic resume_reader;
    begin
      r_run = 1'b1;
      @(posedge r_clk);
    end
  endtask

  task automatic pause_writer;
    begin
      @(negedge w_clk);
      w_run = 1'b0;
      cov_wpause = cov_wpause + 1;
      #(2 * rd_period);
      if (w_clk !== 1'b0)
        $fatal(1, "TB: w_clk not held low during writer pause");
    end
  endtask

  task automatic resume_writer;
    begin
      w_run = 1'b1;
      @(posedge w_clk);
    end
  endtask

  task automatic ensure_clocks_running;
    begin
      w_run = 1'b1;
      r_run = 1'b1;
      wait_w(2);
      wait_r(2);
    end
  endtask

  // ---- frozen-output checks across a pause window (sampled on the OTHER clock) ----
  task automatic check_frozen_reader(input integer cycles,
                                     input reg exp_valid,
                                     input reg [DATA_W-1:0] exp_data);
    integer k;
    begin
      for (k = 0; k < cycles; k = k + 1) begin
        wait_w(1);
        if (r_clk !== 1'b0)
          $fatal(1, "TB: r_clk toggled while reader paused");
        if (m_valid !== exp_valid)
          $fatal(1, "TB: m_valid changed while reader clock paused");
        if (exp_valid && m_data !== exp_data)
          $fatal(1, "TB: m_data changed while reader clock paused");
        cov_pause_checks = cov_pause_checks + 1;
      end
    end
  endtask

  task automatic check_frozen_writer(input integer cycles, input reg exp_ready);
    integer k;
    begin
      for (k = 0; k < cycles; k = k + 1) begin
        wait_r(1);
        if (w_clk !== 1'b0)
          $fatal(1, "TB: w_clk toggled while writer paused");
        if (s_ready !== exp_ready)
          $fatal(1, "TB: s_ready changed while writer clock paused");
        if (m_valid !== 1'b0)
          $fatal(1, "TB: phantom m_valid while writer paused and drained");
        if (q_count() != 0)
          $fatal(1, "TB: scoreboard residue while writer paused and drained");
        cov_pause_checks = cov_pause_checks + 1;
      end
    end
  endtask

  // ---- reset: both clocks running, aggressive valid/ready, staggered release -------
  task automatic do_reset;
    integer hold;
    begin
      ensure_clocks_running();
      mon_en = 1'b0;
      fork
        begin @(negedge w_clk); w_rst_n = 1'b0; end
        begin @(negedge r_clk); r_rst_n = 1'b0; end
      join
      // Aggressive far-side requests DURING reset: suppression assertions
      // must see s_ready == 0 and m_valid == 0 throughout.
      @(negedge w_clk);
      s_valid = 1'b1; s_data = 24'hDEADBE;
      @(negedge r_clk);
      m_ready = 1'b1;
      w_flush = 1'b0; r_flush = 1'b0;
      // # ASSUMPTION: hold >= 2 slower-clock edges for rd_period <= 20 ns.
      hold = (rd_period > WCLK_NS) ? (2 * rd_period / WCLK_NS + 4) : 8;
      wait_w(hold);
      @(negedge w_clk);
      s_valid = 1'b0; s_data = {DATA_W{1'b0}};
      @(negedge r_clk);
      m_ready = 1'b0;
      @(negedge w_clk);
      w_rst_n = 1'b1;                 // write domain releases first
      wait_w(2);
      @(negedge r_clk);
      r_rst_n = 1'b1;
      wait_w(4);
      wait_r(4);
      discarded = discarded + q_count();
      q_clear();
      if (s_ready !== 1'b1)
        $fatal(1, "TB: s_ready not asserted after reset (FIFO not full)");
      if (m_valid !== 1'b0)
        $fatal(1, "TB: m_valid asserted after reset (FIFO not empty)");
      mon_en = 1'b1;
    end
  endtask

  // ---- single-word drivers -----------------------------------------------------------
  task automatic push_word(input reg [DATA_W-1:0] v);
    begin
      @(negedge w_clk);
      while (!s_ready) @(negedge w_clk);
      s_valid = 1'b1; s_data = v;
      @(posedge w_clk);               // accept edge (monitor samples pre-edge)
      @(negedge w_clk);
      s_valid = 1'b0; s_data = {DATA_W{1'b0}};
    end
  endtask

  task automatic pop_word;
    begin
      @(negedge r_clk);
      if (m_valid !== 1'b1)
        $fatal(1, "TB: pop_word while m_valid low");
      m_ready = 1'b1;
      @(posedge r_clk);               // pop edge (monitor checks head pre-edge)
      @(negedge r_clk);
      m_ready = 1'b0;
    end
  endtask

  task automatic wait_valid;
    integer guard;
    begin
      guard = 0;
      while (m_valid !== 1'b1) begin
        wait_r(1);
        guard = guard + 1;
        if (guard > 4000) $fatal(1, "TB: wait_valid timeout");
      end
    end
  endtask

  task automatic wait_empty;
    integer guard;
    begin
      guard = 0;
      while (m_valid !== 1'b0) begin
        wait_r(1);
        guard = guard + 1;
        if (guard > 4000) $fatal(1, "TB: wait_empty timeout");
      end
    end
  endtask

  task automatic drain_all;
    integer guard;
    begin
      guard = 0;
      while (m_valid !== 1'b0) begin
        pop_word();
        guard = guard + 1;
        if (guard > 4096) $fatal(1, "TB: drain_all never reached empty");
      end
      if (q_count() != 0)
        $fatal(1, "TB: scoreboard not empty after drain (%0d left)", q_count());
    end
  endtask

  // ---- tagged traffic ------------------------------------------------------------------
  task automatic writer_run(input integer n, input integer ph);
    integer k, g;
    begin
      for (k = 0; k < n; k = k + 1) begin
        push_word(tag_word(ph));
        g = $urandom_range(0, 2);
        wait_w(g);
      end
    end
  endtask

  task automatic reader_run(input integer n);
    integer k, g;
    begin
      for (k = 0; k < n; k = k + 1) begin
        wait_valid();
        pop_word();
        g = $urandom_range(0, 3);
        wait_r(g);
      end
    end
  endtask

  task automatic traffic(input integer n, input integer ph);
    begin
      fork
        writer_run(n, ph);
        reader_run(n);
      join
      wait_empty();
      wait_w(4);
      wait_r(4);
      if (q_count() != 0)
        $fatal(1, "TB: traffic scoreboard residue %0d", q_count());
      if (s_ready !== 1'b1)
        $fatal(1, "TB: s_ready low after traffic drain (full set)");
    end
  endtask

  // ---- coordinated flush: both clocks running, staggered write-first release ----------
  task automatic do_flush;
    integer hold;
    begin
      ensure_clocks_running();        // contract: BOTH clocks must run
      // External quiescence per the inherited contract.
      @(negedge w_clk);
      s_valid = 1'b0; s_data = {DATA_W{1'b0}};
      @(negedge r_clk);
      m_ready = 1'b0;
      wait_w(2);
      wait_r(2);
      mon_en = 1'b0;                  // flush window: flags transient by design
      fork
        begin @(negedge w_clk); w_flush = 1'b1; end
        begin @(negedge r_clk); r_flush = 1'b1; end
      join
      // # ASSUMPTION: hold >= 2 slower-clock edges for rd_period <= 20 ns.
      hold = (4 * rd_period / WCLK_NS);
      if (hold < 8) hold = 8;
      wait_w(hold);                   // suppression assertions check every edge
      @(negedge w_clk);
      w_flush = 1'b0;                 // WRITE domain releases first
      wait_w(2);
      wait_r(3);                      // w_gray = 0 reaches rq2 before r release
      @(negedge r_clk);
      r_flush = 1'b0;
      wait_w(2);
      wait_r(2);
      discarded = discarded + q_count();
      q_clear();                      // stored + in-flight words discarded
      if (s_ready !== 1'b1 || m_valid !== 1'b0)
        $fatal(1, "TB: flags wrong after flush release");
      mon_en = 1'b1;
    end
  endtask

  task automatic restart_idle_check;
    integer k;
    begin
      for (k = 0; k < 24; k = k + 1) begin
        wait_w(1);
        if (m_valid !== 1'b0)
          $fatal(1, "TB: phantom m_valid after restart (cycle %0d)", k);
        if (s_ready !== 1'b1)
          $fatal(1, "TB: s_ready low after restart (phantom full)");
        if (q_count() != 0)
          $fatal(1, "TB: phantom scoreboard entry after restart");
      end
      wait_r(8);
      if (m_valid !== 1'b0)
        $fatal(1, "TB: phantom m_valid after restart (read idle)");
    end
  endtask

  // ---- main sequence ---------------------------------------------------------------------
  integer i, k, phase_reads, maxp, budget_ns, t0, t1;
  reg [DATA_W-1:0] head_snap, poison;

  initial begin
    do_reset();

    // P1: sustained sink stall — tagged fill to full, source hold, drain.
    @(negedge r_clk);
    m_ready = 1'b0;                   // sustained stall throughout the fill
    for (i = 0; i < DEPTH; i = i + 1) begin
      push_word(tag_word(1));
      if (i == DEPTH - 1) begin
        if (s_ready !== 1'b0)
          $fatal(1, "TB: s_ready still high on last fill word (not full)");
      end else begin
        if (s_ready !== 1'b1)
          $fatal(1, "TB: s_ready dropped early at word %0d", i);
      end
    end
    if (q_count() != DEPTH)
      $fatal(1, "TB: fill scoreboard count %0d != %0d", q_count(), DEPTH);
    wait_valid();
    @(negedge r_clk);
    head_snap = m_data;
    // Source hold: s_valid held with a poison word while full -> no transfer.
    @(negedge w_clk);
    poison = ~q_front();
    s_valid = 1'b1; s_data = poison;
    wait_w(4);
    if (q_count() != DEPTH)
      $fatal(1, "TB: full-stall write corrupted scoreboard");
    @(negedge w_clk);
    s_valid = 1'b0; s_data = {DATA_W{1'b0}};
    // Head stability while stalled (monitor checks every r_clk cycle).
    for (i = 0; i < 2 * DEPTH; i = i + 1) begin
      wait_r(1);
      if (m_valid !== 1'b1)
        $fatal(1, "TB: m_valid dropped under sustained stall");
      if (m_data !== head_snap)
        $fatal(1, "TB: m_data changed under sustained stall");
    end
    // Ordered lossless drain.
    @(negedge r_clk);
    m_ready = 1'b1;
    drain_all();
    @(negedge r_clk);
    m_ready = 1'b0;
    $display("TB: P1 stall fill / source hold / drain PASS");

    // P2: reader-clock pause under sustained stall, then resume and drain.
    for (i = 0; i < DEPTH; i = i + 1) push_word(tag_word(2));
    if (s_ready !== 1'b0)
      $fatal(1, "TB: P2 fill did not reach full");
    wait_valid();
    @(negedge r_clk);
    head_snap = m_data;
    pause_reader();
    // Writer keeps attempting writes while full and reader clock stopped.
    @(negedge w_clk);
    s_valid = 1'b1; s_data = ~q_front();
    check_frozen_reader(4 * DEPTH, 1'b1, head_snap);
    if (q_count() != DEPTH)
      $fatal(1, "TB: write accepted while full during reader pause");
    @(negedge w_clk);
    s_valid = 1'b0; s_data = {DATA_W{1'b0}};
    resume_reader();
    wait_r(4);
    if (m_valid !== 1'b1 || m_data !== head_snap)
      $fatal(1, "TB: head lost across reader pause/resume");
    @(negedge r_clk);
    m_ready = 1'b1;
    drain_all();
    @(negedge r_clk);
    m_ready = 1'b0;
    $display("TB: P2 reader pause under stall PASS");

    // P3: reader-clock pause during normal flowing traffic.
    fork
      begin : p3_writer
        writer_run(3 * DEPTH, 3);
      end
      begin : p3_reader
        integer j;
        reg [DATA_W-1:0] snap;
        for (j = 0; j < DEPTH / 2; j = j + 1) begin
          wait_valid();
          pop_word();
        end
        wait_valid();
        @(negedge r_clk);
        snap = m_data;
        pause_reader();
        // Writer continues around the paused reader until full.
        wait_w(4 * DEPTH);
        if (s_ready !== 1'b0)
          $fatal(1, "TB: writer did not reach full during reader pause");
        check_frozen_reader(2 * DEPTH, 1'b1, snap);
        resume_reader();
        reader_run(3 * DEPTH - DEPTH / 2);
      end
    join
    wait_empty();
    wait_w(4);
    wait_r(4);
    if (q_count() != 0)
      $fatal(1, "TB: P3 scoreboard residue %0d", q_count());
    $display("TB: P3 reader pause during traffic PASS");

    // P4: writer-clock pause during normal flowing traffic.
    fork
      begin : p4_writer
        writer_run(3 * DEPTH, 4);
      end
      begin : p4_reader
        integer j, reads_before;
        reads_before = total_r;
        for (j = 0; j < DEPTH / 2; j = j + 1) begin
          wait_valid();
          pop_word();
        end
        pause_writer();
        // Reader drains to empty while the write clock is stopped.
        drain_all();
        check_frozen_writer(2 * DEPTH, 1'b1);
        resume_writer();
        phase_reads = total_r - reads_before;
        reader_run(3 * DEPTH - phase_reads);
      end
    join
    wait_empty();
    wait_w(4);
    wait_r(4);
    if (q_count() != 0)
      $fatal(1, "TB: P4 scoreboard residue %0d", q_count());
    $display("TB: P4 writer pause during traffic PASS");

    // P5: resumed throughput — back-to-back tagged burst, bounded wall time.
    // # ASSUMPTION: bound = N*max(period) + 16*max(period) ns (sync fill +
    //   flag lag margin); steady state is 1 word per slower-clock cycle.
    maxp = (rd_period > WCLK_NS) ? rd_period : WCLK_NS;
    budget_ns = THR_N * maxp + 16 * maxp;
    fork
      begin : p5_writer
        integer j;
        @(negedge w_clk);
        s_valid = 1'b1; s_data = tag_word(5);
        j = 0;
        while (j < THR_N) begin
          @(posedge w_clk);
          if (s_ready) begin
            j = j + 1;
            @(negedge w_clk);
            if (j < THR_N) s_data = tag_word(5);
            else begin s_valid = 1'b0; s_data = {DATA_W{1'b0}}; end
          end
        end
      end
      begin : p5_reader
        integer j;
        @(negedge r_clk);
        m_ready = 1'b1;
        wait_valid();
        @(posedge r_clk);             // first source transfer edge
        t0 = $time;
        for (j = 1; j < THR_N; j = j + 1) begin
          wait_valid();
          @(posedge r_clk);
        end
        t1 = $time;
        @(negedge r_clk);
        m_ready = 1'b0;
      end
    join
    if ((t1 - t0) > budget_ns)
      $fatal(1, "TB: resumed throughput too slow: %0d ns for %0d words (budget %0d ns)",
             t1 - t0, THR_N, budget_ns);
    wait_empty();
    wait_w(4);
    wait_r(4);
    if (q_count() != 0)
      $fatal(1, "TB: P5 scoreboard residue %0d", q_count());
    $display("TB: P5 resumed throughput PASS (%0d ns / %0d words)", t1 - t0, THR_N);

    // P6: wraparound with randomized gaps.
    traffic(3 * DEPTH + 5, 6);
    $display("TB: P6 wraparound PASS");

    // P7: queued coordinated flush (both clocks running), fresh restart.
    fork
      writer_run(2 * DEPTH, 7);
      reader_run(DEPTH);
    join
    do_flush();
    restart_idle_check();
    traffic(2 * DEPTH, 8);
    $display("TB: P7 queued flush / restart PASS");

    // P8: queued local reset (both clocks running), fresh restart.
    fork
      writer_run(2 * DEPTH, 9);
      reader_run(DEPTH);
    join
    do_reset();
    restart_idle_check();
    traffic(DEPTH, 10);
    $display("TB: P8 queued reset / restart PASS");

    // Final idle + accounting.
    mon_en = 1'b0;
    wait_w(10);
    wait_r(10);
    if (s_ready !== 1'b1 || m_valid !== 1'b0)
      $fatal(1, "TB: flags wrong in final idle");
    if (total_w != total_r + discarded)
      $fatal(1, "TB: totals mismatch writes=%0d reads=%0d discarded=%0d",
             total_w, total_r, discarded);
    if (cov_stall == 0 || cov_src_hold == 0 || cov_head == 0 ||
        cov_vhold == 0 || cov_pause_checks == 0 ||
        cov_rpause < 2 || cov_wpause < 1)
      $fatal(1, "TB: coverage holes stall=%0d src_hold=%0d head=%0d vhold=%0d pause_chk=%0d rpause=%0d wpause=%0d",
             cov_stall, cov_src_hold, cov_head, cov_vhold,
             cov_pause_checks, cov_rpause, cov_wpause);
    $display("STREAM_STALL_TEST_PASS writes=%0d reads=%0d discarded=%0d stall_cycles=%0d src_hold_cycles=%0d head_checks=%0d vhold_checks=%0d pause_checks=%0d rpauses=%0d wpauses=%0d",
             total_w, total_r, discarded, cov_stall, cov_src_hold,
             cov_head, cov_vhold, cov_pause_checks, cov_rpause, cov_wpause);
    $finish;
  end
endmodule
`default_nettype wire
