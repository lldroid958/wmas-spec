// =============================================================================
// tb/tb_fifo_min.sv — Task 41 (eco/BACKLOG.adoc Area 7): minimum-depth FIFO
// boundary sweep for rtl/cdc_fifo.
//
// Usage (from repository root):
//   iverilog -g2012 -s tb_fifo_min -o fifo_min.vvp rtl/cdc_fifo.sv tb/tb_fifo_min.sv
//   vvp fifo_min.vvp
//   tb/test_fifo_min.py wraps exactly this flow in a temporary directory.
//
// Instances (both at the smallest legal depth, DEPTH = 2):
//   u_min1  : DATA_W = 1  (narrow boundary: single-bit words, AW = 1, PW = 2)
//   u_min24 : DATA_W = 24 (TAGGED WIDER instance, repo int24 audio word width)
//
// Sweep (per read-clock ratio 6 / 10 / 16 ns vs 10 ns write clock, per instance):
//   * Repeated full/empty transitions: fill-to-full / drain-to-empty cycles,
//     full asserted exactly on the DEPTH-th accepted write, empty exactly
//     after the last accepted pop.
//   * Rejected operations per contract: writes while full ignored (no pointer
//     movement, no corruption), pops while empty ignored; verified via the
//     independent scoreboard and subsequent clean drains.
//   * Pointer wraps: >= 4 x DEPTH accepted words per instance per ratio, so
//     the wrap bit toggles through multiple full pointer revolutions.
//   * Backpressure: r_data holds the head word while r_en == 0, at occupancy
//     1 and while the writer fills to full around the stalled reader.
//   * Coordinated flush at EACH occupancy 0, 1, 2: both clocks running, both
//     flush inputs held >= 2 slower-clock cycles, staggered release WRITE
//     DOMAIN FIRST, en deasserted throughout; discard accounting, idle window
//     with no phantom transfers, then fresh restart traffic on a fresh queue.
//   * Deterministic simultaneous writer/reader traffic with fixed gap patterns.
//
// Race-free sampling: all stimulus changes on negedges; monitors sample
// stimulus/flags/data in posedge always blocks (pre-NBA values), so the
// scoreboard sees exactly what the DUT samples at each accept edge.
//
// Errors call $fatal (nonzero vvp exit). A global watchdog $fatal fires on
// any stall. Success prints, only after all checks:
//   FIFO_MIN_TEST_PASS writes=<n> reads=<n> discarded=<n> rejw=<n> rejr=<n> flushes=<n>
//
// # ASSUMPTION: write clock period 10 ns is a simulation convenience (matches
//   tb/tb_cdc_fifo.sv); the repo fixes no TB clock for this module.
// # ASSUMPTION: read-clock sweep {6, 10, 16} ns with fixed 3 ns start offset
//   covers faster / equal / slower mesochronous destinations; the repo fixes
//   no CDC bench clock ratio for the minimum-depth case.
// # ASSUMPTION: 8 full/empty cycles per instance per ratio (16 accepted words
//   = 8 x DEPTH) plus 8 traffic words guarantee multiple pointer wraps at
//   DEPTH = 2; no repo requirement fixes the wrap count.
// # ASSUMPTION: deterministic word pattern (idx * 32'h9E3779B9) ^ 32'h5A5A3C3C
//   is a bench-local mixing constant, not a repo value; truncated per width.
// # ASSUMPTION: flush hold = 8 + 2*r_period/10 write cycles guarantees >= 2
//   slower-clock edges for r_period <= 16 ns with margin.
// # ASSUMPTION: watchdog 2 ms sim time is far beyond the total phase budget
//   (~tens of us); it exists only to convert a hang into a fatal error.
// # ASSUMPTION: scoreboard capacity 512 words per instance far exceeds the
//   maximum live occupancy (DEPTH = 2) plus in-flight margin.
//
// Limitations (unverified here, by design):
//   * Zero-delay RTL simulation: no metastability, bus skew or set_max_delay
//     effects; those belong to the Area 7 physical signoff in cdc_fifo.sv.
//   * Illegal-dimension $fatal guards are covered by tb/test_cdc_fifo.py
//     (separate wrapper tops), not re-tested here.
//   * Flush with a stopped clock is outside the documented contract and is
//     not exercised. Simulation cannot establish hardware signoff.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_fifo_min;
  localparam integer DEPTH    = 2;
  localparam integer WCLK_NS  = 10;
  localparam integer NARROW_W = 1;
  localparam integer WIDE_W   = 24;   // tagged wider instance (repo int24)
  localparam integer QCAP     = 512;  // # ASSUMPTION: see header

  // ---- clocks ---------------------------------------------------------------
  reg w_clk = 1'b0;
  always #(WCLK_NS / 2.0) w_clk = ~w_clk;

  integer r_period = 0;
  real    r_half   = 0.0;
  reg     r_clk    = 1'b0;
  initial begin
    wait (r_half > 0.0);
    #(3);                            // # ASSUMPTION: 3 ns mesochronous offset
    forever #(r_half) r_clk = ~r_clk;
  end

  // ---- DUT signals: instance 0 = narrow (1 bit), instance 1 = wide (24 bit) --
  reg               w_rst_n = 1'b0, r_rst_n = 1'b0;

  reg               a_w_flush = 1'b0, a_r_flush = 1'b0;
  reg               a_w_en = 1'b0, a_r_en = 1'b0;
  reg  [NARROW_W-1:0] a_w_data = {NARROW_W{1'b0}};
  wire              a_w_full, a_r_empty;
  wire [NARROW_W-1:0] a_r_data;

  reg               b_w_flush = 1'b0, b_r_flush = 1'b0;
  reg               b_w_en = 1'b0, b_r_en = 1'b0;
  reg  [WIDE_W-1:0] b_w_data = {WIDE_W{1'b0}};
  wire              b_w_full, b_r_empty;
  wire [WIDE_W-1:0] b_r_data;

  cdc_fifo #(.DATA_W(NARROW_W), .DEPTH(DEPTH)) u_min1 (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(a_w_flush),
      .w_en(a_w_en), .w_data(a_w_data), .w_full(a_w_full),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(a_r_flush),
      .r_en(a_r_en), .r_data(a_r_data), .r_empty(a_r_empty));

  cdc_fifo #(.DATA_W(WIDE_W), .DEPTH(DEPTH)) u_min24 (
      .w_clk(w_clk), .w_rst_n(w_rst_n), .w_flush(b_w_flush),
      .w_en(b_w_en), .w_data(b_w_data), .w_full(b_w_full),
      .r_clk(r_clk), .r_rst_n(r_rst_n), .r_flush(b_r_flush),
      .r_en(b_r_en), .r_data(b_r_data), .r_empty(b_r_empty));

  // ---- independent scoreboards (one per instance) ----------------------------
  reg [WIDE_W-1:0] q0 [0:QCAP-1];
  reg [WIDE_W-1:0] q1 [0:QCAP-1];
  integer h0 = 0, t0 = 0, h1 = 0, t1 = 0;
  integer discarded = 0;
  reg     mon_en = 1'b0;

  // coverage counters
  integer cov_w   [0:1];   // accepted writes
  integer cov_r   [0:1];   // accepted pops
  integer cov_rw  [0:1];   // rejected writes (attempted while full)
  integer cov_rr  [0:1];   // rejected reads (attempted while empty)
  integer cov_fl  [0:1];   // coordinated flushes
  integer cov_fev [0:1];   // observed full assertions
  integer cov_eev [0:1];   // observed empty assertions after drain
  integer cov_bp  [0:1];   // backpressure head-hold checks passed

  function automatic integer q_count(input integer s);
    q_count = (s == 0) ? (t0 - h0) : (t1 - h1);
  endfunction

  function automatic reg [WIDE_W-1:0] q_front(input integer s);
    q_front = (s == 0) ? q0[h0] : q1[h1];
  endfunction

  task automatic q_push(input integer s, input reg [WIDE_W-1:0] v);
    begin
      if (q_count(s) >= QCAP) $fatal(1, "TB: scoreboard overflow (inst %0d)", s);
      if (s == 0) begin q0[t0] = v; t0 = t0 + 1; end
      else begin q1[t1] = v; t1 = t1 + 1; end
    end
  endtask

  task automatic q_pop(input integer s);
    begin
      if (q_count(s) <= 0)
        $fatal(1, "TB: phantom pop, scoreboard empty (inst %0d)", s);
      if (s == 0) h0 = h0 + 1; else h1 = h1 + 1;
    end
  endtask

  task automatic q_clear(input integer s);
    begin
      if (s == 0) begin h0 = 0; t0 = 0; end
      else begin h1 = 0; t1 = 0; end
    end
  endtask

  // ---- per-instance accessors -------------------------------------------------
  function automatic reg f_full(input integer s);
    f_full = (s == 0) ? a_w_full : b_w_full;
  endfunction

  function automatic reg f_empty(input integer s);
    f_empty = (s == 0) ? a_r_empty : b_r_empty;
  endfunction

  function automatic reg [WIDE_W-1:0] f_data(input integer s);
    f_data = (s == 0) ? {{(WIDE_W-NARROW_W){1'b0}}, a_r_data} : b_r_data;
  endfunction

  function automatic reg [WIDE_W-1:0] width_mask(input integer s);
    width_mask = (s == 0) ? {{(WIDE_W-NARROW_W){1'b0}}, {NARROW_W{1'b1}}}
                          : {WIDE_W{1'b1}};
  endfunction

  task automatic drv_w(input integer s, input reg en, input reg [WIDE_W-1:0] d);
    begin
      if (s == 0) begin a_w_en = en; a_w_data = d[NARROW_W-1:0]; end
      else begin b_w_en = en; b_w_data = d; end
    end
  endtask

  task automatic drv_r(input integer s, input reg en);
    begin
      if (s == 0) a_r_en = en; else b_r_en = en;
    end
  endtask

  task automatic set_flush(input integer s, input reg v);
    begin
      if (s == 0) begin a_w_flush = v; a_r_flush = v; end
      else begin b_w_flush = v; b_r_flush = v; end
    end
  endtask

  task automatic rel_w_flush(input integer s);
    begin
      if (s == 0) a_w_flush = 1'b0; else b_w_flush = 1'b0;
    end
  endtask

  task automatic rel_r_flush(input integer s);
    begin
      if (s == 0) a_r_flush = 1'b0; else b_r_flush = 1'b0;
    end
  endtask

  // ---- deterministic word pattern ---------------------------------------------
  function automatic reg [WIDE_W-1:0] pattern(input integer idx);
    reg [31:0] x;
    begin
      // # ASSUMPTION: bench-local mixing constants, see header.
      x = (idx * 32'h9E3779B9) ^ 32'h5A5A3C3C;
      pattern = x[WIDE_W-1:0];
    end
  endfunction

  // ---- cycle helpers ------------------------------------------------------------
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

  // ---- monitors: pre-edge sampling, both instances always active ----------------
  always @(posedge w_clk) begin
    if (mon_en) begin
      if (a_w_en && !a_w_full) begin
        q_push(0, {{(WIDE_W-NARROW_W){1'b0}}, a_w_data});
        cov_w[0] = cov_w[0] + 1;
      end
      if (b_w_en && !b_w_full) begin
        q_push(1, b_w_data);
        cov_w[1] = cov_w[1] + 1;
      end
    end
  end

  always @(posedge r_clk) begin
    if (mon_en) begin
      if (!a_r_empty) begin
        if (q_count(0) == 0)
          $fatal(1, "TB: narrow non-empty with empty scoreboard (phantom)");
        if (f_data(0) !== q_front(0))
          $fatal(1, "TB: narrow head mismatch: got %h expected %h",
                 f_data(0), q_front(0));
      end
      if (a_r_en && !a_r_empty) begin
        q_pop(0);
        cov_r[0] = cov_r[0] + 1;
      end
      if (!b_r_empty) begin
        if (q_count(1) == 0)
          $fatal(1, "TB: wide non-empty with empty scoreboard (phantom)");
        if (f_data(1) !== q_front(1))
          $fatal(1, "TB: wide head mismatch: got %h expected %h",
                 f_data(1), q_front(1));
      end
      if (b_r_en && !b_r_empty) begin
        q_pop(1);
        cov_r[1] = cov_r[1] + 1;
      end
    end
  end

  // ---- watchdog -------------------------------------------------------------------
  initial begin
    #2000000;                        // # ASSUMPTION: 2 ms, see header
    $fatal(1, "TB: global watchdog timeout (bench stalled)");
  end

  // ---- reset: both clocks running, hold >= 2 slower cycles, staggered release ------
  task automatic do_reset;
    integer hold, s;
    begin
      mon_en = 1'b0;
      for (s = 0; s < 2; s = s + 1) begin
        drv_w(s, 1'b0, {WIDE_W{1'b0}});
        drv_r(s, 1'b0);
        set_flush(s, 1'b0);
      end
      w_rst_n = 1'b0; r_rst_n = 1'b0;
      hold = 2 * r_period / WCLK_NS + 6;   // >= 2 slower-clock edges + margin
      wait_w(hold);
      @(negedge w_clk);
      w_rst_n = 1'b1;                      // write domain releases first
      wait_w(2);
      @(negedge r_clk);
      r_rst_n = 1'b1;
      wait_w(4);
      wait_r(4);
      q_clear(0); q_clear(1);
      for (s = 0; s < 2; s = s + 1) begin
        if (f_full(s) !== 1'b0)
          $fatal(1, "TB: full not cleared after reset (inst %0d)", s);
        if (f_empty(s) !== 1'b1)
          $fatal(1, "TB: empty not set after reset (inst %0d)", s);
      end
      mon_en = 1'b1;
    end
  endtask

  // ---- single-word drivers (negedge drive, posedge accept, monitor pre-edge) --------
  task automatic push_word(input integer s, input reg [WIDE_W-1:0] v);
    integer guard;
    begin
      @(negedge w_clk);
      guard = 0;
      while (f_full(s)) begin
        @(negedge w_clk);
        guard = guard + 1;
        if (guard > 1000) $fatal(1, "TB: push_word starved (inst %0d)", s);
      end
      drv_w(s, 1'b1, v);
      @(posedge w_clk);                    // accept edge
      @(negedge w_clk);
      drv_w(s, 1'b0, {WIDE_W{1'b0}});
    end
  endtask

  task automatic pop_word(input integer s);
    begin
      @(negedge r_clk);
      if (f_empty(s) !== 1'b0)
        $fatal(1, "TB: pop_word while empty (inst %0d)", s);
      drv_r(s, 1'b1);
      @(posedge r_clk);                    // pop edge (monitor checks head)
      @(negedge r_clk);
      drv_r(s, 1'b0);
    end
  endtask

  task automatic fill_exact(input integer s);
    integer k;
    begin
      for (k = 0; k < DEPTH; k = k + 1) begin
        push_word(s, pattern(cov_w[0] + cov_w[1] + k));
        if (k == DEPTH - 1) begin
          if (f_full(s) !== 1'b1)
            $fatal(1, "TB: full not asserted on last fill word (inst %0d)", s);
          cov_fev[s] = cov_fev[s] + 1;
        end else begin
          if (f_full(s) !== 1'b0)
            $fatal(1, "TB: full asserted early at word %0d (inst %0d)", k, s);
        end
      end
      if (q_count(s) != DEPTH)
        $fatal(1, "TB: fill count %0d != %0d (inst %0d)",
               q_count(s), DEPTH, s);
    end
  endtask

  task automatic drain_all(input integer s);
    integer guard;
    begin
      guard = 0;
      wait_r(4); // Allow the final write pointer to propagate.
      while (f_empty(s) !== 1'b1) begin
        pop_word(s);
        guard = guard + 1;
        if (guard > 64) $fatal(1, "TB: drain_all never empty (inst %0d)", s);
      end
      if (q_count(s) != 0)
        $fatal(1, "TB: scoreboard residue after drain (inst %0d, %0d left)",
               s, q_count(s));
      cov_eev[s] = cov_eev[s] + 1;
    end
  endtask

  // ---- rejected operations per contract ---------------------------------------------
  task automatic reject_write(input integer s);
    begin
      if (f_full(s) !== 1'b1)
        $fatal(1, "TB: reject_write precondition full (inst %0d)", s);
      @(negedge w_clk);
      drv_w(s, 1'b1, ~q_front(s));         // poison: differs from current head
      wait_w(3);                           // attempted writes while full: ignored
      @(negedge w_clk);
      drv_w(s, 1'b0, {WIDE_W{1'b0}});
      cov_rw[s] = cov_rw[s] + 3;
      if (q_count(s) != DEPTH)
        $fatal(1, "TB: full-write attempt corrupted scoreboard (inst %0d)", s);
      if (f_full(s) !== 1'b1)
        $fatal(1, "TB: full dropped during rejected writes (inst %0d)", s);
    end
  endtask

  task automatic reject_read(input integer s);
    begin
      if (f_empty(s) !== 1'b1)
        $fatal(1, "TB: reject_read precondition empty (inst %0d)", s);
      @(negedge r_clk);
      drv_r(s, 1'b1);
      wait_r(3);                           // attempted pops while empty: ignored
      @(negedge r_clk);
      drv_r(s, 1'b0);
      cov_rr[s] = cov_rr[s] + 3;
      if (q_count(s) != 0)
        $fatal(1, "TB: empty-read attempt corrupted scoreboard (inst %0d)", s);
      if (f_empty(s) !== 1'b1)
        $fatal(1, "TB: empty dropped during rejected reads (inst %0d)", s);
    end
  endtask

  // ---- backpressure: head holds while reader stalls -----------------------------------
  task automatic backpressure(input integer s);
    reg [WIDE_W-1:0] head_snap;
    integer k;
    begin
      push_word(s, pattern(cov_w[0] + cov_w[1] + 7));
      wait_r(4);                           // let head propagate, r_en = 0
      if (f_empty(s) !== 1'b0)
        $fatal(1, "TB: head did not propagate (inst %0d)", s);
      head_snap = f_data(s);
      if (head_snap !== q_front(s))
        $fatal(1, "TB: head != scoreboard front (inst %0d)", s);
      for (k = 0; k < 6; k = k + 1) begin
        wait_r(1);
        if (f_data(s) !== head_snap)
          $fatal(1, "TB: r_data changed under backpressure (inst %0d)", s);
        cov_bp[s] = cov_bp[s] + 1;
      end
      // fill to full around the stalled reader; head must still hold
      for (k = 1; k < DEPTH; k = k + 1)
        push_word(s, pattern(cov_w[0] + cov_w[1] + 11 + k));
      wait_r(4);
      if (f_full(s) !== 1'b1)
        $fatal(1, "TB: not full around stalled reader (inst %0d)", s);
      if (f_data(s) !== head_snap)
        $fatal(1, "TB: head lost while full under backpressure (inst %0d)", s);
      cov_bp[s] = cov_bp[s] + 1;
      drain_all(s);
    end
  endtask

  // ---- coordinated flush: both clocks running, staggered write-first release -----------
  task automatic do_flush(input integer s);
    integer hold;
    begin
      drv_w(s, 1'b0, {WIDE_W{1'b0}});
      drv_r(s, 1'b0);
      wait_w(2);
      wait_r(2);
      mon_en = 1'b0;                       // flush window: flags transient by design
      @(negedge w_clk);
      set_flush(s, 1'b1);
      hold = 8 + 2 * r_period / WCLK_NS;   // # ASSUMPTION: >= 2 slower edges, see header
      wait_w(hold);
      if (f_full(s) !== 1'b0 || f_empty(s) !== 1'b1)
        $fatal(1, "TB: flags not cleared during flush (inst %0d)", s);
      @(negedge w_clk);
      rel_w_flush(s);                      // WRITE domain releases first
      wait_w(2);
      wait_r(3);                           // >= 2 r_clk edges before read release
      @(negedge r_clk);
      rel_r_flush(s);
      wait_w(2);
      wait_r(2);
      discarded = discarded + q_count(s);
      q_clear(s);                          // stored + in-flight words discarded
      if (f_full(s) !== 1'b0 || f_empty(s) !== 1'b1)
        $fatal(1, "TB: flags wrong after flush release (inst %0d)", s);
      cov_fl[s] = cov_fl[s] + 1;
      mon_en = 1'b1;
    end
  endtask

  task automatic restart_idle_check(input integer s);
    integer k;
    begin
      for (k = 0; k < 16; k = k + 1) begin
        wait_w(1);
        if (f_empty(s) !== 1'b1)
          $fatal(1, "TB: phantom non-empty after restart (inst %0d cyc %0d)", s, k);
        if (f_full(s) !== 1'b0)
          $fatal(1, "TB: phantom full after restart (inst %0d)", s);
        if (q_count(s) != 0)
          $fatal(1, "TB: phantom scoreboard entry after restart (inst %0d)", s);
      end
      wait_r(6);
      if (f_empty(s) !== 1'b1)
        $fatal(1, "TB: phantom non-empty after restart, read idle (inst %0d)", s);
    end
  endtask

  // flush at one occupancy, then verify fresh restart with a fresh queue
  task automatic flush_at(input integer s, input integer occ);
    integer k;
    begin
      if (q_count(s) != 0)
        $fatal(1, "TB: flush_at precondition residue (inst %0d)", s);
      for (k = 0; k < occ; k = k + 1)
        push_word(s, pattern(cov_w[0] + cov_w[1] + 23 + k));
      if (q_count(s) != occ)
        $fatal(1, "TB: occupancy %0d not reached (inst %0d, got %0d)",
               occ, s, q_count(s));
      do_flush(s);
      restart_idle_check(s);
      // fresh restart: normal traffic immediately, no handshake
      for (k = 0; k < DEPTH; k = k + 1)
        push_word(s, pattern(cov_w[0] + cov_w[1] + 31 + k));
      if (f_full(s) !== 1'b1)
        $fatal(1, "TB: fresh restart fill did not reach full (inst %0d)", s);
      drain_all(s);
      reject_read(s);
    end
  endtask

  // ---- deterministic simultaneous traffic ----------------------------------------------
  task automatic writer_run(input integer s, input integer n, input integer base);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) begin
        push_word(s, pattern(base + k));
        wait_w(k % 3);                     // fixed deterministic gap pattern
      end
    end
  endtask

  task automatic reader_run(input integer s, input integer n);
    integer k, guard;
    begin
      for (k = 0; k < n; k = k + 1) begin
        guard = 0;
        while (f_empty(s) === 1'b1) begin
          wait_r(1);
          guard = guard + 1;
          if (guard > 2000) $fatal(1, "TB: reader_run starved (inst %0d)", s);
        end
        pop_word(s);
        wait_r((k + 1) % 4);               // fixed deterministic gap pattern
      end
    end
  endtask

  task automatic traffic(input integer s, input integer n);
    integer base;
    begin
      base = cov_w[0] + cov_w[1] + 41;
      fork
        writer_run(s, n, base);
        reader_run(s, n);
      join
      wait_r(6);
      wait_w(4);
      if (f_empty(s) !== 1'b1)
        $fatal(1, "TB: not empty after traffic drain (inst %0d)", s);
      if (q_count(s) != 0)
        $fatal(1, "TB: traffic scoreboard residue (inst %0d)", s);
      if (f_full(s) !== 1'b0)
        $fatal(1, "TB: full set after traffic drain (inst %0d)", s);
    end
  endtask

  // ---- full boundary sweep for one instance at the current clock ratio -------------------
  task automatic boundary_sweep(input integer s);
    integer cyc, occ;
    begin
      reject_read(s);                      // post-reset empty: pops ignored
      // repeated full/empty transitions with rejected writes at full and
      // rejected reads at empty; >= 4 x DEPTH accepted words -> pointer wraps
      for (cyc = 0; cyc < 8; cyc = cyc + 1) begin
        fill_exact(s);
        reject_write(s);
        drain_all(s);
        reject_read(s);
      end
      backpressure(s);
      for (occ = 0; occ <= DEPTH; occ = occ + 1)
        flush_at(s, occ);                  // coordinated flush at EACH occupancy
      traffic(s, 4 * DEPTH);               // deterministic concurrent wrap traffic
    end
  endtask

  // ---- main sequence -----------------------------------------------------------------------
  integer ri, s, tot_w, tot_r, tot_rw, tot_rr, tot_fl;
  // # ASSUMPTION: ratio sweep {6,10,16} ns, see header.
  integer ratios [0:2];

  initial begin
    ratios[0] = 6; ratios[1] = 10; ratios[2] = 16;
    for (s = 0; s < 2; s = s + 1) begin
      cov_w[s] = 0; cov_r[s] = 0; cov_rw[s] = 0; cov_rr[s] = 0;
      cov_fl[s] = 0; cov_fev[s] = 0; cov_eev[s] = 0; cov_bp[s] = 0;
    end
    $display("TB: fifo_min boundary sweep start (DEPTH=%0d, widths %0d/%0d)",
             DEPTH, NARROW_W, WIDE_W);
    for (ri = 0; ri < 3; ri = ri + 1) begin
      @(negedge w_clk);
      r_period = ratios[ri];
      r_half = r_period / 2.0;
      do_reset();
      for (s = 0; s < 2; s = s + 1)
        boundary_sweep(s);
      $display("TB: ratio r_period=%0d ns PASS (both instances)", r_period);
    end

    // final idle: no phantom activity on either instance
    mon_en = 1'b0;
    wait_w(10);
    wait_r(10);
    for (s = 0; s < 2; s = s + 1) begin
      if (f_full(s) !== 1'b0 || f_empty(s) !== 1'b1)
        $fatal(1, "TB: flags wrong in final idle (inst %0d)", s);
      if (q_count(s) != 0)
        $fatal(1, "TB: scoreboard residue in final idle (inst %0d)", s);
    end

    // coverage gates: the sweep must actually have exercised every behavior
    tot_w = 0; tot_r = 0; tot_rw = 0; tot_rr = 0; tot_fl = 0;
    for (s = 0; s < 2; s = s + 1) begin
      if (cov_w[s] < 4 * DEPTH * 3)
        $fatal(1, "TB: insufficient accepted writes for wraps (inst %0d: %0d)",
               s, cov_w[s]);
      if (cov_rw[s] == 0)
        $fatal(1, "TB: no rejected writes exercised (inst %0d)", s);
      if (cov_rr[s] == 0)
        $fatal(1, "TB: no rejected reads exercised (inst %0d)", s);
      if (cov_fl[s] != 3 * (DEPTH + 1))
        $fatal(1, "TB: flush coverage %0d != %0d (inst %0d)",
               cov_fl[s], 3 * (DEPTH + 1), s);
      if (cov_fev[s] < 8 || cov_eev[s] < 8)
        $fatal(1, "TB: insufficient full/empty transitions (inst %0d)", s);
      if (cov_bp[s] == 0)
        $fatal(1, "TB: backpressure never checked (inst %0d)", s);
      tot_w = tot_w + cov_w[s];
      tot_r = tot_r + cov_r[s];
      tot_rw = tot_rw + cov_rw[s];
      tot_rr = tot_rr + cov_rr[s];
      tot_fl = tot_fl + cov_fl[s];
    end
    if (tot_w != tot_r + discarded)
      $fatal(1, "TB: totals mismatch writes=%0d reads=%0d discarded=%0d",
             tot_w, tot_r, discarded);
    $display("FIFO_MIN_TEST_PASS writes=%0d reads=%0d discarded=%0d rejw=%0d rejr=%0d flushes=%0d",
             tot_w, tot_r, discarded, tot_rw, tot_rr, tot_fl);
    $finish;
  end
endmodule
`default_nettype wire
