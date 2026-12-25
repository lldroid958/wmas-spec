// tb/tb_tpdf_prng_edges.sv
// =============================================================================
// Task 47 (M2 codec, C §5.1 / GAP-3): standalone edge-case TB for rtl/tpdf_prng.sv.
// Self-checking, deterministic, Icarus (-g2012). Race-free stimulus: all inputs
// change at negedge, all checks sample at posedge + 1 ns (post-NBA).
//
// Checks: pre-init idle/strobe immunity; exact 117-cycle init latency (inclusive
// count: the edge sampling init_start is cycle 1, matching the RTL header);
// bit-exact determinism vs an INLINE golden SplitMix32/fmix32 + zero guard +
// 16-draw warmup + xorshift32(13,17,5) for DL streams 0..7 and 32'hFFFFFFFF;
// stream isolation; pair/draw semantics, pair priority, two-draws == one-pair;
// Q16 range invariant over a sustained run; mid-init sync-reset abort/recovery;
// zero-guard branch via a BASE_SEED=0 override instance.
//
// CAPTURE lines ("CAP ...") are parsed by tb/test_tpdf_prng_edges.py for an
// independent cross-check against reference/wmas_ref/tpdf_prng.py.
//
// # ASSUMPTION: 10 ns clock, 1 ns post-edge sampling, 200000 ns watchdog,
// # ASSUMPTION: 8 single draws + 8 pairs per stream, 400-pair sustained run,
// # ASSUMPTION: abort at init cycle 40 (mid S_MUL1), BASE_SEED=0 guard instance.
// No params/*.yaml values are loaded by this test (none needed); no fallbacks.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_tpdf_prng_edges;

  localparam [31:0] BASE = 32'h12345678; // frozen tpdf_prng_seed (C §5.1)
  localparam integer INIT_CYCLES = 117;  // RTL header latency, inclusive count
  localparam integer N_STREAMS   = 9;    // DL 0..7 + boundary 0xFFFFFFFF
  localparam integer N_DRAWS     = 8;    // ASSUMPTION: TB sweep depth
  localparam integer N_PAIRS     = 8;    // ASSUMPTION: TB sweep depth
  localparam integer N_SUSTAINED = 400;  // ASSUMPTION: multi-hundred-draw run
  localparam integer ABORT_CYCLE = 40;   // ASSUMPTION: lands inside S_MUL1

  reg clk = 1'b0;
  always #5 clk = ~clk;

  reg         rst_n = 1'b1;
  reg         init_start = 1'b0;
  reg  [31:0] init_stream_id = 32'd0;
  reg         draw_stb = 1'b0;
  reg         pair_stb = 1'b0;
  wire        init_done, busy, tpdf_valid;
  wire signed [16:0] tpdf_q16;
  wire [31:0] state_o;

  tpdf_prng dut (
      .clk(clk), .rst_n(rst_n),
      .init_start(init_start), .init_stream_id(init_stream_id),
      .init_done(init_done), .busy(busy),
      .draw_stb(draw_stb), .pair_stb(pair_stb),
      .tpdf_q16(tpdf_q16), .tpdf_valid(tpdf_valid), .state_o(state_o)
  );

  // Zero-guard branch coverage: BASE_SEED=0 + sid=0 forces fmix32 input 0,
  // so the guarded initial state must be exactly 0x9E3779B9 (pre-warmup).
  // # ASSUMPTION: BASE_SEED=0 is a TB-only parameter override, not a repo value.
  reg g_init_start = 1'b0;
  wire g_init_done, g_busy, g_valid;
  wire signed [16:0] g_q16;
  wire [31:0] g_state;
  tpdf_prng #(.BASE_SEED(32'h0)) dut_guard (
      .clk(clk), .rst_n(rst_n),
      .init_start(g_init_start), .init_stream_id(32'd0),
      .init_done(g_init_done), .busy(g_busy),
      .draw_stb(1'b0), .pair_stb(1'b0),
      .tpdf_q16(g_q16), .tpdf_valid(g_valid), .state_o(g_state)
  );

  // ---- Independent inline golden model (NOT copied from RTL internals) ----
  function automatic [31:0] g_xs32(input [31:0] s);
    reg [31:0] x;
    begin
      x = s ^ (s << 13);
      x = x ^ (x >> 17);
      x = x ^ (x << 5);
      g_xs32 = x;
    end
  endfunction

  function automatic [31:0] g_seed(input [31:0] base, input [31:0] sid);
    reg [31:0] z;
    reg [63:0] p;
    begin
      p = sid * 32'h9E3779B9;          // full 64-bit product, truncated below
      z = base + p[31:0];
      z = z ^ (z >> 16);
      p = z * 32'h85EBCA6B;
      z = p[31:0];
      z = z ^ (z >> 13);
      p = z * 32'hC2B2AE35;
      z = p[31:0];
      z = z ^ (z >> 16);
      g_seed = (z == 32'd0) ? 32'h9E3779B9 : z;
    end
  endfunction

  function automatic [31:0] g_warm(input [31:0] seed);
    reg [31:0] x;
    integer i;
    begin
      x = seed;
      for (i = 0; i < 16; i = i + 1) x = g_xs32(x); // 16 discarded draws
      g_warm = x;
    end
  endfunction

  // ---- Coverage counters (exact deterministic closure below) ----
  integer cov_preinit   = 0;  // pre-init strobe pulses (draw, pair, both)
  integer cov_init      = 0;  // full inits with measured 117-cycle latency
  integer cov_single    = 0;  // checked single draws
  integer cov_pairs     = 0;  // checked pair draws (incl. sustained run)
  integer cov_priority  = 0;  // simultaneous pair+draw events
  integer cov_equiv     = 0;  // two-draws == one-pair state comparisons
  integer cov_iso       = 0;  // pairwise stream-isolation comparisons
  integer cov_sustained = 0;  // sustained-run pairs (range-checked)
  integer cov_abort     = 0;  // mid-init reset abort/recovery sequences
  integer cov_guard     = 0;  // zero-guard branch observations

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  task automatic tick;
    begin
      @(posedge clk); #1;
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk);
      rst_n = 1'b0; init_start = 1'b0; g_init_start = 1'b0;
      draw_stb = 1'b0; pair_stb = 1'b0;
      tick;
      check(init_done === 1'b0 && busy === 1'b0, "reset: must be idle");
      check(state_o === 32'd0, "reset: state_o must clear");
      check(tpdf_valid === 1'b0 && tpdf_q16 == 0, "reset: outputs must clear");
      tick;
      @(negedge clk); rst_n = 1'b1;
      tick;
    end
  endtask

  // Pulse init_start (both instances) and measure inclusive latency:
  // cycle 1 = edge sampling init_start; done cycle must be exactly 117.
  task automatic run_init(input [31:0] sid, output integer latency);
    integer n;
    begin
      @(negedge clk);
      init_stream_id = sid; init_start = 1'b1; g_init_start = 1'b1;
      tick;                              // cycle 1: init_start sampled
      n = 1;
      check(init_done === 1'b0, "init: done must be low at start");
      check(busy === 1'b1, "init: busy must assert at start");
      @(negedge clk); init_start = 1'b0; g_init_start = 1'b0;
      while (init_done !== 1'b1) begin
        tick;
        n = n + 1;
        if (n > 200) $fatal(1, "FAIL: init never completed (n>200)");
        if (init_done === 1'b1)
          check(busy === 1'b0, "init: busy must drop in S_RUN");
        else
          check(busy === 1'b1, "init: busy must hold during sequence");
      end
      latency = n;
      cov_init = cov_init + 1;
    end
  endtask

  task automatic do_draw(input [31:0] exp_state);
    begin
      @(negedge clk); draw_stb = 1'b1;
      tick;
      @(negedge clk); draw_stb = 1'b0;
      check(state_o === exp_state, "draw: state must advance exactly one xs32");
      check(tpdf_valid === 1'b0, "draw: must not pulse tpdf_valid");
      tick;
      check(tpdf_valid === 1'b0, "draw: tpdf_valid must stay low");
      cov_single = cov_single + 1;
    end
  endtask

  task automatic do_pair(input [31:0] exp_state, input integer exp_q16);
    begin
      @(negedge clk); pair_stb = 1'b1;
      tick;                              // strobe edge: state<=u2, valid<=1
      @(negedge clk); pair_stb = 1'b0;
      check(tpdf_valid === 1'b1, "pair: valid must pulse 1 cycle after strobe");
      check(state_o === exp_state, "pair: state must advance exactly two xs32");
      check(tpdf_q16 == exp_q16, "pair: q16 must equal hi(u1)+hi(u2)-65536");
      check(tpdf_q16 >= -65536 && tpdf_q16 <= 65534, "pair: Q16 range invariant");
      tick;
      check(tpdf_valid === 1'b0, "pair: valid must be a 1-cycle pulse");
      cov_pairs = cov_pairs + 1;
    end
  endtask

  // Watchdog: generous margin over the ~1500-cycle deterministic schedule.
  initial begin
    #200000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  reg [31:0] init_states [0:N_STREAMS-1];
  reg [31:0] first_draws [0:N_STREAMS-1];
  integer si, d, k, j, lat, eq, mn, mx;
  reg [31:0] sid, exp, u1, u2, s_snap, p_target;

  initial begin
    // ---- Phase 0: pre-init behavior -------------------------------------
    do_reset;
    check(init_done === 1'b0 && busy === 1'b0 && state_o === 32'd0,
          "pre-init: idle with state_o == 0");
    @(negedge clk); draw_stb = 1'b1;
    tick; @(negedge clk); draw_stb = 1'b0;
    check(state_o === 32'd0 && tpdf_valid === 1'b0, "pre-init: draw ignored");
    cov_preinit = cov_preinit + 1;
    @(negedge clk); pair_stb = 1'b1;
    tick; @(negedge clk); pair_stb = 1'b0;
    check(state_o === 32'd0 && tpdf_valid === 1'b0, "pre-init: pair ignored");
    cov_preinit = cov_preinit + 1;
    @(negedge clk); draw_stb = 1'b1; pair_stb = 1'b1;
    tick; @(negedge clk); draw_stb = 1'b0; pair_stb = 1'b0;
    tick;
    check(state_o === 32'd0 && tpdf_valid === 1'b0, "pre-init: both ignored");
    cov_preinit = cov_preinit + 1;

    // ---- Phases 1-3: per-stream init timing, determinism, draw/pair -----
    for (si = 0; si < N_STREAMS; si = si + 1) begin
      sid = (si < 8) ? si : 32'hFFFFFFFF;
      do_reset;
      run_init(sid, lat);
      check(lat == INIT_CYCLES, "init: latency must be exactly 117 cycles");
      check(busy === 1'b0 && init_done === 1'b1, "init: S_RUN observable");
      exp = g_warm(g_seed(BASE, sid));
      check(state_o === exp, "init: post-warmup state must match golden");
      init_states[si] = state_o;
      first_draws[si] = g_xs32(state_o);
      $display("CAP INIT sid=%0d state=%08x", sid, state_o);
      if (si == 0) begin
        // Zero-guard instance: fmix32(0)=0 -> guarded seed 0x9E3779B9.
        check(g_init_done === 1'b1 && g_busy === 1'b0, "guard: must be in RUN");
        check(g_state === g_warm(32'h9E3779B9), "guard: warmup of 0x9E3779B9");
        check(g_valid === 1'b0, "guard: no spurious valid");
        cov_guard = cov_guard + 1;
      end
      for (d = 0; d < N_DRAWS; d = d + 1) begin
        exp = g_xs32(exp);
        do_draw(exp);
        $display("CAP DRAW sid=%0d idx=%0d state=%08x", sid, d, state_o);
      end
      for (d = 0; d < N_PAIRS; d = d + 1) begin
        u1 = g_xs32(exp); u2 = g_xs32(u1);
        eq = u1[31:16] + u2[31:16] - 65536;
        do_pair(u2, eq);
        $display("CAP PAIR sid=%0d idx=%0d q16=%0d state=%08x",
                 sid, d, tpdf_q16, state_o);
        exp = u2;
      end
    end

    // ---- Phase 4: stream isolation (all 36 unordered pairs) -------------
    for (si = 0; si < N_STREAMS; si = si + 1)
      for (j = si + 1; j < N_STREAMS; j = j + 1) begin
        check(init_states[si] !== init_states[j],
              "isolation: initial states must differ");
        check(first_draws[si] !== first_draws[j],
              "isolation: first draws must differ");
        cov_iso = cov_iso + 1;
      end

    // ---- Phase 5: two-draws == one-pair, then pair priority -------------
    do_reset;
    run_init(32'd0, lat);
    check(lat == INIT_CYCLES, "re-init: latency must be exactly 117 cycles");
    s_snap = g_warm(g_seed(BASE, 32'd0));
    check(state_o === s_snap, "re-init: deterministic state");
    p_target = g_xs32(g_xs32(s_snap));
    do_draw(g_xs32(s_snap));
    do_draw(p_target);
    check(state_o === p_target, "equiv: two draws reach pair target state");
    do_reset;
    run_init(32'd0, lat);
    check(lat == INIT_CYCLES, "re-init: latency must be exactly 117 cycles");
    u1 = g_xs32(s_snap); u2 = g_xs32(u1);
    eq = u1[31:16] + u2[31:16] - 65536;
    do_pair(p_target, eq);
    check(state_o === p_target, "equiv: one pair reaches same state as two draws");
    cov_equiv = cov_equiv + 1;
    // Simultaneous pair_stb + draw_stb must behave exactly like pair alone.
    exp = p_target;
    u1 = g_xs32(exp); u2 = g_xs32(u1);
    eq = u1[31:16] + u2[31:16] - 65536;
    @(negedge clk); pair_stb = 1'b1; draw_stb = 1'b1;
    tick;
    @(negedge clk); pair_stb = 1'b0; draw_stb = 1'b0;
    check(tpdf_valid === 1'b1, "priority: valid pulses like pair alone");
    check(state_o === u2, "priority: state advances two draws, not three");
    check(tpdf_q16 == eq, "priority: q16 exactly matches pair-alone value");
    tick;
    check(tpdf_valid === 1'b0, "priority: valid is a 1-cycle pulse");
    cov_priority = cov_priority + 1;
    exp = u2;

    // ---- Phase 6: sustained multi-hundred-pair run with range invariant -
    mn = 65534; mx = -65536;
    for (k = 0; k < N_SUSTAINED; k = k + 1) begin
      u1 = g_xs32(exp); u2 = g_xs32(u1);
      eq = u1[31:16] + u2[31:16] - 65536;
      do_pair(u2, eq);               // range invariant checked inside do_pair
      if (tpdf_q16 < mn) mn = tpdf_q16;
      if (tpdf_q16 > mx) mx = tpdf_q16;
      $display("CAP SUST idx=%0d q16=%0d state=%08x", k, tpdf_q16, state_o);
      exp = u2;
      cov_sustained = cov_sustained + 1;
    end

    // ---- Phase 7: mid-init synchronous reset abort and recovery ---------
    do_reset;
    @(negedge clk);
    init_stream_id = 32'd5; init_start = 1'b1; g_init_start = 1'b1;
    tick;
    @(negedge clk); init_start = 1'b0; g_init_start = 1'b0;
    repeat (ABORT_CYCLE - 1) tick;   // mid-multiplier (S_MUL1 region)
    check(busy === 1'b1 && init_done === 1'b0, "abort: must be mid-init");
    @(negedge clk); rst_n = 1'b0;
    tick;
    check(init_done === 1'b0 && busy === 1'b0, "abort: reset returns to idle");
    check(state_o === 32'd0, "abort: state cleared");
    check(tpdf_valid === 1'b0 && tpdf_q16 == 0, "abort: outputs cleared");
    tick;
    @(negedge clk); rst_n = 1'b1;
    tick;
    check(init_done === 1'b0 && busy === 1'b0 && state_o === 32'd0,
          "abort: stays idle after release");
    run_init(32'd5, lat);
    check(lat == INIT_CYCLES, "abort: fresh init latency exactly 117 cycles");
    exp = g_warm(g_seed(BASE, 32'd5));
    check(state_o === exp, "abort: exact expected post-init state");
    for (k = 0; k < 4; k = k + 1) begin
      u1 = g_xs32(exp); u2 = g_xs32(u1);
      eq = u1[31:16] + u2[31:16] - 65536;
      do_pair(u2, eq);
      $display("CAP RECOV sid=5 idx=%0d q16=%0d state=%08x", k, tpdf_q16, state_o);
      exp = u2;
    end
    cov_abort = cov_abort + 1;

    // ---- Coverage closure (exact deterministic counts) -------------------
    check(cov_preinit   == 3,   "coverage: pre-init strobe pulses");
    check(cov_init      == 12,  "coverage: measured init latencies");
    check(cov_single    == 74,  "coverage: checked single draws");
    check(cov_pairs     == 477, "coverage: checked pair draws");
    check(cov_priority  == 1,   "coverage: priority events");
    check(cov_equiv     == 1,   "coverage: draw/pair equivalence");
    check(cov_iso       == 36,  "coverage: isolation pairs");
    check(cov_sustained == 400, "coverage: sustained pairs");
    check(cov_abort     == 1,   "coverage: abort/recovery");
    check(cov_guard     == 1,   "coverage: zero-guard branch");

    $display("COVERAGE: preinit=%0d init=%0d single=%0d pairs=%0d",
             cov_preinit, cov_init, cov_single, cov_pairs);
    $display("COVERAGE: priority=%0d equiv=%0d iso=%0d sustained=%0d abort=%0d guard=%0d",
             cov_priority, cov_equiv, cov_iso, cov_sustained, cov_abort, cov_guard);
    $display("INFO: sustained q16 min=%0d max=%0d", mn, mx);
    $display("PASS: tb_tpdf_prng_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
