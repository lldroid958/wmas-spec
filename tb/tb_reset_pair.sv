// tb/tb_reset_pair.sv
// =============================================================================
// tb/tb_reset_pair.sv -- Task 38 (Area 7): dual-domain reset recovery.
// Two reset_bridge instances share por_n / pll_locked and run on independent
// clocks.  Self-checking, deterministic, Icarus (-g2012) compatible.
//
// Checks:
//   * Immediate async assertion with BOTH clocks stopped and with ONE clock
//     stopped (lock and POR paths).
//   * Independent two-edge sync release per domain; rst_n rises just after
//     the SECOND healthy rising edge.
//   * First active mock-consumer edge is the THIRD healthy edge.
//   * Lock-chatter sweep: glitches strictly between the 1st and 2nd healthy
//     release edges restart the two-edge sequence (3 offset rounds).
//   * Stopping one clock never blocks the other domain's release/counting;
//     the stopped domain stays in reset until its clock restarts.
//
// Race-free sampling: check synchronous updates after NBA settlement and
// drive reset sources away from active clock edges.
//
// # ASSUMPTION: clk_a period 10 ns, clk_b period 14 ns (non-harmonic TB
//   choice, not repo parameters); 1 ns post-edge sampling step; 16-bit mock
//   counters (no wrap in the test window); 20000 ns watchdog; glitch low
//   width 3 ns and sweep offsets 2/4/6 ns after the first healthy edge.
// No params/*.yaml values are used by this test (none needed).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_reset_pair;

  reg clk_a = 1'b0;
  reg clk_b = 1'b0;
  reg en_a  = 1'b0;
  reg en_b  = 1'b0;
  reg por_n = 1'b1;
  reg pll_locked = 1'b1;

  wire rst_n_a, rst_n_b;
  wire [15:0] cnt_a, cnt_b;

  reset_bridge u_bridge_a (
      .clk        (clk_a),
      .por_n      (por_n),
      .pll_locked (pll_locked),
      .rst_n      (rst_n_a)
  );

  reset_bridge u_bridge_b (
      .clk        (clk_b),
      .por_n      (por_n),
      .pll_locked (pll_locked),
      .rst_n      (rst_n_b)
  );

  // Mock synchronous consumers: same style as rtl/ leaves and
  // tb/tb_reset_bridge.sv (if (!rst_n) clear else increment).
  reg [15:0] cnt_a_q, cnt_b_q;
  always @(posedge clk_a) begin
    if (!rst_n_a) cnt_a_q <= 16'd0;
    else          cnt_a_q <= cnt_a_q + 16'd1;
  end
  always @(posedge clk_b) begin
    if (!rst_n_b) cnt_b_q <= 16'd0;
    else          cnt_b_q <= cnt_b_q + 16'd1;
  end
  assign cnt_a = cnt_a_q;
  assign cnt_b = cnt_b_q;

  // Gated free-running clock processes.  Toggle grids: A at multiples of
  // 5 ns, B at multiples of 7 ns; enables change only off-grid or on the
  // stopped domain's own grid, so no drive/sample race exists.
  always #5 clk_a = en_a ? ~clk_a : clk_a;
  always #7 clk_b = en_b ? ~clk_b : clk_b;

  // Read-only visibility into the release pipelines (TB observation only,
  // RTL is not modified).  Used to prove each chatter glitch lands strictly
  // between the first and second healthy release edges (stage == 01).
  wire [1:0] stage_a = u_bridge_a.release_q;
  wire [1:0] stage_b = u_bridge_b.release_q;

  // Coverage counters.
  integer cov_async_both_stopped = 0;  // assertion with both clocks stopped
  integer cov_async_one_stopped  = 0;  // assertion with one clock stopped
  integer cov_chatter            = 0;  // lock glitches between release edges
  integer cov_two_edge_a         = 0;  // domain A two-edge releases observed
  integer cov_two_edge_b         = 0;  // domain B two-edge releases observed
  integer cov_first_consumer_a   = 0;  // domain A third-edge first increments
  integer cov_first_consumer_b   = 0;  // domain B third-edge first increments
  integer cov_free_run           = 0;  // both counters free-running together
  integer cov_independent        = 0;  // one domain unaffected by other's stop

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~381 ns deterministic schedule.
  initial begin
    #20000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  integer k;
  initial begin
    // ---- Phase 0: immediate assertion with BOTH clocks stopped ----------
    #2;
    por_n = 1'b0;
    pll_locked = 1'b0;
    #1;
    check(rst_n_a === 1'b0, "A: rst_n must assert async with clk stopped");
    check(rst_n_b === 1'b0, "B: rst_n must assert async with clk stopped");
    cov_async_both_stopped = cov_async_both_stopped + 1;

    // Start both clocks off both toggle grids.
    #9;
    en_a = 1'b1;
    en_b = 1'b1;

    // ---- Phase 1: independent two-edge release, both clocks running -----
    // Release both sources between active edges.
    // A healthy edges: 25/35/45; B healthy edges: 28/42/56.
    #10;
    por_n = 1'b1;
    pll_locked = 1'b1;

    @(posedge clk_a); #1;                       // A edge 1
    check(rst_n_a === 1'b0, "A: rst_n low after 1st healthy edge");
    check(cnt_a === 16'd0, "A: counter held at 0 after 1st edge");
    @(posedge clk_b); #1;                       // B edge 1
    check(rst_n_b === 1'b0, "B: rst_n low after 1st healthy edge");
    check(cnt_b === 16'd0, "B: counter held at 0 after 1st edge");
    @(posedge clk_a); #1;                       // A edge 2
    check(rst_n_a === 1'b1, "A: rst_n high just after 2nd healthy edge");
    check(cnt_a === 16'd0, "A: counter still 0 after 2nd edge");
    cov_two_edge_a = cov_two_edge_a + 1;
    @(posedge clk_b); #1;                       // B edge 2
    check(rst_n_b === 1'b1, "B: rst_n high just after 2nd healthy edge");
    check(cnt_b === 16'd0, "B: counter still 0 after 2nd edge");
    cov_two_edge_b = cov_two_edge_b + 1;
    @(posedge clk_a); #1;                       // A edge 3
    check(cnt_a === 16'd1, "A: first increment on 3rd healthy edge");
    cov_first_consumer_a = cov_first_consumer_a + 1;
    @(posedge clk_b); #1;                       // B edge 3
    check(cnt_b === 16'd1, "B: first increment on 3rd healthy edge");
    cov_first_consumer_b = cov_first_consumer_b + 1;
    @(posedge clk_a); #1;
    check(cnt_a === 16'd3, "A: free-running count");
    repeat (2) @(posedge clk_b); #1;
    check(cnt_b === 16'd3, "B: free-running count");
    cov_free_run = cov_free_run + 1;

    // ---- Phase 2: lock-chatter sweep with clock B stopped ---------------
    @(negedge clk_a);
    en_b = 1'b0;                                // stop ONLY clock B
    for (k = 0; k < 3; k = k + 1) begin
      // Assert lock between A edges; assertion must be immediate even
      // though B has no clock at all.
      #2;
      pll_locked = 1'b0;
      #1;
      check(rst_n_a === 1'b0, "A: lock loss asserts rst_n immediately");
      check(rst_n_b === 1'b0, "B: lock loss asserts rst_n with clk stopped");
      cov_async_one_stopped = cov_async_one_stopped + 1;

      // Re-release at an A negedge so the next posedge is healthy edge 1.
      @(posedge clk_a); // Synchronous consumers need a reset edge.
      @(negedge clk_a);
      check(cnt_a === 16'd0, "A: consumer cleared while in reset");
      pll_locked = 1'b1;

      @(posedge clk_a); #1;                     // healthy edge 1
      check(rst_n_a === 1'b0, "A: rst_n low after 1st healthy edge");
      check(stage_a === 2'b01, "A: pipeline mid-release before glitch");
      check(rst_n_b === 1'b0, "B: stays asserted with clk stopped");
      check(cnt_b === 16'd3, "B: consumer holds state with clk stopped");

      // Chatter glitch strictly between edge 1 and edge 2.
      // # ASSUMPTION: sweep offsets 2/4/6 ns after edge 1, low width 3 ns;
      //   release lands >= 1 ns before edge 2 (no same-time drive/edge).
      #(1 + 2*k);
      check(stage_a === 2'b01, "A: glitch lands between release edges");
      pll_locked = 1'b0;
      #1;
      check(rst_n_a === 1'b0, "A: chatter re-asserts rst_n immediately");
      check(rst_n_b === 1'b0, "B: chatter keeps stopped domain in reset");
      cov_chatter = cov_chatter + 1;
      #2;
      pll_locked = 1'b1;
      check(rst_n_a === 1'b0, "A: rst_n still low right after chatter ends");
      cov_chatter = cov_chatter + 1;

      // Full fresh two-edge release after the chatter.
      @(posedge clk_a); #1;                     // new healthy edge 1
      check(rst_n_a === 1'b0, "A: restart edge 1 keeps rst_n low");
      check(cnt_a === 16'd0, "A: counter 0 on restart edge 1");
      check(rst_n_b === 1'b0, "B: still asserted, no clock");
      @(posedge clk_a); #1;                     // new healthy edge 2
      check(rst_n_a === 1'b1, "A: rst_n high after fresh 2nd edge");
      check(cnt_a === 16'd0, "A: counter 0 on restart edge 2");
      cov_two_edge_a = cov_two_edge_a + 1;
      @(posedge clk_a); #1;                     // new healthy edge 3
      check(cnt_a === 16'd1, "A: first increment on fresh 3rd edge");
      check(cnt_b === 16'd3, "B: consumer still frozen while clk stopped");
      cov_first_consumer_a = cov_first_consumer_a + 1;
    end

    // Restart ONLY clock B.  A keeps counting.
    @(negedge clk_a);
    en_b = 1'b1;
    @(posedge clk_b); #1;                       // B healthy edge 1
    check(rst_n_b === 1'b0, "B: rst_n low after restart edge 1");
    check(cnt_b === 16'd0, "B: consumer cleared on restart edge 1");
    @(posedge clk_b); #1;                       // B healthy edge 2
    check(rst_n_b === 1'b1, "B: rst_n high after restart edge 2");
    check(cnt_b === 16'd0, "B: counter 0 on restart edge 2");
    cov_two_edge_b = cov_two_edge_b + 1;
    @(posedge clk_b); #1;                       // B healthy edge 3
    check(cnt_b === 16'd1, "B: first increment on restart edge 3");
    check(cnt_a === 16'd5, "A: unaffected by B stop/restart");
    cov_first_consumer_b = cov_first_consumer_b + 1;
    cov_independent = cov_independent + 1;

    // ---- Phase 3: POR assertion with clock A stopped --------------------
    @(negedge clk_a); #1;
    en_a = 1'b0;                                // stop ONLY clock A
    #2;
    por_n = 1'b0;
    #1;
    check(rst_n_a === 1'b0, "A: POR asserts rst_n with clk stopped");
    check(rst_n_b === 1'b0, "B: POR asserts rst_n immediately");
    check(cnt_a === 16'd6, "A: consumer holds state with clk stopped");
    cov_async_one_stopped = cov_async_one_stopped + 1;
    @(posedge clk_b); #1;
    check(cnt_b === 16'd0, "B: consumer cleared during POR");
    check(rst_n_a === 1'b0, "A: still asserted, no clock");
    #2;
    por_n = 1'b1;
    @(posedge clk_b); #1;                       // B healthy edge 1
    check(rst_n_b === 1'b0, "B: rst_n low after 1st healthy edge");
    check(rst_n_a === 1'b0, "A: no release possible with clk stopped");
    @(posedge clk_b); #1;                       // B healthy edge 2
    check(rst_n_b === 1'b1, "B: rst_n high after 2nd healthy edge");
    check(cnt_b === 16'd0, "B: counter 0 after 2nd edge");
    check(rst_n_a === 1'b0, "A: still asserted while B releases");
    cov_two_edge_b = cov_two_edge_b + 1;
    @(posedge clk_b); #1;                       // B healthy edge 3
    check(cnt_b === 16'd1, "B: first increment on 3rd healthy edge");
    check(rst_n_a === 1'b0, "A: still asserted after B fully released");
    check(cnt_a === 16'd6, "A: consumer still frozen while clk stopped");
    cov_first_consumer_b = cov_first_consumer_b + 1;

    // Restart ONLY clock A.  B keeps counting.
    @(negedge clk_b);
    en_a = 1'b1;
    @(posedge clk_a); #1;                       // A healthy edge 1
    check(rst_n_a === 1'b0, "A: rst_n low after restart edge 1");
    check(cnt_a === 16'd0, "A: consumer cleared on restart edge 1");
    @(posedge clk_a); #1;                       // A healthy edge 2
    check(rst_n_a === 1'b1, "A: rst_n high after restart edge 2");
    check(cnt_a === 16'd0, "A: counter 0 on restart edge 2");
    cov_two_edge_a = cov_two_edge_a + 1;
    @(posedge clk_a); #1;                       // A healthy edge 3
    check(cnt_a === 16'd1, "A: first increment on restart edge 3");
    check(rst_n_b === 1'b1, "B: unaffected by A stop/restart");
    check(cnt_b === 16'd3, "B: kept counting through A stop/restart");
    cov_first_consumer_a = cov_first_consumer_a + 1;
    cov_independent = cov_independent + 1;

    // ---- Coverage closure (exact deterministic counts) -------------------
    check(cov_async_both_stopped == 1, "coverage: both-stopped assertion");
    check(cov_async_one_stopped == 4, "coverage: one-stopped assertions");
    check(cov_chatter == 6, "coverage: chatter glitch events");
    check(cov_two_edge_a == 5, "coverage: A two-edge releases");
    check(cov_two_edge_b == 3, "coverage: B two-edge releases");
    check(cov_first_consumer_a == 5, "coverage: A first consumer edges");
    check(cov_first_consumer_b == 3, "coverage: B first consumer edges");
    check(cov_free_run == 1, "coverage: dual free-run");
    check(cov_independent == 2, "coverage: independence observations");

    $display("COVERAGE: async_both_stopped=%0d async_one_stopped=%0d chatter=%0d",
             cov_async_both_stopped, cov_async_one_stopped, cov_chatter);
    $display("COVERAGE: two_edge_a=%0d two_edge_b=%0d first_consumer_a=%0d first_consumer_b=%0d",
             cov_two_edge_a, cov_two_edge_b, cov_first_consumer_a, cov_first_consumer_b);
    $display("COVERAGE: free_run=%0d independent=%0d", cov_free_run, cov_independent);
    $display("PASS: tb_reset_pair all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
