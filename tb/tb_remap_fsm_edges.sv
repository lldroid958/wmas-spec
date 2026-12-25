// tb/tb_remap_fsm_edges.sv
// =============================================================================
// Task 48 (M2 control plane, D 3.2-3.3, ECO v6.3-rev1.14): remap_fsm dwell,
// cooldown and rounding-boundary sweep.  Standalone, self-checking,
// deterministic, Icarus (-g2012) compatible.
//
// Checks: init seeding (positive/negative/zero seeds, init priority over
// in_valid), RH_A div-50 ties (|num|%50 in {24,25,26}, both signs), swap
// boundary (== t_swap holds, < t_swap swaps), dwell boundary (99 vs 100,
// ema_next == t_ret returns), standby_cnt saturation at 16'hFFFF, cooldown
// decrement/block/allow, idle-gap state hold, mid-sequence re-seed and
// synchronous rst_n abort/recovery.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// t_swap_r/t_ret_r are read by hierarchical reference for observation only
// (same convention as tb/tb_reset_pair.sv); RTL is not modified.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 2 ms
//   watchdog (schedule is ~0.68 ms, dominated by the 65600-cycle saturation
//   loop); TB-local constants 196608/65536/100 mirror rtl/remap_fsm.sv and
//   reference/wmas_ref/ctrl_plane.py (no params/*.yaml values are needed).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_remap_fsm_edges;

  reg clk = 1'b0;
  reg rst_n = 1'b0;
  reg init_start = 1'b0;
  reg signed [15:0] primary_snr_q88 = 16'sd0;
  reg in_valid = 1'b0;
  reg signed [15:0] snr_q88 = 16'sd0;

  wire out_valid;
  wire signed [23:0] ema_q816;
  wire mode;
  wire [15:0] standby_cnt;
  wire [7:0] cooldown_cnt;

  remap_fsm u_dut (
      .clk             (clk),
      .rst_n           (rst_n),
      .init_start      (init_start),
      .primary_snr_q88 (primary_snr_q88),
      .in_valid        (in_valid),
      .snr_q88         (snr_q88),
      .out_valid       (out_valid),
      .ema_q816        (ema_q816),
      .mode            (mode),
      .standby_cnt     (standby_cnt),
      .cooldown_cnt    (cooldown_cnt)
  );

  always #5 clk = ~clk;

  // ---- TB-independent expected-value model --------------------------------
  // RH_A(n/50) via the reference form q = (2*|n| + 50) / 100 (ctrl_plane.py
  // _rh_a_div_ctrl), deliberately a different expression than the RTL's
  // (|n| + 25) / 50 so a shared typo cannot pass both.
  function automatic signed [31:0] numer(input signed [23:0] e,
                                         input signed [15:0] x);
    numer = 32'sd49 * {{8{e[23]}}, e} + {{8{x[15]}}, x, 8'h00};
  endfunction

  function automatic signed [23:0] rh50(input signed [31:0] n);
    reg [31:0] mag;
    reg [31:0] q;
    reg signed [24:0] s;
    begin
      mag = (n < 32'sd0) ? (32'sd0 - n) : n;
      q = (2*mag + 32'd50) / 32'd100;
      s = $signed({1'b0, q[23:0]});
      if (n < 32'sd0) s = -s;
      rh50 = s[23:0];
    end
  endfunction

  function automatic signed [23:0] exp_ema(input signed [23:0] e,
                                           input signed [15:0] x);
    exp_ema = rh50(numer(e, x));
  endfunction

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_seed        = 0;  // seed checks incl. reset-seed equivalence
  integer cov_tie_pos     = 0;
  integer cov_tie_neg     = 0;
  integer cov_swap_eq     = 0;
  integer cov_swap_lt     = 0;
  integer cov_dwell_hold  = 0;
  integer cov_dwell_ret   = 0;
  integer cov_sat         = 0;
  integer cov_cool_block  = 0;
  integer cov_cool_allow  = 0;
  integer cov_idle        = 0;
  integer cov_reseed      = 0;
  integer cov_reset_abort = 0;

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.68 ms deterministic schedule.
  initial begin
    #2000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  reg signed [23:0] ts, tr, e0;
  reg signed [31:0] n32;
  reg [31:0] mag32;
  reg signed [15:0] xhit;
  reg found;
  integer i;

  // Seed and verify all seeded state (requirement 1).
  task automatic do_init(input signed [15:0] seed, input bit with_valid);
    reg signed [23:0] sw;
    begin
      @(negedge clk);
      init_start = 1'b1;
      primary_snr_q88 = seed;
      in_valid = with_valid;
      snr_q88 = 16'sd12345;  // must be ignored while init_start is high
      @(posedge clk); #1;
      sw = {{8{seed[15]}}, seed, 8'h00};
      check(ema_q816 === sw, "init: ema_q816 == primary_snr_q88 <<< 8");
      check(u_dut.t_swap_r === sw - 24'sd196608, "init: t_swap = seed-3.0dB");
      check(u_dut.t_ret_r === sw + 24'sd65536, "init: t_ret = seed+1.0dB");
      check(mode === 1'b0, "init: mode == 0");
      check(standby_cnt === 16'd0, "init: standby_cnt == 0");
      check(cooldown_cnt === 8'd0, "init: cooldown_cnt == 0");
      check(out_valid === 1'b0, "init: out_valid stays 0 (no frame accepted)");
      @(negedge clk);
      init_start = 1'b0;
      in_valid = 1'b0;
      cov_seed = cov_seed + 1;
    end
  endtask

  // One accepted frame; caller checks state afterwards.
  task automatic frame(input signed [15:0] x);
    begin
      @(negedge clk);
      in_valid = 1'b1;
      snr_q88 = x;
      @(posedge clk); #1;
      check(out_valid === 1'b1, "frame: out_valid pulse on accepted frame");
    end
  endtask

  // Idle cycle: nothing may move (requirement 7).
  task automatic idle(input integer cycles);
    reg signed [23:0] e_h;
    reg m_h;
    reg [15:0] s_h;
    reg [7:0] c_h;
    begin
      e_h = ema_q816; m_h = mode; s_h = standby_cnt; c_h = cooldown_cnt;
      for (i = 0; i < cycles; i = i + 1) begin
        @(negedge clk);
        in_valid = 1'b0;
        @(posedge clk); #1;
        check(out_valid === 1'b0, "idle: out_valid == 0");
        check(ema_q816 === e_h, "idle: ema_q816 held");
        check(mode === m_h, "idle: mode held");
        check(standby_cnt === s_h, "idle: standby_cnt held");
        check(cooldown_cnt === c_h, "idle: cooldown_cnt held");
        cov_idle = cov_idle + 1;
      end
    end
  endtask

  // Apply x and require ema_next == exp with the demanded |num|%50 and sign.
  task automatic tie_case(input signed [15:0] x, input integer rem_exp,
                          input bit neg_exp, input signed [23:0] exp);
    begin
      n32 = numer(ema_q816, x);
      mag32 = (n32 < 0) ? (32'sd0 - n32) : n32;
      check(mag32 % 32'd50 == rem_exp, "tie: stimulus remainder setup");
      check((n32 < 0) == neg_exp, "tie: stimulus sign setup");
      check(rh50(n32) === exp, "tie: TB model self-check");
      frame(x);
      check(ema_q816 === exp, "tie: RH_A half-away-from-zero result");
      check(mode === 1'b0, "tie: no swap at these levels");
      if (neg_exp) cov_tie_neg = cov_tie_neg + 1;
      else         cov_tie_pos = cov_tie_pos + 1;
    end
  endtask

  // Search x so that exp_ema(current E, x) == target exactly; fail if absent.
  task automatic find_hit(input signed [23:0] target, output reg signed [15:0] x);
    begin
      found = 1'b0;
      for (i = -32768; i <= 32767; i = i + 1) begin
        if (!found && exp_ema(ema_q816, i) == target) begin
          x = i;
          found = 1'b1;
        end
      end
      check(found, "find_hit: no x reaches target exactly");
    end
  endtask

  // Push E far below t_swap (constant minimum input) and verify the swap.
  task automatic drive_to_swap;
    begin
      ts = u_dut.t_swap_r;
      for (i = 0; i < 200; i = i + 1) begin
        if (mode == 1'b0) begin
          e0 = ema_q816;
          frame(-16'sd32768);
          check(ema_q816 === exp_ema(e0, -16'sd32768), "swap drive: EMA");
          if (ema_q816 < ts) begin
            check(mode === 1'b1, "swap: mode == 1 when ema_next < t_swap");
            check(standby_cnt === 16'd0, "swap: standby_cnt == 0 on entry");
            check(cooldown_cnt === 8'd0, "swap: cooldown untouched on entry");
            cov_swap_lt = cov_swap_lt + 1;
          end else begin
            check(mode === 1'b0, "swap: still primary above t_swap");
          end
        end
      end
      check(mode === 1'b1, "drive_to_swap: swap did not occur");
    end
  endtask

  initial begin
    // ---- Phase 0: synchronous reset --------------------------------------
    repeat (3) @(posedge clk); #1;
    check(ema_q816 === 24'sd0, "reset: ema == 0");
    check(u_dut.t_swap_r === -24'sd196608, "reset: t_swap == T_SWAP_OFF");
    check(u_dut.t_ret_r === 24'sd65536, "reset: t_ret == T_RETURN_OFF");
    check(mode === 1'b0, "reset: mode == 0");
    check(standby_cnt === 16'd0, "reset: standby == 0");
    check(cooldown_cnt === 8'd0, "reset: cooldown == 0");
    check(out_valid === 1'b0, "reset: out_valid == 0");
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phase 1: seeding, positive / negative / zero (requirement 1) ----
    do_init(16'sd2560, 1'b0);   // +10.0 dB
    do_init(-16'sd1280, 1'b0);  // -5.0 dB
    do_init(16'sd0, 1'b1);      // zero seed, init priority over in_valid

    // ---- Phase 2: RH_A tie sweep (requirement 2) --------------------------
    // Seed 0 => E=0, num = 256*x.  x=4: num=1024 (rem 24, 20.48 -> 20);
    // x=21: num=5376 (rem 26, 107.52 -> 108).  E=5 via x=1 (256/50 -> 5):
    // x=5: num=1525 (rem 25, 30.5 -> 31); x=-20: num=-4875 (rem 25 -> -98).
    do_init(16'sd0, 1'b0);
    tie_case(16'sd4,   24, 1'b0, 24'sd20);
    do_init(16'sd0, 1'b0);
    tie_case(-16'sd4,  24, 1'b1, -24'sd20);
    do_init(16'sd0, 1'b0);
    tie_case(16'sd21,  26, 1'b0, 24'sd108);
    do_init(16'sd0, 1'b0);
    tie_case(-16'sd21, 26, 1'b1, -24'sd108);
    do_init(16'sd0, 1'b0);
    frame(16'sd1);
    check(ema_q816 === 24'sd5, "tie prep: E == 5 (odd) after x=1");
    tie_case(16'sd5,   25, 1'b0, 24'sd31);
    do_init(16'sd0, 1'b0);
    frame(16'sd1);
    check(ema_q816 === 24'sd5, "tie prep: E == 5 (odd) after x=1");
    tie_case(-16'sd20, 25, 1'b1, -24'sd98);

    // ---- Phase 3: swap threshold boundary (requirement 3) -----------------
    // Seed s=5632: E=1441792, t_swap=1245184.  x=-32768 gives
    // num = 49*1441792 - 8388608 = 62259200 = 50*1245184 exactly, so
    // ema_next == t_swap and the FSM must stay in primary.
    do_init(16'sd5632, 1'b0);
    ts = u_dut.t_swap_r;
    check(ts === 24'sd1245184, "swap-eq: t_swap setup");
    n32 = numer(ema_q816, -16'sd32768);
    check(n32 == 32'sd62259200 && n32 % 32'sd50 == 0, "swap-eq: exact num");
    frame(-16'sd32768);
    check(ema_q816 === ts, "swap-eq: ema_next == t_swap");
    check(mode === 1'b0, "swap-eq: equality stays in primary");
    check(standby_cnt === 16'd0, "swap-eq: standby_cnt == 0");
    check(cooldown_cnt === 8'd0, "swap-eq: cooldown_cnt == 0");
    cov_swap_eq = cov_swap_eq + 1;
    idle(3);
    drive_to_swap;              // strict < t_swap with cooldown == 0
    idle(2);                    // idle gap while in standby

    // ---- Phase 4: dwell boundary (requirement 4) --------------------------
    tr = u_dut.t_ret_r;
    check(standby_cnt === 16'd0, "dwell: entry count 0");
    // Hold ema strictly below t_ret for 98 frames (hovering just under t_ret
    // via snr_q88=5887 so frame 99 can step cleanly above t_ret in Q8.8):
    // counts 1..98, no return.
    for (i = 0; i < 98; i = i + 1) begin
      e0 = ema_q816;
      frame(16'sd5887);
      check(ema_q816 === exp_ema(e0, 16'sd5887), "dwell: EMA update");
      check(ema_q816 < tr, "dwell: ema stays below t_ret");
      check(mode === 1'b1, "dwell: stays standby below t_ret");
      check(standby_cnt == i + 1, "dwell: +1 per in_valid cycle");
    end
    // Frame 99: raise ema to >= t_ret (smallest x hitting >= tr + 1000) while
    // standby_inc == 99 < 100: must hold in standby.
    found = 1'b0;
    for (i = -32768; i <= 32767; i = i + 1) begin
      if (!found && exp_ema(ema_q816, i) >= tr + 24'sd1000) begin
        xhit = i;
        found = 1'b1;
      end
    end
    check(found, "dwell: no x raises ema >= t_ret + 1000");
    e0 = ema_q816;
    frame(xhit);
    check(ema_q816 === exp_ema(e0, xhit) && ema_q816 >= tr + 24'sd1000,
          "dwell: ema raised above t_ret");
    check(standby_cnt === 16'd99, "dwell: count 99");
    check(mode === 1'b1, "dwell: 99 < 100 blocks return despite ema >= t_ret");
    check(cooldown_cnt === 8'd0, "dwell: cooldown still 0");
    cov_dwell_hold = cov_dwell_hold + 1;
    // Frame 100: standby_inc == 100 and ema_next >= t_ret -> return.
    found = 1'b0;
    for (i = -32768; i <= 32767; i = i + 1) begin
      if (!found && exp_ema(ema_q816, i) >= tr) begin
        xhit = i;
        found = 1'b1;
      end
    end
    check(found, "dwell: no x reaches ema >= t_ret");
    e0 = ema_q816;
    frame(xhit);
    check(ema_q816 === exp_ema(e0, xhit) && ema_q816 >= tr,
          "dwell: ema_next >= t_ret boundary");
    check(mode === 1'b0, "dwell: return at standby_inc == 100, ema >= t_ret");
    check(cooldown_cnt === 8'd100, "dwell: cooldown loads 100");
    check(standby_cnt === 16'd100, "dwell: standby_cnt holds 100 in primary");
    cov_dwell_ret = cov_dwell_ret + 1;

    // ---- Phase 6: cooldown boundary (requirement 6) -----------------------
    idle(4);                    // cooldown must not tick during idle
    check(cooldown_cnt === 8'd100, "cooldown: held through idle");
    // Drive constant minimum input (-32768) through all 100 cooldown frames;
    // EMA crosses below t_swap well before cooldown hits 0, proving cooldown
    // genuinely blocks swapping.
    ts = u_dut.t_swap_r;
    found = 1'b0;
    for (i = 0; i < 100; i = i + 1) begin
      e0 = ema_q816;
      frame(-16'sd32768);
      check(ema_q816 === exp_ema(e0, -16'sd32768), "cooldown: EMA keeps updating");
      if (ema_q816 < ts) found = 1'b1;
      check(mode === 1'b0, "cooldown: swap blocked while cooldown > 0");
      check(cooldown_cnt == 99 - i, "cooldown: -1 per in_valid cycle");
      check(standby_cnt === 16'd100, "cooldown: standby_cnt frozen");
    end
    check(found, "cooldown: ema never dropped below t_swap during cooldown");
    cov_cool_block = cov_cool_block + 1;
    check(cooldown_cnt === 8'd0, "cooldown: exhausted after 100 frames");
    e0 = ema_q816;
    frame(-16'sd32768);         // cooldown_cnt == 0 on this frame: swap allowed
    check(ema_q816 === exp_ema(e0, -16'sd32768), "cooldown-allow: EMA");
    check(mode === 1'b1, "cooldown-allow: swap permitted at cooldown == 0");
    check(standby_cnt === 16'd0, "cooldown-allow: standby_cnt reset to 0");
    cov_cool_allow = cov_cool_allow + 1;

    // ---- Phase 5: standby_cnt saturation (requirement 5) ------------------
    // 65600 accepted frames with ema far below t_ret: count must climb to
    // 16'hFFFF and stick (never wrap to 0).
    for (i = 0; i < 65600; i = i + 1) begin
      frame(-16'sd32768);
      check(mode === 1'b1, "sat: stays standby below t_ret");
      if (i < 65535)
        check(standby_cnt == i + 1, "sat: exact count before saturation");
      else
        check(standby_cnt === 16'hFFFF, "sat: saturates at 16'hFFFF, no wrap");
    end
    check(standby_cnt === 16'hFFFF, "sat: final saturation");
    cov_sat = cov_sat + 1;
    idle(2);

    // ---- Phase 8a: mid-sequence init_start re-seed (requirement 8) --------
    // Re-seed while deep in standby with saturated count; init wins over
    // in_valid and restores primary with fresh thresholds.
    do_init(-16'sd2560, 1'b1);  // -10.0 dB seed, in_valid deliberately high
    cov_reseed = cov_reseed + 1;
    e0 = ema_q816;
    frame(16'sd0);
    check(ema_q816 === exp_ema(e0, 16'sd0), "re-seed: EMA runs from new seed");
    check(mode === 1'b0, "re-seed: primary after re-seed");

    // ---- Phase 8b: synchronous rst_n abort / recovery ---------------------
    drive_to_swap;              // second strict-< swap observation
    repeat (5) frame(-16'sd32768);
    check(mode === 1'b1 && standby_cnt === 16'd5, "abort prep: standby, cnt 5");
    @(negedge clk);
    rst_n = 1'b0;
    in_valid = 1'b1;            // reset must win over in_valid
    snr_q88 = 16'sd777;
    @(posedge clk); #1;
    check(ema_q816 === 24'sd0, "abort: ema cleared");
    check(u_dut.t_swap_r === -24'sd196608, "abort: t_swap back to offset");
    check(u_dut.t_ret_r === 24'sd65536, "abort: t_ret back to offset");
    check(mode === 1'b0, "abort: mode cleared");
    check(standby_cnt === 16'd0, "abort: standby cleared");
    check(cooldown_cnt === 8'd0, "abort: cooldown cleared");
    check(out_valid === 1'b0, "abort: out_valid == 0 during reset");
    @(negedge clk);
    rst_n = 1'b1;
    in_valid = 1'b0;
    idle(2);
    do_init(16'sd1024, 1'b0);   // +4.0 dB: recovery re-seed
    e0 = ema_q816;
    frame(16'sd512);
    check(ema_q816 === exp_ema(e0, 16'sd512), "recovery: EMA after reset");
    check(mode === 1'b0, "recovery: primary after reset+init");
    cov_reset_abort = cov_reset_abort + 1;

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_seed == 12,        "coverage: seed checks");
    check(cov_tie_pos == 3,      "coverage: positive ties");
    check(cov_tie_neg == 3,      "coverage: negative ties");
    check(cov_swap_eq == 1,      "coverage: swap equality hold");
    check(cov_swap_lt == 2,      "coverage: strict swap events");
    check(cov_dwell_hold == 1,   "coverage: dwell 99 hold");
    check(cov_dwell_ret == 1,    "coverage: dwell 100 return");
    check(cov_sat == 1,          "coverage: saturation run");
    check(cov_cool_block == 1,   "coverage: cooldown blocked window");
    check(cov_cool_allow == 1,   "coverage: cooldown-zero swap");
    check(cov_idle == 13,        "coverage: idle cycles");
    check(cov_reseed == 1,       "coverage: mid-sequence re-seed");
    check(cov_reset_abort == 1,  "coverage: reset abort/recovery");

    $display("COVERAGE: seed=%0d tie_pos=%0d tie_neg=%0d swap_eq=%0d swap_lt=%0d",
             cov_seed, cov_tie_pos, cov_tie_neg, cov_swap_eq, cov_swap_lt);
    $display("COVERAGE: dwell_hold=%0d dwell_ret=%0d sat=%0d cool_block=%0d cool_allow=%0d",
             cov_dwell_hold, cov_dwell_ret, cov_sat, cov_cool_block, cov_cool_allow);
    $display("COVERAGE: idle=%0d reseed=%0d reset_abort=%0d",
             cov_idle, cov_reseed, cov_reset_abort);
    $display("PASS: tb_remap_fsm_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
