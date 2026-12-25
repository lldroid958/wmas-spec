// tb/tb_ul_ta_ctrl_edges.sv
// =============================================================================
// Task 53 (M2/M4 UL timing advance, B §13): ul_ta_ctrl deadband, clamp and
// signed-range sweep.  Standalone, self-checking, deterministic, Icarus
// (-g2012) compatible.
//
// Checks: synchronous active-low reset (priority over valid), inclusive
// deadband |err| <= 1 hold with -2/-1/0/+1/+2 boundary sweep, full 0->7->0
// ramp with every transition verified, pre-clamp direction at both rails
// (+2/+127 at 7, -2/-128 at 0), reserved 2'b10 never emitted, hold and
// single-cycle out_valid strobe with changing err while valid == 0, signed
// 8-bit extremes (-128/-127/+126/+127), and a 240-vector deterministic LCG
// sweep against an inline golden model with mid-sweep resets.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// A TB-side shadow ta (shadow_ta) is advanced only by the golden model, so a
// DUT state error cannot be masked by re-deriving expectations from DUT
// outputs.  The golden model uses |err| <= 1 and min/max clamping, a different
// expression than the RTL's sign-extended strict comparisons and guarded
// increment, so a shared typo cannot pass both.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 100 us
//   watchdog (schedule is ~4 us); TB-local constants 7/1 mirror
//   rtl/ul_ta_ctrl.sv and reference/wmas_ref/phy_ctrl_ta.py
//   (TA_MAX_SAMPLES / TA_TRACKING_ERROR_SAMPLES); LCG seed and multiplier are
//   TB choices, not repo parameters.  No params/*.yaml values are needed.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_ul_ta_ctrl_edges;

  reg clk = 1'b0;
  reg rst_n = 1'b0;
  reg valid = 1'b0;
  reg signed [7:0] timing_err_samples = 8'sd0;

  wire [2:0] ta_samples;
  wire [1:0] ta_adj_dir;
  wire out_valid;

  ul_ta_ctrl u_dut (
      .clk                (clk),
      .rst_n              (rst_n),
      .valid              (valid),
      .timing_err_samples (timing_err_samples),
      .ta_samples         (ta_samples),
      .ta_adj_dir         (ta_adj_dir),
      .out_valid          (out_valid)
  );

  always #5 clk = ~clk;

  // Reserved encoding must never appear, at any time (T3).
  always @(ta_adj_dir) begin
    if (ta_adj_dir === 2'b10)
      $fatal(1, "FAIL at %0t: reserved ta_adj_dir 2'b10 emitted", $time);
  end

  // ---- TB-independent golden model ----------------------------------------
  // Deadband via magnitude (inclusive), direction via sign; clamp via
  // min/max on a wide integer.  Deliberately different structure from the
  // RTL's 9-bit sign-extended strict > / < comparisons and guarded +-1.
  function automatic [1:0] gold_dir(input signed [7:0] e);
    integer ei;
    integer mag;
    begin
      ei = e;                       // sign-extend to 32 bits
      mag = (ei < 0) ? -ei : ei;    // -(-128) = 128, no 8-bit overflow
      if (mag <= 1)      gold_dir = 2'b00;
      else if (ei > 0)   gold_dir = 2'b01;
      else               gold_dir = 2'b11;
    end
  endfunction

  function automatic [2:0] gold_next(input [2:0] cur, input signed [7:0] e);
    integer t;
    begin
      t = cur;
      if (gold_dir(e) == 2'b01)      t = t + 1;
      else if (gold_dir(e) == 2'b11) t = t - 1;
      if (t < 0) t = 0;             // max(0, min(7, x)) clamp semantics
      if (t > 7) t = 7;
      gold_next = t[2:0];
    end
  endfunction

  reg [2:0] shadow_ta = 3'd0;       // advanced only by the golden model

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_reset_init = 0;
  integer cov_db_step_dn = 0;
  integer cov_db_hold    = 0;
  integer cov_db_step_up = 0;
  integer cov_ramp_up    = 0;
  integer cov_clamp_hi   = 0;
  integer cov_ramp_dn    = 0;
  integer cov_clamp_lo   = 0;
  integer cov_idle       = 0;
  integer cov_extreme    = 0;
  integer cov_strobe     = 0;
  integer cov_rand_valid = 0;
  integer cov_rand_idle  = 0;
  integer cov_reset_mid  = 0;

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~4 us deterministic schedule.
  initial begin
    #100000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  integer i;
  reg [31:0] lcg;
  reg [2:0] ta_h;
  reg [1:0] dir_h;
  reg [2:0] exp_ta;
  reg [1:0] exp_dir;

  // One accepted update plus the following valid == 0 cycle: verifies the
  // single-cycle out_valid pulse and hold under a changed err (requirement 4).
  task automatic upd(input signed [7:0] e);
    begin
      exp_dir = gold_dir(e);
      exp_ta  = gold_next(shadow_ta, e);
      @(negedge clk);
      valid = 1'b1;
      timing_err_samples = e;
      @(posedge clk); #1;
      check(out_valid === 1'b1, "upd: out_valid pulse on valid == 1");
      check(ta_adj_dir === exp_dir, "upd: ta_adj_dir matches golden model");
      check(ta_samples === exp_ta, "upd: ta_samples matches golden model");
      shadow_ta = exp_ta;
      @(negedge clk);
      valid = 1'b0;
      timing_err_samples = ~e;      // changed err must be ignored
      @(posedge clk); #1;
      check(out_valid === 1'b0, "upd: out_valid is a single-cycle pulse");
      check(ta_samples === shadow_ta, "upd: ta_samples held when valid == 0");
      check(ta_adj_dir === exp_dir, "upd: ta_adj_dir held when valid == 0");
      cov_strobe = cov_strobe + 1;
    end
  endtask

  // Idle cycles with changing err: nothing may move (requirement 4).
  task automatic idle(input integer cycles);
    begin
      for (i = 0; i < cycles; i = i + 1) begin
        ta_h = ta_samples;
        dir_h = ta_adj_dir;
        @(negedge clk);
        valid = 1'b0;
        timing_err_samples = 127 - i * 37;  // varying err each cycle
        @(posedge clk); #1;
        check(out_valid === 1'b0, "idle: out_valid == 0");
        check(ta_samples === ta_h, "idle: ta_samples held");
        check(ta_adj_dir === dir_h, "idle: ta_adj_dir held");
        cov_idle = cov_idle + 1;
      end
    end
  endtask

  // Synchronous reset with valid and a large err asserted: reset must win.
  task automatic do_reset;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      valid = 1'b1;
      timing_err_samples = 8'sd127;
      @(posedge clk); #1;
      check(ta_samples === 3'd0, "reset: ta_samples == 0");
      check(ta_adj_dir === 2'b00, "reset: ta_adj_dir == 2'b00");
      check(out_valid === 1'b0, "reset: out_valid == 0 (reset beats valid)");
      shadow_ta = 3'd0;
      @(negedge clk);
      rst_n = 1'b1;
      valid = 1'b0;
      timing_err_samples = 8'sd0;
    end
  endtask

  // One deterministic sweep cycle checked against the golden model.
  task automatic rand_cycle(input bit v, input signed [7:0] e);
    begin
      ta_h = ta_samples;
      dir_h = ta_adj_dir;
      @(negedge clk);
      valid = v;
      timing_err_samples = e;
      @(posedge clk); #1;
      if (v) begin
        exp_dir = gold_dir(e);
        exp_ta  = gold_next(shadow_ta, e);
        check(out_valid === 1'b1, "sweep: out_valid pulse on valid == 1");
        check(ta_adj_dir === exp_dir, "sweep: ta_adj_dir matches model");
        check(ta_samples === exp_ta, "sweep: ta_samples matches model");
        shadow_ta = exp_ta;
        cov_rand_valid = cov_rand_valid + 1;
      end else begin
        check(out_valid === 1'b0, "sweep: out_valid == 0 when valid == 0");
        check(ta_samples === ta_h, "sweep: ta_samples held");
        check(ta_adj_dir === dir_h, "sweep: ta_adj_dir held");
        cov_rand_idle = cov_rand_idle + 1;
      end
    end
  endtask

  initial begin
    // ---- Phase 0: synchronous reset (requirement 1) -----------------------
    repeat (3) @(posedge clk); #1;
    check(ta_samples === 3'd0, "init: ta_samples == 0");
    check(ta_adj_dir === 2'b00, "init: ta_adj_dir == 2'b00");
    check(out_valid === 1'b0, "init: out_valid == 0");
    @(negedge clk);
    valid = 1'b1;                 // reset must win over valid
    timing_err_samples = 8'sd127;
    @(posedge clk); #1;
    check(ta_samples === 3'd0, "init: reset beats valid, ta_samples == 0");
    check(ta_adj_dir === 2'b00, "init: reset beats valid, dir == 00");
    check(out_valid === 1'b0, "init: reset beats valid, out_valid == 0");
    @(negedge clk);
    rst_n = 1'b1;
    valid = 1'b0;
    timing_err_samples = 8'sd0;
    cov_reset_init = cov_reset_init + 1;

    // ---- Phase 1: deadband boundaries (requirement 2) ---------------------
    // Ramp to ta = 4 so both step directions are observable unclamped.
    for (i = 0; i < 4; i = i + 1) begin
      upd(8'sd2);
      check(ta_samples == i + 1, "db prep: +2 steps 0 -> 4");
      check(ta_adj_dir === 2'b01, "db prep: dir +1");
      cov_ramp_up = cov_ramp_up + 1;
    end
    upd(-8'sd2);                  // -1 step: 4 -> 3
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b11, "db: -2 steps down");
    cov_db_step_dn = cov_db_step_dn + 1;
    upd(-8'sd1);                  // inclusive boundary: hold
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b00, "db: -1 holds");
    cov_db_hold = cov_db_hold + 1;
    upd(8'sd0);                   // hold
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b00, "db: 0 holds");
    cov_db_hold = cov_db_hold + 1;
    upd(8'sd1);                   // inclusive boundary: hold
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b00, "db: +1 holds");
    cov_db_hold = cov_db_hold + 1;
    upd(8'sd2);                   // +1 step: 3 -> 4
    check(ta_samples === 3'd4 && ta_adj_dir === 2'b01, "db: +2 steps up");
    cov_db_step_up = cov_db_step_up + 1;

    // ---- Phase 2: full ramp and pre-clamp saturation (requirement 3) ------
    for (i = 4; i < 7; i = i + 1) begin
      upd(8'sd2);
      check(ta_samples == i + 1, "ramp up: every transition 4 -> 7");
      check(ta_adj_dir === 2'b01, "ramp up: dir +1");
      cov_ramp_up = cov_ramp_up + 1;
    end
    check(ta_samples === 3'd7, "ramp up: reached TA_MAX == 7");
    upd(8'sd2);                   // pre-clamp: dir still +1, ta pinned at 7
    check(ta_samples === 3'd7 && ta_adj_dir === 2'b01,
          "clamp hi: +2 at 7 keeps dir +1, ta pinned");
    cov_clamp_hi = cov_clamp_hi + 1;
    upd(8'sd127);
    check(ta_samples === 3'd7 && ta_adj_dir === 2'b01,
          "clamp hi: +127 at 7 keeps dir +1, ta pinned");
    cov_clamp_hi = cov_clamp_hi + 1;
    for (i = 7; i > 0; i = i - 1) begin
      upd(-8'sd2);
      check(ta_samples == i - 1, "ramp down: every transition 7 -> 0");
      check(ta_adj_dir === 2'b11, "ramp down: dir -1");
      cov_ramp_dn = cov_ramp_dn + 1;
    end
    check(ta_samples === 3'd0, "ramp down: reached 0");
    upd(-8'sd2);                  // pre-clamp: dir still -1, ta pinned at 0
    check(ta_samples === 3'd0 && ta_adj_dir === 2'b11,
          "clamp lo: -2 at 0 keeps dir -1, ta pinned");
    cov_clamp_lo = cov_clamp_lo + 1;
    upd(-8'sd128);
    check(ta_samples === 3'd0 && ta_adj_dir === 2'b11,
          "clamp lo: -128 at 0 keeps dir -1, ta pinned");
    cov_clamp_lo = cov_clamp_lo + 1;

    // ---- Phase 3: hold and strobe (requirement 4) -------------------------
    // upd() already checks the pulse low cycle after every update; add a
    // dedicated idle window with changing err at a nonzero ta.
    upd(8'sd2);
    cov_ramp_up = cov_ramp_up + 1;
    check(ta_samples === 3'd1, "idle prep: ta == 1");
    idle(8);
    check(ta_samples === 3'd1, "idle: ta still 1 after window");

    // ---- Phase 4: signed 8-bit extremes (requirement 5) -------------------
    for (i = 0; i < 3; i = i + 1) begin
      upd(8'sd127);               // ramp 1 -> 4 with max positive err
      cov_ramp_up = cov_ramp_up + 1;
    end
    check(ta_samples === 3'd4, "extreme prep: ta == 4");
    upd(-8'sd128);                // most negative: single -1 step, no wrap
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b11, "extreme: -128");
    cov_extreme = cov_extreme + 1;
    upd(-8'sd127);
    check(ta_samples === 3'd2 && ta_adj_dir === 2'b11, "extreme: -127");
    cov_extreme = cov_extreme + 1;
    upd(8'sd126);
    check(ta_samples === 3'd3 && ta_adj_dir === 2'b01, "extreme: +126");
    cov_extreme = cov_extreme + 1;
    upd(8'sd127);
    check(ta_samples === 3'd4 && ta_adj_dir === 2'b01, "extreme: +127");
    cov_extreme = cov_extreme + 1;

    // ---- Phase 5: deterministic LCG sweep (requirement 6) -----------------
    // 240 vectors: 236 model-checked random cycles + 4 mid-sweep resets.
    // err = lcg[15:8] (signed), valid = lcg[16]; reset every 60th vector.
    lcg = 32'h53535353;           // ASSUMPTION: TB-local seed, not a repo value
    for (i = 0; i < 240; i = i + 1) begin
      lcg = lcg * 32'd1664525 + 32'd1013904223;
      if (i % 60 == 59) begin
        do_reset;
        cov_reset_mid = cov_reset_mid + 1;
      end else begin
        rand_cycle(lcg[16], lcg[15:8]);
      end
    end
    check(cov_rand_valid + cov_rand_idle == 236, "sweep: 236 random cycles");

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset_init == 1,  "coverage: initial reset");
    check(cov_db_step_dn == 1,  "coverage: deadband -2 step");
    check(cov_db_hold == 3,     "coverage: deadband holds (-1/0/+1)");
    check(cov_db_step_up == 1,  "coverage: deadband +2 step");
    check(cov_ramp_up == 11,    "coverage: up steps");
    check(cov_clamp_hi == 2,    "coverage: pre-clamp at 7");
    check(cov_ramp_dn == 7,     "coverage: down steps");
    check(cov_clamp_lo == 2,    "coverage: pre-clamp at 0");
    check(cov_idle == 8,        "coverage: idle cycles");
    check(cov_extreme == 4,     "coverage: signed extremes");
    check(cov_strobe == 31,     "coverage: update+strobe pairs");
    check(cov_reset_mid == 4,   "coverage: mid-sweep resets");
    check(cov_rand_valid == 120, "coverage: sweep valid cycles");
    check(cov_rand_idle == 116,  "coverage: sweep idle cycles");

    $display("COVERAGE: reset_init=%0d db_step_dn=%0d db_hold=%0d db_step_up=%0d",
             cov_reset_init, cov_db_step_dn, cov_db_hold, cov_db_step_up);
    $display("COVERAGE: ramp_up=%0d clamp_hi=%0d ramp_dn=%0d clamp_lo=%0d",
             cov_ramp_up, cov_clamp_hi, cov_ramp_dn, cov_clamp_lo);
    $display("COVERAGE: idle=%0d extreme=%0d strobe=%0d reset_mid=%0d",
             cov_idle, cov_extreme, cov_strobe, cov_reset_mid);
    $display("COVERAGE: rand_valid=%0d rand_idle=%0d", cov_rand_valid, cov_rand_idle);
    $display("PASS: tb_ul_ta_ctrl_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
