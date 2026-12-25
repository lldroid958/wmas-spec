// tb/tb_plc_band0_edges.sv
// =============================================================================
// Task 50 (M2 codec, C §9 / C §10 / D5): plc_band0 tier, micro-fade, clamp
// and reset sweep.  Standalone, self-checking, deterministic, Icarus (-g2012)
// compatible.
//
// Checks: accept->o_valid latency 9 clk in every mode (PASS, T1, T2, T3,
// fade /12, fade /108), o_busy high for the whole 9-cycle run, o_valid /
// o_relock 1-cycle pulses aligned with each other, relock only on the first
// valid frame after >=1 loss; Tier-1 clamp(2*last-prev, +-2^28 raw) at and
// beyond both clamp boundaries with no wraparound; Tier-2 exact
// RH_A((11-lost)*last/9) for lost 3..10 incl. negative lanes and remainder
// 4/5 half-way cases; Tier-3 hard silence for lost >= 11; exact single-
// rounding recovery fades RH_A((a*new+(12-a)*snap)/12) and
// RH_A((9a*new+(12-a)*g*last)/108) with a=1..12 over two frames then clean
// pass-through; re-loss at rem_r==6 re-triggers a full fade; synchronous
// rst_n abort mid-run clears all outputs and recovers exactly.
//
// The expected-value model is TB-independent: RH_A(n/d) is computed as
// (2*|n|+d)/(2*d) (reference form, same convention as tb_remap_fsm_edges),
// deliberately a different expression than the RTL's reciprocal multiplies
// so a shared typo cannot pass both.  All arithmetic is 64-bit integer.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// rem_r is read by hierarchical reference for observation only (same
// convention as tb/tb_remap_fsm_edges.sv); RTL is not modified.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 2 ms
//   watchdog (schedule is ~15 us); TB-local constants 268435456 (2^28 raw
//   clamp), 9/12/108 denominators, latency 9 and II 10 mirror rtl/plc_band0.sv
//   (A-PLC-1..9; PLC is not pinned in params/*.yaml, no params are loaded).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_plc_band0_edges;

  reg clk = 1'b0;
  reg rst_n = 1'b0;
  reg i_valid = 1'b0;
  reg i_b0_en = 1'b0;
  reg [185:0] i_x_flat = 186'd0;

  wire o_busy;
  wire o_valid;
  wire [185:0] o_x_flat;
  wire [1:0] o_tier;
  wire [15:0] o_lost_frames;
  wire o_relock;

  plc_band0 u_dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .i_valid      (i_valid),
      .i_b0_en      (i_b0_en),
      .i_x_flat     (i_x_flat),
      .o_busy       (o_busy),
      .o_valid      (o_valid),
      .o_x_flat     (o_x_flat),
      .o_tier       (o_tier),
      .o_lost_frames(o_lost_frames),
      .o_relock     (o_relock)
  );

  always #5 clk = ~clk;

  // ---- Coverage counters (exact deterministic counts asserted at the end) --
  integer cov_frames       = 0;
  integer cov_busy         = 0;
  integer cov_pass         = 0;
  integer cov_loss         = 0;
  integer cov_t1           = 0;
  integer cov_t2           = 0;
  integer cov_t3           = 0;
  integer cov_clamp_pos    = 0;
  integer cov_clamp_neg    = 0;
  integer cov_fade12       = 0;
  integer cov_fade108      = 0;
  integer cov_relock       = 0;
  integer cov_refade       = 0;
  integer cov_reset_abort  = 0;
  integer cov_t2_rem0      = 0;
  integer cov_t2_down_pos  = 0;
  integer cov_t2_down_neg  = 0;
  integer cov_t2_up_pos    = 0;
  integer cov_t2_up_neg    = 0;
  integer cov_f108_tie_pos = 0;
  integer cov_f108_tie_neg = 0;

  // ---- TB-independent expected-value model (64-bit integer) ----------------
  localparam signed [63:0] CLIP64 = 64'sd268435456;  // 2^28 raw

  function automatic signed [30:0] t1_exp(input signed [30:0] l,
                                          input signed [30:0] p);
    reg signed [63:0] pr;
    begin
      pr = 64'sd2 * l - p;
      if      (pr >  CLIP64) t1_exp = 31'sd268435456;
      else if (pr < -CLIP64) t1_exp = -31'sd268435456;
      else                   t1_exp = pr[30:0];
    end
  endfunction

  // RH_A half-away-from-zero via q = (2*|n| + d) / (2*d), independent of the
  // RTL's (|n|+off)*reciprocal>>shift form.
  function automatic signed [30:0] rh_a(input signed [63:0] n,
                                        input integer d);
    reg [63:0] mag, q;
    reg signed [63:0] s;
    begin
      mag = (n < 64'sd0) ? (64'd0 - n) : n;
      q = (2*mag + d) / (2*d);
      s = q;
      if (n < 64'sd0) s = -s;
      rh_a = s[30:0];
    end
  endfunction

  function automatic [185:0] pack6(input signed [30:0] v0,
                                   input signed [30:0] v1,
                                   input signed [30:0] v2,
                                   input signed [30:0] v3,
                                   input signed [30:0] v4,
                                   input signed [30:0] v5);
    pack6 = {v5, v4, v3, v2, v1, v0};
  endfunction

  // ---- TB history / expectation state ---------------------------------------
  reg signed [30:0] prev6 [0:5];
  reg signed [30:0] last6 [0:5];
  reg signed [33:0] snap6 [0:5];   // tier-2 snapshot needs 34s (g*last)
  reg signed [30:0] exp6  [0:5];
  string phase_tag = "init";

  function automatic [185:0] pack_exp;
    pack_exp = {exp6[5], exp6[4], exp6[3], exp6[2], exp6[1], exp6[0]};
  endfunction

  task automatic set_hist(input [185:0] pv, input [185:0] lt);
    integer j;
    begin
      for (j = 0; j < 6; j = j + 1) begin
        prev6[j] = pv[j*31 +: 31];
        last6[j] = lt[j*31 +: 31];
      end
    end
  endtask

  task automatic exp_t1_flat;
    integer j;
    begin
      for (j = 0; j < 6; j = j + 1) exp6[j] = t1_exp(last6[j], prev6[j]);
    end
  endtask

  task automatic exp_t2_flat(input integer ln);
    integer j, g, r;
    reg signed [63:0] n;
    reg [63:0] mag;
    begin
      g = 11 - ln;
      for (j = 0; j < 6; j = j + 1) begin
        n = g * last6[j];
        exp6[j] = rh_a(n, 9);
        mag = (n < 64'sd0) ? (64'd0 - n) : n;
        r = mag % 9;
        if (r == 0) cov_t2_rem0 = cov_t2_rem0 + 1;
        if (r == 4) begin
          if (n < 64'sd0) cov_t2_down_neg = cov_t2_down_neg + 1;
          else            cov_t2_down_pos = cov_t2_down_pos + 1;
        end
        if (r == 5) begin
          if (n < 64'sd0) cov_t2_up_neg = cov_t2_up_neg + 1;
          else            cov_t2_up_pos = cov_t2_up_pos + 1;
        end
      end
    end
  endtask

  task automatic exp_zero_flat;
    integer j;
    begin
      for (j = 0; j < 6; j = j + 1) exp6[j] = 31'sd0;
    end
  endtask

  task automatic snap_t1_load;
    integer j;
    begin
      for (j = 0; j < 6; j = j + 1) snap6[j] = t1_exp(last6[j], prev6[j]);
    end
  endtask

  task automatic snap_t2_load(input integer ln);
    integer j;
    reg signed [63:0] t;
    begin
      for (j = 0; j < 6; j = j + 1) begin
        t = (11 - ln) * last6[j];
        snap6[j] = t[33:0];
      end
    end
  endtask

  task automatic snap_zero_load;
    integer j;
    begin
      for (j = 0; j < 6; j = j + 1) snap6[j] = 34'sd0;
    end
  endtask

  // den 12: N = a*new + (12-a)*snap; den 108: N = 9a*new + (12-a)*snap with
  // snap = g*last (single final rounding, D tag).
  task automatic exp_fade_flat(input [185:0] nf, input integer a_base,
                               input integer den);
    integer j, a, r;
    reg signed [30:0] nw;
    reg signed [63:0] n;
    reg [63:0] mag;
    begin
      for (j = 0; j < 6; j = j + 1) begin
        nw = nf[j*31 +: 31];
        a = a_base + j + 1;
        if (den == 12) n = a * nw + (12 - a) * snap6[j];
        else           n = 9 * a * nw + (12 - a) * snap6[j];
        exp6[j] = rh_a(n, den);
        if (den == 108) begin
          mag = (n < 64'sd0) ? (64'd0 - n) : n;
          r = mag % 108;
          if (r == 54) begin
            if (n < 64'sd0) cov_f108_tie_neg = cov_f108_tie_neg + 1;
            else            cov_f108_tie_pos = cov_f108_tie_pos + 1;
          end
        end
      end
    end
  endtask

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t [%s]: %s", $time, phase_tag, msg);
    end
  endtask

  // Watchdog: generous margin over the ~15 us deterministic schedule.
  // # ASSUMPTION: 2 ms sim-time watchdog, TB choice not a repo parameter.
  initial begin
    #2000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // Continuous protocol monitor (sampled posedge + 1 ns, read-only).
  initial begin
    forever begin
      @(posedge clk); #1;
      if (rst_n === 1'b1) begin
        if ((o_relock === 1'b1) && (o_valid !== 1'b1))
          $fatal(1, "FAIL at %0t: o_relock without o_valid", $time);
        if ((o_valid === 1'b1) && (o_busy === 1'b1))
          $fatal(1, "FAIL at %0t: o_valid while busy", $time);
      end
    end
  end

  // One accepted frame with full timing/handshake checks (requirement 1):
  // busy high on accept + 8 run edges, o_valid exactly at edge 9, 1-cycle
  // pulse, tier/lost/relock/payload exact.  Ends one idle edge later, so
  // back-to-back calls give accept-to-accept II = 10.
  task automatic frame(input bit en, input [185:0] x,
                       input [1:0] exp_tier, input [15:0] exp_lost,
                       input bit exp_relock, input [185:0] exp_x);
    integer k;
    begin
      @(negedge clk);
      i_valid = 1'b1;
      i_b0_en = en;
      i_x_flat = x;
      @(posedge clk); #1;                 // accept edge
      check(o_busy === 1'b1, "frame: o_busy high at accept");
      check(o_valid === 1'b0, "frame: no o_valid at accept");
      cov_busy = cov_busy + 1;
      @(negedge clk);
      i_valid = 1'b0;
      for (k = 1; k <= 8; k = k + 1) begin
        @(posedge clk); #1;
        check(o_busy === 1'b1, "frame: o_busy high during 9-cycle run");
        check(o_valid === 1'b0, "frame: o_valid only at cycle 9");
        cov_busy = cov_busy + 1;
      end
      @(posedge clk); #1;                 // 9th edge after accept
      check(o_valid === 1'b1, "frame: o_valid pulse at 9 clk");
      check(o_busy === 1'b0, "frame: o_busy low with o_valid");
      check(o_tier === exp_tier, "frame: o_tier mismatch");
      check(o_lost_frames === exp_lost, "frame: o_lost_frames mismatch");
      check(o_relock === exp_relock, "frame: o_relock mismatch");
      check(o_x_flat === exp_x, "frame: o_x_flat mismatch");
      cov_frames = cov_frames + 1;
      if (exp_tier == 2'd0) cov_pass = cov_pass + 1;
      if (exp_tier == 2'd1) cov_t1 = cov_t1 + 1;
      if (exp_tier == 2'd2) cov_t2 = cov_t2 + 1;
      if (exp_tier == 2'd3) cov_t3 = cov_t3 + 1;
      if (!en) cov_loss = cov_loss + 1;
      if (exp_relock) cov_relock = cov_relock + 1;
      @(posedge clk); #1;                 // pulse-width / idle edge
      check(o_valid === 1'b0, "frame: o_valid is a 1-cycle pulse");
      check(o_relock === 1'b0, "frame: o_relock is a 1-cycle pulse");
      check(o_busy === 1'b0, "frame: idle after frame");
    end
  endtask

  task automatic pass_frame(input [185:0] x, input bit relock);
    begin
      frame(1'b1, x, 2'd0, 16'd0, relock, x);
    end
  endtask

  task automatic lost_frame(input integer ln, input [185:0] exp_x);
    reg [1:0] t;
    begin
      t = (ln <= 2) ? 2'd1 : ((ln <= 10) ? 2'd2 : 2'd3);
      frame(1'b0, 186'd0, t, ln[15:0], 1'b0, exp_x);
    end
  endtask

  // Synchronous reset while idle (history wipe between scenarios).
  task automatic reset_pulse;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      i_valid = 1'b0;
      repeat (2) begin
        @(posedge clk); #1;
        check(o_valid === 1'b0, "reset: o_valid == 0");
        check(o_busy === 1'b0, "reset: o_busy == 0");
        check(o_x_flat === 186'd0, "reset: o_x_flat == 0");
        check(o_tier === 2'd0, "reset: o_tier == 0");
        check(o_lost_frames === 16'd0, "reset: o_lost_frames == 0");
        check(o_relock === 1'b0, "reset: o_relock == 0");
      end
      @(negedge clk);
      rst_n = 1'b1;
    end
  endtask

  // ---- Stimulus vectors ------------------------------------------------------
  // A/B: mixed-sign pass frames, all within +-2^30 raw.
  localparam [185:0] A6 = {31'sd0, 31'sd268435392, -31'sd268435456,
                           31'sd192000000, -31'sd12800000, 31'sd6400000};
  localparam [185:0] B6 = {31'sd4096, 31'sd268435392, -31'sd268435456,
                           31'sd224000000, -31'sd6400000, 31'sd12800000};
  // P/L: tier-progression history.  L lane residues mod 9 are
  // {0,-1,+1,-2,+4,-5} so the lost 3..10 sweep hits remainder 0, 4 and 5
  // on both signs (half-way cases of RH_A /9).
  localparam [185:0] P6 = {-31'sd4500000, 31'sd4500000, -31'sd3600000,
                           31'sd3600000, -31'sd900000, 31'sd900000};
  localparam [185:0] L6 = {-31'sd9000005, 31'sd9000004, -31'sd7200002,
                           31'sd7200001, -31'sd1800001, 31'sd1800000};
  // N1/N2/N3: recovery frames.  With the L6 history (snap = 6*last), the
  // lost==5 /108 fade hits exact ties (|num| % 108 == 54) at a=1 lane0 and
  // a=3 lane2 (both negative, N1) and a=7 lane0 (positive, N2).
  localparam [185:0] N1_6 = {-31'sd1800000, 31'sd3600000, -31'sd7200000,
                             -31'sd21600000, 31'sd10800000, -31'sd21600006};
  localparam [185:0] N2_6 = {31'sd900000, 31'sd3600000, 31'sd3600000,
                             -31'sd5400000, 31'sd10800000, 31'sd43200006};
  localparam [185:0] N3_6 = {-31'sd7777777, 31'sd8888888, -31'sd9999999,
                             31'sd1111111, -31'sd2222222, 31'sd3333333};

  integer ln;

  initial begin
    // ---- Phase 0: synchronous reset ----------------------------------------
    phase_tag = "reset";
    repeat (3) begin
      @(posedge clk); #1;
      check(o_valid === 1'b0, "reset: o_valid == 0");
      check(o_busy === 1'b0, "reset: o_busy == 0");
      check(o_x_flat === 186'd0, "reset: o_x_flat == 0");
      check(o_tier === 2'd0, "reset: o_tier == 0");
      check(o_lost_frames === 16'd0, "reset: o_lost_frames == 0");
      check(o_relock === 1'b0, "reset: o_relock == 0");
    end
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phase 1: pass-through, latency 9 / II 10 (requirement 1) ----------
    phase_tag = "pass";
    pass_frame(A6, 1'b0);
    pass_frame(B6, 1'b0);
    repeat (10) begin
      pass_frame(A6, 1'b0);
      pass_frame(B6, 1'b0);
    end

    // ---- Phase 2: tier progression on sustained loss (requirement 2) -------
    phase_tag = "tiers";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    for (ln = 1; ln <= 14; ln = ln + 1) begin
      if (ln <= 2)       exp_t1_flat;
      else if (ln <= 10) exp_t2_flat(ln);
      else               exp_zero_flat;
      lost_frame(ln, pack_exp());
    end

    // ---- Phase 3: Tier-1 clamp extremes (requirement 3) ---------------------
    // Each scenario: fresh history via reset, two pass frames, then lost
    // frames (scenarios a/b also check lost==2 repeats lost==1 exactly).
    phase_tag = "clamp";
    // (a) positive overflow: prev=0, last=RAW_MAX -> 2*last >> +2^28.
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{31'sd1073741823}}, 1'b0);
    set_hist(186'd0, {6{31'sd1073741823}});
    exp_t1_flat;
    check(pack_exp() === {6{31'sd268435456}}, "clamp+: model self-check");
    lost_frame(1, pack_exp());
    lost_frame(2, pack_exp());
    cov_clamp_pos = cov_clamp_pos + 1;
    // (b) negative overflow: prev=0, last=RAW_MIN -> 2*last << -2^28.
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{-31'sd1073741824}}, 1'b0);
    set_hist(186'd0, {6{-31'sd1073741824}});
    exp_t1_flat;
    check(pack_exp() === {6{-31'sd268435456}}, "clamp-: model self-check");
    lost_frame(1, pack_exp());
    lost_frame(2, pack_exp());
    cov_clamp_neg = cov_clamp_neg + 1;
    // (c) exact +boundary: prev=0, last=2^27 -> pred == +2^28 (no clamp).
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{31'sd134217728}}, 1'b0);
    set_hist(186'd0, {6{31'sd134217728}});
    exp_t1_flat;
    check(pack_exp() === {6{31'sd268435456}}, "clamp+eq: model self-check");
    lost_frame(1, pack_exp());
    // (d) +boundary +2: prev=0, last=2^27+1 -> pred == 2^28+2 -> clamp.
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{31'sd134217729}}, 1'b0);
    set_hist(186'd0, {6{31'sd134217729}});
    exp_t1_flat;
    check(pack_exp() === {6{31'sd268435456}}, "clamp+2: model self-check");
    lost_frame(1, pack_exp());
    cov_clamp_pos = cov_clamp_pos + 1;
    // (e) just inside +boundary: prev=1, last=2^27 -> pred == 2^28-1.
    reset_pulse;
    pass_frame({6{31'sd1}}, 1'b0);
    pass_frame({6{31'sd134217728}}, 1'b0);
    set_hist({6{31'sd1}}, {6{31'sd134217728}});
    exp_t1_flat;
    check(pack_exp() === {6{31'sd268435455}}, "clamp+in: model self-check");
    lost_frame(1, pack_exp());
    // (f) exact -boundary: prev=0, last=-2^27 -> pred == -2^28 (no clamp).
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{-31'sd134217728}}, 1'b0);
    set_hist(186'd0, {6{-31'sd134217728}});
    exp_t1_flat;
    check(pack_exp() === {6{-31'sd268435456}}, "clamp-eq: model self-check");
    lost_frame(1, pack_exp());
    // (g) -boundary -2: prev=0, last=-2^27-1 -> pred == -2^28-2 -> clamp.
    reset_pulse;
    pass_frame(186'd0, 1'b0);
    pass_frame({6{-31'sd134217729}}, 1'b0);
    set_hist(186'd0, {6{-31'sd134217729}});
    exp_t1_flat;
    check(pack_exp() === {6{-31'sd268435456}}, "clamp-2: model self-check");
    lost_frame(1, pack_exp());
    cov_clamp_neg = cov_clamp_neg + 1;
    // (h) just inside -boundary: prev=-1, last=-2^27 -> pred == -2^28+1.
    reset_pulse;
    pass_frame({6{-31'sd1}}, 1'b0);
    pass_frame({6{-31'sd134217728}}, 1'b0);
    set_hist({6{-31'sd1}}, {6{-31'sd134217728}});
    exp_t1_flat;
    check(pack_exp() === {6{-31'sd268435455}}, "clamp-in: model self-check");
    lost_frame(1, pack_exp());

    // ---- Phase 4a: recovery from Tier 1, lost==2 (requirement 4) ------------
    phase_tag = "fade12";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    exp_t1_flat;
    lost_frame(1, pack_exp());
    lost_frame(2, pack_exp());
    snap_t1_load;                          // snap = clamp(2*last - prev)
    exp_fade_flat(N1_6, 0, 12);            // a = 1..6
    frame(1'b1, N1_6, 2'd0, 16'd0, 1'b1, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    exp_fade_flat(N2_6, 6, 12);            // a = 7..12, same snapshot
    frame(1'b1, N2_6, 2'd0, 16'd0, 1'b0, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    pass_frame(N3_6, 1'b0);                // clean pass-through, 3rd frame

    // ---- Phase 4b: recovery from Tier 2, lost==5, /108 (requirement 4) ------
    phase_tag = "fade108";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    for (ln = 1; ln <= 5; ln = ln + 1) begin
      if (ln <= 2) exp_t1_flat;
      else         exp_t2_flat(ln);
      lost_frame(ln, pack_exp());
    end
    snap_t2_load(5);                       // snap = g*last, g = 11-5 = 6
    exp_fade_flat(N1_6, 0, 108);           // a = 1..6, single RH_A /108
    frame(1'b1, N1_6, 2'd0, 16'd0, 1'b1, pack_exp());
    cov_fade108 = cov_fade108 + 1;
    exp_fade_flat(N2_6, 6, 108);           // a = 7..12
    frame(1'b1, N2_6, 2'd0, 16'd0, 1'b0, pack_exp());
    cov_fade108 = cov_fade108 + 1;
    pass_frame(N3_6, 1'b0);

    // ---- Phase 4c: recovery from Tier 3, lost==11, fade from silence --------
    phase_tag = "fade0";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    for (ln = 1; ln <= 11; ln = ln + 1) begin
      if (ln <= 2)       exp_t1_flat;
      else if (ln <= 10) exp_t2_flat(ln);
      else               exp_zero_flat;
      lost_frame(ln, pack_exp());
    end
    snap_zero_load;                        // Tier-3 snapshot = silence
    exp_fade_flat(N1_6, 0, 12);
    frame(1'b1, N1_6, 2'd0, 16'd0, 1'b1, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    exp_fade_flat(N2_6, 6, 12);
    frame(1'b1, N2_6, 2'd0, 16'd0, 1'b0, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    pass_frame(N3_6, 1'b0);

    // ---- Phase 5: re-loss during micro-fade at rem_r==6 (requirement 5) -----
    phase_tag = "refade";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    exp_t1_flat;
    lost_frame(1, pack_exp());
    snap_t1_load;
    exp_fade_flat(N1_6, 0, 12);
    frame(1'b1, N1_6, 2'd0, 16'd0, 1'b1, pack_exp());   // fade frame 1
    cov_fade12 = cov_fade12 + 1;
    check(u_dut.rem_r === 4'd6, "refade: rem_r == 6 after first fade frame");
    // History advanced to (L, N1); lost==1 predicts clamp(2*N1 - L).
    set_hist(L6, N1_6);
    exp_t1_flat;
    lost_frame(1, pack_exp());               // re-loss mid-fade -> clean Tier 1
    check(u_dut.rem_r === 4'd6, "refade: rem_r held at 6 through loss");
    snap_t1_load;                          // re-trigger snapshots new Tier-1
    exp_fade_flat(N2_6, 0, 12);            // full re-fade, a = 1..6
    frame(1'b1, N2_6, 2'd0, 16'd0, 1'b1, pack_exp());
    cov_refade = cov_refade + 1;
    cov_fade12 = cov_fade12 + 1;
    exp_fade_flat(N3_6, 6, 12);            // a = 7..12
    frame(1'b1, N3_6, 2'd0, 16'd0, 1'b0, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    pass_frame(A6, 1'b0);                  // clean pass-through

    // ---- Phase 6: synchronous rst_n abort mid-run (requirement 6) -----------
    phase_tag = "abort";
    reset_pulse;
    pass_frame(P6, 1'b0);
    pass_frame(L6, 1'b0);
    set_hist(P6, L6);
    exp_t1_flat;
    lost_frame(1, pack_exp());               // Tier-1 state, rem_r == 12
    // Launch a fade frame, then abort while o_busy == 1.
    @(negedge clk);
    i_valid = 1'b1;
    i_b0_en = 1'b1;
    i_x_flat = N1_6;
    @(posedge clk); #1;                    // accept edge
    check(o_busy === 1'b1, "abort: busy after accept");
    cov_busy = cov_busy + 1;
    @(negedge clk);
    i_valid = 1'b0;
    repeat (3) begin
      @(posedge clk); #1;
      check(o_busy === 1'b1, "abort: still running before reset");
      cov_busy = cov_busy + 1;
    end
    @(negedge clk);
    rst_n = 1'b0;
    i_valid = 1'b1;                        // reset must win over i_valid
    i_b0_en = 1'b1;
    i_x_flat = B6;
    @(posedge clk); #1;
    check(o_valid === 1'b0, "abort: o_valid cleared");
    check(o_busy === 1'b0, "abort: o_busy cleared");
    check(o_tier === 2'd0, "abort: o_tier cleared");
    check(o_lost_frames === 16'd0, "abort: o_lost_frames cleared");
    check(o_relock === 1'b0, "abort: o_relock cleared");
    check(o_x_flat === 186'd0, "abort: o_x_flat cleared");
    @(negedge clk);
    rst_n = 1'b1;
    i_valid = 1'b0;
    repeat (2) begin
      @(posedge clk); #1;
      check(o_valid === 1'b0, "abort: no spurious valid after release");
      check(o_busy === 1'b0, "abort: idle after release");
    end
    // Exact recovery: fresh history, no stale fade (lost counter cleared).
    pass_frame(A6, 1'b0);
    pass_frame(B6, 1'b0);
    set_hist(A6, B6);
    exp_t1_flat;
    lost_frame(1, pack_exp());
    lost_frame(2, pack_exp());
    snap_t1_load;
    exp_fade_flat(N1_6, 0, 12);
    frame(1'b1, N1_6, 2'd0, 16'd0, 1'b1, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    exp_fade_flat(N2_6, 6, 12);
    frame(1'b1, N2_6, 2'd0, 16'd0, 1'b0, pack_exp());
    cov_fade12 = cov_fade12 + 1;
    pass_frame(N3_6, 1'b0);
    cov_reset_abort = cov_reset_abort + 1;

    // ---- Coverage closure (exact deterministic counts) ----------------------
    phase_tag = "coverage";
    check(cov_frames == 115,       "coverage: total frames");
    check(cov_busy == 1039,        "coverage: busy cycles (9 per frame + 4 abort)");
    check(cov_pass == 68,          "coverage: tier-0 frames (incl. fades)");
    check(cov_loss == 47,          "coverage: lost frames");
    check(cov_t1 == 23,            "coverage: tier-1 frames");
    check(cov_t2 == 19,            "coverage: tier-2 frames");
    check(cov_t3 == 5,             "coverage: tier-3 frames");
    check(cov_clamp_pos == 2,      "coverage: positive overflow clamps");
    check(cov_clamp_neg == 2,      "coverage: negative overflow clamps");
    check(cov_fade12 == 9,         "coverage: /12 fade frames");
    check(cov_fade108 == 2,        "coverage: /108 fade frames");
    check(cov_relock == 6,         "coverage: relock pulses");
    check(cov_refade == 1,         "coverage: mid-fade re-loss re-trigger");
    check(cov_reset_abort == 1,    "coverage: mid-run reset abort/recovery");
    check(cov_t2_rem0 == 19,       "coverage: tier-2 exact multiples of 9");
    check(cov_t2_down_pos == 4,    "coverage: tier-2 rem 4 positive (round down)");
    check(cov_t2_down_neg == 7,    "coverage: tier-2 rem 4 negative");
    check(cov_t2_up_pos == 5,      "coverage: tier-2 rem 5 positive (round away)");
    check(cov_t2_up_neg == 7,      "coverage: tier-2 rem 5 negative");
    check(cov_f108_tie_pos == 1,   "coverage: /108 exact ties positive");
    check(cov_f108_tie_neg == 2,   "coverage: /108 exact ties negative");

    $display("COVERAGE: frames=%0d busy=%0d pass=%0d loss=%0d t1=%0d t2=%0d t3=%0d",
             cov_frames, cov_busy, cov_pass, cov_loss, cov_t1, cov_t2, cov_t3);
    $display("COVERAGE: clamp_pos=%0d clamp_neg=%0d fade12=%0d fade108=%0d relock=%0d refade=%0d reset_abort=%0d",
             cov_clamp_pos, cov_clamp_neg, cov_fade12, cov_fade108,
             cov_relock, cov_refade, cov_reset_abort);
    $display("COVERAGE: t2_rem0=%0d t2_down_pos=%0d t2_down_neg=%0d t2_up_pos=%0d t2_up_neg=%0d f108_tie_pos=%0d f108_tie_neg=%0d",
             cov_t2_rem0, cov_t2_down_pos, cov_t2_down_neg,
             cov_t2_up_pos, cov_t2_up_neg, cov_f108_tie_pos, cov_f108_tie_neg);
    $display("PASS: tb_plc_band0_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
