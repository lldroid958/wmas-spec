// tb/tb_hb96k_edges.sv
// =============================================================================
// Task 63 (Area 4 synchronous 96 kHz <-> 48 kHz 47-tap half-band bridge,
// Q1.19): hb96k_decim2 + hb96k_interp2 standalone phase / GAP-1 tie /
// saturation / reset edge sweep.  Self-checking, deterministic, Icarus
// (-g2012) compatible; no `return` inside tasks.
//
// Checks:
//  1. Synchronous active-low rst_n clears out_valid/out_sample/out_even/
//     out_odd, filter history and decimator phase_r (first sample after
//     reset is n = 0, even); idle hold with in_valid == 0 while in_sample
//     toggles.
//  2. Decimator out_valid pulses exactly 1 clk after every EVEN accept and
//     never on odd accepts, back-to-back and with irregular idle gaps,
//     bit-identical outputs.  Interpolator out_valid pulses 1 clk after
//     every accept; out_odd == x[m-11] bit-exactly incl. 24'sh800000 /
//     24'sh7FFFFF.
//  3. Impulse at n = 0 and n = 1 (decimator, all 47 taps) and m = 0
//     (interpolator): exact tap mirror symmetry; DC unity gain at
//     +8388607 / -8388608 / 1234567; decim -> interp loopback impulse with
//     exact 46-sample @96 kHz round-trip peak and mirror z[46-d] == z[46+d].
//  4. GAP-1 half-away-from-zero ties: decimator center v*2^18 at n = 23
//     (v in {+/-1,+/-3,+/-5}), +/-1 LSB via q[0]*(-43)+q[4]*(+1) = +1 and
//     q[22] coarse offset; interpolator g[11] = 165519 odd ties and
//     g[0]*(-43)+g[2]*(+1) = +1.
//  5. Sign-aligned worst-case saturation to both rails (+8388607 and
//     -8388608) on both cores, no accumulator wraparound.
//  6. Mid-stream rst_n abort with odd decimator phase (phase_r == 1) and
//     non-zero history on both cores; next sample processed as n = 0 / m = 0
//     with zero pre-reset leakage.
//  7. Deterministic sweep: 256 pseudo-random 24-bit samples through the
//     decimator, the interpolator and the loopback cascade, every output
//     compared against the inline 64-bit Q1.19 golden model below.
//
// The loopback interpolator u_lb is wired dec_out_valid -> in_valid and
// dec_out_sample -> in_sample, exactly the cascade under test.
//
// Expected-value independence: the golden model is a direct 47-tap (dec) /
// 24-tap even-branch (itp) convolution with its own history arrays and its
// own GAP-1 round-half-away-from-zero + saturate, written separately from
// the RTL pair-MAC structure.  Directed tie/impulse expectations use
// closed-form single-tap formulas.  The 12 pair literals are cross-checked
// against rtl/ sources by tb/test_hb96k_edges.py (stdlib parser).
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
//
// # ASSUMPTION: 10 ns clock, 1 ns settle step, 20 ms watchdog (schedule is
// #   ~0.05 ms); LFSR seed 0x00096B47 / taps 0x80200003 for deterministic
// #   pseudo-random samples and idle toggling (TB-local choices, not repo
// #   parameters).  Idle-gap pattern (5*k+2)%7 and sweep pacing are TB-local.
// # ASSUMPTION: directed tie values {1,3,5}, {131072,393216}, DC constant
// #   1234567, +/-43 LSB offsets and stream lengths are TB test vectors, not
// #   params/*.yaml values.  No params/*.yaml values are loaded; no fallbacks
// #   exist.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_hb96k_edges;

  localparam integer NPAIR = 12;
  localparam integer FRAC  = 19;
  localparam integer HI24  = 8388607;    // +2^23 - 1
  localparam integer LO24  = -8388608;   // -2^23

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         dec_in_valid = 1'b0;
  reg  [23:0] dec_in_sample = 24'sd0;
  reg         itp_in_valid = 1'b0;
  reg  [23:0] itp_in_sample = 24'sd0;

  wire        dec_out_valid;
  wire [23:0] dec_out_sample;
  wire        itp_out_valid;
  wire [23:0] itp_out_even;
  wire [23:0] itp_out_odd;
  wire        lb_out_valid;
  wire [23:0] lb_out_even;
  wire [23:0] lb_out_odd;

  hb96k_decim2 u_dec (
      .clk        (clk),
      .rst_n      (rst_n),
      .in_valid   (dec_in_valid),
      .in_sample  (dec_in_sample),
      .out_valid  (dec_out_valid),
      .out_sample (dec_out_sample)
  );

  hb96k_interp2 u_itp (
      .clk       (clk),
      .rst_n     (rst_n),
      .in_valid  (itp_in_valid),
      .in_sample (itp_in_sample),
      .out_valid (itp_out_valid),
      .out_even  (itp_out_even),
      .out_odd   (itp_out_odd)
  );

  // Loopback cascade: decimator outputs drive this interpolator directly.
  hb96k_interp2 u_lb (
      .clk       (clk),
      .rst_n     (rst_n),
      .in_valid  (dec_out_valid),
      .in_sample (dec_out_sample),
      .out_valid (lb_out_valid),
      .out_even  (lb_out_even),
      .out_odd   (lb_out_odd)
  );

  always #5 clk = ~clk;

  // ---- deterministic LFSR (Galois, 32-bit) --------------------------------
  localparam [31:0] LFSR_SEED = 32'h00096B47;
  localparam [31:0] LFSR_TAPS = 32'h80200003;
  reg [31:0] lfsr;

  function automatic [31:0] lfsr_next(input [31:0] s);
    begin
      lfsr_next = (s >> 1) ^ (s[0] ? LFSR_TAPS : 32'h0);
    end
  endfunction

  // ---- coefficient literals (mirror rtl/hb96k_*.sv; parsed by the py TB) --
  function automatic signed [19:0] tb_pair_coeff(input integer j);
    case (j)
       0: tb_pair_coeff = -20'sd5;
       1: tb_pair_coeff = 20'sd55;
       2: tb_pair_coeff = -20'sd214;
       3: tb_pair_coeff = 20'sd598;
       4: tb_pair_coeff = -20'sd1387;
       5: tb_pair_coeff = 20'sd2833;
       6: tb_pair_coeff = -20'sd5291;
       7: tb_pair_coeff = 20'sd9294;
       8: tb_pair_coeff = -20'sd15800;
       9: tb_pair_coeff = 20'sd27121;
      10: tb_pair_coeff = -20'sd51651;
      11: tb_pair_coeff = 20'sd165519;
      default: tb_pair_coeff = 20'sd0;
    endcase
  endfunction

  // Full 47-tap q[k] and 24-tap even branch g[k], 64-bit signed.
  reg signed [63:0] q [0:46];
  reg signed [63:0] g [0:23];

  // ---- inline 64-bit Q1.19 golden model state -----------------------------
  reg signed [63:0] gd_hist [0:45];   // decimator history, newest first
  integer           gd_n;             // decimator global sample index
  reg signed [63:0] gi_hist0 [0:22];  // standalone interpolator history
  reg signed [63:0] gi_hist1 [0:22];  // loopback interpolator history

  // ---- captured DUT output streams ----------------------------------------
  reg signed [23:0] dec_y_b [0:127];  // dec burst outputs
  reg signed [23:0] dec_y_g [0:127];  // dec gapped outputs
  reg signed [23:0] itp_e_b [0:255];
  reg signed [23:0] itp_o_b [0:255];
  reg signed [23:0] itp_e_g [0:255];
  reg signed [23:0] itp_o_g [0:255];
  reg signed [23:0] lb_z    [0:255];  // loopback interleaved z stream
  reg signed [23:0] stim    [0:255];  // current stimulus stream

  // ---- coverage counters (exact deterministic counts asserted at end) -----
  integer cov_reset      = 0;  // synchronous rst_n clear events
  integer cov_idle       = 0;  // directed idle-hold cycles (req 1)
  integer cov_gap_idle   = 0;  // burst-vs-gap idle cycles checked (req 2)
  integer cov_dec_burst  = 0;  // dec back-to-back samples
  integer cov_dec_gap    = 0;  // dec gapped samples
  integer cov_itp_burst  = 0;  // itp back-to-back samples
  integer cov_itp_gap    = 0;  // itp gapped samples
  integer cov_odd        = 0;  // explicit out_odd == x[m-11] checks
  integer cov_impulse    = 0;  // impulse runs (dec0, dec1, itp, loopback)
  integer cov_dc         = 0;  // DC unity-gain runs
  integer cov_tie        = 0;  // GAP-1 tie / +/-1 LSB runs
  integer cov_sat        = 0;  // saturation rail runs
  integer cov_recovery   = 0;  // mid-stream reset recoveries
  integer cov_sweep      = 0;  // sweep samples (dec + itp + loopback)
  integer cov_sweep_gap  = 0;  // sweep idle-gap cycles

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.05 ms deterministic schedule.
  initial begin
    #20000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // GAP-1 round half away from zero then saturate to int24 (64-bit model).
  function automatic signed [63:0] gm_round_sat(input signed [63:0] acc,
                                               input integer shift);
    reg signed [63:0] a, mag, y;
    begin
      a = (acc < 0) ? -acc : acc;
      mag = (a + (64'sd1 <<< (shift - 1))) >>> shift;
      y = (acc < 0) ? -mag : mag;
      if (y > 64'sd8388607)       gm_round_sat = 64'sd8388607;
      else if (y < -64'sd8388608) gm_round_sat = -64'sd8388608;
      else                        gm_round_sat = y;
    end
  endfunction

  task automatic gm_reset;
    integer k;
    begin
      for (k = 0; k < 46; k = k + 1) gd_hist[k] = 0;
      gd_n = 0;
      for (k = 0; k < 23; k = k + 1) begin
        gi_hist0[k] = 0;
        gi_hist1[k] = 0;
      end
    end
  endtask

  // Golden decimator push: direct 47-tap convolution, emits on even n.
  task automatic gm_dec_push(input signed [63:0] x,
                             output bit v, output signed [63:0] y);
    reg signed [63:0] acc, fk;
    integer k;
    begin
      acc = 0;
      for (k = 0; k < 47; k = k + 1) begin
        if (q[k] != 0) begin
          fk = (k == 0) ? x : gd_hist[k-1];
          acc = acc + q[k] * fk;
        end
      end
      v = ((gd_n % 2) == 0);
      y = v ? gm_round_sat(acc, FRAC) : 64'sd0;
      for (k = 45; k > 0; k = k - 1) gd_hist[k] = gd_hist[k-1];
      gd_hist[0] = x;
      gd_n = gd_n + 1;
    end
  endtask

  // Golden interpolator push (inst 0 = standalone, 1 = loopback).
  task automatic gm_itp_push(input integer inst, input signed [63:0] x,
                             output signed [63:0] e, output signed [63:0] o);
    reg signed [63:0] acc, fk;
    integer k;
    begin
      acc = 0;
      for (k = 0; k < 24; k = k + 1) begin
        if (g[k] != 0) begin
          if (inst == 0) fk = (k == 0) ? x : gi_hist0[k-1];
          else           fk = (k == 0) ? x : gi_hist1[k-1];
          acc = acc + g[k] * fk;
        end
      end
      e = gm_round_sat(acc, FRAC - 1);
      o = (inst == 0) ? gi_hist0[10] : gi_hist1[10];
      if (inst == 0) begin
        for (k = 22; k > 0; k = k - 1) gi_hist0[k] = gi_hist0[k-1];
        gi_hist0[0] = x;
      end else begin
        for (k = 22; k > 0; k = k - 1) gi_hist1[k] = gi_hist1[k-1];
        gi_hist1[0] = x;
      end
    end
  endtask

  // Synchronous reset: 3 cycles rst_n=0, outputs must be zero each cycle.
  task automatic do_reset;
    integer c;
    begin
      @(negedge clk);
      rst_n = 1'b0; dec_in_valid = 1'b0; itp_in_valid = 1'b0;
      dec_in_sample = 24'sd0; itp_in_sample = 24'sd0;
      for (c = 0; c < 3; c = c + 1) begin
        @(posedge clk); #1;
        check(dec_out_valid === 1'b0, "reset: dec_out_valid == 0");
        check(dec_out_sample === 24'sd0, "reset: dec_out_sample == 0");
        check(itp_out_valid === 1'b0, "reset: itp_out_valid == 0");
        check(itp_out_even === 24'sd0, "reset: itp_out_even == 0");
        check(itp_out_odd === 24'sd0, "reset: itp_out_odd == 0");
        check(lb_out_valid === 1'b0, "reset: lb_out_valid == 0");
        check(lb_out_even === 24'sd0, "reset: lb_out_even == 0");
        check(lb_out_odd === 24'sd0, "reset: lb_out_odd == 0");
      end
      @(negedge clk);
      rst_n = 1'b1;
      cov_reset = cov_reset + 1;
    end
  endtask

  // One decimator accept; sample at posedge+1, compare phase + golden model.
  // Leaves in_valid HIGH so consecutive calls form a true 1-sample/clk burst;
  // the caller deasserts for idle gaps or after the stream.  idx = global n.
  task automatic dec_push(input signed [23:0] x, input integer idx,
                          output bit v, output signed [23:0] y);
    bit gv;
    reg signed [63:0] gy;
    begin
      @(negedge clk);
      dec_in_sample = x; dec_in_valid = 1'b1;
      @(posedge clk); #1;
      v = dec_out_valid;
      y = dec_out_sample;
      check(v === ((idx % 2) == 0), "dec: out_valid phase mismatch");
      gm_dec_push($signed({{40{x[23]}}, x}), gv, gy);
      check(v === gv, "dec: valid != golden phase");
      if (gv)
        check($signed(y) === gy[23:0], "dec: out_sample != golden model");
    end
  endtask

  // One interpolator accept; compare golden model and exact odd delay.
  // Leaves in_valid HIGH (caller deasserts for gaps / after the stream).
  task automatic itp_push(input signed [23:0] x, input integer m,
                          output signed [23:0] e, output signed [23:0] o);
    reg signed [63:0] ge, go;
    begin
      @(negedge clk);
      itp_in_sample = x; itp_in_valid = 1'b1;
      @(posedge clk); #1;
      check(itp_out_valid === 1'b1, "itp: out_valid not set on accept");
      e = itp_out_even; o = itp_out_odd;
      gm_itp_push(0, $signed({{40{x[23]}}, x}), ge, go);
      check($signed(e) === ge[23:0], "itp: out_even != golden model");
      check($signed(o) === go[23:0], "itp: out_odd != golden model");
      if (m >= 11) begin
        check($signed(o) === $signed(stim[m-11]),
              "itp: out_odd != x[m-11] bit-exact");
        cov_odd = cov_odd + 1;
      end
    end
  endtask

  // Idle cycles with in_valid=0 and toggling in_sample; outputs must hold.
  task automatic idle_hold(input integer cycles,
                           input signed [23:0] dh,
                           input signed [23:0] ie, input signed [23:0] io);
    integer c;
    begin
      for (c = 0; c < cycles; c = c + 1) begin
        @(negedge clk);
        dec_in_valid = 1'b0; itp_in_valid = 1'b0;
        lfsr = lfsr_next(lfsr); dec_in_sample = lfsr[23:0];
        lfsr = lfsr_next(lfsr); itp_in_sample = lfsr[23:0];
        @(posedge clk); #1;
        check(dec_out_valid === 1'b0, "idle: dec_out_valid != 0");
        check(dec_out_sample === dh, "idle: dec_out_sample not held");
        check(itp_out_valid === 1'b0, "idle: itp_out_valid != 0");
        check(itp_out_even === ie, "idle: itp_out_even not held");
        check(itp_out_odd === io, "idle: itp_out_odd not held");
        check(lb_out_valid === 1'b0, "idle: lb_out_valid != 0");
        cov_idle = cov_idle + 1;
      end
    end
  endtask

  // Fill stim[0..n-1]: extremes first, then LFSR pseudo-random 24-bit.
  task automatic fill_stream(input integer n);
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) begin
        lfsr = lfsr_next(lfsr);
        stim[k] = lfsr[23:0];
      end
      if (n > 0) stim[0] = HI24[23:0];
      if (n > 1) stim[1] = LO24[23:0];
      if (n > 2) stim[2] = 24'sd1;
      if (n > 3) stim[3] = -24'sd1;
      if (n > 4) stim[4] = 24'sd0;
    end
  endtask

  integer k, m, n;
  bit v;
  reg signed [23:0] y, e, o;
  reg signed [63:0] ge, go, acc64;
  reg signed [23:0] dec_hold, itp_e_hold, itp_o_hold, lb_e_hold, lb_o_hold;
  integer gap, ny, nz, peak;

  initial begin
    // Build coefficient arrays from the pair literals.
    for (k = 0; k < 47; k = k + 1) q[k] = 0;
    for (k = 0; k < NPAIR; k = k + 1) begin
      q[2*k]      = tb_pair_coeff(k);
      q[46 - 2*k] = tb_pair_coeff(k);
    end
    q[23] = 64'sd262144;                 // center 0.5 in Q1.19
    for (k = 0; k < 24; k = k + 1) g[k] = q[2*k];
    lfsr = LFSR_SEED;
    gm_reset();

    // ---- Phase 0: reset state & idle hold (requirement 1) -----------------
    do_reset();
    idle_hold(8, 24'sd0, 24'sd0, 24'sd0);
    // First sample after reset must be even (phase_r == 0): push HI to both.
    @(negedge clk);
    dec_in_sample = HI24[23:0]; dec_in_valid = 1'b1;
    itp_in_sample = HI24[23:0]; itp_in_valid = 1'b1;
    @(posedge clk); #1;
    check(dec_out_valid === 1'b1, "p0: first dec sample is even (n=0)");
    check(itp_out_valid === 1'b1, "p0: itp valid on first accept");
    dec_hold = dec_out_sample;
    itp_e_hold = itp_out_even; itp_o_hold = itp_out_odd;
    @(negedge clk);
    dec_in_valid = 1'b0; itp_in_valid = 1'b0;
    @(posedge clk); #1;
    check(dec_out_valid === 1'b0, "p0: dec valid is a 1-clk pulse");
    check(itp_out_valid === 1'b0, "p0: itp valid is a 1-clk pulse");
    check(lb_out_valid === 1'b1, "p0: loopback accepted dec pulse");
    lb_e_hold = lb_out_even; lb_o_hold = lb_out_odd;
    @(negedge clk);
    // dec_hold etc. now frozen; idle must hold them while inputs toggle.
    idle_hold(8, dec_hold, itp_e_hold, itp_o_hold);
    check(lb_out_even === lb_e_hold, "p0: lb_out_even held");
    check(lb_out_odd === lb_o_hold, "p0: lb_out_odd held");
    do_reset();

    // ---- Phase 1: decimator burst vs gapped (requirement 2) ---------------
    fill_stream(64);
    do_reset();
    gm_reset();
    ny = 0;
    for (k = 0; k < 64; k = k + 1) begin
      dec_push(stim[k], k, v, y);
      if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
      cov_dec_burst = cov_dec_burst + 1;
    end
    check(ny == 32, "p1: dec burst emitted 32 outputs");
    @(negedge clk);
    dec_in_valid = 1'b0;
    @(posedge clk); #1;
    check(dec_out_valid === 1'b0, "p1: dec valid low after burst");

    do_reset();
    gm_reset();
    ny = 0;
    for (k = 0; k < 64; k = k + 1) begin
      gap = (5*k + 2) % 7;                 // irregular 0..6 idle cycles
      for (m = 0; m < gap; m = m + 1) begin
        @(negedge clk);
        dec_in_valid = 1'b0;
        lfsr = lfsr_next(lfsr); dec_in_sample = lfsr[23:0];
        @(posedge clk); #1;
        check(dec_out_valid === 1'b0, "p1: dec valid low during gap");
        if (ny > 0)
          check(dec_out_sample === dec_y_g[ny-1], "p1: dec sample held in gap");
        cov_gap_idle = cov_gap_idle + 1;
      end
      dec_push(stim[k], k, v, y);
      if (v) begin dec_y_g[ny] = y; ny = ny + 1; end
      @(negedge clk);
      dec_in_valid = 1'b0;
      cov_dec_gap = cov_dec_gap + 1;
    end
    check(ny == 32, "p1: dec gapped emitted 32 outputs");
    for (k = 0; k < 32; k = k + 1)
      check(dec_y_g[k] === dec_y_b[k], "p1: burst vs gapped not bit-identical");

    // ---- Phase 2: interpolator burst vs gapped + odd delay (req 2) --------
    do_reset();
    gm_reset();
    for (k = 0; k < 64; k = k + 1) begin
      itp_push(stim[k], k, e, o);
      itp_e_b[k] = e; itp_o_b[k] = o;
      cov_itp_burst = cov_itp_burst + 1;
    end
    check(itp_o_b[11] === HI24[23:0], "p2: out_odd == +2^23-1 at m=11");
    check(itp_o_b[12] === LO24[23:0], "p2: out_odd == -2^23 at m=12");
    @(negedge clk);
    itp_in_valid = 1'b0;
    @(posedge clk); #1;
    check(itp_out_valid === 1'b0, "p2: itp valid is a 1-clk pulse after burst");

    do_reset();
    gm_reset();
    for (k = 0; k < 64; k = k + 1) begin
      gap = (5*k + 2) % 7;
      for (m = 0; m < gap; m = m + 1) begin
        @(negedge clk);
        itp_in_valid = 1'b0;
        lfsr = lfsr_next(lfsr); itp_in_sample = lfsr[23:0];
        @(posedge clk); #1;
        check(itp_out_valid === 1'b0, "p2: itp valid low during gap");
        if (k > 0) begin
          check(itp_out_even === itp_e_g[k-1], "p2: itp even held in gap");
          check(itp_out_odd === itp_o_g[k-1], "p2: itp odd held in gap");
        end
        cov_gap_idle = cov_gap_idle + 1;
      end
      itp_push(stim[k], k, e, o);
      itp_e_g[k] = e; itp_o_g[k] = o;
      check(e === itp_e_b[k], "p2: itp burst vs gapped even mismatch");
      check(o === itp_o_b[k], "p2: itp burst vs gapped odd mismatch");
      @(negedge clk);
      itp_in_valid = 1'b0;
      @(posedge clk); #1;
      check(itp_out_valid === 1'b0, "p2: itp valid low after gapped accept");
      cov_itp_gap = cov_itp_gap + 1;
    end

    // ---- Phase 3: impulse symmetry, DC unity, loopback delay (req 3) ------
    // Decimator impulse at n = 0 (even-index taps q[0],q[2],...,q[46]).
    do_reset();
    gm_reset();
    for (k = 0; k < 120; k = k + 1) begin
      stim[k] = (k == 0) ? HI24[23:0] : 24'sd0;
    end
    ny = 0;
    for (k = 0; k < 120; k = k + 1) begin
      dec_push(stim[k], k, v, y);
      if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
    end
    check(ny == 60, "p3: dec imp0 60 outputs");
    for (m = 0; m < 24; m = m + 1) begin
      acc64 = q[2*m] * HI24;
      check($signed(dec_y_b[m]) === gm_round_sat(acc64, FRAC),
            "p3: dec imp0 tap formula");
      check(dec_y_b[m] === dec_y_b[23-m], "p3: dec imp0 mirror symmetry");
    end
    for (m = 24; m < 60; m = m + 1)
      check(dec_y_b[m] === 24'sd0, "p3: dec imp0 tail zero");
    cov_impulse = cov_impulse + 1;

    // Decimator impulse at n = 1 (odd-index taps incl. center at m=12).
    do_reset();
    gm_reset();
    for (k = 0; k < 120; k = k + 1)
      stim[k] = (k == 1) ? HI24[23:0] : 24'sd0;
    ny = 0;
    for (k = 0; k < 120; k = k + 1) begin
      dec_push(stim[k], k, v, y);
      if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
    end
    for (m = 0; m < 60; m = m + 1) begin
      if ((2*m - 1) >= 1 && (2*m - 1) < 47)
        acc64 = q[2*m - 1] * HI24;
      else
        acc64 = 0;
      check($signed(dec_y_b[m]) === gm_round_sat(acc64, FRAC),
            "p3: dec imp1 tap formula");
    end
    check(dec_y_b[12] === 32'sd4194304, "p3: dec imp1 center tie A/2 away");
    cov_impulse = cov_impulse + 1;

    // Interpolator impulse at m = 0 (even branch g, odd exact delay 11).
    do_reset();
    gm_reset();
    for (k = 0; k < 60; k = k + 1)
      stim[k] = (k == 0) ? HI24[23:0] : 24'sd0;
    for (k = 0; k < 60; k = k + 1) begin
      itp_push(stim[k], k, e, o);
      itp_e_b[k] = e; itp_o_b[k] = o;
    end
    for (m = 0; m < 24; m = m + 1) begin
      acc64 = g[m] * HI24;
      check($signed(itp_e_b[m]) === gm_round_sat(acc64, FRAC - 1),
            "p3: itp imp even tap formula");
      check(itp_e_b[m] === itp_e_b[23-m], "p3: itp imp mirror symmetry");
    end
    for (m = 24; m < 60; m = m + 1)
      check(itp_e_b[m] === 24'sd0, "p3: itp imp even tail zero");
    for (m = 0; m < 60; m = m + 1)
      check(itp_o_b[m] === ((m == 11) ? HI24[23:0] : 24'sd0),
            "p3: itp imp odd exact delay");
    cov_impulse = cov_impulse + 1;

    // Loopback decim -> interp impulse: 46-sample @96k round-trip peak.
    do_reset();
    gm_reset();
    for (k = 0; k < 120; k = k + 1)
      stim[k] = (k == 0) ? HI24[23:0] : 24'sd0;
    nz = 0;
    for (k = 0; k < 120; k = k + 1) begin
      @(negedge clk);
      dec_in_sample = stim[k]; dec_in_valid = 1'b1;
      @(posedge clk); #1;
      check(dec_out_valid === ((k % 2) == 0), "p3: lb dec phase");
      gm_dec_push($signed({{40{stim[k][23]}}, stim[k]}), v, acc64);
      if (v)
        check($signed(dec_out_sample) === acc64[23:0], "p3: lb dec value");
      @(negedge clk);
      dec_in_valid = 1'b0;
      // Loopback interpolator accepts dec_out_valid this cycle.
      @(posedge clk); #1;
      check(lb_out_valid === v, "p3: lb valid follows dec emit");
      if (v) begin
        gm_itp_push(1, acc64, ge, go);
        check($signed(lb_out_even) === ge[23:0], "p3: lb even != golden");
        check($signed(lb_out_odd) === go[23:0], "p3: lb odd != golden");
        lb_z[nz] = lb_out_even; nz = nz + 1;
        lb_z[nz] = lb_out_odd;  nz = nz + 1;
      end
      check(dec_out_valid === 1'b0, "p3: dec valid 1-clk pulse (lb)");
    end
    check(nz == 120, "p3: loopback produced 120 z samples");
    peak = 0;
    for (k = 1; k < 120; k = k + 1)
      if ($signed(lb_z[k]) > $signed(lb_z[peak])) peak = k;
    check(peak == 46, "p3: round-trip peak not exactly 46");
    for (m = 0; m <= 46; m = m + 1)
      check(lb_z[46-m] === lb_z[46+m], "p3: loopback mirror about 46");
    for (k = 93; k < 120; k = k + 1)
      check(lb_z[k] === 24'sd0, "p3: loopback tail zero");
    cov_impulse = cov_impulse + 1;

    // DC unity gain at +8388607 / -8388608 / 1234567.
    for (n = 0; n < 3; n = n + 1) begin
      case (n)
        0: acc64 = HI24;
        1: acc64 = LO24;
        default: acc64 = 1234567;
      endcase
      // Decimator: 120 constant samples, steady state y[m]==c for m>=23.
      do_reset();
      gm_reset();
      for (k = 0; k < 120; k = k + 1) stim[k] = acc64[23:0];
      ny = 0;
      for (k = 0; k < 120; k = k + 1) begin
        dec_push(stim[k], k, v, y);
        if (v) begin
          if (ny >= 23)
            check($signed(y) === acc64[23:0], "p3: dec DC unity gain");
          ny = ny + 1;
        end
      end
      cov_dc = cov_dc + 1;
      // Interpolator: 60 constant samples, steady state pair==c for m>=23.
      do_reset();
      gm_reset();
      for (k = 0; k < 60; k = k + 1) stim[k] = acc64[23:0];
      for (k = 0; k < 60; k = k + 1) begin
        itp_push(stim[k], k, e, o);
        if (k >= 23) begin
          check($signed(e) === acc64[23:0], "p3: itp DC even unity");
          check($signed(o) === acc64[23:0], "p3: itp DC odd unity");
        end
      end
      cov_dc = cov_dc + 1;
    end

    // ---- Phase 4: GAP-1 ties & +/-1 LSB boundaries (requirement 4) --------
    // Decimator center ties: v at n=23 -> acc = v*2^18 at m=23.
    begin : dec_tie_blk
      integer tv [0:5];
      integer away;
      tv[0] = 1; tv[1] = -1; tv[2] = 3; tv[3] = -3; tv[4] = 5; tv[5] = -5;
      for (n = 0; n < 6; n = n + 1) begin
        do_reset();
        gm_reset();
        for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
        stim[23] = tv[n];
        ny = 0;
        for (k = 0; k < 60; k = k + 1) begin
          dec_push(stim[k], k, v, y);
          if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
        end
        away = (tv[n] < 0) ? -(((-tv[n]) + 1) / 2) : ((tv[n] + 1) / 2);
        check($signed(dec_y_b[23]) === away[23:0], "p4: dec center tie");
        check($signed(dec_y_b[23]) === gm_round_sat(tv[n] * 262144, FRAC),
              "p4: dec center tie vs GAP-1");
        cov_tie = cov_tie + 1;
      end
    end
    // Decimator +/-1 LSB around center tie: q[0]*a + q[4]*b = +/-1.
    begin : dec_tie1_blk
      integer a, b, delta, vv;
      for (vv = 0; vv < 2; vv = vv + 1) begin
        for (delta = 0; delta < 2; delta = delta + 1) begin
          do_reset();
          gm_reset();
          for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
          if (delta == 0) begin a = -43; b = 1; end
          else            begin a = 43;  b = -1; end
          stim[23] = (vv == 0) ? 24'sd1 : -24'sd1;
          stim[42] = b; stim[46] = a;
          ny = 0;
          for (k = 0; k < 60; k = k + 1) begin
            dec_push(stim[k], k, v, y);
            if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
          end
          acc64 = ((vv == 0) ? 1 : -1) * 262144 + q[0]*a + q[4]*b;
          check(acc64 === ((vv == 0) ? 1 : -1) * 262144 + ((delta == 0) ? 1 : -1),
                "p4: dec tie1 accumulator offset");
          check($signed(dec_y_b[23]) === gm_round_sat(acc64, FRAC),
                "p4: dec tie +/-1 LSB");
          cov_tie = cov_tie + 1;
        end
      end
    end
    // Decimator coarse tie offset via q[22] (x[24] lands on k=22 at n=46).
    begin : dec_tieq22_blk
      integer vv, uu;
      for (vv = 0; vv < 2; vv = vv + 1) begin
        for (uu = 0; uu < 2; uu = uu + 1) begin
          do_reset();
          gm_reset();
          for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
          stim[23] = (vv == 0) ? 24'sd1 : -24'sd1;
          stim[24] = (uu == 0) ? 24'sd1 : -24'sd1;
          ny = 0;
          for (k = 0; k < 60; k = k + 1) begin
            dec_push(stim[k], k, v, y);
            if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
          end
          acc64 = ((vv == 0) ? 1 : -1) * 262144
                  + q[22] * ((uu == 0) ? 1 : -1);
          check($signed(dec_y_b[23]) === gm_round_sat(acc64, FRAC),
                "p4: dec q22 coarse tie offset");
          cov_tie = cov_tie + 1;
        end
      end
    end
    // Interpolator even-branch ties: g[11]=165519 odd, u at m=0 -> even[11].
    begin : itp_tie_blk
      integer tu [0:3];
      tu[0] = 131072; tu[1] = 393216; tu[2] = -131072; tu[3] = -393216;
      for (n = 0; n < 4; n = n + 1) begin
        do_reset();
        gm_reset();
        for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
        stim[0] = tu[n];
        for (k = 0; k < 60; k = k + 1) begin
          itp_push(stim[k], k, e, o);
          itp_e_b[k] = e; itp_o_b[k] = o;
        end
        acc64 = g[11] * tu[n];
        check($signed(itp_e_b[11]) === gm_round_sat(acc64, FRAC - 1),
              "p4: itp even tie");
        check(itp_o_b[11] === tu[n][23:0], "p4: itp odd exact copy at tie");
        cov_tie = cov_tie + 1;
      end
    end
    // Interpolator +/-1 LSB at m=11: g[0]*a + g[2]*b = +/-1.
    begin : itp_tie1_blk
      integer a, b, delta, uu;
      for (uu = 0; uu < 2; uu = uu + 1) begin
        for (delta = 0; delta < 2; delta = delta + 1) begin
          do_reset();
          gm_reset();
          for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
          if (delta == 0) begin a = -43; b = 1; end
          else            begin a = 43;  b = -1; end
          stim[0]  = (uu == 0) ? 131072 : -131072;
          stim[9]  = b; stim[11] = a;
          for (k = 0; k < 60; k = k + 1) begin
            itp_push(stim[k], k, e, o);
            itp_e_b[k] = e; itp_o_b[k] = o;
          end
          acc64 = g[11] * ((uu == 0) ? 131072 : -131072) + g[0]*a + g[2]*b;
          check(acc64 === g[11] * ((uu == 0) ? 131072 : -131072)
                          + ((delta == 0) ? 1 : -1),
                "p4: itp tie1 accumulator offset");
          check($signed(itp_e_b[11]) === gm_round_sat(acc64, FRAC - 1),
                "p4: itp tie +/-1 LSB");
          cov_tie = cov_tie + 1;
        end
      end
    end

    // ---- Phase 5: both saturation rails (requirement 5) -------------------
    // Sign-aligned worst case |acc| = 2^23 * sum|q|: x[j] = sign(q[46-j])
    // scaled to the rail with overall sign sgn; sgn=+1 -> +8388607 rail,
    // sgn=-1 -> -8388608 rail.  No accumulator wraparound (48-bit P).
    begin : sat_blk
      integer sgn, j, s;
      reg signed [23:0] want;
      for (sgn = 0; sgn < 2; sgn = sgn + 1) begin
        want = (sgn == 0) ? HI24[23:0] : LO24[23:0];
        // Decimator saturation.
        do_reset();
        gm_reset();
        for (k = 0; k < 60; k = k + 1) stim[k] = 24'sd0;
        for (j = 0; j < 47; j = j + 1) begin
          s = (q[46-j] > 0) ? 1 : ((q[46-j] < 0) ? -1 : 0);
          s = s * ((sgn == 0) ? 1 : -1);
          if (s > 0)      stim[j] = HI24[23:0];
          else if (s < 0) stim[j] = LO24[23:0];
        end
        ny = 0;
        for (k = 0; k < 60; k = k + 1) begin
          dec_push(stim[k], k, v, y);
          if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
        end
        check(dec_y_b[23] === want, "p5: dec saturation rail");
        for (k = 0; k < ny; k = k + 1)
          check($signed(dec_y_b[k]) >= LO24 && $signed(dec_y_b[k]) <= HI24,
                "p5: dec output within int24 (no wraparound)");
        cov_sat = cov_sat + 1;
        // Interpolator saturation (even branch, 24 taps).
        do_reset();
        gm_reset();
        for (k = 0; k < 30; k = k + 1) stim[k] = 24'sd0;
        for (j = 0; j < 24; j = j + 1) begin
          s = (g[23-j] > 0) ? 1 : ((g[23-j] < 0) ? -1 : 0);
          s = s * ((sgn == 0) ? 1 : -1);
          if (s > 0)      stim[j] = HI24[23:0];
          else if (s < 0) stim[j] = LO24[23:0];
        end
        for (k = 0; k < 30; k = k + 1) begin
          itp_push(stim[k], k, e, o);
          itp_e_b[k] = e; itp_o_b[k] = o;
        end
        check(itp_e_b[23] === want, "p5: itp saturation rail");
        cov_sat = cov_sat + 1;
      end
    end

    // ---- Phase 6: mid-stream reset abort & odd-phase recovery (req 6) -----
    // Decimator: 25 non-zero samples -> phase_r == 1, non-zero history.
    do_reset();
    gm_reset();
    fill_stream(25);
    for (k = 0; k < 25; k = k + 1)
      dec_push(stim[k], k, v, y);
    @(negedge clk);
    dec_in_valid = 1'b0;                   // stop dec before the itp stream
    // Interpolator: 25 non-zero samples -> non-zero history.
    for (k = 0; k < 25; k = k + 1)
      itp_push(stim[k], k, e, o);
    // Assert reset mid-stream (reset must win over in_valid).
    @(negedge clk);
    rst_n = 1'b0; dec_in_valid = 1'b1; itp_in_valid = 1'b1;
    dec_in_sample = HI24[23:0]; itp_in_sample = HI24[23:0];
    @(posedge clk); #1;
    check(dec_out_valid === 1'b0, "p6: dec valid cleared mid-stream");
    check(dec_out_sample === 24'sd0, "p6: dec sample cleared mid-stream");
    check(itp_out_valid === 1'b0, "p6: itp valid cleared mid-stream");
    check(itp_out_even === 24'sd0 && itp_out_odd === 24'sd0,
          "p6: itp outputs cleared mid-stream");
    check(lb_out_valid === 1'b0, "p6: lb valid cleared mid-stream");
    @(negedge clk);
    rst_n = 1'b1; dec_in_valid = 1'b0; itp_in_valid = 1'b0;
    cov_reset = cov_reset + 1;
    gm_reset();
    // Very next dec sample is n=0 (even): impulse HI, fresh response.
    stim[0] = HI24[23:0];
    for (k = 1; k < 60; k = k + 1) stim[k] = 24'sd0;
    ny = 0;
    for (k = 0; k < 60; k = k + 1) begin
      dec_push(stim[k], k, v, y);
      if (v) begin dec_y_b[ny] = y; ny = ny + 1; end
    end
    check($signed(dec_y_b[0]) === gm_round_sat(q[0] * HI24, FRAC),
          "p6: dec post-reset n=0 impulse (no history leakage)");
    for (m = 0; m < 24; m = m + 1)
      check(dec_y_b[m] === dec_y_b[23-m], "p6: dec post-reset mirror");
    cov_recovery = cov_recovery + 1;
    // Interpolator post-reset: fresh impulse, odd branch zero until m=11.
    do_reset();
    gm_reset();
    for (k = 0; k < 60; k = k + 1)
      stim[k] = (k == 0) ? HI24[23:0] : 24'sd0;
    for (k = 0; k < 60; k = k + 1) begin
      itp_push(stim[k], k, e, o);
      itp_e_b[k] = e; itp_o_b[k] = o;
    end
    check($signed(itp_e_b[0]) === gm_round_sat(g[0] * HI24, FRAC - 1),
          "p6: itp post-reset m=0 impulse (no history leakage)");
    for (k = 0; k < 11; k = k + 1)
      check(itp_o_b[k] === 24'sd0, "p6: itp odd zero before delay (no leak)");
    check(itp_o_b[11] === HI24[23:0], "p6: itp odd exact after reset");
    cov_recovery = cov_recovery + 1;

    // ---- Phase 7: deterministic sweep vs golden model (requirement 7) -----
    // 256 samples through the decimator AND the loopback cascade (2 clk/sample,
    // first 128 with no extra gap, next 128 with 0..3 idle gaps), then 256
    // through the standalone interpolator (back-to-back, then gapped).
    fill_stream(256);
    do_reset();
    gm_reset();
    ny = 0; nz = 0;
    for (k = 0; k < 256; k = k + 1) begin
      if (k >= 128) begin
        gap = (k - 128) % 4;
        for (m = 0; m < gap; m = m + 1) begin
          @(negedge clk);
          dec_in_valid = 1'b0;
          lfsr = lfsr_next(lfsr); dec_in_sample = lfsr[23:0];
          @(posedge clk); #1;
          check(dec_out_valid === 1'b0, "p7: dec valid low in sweep gap");
          cov_sweep_gap = cov_sweep_gap + 1;
        end
      end
      @(negedge clk);
      dec_in_sample = stim[k]; dec_in_valid = 1'b1;
      @(posedge clk); #1;
      check(dec_out_valid === ((k % 2) == 0), "p7: dec sweep phase");
      gm_dec_push($signed({{40{stim[k][23]}}, stim[k]}), v, acc64);
      if (v)
        check($signed(dec_out_sample) === acc64[23:0], "p7: dec sweep value");
      @(negedge clk);
      dec_in_valid = 1'b0;
      @(posedge clk); #1;
      check(lb_out_valid === v, "p7: lb sweep valid");
      if (v) begin
        gm_itp_push(1, acc64, ge, go);
        check($signed(lb_out_even) === ge[23:0], "p7: lb sweep even");
        check($signed(lb_out_odd) === go[23:0], "p7: lb sweep odd");
        lb_z[nz] = lb_out_even; nz = nz + 1;
        lb_z[nz] = lb_out_odd;  nz = nz + 1;
        ny = ny + 1;
      end
      check(dec_out_valid === 1'b0, "p7: dec valid 1-clk pulse (sweep)");
      cov_sweep = cov_sweep + 2;           // one decim + one loopback-cascade
    end
    check(ny == 128 && nz == 256, "p7: sweep dec/lb output counts");
    // Standalone interpolator sweep: same 256 samples, burst then gapped.
    do_reset();
    gm_reset();
    for (k = 0; k < 256; k = k + 1) begin
      if (k >= 128) begin
        gap = (k - 128) % 4;
        for (m = 0; m < gap; m = m + 1) begin
          @(negedge clk);
          itp_in_valid = 1'b0;
          lfsr = lfsr_next(lfsr); itp_in_sample = lfsr[23:0];
          @(posedge clk); #1;
          check(itp_out_valid === 1'b0, "p7: itp valid low in sweep gap");
          cov_sweep_gap = cov_sweep_gap + 1;
        end
      end
      itp_push(stim[k], k, e, o);
      cov_sweep = cov_sweep + 1;
    end
    check(cov_sweep == 768, "p7: sweep covered 768 samples");

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset      == 47,  "coverage: reset clears");
    check(cov_idle       == 16,  "coverage: directed idle-hold cycles");
    check(cov_gap_idle   == 382, "coverage: burst-vs-gap idle cycles");
    check(cov_dec_burst  == 64,  "coverage: dec burst samples");
    check(cov_dec_gap    == 64,  "coverage: dec gapped samples");
    check(cov_itp_burst  == 64,  "coverage: itp burst samples");
    check(cov_itp_gap    == 64,  "coverage: itp gapped samples");
    check(cov_odd        == 1040, "coverage: explicit odd-delay checks");
    check(cov_impulse    == 4,   "coverage: impulse runs");
    check(cov_dc         == 6,   "coverage: DC unity runs");
    check(cov_tie        == 22,  "coverage: GAP-1 tie runs");
    check(cov_sat        == 4,   "coverage: saturation rail runs");
    check(cov_recovery   == 2,   "coverage: mid-stream reset recoveries");
    check(cov_sweep      == 768, "coverage: sweep samples");
    check(cov_sweep_gap  == 384, "coverage: sweep idle-gap cycles");

    $display("COVERAGE: reset=%0d idle=%0d gap_idle=%0d dec_burst=%0d dec_gap=%0d",
             cov_reset, cov_idle, cov_gap_idle, cov_dec_burst, cov_dec_gap);
    $display("COVERAGE: itp_burst=%0d itp_gap=%0d odd=%0d impulse=%0d dc=%0d tie=%0d",
             cov_itp_burst, cov_itp_gap, cov_odd, cov_impulse, cov_dc, cov_tie);
    $display("COVERAGE: sat=%0d recovery=%0d sweep=%0d sweep_gap=%0d",
             cov_sat, cov_recovery, cov_sweep, cov_sweep_gap);
    $display("PASS: tb_hb96k_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire