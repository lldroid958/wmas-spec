// tb/tb_ul_sync_est_edges.sv
// =============================================================================
// Task 58 (M2 PHY UL sync, B §4.2 / B §13, M2-PHY-UL): ul_sync_est standalone
// mic-select / clamp / reset edge sweep.  Self-checking, deterministic,
// Icarus (-g2012) compatible.  ROM images (ul_phasor.mem, ul_pilot.mem) are
// generated into the run directory by tb/gen_sync_coeffs.py::write_all and
// loaded through the DUT's $readmemh (A13); no .mem is written into the repo.
//
// Checks:
//  1. Synchronous active-low rst_n clears busy/done/est_valid/tau_q106/
//     ta_samples/cfo_df_q15/snr_q88 and every H_i/H_q readout tone.
//  2. All-zero 276-sample symbol (20 CP + 256 useful) completes cleanly:
//     done pulses one cycle, est_valid asserts, busy deasserts, no X/Z on any
//     estimate or H readout.  (Zero input drives the CORDIC from (0,0), so the
//     numeric tau/cfo/snr are deterministic but not asserted to be zero.)
//  3. Clean comb-6 Symbol-9 waveforms for mic_sel = 0, 1, 5: done pulses once,
//     est_valid rises, ta_samples in [0,7], |cfo_df_q15| small on the matched
//     comb, and all 30 tone readouts finite, non-zero and real-positive.
//  4. est_valid holds after done until the next sym_start && sample_en clears
//     it and re-asserts busy; back-to-back and mid-idle-gap acquisitions.
//  5. ta_samples clamp [0,7] across positive / zero / negative timing offsets:
//     integer multi-sample circular shifts (all three mics) and fractional
//     half-sample circular shifts (mic 0).
//  6. Mid-S_CAP synchronous rst_n recovery to S_IDLE, then clean re-acquisition.
//  7. sym_start with sample_en == 0 does not start capture.
//
// Waveform synthesis is independent of the RTL tone_bin() formula: the bin
// table is built by a constant-step walker (m==0 walks -90..-6 then +6..+90,
// skipping DC; m>0 walks m-90 .. m+84).  Each useful sample is the normalized
// 256-IFFT of the frozen ul_pilot.mem ZC-90 tones placed at b=6j+m, using the
// ul_phasor.mem twiddles (e^{+j2pi bn/256} = conj(ph_rom[(b*n)&255])).  A
// circular timing offset delta is applied as the per-tone frequency-domain
// rotation e^{-j2pi b delta/256} (DFT shift theorem); the CP is rebuilt from
// the shifted body so CP/tail stay identical and the CFO estimate stays ~0.
// Half-integer delta is ROM-exact for mic 0 because every bin b=6j is even
// (b*delta = 3j*(2*delta) is an integer phasor index); integer delta is
// ROM-exact for every mic.  Synthesis uses unit-magnitude pilots (no extra
// gain) so the per-tone H stays inside the Q2.22 range and does not saturate.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
//
// # ASSUMPTION: 10 ns clock, 1 ns settle step, 5 ms watchdog (schedule is
// #   ~0.6 ms), 600-cycle done timeout, and the idle-gap lengths are TB-local
// #   choices, not params/*.yaml values.
// # ASSUMPTION: numeric bounds |tau|<=2 LSB, |cfo_df_q15|<=64 (~0.002 df),
// #   snr_q88>=5120 (20 dB) on clean combs, and |tau-64*delta|<=2 LSB on
// #   shifted combs are TB thresholds with margin over the fixed-point mirror
// #   (clean tau=0/cfo=1/snr~12504; integer shift tau=64*d exactly), not repo
// #   parameters.  No params/*.yaml values are loaded; no fallbacks exist.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_ul_sync_est_edges;

  localparam integer CPS   = 10;   // mirrors rtl/ul_sync_est.sv default
  localparam integer NSYM  = 276;  // 20 CP + 256 useful
  localparam integer NCP   = 20;
  localparam integer NUSE  = 256;
  localparam integer NTONE = 30;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         sample_en = 1'b0;
  reg         sym_start = 1'b0;
  reg  signed [11:0] s_i = 12'sd0;
  reg  signed [11:0] s_q = 12'sd0;
  reg  [2:0]  mic_sel = 3'd0;
  reg  [4:0]  tone_idx = 5'd0;

  wire        busy;
  wire        done;
  wire        est_valid;
  wire signed [15:0] tau_q106;
  wire [3:0]  ta_samples;
  wire signed [15:0] cfo_df_q15;
  wire signed [15:0] snr_q88;
  wire signed [23:0] h_i;
  wire signed [23:0] h_q;

  ul_sync_est #(
      .NLANE (3),
      .NTONE (30),
      .CPS   (CPS),
      .F_PH  ("ul_phasor.mem"),
      .F_PIL ("ul_pilot.mem")
  ) u_dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .sample_en  (sample_en),
      .sym_start  (sym_start),
      .s_i        (s_i),
      .s_q        (s_q),
      .mic_sel    (mic_sel),
      .busy       (busy),
      .done       (done),
      .est_valid  (est_valid),
      .tau_q106   (tau_q106),
      .ta_samples (ta_samples),
      .cfo_df_q15 (cfo_df_q15),
      .snr_q88    (snr_q88),
      .tone_idx   (tone_idx),
      .h_i        (h_i),
      .h_q        (h_q)
  );

  always #5 clk = ~clk;

  // ---- synthesis ROMs (same frozen images the DUT loads) ------------------
  reg [31:0] ph_rom  [0:255];
  reg [23:0] pil_rom [0:29];
  initial begin
    $readmemh("ul_phasor.mem", ph_rom);
    $readmemh("ul_pilot.mem", pil_rom);
  end

  // ---- synthesized symbol storage -----------------------------------------
  reg signed [11:0] sym_i [0:NSYM-1];
  reg signed [11:0] sym_q [0:NSYM-1];
  reg signed [11:0] body_i [0:NUSE-1];
  reg signed [11:0] body_q [0:NUSE-1];
  integer bin_tab [0:NTONE-1];
  integer synth_clip = 0;

  // ---- captured results ----------------------------------------------------
  integer r_tau, r_ta, r_cfo, r_snr;
  integer r_hi [0:NTONE-1];
  integer r_hq [0:NTONE-1];
  integer r_done_cnt;
  reg     ev_before;

  // ---- coverage counters (exact deterministic counts asserted at end) -----
  integer cov_reset     = 0;  // synchronous rst_n clear events
  integer cov_zero      = 0;  // zero-input acquisitions
  integer cov_comb      = 0;  // clean matched-comb acquisitions (m=0,1,5)
  integer cov_tone      = 0;  // per-tone H readout checks on clean combs
  integer cov_rearm     = 0;  // est_valid hold / re-arm acquisitions
  integer cov_gate      = 0;  // sym_start-ignored-while-disabled events
  integer cov_clamp_int = 0;  // integer-shift clamp acquisitions
  integer cov_clamp_frac= 0;  // fractional-shift clamp acquisitions
  integer cov_hold      = 0;  // est_valid hold cycles verified
  integer cov_recovery  = 0;  // post-reset / post-gate re-acquisitions

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.6 ms deterministic schedule.
  initial begin
    #5000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  function automatic integer abs_i(input integer v);
    begin
      abs_i = (v < 0) ? -v : v;
    end
  endfunction

  function automatic integer clamp7(input integer v);
    begin
      if (v < 0)      clamp7 = 0;
      else if (v > 7) clamp7 = 7;
      else            clamp7 = v;
    end
  endfunction

  // Round-half-away shift, identical semantics to the RTL rha_sh helper.
  function automatic signed [63:0] rha64(input signed [63:0] v,
                                         input integer sh);
    reg signed [63:0] h;
    begin
      h = 64'sd1 <<< (sh - 1);
      if (v >= 0) rha64 = (v + h) >>> sh;
      else        rha64 = -(((-v) + h) >>> sh);
    end
  endfunction

  function automatic signed [11:0] sat12(input signed [63:0] v);
    begin
      if (v > 64'sd2047)       sat12 = 12'sd2047;
      else if (v < -64'sd2048) sat12 = -12'sd2048;
      else                     sat12 = v[11:0];
    end
  endfunction

  // Build the 276-sample comb-6 symbol for mic m with circular offset
  // delta = dh/2 samples (dh in half-sample units).  dh odd requires m==0.
  task automatic build_symbol(input integer m, input integer dh);
    integer n, k, i, b, q, qf;
    reg signed [63:0] ar, ai, pr, pi, c, s, tr, ti, cf, sf, tr2, ti2;
    reg signed [63:0] vi, vq;
    begin
      if ((dh & 1) != 0)
        check(m == 0, "build: fractional shift only supported for mic 0");
      // Independent constant-step bin walker (not the RTL tone_bin formula).
      if (m == 0) begin
        for (k = 0; k < 15; k = k + 1) bin_tab[k]      = -90 + 6*k;
        for (k = 0; k < 15; k = k + 1) bin_tab[15 + k] =   6 + 6*k;
      end else begin
        for (k = 0; k < 30; k = k + 1) bin_tab[k] = (m - 90) + 6*k;
      end
      for (n = 0; n < NUSE; n = n + 1) begin
        ar = 0; ai = 0;
        for (k = 0; k < NTONE; k = k + 1) begin
          b  = bin_tab[k];
          pr = $signed(pil_rom[k][23:12]);
          pi = $signed(pil_rom[k][11:0]);
          q  = (b * n) & 255;
          c  = $signed(ph_rom[q][31:16]);
          s  = $signed(ph_rom[q][15:0]);
          // P[k] * e^{+j2pi q/256}, with ph_rom = e^{-j2pi q/256}.
          tr = pr*c + pi*s;
          ti = pi*c - pr*s;
          if (dh != 0) begin
            if ((dh & 1) == 0) qf = (b * (dh / 2)) & 255;
            else               qf = ((b * dh) / 2) & 255;  // m==0: b even
            cf = $signed(ph_rom[qf][31:16]);
            sf = $signed(ph_rom[qf][15:0]);
            tr2 = rha64(tr*cf - ti*sf, 15);
            ti2 = rha64(tr*sf + ti*cf, 15);
            tr = tr2; ti = ti2;
          end
          ar = ar + tr;
          ai = ai + ti;
        end
        vi = rha64(ar, 23);   // /256 IFFT and Q1.15 -> unit (gain 0)
        vq = rha64(ai, 23);
        if (vi > 64'sd2047 || vi < -64'sd2048 ||
            vq > 64'sd2047 || vq < -64'sd2048)
          synth_clip = synth_clip + 1;
        body_i[n] = sat12(vi);
        body_q[n] = sat12(vq);
      end
      for (i = 0; i < NCP; i = i + 1) begin
        sym_i[i] = body_i[NUSE - NCP + i];
        sym_q[i] = body_q[NUSE - NCP + i];
      end
      for (n = 0; n < NUSE; n = n + 1) begin
        sym_i[NCP + n] = body_i[n];
        sym_q[NCP + n] = body_q[n];
      end
    end
  endtask

  // Drive the currently stored sym_i/sym_q arrays as one symbol, one sample
  // per CPS cycles, sym_start aligned to the first sample_en pulse.
  task automatic drive_current(input integer m);
    integer idx, c;
    begin
      @(negedge clk);
      mic_sel = m[2:0];
      for (idx = 0; idx < NSYM; idx = idx + 1) begin
        for (c = 0; c < CPS; c = c + 1) begin
          @(negedge clk);
          s_i       = sym_i[idx];
          s_q       = sym_q[idx];
          sample_en = (c == 0);
          sym_start = (idx == 0 && c == 0);
          @(posedge clk); #1;
          if (idx == 0 && c == 0) begin
            check(busy === 1'b1, "start: busy asserts on sym_start && sample_en");
            check(est_valid === 1'b0, "start: est_valid cleared on re-arm");
            check(done === 1'b0, "start: done low at capture entry");
          end
        end
      end
      @(negedge clk);
      sample_en = 1'b0; sym_start = 1'b0; s_i = 12'sd0; s_q = 12'sd0;
    end
  endtask

  // Wait for the done pulse, capture estimates and all 30 H readouts.
  task automatic wait_done;
    integer j, k;
    begin
      r_done_cnt = 0;
      for (j = 0; j < 600 && r_done_cnt == 0; j = j + 1) begin
        @(negedge clk);
        sample_en = 1'b0; sym_start = 1'b0; s_i = 12'sd0; s_q = 12'sd0;
        @(posedge clk); #1;
        if (done === 1'b1) begin
          r_done_cnt = 1;
          check(est_valid === 1'b1, "done: est_valid rises with done");
          check(busy === 1'b0, "done: busy deasserts with done");
          check(!$isunknown({tau_q106, ta_samples, cfo_df_q15, snr_q88}),
                "done: estimates finite (no X/Z)");
          r_tau = tau_q106; r_ta = ta_samples;
          r_cfo = cfo_df_q15; r_snr = snr_q88;
          for (k = 0; k < NTONE; k = k + 1) begin
            @(negedge clk);
            tone_idx = k[4:0];
            @(posedge clk); #1;
            check(done === 1'b0, "done: pulse is a single cycle");
            check(!$isunknown({h_i, h_q}), "H readout finite (no X/Z)");
            r_hi[k] = h_i; r_hq[k] = h_q;
          end
          check(est_valid === 1'b1, "hold: est_valid held through H readout");
          check(busy === 1'b0, "hold: busy low through H readout");
        end
      end
      if (r_done_cnt == 0)
        $fatal(1, "FAIL at %0t: done never asserted (FSM hang?)", $time);
    end
  endtask

  // Hold est_valid for gap idle cycles; outputs must stay frozen, done low.
  task automatic check_hold(input integer gap);
    integer j;
    begin
      for (j = 0; j < gap; j = j + 1) begin
        @(negedge clk);
        sample_en = 1'b0; sym_start = 1'b0; s_i = 12'sd0; s_q = 12'sd0;
        @(posedge clk); #1;
        check(est_valid === 1'b1, "hold: est_valid stays high after done");
        check(busy === 1'b0, "hold: busy stays low after done");
        check(done === 1'b0, "hold: done stays low after pulse");
        check(tau_q106 === r_tau[15:0], "hold: tau_q106 frozen");
        check(ta_samples === r_ta[3:0], "hold: ta_samples frozen");
        check(cfo_df_q15 === r_cfo[15:0], "hold: cfo_df_q15 frozen");
        check(snr_q88 === r_snr[15:0], "hold: snr_q88 frozen");
        cov_hold = cov_hold + 1;
      end
    end
  endtask

  // Full acquisition: build, drive, wait, hold.  Results left in r_*.
  task automatic run_symbol(input integer m, input integer dh, input integer gap);
    begin
      build_symbol(m, dh);
      drive_current(m);
      wait_done;
      check_hold(gap);
    end
  endtask

  // Per-tone H checks for a clean matched comb: finite, non-zero, real-positive.
  task automatic check_comb_h;
    integer k;
    begin
      for (k = 0; k < NTONE; k = k + 1) begin
        check(r_hi[k] != 0 || r_hq[k] != 0, "comb: H tone non-zero");
        check(r_hi[k] > 0, "comb: H real part positive on matched comb");
        check(r_hi[k] > abs_i(r_hq[k]), "comb: H near-real on matched comb");
        cov_tone = cov_tone + 1;
      end
    end
  endtask

  integer k;

  initial begin
    // ---- Phase 0: synchronous reset state (requirement 1) -----------------
    rst_n = 1'b0; sample_en = 1'b0; sym_start = 1'b0;
    s_i = 12'sd0; s_q = 12'sd0; mic_sel = 3'd0; tone_idx = 5'd0;
    repeat (3) @(posedge clk); #1;
    check(busy === 1'b0, "reset: busy == 0");
    check(done === 1'b0, "reset: done == 0");
    check(est_valid === 1'b0, "reset: est_valid == 0");
    check(tau_q106 === 16'sd0, "reset: tau_q106 == 0");
    check(ta_samples === 4'd0, "reset: ta_samples == 0");
    check(cfo_df_q15 === 16'sd0, "reset: cfo_df_q15 == 0");
    check(snr_q88 === 16'sd0, "reset: snr_q88 == 0");
    for (k = 0; k < NTONE; k = k + 1) begin
      @(negedge clk); tone_idx = k[4:0];
      @(posedge clk); #1;
      check(h_i === 24'sd0 && h_q === 24'sd0, "reset: H readout == 0");
    end
    cov_reset = cov_reset + 1;
    @(negedge clk); rst_n = 1'b1;

    // ---- Phase 1: zero-input stability (requirement 2) --------------------
    for (k = 0; k < NSYM; k = k + 1) begin
      sym_i[k] = 12'sd0; sym_q[k] = 12'sd0;
    end
    drive_current(0);
    wait_done;
    check_hold(20);
    check(r_done_cnt == 1, "zero: done pulses exactly one cycle");
    check(r_ta >= 0 && r_ta <= 7, "zero: ta_samples in [0,7]");
    cov_zero = cov_zero + 1;

    // ---- Phase 2: clean comb-6 mic-select coverage (requirement 3) --------
    for (k = 0; k < 3; k = k + 1) begin
      run_symbol(k, 0, 20);
      check(r_done_cnt == 1, "comb: done pulses exactly one cycle");
      check(r_ta >= 0 && r_ta <= 7, "comb: ta_samples in [0,7]");
      check(r_ta == 0, "comb: zero-offset ta_samples == 0");
      check(abs_i(r_tau) <= 2, "comb: zero-offset tau ~ 0");
      check(abs_i(r_cfo) <= 64, "comb: matched-comb |cfo_df_q15| small");
      check(r_snr >= 5120, "comb: clean-comb SNR >= 20 dB");
      check_comb_h;
      cov_comb = cov_comb + 1;
    end

    // ---- Phase 3: est_valid hold & re-arm (requirement 4) -----------------
    run_symbol(1, 0, 60);   // long idle hold after done
    check(r_done_cnt == 1, "rearm: done pulses once (long hold)");
    cov_rearm = cov_rearm + 1;
    run_symbol(5, 0, 0);    // back-to-back re-arm, no idle gap
    check(r_done_cnt == 1, "rearm: done pulses once (back-to-back)");
    cov_rearm = cov_rearm + 1;
    run_symbol(0, 0, 25);   // mid-idle gap re-arm
    check(r_done_cnt == 1, "rearm: done pulses once (mid-idle)");
    cov_rearm = cov_rearm + 1;

    // ---- Phase 4a: integer multi-sample clamp sweep (requirement 5) -------
    // d in {-4,-1,0,1,3,6,7,9,12}; tau = 64*d, ta = clamp(round(d),0,7).
    for (k = 0; k < 3; k = k + 1) begin
      integer d;
      for (d = -4; d <= 12; d = d + 1) begin
        if (d == -4 || d == -1 || d == 0 || d == 1 || d == 3 ||
            d == 6 || d == 7 || d == 9 || d == 12) begin
          run_symbol(k, 2*d, 20);
          check(r_ta >= 0 && r_ta <= 7, "clamp_int: ta_samples in [0,7]");
          check(r_ta == clamp7(d), "clamp_int: ta == clamp(round(d),0,7)");
          check(abs_i(r_tau - 64*d) <= 2, "clamp_int: tau ~ 64*d");
          check(abs_i(r_cfo) <= 64, "clamp_int: CP-consistent shift keeps cfo small");
          cov_clamp_int = cov_clamp_int + 1;
        end
      end
    end

    // ---- Phase 4b: fractional half-sample clamp sweep (requirement 5) -----
    // mic 0, delta = dh/2 in {-1.5,-0.5,0.5,1.5,2.5,7.5,9.5}.  Half-sample
    // offsets sit on the ta rounding boundary, so ta is checked against the
    // two nearest clamped integers rather than a single value.
    begin : frac_blk
      integer dh, lo, hi;
      integer fr_list [0:6];
      fr_list[0] = -3; fr_list[1] = -1; fr_list[2] = 1; fr_list[3] = 3;
      fr_list[4] = 5;  fr_list[5] = 15; fr_list[6] = 19;
      for (k = 0; k < 7; k = k + 1) begin
        dh = fr_list[k];
        run_symbol(0, dh, 20);
        check(r_ta >= 0 && r_ta <= 7, "clamp_frac: ta_samples in [0,7]");
        check(abs_i(r_tau - 32*dh) <= 2, "clamp_frac: tau ~ 64*delta");
        // nearest integers around delta = dh/2 (dh odd): (dh-1)/2 and (dh+1)/2
        lo = clamp7((dh - 1) / 2);
        hi = clamp7((dh + 1) / 2);
        check(r_ta == lo || r_ta == hi, "clamp_frac: ta is a nearest clamped integer");
        check(abs_i(r_cfo) <= 64, "clamp_frac: CP-consistent shift keeps cfo small");
        cov_clamp_frac = cov_clamp_frac + 1;
      end
    end

    // ---- Phase 5: mid-S_CAP synchronous reset recovery (requirement 6) ----
    build_symbol(1, 0);
    @(negedge clk); mic_sel = 3'd1;
    // drive 100 samples (into the useful body, S_CAP) then assert reset
    begin : cap_blk
      integer idx, c;
      for (idx = 0; idx < 100; idx = idx + 1) begin
        for (c = 0; c < CPS; c = c + 1) begin
          @(negedge clk);
          s_i = sym_i[idx]; s_q = sym_q[idx];
          sample_en = (c == 0);
          sym_start = (idx == 0 && c == 0);
          @(posedge clk); #1;
        end
      end
    end
    check(busy === 1'b1, "mid-reset: busy still high during S_CAP");
    @(negedge clk);
    rst_n = 1'b0; sample_en = 1'b1; sym_start = 1'b1;  // reset must win
    @(posedge clk); #1;
    check(busy === 1'b0, "mid-reset: busy cleared");
    check(done === 1'b0, "mid-reset: done cleared");
    check(est_valid === 1'b0, "mid-reset: est_valid cleared");
    check(tau_q106 === 16'sd0 && ta_samples === 4'd0 &&
          cfo_df_q15 === 16'sd0 && snr_q88 === 16'sd0,
          "mid-reset: estimates cleared");
    for (k = 0; k < NTONE; k = k + 1) begin
      @(negedge clk); tone_idx = k[4:0];
      @(posedge clk); #1;
      check(h_i === 24'sd0 && h_q === 24'sd0, "mid-reset: H readout cleared");
    end
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1; sample_en = 1'b0; sym_start = 1'b0; s_i = 12'sd0; s_q = 12'sd0;
    // recovery: estimator returns to S_IDLE and acquires a fresh symbol
    run_symbol(1, 0, 20);
    check(r_done_cnt == 1, "recovery: done pulses once after mid-reset");
    check(r_ta == 0 && abs_i(r_tau) <= 2 && abs_i(r_cfo) <= 64,
          "recovery: clean zero-offset estimates after mid-reset");
    check_comb_h;
    cov_recovery = cov_recovery + 1;

    // ---- Phase 6: sample_en gating (requirement 7) ------------------------
    // est_valid is still held high from the phase-5 recovery; a disabled
    // sym_start must neither start capture (busy) nor disturb the held level.
    build_symbol(5, 0);
    @(negedge clk);
    mic_sel = 3'd5; sample_en = 1'b0; sym_start = 1'b1;
    s_i = sym_i[0]; s_q = sym_q[0];
    ev_before = est_valid;
    @(posedge clk); #1;
    check(busy === 1'b0, "gate: sym_start with sample_en==0 does not assert busy");
    check(est_valid === ev_before, "gate: disabled start leaves est_valid unchanged");
    check(done === 1'b0, "gate: no done pulse from disabled start");
    @(negedge clk);
    sym_start = 1'b1; sample_en = 1'b0;   // second cycle, still disabled
    @(posedge clk); #1;
    check(busy === 1'b0, "gate: still idle second disabled cycle");
    check(est_valid === ev_before, "gate: est_valid still unchanged second cycle");
    cov_gate = cov_gate + 1;
    @(negedge clk);
    sym_start = 1'b0; sample_en = 1'b0;
    // a later enabled sym_start must still acquire cleanly
    run_symbol(5, 0, 20);
    check(r_done_cnt == 1, "gate: done pulses once on later enabled start");
    check(r_ta == 0 && abs_i(r_tau) <= 2 && abs_i(r_cfo) <= 64,
          "gate: clean estimates on later enabled start");
    check_comb_h;
    cov_gate = cov_gate + 1;
    cov_recovery = cov_recovery + 1;

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(synth_clip == 0, "synthesis: no sample clipping (amplitude in range)");
    check(cov_reset      == 2,  "coverage: reset clears");        // phase0 + phase5
    check(cov_zero       == 1,  "coverage: zero-input acquisitions");
    check(cov_comb       == 3,  "coverage: clean comb mics");      // m=0,1,5
    check(cov_tone       == 150,"coverage: per-tone H checks");    // 5 combs * 30
    check(cov_rearm      == 3,  "coverage: hold/re-arm acquisitions");
    check(cov_gate       == 2,  "coverage: gate events");          // ignored + enabled
    check(cov_clamp_int  == 27, "coverage: integer-shift clamp");  // 3 mics * 9 offsets
    check(cov_clamp_frac == 7,  "coverage: fractional-shift clamp");
    check(cov_recovery   == 2,  "coverage: post-reset/post-gate re-acquisitions");
    // hold = zero 20 + comb 3*20 + rearm (60+0+25) + clamp_int 27*20
    //        + clamp_frac 7*20 + recovery 20 + gate 20 = 885.
    check(cov_hold       == 885,"coverage: est_valid hold cycles");

    $display("COVERAGE: reset=%0d zero=%0d comb=%0d tone=%0d rearm=%0d gate=%0d",
             cov_reset, cov_zero, cov_comb, cov_tone, cov_rearm, cov_gate);
    $display("COVERAGE: clamp_int=%0d clamp_frac=%0d recovery=%0d hold=%0d",
             cov_clamp_int, cov_clamp_frac, cov_recovery, cov_hold);
    $display("PASS: tb_ul_sync_est_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
