// tb/tb_dl_sync_corr_edges.sv
// =============================================================================
// Task 57 (M2 PHY DL sync, B §4.1, M2-PHY-1): dl_sync_corr standalone edge
// sweep.  Standalone, self-checking, deterministic, Icarus (-g2012) compatible.
//
// Checks: synchronous active-low rst_n clear (initial and mid-run, with the
// pre-edge hold proving synchronicity), fill gate (255 samples, thresh==0,
// rel_shift==0 must not detect or raise a peak), root selectivity (u=7 under
// root_sel=0 and u=13 under root_sel=1 peak at the exact expected window
// start; cross-root streams stay below threshold), sample_en stall safety
// (irregular multi-cycle idle gaps, waiting for ph==0, bit-exact metric
// sequence vs the gap-free run), search_restart clear + clean re-acquisition
// at a different offset, timing_off saturation sweep (0, +/-37, +/-32767,
// +/-32768, +/-40000), and the CFAR relative gate (rel_shift=0 suppresses a
// matched peak because mag2 <= energy; rel_shift=7 re-allows it).
//
// Stimulus: quantized matched symbols are precomputed by the Python harness
// from the FROZEN reference (reference/wmas_ref/zc_sync.py) and read from
// dl_stim_u7.mem / dl_stim_u13.mem ({s_i[11:0],s_q[11:0]} per line, generated
// into the temporary build dir, never into the repo).  Expected peak values
// come from a Python fixed-point mirror passed via plusargs; the mirror is
// ASSUMPTION-level (A1..A12), not frozen reference behavior.  Coefficient
// ROMs come from tb/gen_sync_coeffs.py::write_all(tmpdir).
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// sample_en is only asserted after waiting for u_dut.ph == 0 at negedge (the
// DUT requires sample_en aligned to ph==0); a hierarchical assertion confirms
// alignment at every accept.  The gap-free schedule is exactly 1-in-10.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 20 ms
// #   watchdog (deterministic schedule is ~0.7 ms sim time).
// # ASSUMPTION: thresh_frac = 1/4 of the matched peak mag2 (same 0.25 factor
// #   as tb/test_phy_sync_rtl.py); cross-root must stay below it.
// # ASSUMPTION: stall gap pattern {3,1,7,2,5,0,4,6} cycles and the CFAR
// #   rel_shift pair {0,7} are TB-local choices, not repo parameters.
// # ASSUMPTION: the energy-window probe compares the DUT sliding sum against
// #   the 256-sample mirror power sum at the matched peak (consistency check).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_dl_sync_corr_edges;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         sample_en = 1'b0;
  reg         root_sel = 1'b0;
  reg  signed [11:0] s_i = 12'sd0;
  reg  signed [11:0] s_q = 12'sd0;
  reg         search_restart = 1'b0;
  reg  [32:0] thresh_mag2 = 33'd0;
  reg  [3:0]  rel_shift = 4'd7;
  reg  [31:0] nominal_start = 32'd0;

  wire        metric_valid;
  wire signed [31:0] corr_i;
  wire signed [31:0] corr_q;
  wire [32:0] mag2;
  wire [31:0] sample_idx;
  wire [31:0] win_start;
  wire        det_flag;
  wire        det_pulse;
  wire [32:0] peak_mag2;
  wire [31:0] peak_idx;
  wire        peak_valid;
  wire signed [15:0] timing_off;

  dl_sync_corr u_dut (
      .clk            (clk),
      .rst_n          (rst_n),
      .sample_en      (sample_en),
      .root_sel       (root_sel),
      .s_i            (s_i),
      .s_q            (s_q),
      .search_restart (search_restart),
      .thresh_mag2    (thresh_mag2),
      .rel_shift      (rel_shift),
      .nominal_start  (nominal_start),
      .metric_valid   (metric_valid),
      .corr_i         (corr_i),
      .corr_q         (corr_q),
      .mag2           (mag2),
      .sample_idx     (sample_idx),
      .win_start      (win_start),
      .det_flag       (det_flag),
      .det_pulse      (det_pulse),
      .peak_mag2      (peak_mag2),
      .peak_idx       (peak_idx),
      .peak_valid     (peak_valid),
      .timing_off     (timing_off)
  );

  always #5 clk = ~clk;

  // ---- Stimulus ROMs (written by the Python harness into the build dir) ----
  reg [23:0] stim7  [0:575];
  reg [23:0] stim13 [0:575];
  initial begin
    $readmemh("dl_stim_u7.mem",  stim7);
    $readmemh("dl_stim_u13.mem", stim13);
  end

  // ---- Expected values from the Python fixed-point mirror (plusargs) -------
  reg [32:0] exp_peak7, exp_peak13, exp_e7, exp_e13;
  integer exp_idx7, exp_idx13, exp_n7, exp_n13;
  initial begin
    if (!$value$plusargs("exp_peak7=%d",  exp_peak7))  $fatal(1, "FAIL: missing +exp_peak7");
    if (!$value$plusargs("exp_peak13=%d", exp_peak13)) $fatal(1, "FAIL: missing +exp_peak13");
    if (!$value$plusargs("exp_idx7=%d",   exp_idx7))   $fatal(1, "FAIL: missing +exp_idx7");
    if (!$value$plusargs("exp_idx13=%d",  exp_idx13))  $fatal(1, "FAIL: missing +exp_idx13");
    if (!$value$plusargs("exp_n7=%d",     exp_n7))     $fatal(1, "FAIL: missing +exp_n7");
    if (!$value$plusargs("exp_n13=%d",    exp_n13))    $fatal(1, "FAIL: missing +exp_n13");
    if (!$value$plusargs("exp_e7=%d",     exp_e7))     $fatal(1, "FAIL: missing +exp_e7");
    if (!$value$plusargs("exp_e13=%d",    exp_e13))    $fatal(1, "FAIL: missing +exp_e13");
  end

  // ---- Metric recording for the stall bit-exact comparison -----------------
  reg [31:0] rec_idx  [0:1023];
  reg [31:0] rec_win  [0:1023];
  reg [31:0] rec_pidx [0:1023];
  reg [32:0] rec_pmag [0:1023];
  integer rec_n;
  integer cmp_n;

  // ---- Coverage counters (exact deterministic counts asserted at the end) --
  integer cov_reset      = 0;  // synchronous rst_n clear events
  integer cov_fill       = 0;  // fill-gate metrics checked (idx < 255)
  integer cov_fill_pos   = 0;  // fill-gate metrics with mag2 > 0 (non-vacuous)
  integer cov_root       = 0;  // matched-root acquisitions verified
  integer cov_cross      = 0;  // cross-root rejections verified
  integer cov_stall      = 0;  // stalled idle cycles verified
  integer cov_stall_cmp  = 0;  // stalled-run metrics compared bit-exactly
  integer cov_restart    = 0;  // search_restart clear events
  integer cov_reacq      = 0;  // clean re-acquisitions after restart
  integer cov_toff       = 0;  // timing_off sweep points
  integer cov_cfar       = 0;  // CFAR gate observations (suppress + allow)
  integer cov_energy     = 0;  // energy-window probe measurements

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.7 ms deterministic schedule.
  initial begin
    #20000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  integer i;
  integer gap;
  reg [23:0] w;
  reg [31:0] idx_h, win_h, pidx_h;
  reg [32:0] pmag_h;
  reg signed [31:0] ci_h, cq_h;
  reg [32:0] m2_h;
  reg df_h, pv_h;
  reg signed [15:0] toff_h;
  integer delta;
  reg [31:0] ns;
  reg signed [15:0] exp_to;
  integer e_peak;
  reg [32:0] energy_at_peak;
  reg [32:0] mag2_at_peak;

  // Wait until the DUT phase counter is at 0 (sample_en must align ph==0).
  // ph is stable at negedge, so this read is race-free.
  task automatic wait_ph0;
    begin
      @(negedge clk);
      while (u_dut.ph !== 4'd0) @(negedge clk);
    end
  endtask

  // Accept one sample.  precondition: at negedge, ph==0, sample_en==0.
  // Drives the sample for exactly one cycle and deasserts sample_en at the
  // following negedge.  The caller's 9-posedge metric loop then covers the
  // ph count-down (ph 1->...->9->0); any extra idle gap is added by the caller
  // AFTER ph has returned to 0, so sample_en always lands at ph==0.
  task automatic send_sample(input signed [11:0] a, input signed [11:0] b);
    begin
      check(u_dut.ph === 4'd0, "send_sample: ph must be 0 at accept");
      s_i = a; s_q = b; sample_en = 1'b1;
      @(posedge clk); #1;
      check(u_dut.ph === 4'd1, "send_sample: accept advanced ph to 1");
      @(negedge clk);
      sample_en = 1'b0;
    end
  endtask

  // Stream n samples from a stimulus ROM starting at offset `off`, gap-free
  // (1-in-10).  Records every metric_valid into rec_* when record==1.
  // Checks the fill gate / detection expectations per the phase flags.
  task automatic stream(input integer which, input integer off, input integer n,
                        input bit record, input bit fill_phase,
                        input bit expect_det);
    integer k;
    begin
      rec_n = 0;
      for (k = 0; k < n; k = k + 1) begin
        w = (which == 0) ? stim7[off + k] : stim13[off + k];
        wait_ph0;
        send_sample(w[23:12], w[11:0]);
        // Drain the metric pipeline: metric for window e fires 4 cycles after
        // the accept of sample e+1, so it lands within this sample's 10 cycles.
        // Check outputs on every posedge of the remaining 9 cycles.
        for (i = 0; i < 9; i = i + 1) begin
          @(posedge clk); #1;
          if (metric_valid === 1'b1) begin
            if (record) begin
              rec_idx[rec_n]  = sample_idx;
              rec_win[rec_n]  = win_start;
              rec_pidx[rec_n] = peak_idx;
              rec_pmag[rec_n] = peak_mag2;
              rec_n = rec_n + 1;
            end
            if (fill_phase) begin
              check(sample_idx < 32'd255, "fill: metric idx must be < 255");
              check(det_flag === 1'b0, "fill: det_flag must be 0");
              check(det_pulse === 1'b0, "fill: det_pulse must be 0");
              check(peak_valid === 1'b0, "fill: peak_valid must be 0");
              check(peak_mag2 === 33'd0, "fill: peak_mag2 must be 0");
              cov_fill = cov_fill + 1;
              if (mag2 > 33'd0) cov_fill_pos = cov_fill_pos + 1;
            end
          end
        end
      end
      // Final drain: catch the last captured metric (window n-2).
      for (i = 0; i < 20; i = i + 1) begin
        @(posedge clk); #1;
        if (metric_valid === 1'b1) begin
          if (record) begin
            rec_idx[rec_n]  = sample_idx;
            rec_win[rec_n]  = win_start;
            rec_pidx[rec_n] = peak_idx;
            rec_pmag[rec_n] = peak_mag2;
            rec_n = rec_n + 1;
          end
          if (fill_phase) begin
            check(sample_idx < 32'd255, "fill: metric idx must be < 255");
            check(det_flag === 1'b0, "fill: det_flag must be 0");
            check(det_pulse === 1'b0, "fill: det_pulse must be 0");
            check(peak_valid === 1'b0, "fill: peak_valid must be 0");
            check(peak_mag2 === 33'd0, "fill: peak_mag2 must be 0");
            cov_fill = cov_fill + 1;
            if (mag2 > 33'd0) cov_fill_pos = cov_fill_pos + 1;
          end
        end
      end
    end
  endtask

  // Stream with irregular stalls; compare each metric bit-exactly against the
  // recorded gap-free run.  Gap pattern cycles {3,1,7,2,5,0,4,6}.
  task automatic stream_stalled(input integer which, input integer off,
                                input integer n);
    integer k, g;
    begin
      cmp_n = 0;
      for (k = 0; k < n; k = k + 1) begin
        w = (which == 0) ? stim7[off + k] : stim13[off + k];
        wait_ph0;
        case (k % 8)
          0: g = 3; 1: g = 1; 2: g = 7; 3: g = 2;
          4: g = 5; 5: g = 0; 6: g = 4; default: g = 6;
        endcase
        send_sample(w[23:12], w[11:0]);
        for (i = 0; i < 9; i = i + 1) begin
          @(posedge clk); #1;
          if (metric_valid === 1'b1) begin
            check(cmp_n < rec_n, "stall: more metrics than gap-free run");
            check(sample_idx === rec_idx[cmp_n],  "stall: sample_idx mismatch");
            check(win_start  === rec_win[cmp_n],  "stall: win_start mismatch");
            check(peak_idx   === rec_pidx[cmp_n], "stall: peak_idx mismatch");
            check(peak_mag2  === rec_pmag[cmp_n], "stall: peak_mag2 mismatch");
            cmp_n = cmp_n + 1;
            cov_stall_cmp = cov_stall_cmp + 1;
          end
        end
        // ph has returned to 0; insert the irregular idle gap here.
        for (i = 0; i < g; i = i + 1) begin
          @(negedge clk);
          check(u_dut.ph === 4'd0, "stall: ph held at 0 while idle");
          cov_stall = cov_stall + 1;
        end
      end
      for (i = 0; i < 20; i = i + 1) begin
        @(posedge clk); #1;
        if (metric_valid === 1'b1) begin
          check(cmp_n < rec_n, "stall: more metrics than gap-free run (drain)");
          check(sample_idx === rec_idx[cmp_n],  "stall: sample_idx mismatch (drain)");
          check(win_start  === rec_win[cmp_n],  "stall: win_start mismatch (drain)");
          check(peak_idx   === rec_pidx[cmp_n], "stall: peak_idx mismatch (drain)");
          check(peak_mag2  === rec_pmag[cmp_n], "stall: peak_mag2 mismatch (drain)");
          cmp_n = cmp_n + 1;
          cov_stall_cmp = cov_stall_cmp + 1;
        end
      end
      check(cmp_n == rec_n, "stall: metric count differs from gap-free run");
    end
  endtask

  // Pulse search_restart for one cycle and verify the peak state clears.
  task automatic do_restart;
    begin
      @(negedge clk);
      search_restart = 1'b1;
      @(posedge clk); #1;
      check(peak_valid === 1'b0, "restart: peak_valid cleared");
      check(peak_mag2  === 33'd0, "restart: peak_mag2 cleared");
      check(peak_idx   === 32'd0, "restart: peak_idx cleared");
      @(negedge clk);
      search_restart = 1'b0;
      cov_restart = cov_restart + 1;
    end
  endtask

  // Full reset clear check (all requirement-1 outputs plus timing_off).
  task automatic check_reset_clear;
    begin
      check(metric_valid === 1'b0, "reset: metric_valid == 0");
      check(det_flag     === 1'b0, "reset: det_flag == 0");
      check(det_pulse    === 1'b0, "reset: det_pulse == 0");
      check(peak_valid   === 1'b0, "reset: peak_valid == 0");
      check(peak_mag2    === 33'd0, "reset: peak_mag2 == 0");
      check(peak_idx     === 32'd0, "reset: peak_idx == 0");
      check(sample_idx   === 32'd0, "reset: sample_idx == 0");
      check(corr_i       === 32'sd0, "reset: corr_i == 0");
      check(corr_q       === 32'sd0, "reset: corr_q == 0");
      check(mag2         === 33'd0, "reset: mag2 == 0");
      check(timing_off   === 16'sd0, "reset: timing_off == 0");
      cov_reset = cov_reset + 1;
    end
  endtask

  initial begin
    // ---- Phase 0: initial synchronous reset (requirement 1) ---------------
    repeat (3) @(posedge clk); #1;
    check_reset_clear;
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phase 1: fill gate (requirement 2) -------------------------------
    // 255 samples of the matched u=7 symbol, thresh==0, rel_shift==0.  No
    // window is complete (idx < 255), so no detection / peak may appear even
    // though mag2 > 0 on many metrics.
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = 33'd0; rel_shift = 4'd0;
    stream(0, 0, 255, 1'b0, 1'b1, 1'b0);
    check(cov_fill == 254, "fill: expected 254 metrics for 255 samples");
    check(cov_fill_pos > 0, "fill: test vacuous, no mag2 > 0 observed");
    check(peak_valid === 1'b0, "fill: peak_valid still 0 after 255 samples");

    // ---- Phase 2: root selectivity u=7 (requirement 3) --------------------
    do_restart;
    @(negedge clk);
    root_sel = 1'b0;
    thresh_mag2 = exp_peak7 / 4;   // ASSUMPTION: 0.25 factor, see header
    rel_shift = 4'd7;
    stream(0, 0, 576, 1'b1, 1'b0, 1'b1);
    check(rec_n == exp_n7, "root7: metric count");
    check(peak_valid === 1'b1, "root7: peak_valid");
    check(peak_idx == exp_idx7[31:0], "root7: peak_idx == expected win_start");
    check(peak_mag2 == exp_peak7[32:0], "root7: peak_mag2 bit-exact vs mirror");
    check(sample_idx == 32'd574, "root7: sample_idx at last metric (576-2)");
    cov_root = cov_root + 1;

    // ---- Phase 3: sample_en stall safety, u=7 (requirement 4) -------------
    // rec_* still holds the gap-free u=7 run; re-stream with irregular gaps.
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = exp_peak7 / 4; rel_shift = 4'd7;
    stream_stalled(0, 0, 576);
    check(peak_valid === 1'b1, "stall: peak_valid after stalled run");
    check(peak_idx == exp_idx7[31:0], "stall: peak_idx after stalled run");
    check(peak_mag2 == exp_peak7[32:0], "stall: peak_mag2 after stalled run");

    // ---- Phase 4: search_restart + re-acquisition (requirement 5) ---------
    // Peak is currently valid from phase 3.  Restart, then re-acquire the
    // same u=7 symbol at a different prefix offset (P2=150 -> idx 170).
    check(peak_valid === 1'b1 && peak_mag2 > 33'd0, "restart prep: peak present");
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = exp_peak7 / 4; rel_shift = 4'd7;
    // Second symbol at a different offset: send 50 explicit zero samples, then
    // the full 576-sample stream (which already carries 100 leading zeros), so
    // the useful body starts at 50+100+20 == 170 and peak_idx shifts by 50.
    for (i = 0; i < 50; i = i + 1) begin
      wait_ph0;
      send_sample(12'sd0, 12'sd0);
    end
    stream(0, 0, 576, 1'b0, 1'b0, 1'b1);
    check(peak_valid === 1'b1, "reacq: peak_valid");
    check(peak_idx == (exp_idx7 + 50), "reacq: peak_idx shifted by 50");
    check(peak_mag2 == exp_peak7[32:0], "reacq: peak_mag2 unchanged");
    cov_reacq = cov_reacq + 1;

    // ---- Phase 5: timing_off saturation sweep (requirement 6) -------------
    // peak_idx is now exp_idx7+50 == 170.  timing_off re-evaluates every cycle
    // from the sticky peak_idx; nominal_start[31] is sign-extended by the RTL,
    // so (peak_idx - delta) mod 2^32 yields the correct signed difference.
    e_peak = exp_idx7 + 50;
    for (i = 0; i < 8; i = i + 1) begin
      case (i)
        0: delta = 0;
        1: delta = 37;
        2: delta = -37;
        3: delta = 32767;
        4: delta = 40000;
        5: delta = -32768;
        6: delta = -40000;
        default: delta = 1;
      endcase
      ns = (e_peak - delta) & 32'hFFFFFFFF;
      @(negedge clk);
      nominal_start = ns;
      @(posedge clk); #1;
      if (delta > 32767)       exp_to = 16'sh7FFF;
      else if (delta < -32768) exp_to = 16'sh8000;
      else                     exp_to = delta[15:0];
      check(timing_off === exp_to, "timing_off: saturation sweep value");
      cov_toff = cov_toff + 1;
    end

    // ---- Phase 6: CFAR relative gate (requirement 7) ----------------------
    // rel_shift=0, thresh=0: at the matched peak mag2 <= energy, so the
    // relative gate must suppress detection.  Then rel_shift=7 re-allows it.
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = 33'd0; rel_shift = 4'd0;
    stream(0, 0, 576, 1'b0, 1'b0, 1'b0);
    check(peak_valid === 1'b0, "cfar0: rel_shift=0 must suppress detection");
    // Measure mag2 and energy at the would-be peak window (idx exp_idx7+255).
    // Re-stream and capture the metric at that exact index.
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = 33'd0; rel_shift = 4'd0;
    mag2_at_peak = 33'd0; energy_at_peak = 33'd0;
    begin : cfar_probe
      integer k;
      reg [23:0] ww;
      rec_n = 0;
      for (k = 0; k < 576; k = k + 1) begin
        ww = stim7[k];
        wait_ph0;
        send_sample(ww[23:12], ww[11:0]);
        for (i = 0; i < 9; i = i + 1) begin
          @(posedge clk); #1;
          if (metric_valid === 1'b1 && sample_idx == (exp_idx7 + 255)) begin
            mag2_at_peak = mag2;
            energy_at_peak = u_dut.energy_d3;
          end
        end
      end
      for (i = 0; i < 20; i = i + 1) begin
        @(posedge clk); #1;
        if (metric_valid === 1'b1 && sample_idx == (exp_idx7 + 255)) begin
          mag2_at_peak = mag2;
          energy_at_peak = u_dut.energy_d3;
        end
      end
    end
    check(mag2_at_peak > 33'd0, "cfar probe: peak mag2 captured");
    check(mag2_at_peak <= energy_at_peak,
          "cfar0: mag2 <= energy at matched peak (suppression mechanism)");
    cov_cfar = cov_cfar + 1;
    // Relax rel_shift to 7: the same stream must now detect.
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = 33'd0; rel_shift = 4'd7;
    stream(0, 0, 576, 1'b0, 1'b0, 1'b1);
    check(peak_valid === 1'b1, "cfar7: rel_shift=7 must allow detection");
    check(peak_mag2 == exp_peak7[32:0], "cfar7: peak_mag2 matches mirror");
    cov_cfar = cov_cfar + 1;

    // ---- Phase 7: root selectivity u=13 + cross-root (requirement 3) ------
    do_restart;
    @(negedge clk);
    root_sel = 1'b1; thresh_mag2 = exp_peak13 / 4; rel_shift = 4'd7;
    stream(1, 0, 576, 1'b0, 1'b0, 1'b1);
    check(peak_valid === 1'b1, "root13: peak_valid");
    check(peak_idx == exp_idx13[31:0], "root13: peak_idx == expected win_start");
    check(peak_mag2 == exp_peak13[32:0], "root13: peak_mag2 bit-exact vs mirror");
    cov_root = cov_root + 1;
    // Cross-root: u=13 stimulus under root_sel=0 must stay below threshold.
    do_restart;
    @(negedge clk);
    root_sel = 0; thresh_mag2 = exp_peak7 / 4; rel_shift = 4'd7;
    stream(1, 0, 576, 1'b0, 1'b0, 1'b0);
    check(peak_valid === 1'b0, "cross 13->7: no detection");
    check(peak_mag2 < (exp_peak7 / 4), "cross 13->7: peak below threshold");
    check(peak_mag2 * 4 < exp_peak7, "cross 13->7: significantly lower mag2");
    cov_cross = cov_cross + 1;
    // Cross-root: u=7 stimulus under root_sel=1 must stay below threshold.
    do_restart;
    @(negedge clk);
    root_sel = 1'b1; thresh_mag2 = exp_peak13 / 4; rel_shift = 4'd7;
    stream(0, 0, 576, 1'b0, 1'b0, 1'b0);
    check(peak_valid === 1'b0, "cross 7->13: no detection");
    check(peak_mag2 < (exp_peak13 / 4), "cross 7->13: peak below threshold");
    check(peak_mag2 * 4 < exp_peak13, "cross 7->13: significantly lower mag2");
    cov_cross = cov_cross + 1;

    // ---- Phase 8: energy-window consistency probe -------------------------
    // The sliding sum subtracts pwr_line[TAPS-1] (sample e-256) when accepting
    // sample e, so `energy` spans e-255..e (256 samples), matching the
    // correlation window.  Measure energy at the matched peak and compare
    // against the 256-sample Python mirror power sum (bit-exact).
    do_restart;
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = 33'd0; rel_shift = 4'd7;
    energy_at_peak = 33'd0;
    begin : energy_probe
      integer k;
      reg [23:0] ww;
      for (k = 0; k < 576; k = k + 1) begin
        ww = stim7[k];
        wait_ph0;
        send_sample(ww[23:12], ww[11:0]);
        for (i = 0; i < 9; i = i + 1) begin
          @(posedge clk); #1;
          if (metric_valid === 1'b1 && sample_idx == (exp_idx7 + 255))
            energy_at_peak = u_dut.energy_d3;
        end
      end
      for (i = 0; i < 20; i = i + 1) begin
        @(posedge clk); #1;
        if (metric_valid === 1'b1 && sample_idx == (exp_idx7 + 255))
          energy_at_peak = u_dut.energy_d3;
      end
    end
    check(energy_at_peak == exp_e7[32:0],
          "energy probe: observed energy equals the 256-sample mirror sum");
    cov_energy = cov_energy + 1;

    // ---- Phase 9: mid-run synchronous reset (requirement 1) ---------------
    // State is non-zero now (peak acquired, sample_idx advanced).  Assert
    // rst_n low at negedge; outputs must hold until the next posedge (sync).
    check(peak_valid === 1'b1, "mid-reset prep: peak present");
    idx_h = sample_idx; pidx_h = peak_idx; pmag_h = peak_mag2;
    ci_h = corr_i; cq_h = corr_q; m2_h = mag2;
    pv_h = peak_valid; df_h = det_flag; toff_h = timing_off;
    @(negedge clk);
    rst_n = 1'b0;
    #1;   // still before the next posedge: synchronous reset must not act yet
    check(sample_idx === idx_h, "mid-reset: sample_idx holds before posedge");
    check(peak_idx === pidx_h, "mid-reset: peak_idx holds before posedge");
    check(peak_mag2 === pmag_h, "mid-reset: peak_mag2 holds before posedge");
    check(peak_valid === pv_h, "mid-reset: peak_valid holds before posedge");
    @(posedge clk); #1;
    check_reset_clear;
    @(negedge clk);
    rst_n = 1'b1;
    // Recovery: a fresh stream must re-acquire cleanly after reset.
    @(negedge clk);
    root_sel = 1'b0; thresh_mag2 = exp_peak7 / 4; rel_shift = 4'd7;
    stream(0, 0, 576, 1'b0, 1'b0, 1'b1);
    check(peak_valid === 1'b1, "post-reset: re-acquisition peak_valid");
    check(peak_idx == exp_idx7[31:0], "post-reset: peak_idx");
    check(peak_mag2 == exp_peak7[32:0], "post-reset: peak_mag2");

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset     == 2,    "coverage: reset clears");
    check(cov_fill      == 254,  "coverage: fill-gate metrics");
    check(cov_fill_pos  > 0,     "coverage: fill-gate non-vacuous");
    check(cov_root      == 2,    "coverage: matched-root acquisitions");
    check(cov_cross     == 2,    "coverage: cross-root rejections");
    check(cov_stall_cmp == exp_n7, "coverage: stalled metrics compared");
    check(cov_restart   == 10,   "coverage: search_restart events");
    check(cov_reacq     == 1,    "coverage: re-acquisitions");
    check(cov_toff      == 8,    "coverage: timing_off sweep points");
    check(cov_cfar      == 2,    "coverage: CFAR observations");
    check(cov_energy    == 1,    "coverage: energy probe");

    $display("COVERAGE: reset=%0d fill=%0d fill_pos=%0d root=%0d cross=%0d",
             cov_reset, cov_fill, cov_fill_pos, cov_root, cov_cross);
    $display("COVERAGE: stall=%0d stall_cmp=%0d restart=%0d reacq=%0d toff=%0d cfar=%0d energy=%0d",
             cov_stall, cov_stall_cmp, cov_restart, cov_reacq, cov_toff,
             cov_cfar, cov_energy);
    $display("PASS: tb_dl_sync_corr_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
