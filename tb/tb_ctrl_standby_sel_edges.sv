// tb/tb_ctrl_standby_sel_edges.sv
// =============================================================================
// Task 49 (M2 control plane, D 3.3 / D 5, M2-CTRL-1): ctrl_standby_sel
// separation-boundary and parameter sweep.  Standalone, self-checking,
// deterministic, Icarus (-g2012) compatible.
//
// Two instances of a parameterized stimulus/checker wrapper exercise
// rtl/ctrl_standby_sel.sv at the default configuration (MAX_CANDS=8, IDX_W=3,
// FREQ_W=24, MIN_SEP_KHZ=16000) and a non-default one (MAX_CANDS=4, IDX_W=2,
// FREQ_W=16, MIN_SEP_KHZ=1000).
//
// Checks: exact |cand - primary| boundary at MIN_SEP-1 / MIN_SEP / MIN_SEP+1
// on both sides of primary, lowest-index priority (incl. invalid lower
// slots), valid masking and empty selection (sel_valid/sel_idx/sel_freq all
// 0), full unsigned frequency range corners (0, 2^FREQ_W-1, 2^(FREQ_W-1)-1,
// 2^(FREQ_W-1)) against extreme candidates, and a deterministic pseudo-random
// sweep (220 vectors per instance) against an inline golden model.
//
// The golden model uses exclusion-zone comparisons in 32-bit integer
// arithmetic (cand >= p + MIN_SEP or cand <= p - MIN_SEP), deliberately a
// different expression than the RTL's FREQ_W-bit absolute-difference gate so
// a signed/wrap overflow bug in the RTL cannot pass both.
//
// Race-free: the DUT is purely combinational; a single initial block per
// instance drives all stimulus and samples after a #1 settle step.
//
// # ASSUMPTION: MIN_SEP_KHZ=1000 for the non-default instance (brief-suggested
//   TB choice, not a repo parameter); 16000 mirrors the rtl default.
// # ASSUMPTION: 1 ns settle step, 100 us watchdog (schedule is ~0.3 us),
//   220 sweep vectors per instance, LCG constants 1664525/1013904223 and
//   per-instance seeds are TB-local choices, not params/*.yaml values.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps

module standby_sel_stim #(
    parameter integer MAX_CANDS = 8,
    parameter integer IDX_W     = 3,
    parameter integer FREQ_W    = 24,
    parameter integer MIN_SEP   = 16000,
    parameter [31:0]  SEED      = 32'h0049_5EED,
    parameter integer SWEEP_N   = 220
) (
    output reg done = 1'b0
);
  localparam integer FMAX = (1 << FREQ_W) - 1;
  localparam integer MID  = 1 << (FREQ_W - 1);

  reg  [FREQ_W-1:0]           primary;
  reg  [MAX_CANDS*FREQ_W-1:0] cflat;
  reg  [MAX_CANDS-1:0]        cvalid;
  wire [IDX_W-1:0]            sel_idx;
  wire [FREQ_W-1:0]           sel_freq_khz;
  wire                        sel_valid;

  ctrl_standby_sel #(
      .MAX_CANDS   (MAX_CANDS),
      .IDX_W       (IDX_W),
      .FREQ_W      (FREQ_W),
      .MIN_SEP_KHZ (MIN_SEP)
  ) u_dut (
      .primary_freq_khz (primary),
      .cand_freq_khz    (cflat),
      .cand_valid       (cvalid),
      .sel_idx          (sel_idx),
      .sel_freq_khz     (sel_freq_khz),
      .sel_valid        (sel_valid)
  );

  // Candidate frequencies held as full-range integers; packed on drive.
  integer cf [0:MAX_CANDS-1];

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_boundary = 0;
  integer cov_priority = 0;
  integer cov_mask     = 0;
  integer cov_empty    = 0;
  integer cov_range    = 0;
  integer cov_sweep    = 0;
  integer cov_hit      = 0;
  integer cov_miss     = 0;

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t [%m]: %s", $time, msg);
    end
  endtask

  function automatic integer clampf(input integer v);
    begin
      if (v < 0)         clampf = 0;
      else if (v > FMAX) clampf = FMAX;
      else               clampf = v;
    end
  endfunction

  // Deterministic 32-bit LCG (Numerical Recipes constants).
  reg [31:0] rng = SEED;
  function automatic [31:0] nextr;
    begin
      rng   = rng * 32'd1664525 + 32'd1013904223;
      nextr = rng;
    end
  endfunction

  // Inline golden reference: lowest valid index outside the exclusion zone.
  // Zone form in 32-bit arithmetic, independent of the RTL's diff gate.
  task automatic golden(input integer p, input integer vmsk,
                        output integer e_valid, output integer e_idx,
                        output integer e_freq);
    integer k;
    begin
      e_valid = 0;
      e_idx   = 0;
      e_freq  = 0;
      for (k = 0; k < MAX_CANDS; k = k + 1) begin
        if (e_valid == 0 && ((vmsk >> k) & 1) == 1
            && (cf[k] >= p + MIN_SEP || cf[k] <= p - MIN_SEP)) begin
          e_valid = 1;
          e_idx   = k;
          e_freq  = cf[k];
        end
      end
    end
  endtask

  // Drive cf[]/vmsk at p, settle, then compare all three outputs to golden.
  integer e_valid, e_idx, e_freq;
  task automatic apply(input integer p, input integer vmsk);
    integer k;
    begin
      primary = p;
      cvalid  = vmsk;
      for (k = 0; k < MAX_CANDS; k = k + 1)
        cflat[FREQ_W*k +: FREQ_W] = cf[k];
      #1;
      golden(p, vmsk, e_valid, e_idx, e_freq);
      check(sel_valid === e_valid[0], "apply: sel_valid vs golden");
      check(sel_idx === e_idx[IDX_W-1:0], "apply: sel_idx vs golden");
      check(sel_freq_khz === e_freq[FREQ_W-1:0],
            "apply: sel_freq_khz vs golden");
      if (e_valid == 0) begin
        check(sel_valid === 1'b0 && sel_idx === {IDX_W{1'b0}}
              && sel_freq_khz === {FREQ_W{1'b0}},
              "apply: empty selection outputs all zero");
        cov_miss = cov_miss + 1;
      end else begin
        cov_hit = cov_hit + 1;
      end
    end
  endtask

  integer p0, pmid, k, n, d, off, vmsk;
  reg [31:0] rtmp;
  integer ext [0:3];
  integer pri [0:3];

  initial begin
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = 0;
    primary = {FREQ_W{1'b0}};
    cflat   = {(MAX_CANDS*FREQ_W){1'b0}};
    cvalid  = {MAX_CANDS{1'b0}};
    #1;

    // ---- Phase 1: exact separation boundary, both sides (requirement 1) --
    // Boundary candidate sits at the highest index to also exercise the
    // widest sel_idx encoding; all other slots are invalid filler.
    p0 = 4 * MIN_SEP;
    for (d = MIN_SEP - 1; d <= MIN_SEP + 1; d = d + 1) begin
      for (n = 0; n < 2; n = n + 1) begin
        for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = p0;
        cf[MAX_CANDS-1] = (n == 0) ? p0 - d : p0 + d;
        apply(p0, 1 << (MAX_CANDS - 1));
        if (d < MIN_SEP)
          check(sel_valid === 1'b0, "boundary: MIN_SEP-1 must be rejected");
        else
          check(sel_valid === 1'b1 && sel_idx == MAX_CANDS - 1,
                "boundary: >= MIN_SEP must be accepted at top index");
        cov_boundary = cov_boundary + 1;
      end
    end

    // ---- Phase 2: lowest-index priority (requirement 2) ------------------
    pmid = MID;
    // P1: all valid; index 0 at exact MIN_SEP above, all higher indices at
    // 0 with much larger separation -> index 0 must still win.
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = 0;
    cf[0] = pmid + MIN_SEP;
    apply(pmid, (1 << MAX_CANDS) - 1);
    check(sel_valid === 1'b1 && sel_idx === {IDX_W{1'b0}}
          && sel_freq_khz == cf[0], "priority: lowest index beats larger sep");
    cov_priority = cov_priority + 1;
    // P2: index 0 invalid, index 1 barely qualifies, top index has huge sep.
    cf[1] = pmid + MIN_SEP + 1;
    apply(pmid, ((1 << MAX_CANDS) - 1) - 1);
    check(sel_valid === 1'b1 && sel_idx == 1,
          "priority: invalid index 0 skipped, index 1 wins");
    cov_priority = cov_priority + 1;
    // P3: lower half invalid, first valid slot at MAX_CANDS/2 below primary.
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = 0;
    cf[MAX_CANDS/2] = pmid - MIN_SEP - 1;
    apply(pmid, ((1 << MAX_CANDS) - 1) - ((1 << (MAX_CANDS/2)) - 1));
    check(sel_valid === 1'b1 && sel_idx == MAX_CANDS/2,
          "priority: first valid slot in upper half wins");
    cov_priority = cov_priority + 1;

    // ---- Phase 3: valid masking and empty selection (requirement 3) ------
    // M1: all invalid with extreme frequencies -> nothing selected.
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = (k % 2 == 0) ? 0 : FMAX;
    apply(pmid, 0);
    cov_empty = cov_empty + 1;
    // M2: all valid but every candidate equals primary (sep 0).
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = pmid;
    apply(pmid, (1 << MAX_CANDS) - 1);
    cov_empty = cov_empty + 1;
    // M3: all valid, all exactly MIN_SEP-1 above primary (inside zone).
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = pmid + MIN_SEP - 1;
    apply(pmid, (1 << MAX_CANDS) - 1);
    cov_empty = cov_empty + 1;
    // M4: invalid candidates with huge separation must be ignored; the only
    // valid candidate sits inside the exclusion zone -> empty.
    for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = 0;
    cf[0] = 0;
    cf[MAX_CANDS-1] = FMAX;
    cf[1] = pmid + MIN_SEP - 1;
    apply(pmid, 1 << 1);
    cov_empty = cov_empty + 1;
    cov_mask  = cov_mask + 1;
    // M5: same stimulus but the valid candidate moves to exact MIN_SEP ->
    // selected, proving the invalid extremes never compete.
    cf[1] = pmid + MIN_SEP;
    apply(pmid, 1 << 1);
    check(sel_valid === 1'b1 && sel_idx == 1 && sel_freq_khz == cf[1],
          "mask: valid boundary candidate wins over invalid extremes");
    cov_mask = cov_mask + 1;

    // ---- Phase 4: full unsigned range corners (requirement 4) ------------
    pri[0] = 0;
    pri[1] = FMAX;
    pri[2] = MID - 1;
    pri[3] = MID;
    ext[0] = 0;
    ext[1] = FMAX;
    ext[2] = MIN_SEP;
    ext[3] = FMAX - MIN_SEP;
    // Single valid candidate at each extreme, junk in the invalid slots.
    for (n = 0; n < 4; n = n + 1) begin
      for (d = 0; d < 4; d = d + 1) begin
        for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = FMAX - ext[d];
        cf[0] = ext[d];
        apply(pri[n], 1);
        cov_range = cov_range + 1;
      end
    end
    // All slots valid, cycling the four extremes across every bus slice.
    for (n = 0; n < 4; n = n + 1) begin
      for (k = 0; k < MAX_CANDS; k = k + 1) cf[k] = ext[k % 4];
      apply(pri[n], (1 << MAX_CANDS) - 1);
      cov_range = cov_range + 1;
    end

    // ---- Phase 5: deterministic pseudo-random sweep (requirement 5) ------
    // Even vectors: uniform full-range primary and candidates.
    // Odd vectors: tight cluster around mid-band with +-MIN_SEP spread so
    // the exclusion boundary is exercised repeatedly.  Mixed valid masks,
    // with forced all-invalid / all-valid masks every 16 vectors.
    for (n = 0; n < SWEEP_N; n = n + 1) begin
      if (n % 2 == 0) begin
        p0 = nextr() >> (32 - FREQ_W);
        for (k = 0; k < MAX_CANDS; k = k + 1)
          cf[k] = nextr() >> (32 - FREQ_W);
      end else begin
        rtmp = nextr();
        off  = $signed(rtmp[15:0]) - 32'sd32768;
        p0   = clampf(MID + off);
        for (k = 0; k < MAX_CANDS; k = k + 1) begin
          d     = nextr() % (2 * MIN_SEP + 1);
          cf[k] = clampf(p0 + d - MIN_SEP);
        end
      end
      vmsk = nextr();
      if (n % 16 == 7)  vmsk = 0;
      if (n % 16 == 11) vmsk = (1 << MAX_CANDS) - 1;
      apply(p0, vmsk);
      cov_sweep = cov_sweep + 1;
    end

    // ---- Coverage closure (exact deterministic counts) -------------------
    check(cov_boundary == 6,     "coverage: boundary checks");
    check(cov_priority == 3,     "coverage: priority checks");
    check(cov_mask == 2,         "coverage: masking checks");
    check(cov_empty == 4,        "coverage: empty selections");
    check(cov_range == 20,       "coverage: range corner checks");
    check(cov_sweep == SWEEP_N,  "coverage: sweep vector count");
    check(cov_hit > 0 && cov_miss > 0,
          "coverage: sweep produced both hits and misses");

    $display("COVERAGE: %m boundary=%0d priority=%0d mask=%0d empty=%0d range=%0d sweep=%0d sweep_hit=%0d sweep_miss=%0d",
             cov_boundary, cov_priority, cov_mask, cov_empty, cov_range,
             cov_sweep, cov_hit, cov_miss);
    done = 1'b1;
  end
endmodule

module tb_ctrl_standby_sel_edges;
  wire done_def;
  wire done_small;

  // Default configuration: MAX_CANDS=8, IDX_W=3, FREQ_W=24, MIN_SEP=16000.
  standby_sel_stim #(
      .MAX_CANDS (8),
      .IDX_W     (3),
      .FREQ_W    (24),
      .MIN_SEP   (16000),
      .SEED      (32'h0049_5EED)
  ) u_stim_def (
      .done (done_def)
  );

  // Non-default configuration (brief-suggested): 4 / 2 / 16 / 1000.
  standby_sel_stim #(
      .MAX_CANDS (4),
      .IDX_W     (2),
      .FREQ_W    (16),
      .MIN_SEP   (1000),
      .SEED      (32'h0049_0031)
  ) u_stim_small (
      .done (done_small)
  );

  initial begin
    wait (done_def === 1'b1 && done_small === 1'b1);
    #1;
    $display("PASS: tb_ctrl_standby_sel_edges all checks complete");
    $finish;
  end

  // Watchdog: generous margin over the ~0.3 us deterministic schedule.
  initial begin
    #100000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end
endmodule
`default_nettype wire
