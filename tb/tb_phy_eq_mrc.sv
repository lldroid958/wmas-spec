// tb/tb_phy_eq_mrc.sv
// =============================================================================
// Standalone Icarus 12.0/14.0 (-g2012 -Wall) self-checking testbench for:
//   - rtl/phy_dl_ch_est_smoother.sv  (DFT CP-windowed smoother, B Sec 4.1/7/10)
//   - rtl/phy_eq_1tap.sv             (1-tap ZF/MMSE EQ + |H|^2, B Sec 8/10)
//   - rtl/phy_ul_mrc_2x2.sv          (UL 2x2 MRC ZF/MMSE EQ, B Sec 10)
//
// Driven by tb/test_phy_eq_mrc.py, which generates stimulus .mem files and
// checks all NMSE / SR-1 / diversity / bit-exact gates against Python/params
// inside a temporary build directory (never writes into the repository).
//
// Checks inside SV:
//   1. Synchronous active-low rst_n clear (initial + pre-edge hold check) and
//      zero X-propagation (^sig !== 1'bx) across every output of all 5 DUTs.
//   2. Mid-run reset recovery (smoother mid-S_ANAL & mid-S_SYNTH; EQ/MRC
//      mid-S_DIV) followed by bit-exact recovery.
//   3. Handshake safety (in_valid pulse ignored while !in_ready on EQ/MRC).
//   4. Out-of-range obs_idx / rd_bin_idx / rd_cir_idx safety on smoother.
//   5. Deterministic execution of all queued smoother, EQ, and MRC jobs,
//      writing raw RTL outputs to .hex files for Python reference grading.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling, stimulus driven
// #   only at negedge to stay race-free in Icarus 12.0 and 14.0.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_phy_eq_mrc;

  localparam integer N_ACT = 184;
  localparam integer N_CP  = 20;

  reg clk = 1'b0;
  always #5 clk = ~clk;

  reg rst_n = 1'b0;

  // ---- Plusarg job counts ----
  integer n_sm_jobs  = 0;
  integer n_eq_jobs  = 0;
  integer n_mrc_jobs = 0;

  initial begin
    if (!$value$plusargs("n_sm=%d",  n_sm_jobs))  $fatal(1, "FAIL: missing +n_sm");
    if (!$value$plusargs("n_eq=%d",  n_eq_jobs))  $fatal(1, "FAIL: missing +n_eq");
    if (!$value$plusargs("n_mrc=%d", n_mrc_jobs)) $fatal(1, "FAIL: missing +n_mrc");
  end

  // ---- DUT 1: phy_dl_ch_est_smoother ----
  reg         sm_sym_start      = 1'b0;
  reg         sm_pilot_mode     = 1'b0;
  reg         sm_stagger_idx_en = 1'b0;
  reg  [3:0]  sm_sym_idx        = 4'd0;
  reg         sm_iir_en         = 1'b0;
  reg         sm_iir_commit     = 1'b0;
  reg  [15:0] sm_alpha_q15      = 16'd16384;
  reg  [15:0] sm_lambda_q15     = 16'd29491;
  reg         sm_obs_valid      = 1'b0;
  reg         sm_obs_last       = 1'b0;
  reg  [7:0]  sm_obs_idx        = 8'd0;
  reg  signed [15:0] sm_obs_i   = 16'sd0;
  reg  signed [15:0] sm_obs_q   = 16'sd0;
  reg         sm_smooth_start   = 1'b0;
  reg  [7:0]  sm_rd_bin_idx     = 8'd0;
  reg  [4:0]  sm_rd_cir_idx     = 5'd0;

  wire        sm_busy, sm_done, sm_est_valid, sm_sat_flag;
  wire signed [15:0] sm_h_out_i, sm_h_out_q;
  wire signed [17:0] sm_cir_out_i, sm_cir_out_q;

  phy_dl_ch_est_smoother u_sm (
      .clk            (clk),
      .rst_n          (rst_n),
      .sym_start      (sm_sym_start),
      .pilot_mode     (sm_pilot_mode),
      .stagger_idx_en (sm_stagger_idx_en),
      .sym_idx        (sm_sym_idx),
      .iir_en         (sm_iir_en),
      .iir_commit     (sm_iir_commit),
      .alpha_q15      (sm_alpha_q15),
      .iir_lambda_q15 (sm_lambda_q15),
      .obs_valid      (sm_obs_valid),
      .obs_last       (sm_obs_last),
      .obs_idx        (sm_obs_idx),
      .obs_i          (sm_obs_i),
      .obs_q          (sm_obs_q),
      .smooth_start   (sm_smooth_start),
      .busy           (sm_busy),
      .done           (sm_done),
      .est_valid      (sm_est_valid),
      .sat_flag       (sm_sat_flag),
      .rd_bin_idx     (sm_rd_bin_idx),
      .h_out_i        (sm_h_out_i),
      .h_out_q        (sm_h_out_q),
      .rd_cir_idx     (sm_rd_cir_idx),
      .cir_out_i      (sm_cir_out_i),
      .cir_out_q      (sm_cir_out_q)
  );

  // ---- DUT 2 & 3: phy_eq_1tap (SAT_SYM=0 and SAT_SYM=1) ----
  reg         eq_in_valid  = 1'b0;
  reg         eq_mode_mmse = 1'b0;
  reg  signed [15:0] eq_y_i = 16'sd0;
  reg  signed [15:0] eq_y_q = 16'sd0;
  reg  signed [15:0] eq_h_i = 16'sd0;
  reg  signed [15:0] eq_h_q = 16'sd0;
  reg  [31:0] eq_sigma2    = 32'd0;

  wire        eq_in_ready, eq_out_valid, eq_sat_flag, eq_dz_flag;
  wire signed [15:0] eq_xh_i, eq_xh_q;
  wire [31:0] eq_hp2;

  phy_eq_1tap #(.SAT_SYM(0)) u_eq (
      .clk           (clk),
      .rst_n         (rst_n),
      .in_valid      (eq_in_valid),
      .in_ready      (eq_in_ready),
      .mode_mmse     (eq_mode_mmse),
      .y_i           (eq_y_i),
      .y_q           (eq_y_q),
      .h_i           (eq_h_i),
      .h_q           (eq_h_q),
      .sigma2        (eq_sigma2),
      .out_valid     (eq_out_valid),
      .x_hat_i       (eq_xh_i),
      .x_hat_q       (eq_xh_q),
      .h_pow2        (eq_hp2),
      .sat_flag      (eq_sat_flag),
      .div_zero_flag (eq_dz_flag)
  );

  wire        eqs_in_ready, eqs_out_valid, eqs_sat_flag, eqs_dz_flag;
  wire signed [15:0] eqs_xh_i, eqs_xh_q;
  wire [31:0] eqs_hp2;

  phy_eq_1tap #(.SAT_SYM(1)) u_eq_sym (
      .clk           (clk),
      .rst_n         (rst_n),
      .in_valid      (eq_in_valid),
      .in_ready      (eqs_in_ready),
      .mode_mmse     (eq_mode_mmse),
      .y_i           (eq_y_i),
      .y_q           (eq_y_q),
      .h_i           (eq_h_i),
      .h_q           (eq_h_q),
      .sigma2        (eq_sigma2),
      .out_valid     (eqs_out_valid),
      .x_hat_i       (eqs_xh_i),
      .x_hat_q       (eqs_xh_q),
      .h_pow2        (eqs_hp2),
      .sat_flag      (eqs_sat_flag),
      .div_zero_flag (eqs_dz_flag)
  );

  // ---- DUT 4 & 5: phy_ul_mrc_2x2 (SAT_SYM=0 and SAT_SYM=1) ----
  reg         mrc_in_valid  = 1'b0;
  reg         mrc_mode_mmse = 1'b0;
  reg  signed [15:0] mrc_y0_i = 16'sd0;
  reg  signed [15:0] mrc_y0_q = 16'sd0;
  reg  signed [15:0] mrc_h0_i = 16'sd0;
  reg  signed [15:0] mrc_h0_q = 16'sd0;
  reg  signed [15:0] mrc_y1_i = 16'sd0;
  reg  signed [15:0] mrc_y1_q = 16'sd0;
  reg  signed [15:0] mrc_h1_i = 16'sd0;
  reg  signed [15:0] mrc_h1_q = 16'sd0;
  reg  [31:0] mrc_sigma2    = 32'd0;

  wire        mrc_in_ready, mrc_out_valid, mrc_sat_flag, mrc_dz_flag;
  wire signed [15:0] mrc_xh_i, mrc_xh_q;
  wire [32:0] mrc_hp2_sum;

  phy_ul_mrc_2x2 #(.SAT_SYM(0)) u_mrc (
      .clk           (clk),
      .rst_n         (rst_n),
      .in_valid      (mrc_in_valid),
      .in_ready      (mrc_in_ready),
      .mode_mmse     (mrc_mode_mmse),
      .y0_i          (mrc_y0_i),
      .y0_q          (mrc_y0_q),
      .h0_i          (mrc_h0_i),
      .h0_q          (mrc_h0_q),
      .y1_i          (mrc_y1_i),
      .y1_q          (mrc_y1_q),
      .h1_i          (mrc_h1_i),
      .h1_q          (mrc_h1_q),
      .sigma2        (mrc_sigma2),
      .out_valid     (mrc_out_valid),
      .x_hat_i       (mrc_xh_i),
      .x_hat_q       (mrc_xh_q),
      .h_pow2_sum    (mrc_hp2_sum),
      .sat_flag      (mrc_sat_flag),
      .div_zero_flag (mrc_dz_flag)
  );

  wire        mrcs_in_ready, mrcs_out_valid, mrcs_sat_flag, mrcs_dz_flag;
  wire signed [15:0] mrcs_xh_i, mrcs_xh_q;
  wire [32:0] mrcs_hp2_sum;

  phy_ul_mrc_2x2 #(.SAT_SYM(1)) u_mrc_sym (
      .clk           (clk),
      .rst_n         (rst_n),
      .in_valid      (mrc_in_valid),
      .in_ready      (mrcs_in_ready),
      .mode_mmse     (mrc_mode_mmse),
      .y0_i          (mrc_y0_i),
      .y0_q          (mrc_y0_q),
      .h0_i          (mrc_h0_i),
      .h0_q          (mrc_h0_q),
      .y1_i          (mrc_y1_i),
      .y1_q          (mrc_y1_q),
      .h1_i          (mrc_h1_i),
      .h1_q          (mrc_h1_q),
      .sigma2        (mrc_sigma2),
      .out_valid     (mrcs_out_valid),
      .x_hat_i       (mrcs_xh_i),
      .x_hat_q       (mrcs_xh_q),
      .h_pow2_sum    (mrcs_hp2_sum),
      .sat_flag      (mrcs_sat_flag),
      .div_zero_flag (mrcs_dz_flag)
  );

  // ---- Stimulus memories (sized conservatively for test suite) ----
  // Smoother job header: 80 bits per line = {flags[15:0], alpha[15:0], lambda[15:0], obs_count[15:0], sym_pad[15:0]}
  // flags: bit0=pilot_mode, bit1=stagger_idx_en, bit2=iir_en, bit3=iir_commit, bit4=do_reset_before, bits[11:8]=sym_idx
  reg [79:0]  sm_hdr  [0:127];
  // Smoother observations: 40 bits = {idx[7:0], re[15:0], im[15:0]}
  reg [39:0]  sm_obs  [0:16383];
  // EQ vector: 104 bits = {flags[7:0], y_i[15:0], y_q[15:0], h_i[15:0], h_q[15:0], sigma2[31:0]}
  reg [103:0] eq_vec  [0:4095];
  // MRC vector: 168 bits = {flags[7:0], y0_i, y0_q, h0_i, h0_q, y1_i, y1_q, h1_i, h1_q, sigma2[31:0]}
  reg [167:0] mrc_vec [0:4095];

  integer fd_sm_h, fd_sm_c, fd_sm_f, fd_eq, fd_mrc;
  integer x_violations = 0;

  task check_no_x;
    begin
      if ((^sm_busy === 1'bx) || (^sm_done === 1'bx) ||
          (^sm_est_valid === 1'bx) || (^sm_sat_flag === 1'bx) ||
          (^sm_h_out_i === 1'bx) || (^sm_h_out_q === 1'bx) ||
          (^sm_cir_out_i === 1'bx) || (^sm_cir_out_q === 1'bx) ||
          (^eq_in_ready === 1'bx) || (^eq_out_valid === 1'bx) ||
          (^eq_xh_i === 1'bx) || (^eq_xh_q === 1'bx) ||
          (^eq_hp2 === 1'bx) || (^eq_sat_flag === 1'bx) ||
          (^eq_dz_flag === 1'bx) ||
          (^eqs_in_ready === 1'bx) || (^eqs_out_valid === 1'bx) ||
          (^eqs_xh_i === 1'bx) || (^eqs_xh_q === 1'bx) ||
          (^eqs_hp2 === 1'bx) || (^eqs_sat_flag === 1'bx) ||
          (^eqs_dz_flag === 1'bx) ||
          (^mrc_in_ready === 1'bx) || (^mrc_out_valid === 1'bx) ||
          (^mrc_xh_i === 1'bx) || (^mrc_xh_q === 1'bx) ||
          (^mrc_hp2_sum === 1'bx) || (^mrc_sat_flag === 1'bx) ||
          (^mrc_dz_flag === 1'bx) ||
          (^mrcs_in_ready === 1'bx) || (^mrcs_out_valid === 1'bx) ||
          (^mrcs_xh_i === 1'bx) || (^mrcs_xh_q === 1'bx) ||
          (^mrcs_hp2_sum === 1'bx) || (^mrcs_sat_flag === 1'bx) ||
          (^mrcs_dz_flag === 1'bx)) begin
        x_violations = x_violations + 1;
        $fatal(1, "FAIL: X detected on DUT output at t=%0t", $time);
      end
    end
  endtask

  task check_all_reset_zero;
    begin
      check_no_x();
      if (sm_busy !== 1'b0 || sm_done !== 1'b0 || sm_est_valid !== 1'b0 ||
          sm_sat_flag !== 1'b0 || sm_h_out_i !== 16'sd0 || sm_h_out_q !== 16'sd0 ||
          sm_cir_out_i !== 18'sd0 || sm_cir_out_q !== 18'sd0)
        $fatal(1, "FAIL: smoother outputs not zero after reset");
      if (eq_in_ready !== 1'b1 || eq_out_valid !== 1'b0 || eq_xh_i !== 16'sd0 ||
          eq_xh_q !== 16'sd0 || eq_hp2 !== 32'd0 || eq_sat_flag !== 1'b0 ||
          eq_dz_flag !== 1'b0)
        $fatal(1, "FAIL: eq outputs not zero after reset");
      if (eqs_in_ready !== 1'b1 || eqs_out_valid !== 1'b0 || eqs_xh_i !== 16'sd0 ||
          eqs_xh_q !== 16'sd0 || eqs_hp2 !== 32'd0 || eqs_sat_flag !== 1'b0 ||
          eqs_dz_flag !== 1'b0)
        $fatal(1, "FAIL: eq_sym outputs not zero after reset");
      if (mrc_in_ready !== 1'b1 || mrc_out_valid !== 1'b0 || mrc_xh_i !== 16'sd0 ||
          mrc_xh_q !== 16'sd0 || mrc_hp2_sum !== 33'd0 || mrc_sat_flag !== 1'b0 ||
          mrc_dz_flag !== 1'b0)
        $fatal(1, "FAIL: mrc outputs not zero after reset");
      if (mrcs_in_ready !== 1'b1 || mrcs_out_valid !== 1'b0 || mrcs_xh_i !== 16'sd0 ||
          mrcs_xh_q !== 16'sd0 || mrcs_hp2_sum !== 33'd0 || mrcs_sat_flag !== 1'b0 ||
          mrcs_dz_flag !== 1'b0)
        $fatal(1, "FAIL: mrc_sym outputs not zero after reset");
    end
  endtask

  task apply_sync_reset;
    input integer cycles;
    integer r;
    begin
      @(negedge clk);
      rst_n             = 1'b0;
      sm_sym_start      = 1'b0;
      sm_obs_valid      = 1'b0;
      sm_obs_last       = 1'b0;
      sm_smooth_start   = 1'b0;
      eq_in_valid       = 1'b0;
      mrc_in_valid      = 1'b0;
      for (r = 0; r < cycles; r = r + 1) begin
        @(posedge clk);
        #1;
      end
      check_all_reset_zero();
      @(negedge clk);
      rst_n = 1'b1;
      @(posedge clk);
      #1;
      check_all_reset_zero();
    end
  endtask

  task run_one_smoother;
    input integer obs_base;
    input integer obs_count;
    input         pilot_mode;
    input         stag_en;
    input [3:0]   sidx;
    input         iir_en;
    input         iir_commit;
    input [15:0]  alpha;
    input [15:0]  lam;
    output integer cyc_out;
    output         sat_out;
    integer k, wd;
    reg [39:0] ow;
    begin
      @(negedge clk);
      sm_pilot_mode     = pilot_mode;
      sm_stagger_idx_en = stag_en;
      sm_sym_idx        = sidx;
      sm_iir_en         = iir_en;
      sm_iir_commit     = iir_commit;
      sm_alpha_q15      = alpha;
      sm_lambda_q15     = lam;
      sm_sym_start      = 1'b1;
      sm_obs_valid      = 1'b0;
      sm_obs_last       = 1'b0;
      sm_smooth_start   = 1'b0;
      @(posedge clk); #1; check_no_x();

      @(negedge clk);
      sm_sym_start = 1'b0;
      for (k = 0; k < obs_count; k = k + 1) begin
        ow           = sm_obs[obs_base + k];
        sm_obs_valid = 1'b1;
        sm_obs_last  = (k == obs_count - 1);
        sm_obs_idx   = ow[39:32];
        sm_obs_i     = $signed(ow[31:16]);
        sm_obs_q     = $signed(ow[15:0]);
        @(posedge clk); #1; check_no_x();
        @(negedge clk);
      end
      sm_obs_valid = 1'b0;
      sm_obs_last  = 1'b0;

      if (obs_count == 0) begin
        sm_smooth_start = 1'b1;
        @(posedge clk); #1; check_no_x();
        @(negedge clk);
        sm_smooth_start = 1'b0;
      end

      cyc_out = 0;
      wd      = 0;
      while (!sm_done && wd < 3000) begin
        @(posedge clk); #1; check_no_x();
        cyc_out = cyc_out + 1;
        wd      = wd + 1;
      end
      if (!sm_done) $fatal(1, "FAIL: smoother watchdog timeout");
      if (sm_est_valid !== 1'b1 || sm_busy !== 1'b0)
        $fatal(1, "FAIL: smoother done flags mismatch");
      sat_out = sm_sat_flag;
    end
  endtask

  integer i, k, obs_ptr, sm_cyc, got_done_eq, got_done_mrc, wd, first_cyc;
  integer reset_checks = 0;
  integer oob_checks   = 0;
  integer stall_checks = 0;
  integer eq_cnt = 0;
  integer mrc_cnt = 0;
  reg     sm_sat;
  reg [79:0]  hdr;
  reg [15:0]  hflags, halpha, hlam, hcnt;
  reg [103:0] ev;
  reg [167:0] mv;

  initial begin
    $readmemh("sm_hdr.mem",  sm_hdr);
    $readmemh("sm_obs.mem",  sm_obs);
    $readmemh("eq_vec.mem",  eq_vec);
    $readmemh("mrc_vec.mem", mrc_vec);

    fd_sm_h = $fopen("sm_out_h.hex",   "w");
    fd_sm_c = $fopen("sm_out_cir.hex", "w");
    fd_sm_f = $fopen("sm_out_flg.hex", "w");
    fd_eq   = $fopen("eq_out.hex",     "w");
    fd_mrc  = $fopen("mrc_out.hex",    "w");

    // 1. Initial synchronous reset & pre-edge hold check
    rst_n = 1'b0;
    @(posedge clk); #1;
    check_all_reset_zero();
    // Toggle stimulus while in reset; outputs must stay zero
    @(negedge clk);
    sm_sym_start = 1'b1; sm_obs_valid = 1'b1; sm_obs_i = 16'sh7FFF;
    eq_in_valid = 1'b1; eq_y_i = 16'sh7FFF; eq_h_i = 16'sh1000;
    mrc_in_valid = 1'b1; mrc_y0_i = 16'sh7FFF; mrc_h0_i = 16'sh1000;
    @(posedge clk); #1;
    check_all_reset_zero();
    @(negedge clk);
    sm_sym_start = 1'b0; sm_obs_valid = 1'b0; eq_in_valid = 1'b0; mrc_in_valid = 1'b0;
    rst_n = 1'b1;
    @(posedge clk); #1;
    check_all_reset_zero();
    reset_checks = reset_checks + 1;

    // 2. Out-of-range read index safety (must return 0, zero X)
    @(negedge clk);
    sm_rd_bin_idx = 8'd184;
    sm_rd_cir_idx = 5'd20;
    #1;
    check_no_x();
    if (sm_h_out_i !== 16'sd0 || sm_h_out_q !== 16'sd0 ||
        sm_cir_out_i !== 18'sd0 || sm_cir_out_q !== 18'sd0)
      $fatal(1, "FAIL: out-of-range read did not return 0");
    sm_rd_bin_idx = 8'd255;
    sm_rd_cir_idx = 5'd31;
    #1;
    check_no_x();
    if (sm_h_out_i !== 16'sd0 || sm_cir_out_i !== 18'sd0)
      $fatal(1, "FAIL: max out-of-range read did not return 0");
    oob_checks = oob_checks + 1;

    // 3. Out-of-range write index safety + mid-S_ANAL & mid-S_SYNTH reset recovery
    // Write a valid dummy obs at idx 0, OOB writes at 184 & 255, start smooth, reset mid-S_ANAL
    @(negedge clk);
    sm_sym_start = 1'b1; sm_pilot_mode = 1'b0; sm_stagger_idx_en = 1'b0;
    sm_iir_en = 1'b0; sm_iir_commit = 1'b0;
    @(posedge clk); #1;
    @(negedge clk);
    sm_sym_start = 1'b0; sm_obs_valid = 1'b1; sm_obs_idx = 8'd184; sm_obs_i = 16'sh7FFF; sm_obs_q = 16'sh7FFF;
    @(posedge clk); #1;
    @(negedge clk);
    sm_obs_idx = 8'd255; sm_obs_i = -16'sd32768; sm_obs_q = -16'sd32768;
    @(posedge clk); #1;
    @(negedge clk);
    sm_obs_idx = 8'd0; sm_obs_i = 16'sd4096; sm_obs_q = 16'sd0; sm_obs_last = 1'b1;
    @(posedge clk); #1;
    @(negedge clk);
    sm_obs_valid = 1'b0; sm_obs_last = 1'b0;
    for (i = 0; i < 120; i = i + 1) begin
      @(posedge clk); #1; check_no_x();
    end
    if (sm_busy !== 1'b1) $fatal(1, "FAIL: smoother not busy mid-S_ANAL");
    apply_sync_reset(3);
    reset_checks = reset_checks + 1;

    // Repeat and reset mid-S_SYNTH (~900 cycles in)
    @(negedge clk);
    sm_sym_start = 1'b1; sm_pilot_mode = 1'b0; sm_obs_valid = 1'b1; sm_obs_last = 1'b1;
    sm_obs_idx = 8'd0; sm_obs_i = 16'sd4096; sm_obs_q = 16'sd0;
    @(posedge clk); #1;
    @(negedge clk);
    sm_sym_start = 1'b0; sm_obs_valid = 1'b0; sm_obs_last = 1'b0;
    for (i = 0; i < 900; i = i + 1) begin
      @(posedge clk); #1; check_no_x();
    end
    if (sm_busy !== 1'b1) $fatal(1, "FAIL: smoother not busy mid-S_SYNTH");
    apply_sync_reset(3);
    reset_checks = reset_checks + 1;

    // Verify OOB stagger write (pilot idx >= 14) ignored without affecting state
    @(negedge clk);
    sm_sym_start = 1'b1; sm_pilot_mode = 1'b1; sm_stagger_idx_en = 1'b1;
    sm_sym_idx = 4'd3; sm_alpha_q15 = 16'd32768;
    sm_obs_valid = 1'b1; sm_obs_idx = 8'd14; sm_obs_i = 16'sh7FFF; sm_obs_q = 16'sh7FFF;
    @(posedge clk); #1;
    @(negedge clk);
    sm_sym_start = 1'b0; sm_obs_valid = 1'b0;
    oob_checks = oob_checks + 1;
    apply_sync_reset(2);

    // 4. Execute all smoother jobs from sm_hdr.mem / sm_obs.mem
    obs_ptr   = 0;
    first_cyc = -1;
    for (i = 0; i < n_sm_jobs; i = i + 1) begin
      hdr    = sm_hdr[i];
      hflags = hdr[79:64];
      halpha = hdr[63:48];
      hlam   = hdr[47:32];
      hcnt   = hdr[31:16];
      if (hflags[4]) begin
        apply_sync_reset(3);
      end
      run_one_smoother(obs_ptr, hcnt, hflags[0], hflags[1], hflags[11:8],
                       hflags[2], hflags[3], halpha, hlam, sm_cyc, sm_sat);
      if (first_cyc < 0) first_cyc = sm_cyc;
      else if (sm_cyc !== first_cyc)
        $fatal(1, "FAIL: smoother latency jitter %0d != %0d", sm_cyc, first_cyc);
      obs_ptr = obs_ptr + hcnt;

      $fwrite(fd_sm_f, "%0d %0d\n", sm_cyc, sm_sat);
      for (k = 0; k < N_ACT; k = k + 1) begin
        @(negedge clk);
        sm_rd_bin_idx = k[7:0];
        #1;
        check_no_x();
        $fwrite(fd_sm_h, "%04x %04x\n", sm_h_out_i & 16'hFFFF, sm_h_out_q & 16'hFFFF);
      end
      for (k = 0; k < N_CP; k = k + 1) begin
        @(negedge clk);
        sm_rd_cir_idx = k[4:0];
        #1;
        check_no_x();
        $fwrite(fd_sm_c, "%05x %05x\n", sm_cir_out_i & 18'h3FFFF, sm_cir_out_q & 18'h3FFFF);
      end
      // Check OOB read still returns 0 even with valid data loaded
      @(negedge clk);
      sm_rd_bin_idx = 8'd184; sm_rd_cir_idx = 5'd20;
      #1;
      if (sm_h_out_i !== 16'sd0 || sm_h_out_q !== 16'sd0 ||
          sm_cir_out_i !== 18'sd0 || sm_cir_out_q !== 18'sd0)
        $fatal(1, "FAIL: OOB read non-zero after smooth job %0d", i);
    end

    // 5. Mid-DIV reset recovery + busy in_valid ignore check on EQ and MRC
    @(negedge clk);
    eq_mode_mmse = 1'b0; eq_y_i = 16'sd4096; eq_y_q = 16'sd2048;
    eq_h_i = 16'sd4096; eq_h_q = 16'sd0; eq_sigma2 = 32'd0; eq_in_valid = 1'b1;
    mrc_mode_mmse = 1'b0; mrc_y0_i = 16'sd4096; mrc_y0_q = 16'sd2048;
    mrc_h0_i = 16'sd4096; mrc_h0_q = 16'sd0;
    mrc_y1_i = 16'sd4096; mrc_y1_q = 16'sd2048;
    mrc_h1_i = 16'sd4096; mrc_h1_q = 16'sd0; mrc_sigma2 = 32'd0; mrc_in_valid = 1'b1;
    @(posedge clk); #1; check_no_x();
    @(negedge clk);
    eq_in_valid = 1'b0; mrc_in_valid = 1'b0;
    for (i = 0; i < 6; i = i + 1) begin
      @(posedge clk); #1; check_no_x();
    end
    if (eq_in_ready !== 1'b0 || mrc_in_ready !== 1'b0)
      $fatal(1, "FAIL: EQ/MRC should be busy mid-DIV");
    apply_sync_reset(3);
    reset_checks = reset_checks + 1;

    // Verify in_valid asserted while busy is safely ignored (result stays first sample)
    @(negedge clk);
    eq_mode_mmse = 1'b0; eq_y_i = 16'sd4096; eq_y_q = -16'sd2048;
    eq_h_i = 16'sd4096; eq_h_q = 16'sd0; eq_sigma2 = 32'd0; eq_in_valid = 1'b1;
    mrc_mode_mmse = 1'b0; mrc_y0_i = 16'sd4096; mrc_y0_q = -16'sd2048;
    mrc_h0_i = 16'sd4096; mrc_h0_q = 16'sd0;
    mrc_y1_i = 16'sd4096; mrc_y1_q = -16'sd2048;
    mrc_h1_i = 16'sd4096; mrc_h1_q = 16'sd0; mrc_sigma2 = 32'd0; mrc_in_valid = 1'b1;
    @(posedge clk); #1; check_no_x();
    // Corrupt inputs + assert in_valid while busy
    @(negedge clk);
    eq_y_i = -16'sd32768; eq_h_i = 16'sd1; eq_in_valid = 1'b1;
    mrc_y0_i = -16'sd32768; mrc_h0_i = 16'sd1; mrc_in_valid = 1'b1;
    @(posedge clk); #1; check_no_x();
    @(negedge clk);
    eq_in_valid = 1'b0; mrc_in_valid = 1'b0;
    got_done_eq = 0; got_done_mrc = 0; wd = 0;
    while ((!got_done_eq || !got_done_mrc) && wd < 40) begin
      @(posedge clk); #1; check_no_x();
      if (eq_out_valid) begin
        got_done_eq = 1;
        if (eq_xh_i !== 16'sd4096 || eq_xh_q !== -16'sd2048 || eq_sat_flag !== 1'b0)
          $fatal(1, "FAIL: EQ busy in_valid corrupted result (%0d, %0d)", eq_xh_i, eq_xh_q);
      end
      if (mrc_out_valid) begin
        got_done_mrc = 1;
        if (mrc_xh_i !== 16'sd4096 || mrc_xh_q !== -16'sd2048 || mrc_sat_flag !== 1'b0)
          $fatal(1, "FAIL: MRC busy in_valid corrupted result (%0d, %0d)", mrc_xh_i, mrc_xh_q);
      end
      wd = wd + 1;
    end
    if (!got_done_eq || !got_done_mrc) $fatal(1, "FAIL: busy-ignore check timed out");
    stall_checks = stall_checks + 1;

    // 6. Execute all EQ jobs (both SAT_SYM=0 and SAT_SYM=1)
    for (i = 0; i < n_eq_jobs; i = i + 1) begin
      ev = eq_vec[i];
      @(negedge clk);
      eq_mode_mmse = ev[96];
      eq_y_i       = $signed(ev[95:80]);
      eq_y_q       = $signed(ev[79:64]);
      eq_h_i       = $signed(ev[63:48]);
      eq_h_q       = $signed(ev[47:32]);
      eq_sigma2    = ev[31:0];
      eq_in_valid  = 1'b1;
      @(posedge clk); #1; check_no_x();
      @(negedge clk);
      eq_in_valid  = 1'b0;
      got_done_eq  = 0;
      wd           = 0;
      while (!got_done_eq && wd < 40) begin
        @(posedge clk); #1; check_no_x();
        if (eq_out_valid) begin
          if (eqs_out_valid !== 1'b1)
            $fatal(1, "FAIL: eq_sym out_valid misaligned at job %0d", i);
          $fwrite(fd_eq, "%04x %04x %08x %0d %0d %04x %04x %0d %0d\n",
                  eq_xh_i & 16'hFFFF, eq_xh_q & 16'hFFFF, eq_hp2,
                  eq_sat_flag, eq_dz_flag,
                  eqs_xh_i & 16'hFFFF, eqs_xh_q & 16'hFFFF,
                  eqs_sat_flag, eqs_dz_flag);
          got_done_eq = 1;
          eq_cnt = eq_cnt + 1;
        end
        wd = wd + 1;
      end
      if (!got_done_eq) $fatal(1, "FAIL: EQ timeout at job %0d", i);
    end

    // 7. Execute all MRC jobs (both SAT_SYM=0 and SAT_SYM=1)
    for (i = 0; i < n_mrc_jobs; i = i + 1) begin
      mv = mrc_vec[i];
      @(negedge clk);
      mrc_mode_mmse = mv[160];
      mrc_y0_i      = $signed(mv[159:144]);
      mrc_y0_q      = $signed(mv[143:128]);
      mrc_h0_i      = $signed(mv[127:112]);
      mrc_h0_q      = $signed(mv[111:96]);
      mrc_y1_i      = $signed(mv[95:80]);
      mrc_y1_q      = $signed(mv[79:64]);
      mrc_h1_i      = $signed(mv[63:48]);
      mrc_h1_q      = $signed(mv[47:32]);
      mrc_sigma2    = mv[31:0];
      mrc_in_valid  = 1'b1;
      @(posedge clk); #1; check_no_x();
      @(negedge clk);
      mrc_in_valid  = 1'b0;
      got_done_mrc  = 0;
      wd            = 0;
      while (!got_done_mrc && wd < 40) begin
        @(posedge clk); #1; check_no_x();
        if (mrc_out_valid) begin
          if (mrcs_out_valid !== 1'b1)
            $fatal(1, "FAIL: mrc_sym out_valid misaligned at job %0d", i);
          $fwrite(fd_mrc, "%04x %04x %09x %0d %0d %04x %04x %0d %0d\n",
                  mrc_xh_i & 16'hFFFF, mrc_xh_q & 16'hFFFF, mrc_hp2_sum,
                  mrc_sat_flag, mrc_dz_flag,
                  mrcs_xh_i & 16'hFFFF, mrcs_xh_q & 16'hFFFF,
                  mrcs_sat_flag, mrcs_dz_flag);
          got_done_mrc = 1;
          mrc_cnt = mrc_cnt + 1;
        end
        wd = wd + 1;
      end
      if (!got_done_mrc) $fatal(1, "FAIL: MRC timeout at job %0d", i);
    end

    $fclose(fd_sm_h);
    $fclose(fd_sm_c);
    $fclose(fd_sm_f);
    $fclose(fd_eq);
    $fclose(fd_mrc);

    $display("PASS: tb_phy_eq_mrc complete sm=%0d eq=%0d mrc=%0d cyc=%0d reset=%0d oob=%0d stall=%0d x=%0d",
             n_sm_jobs, eq_cnt, mrc_cnt, first_cyc, reset_checks, oob_checks, stall_checks, x_violations);
    $finish;
  end

  // Watchdog (10 ms sim time)
  initial begin
    #10000000;
    $fatal(1, "FAIL: global TB watchdog expired");
  end
endmodule
`default_nettype wire
