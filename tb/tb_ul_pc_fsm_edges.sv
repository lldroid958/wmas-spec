// tb/tb_ul_pc_fsm_edges.sv
// =============================================================================
// Task 52 (M2/M4 UL power control, D4, B §12): ul_pc_fsm deadband, saturation
// and reset-ERP sweep.  Standalone, self-checking, deterministic, Icarus
// (-g2012) compatible.
//
// Checks: synchronous active-low reset (+11.0 dBm / hold / out_valid=0, no
// async effect), exact deadband boundaries (strict > / < with inclusive hold
// at +-1.0 dB), full 30-step ramp down/up with per-step verification,
// pre-clamp saturation (cmd keeps requesting while ERP pins at the rail),
// reserved 2'b10 never emitted, reset_erp gating on valid, hold between
// updates, signed 16-bit rx extremes (no overflow in target - rx), and a
// 256-vector deterministic LCG sweep against an inline golden model.
//
// The golden model deliberately uses the rx-comparison form
// (rx < TARGET-DB -> up, rx > TARGET+DB -> down) with 32-bit integer
// arithmetic, a different expression than the RTL's 17-bit error form, so a
// shared typo cannot pass both.  Semantics mirror
// reference/wmas_ref/phy_ctrl_ta.py::ul_power_control_step.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 200 us
//   watchdog (schedule is ~4.3 us); TB-local Q8 constants mirror
//   rtl/ul_pc_fsm.sv (no params/*.yaml values are needed).
// # ASSUMPTION: LCG seed 52, multiplier 1664525, increment 1013904223
//   (Numerical Recipes constants, TB-local determinism choice).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_ul_pc_fsm_edges;

  reg clk = 1'b0;
  reg rst_n = 1'b0;
  reg valid = 1'b0;
  reg reset_erp = 1'b0;
  reg signed [15:0] rx_power_dbm_q8 = 16'sd0;

  wire [1:0] tpc_cmd;
  wire signed [15:0] tx_erp_dbm_q8;
  wire out_valid;

  ul_pc_fsm u_dut (
      .clk             (clk),
      .rst_n           (rst_n),
      .valid           (valid),
      .reset_erp       (reset_erp),
      .rx_power_dbm_q8 (rx_power_dbm_q8),
      .tpc_cmd         (tpc_cmd),
      .tx_erp_dbm_q8   (tx_erp_dbm_q8),
      .out_valid       (out_valid)
  );

  always #5 clk = ~clk;

  // TB-local Q8 images of rtl/ul_pc_fsm.sv localparams (exact x256).
  localparam signed [15:0] ERP_RST_Q8 = 16'sd2816;   // +11.0 dBm
  localparam signed [15:0] MIN_ERP_Q8 = -16'sd4864;  // -19.0 dBm
  localparam signed [15:0] DB_LO_Q8   = -16'sd14336; // TARGET - DB
  localparam signed [15:0] DB_HI_Q8   = -16'sd13824; // TARGET + DB

  // ---- TB-independent golden model ----------------------------------------
  // rx-comparison form, 32-bit integer math (|target - rx| <= 46847 fits).
  task automatic model(input signed [15:0] erp_prev, input [1:0] cmd_prev,
                       input bit v, input bit re, input signed [15:0] rx,
                       output reg signed [15:0] erp_exp,
                       output reg [1:0] cmd_exp, output reg ov_exp);
    integer steps;
    integer sum;
    begin
      if (!v) begin
        erp_exp = erp_prev;
        cmd_exp = cmd_prev;
        ov_exp  = 1'b0;
      end else if (re) begin
        erp_exp = ERP_RST_Q8;
        cmd_exp = 2'b00;
        ov_exp  = 1'b1;
      end else begin
        if (rx < DB_LO_Q8)      steps = 1;   // strict: boundary holds
        else if (rx > DB_HI_Q8) steps = -1;  // strict: boundary holds
        else                    steps = 0;
        cmd_exp = (steps == 1) ? 2'b01 : ((steps == -1) ? 2'b11 : 2'b00);
        sum = erp_prev + steps * 256;
        if (sum > 2816)  sum = 2816;
        if (sum < -4864) sum = -4864;
        erp_exp = sum[15:0];
        ov_exp  = 1'b1;
      end
    end
  endtask

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_reset       = 0;  // reset observations (initial + mid-run)
  integer cov_db_up       = 0;
  integer cov_db_hold     = 0;
  integer cov_db_dn       = 0;
  integer cov_prep_dn     = 0;  // verified down steps used to position ERP
  integer cov_ramp_dn     = 0;
  integer cov_ramp_up     = 0;
  integer cov_sat_lo      = 0;
  integer cov_sat_hi      = 0;
  integer cov_gate_idle   = 0;  // reset_erp=1 with valid=0 (explicit phase)
  integer cov_reseed      = 0;  // reset_erp=1 with valid=1 (explicit phase)
  integer cov_hold        = 0;
  integer cov_extreme     = 0;
  integer cov_rand        = 0;
  integer cov_rand_upd    = 0;
  integer cov_rand_reseed = 0;

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~4.3 us deterministic schedule.
  initial begin
    #200000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // One clock of stimulus; every observable checked against the golden
  // model, and the reserved encoding is rejected on every cycle.
  task automatic step(input bit v, input bit re, input signed [15:0] rx);
    reg signed [15:0] erp_prev, erp_exp;
    reg [1:0] cmd_prev, cmd_exp;
    reg ov_exp;
    begin
      erp_prev = tx_erp_dbm_q8;
      cmd_prev = tpc_cmd;
      model(erp_prev, cmd_prev, v, re, rx, erp_exp, cmd_exp, ov_exp);
      @(negedge clk);
      valid = v;
      reset_erp = re;
      rx_power_dbm_q8 = rx;
      @(posedge clk); #1;
      check(tx_erp_dbm_q8 === erp_exp, "step: tx_erp_dbm_q8 vs golden model");
      check(tpc_cmd === cmd_exp, "step: tpc_cmd vs golden model");
      check(out_valid === ov_exp, "step: out_valid vs golden model");
      check(tpc_cmd !== 2'b10, "step: reserved 2'b10 never emitted");
    end
  endtask

  integer i;
  reg [31:0] lcg;
  reg signed [15:0] rx_rand;
  reg v_rand, re_rand;

  initial begin
    lcg = 32'd52;

    // ---- Phase 0: synchronous reset state (requirement 1) ----------------
    repeat (3) @(posedge clk); #1;
    check(tx_erp_dbm_q8 === ERP_RST_Q8, "reset: tx_erp_dbm_q8 == +2816");
    check(tpc_cmd === 2'b00, "reset: tpc_cmd == 2'b00");
    check(out_valid === 1'b0, "reset: out_valid == 0");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phase 1: exact deadband boundaries (requirement 2) --------------
    // Position ERP mid-range (-1024) so hold vs step is observable on ERP.
    for (i = 0; i < 15; i = i + 1) begin
      step(1'b1, 1'b0, 16'sd32767);
      check(tx_erp_dbm_q8 === 16'sd2816 - 16'sd256 * (i + 1),
            "prep: exact down step");
      check(tpc_cmd === 2'b11, "prep: down command");
      cov_prep_dn = cov_prep_dn + 1;
    end
    check(tx_erp_dbm_q8 === -16'sd1024, "prep: ERP at -1024 before sweep");
    // TARGET-DB-1 = -14337: error +257 > +256 -> +1 step.
    step(1'b1, 1'b0, -16'sd14337);
    check(tpc_cmd === 2'b01 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET-DB-1 steps up");
    cov_db_up = cov_db_up + 1;
    // Inclusive hold at and inside both boundaries.
    step(1'b1, 1'b0, -16'sd14336);  // TARGET-DB: error == +DB, hold
    check(tpc_cmd === 2'b00 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET-DB holds");
    cov_db_hold = cov_db_hold + 1;
    step(1'b1, 1'b0, -16'sd14335);  // TARGET-DB+1
    check(tpc_cmd === 2'b00 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET-DB+1 holds");
    cov_db_hold = cov_db_hold + 1;
    step(1'b1, 1'b0, -16'sd14080);  // TARGET: error == 0
    check(tpc_cmd === 2'b00 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET holds");
    cov_db_hold = cov_db_hold + 1;
    step(1'b1, 1'b0, -16'sd13825);  // TARGET+DB-1
    check(tpc_cmd === 2'b00 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET+DB-1 holds");
    cov_db_hold = cov_db_hold + 1;
    step(1'b1, 1'b0, -16'sd13824);  // TARGET+DB: error == -DB, hold
    check(tpc_cmd === 2'b00 && tx_erp_dbm_q8 === -16'sd768,
          "deadband: TARGET+DB holds");
    cov_db_hold = cov_db_hold + 1;
    // TARGET+DB+1 = -13823: error -257 < -256 -> -1 step.
    step(1'b1, 1'b0, -16'sd13823);
    check(tpc_cmd === 2'b11 && tx_erp_dbm_q8 === -16'sd1024,
          "deadband: TARGET+DB+1 steps down");
    cov_db_dn = cov_db_dn + 1;

    // ---- Phase 2: full ramp and pre-clamp saturation (requirement 3) -----
    // Synchronous reset: asserting rst_n between edges must not change
    // state until the next posedge, and reset must win over valid.
    @(negedge clk);
    rst_n = 1'b0;
    valid = 1'b1;
    reset_erp = 1'b0;
    rx_power_dbm_q8 = 16'sd32767;
    #1;
    check(tx_erp_dbm_q8 === -16'sd1024, "sync reset: no async ERP change");
    check(tpc_cmd === 2'b11, "sync reset: no async cmd change");
    @(posedge clk); #1;
    check(tx_erp_dbm_q8 === ERP_RST_Q8, "sync reset: ERP reseeded at posedge");
    check(tpc_cmd === 2'b00, "sync reset: cmd cleared");
    check(out_valid === 1'b0, "sync reset: out_valid == 0 (reset beats valid)");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;
    valid = 1'b0;
    // 30 exact down steps: +2816 -> -4864, every step verified.
    for (i = 0; i < 30; i = i + 1) begin
      step(1'b1, 1'b0, 16'sd32767);
      check(tx_erp_dbm_q8 === 16'sd2816 - 16'sd256 * (i + 1),
            "ramp down: exact per-step ERP");
      check(tpc_cmd === 2'b11, "ramp down: cmd == 2'b11");
      cov_ramp_dn = cov_ramp_dn + 1;
    end
    check(tx_erp_dbm_q8 === MIN_ERP_Q8, "ramp down: reached -4864");
    // Extra down requests: cmd keeps requesting -1, ERP pins at the rail.
    for (i = 0; i < 5; i = i + 1) begin
      step(1'b1, 1'b0, 16'sd32767);
      check(tx_erp_dbm_q8 === MIN_ERP_Q8, "sat lo: ERP clamped at -4864");
      check(tpc_cmd === 2'b11, "sat lo: pre-clamp cmd still 2'b11");
      cov_sat_lo = cov_sat_lo + 1;
    end
    // 30 exact up steps: -4864 -> +2816.
    for (i = 0; i < 30; i = i + 1) begin
      step(1'b1, 1'b0, -16'sd32768);
      check(tx_erp_dbm_q8 === -16'sd4864 + 16'sd256 * (i + 1),
            "ramp up: exact per-step ERP");
      check(tpc_cmd === 2'b01, "ramp up: cmd == 2'b01");
      cov_ramp_up = cov_ramp_up + 1;
    end
    check(tx_erp_dbm_q8 === ERP_RST_Q8, "ramp up: reached +2816");
    for (i = 0; i < 5; i = i + 1) begin
      step(1'b1, 1'b0, -16'sd32768);
      check(tx_erp_dbm_q8 === ERP_RST_Q8, "sat hi: ERP clamped at +2816");
      check(tpc_cmd === 2'b01, "sat hi: pre-clamp cmd still 2'b01");
      cov_sat_hi = cov_sat_hi + 1;
    end

    // ---- Phase 3: reset_erp gating (requirement 4) ------------------------
    for (i = 0; i < 10; i = i + 1) begin
      step(1'b1, 1'b0, 16'sd32767);
      check(tpc_cmd === 2'b11, "gate prep: down command");
      cov_prep_dn = cov_prep_dn + 1;
    end
    check(tx_erp_dbm_q8 === 16'sd256, "gate prep: ERP at +256");
    // reset_erp=1 with valid=0: nothing may move.
    step(1'b0, 1'b1, -16'sd14337);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "gate idle: reset_erp ignored without valid (up-region rx)");
    cov_gate_idle = cov_gate_idle + 1;
    step(1'b0, 1'b1, 16'sd32767);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "gate idle: reset_erp ignored without valid (down-region rx)");
    cov_gate_idle = cov_gate_idle + 1;
    // reset_erp=1 with valid=1 reseeds regardless of rx region.
    step(1'b1, 1'b1, -16'sd14337);  // rx would otherwise step up
    check(tx_erp_dbm_q8 === ERP_RST_Q8 && tpc_cmd === 2'b00 && out_valid === 1'b1,
          "reseed: up-region rx forced to +2816/hold/pulse");
    cov_reseed = cov_reseed + 1;
    step(1'b1, 1'b0, 16'sd32767);
    cov_prep_dn = cov_prep_dn + 1;
    step(1'b1, 1'b1, -16'sd14080);  // rx would otherwise hold
    check(tx_erp_dbm_q8 === ERP_RST_Q8 && tpc_cmd === 2'b00 && out_valid === 1'b1,
          "reseed: in-band rx forced to +2816/hold/pulse");
    cov_reseed = cov_reseed + 1;
    step(1'b1, 1'b0, 16'sd32767);
    cov_prep_dn = cov_prep_dn + 1;
    step(1'b1, 1'b1, 16'sd32767);   // rx would otherwise step down
    check(tx_erp_dbm_q8 === ERP_RST_Q8 && tpc_cmd === 2'b00 && out_valid === 1'b1,
          "reseed: down-region rx forced to +2816/hold/pulse");
    cov_reseed = cov_reseed + 1;

    // ---- Phase 4: hold between updates and signed extremes (req. 5) ------
    for (i = 0; i < 10; i = i + 1) begin
      step(1'b1, 1'b0, 16'sd32767);
      check(tpc_cmd === 2'b11, "hold prep: down command");
      cov_prep_dn = cov_prep_dn + 1;
    end
    check(tx_erp_dbm_q8 === 16'sd256, "hold prep: ERP at +256");
    step(1'b0, 1'b0, -16'sd32768);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "hold: state steady with valid=0 (rx min)");
    cov_hold = cov_hold + 1;
    step(1'b0, 1'b0, 16'sd0);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "hold: state steady with valid=0 (rx zero)");
    cov_hold = cov_hold + 1;
    step(1'b0, 1'b0, 16'sd32767);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "hold: state steady with valid=0 (rx max)");
    cov_hold = cov_hold + 1;
    step(1'b0, 1'b0, -16'sd14080);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11 && out_valid === 1'b0,
          "hold: state steady with valid=0 (rx target)");
    cov_hold = cov_hold + 1;
    // Signed 16-bit extremes: target - rx spans -46847..+18688, no overflow.
    step(1'b1, 1'b0, -16'sd32768);
    check(tx_erp_dbm_q8 === 16'sd512 && tpc_cmd === 2'b01,
          "extreme: rx=-32768 steps up without overflow");
    cov_extreme = cov_extreme + 1;
    step(1'b1, 1'b0, -16'sd32767);
    check(tx_erp_dbm_q8 === 16'sd768 && tpc_cmd === 2'b01,
          "extreme: rx=-32767 steps up without overflow");
    cov_extreme = cov_extreme + 1;
    step(1'b1, 1'b0, 16'sd0);
    check(tx_erp_dbm_q8 === 16'sd512 && tpc_cmd === 2'b11,
          "extreme: rx=0 steps down");
    cov_extreme = cov_extreme + 1;
    step(1'b1, 1'b0, 16'sd32766);
    check(tx_erp_dbm_q8 === 16'sd256 && tpc_cmd === 2'b11,
          "extreme: rx=+32766 steps down without overflow");
    cov_extreme = cov_extreme + 1;
    step(1'b1, 1'b0, 16'sd32767);
    check(tx_erp_dbm_q8 === 16'sd0 && tpc_cmd === 2'b11,
          "extreme: rx=+32767 steps down without overflow");
    cov_extreme = cov_extreme + 1;

    // ---- Phase 5: deterministic LCG sweep (requirement 6) -----------------
    // 256 vectors (> 200 required): full 16-bit rx, valid low every 4th
    // cycle (64 idles), reset_erp every 37th cycle at offset 13 (7 hits,
    // 5 of them with valid=1, 2 gated idles).
    for (i = 0; i < 256; i = i + 1) begin
      lcg = lcg * 32'd1664525 + 32'd1013904223;
      rx_rand = lcg[15:0];
      v_rand = (i % 4 != 3);
      re_rand = (i % 37 == 13);
      step(v_rand, re_rand, rx_rand);
      cov_rand = cov_rand + 1;
      if (v_rand) cov_rand_upd = cov_rand_upd + 1;
      if (v_rand && re_rand) cov_rand_reseed = cov_rand_reseed + 1;
    end

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset == 2,          "coverage: reset observations");
    check(cov_db_up == 1,          "coverage: deadband up boundary");
    check(cov_db_hold == 5,        "coverage: deadband inclusive holds");
    check(cov_db_dn == 1,          "coverage: deadband down boundary");
    check(cov_prep_dn == 37,       "coverage: positioning down steps");
    check(cov_ramp_dn == 30,       "coverage: ramp down steps");
    check(cov_ramp_up == 30,       "coverage: ramp up steps");
    check(cov_sat_lo == 5,         "coverage: low-rail saturation updates");
    check(cov_sat_hi == 5,         "coverage: high-rail saturation updates");
    check(cov_gate_idle == 2,      "coverage: reset_erp gated idles");
    check(cov_reseed == 3,         "coverage: reset_erp reseeds");
    check(cov_hold == 4,           "coverage: explicit hold cycles");
    check(cov_extreme == 5,        "coverage: signed extreme updates");
    check(cov_rand == 256,         "coverage: random sweep vectors");
    check(cov_rand_upd == 192,     "coverage: random sweep updates");
    check(cov_rand_reseed == 5,    "coverage: random sweep reseeds");

    $display("COVERAGE: reset=%0d db_up=%0d db_hold=%0d db_dn=%0d prep_dn=%0d",
             cov_reset, cov_db_up, cov_db_hold, cov_db_dn, cov_prep_dn);
    $display("COVERAGE: ramp_dn=%0d ramp_up=%0d sat_lo=%0d sat_hi=%0d",
             cov_ramp_dn, cov_ramp_up, cov_sat_lo, cov_sat_hi);
    $display("COVERAGE: gate_idle=%0d reseed=%0d hold=%0d extreme=%0d",
             cov_gate_idle, cov_reseed, cov_hold, cov_extreme);
    $display("COVERAGE: rand=%0d rand_upd=%0d rand_reseed=%0d",
             cov_rand, cov_rand_upd, cov_rand_reseed);
    $display("PASS: tb_ul_pc_fsm_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
