// tb/tb_ctrl_crc16_edges.sv
// =============================================================================
// Task 56 (M2 control-plane CRC, D §2, M2-CTRL-1): ctrl_crc16 serial engine
// boundary and check-value sweep.  Standalone, self-checking, deterministic,
// Icarus (-g2012) compatible.
//
// Checks: synchronous active-low rst_n loads INIT (incl. priority over
// crc_init/crc_en), the standard "123456789" check value 0x29B1 (72 bits,
// MSB-first per byte), crc_init priority over crc_en (reload without
// shifting) and multi-cycle hold with crc_en==0 regardless of crc_bit, the
// exact 58-bit DL control payload patterns (all-zeros, all-ones, both
// alternating phases, all 58 walking-1 positions), mid-stream crc_init abort
// with immediate restart (no idle cycle), the 74-bit residue property
// (payload + its CRC MSB-first leaves crc == 0x0000), and a deterministic
// 240-vector pseudo-random 58-bit sweep with random crc_en stalls.
//
// Expected-value independence: the inline golden model is polynomial long
// division of INIT*x^n ^ M*x^16 by 0x11021 (the closed form of the serial
// recurrence), deliberately a different expression than the RTL's
// shift-and-conditional-XOR register so a shared typo cannot pass both.
// Semantics mirror reference/wmas_ref/codec_decode.py::crc_bits as used by
// ctrl_plane.py::dl_control_crc (poly 0x1021, init 0xFFFF, xorout 0x0000,
// refin/refout false, MSB-first); no params/*.yaml values are loaded and no
// fallbacks exist.
//
// Race-free: stimulus driven only at negedge, crc sampled at posedge + 1 ns.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 2 ms
// #   watchdog (deterministic schedule is ~0.4 ms), 240 sweep vectors,
// #   stall lengths 0..3 cycles, LCG constants 1664525/1013904223 and seed
// #   32'h0056_5EED are TB-local choices, not params/*.yaml values.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_ctrl_crc16_edges;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         crc_init = 1'b0;
  reg         crc_en = 1'b0;
  reg         crc_bit = 1'b0;
  wire [15:0] crc;

  ctrl_crc16 u_dut (
      .clk      (clk),
      .rst_n    (rst_n),
      .crc_init (crc_init),
      .crc_en   (crc_en),
      .crc_bit  (crc_bit),
      .crc      (crc)
  );

  always #5 clk = ~clk;

  localparam integer SWEEP_N = 240;

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_reset    = 0;  // synchronous reset events (initial + mid-run)
  integer cov_check    = 0;  // "123456789" check-value frames
  integer cov_init     = 0;  // crc_init priority events
  integer cov_hold     = 0;  // held cycles with crc_en==0, crc_bit toggling
  integer cov_patterns = 0;  // fixed 58-bit pattern frames
  integer cov_abort    = 0;  // mid-stream abort + immediate restart frames
  integer cov_residue  = 0;  // 74-bit payload+CRC residue frames
  integer cov_sweep    = 0;  // pseudo-random sweep frames
  integer cov_stall    = 0;  // idle (crc_en==0) cycles inside the sweep
  integer cov_nostall  = 0;  // sweep frames shifted without any stall

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.4 ms deterministic schedule.
  initial begin
    #2000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // ---- Inline golden model: polynomial long division ----------------------
  // Closed form of the serial recurrence: after n MSB-first bits the register
  // holds (INIT*x^n ^ M*x^16) mod (x^16 + 0x1021).  bits_msb carries the
  // message left-aligned in [73:74-nbits] with zeros below.  128-bit arithmetic
  // covers n up to 74 (top bit n+15 <= 89).
  function automatic [15:0] golden(input [73:0] bits_msb, input integer nbits);
    reg [127:0] v;
    integer i;
    begin
      v = (128'hFFFF << nbits)
          ^ (({54'd0, bits_msb} >> (74 - nbits)) << 16);
      for (i = nbits + 15; i >= 16; i = i - 1)
        if (v[i]) v = v ^ (128'h11021 << (i - 16));
      golden = v[15:0];
    end
  endfunction

  // Deterministic 32-bit LCG (Numerical Recipes constants).
  reg [31:0] rng = 32'h0056_5EED;
  function automatic [31:0] nextr;
    begin
      rng   = rng * 32'd1664525 + 32'd1013904223;
      nextr = rng;
    end
  endfunction

  // One clock cycle: drive at negedge, sample after posedge + 1 ns.
  task automatic cycle(input bit init, input bit en, input bit b);
    begin
      @(negedge clk);
      crc_init = init; crc_en = en; crc_bit = b;
      @(posedge clk); #1;
    end
  endtask

  // Shift the top nbits of v, MSB-first, one bit per enabled cycle.
  task automatic shift_bits(input [73:0] v, input integer nbits);
    integer i;
    begin
      for (i = 73; i > 73 - nbits; i = i - 1)
        cycle(1'b0, 1'b1, v[i]);
    end
  endtask

  // Init pulse + full 58-bit payload + golden comparison.
  task automatic run58(input [57:0] p);
    begin
      cycle(1'b1, 1'b0, 1'b0);
      check(crc === 16'hFFFF, "run58: init reloads INIT");
      shift_bits({p, 16'd0}, 58);
      check(crc === golden({p, 16'd0}, 58), "run58: crc vs golden");
      cov_patterns = cov_patterns + 1;
    end
  endtask

  integer k, n, j, sl, vs;
  integer exp_stall, exp_nostall;
  reg [31:0] r1, r2, s;
  reg [57:0] p58, alt_a, alt_b;
  reg [73:0] v74, chk;
  reg [15:0] h, c;

  initial begin
    // ---- Phase 0: synchronous reset loads INIT (requirement 1) ------------
    repeat (3) @(posedge clk); #1;
    check(crc === 16'hFFFF, "reset: crc == INIT after rst_n low");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phase 1: standard check value (requirement 2) --------------------
    // ASCII "123456789", 72 bits, MSB-first per byte.
    chk = {8'h31, 8'h32, 8'h33, 8'h34, 8'h35, 8'h36, 8'h37, 8'h38, 8'h39, 2'd0};
    shift_bits(chk, 72);
    check(crc === 16'h29B1, "check value: crc == 16'h29B1");
    check(crc === golden(chk, 72), "check value: crc vs golden");
    cov_check = cov_check + 1;

    // ---- Phase 2: crc_init priority and hold (requirement 3) --------------
    // crc_init with crc_en==1 must reload INIT without shifting crc_bit.
    cycle(1'b1, 1'b1, 1'b1);
    check(crc === 16'hFFFF, "init priority: en=1 bit=1 reloads, no shift");
    cov_init = cov_init + 1;
    cycle(1'b1, 1'b1, 1'b0);
    check(crc === 16'hFFFF, "init priority: en=1 bit=0 reloads, no shift");
    cov_init = cov_init + 1;
    cycle(1'b1, 1'b0, 1'b1);
    check(crc === 16'hFFFF, "init priority: en=0 reloads");
    cov_init = cov_init + 1;
    // Hold at INIT: crc_en==0, crc_init==0, crc_bit toggling every cycle.
    for (k = 0; k < 8; k = k + 1) begin
      cycle(1'b0, 1'b0, k[0]);
      check(crc === 16'hFFFF, "hold: crc constant at INIT");
      cov_hold = cov_hold + 1;
    end
    // Move to a non-trivial state, then hold again with toggling crc_bit.
    shift_bits({5'b10110, 69'd0}, 5);
    h = crc;
    check(h !== 16'hFFFF, "hold prep: state left INIT");
    for (k = 0; k < 8; k = k + 1) begin
      cycle(1'b0, 1'b0, ~k[0]);
      check(crc === h, "hold: crc constant at non-trivial state");
      cov_hold = cov_hold + 1;
    end

    // ---- Phase 3: exact 58-bit payload patterns (requirement 4) -----------
    for (k = 0; k < 58; k = k + 1) begin
      alt_a[k] = k[0];    // bit 57 = 1 -> MSB-first 1010...
      alt_b[k] = ~k[0];   // bit 57 = 0 -> MSB-first 0101...
    end
    run58(58'd0);
    run58({58{1'b1}});
    run58(alt_a);
    run58(alt_b);
    for (k = 0; k < 58; k = k + 1)
      run58(58'd1 << k);

    // ---- Phase 4: mid-stream abort + immediate restart (requirement 5) ----
    cycle(1'b1, 1'b0, 1'b0);
    v74 = {{58{1'b1}}, 16'd0};
    shift_bits(v74, 20);
    check(crc === golden(v74, 20), "abort prep: 20-bit prefix vs golden");
    check(crc !== 16'hFFFF, "abort prep: state left INIT");
    // Abort mid-frame with crc_en==1 and a bit that would otherwise shift.
    cycle(1'b1, 1'b1, 1'b1);
    check(crc === 16'hFFFF, "abort: mid-frame crc_init reloads INIT");
    cov_abort = cov_abort + 1;
    // Restart immediately: the very next cycle shifts the new payload's MSB,
    // no idle cycle in between.
    shift_bits({alt_a, 16'd0}, 58);
    check(crc === golden({alt_a, 16'd0}, 58),
          "abort: immediate restart vs golden");

    // ---- Phase 5: 74-bit residue property (requirement 6) -----------------
    for (n = 0; n < 4; n = n + 1) begin
      case (n)
        0: p58 = 58'd0;
        1: p58 = {58{1'b1}};
        2: p58 = alt_a;
        default: p58 = 58'h123456789ABCDE;
      endcase
      cycle(1'b1, 1'b0, 1'b0);
      shift_bits({p58, 16'd0}, 58);
      c = crc;
      check(c === golden({p58, 16'd0}, 58), "residue: payload crc vs golden");
      shift_bits({c, 58'd0}, 16);
      check(crc === 16'h0000, "residue: payload+CRC leaves crc == 0");
      check(golden({p58, c}, 74) === 16'h0000,
            "residue: 74-bit golden is zero");
      cov_residue = cov_residue + 1;
    end

    // ---- Phase 6: deterministic pseudo-random sweep (requirement 7) -------
    // Pre-pass with the same seed computes the exact expected stall count.
    // Every 16th frame is forced stall-free so both stall and no-stall
    // schedules are provably covered.
    rng = 32'h0056_5EED;
    exp_stall = 0;
    exp_nostall = 0;
    for (n = 0; n < SWEEP_N; n = n + 1) begin
      r1 = nextr();
      r2 = nextr();
      vs = 0;
      if (n % 16 != 0)
        for (k = 0; k < 58; k = k + 1) begin
          s = nextr();
          vs = vs + (s % 4);
        end
      exp_stall = exp_stall + vs;
      if (vs == 0) exp_nostall = exp_nostall + 1;
    end
    check(exp_stall > 0, "sweep pre-pass: stalls scheduled");
    check(exp_nostall == SWEEP_N / 16, "sweep pre-pass: stall-free frames");

    rng = 32'h0056_5EED;
    for (n = 0; n < SWEEP_N; n = n + 1) begin
      r1 = nextr();
      r2 = nextr();
      p58 = {r1, r2[25:0]};
      v74 = {p58, 16'd0};
      cycle(1'b1, 1'b0, 1'b0);
      for (k = 73; k >= 16; k = k - 1) begin
        if (n % 16 != 0) begin
          s = nextr();
          sl = s % 4;
          for (j = 0; j < sl; j = j + 1) begin
            cycle(1'b0, 1'b0, s[2+j]);
            cov_stall = cov_stall + 1;
          end
        end
        cycle(1'b0, 1'b1, v74[k]);
      end
      check(crc === golden(v74, 58), "sweep: crc vs golden");
      cov_sweep = cov_sweep + 1;
      if (n % 16 == 0) cov_nostall = cov_nostall + 1;
    end

    // ---- Phase 7: mid-run reset priority and recovery ---------------------
    shift_bits({{58{1'b1}}, 16'd0}, 10);
    check(crc !== 16'hFFFF, "reset prep: state left INIT");
    @(negedge clk);
    rst_n = 1'b0; crc_init = 1'b1; crc_en = 1'b1; crc_bit = 1'b1;
    @(posedge clk); #1;
    check(crc === 16'hFFFF, "reset: rst_n wins over crc_init/crc_en");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1; crc_init = 1'b0; crc_en = 1'b0;
    // A payload may start immediately after reset (RTL ASSUMPTION A8).
    shift_bits({alt_b, 16'd0}, 58);
    check(crc === golden({alt_b, 16'd0}, 58),
          "reset recovery: immediate payload vs golden");

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset    == 2,             "coverage: reset events");
    check(cov_check    == 1,             "coverage: check-value frames");
    check(cov_init     == 3,             "coverage: init priority events");
    check(cov_hold     == 16,            "coverage: held cycles");
    check(cov_patterns == 62,            "coverage: fixed pattern frames");
    check(cov_abort    == 1,             "coverage: abort/restart frames");
    check(cov_residue  == 4,             "coverage: residue frames");
    check(cov_sweep    == SWEEP_N,       "coverage: sweep frame count");
    check(cov_stall    == exp_stall,     "coverage: stall cycles match schedule");
    check(cov_nostall  == SWEEP_N / 16,  "coverage: stall-free sweep frames");

    $display("COVERAGE: reset=2 check=1 init=3 hold=16 patterns=62 abort=1 residue=4 sweep=%0d",
             cov_sweep);
    $display("COVERAGE: stall=%0d nostall=%0d", cov_stall, cov_nostall);
    $display("PASS: tb_ctrl_crc16_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
