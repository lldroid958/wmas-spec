// =============================================================================
// tb_phy_qam_interleave.sv -- Standalone self-checking TB for:
//   * rtl/phy_qam_mod.sv       (QPSK / 16-QAM / 64-QAM Gray mapper)
//   * rtl/phy_qam_demap_llr.sv (channel-weighted max-log soft-LLR demapper,
//                               tested at LLR_W=8 default and LLR_W=3 Viterbi)
//   * rtl/phy_interleaver.sv   (block/frequency interleaver + deinterleaver,
//                               tested at DATA_W=1 hard bits and DATA_W=8 LLRs)
//
// Checks:
//   1. Reset recovery & zero X/Z propagation on all outputs (startup + mid-op
//      during ST_LOAD and stalled ST_DRAIN, plus continuous X-monitor).
//   2. Gray-code adjacency (Hamming dist == 1), unit-energy sanity, exact
//      round-trip over all 4/16/64 constellation points under identity,
//      rotated, and attenuated complex channels, reserved mode_sel=3, and
//      unused upper LLR/hard bit masking.
//   3. Exact LLR values at |h|=1, odd/even axis symmetry, monotonicity across
//      rx_i in [-20000..+20000], |h|^2 channel-weight scaling, h=0 erasure,
//      gain_shift scaling without saturation wrap, extreme (-32768) corner,
//      and LLR_W=3 symmetric [-3, +3] operation.
//   4. Interleaver bijection vs independent math pi(k), all 4 modes
//      (512, 640, 250, 160), round-trip exactness with in_valid gaps and
//      out_ready backpressure, mid-block mode_sel/deinterleave stability,
//      and 4-SC cluster-erasure spreading (zero adjacent erased bits).
//   5. Full TX->RX chain: bits -> interleave(1b) -> mod -> rotated channel ->
//      demap(8b) -> deinterleave(8b) -> hard bits == original bits across
//      all 4 block modes (DL 10p R=3/4, DL 8p R=2/3, UL 6m R=3/4, DL ctrl).
//
// Strictly Icarus Verilog 12.0 (-g2012 -Wall) compatible.
// # ASSUMPTION: 10 ns clock period, 20 ms sim watchdog; local constants match
//   RTL defaults and spec/sections/b-phy.adoc Sec 5.1, 6.1, 8, 9.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_phy_qam_interleave;

  reg clk   = 1'b0;
  reg rst_n = 1'b0;
  always #5 clk = ~clk;

  // ---- DUT 1: QAM mapper ---------------------------------------------------
  reg         mod_in_valid = 1'b0;
  reg  [1:0]  mod_sel      = 2'd0;
  reg  [5:0]  mod_bits     = 6'd0;
  wire        mod_out_valid;
  wire [1:0]  mod_sel_out;
  wire signed [15:0] mod_i, mod_q;

  phy_qam_mod u_mod (
      .clk         (clk),
      .rst_n       (rst_n),
      .in_valid    (mod_in_valid),
      .mod_sel     (mod_sel),
      .sym_bits    (mod_bits),
      .out_valid   (mod_out_valid),
      .mod_sel_out (mod_sel_out),
      .out_i       (mod_i),
      .out_q       (mod_q)
  );

  // ---- DUT 2: Soft-LLR demapper (LLR_W=8, default LLR_SHIFT=23) ------------
  reg         dm_in_valid = 1'b0;
  reg  [1:0]  dm_mod_sel  = 2'd0;
  reg  [2:0]  dm_gshift   = 3'd0;
  reg  signed [15:0] dm_rx_i = 16'sd0;
  reg  signed [15:0] dm_rx_q = 16'sd0;
  reg  signed [15:0] dm_h_i  = 16'sd16384;
  reg  signed [15:0] dm_h_q  = 16'sd0;
  wire        dm_out_valid;
  wire [1:0]  dm_mod_out;
  wire [5:0]  dm_hard;
  wire [47:0] dm_llr;

  phy_qam_demap_llr #(
      .LLR_W     (8),
      .LLR_SHIFT (23)
  ) u_demap8 (
      .clk         (clk),
      .rst_n       (rst_n),
      .in_valid    (dm_in_valid),
      .mod_sel     (dm_mod_sel),
      .gain_shift  (dm_gshift),
      .rx_i        (dm_rx_i),
      .rx_q        (dm_rx_q),
      .h_i         (dm_h_i),
      .h_q         (dm_h_q),
      .out_valid   (dm_out_valid),
      .mod_sel_out (dm_mod_out),
      .hard_bits   (dm_hard),
      .llr_vec     (dm_llr)
  );

  // ---- DUT 3: 3-bit Viterbi LLR demapper (b-phy.adoc Sec 8) ----------------
  reg  [2:0]  dm3_gshift = 3'd0;
  wire        dm3_out_valid;
  wire [1:0]  dm3_mod_out;
  wire [5:0]  dm3_hard;
  wire [17:0] dm3_llr;

  phy_qam_demap_llr #(
      .LLR_W     (3),
      .LLR_SHIFT (28)
  ) u_demap3 (
      .clk         (clk),
      .rst_n       (rst_n),
      .in_valid    (dm_in_valid),
      .mod_sel     (dm_mod_sel),
      .gain_shift  (dm3_gshift),
      .rx_i        (dm_rx_i),
      .rx_q        (dm_rx_q),
      .h_i         (dm_h_i),
      .h_q         (dm_h_q),
      .out_valid   (dm3_out_valid),
      .mod_sel_out (dm3_mod_out),
      .hard_bits   (dm3_hard),
      .llr_vec     (dm3_llr)
  );

  // ---- DUT 4: Interleaver / Deinterleaver (DATA_W=8) -----------------------
  reg        il8_start    = 1'b0;
  reg  [1:0] il8_mode     = 2'd0;
  reg        il8_deint    = 1'b0;
  reg        il8_in_valid = 1'b0;
  wire       il8_in_ready;
  reg  [7:0] il8_in_data  = 8'd0;
  wire       il8_out_valid;
  reg        il8_out_ready = 1'b1;
  wire [7:0] il8_out_data;
  wire       il8_out_last;
  wire [9:0] il8_out_idx;
  wire       il8_busy;
  wire       il8_done;

  phy_interleaver #(.DATA_W(8)) u_il8 (
      .clk          (clk),
      .rst_n        (rst_n),
      .start        (il8_start),
      .mode_sel     (il8_mode),
      .deinterleave (il8_deint),
      .in_valid     (il8_in_valid),
      .in_ready     (il8_in_ready),
      .in_data      (il8_in_data),
      .out_valid    (il8_out_valid),
      .out_ready    (il8_out_ready),
      .out_data     (il8_out_data),
      .out_last     (il8_out_last),
      .out_idx      (il8_out_idx),
      .busy         (il8_busy),
      .block_done   (il8_done)
  );

  // ---- DUT 5: 1-bit TX interleaver (DATA_W=1) ------------------------------
  reg        il1_start     = 1'b0;
  reg  [1:0] il1_mode      = 2'd0;
  reg        il1_deint     = 1'b0;
  reg        il1_in_valid  = 1'b0;
  wire       il1_in_ready;
  reg        il1_in_data   = 1'b0;
  wire       il1_out_valid;
  reg        il1_out_ready = 1'b1;
  wire       il1_out_data;
  wire       il1_out_last;
  wire [9:0] il1_out_idx;
  wire       il1_busy;
  wire       il1_done;

  phy_interleaver #(.DATA_W(1)) u_il1 (
      .clk          (clk),
      .rst_n        (rst_n),
      .start        (il1_start),
      .mode_sel     (il1_mode),
      .deinterleave (il1_deint),
      .in_valid     (il1_in_valid),
      .in_ready     (il1_in_ready),
      .in_data      (il1_in_data),
      .out_valid    (il1_out_valid),
      .out_ready    (il1_out_ready),
      .out_data     (il1_out_data),
      .out_last     (il1_out_last),
      .out_idx      (il1_out_idx),
      .busy         (il1_busy),
      .block_done   (il1_done)
  );

  // ---- Continuous X/Z output monitor (active after first reset edge) -------
  reg xmon_en = 1'b0;
  integer x_checks = 0;

  always @(negedge clk) begin
    if (xmon_en) begin
      x_checks = x_checks + 1;
      if ((^mod_out_valid === 1'bx) || (^mod_sel_out === 1'bx) ||
          (^mod_i === 1'bx) || (^mod_q === 1'bx) ||
          (^dm_out_valid === 1'bx) || (^dm_mod_out === 1'bx) ||
          (^dm_hard === 1'bx) || (^dm_llr === 1'bx) ||
          (^dm3_out_valid === 1'bx) || (^dm3_mod_out === 1'bx) ||
          (^dm3_hard === 1'bx) || (^dm3_llr === 1'bx) ||
          (^il8_in_ready === 1'bx) || (^il8_out_valid === 1'bx) ||
          (^il8_out_data === 1'bx) || (^il8_out_last === 1'bx) ||
          (^il8_out_idx === 1'bx) || (^il8_busy === 1'bx) ||
          (^il8_done === 1'bx) ||
          (^il1_in_ready === 1'bx) || (^il1_out_valid === 1'bx) ||
          (^il1_out_data === 1'bx) || (^il1_out_last === 1'bx) ||
          (^il1_out_idx === 1'bx) || (^il1_busy === 1'bx) ||
          (^il1_done === 1'bx)) begin
        $fatal(1, "FAIL at %0t: X/Z detected on DUT output (mod=%b/%b/%h/%h dm8=%b/%b/%b/%h dm3=%b/%b/%b/%h il8=%b/%b/%h/%b/%h/%b/%b il1=%b/%b/%b/%b/%h/%b/%b)",
               $time, mod_out_valid, mod_sel_out, mod_i, mod_q,
               dm_out_valid, dm_mod_out, dm_hard, dm_llr,
               dm3_out_valid, dm3_mod_out, dm3_hard, dm3_llr,
               il8_in_ready, il8_out_valid, il8_out_data, il8_out_last,
               il8_out_idx, il8_busy, il8_done,
               il1_in_ready, il1_out_valid, il1_out_data, il1_out_last,
               il1_out_idx, il1_busy, il1_done);
      end
    end
  end

  // Watchdog (20 ms sim time)
  initial begin
    #20000000;
    $fatal(1, "FAIL: watchdog timeout");
  end

  // ---- Helpers -------------------------------------------------------------
  task automatic check(input bit cond, input [511:0] msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %0s", $time, msg);
    end
  endtask

  function automatic integer iabs(input integer v);
    begin
      iabs = (v < 0) ? -v : v;
    end
  endfunction

  function automatic integer llr8_lane(input [47:0] vec, input integer idx);
    reg signed [7:0] s;
    begin
      s = vec[idx*8 +: 8];
      llr8_lane = s;
    end
  endfunction

  function automatic integer llr3_lane(input [17:0] vec, input integer idx);
    reg signed [2:0] s;
    begin
      s = vec[idx*3 +: 3];
      llr3_lane = s;
    end
  endfunction

  function automatic integer popcnt(input integer x);
    integer c, v;
    begin
      c = 0; v = x;
      while (v != 0) begin
        c = c + (v & 1);
        v = v >> 1;
      end
      popcnt = c;
    end
  endfunction

  // Independent mathematical interleaver permutation (no stepper mirror)
  function automatic integer mode_len(input integer m);
    begin
      case (m)
        0:       mode_len = 512;
        1:       mode_len = 640;
        2:       mode_len = 250;
        default: mode_len = 160;
      endcase
    end
  endfunction

  function automatic integer mode_rows(input integer m);
    begin
      mode_rows = (m < 2) ? 4 : 2;
    end
  endfunction

  function automatic integer mode_cols(input integer m);
    begin
      case (m)
        0:       mode_cols = 128;
        1:       mode_cols = 160;
        2:       mode_cols = 125;
        default: mode_cols = 80;
      endcase
    end
  endfunction

  function automatic integer math_pi(input integer k, input integer m);
    integer r, c, r_cnt, c_cnt, c_out, r_out;
    begin
      r_cnt = mode_rows(m);
      c_cnt = mode_cols(m);
      r = k / c_cnt;
      c = k % c_cnt;
      c_out = (c * 33) % c_cnt;
      r_out = (r + c) % r_cnt;
      math_pi = c_out * r_cnt + r_out;
    end
  endfunction

  // Complex multiply in Q2.14: y = round(H * x / 16384)
  task automatic apply_channel(
      input  integer xi, input integer xq,
      input  integer hi, input integer hq,
      output integer yi, output integer yq
  );
    integer ri, rq;
    begin
      ri = hi * xi - hq * xq;
      rq = hi * xq + hq * xi;
      yi = (ri >= 0) ? ((ri + 8192) / 16384) : -((-ri + 8192) / 16384);
      yq = (rq >= 0) ? ((rq + 8192) / 16384) : -((-rq + 8192) / 16384);
    end
  endtask

  task automatic step_reset(input integer cycles);
    integer ci;
    begin
      rst_n         = 1'b0;
      mod_in_valid  = 1'b0;
      dm_in_valid   = 1'b0;
      il8_start     = 1'b0;
      il8_in_valid  = 1'b0;
      il8_out_ready = 1'b1;
      il1_start     = 1'b0;
      il1_in_valid  = 1'b0;
      il1_out_ready = 1'b1;
      for (ci = 0; ci < cycles; ci = ci + 1)
        @(posedge clk);
      #1;
      check(mod_out_valid === 1'b0 && mod_sel_out === 2'd0 &&
            mod_i === 16'sd0 && mod_q === 16'sd0, "reset: mod outputs");
      check(dm_out_valid === 1'b0 && dm_mod_out === 2'd0 &&
            dm_hard === 6'd0 && dm_llr === 48'd0, "reset: demap8 outputs");
      check(dm3_out_valid === 1'b0 && dm3_mod_out === 2'd0 &&
            dm3_hard === 6'd0 && dm3_llr === 18'd0, "reset: demap3 outputs");
      check(il8_busy === 1'b0 && il8_in_ready === 1'b0 &&
            il8_out_valid === 1'b0 && il8_out_data === 8'd0 &&
            il8_out_last === 1'b0 && il8_out_idx === 10'd0 &&
            il8_done === 1'b0, "reset: il8 outputs");
      check(il1_busy === 1'b0 && il1_in_ready === 1'b0 &&
            il1_out_valid === 1'b0 && il1_out_data === 1'b0 &&
            il1_out_last === 1'b0 && il1_out_idx === 10'd0 &&
            il1_done === 1'b0, "reset: il1 outputs");
      @(negedge clk);
      rst_n = 1'b1;
    end
  endtask

  task automatic run_mod_demap(
      input  integer m,
      input  integer bits,
      input  integer hi,
      input  integer hq,
      input  integer gs,
      output integer xi,
      output integer xq,
      output integer yi,
      output integer yq,
      output integer hard8,
      output [47:0]  llr8,
      output integer hard3,
      output [17:0]  llr3
  );
    begin
      @(negedge clk);
      mod_in_valid = 1'b1;
      mod_sel      = m[1:0];
      mod_bits     = bits[5:0];
      @(posedge clk);
      #1;
      check(mod_out_valid === 1'b1, "mod out_valid");
      check(mod_sel_out === m[1:0], "mod mod_sel_out");
      xi = $signed(mod_i);
      xq = $signed(mod_q);
      apply_channel(xi, xq, hi, hq, yi, yq);

      @(negedge clk);
      mod_in_valid = 1'b0;
      dm_in_valid  = 1'b1;
      dm_mod_sel   = m[1:0];
      dm_gshift    = gs[2:0];
      dm3_gshift   = (gs == 0) ? ((m == 0) ? 3'd0 : ((m == 1) ? 3'd3 : 3'd5)) : gs[2:0];
      dm_rx_i      = yi[15:0];
      dm_rx_q      = yq[15:0];
      dm_h_i       = hi[15:0];
      dm_h_q       = hq[15:0];
      @(posedge clk); // Stage 1 latch
      @(negedge clk);
      dm_in_valid  = 1'b0;
      @(posedge clk); // Stage 2 output latch
      #1;
      check(dm_out_valid === 1'b1, "demap8 out_valid");
      check(dm_mod_out === m[1:0], "demap8 mod_sel_out");
      check(dm3_out_valid === 1'b1, "demap3 out_valid");
      check(dm3_mod_out === m[1:0], "demap3 mod_sel_out");
      hard8 = dm_hard;
      llr8  = dm_llr;
      hard3 = dm3_hard;
      llr3  = dm3_llr;
    end
  endtask

  task automatic run_demap_raw(
      input  integer m,
      input  integer rxi,
      input  integer rxq,
      input  integer hi,
      input  integer hq,
      input  integer gs,
      output integer hard8,
      output [47:0]  llr8,
      output integer hard3,
      output [17:0]  llr3
  );
    begin
      @(negedge clk);
      dm_in_valid = 1'b1;
      dm_mod_sel  = m[1:0];
      dm_gshift   = gs[2:0];
      dm3_gshift  = gs[2:0];
      dm_rx_i     = rxi[15:0];
      dm_rx_q     = rxq[15:0];
      dm_h_i      = hi[15:0];
      dm_h_q      = hq[15:0];
      @(posedge clk);
      @(negedge clk);
      dm_in_valid = 1'b0;
      @(posedge clk);
      #1;
      check(dm_out_valid === 1'b1, "raw demap8 out_valid");
      check(dm3_out_valid === 1'b1, "raw demap3 out_valid");
      hard8 = dm_hard;
      llr8  = dm_llr;
      hard3 = dm3_hard;
      llr3  = dm3_llr;
    end
  endtask

  // Buffers for interleaver sweeps
  reg [7:0] il_in_buf  [0:639];
  reg [7:0] il_mid_buf [0:639];
  reg [7:0] il_out_buf [0:639];
  reg       tx_bits    [0:639];
  reg       tx_int     [0:639];
  reg [7:0] rx_int_llr [0:639];
  reg [7:0] rx_dec_llr [0:639];
  reg       seen_perm  [0:639];
  integer   erased_pos [0:639];

  // Clean race-free il8 block runner (captures at negedge right before edge)
  task automatic exec_il8(
      input integer m,
      input integer deint,
      input integer use_stalls,
      input integer src_sel,
      input integer dst_sel,
      input integer toggle_mid
  );
    integer n, idx, out_n, cyc;
    reg [7:0] cap_d;
    reg       cap_v, cap_l, cap_r;
    reg [9:0] cap_i;
    reg       saw_done;
    begin
      n = mode_len(m);
      @(negedge clk);
      il8_mode      = m[1:0];
      il8_deint     = deint[0];
      il8_start     = 1'b1;
      il8_in_valid  = 1'b0;
      il8_out_ready = 1'b1;
      @(posedge clk);
      @(negedge clk);
      il8_start = 1'b0;
      if (toggle_mid) begin
        il8_mode  = m[1:0] ^ 2'd3;
        il8_deint = ~deint[0];
      end
      check(il8_busy === 1'b1 && il8_in_ready === 1'b1, "exec_il8 ST_LOAD");

      idx = 0;
      cyc = 0;
      while (idx < n) begin
        @(negedge clk);
        if (use_stalls && ((cyc % 5) == 2)) begin
          il8_in_valid = 1'b0;
          il8_in_data  = 8'h5A;
        end else begin
          il8_in_valid = 1'b1;
          if (src_sel == 0)      il8_in_data = il_in_buf[idx];
          else if (src_sel == 1) il8_in_data = il_mid_buf[idx];
          else                   il8_in_data = rx_int_llr[idx];
        end
        cap_v = il8_in_valid;
        cap_r = il8_in_ready;
        @(posedge clk);
        if (cap_v && cap_r)
          idx = idx + 1;
        cyc = cyc + 1;
      end
      @(negedge clk);
      il8_in_valid = 1'b0;

      out_n    = 0;
      cyc      = 0;
      saw_done = 1'b0;
      while (out_n < n) begin
        @(negedge clk);
        if (use_stalls && ((cyc % 4) == 1))
          il8_out_ready = 1'b0;
        else
          il8_out_ready = 1'b1;
        cap_v = il8_out_valid;
        cap_r = il8_out_ready;
        cap_d = il8_out_data;
        cap_l = il8_out_last;
        cap_i = il8_out_idx;
        if (cap_v && cap_r) begin
          check(cap_i == out_n[9:0], "exec_il8 out_idx sequence");
          check(cap_l === (out_n == (n - 1)), "exec_il8 out_last");
          if (dst_sel == 0)      il_mid_buf[out_n] = cap_d;
          else if (dst_sel == 1) il_out_buf[out_n] = cap_d;
          else                   rx_dec_llr[out_n] = cap_d;
          out_n = out_n + 1;
        end
        @(posedge clk);
        #1;
        if (il8_done) saw_done = 1'b1;
        cyc = cyc + 1;
      end
      check(saw_done === 1'b1, "exec_il8 block_done pulsed");
      check(il8_busy === 1'b0, "exec_il8 returned to IDLE");
    end
  endtask

  task automatic exec_il1(input integer m, input integer deint);
    integer n, idx, out_n;
    reg cap_v, cap_r, cap_d, cap_l;
    reg [9:0] cap_i;
    reg saw_done;
    begin
      n = mode_len(m);
      @(negedge clk);
      il1_mode      = m[1:0];
      il1_deint     = deint[0];
      il1_start     = 1'b1;
      il1_in_valid  = 1'b0;
      il1_out_ready = 1'b1;
      @(posedge clk);
      @(negedge clk);
      il1_start = 1'b0;
      check(il1_busy === 1'b1 && il1_in_ready === 1'b1, "exec_il1 ST_LOAD");
      idx = 0;
      while (idx < n) begin
        @(negedge clk);
        il1_in_valid = 1'b1;
        il1_in_data  = tx_bits[idx];
        cap_v = il1_in_valid;
        cap_r = il1_in_ready;
        @(posedge clk);
        if (cap_v && cap_r)
          idx = idx + 1;
      end
      @(negedge clk);
      il1_in_valid = 1'b0;
      out_n    = 0;
      saw_done = 1'b0;
      while (out_n < n) begin
        @(negedge clk);
        il1_out_ready = 1'b1;
        cap_v = il1_out_valid;
        cap_r = il1_out_ready;
        cap_d = il1_out_data;
        cap_l = il1_out_last;
        cap_i = il1_out_idx;
        if (cap_v && cap_r) begin
          check(cap_i == out_n[9:0], "exec_il1 out_idx");
          check(cap_l === (out_n == (n - 1)), "exec_il1 out_last");
          tx_int[out_n] = cap_d;
          out_n = out_n + 1;
        end
        @(posedge clk);
        #1;
        if (il1_done) saw_done = 1'b1;
      end
      check(saw_done === 1'b1 && il1_busy === 1'b0, "exec_il1 done");
    end
  endtask

  // Coverage counters
  integer cov_const_pts   = 0;
  integer cov_roundtrip   = 0;
  integer cov_mono_pts    = 0;
  integer cov_hscale_pts  = 0;
  integer cov_il_modes    = 0;
  integer cov_chain_bits  = 0;
  integer cov_reset_recs  = 0;

  // Test variables
  integer m, b, c, n, k, j, bpc, bps, hi, hq, xi, xq, yi, yq;
  integer hard8, hard3, prev_l, cur_l, neg_l, l0, l1, l2;
  integer sym_val, er_cnt, min_gap, prev_e, nsym, rx_s, sc, g_i;
  integer lv_i [0:7];
  integer gc_i [0:7];
  integer llr_at_h [0:5];
  reg [47:0] llr8;
  reg [17:0] llr3;
  integer l_pos_s, l_neg_s, prev_abs, cur_abs;
  integer e_sum;
  integer n_pts;
  reg [7:0] llr_b_tmp;
  integer ch_hi [0:3];
  integer ch_hq [0:3];
  integer h_mag [0:5];

  initial begin
    // Channel bank: identity, +53deg rotated |h|=1, rotated |h|=0.5, +127deg |h|=1
    ch_hi[0] = 16384;  ch_hq[0] = 0;
    ch_hi[1] = 9830;   ch_hq[1] = 13107;
    ch_hi[2] = 4915;   ch_hq[2] = 6554;
    ch_hi[3] = -13107; ch_hq[3] = 9830;

    // Magnitude sweep: 0.0, 0.25, 0.5, 0.75, 1.0, 1.25
    h_mag[0] = 0;
    h_mag[1] = 4096;
    h_mag[2] = 8192;
    h_mag[3] = 12288;
    h_mag[4] = 16384;
    h_mag[5] = 20480;

    // ---- 1. Initial reset & enable X-monitor --------------------------------
    step_reset(4);
    xmon_en = 1'b1;
    cov_reset_recs = cov_reset_recs + 1;

    // ---- 2. Exhaustive QAM Gray checks & multi-channel round-trips ----------
    for (m = 0; m < 3; m = m + 1) begin
      bpc  = (m == 0) ? 2 : ((m == 1) ? 4 : 6);
      n_pts = 1 << bpc;
      e_sum = 0;
      for (b = 0; b < n_pts; b = b + 1) begin
        for (c = 0; c < 4; c = c + 1) begin
          run_mod_demap(m, b, ch_hi[c], ch_hq[c], 0,
                        xi, xq, yi, yq, hard8, llr8, hard3, llr3);
          check(hard8 == b, "QAM hard8 round-trip mismatch");
          check(hard3 == b, "QAM hard3 round-trip mismatch");
          // Unused upper bit lanes must be zero
          for (k = bpc; k < 6; k = k + 1) begin
            check(llr8_lane(llr8, k) == 0, "unused llr8 lane non-zero");
            check(llr3_lane(llr3, k) == 0, "unused llr3 lane non-zero");
          end
          // Every active LLR sign must match bit value (pos=>0, neg=>1)
          for (k = 0; k < bpc; k = k + 1) begin
            cur_l = llr8_lane(llr8, k);
            if (((b >> k) & 1) == 0)
              check(cur_l > 0, "LLR sign wrong for bit 0");
            else
              check(cur_l < 0, "LLR sign wrong for bit 1");
            // Check 3-bit demapper within symmetric [-3, +3]
            l0 = llr3_lane(llr3, k);
            check(l0 >= -3 && l0 <= 3, "llr3 outside symmetric [-3,+3]");
          end
          if (c == 0) begin
            // Check average energy and record exact unit-channel LLRs
            e_sum = e_sum + (xi * xi + xq * xq) / 16384;
            if (m == 0) begin
              check(iabs(xi) == 11585 && iabs(xq) == 11585, "QPSK level");
              check(iabs(llr8_lane(llr8, 1)) == 64 &&
                    iabs(llr8_lane(llr8, 0)) == 64, "QPSK exact LLR=+-64");
              check(iabs(llr3_lane(llr3, 1)) == 2 &&
                    iabs(llr3_lane(llr3, 0)) == 2, "QPSK exact LLR3=+-2");
            end else if (m == 1) begin
              check((iabs(xi) == 5181 || iabs(xi) == 15543) &&
                    (iabs(xq) == 5181 || iabs(xq) == 15543), "16-QAM level");
              check(iabs(llr8_lane(llr8, 3)) ==
                    ((iabs(xi) == 15543) ? 51 : 13), "16-QAM I MSB LLR");
              check(iabs(llr8_lane(llr8, 2)) == 13, "16-QAM I LSB LLR");
            end else begin
              check((iabs(xi) == 2528 || iabs(xi) == 7584 ||
                     iabs(xi) == 12640 || iabs(xi) == 17696) &&
                    (iabs(xq) == 2528 || iabs(xq) == 7584 ||
                     iabs(xq) == 12640 || iabs(xq) == 17696),
                    "64-QAM level");
              if (iabs(xi) == 17696)
                check(iabs(llr8_lane(llr8, 5)) == 49, "64-QAM +7d MSB LLR");
              else if (iabs(xi) == 12640)
                check(iabs(llr8_lane(llr8, 5)) == 27, "64-QAM +5d MSB LLR");
              else if (iabs(xi) == 7584)
                check(iabs(llr8_lane(llr8, 5)) == 12, "64-QAM +3d MSB LLR");
              else
                check(iabs(llr8_lane(llr8, 5)) == 3,  "64-QAM +1d MSB LLR");
            end
            cov_const_pts = cov_const_pts + 1;
          end
          cov_roundtrip = cov_roundtrip + 1;
        end
      end
      // Average symbol energy within 0.2% of 1.0 (16384 in Q2.14 units)
      check((e_sum / n_pts) >= 16350 && (e_sum / n_pts) <= 16410,
            "constellation average energy not ~1.0");
    end

    // Explicit Gray adjacency check on 1D PAM tables (adjacent codes popcnt==1)
    gc_i[0] = 3'b100; gc_i[1] = 3'b101; gc_i[2] = 3'b111; gc_i[3] = 3'b110;
    gc_i[4] = 3'b010; gc_i[5] = 3'b011; gc_i[6] = 3'b001; gc_i[7] = 3'b000;
    lv_i[0] = -17696; lv_i[1] = -12640; lv_i[2] = -7584; lv_i[3] = -2528;
    lv_i[4] =  2528;  lv_i[5] =  7584;  lv_i[6] =  12640; lv_i[7] = 17696;
    for (k = 0; k < 8; k = k + 1) begin
      @(negedge clk);
      mod_in_valid = 1'b1; mod_sel = 2'd2; mod_bits = {gc_i[k][2:0], 3'b010};
      @(posedge clk); #1;
      check($signed(mod_i) == lv_i[k], "64-QAM Gray ordering mismatch");
      if (k > 0)
        check(popcnt(gc_i[k] ^ gc_i[k-1]) == 1, "64-QAM not Gray adjacent");
    end
    @(negedge clk);
    mod_in_valid = 1'b0;

    // Reserved mod_sel = 2'd3 produces out_valid = 0 and zeroed outputs
    @(negedge clk);
    mod_in_valid = 1'b1; mod_sel = 2'd3; mod_bits = 6'h3F;
    dm_in_valid  = 1'b1; dm_mod_sel = 2'd3; dm_rx_i = 16'sd10000; dm_rx_q = -16'sd10000;
    @(posedge clk); #1;
    check(mod_out_valid === 1'b0 && mod_i === 16'sd0 && mod_q === 16'sd0,
          "reserved mod_sel on phy_qam_mod");
    @(negedge clk);
    mod_in_valid = 1'b0; dm_in_valid = 1'b0;
    @(posedge clk); #1;
    check(dm_out_valid === 1'b0 && dm_llr === 48'd0 && dm_hard === 6'd0 &&
          dm3_out_valid === 1'b0 && dm3_llr === 18'd0,
          "reserved mod_sel on phy_qam_demap_llr");

    // ---- 3. LLR sign/magnitude monotonicity, symmetry, |H|^2, erasure -------
    for (m = 0; m < 3; m = m + 1) begin
      k = (m == 0) ? 1 : ((m == 1) ? 3 : 5); // I-axis MSB index
      // Odd symmetry and monotonicity over rx_i in [-20000..+20000] step 1000
      prev_l = -1000;
      for (rx_s = -20000; rx_s <= 20000; rx_s = rx_s + 1000) begin
        run_demap_raw(m, rx_s, 0, 16384, 0, 0, hard8, llr8, hard3, llr3);
        cur_l = llr8_lane(llr8, k);
        check(cur_l >= prev_l, "MSB LLR not monotonic non-decreasing");
        check(cur_l >= -127 && cur_l <= 127, "LLR8 outside symmetric [-127,127]");
        if (rx_s == 0) check(cur_l == 0, "LLR(0) must be 0");
        if (rx_s > 0)  check(cur_l > 0,  "LLR(+rx) must be > 0");
        if (rx_s < 0)  check(cur_l < 0,  "LLR(-rx) must be < 0");
        // Verify exact odd symmetry with -rx_s
        run_demap_raw(m, -rx_s, 0, 16384, 0, 0, hard8, llr8, hard3, llr3);
        neg_l = llr8_lane(llr8, k);
        check(neg_l == -cur_l, "MSB LLR odd symmetry violated");
        // Check even symmetry on inner bits for 16-QAM and 64-QAM
        if (m == 1) begin
          l1 = llr8_lane(llr8, 2);
          run_demap_raw(m, rx_s, 0, 16384, 0, 0, hard8, llr8, hard3, llr3);
          check(llr8_lane(llr8, 2) == l1, "16-QAM LSB even symmetry violated");
        end else if (m == 2) begin
          l1 = llr8_lane(llr8, 4);
          l2 = llr8_lane(llr8, 3);
          run_demap_raw(m, rx_s, 0, 16384, 0, 0, hard8, llr8, hard3, llr3);
          check(llr8_lane(llr8, 4) == l1, "64-QAM mid even symmetry violated");
          check(llr8_lane(llr8, 3) == l2, "64-QAM bot even symmetry violated");
        end
        prev_l = cur_l;
        cov_mono_pts = cov_mono_pts + 1;
      end

      // Channel-weight |H|^2 scaling & exact h=0 erasure
      prev_abs = -1;
      for (c = 0; c < 6; c = c + 1) begin
        hi = h_mag[c];
        hq = 0;
        // Ideal symbol x = +d_q (all-positive inner point for m=0,1,2)
        if (m == 0)      begin xi = 11585; xq = 11585; end
        else if (m == 1) begin xi = 15543; xq = 15543; end
        else             begin xi = 17696; xq = 17696; end
        apply_channel(xi, xq, hi, hq, yi, yq);
        run_demap_raw(m, yi, yq, hi, hq, 0, hard8, llr8, hard3, llr3);
        cur_abs = iabs(llr8_lane(llr8, k));
        llr_at_h[c] = cur_abs;
        if (c == 0) begin
          check(llr8 == 48'd0 && llr3 == 18'd0, "h=0 erasure must yield zero LLR");
        end else begin
          check(cur_abs >= prev_abs, "|LLR| not monotonic with |H|");
        end
        prev_abs = cur_abs;
        cov_hscale_pts = cov_hscale_pts + 1;
      end
      // Verify ~4x scaling between |h|=0.5 (c=2) and |h|=1.0 (c=4)
      check(llr_at_h[4] >= 4 * llr_at_h[2] - 4 &&
            llr_at_h[4] <= 4 * llr_at_h[2] + 4, "|H|^2 quadratic scaling");
    end

    // gain_shift scaling and clean symmetric saturation (no wrap to -128)
    prev_abs = -1;
    for (g_i = 0; g_i < 7; g_i = g_i + 1) begin
      run_demap_raw(2, 2528, 2528, 16384, 0, g_i, hard8, llr8, hard3, llr3);
      l_pos_s = llr8_lane(llr8, 5);
      run_demap_raw(2, -2528, -2528, 16384, 0, g_i, hard8, llr8, hard3, llr3);
      l_neg_s = llr8_lane(llr8, 5);
      check(l_pos_s > 0 && l_neg_s == -l_pos_s, "gain_shift symmetry");
      check(l_pos_s >= prev_abs && l_pos_s <= 127, "gain_shift saturation");
      prev_abs = l_pos_s;
    end
    check(prev_abs == 127, "expected saturation at +127 for gshift=6");
    check(l_neg_s == -127, "expected symmetric saturation at -127 (not -128)");

    // Extreme signed corner (-32768, -32768) overflow check
    run_demap_raw(2, -32768, -32768, -32768, -32768, 7, hard8, llr8, hard3, llr3);
    for (k = 0; k < 6; k = k + 1) begin
      cur_l = llr8_lane(llr8, k);
      check(cur_l >= -127 && cur_l <= 127, "extreme corner LLR overflow");
    end

    // ---- 4. Interleaver bijection, round-trip, stalls, & erasure spread -----
    for (m = 0; m < 4; m = m + 1) begin
      n = mode_len(m);
      for (k = 0; k < n; k = k + 1) begin
        // Deterministic full-range byte payload
        il_in_buf[k]  = ((k * 73 + m * 29 + 11) & 8'hFF);
        seen_perm[k]  = 1'b0;
        erased_pos[k] = 0;
      end
      // Verify math_pi is a bijection and RTL forward matches it exactly
      exec_il8(m, 0, 1, 0, 0, 1); // with stalls & mid-block mode toggle
      for (k = 0; k < n; k = k + 1) begin
        j = math_pi(k, m);
        check(j >= 0 && j < n, "math_pi out of bounds");
        check(!seen_perm[j], "math_pi collision");
        seen_perm[j] = 1'b1;
        check(il_mid_buf[j] === il_in_buf[k], "il8 forward != math_pi");
      end
      // Round-trip deinterleave back to original sequence (with stalls + toggle)
      exec_il8(m, 1, 1, 1, 1, 1);
      for (k = 0; k < n; k = k + 1) begin
        check(il_out_buf[k] === il_in_buf[k], "il8 round-trip mismatch");
      end
      // Frequency-diversity check for DL modes: erase 4 consecutive SCs (16 bits)
      if (m < 2) begin
        er_cnt = 0;
        for (j = 28; j < 44; j = j + 1) begin
          // Find k with math_pi(k) == j
          for (k = 0; k < n; k = k + 1) begin
            if (math_pi(k, m) == j) begin
              erased_pos[k] = 1;
              er_cnt = er_cnt + 1;
            end
          end
        end
        check(er_cnt == 16, "cluster erasure count");
        prev_e  = -1000;
        min_gap = 1000;
        for (k = 0; k < n; k = k + 1) begin
          if (erased_pos[k] == 1) begin
            if (prev_e >= 0 && (k - prev_e) < min_gap)
              min_gap = k - prev_e;
            prev_e = k;
            erased_pos[k] = 0;
          end
        end
        check(min_gap >= 29, "DL 4-SC cluster erasure not well spread");
      end
      cov_il_modes = cov_il_modes + 1;
    end

    // ---- 5. End-to-end chain: bits -> il1 -> mod -> ch -> demap -> il8 ------
    for (m = 0; m < 4; m = m + 1) begin
      n   = mode_len(m);
      bps = (m < 2) ? 4 : 2;
      sc  = (m < 2) ? 1 : 0; // 16-QAM for DL data, QPSK for UL & DL ctrl
      nsym = n / bps;
      for (k = 0; k < n; k = k + 1)
        tx_bits[k] = ((k * 37 + k / 7 + m * 13 + 3) & 1);
      exec_il1(m, 0);
      for (j = 0; j < nsym; j = j + 1) begin
        sym_val = 0;
        for (k = 0; k < bps; k = k + 1)
          sym_val = (sym_val << 1) | tx_int[j * bps + k];
        run_mod_demap(sc, sym_val, ch_hi[1], ch_hq[1], 0,
                      xi, xq, yi, yq, hard8, llr8, hard3, llr3);
        check(hard8 == sym_val, "chain symbol hard8 mismatch");
        for (k = 0; k < bps; k = k + 1) begin
          llr_b_tmp = llr8[(bps - 1 - k) * 8 +: 8];
          rx_int_llr[j * bps + k] = llr_b_tmp;
        end
      end
      exec_il8(m, 1, 0, 2, 2, 0);
      for (k = 0; k < n; k = k + 1) begin
        llr_b_tmp = rx_dec_llr[k];
        // Bit 0 => positive LLR (MSB==0), Bit 1 => negative LLR (MSB==1)
        check(llr_b_tmp[7] === tx_bits[k], "end-to-end chain bit mismatch");
        check(llr_b_tmp != 8'd0, "end-to-end chain unexpected erasure");
        cov_chain_bits = cov_chain_bits + 1;
      end
    end

    // ---- 6. Mid-flight reset recovery (ST_LOAD and stalled ST_DRAIN) --------
    // 6a. Reset mid-ST_LOAD with active mapper & demapper traffic
    @(negedge clk);
    il8_mode = 2'd1; il8_deint = 1'b0; il8_start = 1'b1;
    mod_in_valid = 1'b1; mod_sel = 2'd2; mod_bits = 6'b101010;
    dm_in_valid  = 1'b1; dm_mod_sel = 2'd1; dm_rx_i = 16'sd15543; dm_rx_q = -16'sd5181;
    @(posedge clk);
    @(negedge clk);
    il8_start = 1'b0; il8_in_valid = 1'b1; il8_in_data = 8'h3C;
    repeat (10) @(posedge clk);
    step_reset(2);
    cov_reset_recs = cov_reset_recs + 1;

    // 6b. Reset mid-ST_DRAIN while out_ready == 0 stalled
    for (k = 0; k < 160; k = k + 1) il_in_buf[k] = k[7:0];
    @(negedge clk);
    il8_mode = 2'd3; il8_deint = 1'b0; il8_start = 1'b1; il8_out_ready = 1'b0;
    @(posedge clk);
    @(negedge clk);
    il8_start = 1'b0;
    for (k = 0; k < 160; k = k + 1) begin
      @(negedge clk);
      il8_in_valid = 1'b1;
      il8_in_data  = il_in_buf[k];
      @(posedge clk);
    end
    @(negedge clk);
    il8_in_valid = 1'b0;
    repeat (3) @(posedge clk); // wait inside ST_DRAIN stalled
    #1;
    check(il8_out_valid === 1'b1 && il8_busy === 1'b1, "stalled in ST_DRAIN");
    step_reset(2);
    cov_reset_recs = cov_reset_recs + 1;

    // Confirm clean round-trip immediately after reset recovery
    exec_il8(3, 0, 0, 0, 0, 0);
    exec_il8(3, 1, 0, 1, 1, 0);
    for (k = 0; k < 160; k = k + 1)
      check(il_out_buf[k] === il_in_buf[k], "post-reset round-trip mismatch");

    // ---- Coverage closure ---------------------------------------------------
    check(cov_const_pts  == 84,   "coverage: constellation pts (4+16+64)");
    check(cov_roundtrip  == 336,  "coverage: multi-channel round-trips");
    check(cov_mono_pts   == 123,  "coverage: monotonicity sweep pts (3x41)");
    check(cov_hscale_pts == 18,   "coverage: |H|^2 sweep pts (3x6)");
    check(cov_il_modes   == 4,    "coverage: interleaver modes");
    check(cov_chain_bits == 1562, "coverage: chain bits (512+640+250+160)");
    check(cov_reset_recs == 3,    "coverage: reset recoveries");
    check(x_checks > 0,           "coverage: X-monitor ran");

    $display("COVERAGE: const=%0d rt=%0d mono=%0d hscale=%0d",
             cov_const_pts, cov_roundtrip, cov_mono_pts, cov_hscale_pts);
    $display("COVERAGE: il_modes=%0d chain_bits=%0d reset_recs=%0d",
             cov_il_modes, cov_chain_bits, cov_reset_recs);
    $display("PASS: tb_phy_qam_interleave all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
