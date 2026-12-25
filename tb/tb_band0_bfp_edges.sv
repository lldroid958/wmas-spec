// tb/tb_band0_bfp_edges.sv
// =============================================================================
// Task 61 (M2 Band 0 stateless BFP codec, C §5.1 / C §8, M2-COD-2):
// band0_bfp_enc + band0_bfp_dec boundary, stall, reset and round-trip sweep.
// Standalone, self-checking, deterministic, Icarus (-g2012) compatible
// (all declarations precede use; no `return` inside tasks; unpacked array
// task ports use 2-state int arrays, no 2D row slices as port actuals).
//
// Checks:
//   P0  synchronous active-low rst_n clears enc eb_valid/eb_o/out_valid/
//       out_data/out_last and dec o_valid/o_xhat_flat; DITHER_EN=0 ready
//       immediately, DITHER_EN=1 gated until PRNG warm-up completes.
//   P1  PRNG gating: in_valid pulses before prng_ready are ignored; init
//       warm-up completes; in_ready follows prng_ready.
//   P2  exact exponent thresholds P(e)=(32767<<9)>>e vs P(e)+1 for all
//       e in 0..15, positive AND negative peaks (64 frames).
//   P3  GAP-4: -2^24 -> e_b=0 q=-32768 unclamped; +2^24-1 -> e_b=0 clamped
//       at +32767.
//   P4  multi-cycle in_valid idle gaps inside S_LOAD; in_valid=1 with
//       garbage in_data during S_PEAK..S_DRAIN ignored (in_ready==0);
//       exact latency eb_valid@+3, first out_valid@+5, out_last@+10 from
//       6th-sample accept (documented convention of tb_band0_bfp.sv).
//   P5  minimum frame period 15 cycles, 4 back-to-back frames.
//   P6  decoder: all e_b 0..15 x extreme codes {-32768,-1,0,+1,+32767},
//       exact 1-cycle latency, 1-cycle o_valid pulse, o_xhat_flat hold
//       while i_valid==0, 16-frame back-to-back 1-frame/cycle streaming,
//       exact Q25.6 raw = sext31(q) << (15-e_b).
//   P7  encoder->decoder round-trip (24 zero-dither frames), error bound
//       <= 1.0*2^(9-e_b), zero-dither unclamped <= 0.5*2^(9-e_b).
//   P8  DITHER_EN=1 stream_id 0 (Mid) and 4 (Side): 20 frames each vs an
//       inline xorshift32/TPDF model; prng_state_o lockstep after every
//       frame proves the PRNG free-runs and is never reseeded.
//   P9  PCM_BITS=14 (PMAX=8191, PMIN_MAG=8192): exact clamp and latency.
//   P10 mid-frame rst_n abort in S_LOAD and in S_QA, clean idle return,
//       PRNG re-init, next frame encodes and decodes cleanly.
//   CAP records for the Python cross-check against
//       reference/wmas_ref/band0_bfp.py + tpdf_prng.py (stdlib only).
//
// Expected-value independence: the inline encoder model selects e_b by the
// multiplication test (peak<<e) <= (PMAX<<9), a different expression than
// the RTL's threshold-shift loop; rounding/clamping use 64-bit arithmetic.
// The inline PRNG model re-derives seeds and xorshift32 draws; the Python
// harness re-checks every CAP frame against the actual reference modules.
// No params/*.yaml values are loaded; no fallbacks exist.
//
// Race-free: stimulus driven only at negedge, outputs sampled at
// posedge + 1 ns (post-NBA).  Latency convention matches tb_band0_bfp.sv:
// with t_accept = (cycle counter at the 6th-accept posedge) - 1, eb_valid
// is observed at t_accept+3, first out_valid at +5, out_last at +10.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 20 ms
// #   watchdog (deterministic schedule is ~0.2 ms), 200-cycle PRNG init
// #   bound, gap patterns, LCG constants 1664525/1013904223 and seed
// #   32'h0061_5EED are TB-local choices, not params/*.yaml values.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_band0_bfp_edges;

  // ---------------- clock / reset / cycle counter ----------------
  reg clk = 1'b0;
  reg rst_n = 1'b0;
  always #5 clk = ~clk;
  int cyc = 0;
  always @(posedge clk) cyc <= cyc + 1;

  // ---------------- DUT wiring ----------------
  reg         iv_z = 1'b0, iv_m = 1'b0, iv_s = 1'b0, iv_p = 1'b0;
  reg signed [24:0] id_z = 25'sd0, id_m = 25'sd0, id_s = 25'sd0, id_p = 25'sd0;
  reg         is_m = 1'b0, is_s = 1'b0;
  wire        rd_z, rd_m, rd_s, rd_p;
  wire        pr_m, pr_s;
  wire        ev_z, ev_m, ev_s, ev_p;
  wire [3:0]  eb_z, eb_m, eb_s, eb_p;
  wire        ov_z, ov_m, ov_s, ov_p;
  wire signed [15:0] od_z, od_m, od_s;
  wire signed [13:0] od_p;
  wire        ol_z, ol_m, ol_s, ol_p;
  wire [31:0] ps_m, ps_s;

  reg         dv = 1'b0, dv14 = 1'b0;
  reg  [3:0]  de = 4'd0, de14 = 4'd0;
  reg  [95:0] dq = 96'd0, dq14 = 96'd0;
  wire        ovd, ovd14;
  wire [185:0] ox, ox14;

  band0_bfp_enc #(.DITHER_EN(0)) u_z (
      .clk(clk), .rst_n(rst_n), .init_start(1'b0), .init_stream_id(32'd0),
      .prng_ready(), .in_valid(iv_z), .in_ready(rd_z), .in_data(id_z),
      .eb_valid(ev_z), .eb_o(eb_z), .out_valid(ov_z), .out_data(od_z),
      .out_last(ol_z), .prng_state_o());

  band0_bfp_enc #(.DITHER_EN(1)) u_m (
      .clk(clk), .rst_n(rst_n), .init_start(is_m), .init_stream_id(32'd0),
      .prng_ready(pr_m), .in_valid(iv_m), .in_ready(rd_m), .in_data(id_m),
      .eb_valid(ev_m), .eb_o(eb_m), .out_valid(ov_m), .out_data(od_m),
      .out_last(ol_m), .prng_state_o(ps_m));

  band0_bfp_enc #(.DITHER_EN(1)) u_s (
      .clk(clk), .rst_n(rst_n), .init_start(is_s), .init_stream_id(32'd4),
      .prng_ready(pr_s), .in_valid(iv_s), .in_ready(rd_s), .in_data(id_s),
      .eb_valid(ev_s), .eb_o(eb_s), .out_valid(ov_s), .out_data(od_s),
      .out_last(ol_s), .prng_state_o(ps_s));

  band0_bfp_enc #(.DITHER_EN(0), .PCM_BITS(14)) u_p (
      .clk(clk), .rst_n(rst_n), .init_start(1'b0), .init_stream_id(32'd0),
      .prng_ready(), .in_valid(iv_p), .in_ready(rd_p), .in_data(id_p),
      .eb_valid(ev_p), .eb_o(eb_p), .out_valid(ov_p), .out_data(od_p),
      .out_last(ol_p), .prng_state_o());

  band0_bfp_dec u_dec (
      .clk(clk), .rst_n(rst_n), .i_valid(dv), .i_e_b(de), .i_q_flat(dq),
      .o_valid(ovd), .o_xhat_flat(ox));

  band0_bfp_dec u_dec14 (
      .clk(clk), .rst_n(rst_n), .i_valid(dv14), .i_e_b(de14), .i_q_flat(dq14),
      .o_valid(ovd14), .o_xhat_flat(ox14));

  // ---------------- coverage counters ----------------
  int cov_reset   = 0;  // synchronous reset events checked
  int cov_gate    = 0;  // in_valid pulses ignored before prng_ready
  int cov_thr     = 0;  // exponent threshold frames (16 e x 2 signs x 2)
  int cov_gap4    = 0;  // GAP-4 +/-2^24 corner frames
  int cov_idle    = 0;  // injected S_LOAD idle cycles
  int cov_ignore  = 0;  // busy-cycle garbage in_valid cycles ignored
  int cov_lat     = 0;  // frames with exact 3/5/10 latency verified
  int cov_period  = 0;  // measured 15-cycle frame periods
  int cov_dec     = 0;  // decoder single-shot grid checks
  int cov_hold    = 0;  // o_xhat_flat hold cycles with i_valid==0
  int cov_stream  = 0;  // streamed 1-frame/cycle decoder frames
  int cov_rt      = 0;  // encoder->decoder round-trip frames
  int cov_dith    = 0;  // DITHER_EN=1 frames (both stream ids)
  int cov_p14     = 0;  // PCM_BITS=14 frames
  int cov_abort   = 0;  // mid-frame abort + recovery events
  int cov_reseed  = 0;  // PRNG (re-)init events
  int cov_cap     = 0;  // CAP records emitted

  // ---------------- helpers ----------------
  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.2 ms deterministic schedule.
  initial begin
    #20000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  function automatic int s31(input [185:0] f, input int n);
    reg [30:0] r;
    begin
      r = f[31*n +: 31];
      s31 = r[30] ? (int'(r) - 2147483648) : int'(r);
    end
  endfunction

  function automatic [95:0] pack_q(input int qs[6]);
    reg [95:0] f;
    int k;
    begin
      f = 96'd0;
      for (k = 0; k < 6; k = k + 1)
        f[16*k +: 16] = 16'(qs[k]);
      pack_q = f;
    end
  endfunction

  // ---------------- inline PRNG model (independent of RTL) ----------------
  function automatic int unsigned xs32(input int unsigned s);
    longint unsigned t;
    begin
      t = s;
      t = (t ^ (t << 13)) & 64'hFFFFFFFF;
      t = t ^ (t >> 17);
      t = (t ^ (t << 5)) & 64'hFFFFFFFF;
      xs32 = int'(t);
    end
  endfunction

  function automatic int unsigned seed_of(input int unsigned sid);
    longint unsigned z;
    begin
      z = (64'h12345678 + longint'(sid) * 64'h9E3779B9) & 64'hFFFFFFFF;
      z = z ^ (z >> 16);
      z = (z * 64'h85EBCA6B) & 64'hFFFFFFFF;
      z = z ^ (z >> 13);
      z = (z * 64'hC2B2AE35) & 64'hFFFFFFFF;
      z = z ^ (z >> 16);
      if (z == 0) z = 64'h9E3779B9;
      seed_of = int'(z);
    end
  endfunction

  int unsigned st_m = 0, st_s = 0;

  task automatic prng_init_model(input int unsigned sid, output int unsigned s);
    int w;
    begin
      s = seed_of(sid);
      for (w = 0; w < 16; w = w + 1) s = xs32(s);
    end
  endtask

  function automatic int tpdf_pair(input int unsigned s);
    int unsigned u1, u2;
    begin
      u1 = xs32(s);
      u2 = xs32(u1);
      tpdf_pair = int'(u1[31:16]) + int'(u2[31:16]) - 65536;
    end
  endfunction

  // ---------------- inline encoder model (multiplication-form exponent) ----
  task automatic model_encode(input int xv[6], input int d17[6],
                              input int pmax, input int pmin_mag,
                              output int e, output int q[6],
                              output int rs[6], output int clamped[6]);
    longint p, acc, mag, rnd;
    int k, a, e2, rr;
    begin
      p = 0;
      for (k = 0; k < 6; k = k + 1) begin
        a = (xv[k] < 0) ? -xv[k] : xv[k];
        if (a > p) p = a;
      end
      e = 0;
      for (e2 = 0; e2 <= 15; e2 = e2 + 1)
        if ((p << e2) <= (longint'(pmax) << 9)) e = e2;
      for (k = 0; k < 6; k = k + 1) begin
        acc = (longint'(xv[k]) << (e + 7)) + longint'(d17[k]);
        mag = (acc < 0) ? -acc : acc;
        rnd = (mag + 32768) >> 16;
        rr  = (acc < 0) ? -int'(rnd) : int'(rnd);
        rs[k] = rr;
        if (rr > pmax) begin
          q[k] = pmax; clamped[k] = 1;
        end else if (rr < -pmin_mag) begin
          q[k] = -pmin_mag; clamped[k] = 1;
        end else begin
          q[k] = rr; clamped[k] = 0;
        end
      end
    end
  endtask

  // ---------------- deterministic LCG for round-trip frames ----------------
  reg [31:0] lcg = 32'h0061_5EED;
  function automatic int unsigned nextr();
    begin
      lcg  = lcg * 32'd1664525 + 32'd1013904223;
      nextr = lcg;
    end
  endfunction

  // ---------------- per-config signal access ----------------
  task automatic drv(input int cfg, input bit v, input int x);
    begin
      case (cfg)
        0: begin iv_z = v; id_z = 25'(x); end
        1: begin iv_m = v; id_m = 25'(x); end
        2: begin iv_s = v; id_s = 25'(x); end
        3: begin iv_p = v; id_p = 25'(x); end
        default: $fatal(1, "FAIL: bad cfg %0d", cfg);
      endcase
    end
  endtask

  function automatic bit rdy(input int cfg);
    begin
      case (cfg)
        0: rdy = rd_z;
        1: rdy = rd_m;
        2: rdy = rd_s;
        3: rdy = rd_p;
        default: rdy = 1'b0;
      endcase
    end
  endfunction

  function automatic bit evf(input int cfg);
    begin
      case (cfg)
        0: evf = ev_z;
        1: evf = ev_m;
        2: evf = ev_s;
        3: evf = ev_p;
        default: evf = 1'b0;
      endcase
    end
  endfunction

  function automatic int ebf(input int cfg);
    begin
      case (cfg)
        0: ebf = int'(eb_z);
        1: ebf = int'(eb_m);
        2: ebf = int'(eb_s);
        3: ebf = int'(eb_p);
        default: ebf = -1;
      endcase
    end
  endfunction

  function automatic bit ovf(input int cfg);
    begin
      case (cfg)
        0: ovf = ov_z;
        1: ovf = ov_m;
        2: ovf = ov_s;
        3: ovf = ov_p;
        default: ovf = 1'b0;
      endcase
    end
  endfunction

  function automatic int odf(input int cfg);
    begin
      case (cfg)
        0: odf = int'(od_z);
        1: odf = int'(od_m);
        2: odf = int'(od_s);
        3: odf = int'(od_p);
        default: odf = 0;
      endcase
    end
  endfunction

  function automatic bit olf(input int cfg);
    begin
      case (cfg)
        0: olf = ol_z;
        1: olf = ol_m;
        2: olf = ol_s;
        3: olf = ol_p;
        default: olf = 1'b0;
      endcase
    end
  endfunction

  // ---------------- CAP emission ----------------
  int cap_seq [0:3];
  string cfg_name [0:3];
  int zero6 [0:5];

  task automatic emit_cap(input int cfg, input int xv[6], input int e,
                          input int q[6], input bit rt, input int xh[6]);
    int k;
    string line;
    begin
      line = $sformatf("CAP %s %0d e=%0d x=", cfg_name[cfg], cap_seq[cfg], e);
      for (k = 0; k < 6; k = k + 1) begin
        if (k > 0) line = $sformatf("%s,", line);
        line = $sformatf("%s%0d", line, xv[k]);
      end
      line = $sformatf("%s q=", line);
      for (k = 0; k < 6; k = k + 1) begin
        if (k > 0) line = $sformatf("%s,", line);
        line = $sformatf("%s%0d", line, q[k]);
      end
      line = $sformatf("%s rt=%0d", line, rt);
      if (rt) begin
        line = $sformatf("%s xh=", line);
        for (k = 0; k < 6; k = k + 1) begin
          if (k > 0) line = $sformatf("%s,", line);
          line = $sformatf("%s%0d", line, xh[k]);
        end
      end
      $display("%s", line);
      cap_seq[cfg] = cap_seq[cfg] + 1;
      cov_cap = cov_cap + 1;
    end
  endtask

  // ---------------- frame drive / collect ----------------
  // Globals used by send_frame / collect (single-threaded stimulus).
  int f_x [0:5];
  int f_q [0:5];
  int f_rs [0:5];
  int f_cl [0:5];
  int f_d17 [0:5];
  int f_e;
  int f_got_q [0:5];
  int f_got_e;
  int f_nq;
  int f_tA, f_teb, f_tfirst, f_tlast;
  int f_cfg;

  task automatic collect;
    begin
      if (evf(f_cfg)) begin
        check(f_got_e < 0, "duplicate eb_valid pulse");
        f_got_e = ebf(f_cfg);
        f_teb = cyc;
        check(cyc == f_tA + 3, "eb_valid latency != +3");
        check(f_got_e == f_e, "e_b mismatch vs inline model");
      end
      if (ovf(f_cfg)) begin
        check(f_nq < 6, "out_valid after 6 samples");
        check(cyc == f_tA + 5 + f_nq, "out_valid cadence/latency mismatch");
        f_got_q[f_nq] = odf(f_cfg);
        if (f_nq == 0) f_tfirst = cyc;
        if (olf(f_cfg)) begin
          check(f_nq == 5, "out_last not with 6th out_valid");
          f_tlast = cyc;
        end
        f_nq = f_nq + 1;
      end else begin
        check(olf(f_cfg) == 1'b0, "out_last without out_valid");
      end
    end
  endtask

  // Send one frame with per-sample idle gaps; optionally drive garbage
  // in_valid during the 9 busy cycles after the 6th accept.  Checks exact
  // 3/5/10 latency and all 6 codes against the inline model.
  task automatic send_frame(input int cfg, input int xv[6],
                            input int gaps[6], input bit garbage_busy,
                            input int d17[6], input int pmax,
                            input int pmin_mag);
    int k, j;
    begin
      f_cfg = cfg;
      for (k = 0; k < 6; k = k + 1) begin
        f_x[k] = xv[k];
        f_d17[k] = d17[k];
      end
      model_encode(f_x, f_d17, pmax, pmin_mag, f_e, f_q, f_rs, f_cl);
      f_got_e = -1;
      f_nq = 0;
      f_teb = -1;
      f_tfirst = -1;
      f_tlast = -1;
      k = 0;
      while (k < 6) begin
        for (j = 0; j < gaps[k]; j = j + 1) begin
          @(negedge clk);
          drv(cfg, 1'b0, 0);
          @(posedge clk);
          #1;
          cov_idle = cov_idle + 1;
        end
        @(negedge clk);
        drv(cfg, 1'b1, xv[k]);
        check(rdy(cfg) == 1'b1, "in_ready not high during S_LOAD");
        @(posedge clk);
        #1;
        if (k == 5) f_tA = cyc - 1;
        k = k + 1;
      end
      // 9 busy cycles: S_PEAK..S_DRAIN.  Garbage in_valid must be ignored.
      for (j = 0; j < 9; j = j + 1) begin
        @(negedge clk);
        if (garbage_busy) begin
          drv(cfg, 1'b1, 25'h1555555);
          check(rdy(cfg) == 1'b0, "in_ready high during S_PEAK..S_DRAIN");
          cov_ignore = cov_ignore + 1;
        end else begin
          drv(cfg, 1'b0, 0);
        end
        @(posedge clk);
        #1;
        collect;
      end
      @(negedge clk);
      drv(cfg, 1'b0, 0);
      @(posedge clk);
      #1;
      collect;
      check(f_nq == 6, "frame did not emit 6 samples");
      check(f_got_e == f_e, "e_b not captured");
      check(f_teb == f_tA + 3, "eb_valid not at +3");
      check(f_tfirst == f_tA + 5, "first out_valid not at +5");
      check(f_tlast == f_tA + 10, "out_last not at +10");
      for (k = 0; k < 6; k = k + 1)
        check(f_got_q[k] == f_q[k], "out_data mismatch vs inline model");
      cov_lat = cov_lat + 1;
    end
  endtask

  // Decode check: drive the decoder with the frame's codes, verify exact
  // 1-cycle latency/pulse, exact Q25.6 words and the round-trip error bound.
  task automatic dec_check(input int cfg, input int xv[6], input int e,
                           input int q[6], input int cl[6], input bit cap);
    int k, err, bound;
    int xh [0:5];
    reg [95:0] pq;
    begin
      pq = pack_q(q);
      @(negedge clk);
      if (cfg == 3) begin
        dv14 = 1'b1; de14 = 4'(e); dq14 = pq;
      end else begin
        dv = 1'b1; de = 4'(e); dq = pq;
      end
      @(posedge clk);
      #1;
      if (cfg == 3) begin
        check(ovd14 == 1'b1, "dec14 o_valid missing at +1");
        for (k = 0; k < 6; k = k + 1) xh[k] = s31(ox14, k);
      end else begin
        check(ovd == 1'b1, "dec o_valid missing at +1");
        for (k = 0; k < 6; k = k + 1) xh[k] = s31(ox, k);
      end
      @(negedge clk);
      dv = 1'b0;
      dv14 = 1'b0;
      @(posedge clk);
      #1;
      if (cfg == 3)
        check(ovd14 == 1'b0, "dec14 o_valid not a 1-cycle pulse");
      else
        check(ovd == 1'b0, "dec o_valid not a 1-cycle pulse");
      // Exact decode value and error bound in raw Q25.6 units.
      for (k = 0; k < 6; k = k + 1) begin
        check(xh[k] == (q[k] << (15 - e)), "decode raw != sext(q)<<(15-e)");
        err = (xv[k] * 64) - xh[k];
        if (err < 0) err = -err;
        if ((cfg == 0 || cfg == 3) && (cl[k] == 0))
          bound = (e <= 14) ? (1 << (14 - e)) : 0;  // 0.5 LSB, raw units
        else
          bound = 1 << (15 - e);                    // 1.0 LSB, raw units
        check(err <= bound, "round-trip error exceeds bound");
      end
      cov_rt = cov_rt + 1;
      if (cap) emit_cap(cfg, xv, e, q, 1'b1, xh);
    end
  endtask

  // Round-trip: send_frame then decode the emitted codes.
  task automatic rt_frame(input int cfg, input int xv[6], input int d17[6],
                          input int pmax, input int pmin_mag, input bit cap);
    begin
      send_frame(cfg, xv, zero6, 1'b0, d17, pmax, pmin_mag);
      dec_check(cfg, xv, f_got_e, f_got_q, f_cl, cap);
    end
  endtask

  // ---------------- PRNG init / reset helpers ----------------
  task automatic wait_ready(input int cfg);
    int n;
    begin
      n = 0;
      while (rdy(cfg) !== 1'b1) begin
        @(posedge clk);
        #1;
        n = n + 1;
        if (n > 200) $fatal(1, "FAIL: PRNG init timeout (cfg %0d)", cfg);
      end
    end
  endtask

  task automatic do_reset;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      iv_z = 1'b0; iv_m = 1'b0; iv_s = 1'b0; iv_p = 1'b0;
      is_m = 1'b0; is_s = 1'b0;
      dv = 1'b0; dv14 = 1'b0;
      @(posedge clk);
      #1;
      check(ev_z == 1'b0 && ev_m == 1'b0 && ev_s == 1'b0 && ev_p == 1'b0,
            "reset: eb_valid not cleared");
      check(eb_z == 4'd0 && eb_m == 4'd0 && eb_s == 4'd0 && eb_p == 4'd0,
            "reset: eb_o not cleared");
      check(ov_z == 1'b0 && ov_m == 1'b0 && ov_s == 1'b0 && ov_p == 1'b0,
            "reset: out_valid not cleared");
      check(od_z == 16'sd0 && od_m == 16'sd0 && od_s == 16'sd0 && od_p == 14'sd0,
            "reset: out_data not cleared");
      check(ol_z == 1'b0 && ol_m == 1'b0 && ol_s == 1'b0 && ol_p == 1'b0,
            "reset: out_last not cleared");
      check(ovd == 1'b0 && ovd14 == 1'b0, "reset: dec o_valid not cleared");
      check(ox == 186'd0 && ox14 == 186'd0, "reset: o_xhat_flat not cleared");
      check(pr_m == 1'b0 && pr_s == 1'b0, "reset: dither prng_ready not 0");
      check(rd_m == 1'b0 && rd_s == 1'b0, "reset: dither in_ready not 0");
      check(rd_z == 1'b1 && rd_p == 1'b1, "reset: zero-dither not ready");
      cov_reset = cov_reset + 1;
      @(negedge clk);
      rst_n = 1'b1;
      @(posedge clk);
      #1;
    end
  endtask

  task automatic init_dither(input int cfg);
    begin
      @(negedge clk);
      if (cfg == 1) is_m = 1'b1;
      else          is_s = 1'b1;
      @(negedge clk);
      if (cfg == 1) is_m = 1'b0;
      else          is_s = 1'b0;
      wait_ready(cfg);
      check(rdy(cfg) == 1'b1, "in_ready not high after prng_ready");
      if (cfg == 1) prng_init_model(32'd0, st_m);
      else          prng_init_model(32'd4, st_s);
      cov_reseed = cov_reseed + 1;
      $display("EVT reinit %s", cfg_name[cfg]);
    end
  endtask

  // Dithered frame: predict 6 TPDF variates, send, verify state lockstep.
  task automatic dith_frame(input int cfg, input int xv[6], input bit cap);
    int k;
    int d17 [0:5];
    int unsigned s;
    begin
      s = (cfg == 1) ? st_m : st_s;
      for (k = 0; k < 6; k = k + 1) begin
        d17[k] = tpdf_pair(s);
        s = xs32(xs32(s));
      end
      send_frame(cfg, xv, zero6, 1'b0, d17, 32767, 32768);
      if (cfg == 1) begin
        st_m = s;
        check(ps_m === st_m, "Mid PRNG state not in lockstep (reseeded?)");
      end else begin
        st_s = s;
        check(ps_s === st_s, "Side PRNG state not in lockstep (reseeded?)");
      end
      cov_dith = cov_dith + 1;
      if (cap) emit_cap(cfg, xv, f_got_e, f_got_q, 1'b0, zero6);
    end
  endtask

  // ---------------- main stimulus ----------------
  int e, sg, ki, k, j, f, n;
  int peak, sgn;
  int xv [0:5];
  int d0 [0:5];
  int gaps [0:5];
  int qv [0:5];
  int exp_e;
  int unsigned rstate;
  int t6 [0:3];
  int b2b_nq [0:3];
  int b2b_neb [0:3];
  int b2b_e [0:3];
  int b2b_x [0:3][0:5];
  int b2b_q [0:3][0:5];
  int grid_q [0:4];
  int stream_e [0:15];
  int stream_q [0:15][0:5];
  int stream_xh [0:15][0:5];
  int neb_tot, nout_tot, matched;
  int tmp_x [0:5];
  int tmp_q [0:5];
  int tmp_rs [0:5];
  int tmp_cl [0:5];
  int tmp_e;
  reg [185:0] hold_flat;
  reg [95:0] pq;
  bit accept;

  initial begin
    cfg_name[0] = "z";
    cfg_name[1] = "m";
    cfg_name[2] = "s";
    cfg_name[3] = "p";
    for (k = 0; k < 4; k = k + 1) cap_seq[k] = 0;
    for (k = 0; k < 6; k = k + 1) begin
      d0[k] = 0;
      zero6[k] = 0;
    end
    grid_q[0] = -32768;
    grid_q[1] = -1;
    grid_q[2] = 0;
    grid_q[3] = 1;
    grid_q[4] = 32767;

    // ---- P0: reset state ----
    repeat (4) @(negedge clk);
    do_reset;

    // ---- P1: PRNG gating, ignored pre-ready in_valid, init ----
    for (j = 0; j < 3; j = j + 1) begin
      @(negedge clk);
      iv_m = 1'b1;
      id_m = 25'h1234567;
      iv_s = 1'b1;
      id_s = 25'h0ABCDEF;
      check(rd_m == 1'b0 && rd_s == 1'b0, "in_ready high before prng_ready");
      @(posedge clk);
      #1;
      check(ev_m == 1'b0 && ov_m == 1'b0 && ev_s == 1'b0 && ov_s == 1'b0,
            "pre-ready in_valid produced output");
      cov_gate = cov_gate + 2;
    end
    @(negedge clk);
    iv_m = 1'b0;
    iv_s = 1'b0;
    init_dither(1);
    init_dither(2);

    // ---- P2: exact exponent threshold sweep, both signs ----
    for (e = 0; e <= 15; e = e + 1) begin
      for (sg = 0; sg < 2; sg = sg + 1) begin
        for (ki = 0; ki < 2; ki = ki + 1) begin
          peak = (32767 << 9) >> e;
          if (ki == 1) peak = peak + 1;
          sgn = (sg == 0) ? 1 : -1;
          xv[0] = sgn * peak;
          xv[1] = 0;
          xv[2] = 1;
          xv[3] = -1;
          xv[4] = 2;
          xv[5] = -2;
          exp_e = (ki == 0) ? e : ((e == 0) ? 0 : e - 1);
          send_frame(0, xv, zero6, 1'b0, d0, 32767, 32768);
          check(f_got_e == exp_e, "threshold sweep e_b mismatch");
          if (ki == 1 && e == 0) begin
            if (sg == 0)
              check(f_got_q[0] == 32767 && f_rs[0] == 32767,
                    "P(0)+1 positive must round to +32767");
            else
              check(f_got_q[0] == -32767 && f_cl[0] == 0,
                    "P(0)+1 negative must round to -32767");
          end
          emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);
          cov_thr = cov_thr + 1;
        end
      end
    end

    // ---- P3: GAP-4 corners ----
    xv[0] = -16777216;
    for (k = 1; k < 6; k = k + 1) xv[k] = 0;
    send_frame(0, xv, zero6, 1'b0, d0, 32767, 32768);
    check(f_got_e == 0 && f_got_q[0] == -32768 && f_cl[0] == 0,
          "GAP-4: -2^24 must map to e=0 q=-32768 unclamped");
    emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_gap4 = cov_gap4 + 1;
    xv[0] = 16777215;
    send_frame(0, xv, zero6, 1'b0, d0, 32767, 32768);
    check(f_got_e == 0 && f_got_q[0] == 32767 && f_cl[0] == 1,
          "GAP-4: +2^24-1 must map to e=0 clamped at +32767");
    emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_gap4 = cov_gap4 + 1;

    // ---- P4: idle gaps + busy-cycle garbage ----
    gaps[0] = 2; gaps[1] = 0; gaps[2] = 3; gaps[3] = 0; gaps[4] = 1; gaps[5] = 0;
    for (k = 0; k < 6; k = k + 1)
      xv[k] = (k + 1) * 100000 * ((k % 2 == 0) ? 1 : -1);
    send_frame(0, xv, gaps, 1'b1, d0, 32767, 32768);
    emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);
    gaps[0] = 0; gaps[1] = 5; gaps[2] = 0; gaps[3] = 0; gaps[4] = 0; gaps[5] = 4;
    for (k = 0; k < 6; k = k + 1) xv[k] = 1234567 - k * 234567;
    send_frame(0, xv, gaps, 1'b1, d0, 32767, 32768);
    emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);
    for (k = 0; k < 6; k = k + 1) gaps[k] = 1;
    for (k = 0; k < 6; k = k + 1) xv[k] = -7654321 + k * 111111;
    send_frame(0, xv, gaps, 1'b1, d0, 32767, 32768);
    emit_cap(0, xv, f_got_e, f_got_q, 1'b0, zero6);

    // ---- P5: minimum frame period 15, 4 back-to-back frames ----
    for (f = 0; f < 4; f = f + 1) begin
      for (k = 0; k < 6; k = k + 1) begin
        b2b_x[f][k] = ((f * 6 + k) % 2 == 0) ? (1000000 + f * 100000 + k)
                                             : -(500000 + f * 100000 + k);
        tmp_x[k] = b2b_x[f][k];
      end
      model_encode(tmp_x, d0, 32767, 32768, tmp_e, tmp_q, tmp_rs, tmp_cl);
      b2b_e[f] = tmp_e;
      for (k = 0; k < 6; k = k + 1) b2b_q[f][k] = tmp_q[k];
      b2b_nq[f] = 0;
      b2b_neb[f] = 0;
      t6[f] = -1;
    end
    n = 0;
    neb_tot = 0;
    nout_tot = 0;
    while (n < 24) begin
      @(negedge clk);
      iv_z = 1'b1;
      id_z = 25'(b2b_x[n / 6][n % 6]);
      accept = rd_z;
      @(posedge clk);
      #1;
      if (accept) begin
        if (n % 6 == 5) t6[n / 6] = cyc - 1;
        n = n + 1;
      end
      if (ev_z) begin
        matched = 0;
        for (f = 0; f < 4; f = f + 1)
          if (t6[f] >= 0 && cyc == t6[f] + 3) begin
            check(int'(eb_z) == b2b_e[f], "b2b e_b mismatch");
            b2b_neb[f] = b2b_neb[f] + 1;
            matched = 1;
          end
        check(matched == 1, "b2b eb_valid outside schedule");
        neb_tot = neb_tot + 1;
      end
      if (ov_z) begin
        matched = 0;
        for (f = 0; f < 4; f = f + 1)
          if (t6[f] >= 0 && cyc >= t6[f] + 5 && cyc <= t6[f] + 10) begin
            j = cyc - (t6[f] + 5);
            check(int'(od_z) == b2b_q[f][j], "b2b out_data mismatch");
            check(ol_z == ((j == 5) ? 1'b1 : 1'b0), "b2b out_last mismatch");
            b2b_nq[f] = b2b_nq[f] + 1;
            matched = 1;
          end
        check(matched == 1, "b2b out_valid outside schedule");
        nout_tot = nout_tot + 1;
      end
    end
    @(negedge clk);
    iv_z = 1'b0;
    // drain remaining outputs (frame 3 ends at t6[3]+10)
    j = 0;
    while (b2b_nq[3] < 6 && j < 20) begin
      @(posedge clk);
      #1;
      if (ev_z) begin
        matched = 0;
        for (f = 0; f < 4; f = f + 1)
          if (t6[f] >= 0 && cyc == t6[f] + 3) begin
            check(int'(eb_z) == b2b_e[f], "b2b drain e_b mismatch");
            b2b_neb[f] = b2b_neb[f] + 1;
            matched = 1;
          end
        check(matched == 1, "b2b drain eb_valid outside schedule");
        neb_tot = neb_tot + 1;
      end
      if (ov_z) begin
        matched = 0;
        for (f = 0; f < 4; f = f + 1)
          if (t6[f] >= 0 && cyc >= t6[f] + 5 && cyc <= t6[f] + 10) begin
            k = cyc - (t6[f] + 5);
            check(int'(od_z) == b2b_q[f][k], "b2b drain out_data mismatch");
            check(ol_z == ((k == 5) ? 1'b1 : 1'b0), "b2b drain out_last mismatch");
            b2b_nq[f] = b2b_nq[f] + 1;
            matched = 1;
          end
        check(matched == 1, "b2b drain out_valid outside schedule");
        nout_tot = nout_tot + 1;
      end
      j = j + 1;
    end
    check(neb_tot == 4 && nout_tot == 24, "b2b pulse totals wrong");
    for (f = 0; f < 4; f = f + 1) begin
      check(b2b_nq[f] == 6 && b2b_neb[f] == 1, "b2b frame incomplete");
      if (f > 0) begin
        check(t6[f] - t6[f-1] == 15, "minimum frame period != 15 cycles");
        cov_period = cov_period + 1;
      end
      for (k = 0; k < 6; k = k + 1) begin
        tmp_x[k] = b2b_x[f][k];
        tmp_q[k] = b2b_q[f][k];
      end
      emit_cap(0, tmp_x, b2b_e[f], tmp_q, 1'b0, zero6);
      cov_lat = cov_lat + 1;
    end

    // ---- P6: decoder standalone grid, hold, streaming ----
    for (e = 0; e <= 15; e = e + 1) begin
      for (ki = 0; ki < 5; ki = ki + 1) begin
        for (k = 0; k < 6; k = k + 1) qv[k] = grid_q[ki];
        qv[2] = 0;
        qv[3] = 1;
        qv[4] = -1;
        pq = pack_q(qv);
        @(negedge clk);
        dv = 1'b1;
        de = 4'(e);
        dq = pq;
        @(posedge clk);
        #1;
        check(ovd == 1'b1, "dec: o_valid missing at +1");
        for (k = 0; k < 6; k = k + 1)
          check(s31(ox, k) == (qv[k] << (15 - e)), "dec: raw Q25.6 mismatch");
        hold_flat = ox;
        @(negedge clk);
        dv = 1'b0;
        de = 4'((e + 7) % 16);
        dq = ~pq;
        @(posedge clk);
        #1;
        check(ovd == 1'b0, "dec: o_valid not a 1-cycle pulse");
        check(ox == hold_flat, "dec: o_xhat_flat not held with i_valid==0");
        cov_hold = cov_hold + 1;
        @(posedge clk);
        #1;
        check(ovd == 1'b0 && ox == hold_flat, "dec: hold violated on 2nd idle");
        cov_hold = cov_hold + 1;
        cov_dec = cov_dec + 1;
      end
    end
    // 16-frame back-to-back stream, 1 frame/cycle
    for (f = 0; f < 16; f = f + 1) begin
      stream_e[f] = f;
      for (k = 0; k < 6; k = k + 1)
        stream_q[f][k] = ((f + k) % 2 == 0) ? (32767 - f * 100 - k)
                                            : (-32768 + f * 100 + k);
      for (k = 0; k < 6; k = k + 1)
        stream_xh[f][k] = stream_q[f][k] << (15 - stream_e[f]);
    end
    for (f = 0; f < 18; f = f + 1) begin
      @(negedge clk);
      if (f < 16) begin
        dv = 1'b1;
        de = 4'(stream_e[f]);
        for (k = 0; k < 6; k = k + 1) tmp_q[k] = stream_q[f][k];
        dq = pack_q(tmp_q);
      end else begin
        dv = 1'b0;
      end
      @(posedge clk);
      #1;
      if (f < 16) begin
        check(ovd == 1'b1, "dec stream: o_valid missing");
        for (k = 0; k < 6; k = k + 1)
          check(s31(ox, k) == stream_xh[f][k], "dec stream: data mismatch");
        cov_stream = cov_stream + 1;
      end else begin
        check(ovd == 1'b0, "dec stream: spurious o_valid");
      end
    end

    // ---- P7: encoder->decoder round-trip, zero dither ----
    for (f = 0; f < 24; f = f + 1) begin
      for (k = 0; k < 6; k = k + 1) begin
        rstate = nextr();
        xv[k] = int'($signed(rstate[24:0]));
      end
      if (f < 8)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 1));
      else if (f < 16)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 5));
      rt_frame(0, xv, d0, 32767, 32768, 1'b1);
    end

    // ---- P8: DITHER_EN=1, Mid (sid 0) and Side (sid 4), free-running ----
    for (f = 0; f < 20; f = f + 1) begin
      for (k = 0; k < 6; k = k + 1) begin
        rstate = nextr();
        xv[k] = int'($signed(rstate[24:0]));
      end
      if (f < 6)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 1));
      else if (f < 12)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 5));
      dith_frame(1, xv, 1'b1);
    end
    for (f = 0; f < 20; f = f + 1) begin
      for (k = 0; k < 6; k = k + 1) begin
        rstate = nextr();
        xv[k] = int'($signed(rstate[24:0]));
      end
      if (f < 6)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 1));
      else if (f < 12)
        for (k = 0; k < 6; k = k + 1) xv[k] = xv[k] / (1 << (f + 5));
      dith_frame(2, xv, 1'b1);
    end

    // ---- P9: PCM_BITS=14 (PMAX=8191, PMIN_MAG=8192) ----
    for (k = 0; k < 6; k = k + 1) xv[k] = 0;
    xv[0] = 4193792;   // P14(0) = 8191<<9 -> e=0, q=+8191 unclamped
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 0 && f_got_q[0] == 8191 && f_cl[0] == 0,
          "P14 threshold P(0)");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = 4194304;   // 8192<<9 -> e=0, rounds to 8192, clamps at +8191
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 0 && f_got_q[0] == 8191 && f_cl[0] == 1,
          "P14 +8192<<9 clamp");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = -16777216; // -2^24 clamps at -8192 for PCM14
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 0 && f_got_q[0] == -8192 && f_cl[0] == 1,
          "P14 -2^24 clamp");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = 16777215;  // +2^24-1 clamps at +8191 for PCM14
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 0 && f_got_q[0] == 8191 && f_cl[0] == 1,
          "P14 +2^24-1 clamp");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = 65528;     // P14(6) = 4193792>>6 -> e=6
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 6, "P14 threshold P(6)");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = 65529;     // P14(6)+1 -> e=5
    send_frame(3, xv, zero6, 1'b0, d0, 8191, 8192);
    check(f_got_e == 5, "P14 threshold P(6)+1");
    emit_cap(3, xv, f_got_e, f_got_q, 1'b0, zero6);
    cov_p14 = cov_p14 + 1;
    xv[0] = 8191;
    xv[1] = -8192;
    xv[2] = 4096;
    xv[3] = -4096;
    xv[4] = 1;
    xv[5] = -1;
    rt_frame(3, xv, d0, 8191, 8192, 1'b1);
    cov_p14 = cov_p14 + 1;
    for (k = 0; k < 6; k = k + 1) begin
      rstate = nextr();
      xv[k] = int'($signed(rstate[24:0])) / 64;
    end
    rt_frame(3, xv, d0, 8191, 8192, 1'b1);
    cov_p14 = cov_p14 + 1;

    // ---- P10: mid-frame rst_n abort in S_LOAD and in S_QA ----
    // Abort 1: partway through S_LOAD (3 samples loaded) on Mid.
    for (k = 0; k < 3; k = k + 1) begin
      @(negedge clk);
      iv_m = 1'b1;
      id_m = 25'(1000 + k);
      @(posedge clk);
      #1;
    end
    @(negedge clk);
    iv_m = 1'b0;
    do_reset;
    init_dither(1);
    for (k = 0; k < 6; k = k + 1)
      xv[k] = 123456 * (k + 1) * ((k % 2 == 0) ? 1 : -1);
    dith_frame(1, xv, 1'b0);
    dec_check(1, xv, f_got_e, f_got_q, f_cl, 1'b1);
    cov_abort = cov_abort + 1;

    // Abort 2: partway through S_QA (6th accept + 4 cycles) on Side.
    for (k = 0; k < 6; k = k + 1) begin
      @(negedge clk);
      iv_s = 1'b1;
      id_s = 25'(2000 + k);
      @(posedge clk);
      #1;
    end
    @(negedge clk);
    iv_s = 1'b0;
    repeat (4) begin
      @(posedge clk);
      #1;
    end
    do_reset;
    init_dither(2);
    for (k = 0; k < 6; k = k + 1) xv[k] = -654321 + k * 54321;
    dith_frame(2, xv, 1'b0);
    dec_check(2, xv, f_got_e, f_got_q, f_cl, 1'b1);
    cov_abort = cov_abort + 1;

    // ---- summary ----
    check(cov_cap >= 60, "fewer than 60 CAP frames emitted");
    $display("COVERAGE: reset=%0d gate=%0d thr=%0d gap4=%0d idle=%0d ignore=%0d lat=%0d period=%0d dec=%0d hold=%0d stream=%0d rt=%0d dith=%0d p14=%0d abort=%0d reseed=%0d cap=%0d",
             cov_reset, cov_gate, cov_thr, cov_gap4, cov_idle, cov_ignore,
             cov_lat, cov_period, cov_dec, cov_hold, cov_stream, cov_rt,
             cov_dith, cov_p14, cov_abort, cov_reseed, cov_cap);
    $display("PASS: tb_band0_bfp_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
