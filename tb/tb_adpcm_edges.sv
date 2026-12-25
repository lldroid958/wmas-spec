// tb/tb_adpcm_edges.sv
// =============================================================================
// Task 60 (M2 Bands 1-3 ADPCM, C §5.2 / §5.3 / M2-COD-2): standalone edge TB
// for rtl/adpcm_enc.sv + rtl/adpcm_dec.sv (+ rtl/tpdf_prng.sv integration).
// Self-checking, deterministic, Icarus (-g2012), no `return` inside tasks.
// Race-free stimulus: all inputs change at negedge, all checks sample at
// posedge + 1 ns (post-NBA).
//
// Seven EXT_TPDF=1 lanes B in {1,2,3,4,6,7,10}, each = adpcm_enc + standalone
// adpcm_dec. Lockstep is checked wherever the decoder replays an encoder q
// (the encoder state engine is a literal adpcm_dec, so all state must match);
// decoder-only directed runs re-sync both lanes via relock before the next
// lockstep pair. One EXT_TPDF=0 lane (B=10) proves internal tpdf_prng
// integration, 117-cycle init gating and C3 PRNG free-run.
//
// Checks: reset state; PRNG readiness gating (pre-init / mid-init i_valid
// ignored); exact latencies (dec=3, enc=7 for B=1/saturating, B+6 otherwise)
// with busy gating and mid-busy stimulus rejection; B=1 mid-rise (N==0 -> +1)
// and RH_A(q*D,2^11); Jayant table branches and Q/D clamps for B in {2,3,4};
// ell-regime Jayant scaling for B in {6,7,10}; stability triangle A2=+-1536
// and A1=+-(1945-A2); GAP-1 half-away ties in predictor, r_hat and quotient;
// C3 relock anchor clamps / delta preservation / mid-transaction abort;
// PRNG state bit-exact vs an inline golden SplitMix32+xorshift32 model across
// relock_reset.
//
// CAPTURE lines ("CAP ...") are parsed by tb/test_adpcm_edges.py for an
// independent cross-check of every sample against
// reference/wmas_ref/adpcm.py::AdpcmFixed and tpdf_prng.py::TpdfPrng.
//
// # ASSUMPTION: 10 ns clock, 1 ns post-edge sampling, 8000000 ns watchdog,
// # ASSUMPTION: stream id 3 (INT lane), 16-sample EXT sweep with relock at
// #   idx 8 (anchor 150<<10) and idx 12 (no anchor), 24-sample INT sweep with
// #   relock at idx 8 (anchor 300<<10) and idx 16 (no anchor), 4000-step
// #   triangle drive; stimulus values and directed corners are TB choices,
// #   not repo parameters.
// No params/*.yaml values are loaded by this test (none needed); no fallbacks.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_adpcm_edges;

  localparam integer N_LANE   = 7;
  localparam integer D_MIN    = 1024;          // adpcm_delta_frac_bits = 10
  localparam integer A2_MAX   = 1536;          // adpcm_a2_max_q11
  localparam integer A1_BASE  = 1945;          // adpcm_a1_lim_base_q11
  localparam integer INIT_LAT = 117;           // tpdf_prng init latency (inclusive)
  localparam integer N_SWEEP  = 16;            // ASSUMPTION: EXT sweep depth
  localparam integer N_INT    = 24;            // ASSUMPTION: INT sweep depth
  localparam integer N_TRI    = 4000;          // ASSUMPTION: triangle drive steps
  localparam [31:0] BASE_SEED = 32'h12345678;  // frozen tpdf_prng_seed (C §5.1)
  localparam [31:0] INT_SID   = 32'd3;         // ASSUMPTION: INT lane stream id

  reg clk = 1'b0;
  always #5 clk = ~clk;

  // ---- EXT lanes stimulus (flat packed buses, tb_adpcm_top convention) ----
  reg         rst_n = 1'b1;
  reg  [6:0]  enc_valid = 7'd0;
  reg  [174:0] enc_x = 175'd0;         // 7 * 25
  reg  [118:0] enc_t = 119'd0;         // 7 * 17
  reg  [6:0]  enc_relock = 7'd0, enc_av = 7'd0;
  reg  [244:0] enc_anchor = 245'd0;    // 7 * 35
  reg  [6:0]  dec_valid = 7'd0;
  reg  [76:0] dec_q = 77'd0;           // 7 * 11
  reg  [6:0]  dec_relock = 7'd0, dec_av = 7'd0;
  reg  [244:0] dec_anchor = 245'd0;

  wire [6:0]  enc_busy, enc_ov, dec_busy, dec_ov;
  wire [76:0] enc_qb, enc_pqb, dec_pqb;
  wire [223:0] enc_shb, enc_s1b, enc_s2b, dec_shb, dec_s1b, dec_s2b;
  wire [90:0] enc_a1b, enc_a2b, dec_a1b, dec_a2b;
  wire [244:0] enc_db, dec_db;

  // ---- INT lane (EXT_TPDF=0, B=10) -----------------------------------------
  reg         int_init = 1'b0;
  reg  [31:0] int_sid = 32'd0;
  reg         int_valid = 1'b0;
  reg  [24:0] int_x = 25'd0;
  reg         int_relock = 1'b0, int_av = 1'b0;
  reg  [34:0] int_anchor = 35'd0;
  wire        int_ready, int_busy, int_ov;
  wire [31:0] int_state;
  wire signed [10:0] int_q_w, int_pq_w;
  wire signed [31:0] int_sh_w, int_s1_w, int_s2_w;
  wire signed [12:0] int_a1_w, int_a2_w;
  wire [34:0] int_d_w;

  function automatic integer bl_val(input integer idx);
    begin
      case (idx)
        0: bl_val = 1;
        1: bl_val = 2;
        2: bl_val = 3;
        3: bl_val = 4;
        4: bl_val = 6;
        5: bl_val = 7;
        default: bl_val = 10;
      endcase
    end
  endfunction

  genvar g;
  generate
    for (g = 0; g < N_LANE; g = g + 1) begin : g_lane
      localparam integer BL_G = bl_val(g);
      localparam integer QW   = BL_G + 1;

      wire signed [QW-1:0] eq_w, epq_w, dpq_w;
      wire signed [31:0]   esh_w, es1_w, es2_w, dsh_w, ds1_w, ds2_w;
      wire signed [12:0]   ea1_w, ea2_w, da1_w, da2_w;
      wire        [34:0]   ed_w, dd_w;

      adpcm_enc #(.BITS(BL_G), .EXT_TPDF(1), .X_BITS(25)) u_enc (
          .clk(clk), .rst_n(rst_n),
          .init_start(1'b0), .init_stream_id(32'd0),
          .prng_ready(), .prng_state_o(),
          .i_tpdf_q16(enc_t[g*17 +: 17]),
          .i_valid(enc_valid[g]), .i_x(enc_x[g*25 +: 25]),
          .o_busy(enc_busy[g]),
          .relock_reset(enc_relock[g]),
          .anchor_valid(enc_av[g]),
          .anchor_delta_q10(enc_anchor[g*35 +: 35]),
          .o_valid(enc_ov[g]),
          .o_q(eq_w), .o_shat(esh_w),
          .o_a1(ea1_w), .o_a2(ea2_w), .o_delta(ed_w),
          .o_s1(es1_w), .o_s2(es2_w), .o_prev_q(epq_w)
      );

      adpcm_dec #(.BITS(BL_G)) u_dec (
          .clk(clk), .rst_n(rst_n),
          .i_valid(dec_valid[g]), .i_q(dec_q[g*11 +: QW]),
          .o_busy(dec_busy[g]),
          .relock_reset(dec_relock[g]),
          .anchor_valid(dec_av[g]),
          .anchor_delta_q10(dec_anchor[g*35 +: 35]),
          .o_valid(dec_ov[g]), .o_shat(dsh_w),
          .o_a1(da1_w), .o_a2(da2_w), .o_delta(dd_w),
          .o_s1(ds1_w), .o_s2(ds2_w), .o_prev_q(dpq_w)
      );

      assign enc_qb[g*11 +: 11]   = {{(11-QW){eq_w[QW-1]}}, eq_w};
      assign enc_pqb[g*11 +: 11]  = {{(11-QW){epq_w[QW-1]}}, epq_w};
      assign dec_pqb[g*11 +: 11]  = {{(11-QW){dpq_w[QW-1]}}, dpq_w};
      assign enc_shb[g*32 +: 32]  = esh_w;
      assign enc_s1b[g*32 +: 32]  = es1_w;
      assign enc_s2b[g*32 +: 32]  = es2_w;
      assign dec_shb[g*32 +: 32]  = dsh_w;
      assign dec_s1b[g*32 +: 32]  = ds1_w;
      assign dec_s2b[g*32 +: 32]  = ds2_w;
      assign enc_a1b[g*13 +: 13]  = ea1_w;
      assign enc_a2b[g*13 +: 13]  = ea2_w;
      assign dec_a1b[g*13 +: 13]  = da1_w;
      assign dec_a2b[g*13 +: 13]  = da2_w;
      assign enc_db[g*35 +: 35]   = ed_w;
      assign dec_db[g*35 +: 35]   = dd_w;
    end
  endgenerate

  adpcm_enc #(.BITS(10), .EXT_TPDF(0), .X_BITS(25)) u_int (
      .clk(clk), .rst_n(rst_n),
      .init_start(int_init), .init_stream_id(int_sid),
      .prng_ready(int_ready), .prng_state_o(int_state),
      .i_tpdf_q16(17'sd0),
      .i_valid(int_valid), .i_x(int_x),
      .o_busy(int_busy),
      .relock_reset(int_relock),
      .anchor_valid(int_av),
      .anchor_delta_q10(int_anchor),
      .o_valid(int_ov),
      .o_q(int_q_w), .o_shat(int_sh_w),
      .o_a1(int_a1_w), .o_a2(int_a2_w), .o_delta(int_d_w),
      .o_s1(int_s1_w), .o_s2(int_s2_w), .o_prev_q(int_pq_w)
  );

  // ---- Independent inline golden PRNG (NOT copied from RTL internals) -----
  function automatic [31:0] g_xs32(input [31:0] s);
    reg [31:0] x;
    begin
      x = s ^ (s << 13);
      x = x ^ (x >> 17);
      x = x ^ (x << 5);
      g_xs32 = x;
    end
  endfunction

  function automatic [31:0] g_seed(input [31:0] base, input [31:0] sid);
    reg [31:0] z;
    reg [63:0] p;
    begin
      p = sid * 32'h9E3779B9;
      z = base + p[31:0];
      z = z ^ (z >> 16);
      p = z * 32'h85EBCA6B;
      z = p[31:0];
      z = z ^ (z >> 13);
      p = z * 32'hC2B2AE35;
      z = p[31:0];
      z = z ^ (z >> 16);
      g_seed = (z == 32'd0) ? 32'h9E3779B9 : z;
    end
  endfunction

  function automatic [31:0] g_warm(input [31:0] seed);
    reg [31:0] x;
    integer i;
    begin
      x = seed;
      for (i = 0; i < 16; i = i + 1) x = g_xs32(x);
      g_warm = x;
    end
  endfunction

  function automatic longint d_max_val(input integer b);
    begin
      d_max_val = 64'd1 << (35 - b);
    end
  endfunction

  // Jayant numerator tables (C §5.3) for directed D-update expectations.
  function automatic integer jay_num(input integer b, input integer q,
                                     input integer pq);
    integer aq, ell, k;
    begin
      if (b == 1) begin
        jay_num = ((pq != 0) && (q == pq)) ? 110 : 90;
      end else begin
        aq = (q < 0) ? -q : q;
        if (b == 2) begin
          case (aq)
            0: jay_num = 85; 1: jay_num = 100; default: jay_num = 120;
          endcase
        end else if (b == 3) begin
          case (aq)
            0: jay_num = 90; 1: jay_num = 95; 2: jay_num = 105;
            3: jay_num = 115; default: jay_num = 125;
          endcase
        end else if (b == 4) begin
          case (aq)
            0: jay_num = 92; 1: jay_num = 94; 2: jay_num = 96;
            3: jay_num = 98; 4: jay_num = 102; 5: jay_num = 104;
            6: jay_num = 106; 7: jay_num = 108; default: jay_num = 112;
          endcase
        end else begin
          ell = 0;
          for (k = 0; k < 11; k = k + 1)
            if (((aq + 1) >> k) != 0) ell = k;
          if      (ell == 0)  jay_num = 95;
          else if (ell == 1)  jay_num = 98;
          else if (ell <= 3)  jay_num = 102;
          else if (ell <= 7)  jay_num = 105;
          else if (ell <= 15) jay_num = 110;
          else                jay_num = 115;
        end
      end
    end
  endfunction

  // RH_A half-away-from-zero on exact integers (GAP-1), for directed checks.
  function automatic longint rh_a(input longint n, input longint d);
    longint m, q;
    begin
      m = (n < 0) ? -n : n;
      q = (2 * m + d) / (2 * d);
      rh_a = (n < 0) ? -q : q;
    end
  endfunction

  // ---- Coverage counters (exact deterministic closure below) --------------
  integer cov_reset   = 0;  // lanes checked after synchronous reset
  integer cov_gate    = 0;  // pre-ready i_valid pulses ignored (INT lane)
  integer cov_init    = 0;  // measured 117-cycle inits
  integer cov_declat  = 0;  // decoder +3 latency checks
  integer cov_enclat  = 0;  // encoder exact-latency checks
  integer cov_busy    = 0;  // mid-busy altered-stimulus rejection events
  integer cov_lock    = 0;  // enc/dec full-state lockstep comparisons
  integer cov_b1      = 0;  // B=1 directed mid-rise / Jayant checks
  integer cov_jayant  = 0;  // directed Jayant table / ell-regime D checks
  integer cov_clamp   = 0;  // directed Q/D saturation-clamp checks
  integer cov_tri     = 0;  // stability-triangle boundary observations
  integer cov_tie     = 0;  // GAP-1 half-away tie checks
  integer cov_relock  = 0;  // relock events (anchor clamp / preserve / abort)
  integer cov_prng    = 0;  // PRNG state bit-exact checks (incl. across relock)
  integer cov_sweep   = 0;  // CAP-emitted deterministic sweep samples

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  task automatic tick;
    begin
      @(posedge clk); #1;
    end
  endtask

  // ---- Snapshots (signed extraction into TB integers) ----------------------
  longint e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq;
  longint d_q, d_sh, d_a1, d_a2, d_d, d_s1, d_s2, d_pq;
  longint i_q, i_sh, i_a1, i_a2, i_d, i_s1, i_s2, i_pq;
  integer dec_idx [0:N_LANE-1];   // per-lane CAP DEC sequence number

  task automatic snap_enc(input integer lane);
    reg signed [10:0] q, pq;
    reg signed [31:0] sh, s1, s2;
    reg signed [12:0] a1, a2;
    begin
      q  = $signed(enc_qb[lane*11 +: 11]);
      pq = $signed(enc_pqb[lane*11 +: 11]);
      sh = $signed(enc_shb[lane*32 +: 32]);
      s1 = $signed(enc_s1b[lane*32 +: 32]);
      s2 = $signed(enc_s2b[lane*32 +: 32]);
      a1 = $signed(enc_a1b[lane*13 +: 13]);
      a2 = $signed(enc_a2b[lane*13 +: 13]);
      e_q = q; e_pq = pq; e_sh = sh; e_s1 = s1; e_s2 = s2;
      e_a1 = a1; e_a2 = a2; e_d = enc_db[lane*35 +: 35];
    end
  endtask

  task automatic snap_dec(input integer lane);
    reg signed [10:0] pq;
    reg signed [31:0] sh, s1, s2;
    reg signed [12:0] a1, a2;
    begin
      pq = $signed(dec_pqb[lane*11 +: 11]);
      sh = $signed(dec_shb[lane*32 +: 32]);
      s1 = $signed(dec_s1b[lane*32 +: 32]);
      s2 = $signed(dec_s2b[lane*32 +: 32]);
      a1 = $signed(dec_a1b[lane*13 +: 13]);
      a2 = $signed(dec_a2b[lane*13 +: 13]);
      d_pq = pq; d_sh = sh; d_s1 = s1; d_s2 = s2;
      d_a1 = a1; d_a2 = a2; d_d = dec_db[lane*35 +: 35];
    end
  endtask

  task automatic snap_int;
    begin
      i_q = int_q_w; i_pq = int_pq_w; i_sh = int_sh_w;
      i_s1 = int_s1_w; i_s2 = int_s2_w;
      i_a1 = int_a1_w; i_a2 = int_a2_w; i_d = int_d_w;
    end
  endtask

  task automatic check_lock(input integer lane);
    begin
      check(e_sh == d_sh && e_a1 == d_a1 && e_a2 == d_a2 &&
            e_d == d_d && e_s1 == d_s1 && e_s2 == d_s2 && e_pq == d_pq,
            $sformatf("enc/dec lockstep lost lane=%0d", lane));
      cov_lock = cov_lock + 1;
    end
  endtask

  // ---- Reset ---------------------------------------------------------------
  task automatic do_reset;
    integer l;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      enc_valid = 7'd0; dec_valid = 7'd0; int_valid = 1'b0;
      enc_relock = 7'd0; dec_relock = 7'd0; int_relock = 1'b0;
      enc_av = 7'd0; dec_av = 7'd0; int_av = 1'b0;
      int_init = 1'b0;
      tick;
      check(enc_ov === 7'd0 && dec_ov === 7'd0 && int_ov === 1'b0,
            "reset: o_valid must clear");
      for (l = 0; l < N_LANE; l = l + 1) begin
        dec_idx[l] = 0;
        snap_enc(l); snap_dec(l);
        check(e_sh == 0 && e_a1 == 0 && e_a2 == 0 && e_s1 == 0 &&
              e_s2 == 0 && e_pq == 0 && e_d == D_MIN,
              $sformatf("reset: enc state lane=%0d", l));
        check(d_sh == 0 && d_a1 == 0 && d_a2 == 0 && d_s1 == 0 &&
              d_s2 == 0 && d_pq == 0 && d_d == D_MIN,
              $sformatf("reset: dec state lane=%0d", l));
        check(enc_busy[l] === 1'b0 && dec_busy[l] === 1'b0,
              $sformatf("reset: EXT lanes idle lane=%0d", l));
        cov_reset = cov_reset + 1;
      end
      snap_int;
      check(i_sh == 0 && i_a1 == 0 && i_a2 == 0 && i_s1 == 0 &&
            i_s2 == 0 && i_pq == 0 && i_d == D_MIN,
            "reset: INT state engine must clear");
      check(int_ready === 1'b0 && int_busy === 1'b1 && int_state === 32'd0,
            "reset: INT prng not ready, busy, state 0");
      cov_reset = cov_reset + 1;
      tick;
      @(negedge clk); rst_n = 1'b1;
      tick;
      for (l = 0; l < N_LANE; l = l + 1)
        check(enc_busy[l] === 1'b0, "reset: EXT lane idle after release");
      check(int_ready === 1'b0 && int_busy === 1'b1,
            "reset: INT stays gated until init");
    end
  endtask

  // ---- EXT encoder sample: measure latency, assert exact rule --------------
  // exp_lat >= 0: assert measured latency == exp_lat (directed corners).
  // exp_lat <  0: assert the rule from the observed q (7 for B=1 or q at
  //               Q_MAX/Q_MIN, else B+6) -- used by the deterministic sweep.
  task automatic enc_run(input integer lane, input integer x, input integer t,
                         input integer exp_lat, input bit inject);
    integer k, b, qmax, qmin;
    begin
      b = bl_val(lane);
      qmax = (1 << (b - 1)) - 1;
      qmin = -(1 << (b - 1));
      @(negedge clk);
      enc_x[lane*25 +: 25] = x[24:0];
      enc_t[lane*17 +: 17] = t[16:0];
      enc_valid[lane] = 1'b1;
      tick;                              // accept edge E
      @(negedge clk); enc_valid[lane] = 1'b0;
      check(enc_busy[lane] === 1'b1 && enc_ov[lane] === 1'b0,
            $sformatf("enc lane=%0d: busy right after accept", lane));
      k = 0;
      while (enc_ov[lane] !== 1'b1) begin
        if (inject && (k == 1)) begin
          @(negedge clk);
          enc_valid[lane] = 1'b1;        // altered stimulus while busy
          enc_x[lane*25 +: 25] = 25'h0AAAAAA;
          enc_t[lane*17 +: 17] = 17'h15555;
        end
        tick;
        k = k + 1;
        if (inject && (k == 2)) begin
          @(negedge clk); enc_valid[lane] = 1'b0;
          cov_busy = cov_busy + 1;
        end
        if (k > 64) $fatal(1, "FAIL: enc o_valid timeout lane=%0d", lane);
        if (enc_ov[lane] !== 1'b1)
          check(enc_busy[lane] === 1'b1,
                $sformatf("enc lane=%0d: busy at +%0d", lane, k));
      end
      check(enc_busy[lane] === 1'b0,
            $sformatf("enc lane=%0d: busy must drop with o_valid", lane));
      snap_enc(lane);
      if (exp_lat >= 0)
        check(k == exp_lat,
              $sformatf("enc lane=%0d: latency %0d != exp %0d", lane, k, exp_lat));
      else if (b == 1)
        check(k == 7, $sformatf("enc lane=%0d: B=1 latency must be 7", lane));
      else if (e_q == qmax || e_q == qmin)
        check(k == 7,
              $sformatf("enc lane=%0d: saturating latency must be 7", lane));
      else
        check(k == b + 6,
              $sformatf("enc lane=%0d: non-sat latency must be B+6=%0d", lane, b + 6));
      cov_enclat = cov_enclat + 1;
      tick;
      check(enc_ov[lane] === 1'b0,
            $sformatf("enc lane=%0d: o_valid must be a 1-cycle pulse", lane));
    end
  endtask

  // ---- Standalone decoder sample: +3 latency, busy gating ------------------
  task automatic dec_run(input integer lane, input integer q, input bit inject);
    begin
      @(negedge clk);
      dec_q[lane*11 +: 11] = q[10:0];
      dec_valid[lane] = 1'b1;
      tick;                              // accept edge E
      @(negedge clk);                    // E.5: altered stimulus sampled at E+1
      if (inject) begin
        dec_valid[lane] = 1'b1;
        dec_q[lane*11 +: 11] = ~q[10:0];
      end else begin
        dec_valid[lane] = 1'b0;
      end
      check(dec_busy[lane] === 1'b1 && dec_ov[lane] === 1'b0,
            $sformatf("dec lane=%0d: busy right after accept", lane));
      tick;                              // E+1 (altered i_valid ignored: busy)
      @(negedge clk);
      dec_valid[lane] = 1'b0;
      dec_q[lane*11 +: 11] = q[10:0];
      if (inject) cov_busy = cov_busy + 1;
      check(dec_busy[lane] === 1'b1 && dec_ov[lane] === 1'b0,
            $sformatf("dec lane=%0d: busy at +1", lane));
      tick;                              // E+2
      check(dec_busy[lane] === 1'b1 && dec_ov[lane] === 1'b0,
            $sformatf("dec lane=%0d: busy at +2", lane));
      tick;                              // E+3
      check(dec_ov[lane] === 1'b1 && dec_busy[lane] === 1'b0,
            $sformatf("dec lane=%0d: o_valid must pulse at +3", lane));
      snap_dec(lane);
      d_q = q;
      cov_declat = cov_declat + 1;
      $display("CAP DEC lane=%0d idx=%0d q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
               lane, dec_idx[lane], q, d_sh, d_a1, d_a2, d_d, d_s1, d_s2, d_pq);
      dec_idx[lane] = dec_idx[lane] + 1;
      tick;                              // E+4
      check(dec_ov[lane] === 1'b0,
            $sformatf("dec lane=%0d: o_valid must be a 1-cycle pulse", lane));
    end
  endtask

  // ---- Relock (enc + dec of one lane together, re-syncs lockstep) ----------
  task automatic do_relock(input integer lane, input bit av,
                           input longint anchor, input longint exp_d);
    begin
      @(negedge clk);
      enc_anchor[lane*35 +: 35] = anchor[34:0];
      dec_anchor[lane*35 +: 35] = anchor[34:0];
      enc_av[lane] = av; dec_av[lane] = av;
      enc_relock[lane] = 1'b1; dec_relock[lane] = 1'b1;
      tick;
      @(negedge clk);
      enc_relock[lane] = 1'b0; dec_relock[lane] = 1'b0;
      enc_av[lane] = 1'b0; dec_av[lane] = 1'b0;
      snap_enc(lane); snap_dec(lane);
      check(e_a1 == 0 && e_a2 == 0 && e_s1 == 0 && e_s2 == 0 && e_pq == 0,
            $sformatf("relock: enc state must zero lane=%0d", lane));
      check(d_a1 == 0 && d_a2 == 0 && d_s1 == 0 && d_s2 == 0 && d_pq == 0,
            $sformatf("relock: dec state must zero lane=%0d", lane));
      check(e_d == exp_d && d_d == exp_d,
            $sformatf("relock: delta lane=%0d exp=%0d", lane, exp_d));
      check(enc_busy[lane] === 1'b0 && dec_busy[lane] === 1'b0 &&
            enc_ov[lane] === 1'b0 && dec_ov[lane] === 1'b0,
            $sformatf("relock: idle, no valid lane=%0d", lane));
      cov_relock = cov_relock + 1;
      $display("CAP REL kind=ext lane=%0d av=%0d anchor=%0d", lane, av, anchor);
    end
  endtask

  // ---- INT lane helpers ------------------------------------------------------
  reg [31:0] g_state;      // golden xorshift32 state (post-warmup)

  task automatic int_run(input integer x, input integer exp_lat, input bit inject);
    integer k;
    reg [31:0] u1, u2;
    begin
      @(negedge clk);
      int_x = x[24:0];
      int_valid = 1'b1;
      tick;                              // accept edge E: pair_stb advances PRNG
      @(negedge clk); int_valid = 1'b0;
      u1 = g_xs32(g_state); u2 = g_xs32(u1);
      g_state = u2;
      check(int_state === u2, "INT: prng_state_o must advance exactly one pair");
      cov_prng = cov_prng + 1;
      check(int_busy === 1'b1 && int_ov === 1'b0,
            "INT: busy right after accept");
      k = 0;
      while (int_ov !== 1'b1) begin
        if (inject && (k == 1)) begin
          @(negedge clk);
          int_valid = 1'b1; int_x = 25'h1555555;
        end
        tick;
        k = k + 1;
        if (inject && (k == 2)) begin
          @(negedge clk); int_valid = 1'b0;
          cov_busy = cov_busy + 1;
        end
        if (k > 64) $fatal(1, "FAIL: INT o_valid timeout");
        if (int_ov !== 1'b1)
          check(int_busy === 1'b1, $sformatf("INT: busy at +%0d", k));
      end
      check(int_busy === 1'b0, "INT: busy must drop with o_valid");
      snap_int;
      if (exp_lat >= 0)
        check(k == exp_lat, $sformatf("INT: latency %0d != exp %0d", k, exp_lat));
      else if (i_q == 511 || i_q == -512)
        check(k == 7, "INT: saturating latency must be 7");
      else
        check(k == 16, "INT: non-sat latency must be B+6=16");
      cov_enclat = cov_enclat + 1;
      tick;
      check(int_ov === 1'b0, "INT: o_valid must be a 1-cycle pulse");
      check(int_state === g_state, "INT: PRNG must not advance after accept");
      $display("CAP INT idx=%0d x=%0d q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d state=%08x",
               cov_sweep, x, i_q, i_sh, i_a1, i_a2, i_d, i_s1, i_s2, i_pq,
               int_state);
      cov_sweep = cov_sweep + 1;
    end
  endtask

  task automatic int_do_relock(input bit av, input longint anchor,
                            input longint exp_d);
    reg [31:0] pre_state;
    begin
      pre_state = g_state;
      @(negedge clk);
      int_anchor = anchor[34:0];
      int_av = av; int_relock = 1'b1;
      tick;
      @(negedge clk);
      int_relock = 1'b0; int_av = 1'b0;
      snap_int;
      check(i_a1 == 0 && i_a2 == 0 && i_s1 == 0 && i_s2 == 0 && i_pq == 0,
            "INT relock: state must zero");
      check(i_d == exp_d, $sformatf("INT relock: delta exp=%0d", exp_d));
      check(int_busy === 1'b0 && int_ov === 1'b0 && int_ready === 1'b1,
            "INT relock: idle, ready, no valid");
      check(int_state === pre_state,
            "INT relock: PRNG state must be untouched (GAP-3/C3)");
      cov_relock = cov_relock + 1;
      cov_prng = cov_prng + 1;
      $display("CAP REL kind=int lane=0 av=%0d anchor=%0d", av, anchor);
    end
  endtask

  // ---- Watchdog --------------------------------------------------------------
  initial begin
    #8000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // ---- Stimulus ----------------------------------------------------------------
  integer l, k, b, qv;
  longint exp_d, pre_d, enc_pre, xv, tv;
  integer limc;
  integer tri_a2neg, tri_a1neg;
  reg [31:0] u1, u2;

  initial begin
    // ==== Phase 0: reset state & EXT readiness ==============================
    do_reset;

    // ==== Phase 1: INT PRNG readiness gating ================================
    repeat (3) begin
      @(negedge clk); int_valid = 1'b1; int_x = 25'd12345;
      tick;
      @(negedge clk); int_valid = 1'b0;
      check(int_ov === 1'b0 && int_state === 32'd0 && int_ready === 1'b0,
            "gate: pre-init i_valid ignored");
      snap_int;
      check(i_d == D_MIN && i_a1 == 0 && i_s1 == 0,
            "gate: state engine untouched pre-init");
      cov_gate = cov_gate + 1;
    end
    @(negedge clk); int_sid = INT_SID; int_init = 1'b1;
    tick;                                // cycle 1 samples init_start
    @(negedge clk); int_init = 1'b0;
    k = 1;
    check(int_ready === 1'b0 && int_busy === 1'b1, "init: not ready at start");
    while (int_ready !== 1'b1) begin
      if (k == 40) begin
        @(negedge clk); int_valid = 1'b1; int_x = 25'd999;
      end
      tick;
      k = k + 1;
      if (k == 41) begin
        @(negedge clk); int_valid = 1'b0;
        check(int_state === 32'd0, "gate: mid-init i_valid ignored");
        cov_gate = cov_gate + 1;
      end
      if (k > 200) $fatal(1, "FAIL: init never completed");
      if (int_ready !== 1'b1)
        check(int_busy === 1'b1, "init: busy must hold during warm-up");
    end
    check(k == INIT_LAT, "init: latency must be exactly 117 cycles");
    check(int_busy === 1'b0, "init: busy must drop when ready");
    g_state = g_warm(g_seed(BASE_SEED, INT_SID));
    check(int_state === g_state, "init: post-warmup state must match golden");
    cov_init = cov_init + 1;
    $display("CAP INIT sid=%0d state=%08x", INT_SID, int_state);

    // ==== Phase 2: directed encoder/decoder corners per lane ================
    for (l = 0; l < N_LANE; l = l + 1) begin
      b = bl_val(l);

      // -- B=1 mid-rise: N==0 -> +1, N<0 -> -1, RH_A(q*D,2^11); Jayant 110/90
      if (b == 1) begin
        enc_run(l, 0, 0, 7, 0);          // N == 0 -> q = +1 (C2 mid-rise)
        check(e_q == 1, "B1: N==0 must quantize to +1");
        check(e_sh == 1, "B1: r_hat must be RH_A(+1*1024,2^11)=1 (0.5 LSB)");
        check(e_d == D_MIN, "B1: 90/100 of 1024 = 922 clamps up to D_MIN");
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=0 x=0 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_b1 = cov_b1 + 1; cov_tie = cov_tie + 1;
        enc_run(l, -1, 0, 7, 0);         // N < 0 -> q = -1
        check(e_q == -1, "B1: N<0 must quantize to -1");
        check(e_sh == -1, "B1: pred=0 + RH_A(-1024,2^11) = -1");
        check(e_d == D_MIN, "B1: disagreement 90/100 of 1024 clamps to D_MIN");
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=1 x=-1 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_b1 = cov_b1 + 1;
        // Jayant 110/90 at anchored D=10000 (above D_MIN so no clamping).
        do_relock(l, 1'b1, 10000, 10000);
        enc_run(l, 100000, 0, 7, 0);     // q=+1, prev_q=0 -> 90: D=9000
        check(e_q == 1 && e_d == 9000,
              "B1: prev_q=0 -> 90/100 of 10000 = 9000");
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=2 x=100000 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_b1 = cov_b1 + 1;
        enc_run(l, 100000, 0, 7, 0);     // q=+1, prev_q=+1 -> 110: D=9900
        check(e_q == 1 && e_d == 9900,
              "B1: sign agreement -> 110/100 of 9000 = 9900");
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=5 x=100000 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_jayant = cov_jayant + 1;
        enc_run(l, -100000, 0, 7, 0);    // q=-1, prev_q=+1 -> 90: D=8910
        check(e_q == -1 && e_d == 8910,
              "B1: sign disagreement -> 90/100 of 9900 = 8910");
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=6 x=-100000 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_jayant = cov_jayant + 1;
      end

      // -- Non-saturating latency B+6 with mid-busy rejection (B>=2) --------
      if (b >= 2) begin
        xv = (b == 2) ? 0 : ((b == 3) ? 2 : ((b == 4) ? 5 :
             ((b == 6) ? 20 : ((b == 7) ? 40 : 300))));
        enc_run(l, xv, 0, b + 6, 1);
        dec_run(l, e_q, 1); check_lock(l);
        $display("CAP ENC lane=%0d idx=0 x=%0d t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, xv, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        // Saturating paths: latency 7 for both signs (Q_MAX / Q_MIN).
        enc_run(l, 16777215, 0, 7, 1);
        check(e_q == (1 << (b - 1)) - 1,
              $sformatf("B%0d: positive saturation must hit Q_MAX", b));
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=1 x=16777215 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_clamp = cov_clamp + 1;
        enc_run(l, -16777216, 0, 7, 0);
        check(e_q == -(1 << (b - 1)),
              $sformatf("B%0d: negative saturation must hit Q_MIN", b));
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=2 x=-16777216 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_clamp = cov_clamp + 1;
      end

      // -- GAP-1 quotient tie: D=2048, x=1, pred=0 -> N/P = 1024/2048 = 0.5
      // -> q = +1 (half-away). Non-saturating for B>=3 (q=1 < Q_MAX).
      if (b >= 3) begin
        do_relock(l, 1'b1, 2048, 2048);
        enc_run(l, 1, 0, b + 6, 0);
        check(e_q == 1, $sformatf("B%0d: GAP-1 quotient tie 0.5 -> +1", b));
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=3 x=1 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_tie = cov_tie + 1;
      end

      // -- D_MIN clamp: repeated q=0 shrinks D onto 1024 and holds ----------
      do_relock(l, 1'b1, 4096, 4096);
      for (k = 0; k < 32; k = k + 1) begin
        dec_run(l, 0, 0);
      end
      check(d_d == D_MIN, $sformatf("B%0d: D must clamp at D_MIN", b));
      cov_clamp = cov_clamp + 1;

      // -- D_MAX clamp: anchor at D_MAX, a growing Jayant step must hold ----
      // B>=2: one q with num>100 grows past D_MAX -> clamps. B=1: q=1 needs
      // sign agreement (prev_q=+1) to grow, so run 4 steps (90,110,110,110).
      do_relock(l, 1'b1, d_max_val(b), d_max_val(b));
      if (b == 1) begin
        for (k = 0; k < 4; k = k + 1) dec_run(l, 1, 0);
      end else begin
        case (b)
          2: qv = -2; 3: qv = -4; 4: qv = -8;
          6: qv = 31; 7: qv = 63; default: qv = 511;
        endcase
        dec_run(l, qv, 0);
      end
      check(d_d == d_max_val(b),
            $sformatf("B%0d: D must clamp at D_MAX", b));
      cov_clamp = cov_clamp + 1;

      // -- Jayant table branches (B in {2,3,4}) / ell regimes (B>=6) --------
      // Fresh anchor 100000 keeps every scaled D strictly inside (D_MIN,D_MAX)
      // so each branch checks the exact RH_A(D*num,100) value.
      if (b >= 2 && b <= 4) begin
        for (k = 0; k <= (1 << (b - 1)); k = k + 1) begin
          do_relock(l, 1'b1, 100000, 100000);
          dec_run(l, k, 0);
          exp_d = rh_a(100000 * jay_num(b, k, 0), 100);
          check(d_d == exp_d,
                $sformatf("B%0d: Jayant |q|=%0d D exp=%0d", b, k, exp_d));
          cov_jayant = cov_jayant + 1;
          do_relock(l, 1'b1, 100000, 100000);
          dec_run(l, -k, 0);
          exp_d = rh_a(100000 * jay_num(b, -k, 0), 100);
          check(d_d == exp_d,
                $sformatf("B%0d: Jayant q=%0d D exp=%0d", b, -k, exp_d));
          cov_jayant = cov_jayant + 1;
        end
      end
      if (b >= 6) begin
        // ell = floor(log2(|q|+1)) boundaries reachable within QW = BITS+1
        // (|q| <= 2^(B-1)). ell>=16 is unreachable for any supported width.
        for (k = 0; k < 14; k = k + 1) begin
          case (k)
            0: qv = 0;   1: qv = 1;   2: qv = 2;   3: qv = 6;
            4: qv = 7;   5: qv = 31;  6: qv = 63;  7: qv = 64;
            8: qv = 126; 9: qv = 127; 10: qv = 254; 11: qv = 255;
            12: qv = 510; default: qv = 511;
          endcase
          if (qv <= (1 << (b - 1)) - 1) begin
            do_relock(l, 1'b1, 100000, 100000);
            dec_run(l, qv, 0);
            exp_d = rh_a(100000 * jay_num(b, qv, 0), 100);
            check(d_d == exp_d,
                  $sformatf("B%0d: ell-regime q=%0d D exp=%0d", b, qv, exp_d));
            cov_jayant = cov_jayant + 1;
          end
          if (qv != 0 && qv <= (1 << (b - 1))) begin
            do_relock(l, 1'b1, 100000, 100000);
            dec_run(l, -qv, 0);
            exp_d = rh_a(100000 * jay_num(b, -qv, 0), 100);
            check(d_d == exp_d,
                  $sformatf("B%0d: ell-regime q=%0d D exp=%0d", b, -qv, exp_d));
            cov_jayant = cov_jayant + 1;
          end
        end
      end

      // -- r_hat GAP-1 ties: D=1536, q=+-1 -> +-1.5 (B>=2) / +-0.75 (B=1) ---
      do_relock(l, 1'b1, 1536, 1536);
      dec_run(l, 1, 0);
      check(d_sh == ((b == 1) ? 1 : 2),
            $sformatf("B%0d: r_hat GAP-1 tie at D=1536", b));
      cov_tie = cov_tie + 1;
      do_relock(l, 1'b1, 1536, 1536);
      dec_run(l, -1, 0);
      check(d_sh == ((b == 1) ? -1 : -2),
            $sformatf("B%0d: r_hat GAP-1 negative tie at D=1536", b));
      cov_tie = cov_tie + 1;

      // -- Predictor GAP-1 tie (B=2 keeps D constant: q=1 -> num=100):
      // anchor D=2048 -> q=1 gives r_hat=2. With q=1 repeated, s1=s2=2 and
      // pred=RH_A(2*(A1+A2),2^11) stays 0 while A1+A2 < 512; A1 += 2 each
      // step, A2 += 1 from the second step. After the initial q=1 plus 171
      // more: A1=342, A2=170 -> A1*s1+A2*s2 = 2*512 = 1024 = 2^11*0.5 -> tie.
      // A q=0 step then emits sh = pred = RH_A(1024,2^11) = 1 (half-away).
      // Predictor ties for other widths are verified bit-exact by the Python
      // cross-check on every CAP record (triangle drives hit many ties).
      if (b == 2) begin
        do_relock(l, 1'b1, 2048, 2048);
        dec_run(l, 1, 0);                // s1=2, s2=0, A1=0, A2=0
        for (k = 0; k < 171; k = k + 1) dec_run(l, 1, 0);
        check(d_a1 == 342 && d_a2 == 170 && d_s1 == 2 && d_s2 == 2,
              $sformatf("B%0d: predictor-tie setup state", b));
        dec_run(l, 0, 0);                // sh = RH_A(1024, 2^11) = 1 (tie)
        check(d_sh == 1,
              $sformatf("B%0d: predictor GAP-1 tie RH_A(1024,2^11)=1", b));
        cov_tie = cov_tie + 1;
      end

      // -- Stability triangle: rail A2 to +1536 with A1 at +(1945-A2) (stable
      // endpoint), then drive A2 to -1536 and observe A1 against -(1945-A2).
      // A2 += sign(q)*sign(s2); A1 += 2*sign(q)*sign(s1). Picking q = sign(s2)
      // grows A2; q = -sign(s2) shrinks it, independent of predictor feedback.
      // Anchor D=65536 keeps r_hat large so sh rarely crosses zero (no stalls).
      do_relock(l, 1'b1, 65536, 65536);
      dec_run(l, 1, 0);                  // seed s1 > 0
      for (k = 0; k < N_TRI; k = k + 1) begin
        if (d_s2 < 0) dec_run(l, -1, 0); else dec_run(l, 1, 0);
      end
      check(d_a2 == A2_MAX, $sformatf("B%0d: A2 must clamp at +1536", b));
      limc = A1_BASE - A2_MAX;
      check(d_a1 == limc, $sformatf("B%0d: A1 must clamp at +(1945-A2)", b));
      cov_tri = cov_tri + 1;
      // Reverse: shrink A2 to -1536 (q = -sign(s2)).
      tri_a2neg = 0;
      for (k = 0; k < N_TRI; k = k + 1) begin
        if (d_s2 > 0) dec_run(l, -1, 0); else dec_run(l, 1, 0);
        if (d_a2 == -A2_MAX) tri_a2neg = tri_a2neg + 1;
      end
      check(tri_a2neg > 0, $sformatf("B%0d: A2 -1536 clamp must activate", b));
      // Push A1 to -(1945-A2) with q = -sign(s1); observe both boundaries.
      tri_a1neg = 0; tri_a2neg = 0;
      for (k = 0; k < N_TRI; k = k + 1) begin
        if (d_s1 > 0) dec_run(l, -1, 0); else dec_run(l, 1, 0);
        if (d_a2 == -A2_MAX) tri_a2neg = tri_a2neg + 1;
        if (d_a1 == -(A1_BASE - d_a2)) tri_a1neg = tri_a1neg + 1;
      end
      check(tri_a1neg > 0, $sformatf("B%0d: A1 -(1945-A2) clamp must activate", b));
      check(tri_a2neg > 0, $sformatf("B%0d: A2 -1536 must re-activate", b));
      cov_tri = cov_tri + 1;

      // -- C3 relock edges: anchor clamps, in-range load, delta preserve ----
      do_relock(l, 1'b1, 0, D_MIN);                  // below D_MIN -> clamp up
      do_relock(l, 1'b1, d_max_val(b) + 1, d_max_val(b)); // above D_MAX -> clamp
      do_relock(l, 1'b1, 12345, 12345);              // valid in-range anchor
      enc_pre = e_d;                                 // encoder D (no enc sample yet)
      dec_run(l, 0, 0);                              // q=0 shrinks D (all widths)
      pre_d = d_d;
      check(pre_d != 12345, "relock-preserve: D must have moved first");
      // av=0 relock preserves each lane's own D (enc=12345, dec=pre_d).
      @(negedge clk);
      enc_relock[l] = 1'b1; dec_relock[l] = 1'b1;
      enc_av[l] = 1'b0; dec_av[l] = 1'b0;
      tick;
      @(negedge clk);
      enc_relock[l] = 1'b0; dec_relock[l] = 1'b0;
      snap_enc(l); snap_dec(l);
      check(e_a1 == 0 && e_a2 == 0 && e_s1 == 0 && e_s2 == 0 && e_pq == 0,
            "relock-preserve: enc state zeroed");
      check(d_a1 == 0 && d_a2 == 0 && d_s1 == 0 && d_s2 == 0 && d_pq == 0,
            "relock-preserve: dec state zeroed");
      check(e_d == enc_pre, "relock-preserve: enc D held");
      check(d_d == pre_d, "relock-preserve: dec D held");
      check(enc_busy[l] === 1'b0 && dec_busy[l] === 1'b0 &&
            enc_ov[l] === 1'b0 && dec_ov[l] === 1'b0,
            "relock-preserve: idle, no valid");
      cov_relock = cov_relock + 1;
      $display("CAP REL kind=ext lane=%0d av=0 anchor=0", l);

      // -- Mid-transaction relock abort: enc busy, dec busy ------------------
      @(negedge clk);
      enc_x[l*25 +: 25] = 25'd777;
      enc_t[l*17 +: 17] = 17'd0;
      enc_valid[l] = 1'b1;
      dec_q[l*11 +: 11] = 11'd3;
      dec_valid[l] = 1'b1;
      tick;                              // both accept
      @(negedge clk);
      enc_valid[l] = 1'b0; dec_valid[l] = 1'b0;
      tick;                              // +1: both mid-pipeline
      check(enc_busy[l] === 1'b1 && dec_busy[l] === 1'b1,
            "abort: both lanes must be busy mid-transaction");
      @(negedge clk);
      enc_relock[l] = 1'b1; dec_relock[l] = 1'b1;
      enc_av[l] = 1'b1; dec_av[l] = 1'b1;
      enc_anchor[l*35 +: 35] = 35'd2048;
      dec_anchor[l*35 +: 35] = 35'd2048;
      tick;
      @(negedge clk);
      enc_relock[l] = 1'b0; dec_relock[l] = 1'b0;
      enc_av[l] = 1'b0; dec_av[l] = 1'b0;
      check(enc_busy[l] === 1'b0 && dec_busy[l] === 1'b0,
            "abort: relock must return both lanes to idle");
      check(enc_ov[l] === 1'b0 && dec_ov[l] === 1'b0,
            "abort: no o_valid from aborted transaction");
      snap_enc(l); snap_dec(l);
      check(e_d == 2048 && d_d == 2048 && e_a1 == 0 && d_a1 == 0 &&
            e_s1 == 0 && d_s1 == 0 && e_pq == 0 && d_pq == 0,
            "abort: anchor loaded, state zeroed");
      repeat (20) begin
        tick;
        check(enc_ov[l] === 1'b0 && dec_ov[l] === 1'b0,
              "abort: aborted sample must never emit o_valid");
      end
      cov_relock = cov_relock + 1;
      $display("CAP REL kind=ext lane=%0d av=1 anchor=2048", l);
      // lane is idle and usable again (D=2048: x=0 -> q=0 non-sat for B>=3;
      // B=2 q=0 non-sat lat 8; B=1 lat 7)
      enc_run(l, 0, 0, (b == 1) ? 7 : ((b == 2) ? 8 : b + 6), 0);
      dec_run(l, e_q, 0); check_lock(l);
      $display("CAP ENC lane=%0d idx=4 x=0 t=0 q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
               l, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
    end

    // ==== Phase 3: deterministic EXT sweep with relock ======================
    for (l = 0; l < N_LANE; l = l + 1) begin
      b = bl_val(l);
      do_relock(l, 1'b1, D_MIN, D_MIN);
      for (k = 0; k < N_SWEEP; k = k + 1) begin
        if (k == 8)  do_relock(l, 1'b1, 150 << 10, 150 << 10);
        if (k == 12) begin
          snap_enc(l);
          do_relock(l, 1'b0, 0, e_d);
        end
        // deterministic full-scale-mixed stimulus (TB choice)
        xv = ((k * 64'd2654435761) ^ (l * 97 + 12345)) % 16777216;
        if (k % 3 == 0) xv = -xv;
        tv = ((k * 40503 + l * 7919) % 131072) - 65536;
        enc_run(l, xv, tv, -1, (k == 3));   // auto latency rule (sat or B+6)
        dec_run(l, e_q, 0); check_lock(l);
        $display("CAP ENC lane=%0d idx=%0d x=%0d t=%0d q=%0d shat=%0d a1=%0d a2=%0d d=%0d s1=%0d s2=%0d pq=%0d",
                 l, 100 + k, xv, tv, e_q, e_sh, e_a1, e_a2, e_d, e_s1, e_s2, e_pq);
        cov_sweep = cov_sweep + 1;
      end
    end

    // ==== Phase 4: INT sweep across relock (PRNG free-run) ==================
    int_do_relock(1'b1, D_MIN, D_MIN);
    for (k = 0; k < N_INT; k = k + 1) begin
      if (k == 8)  int_do_relock(1'b1, 300 << 10, 300 << 10);
      if (k == 16) int_do_relock(1'b0, 0, i_d);
      xv = ((k * 64'd2246822519) ^ 64'd305419896) % 16777216;
      if (k % 4 == 1) xv = -xv;
      int_run(xv, -1, (k == 5));
    end
    // Mid-transaction INT relock abort (PRNG must keep its state).
    @(negedge clk); int_x = 25'd4242; int_valid = 1'b1;
    tick;
    @(negedge clk); int_valid = 1'b0;
    u1 = g_xs32(g_state); u2 = g_xs32(u1);
    g_state = u2;                        // the aborted accept consumed one pair
    check(int_state === u2, "INT abort: PRNG advanced at accept");
    tick;
    check(int_busy === 1'b1, "INT abort: must be mid-transaction");
    @(negedge clk);
    int_anchor = 35'd4096; int_av = 1'b1; int_relock = 1'b1;
    tick;
    @(negedge clk); int_relock = 1'b0; int_av = 1'b0;
    check(int_busy === 1'b0 && int_ov === 1'b0 && int_ready === 1'b1,
          "INT abort: clean idle, no valid");
    snap_int;
    check(i_d == 4096 && i_a1 == 0 && i_s1 == 0 && i_pq == 0,
          "INT abort: anchor loaded, state zeroed");
    check(int_state === g_state, "INT abort: PRNG state untouched by relock");
    repeat (20) begin
      tick;
      check(int_ov === 1'b0, "INT abort: aborted sample must never emit");
    end
    cov_relock = cov_relock + 1;
    cov_prng = cov_prng + 1;
    $display("CAP REL kind=int lane=0 av=1 anchor=4096 prng_skip=1");
    // PRNG keeps running bit-exact after the abort: 4 more samples.
    for (k = 0; k < 4; k = k + 1)
      int_run(1000 * (k + 1), -1, 0);

    // ==== Coverage closure (exact deterministic counts) =====================
    $display("COVERAGE: reset=%0d gate=%0d init=%0d declat=%0d enclat=%0d busy=%0d",
             cov_reset, cov_gate, cov_init, cov_declat, cov_enclat, cov_busy);
    $display("COVERAGE: lock=%0d b1=%0d jayant=%0d clamp=%0d tri=%0d tie=%0d",
             cov_lock, cov_b1, cov_jayant, cov_clamp, cov_tri, cov_tie);
    $display("COVERAGE: relock=%0d prng=%0d sweep=%0d",
             cov_relock, cov_prng, cov_sweep);
    check(cov_reset  == 8,     "coverage: reset lane checks");
    check(cov_gate   == 4,     "coverage: pre-ready gating pulses");
    check(cov_init   == 1,     "coverage: measured inits");
    check(cov_declat == 84668, "coverage: decoder latency checks");
    check(cov_enclat == 175,   "coverage: encoder latency checks");
    check(cov_busy   == 26,    "coverage: mid-busy rejection events");
    check(cov_lock   == 147,   "coverage: lockstep comparisons");
    check(cov_b1     == 3,     "coverage: B=1 mid-rise checks");
    check(cov_jayant == 88,    "coverage: Jayant branch checks");
    check(cov_clamp  == 26,    "coverage: Q/D clamp checks");
    check(cov_tri    == 14,    "coverage: triangle boundary observations");
    check(cov_tie    == 21,    "coverage: GAP-1 tie checks");
    check(cov_relock == 188,   "coverage: relock events");
    check(cov_prng   == 32,    "coverage: PRNG state checks");
    check(cov_sweep  == 140,   "coverage: sweep samples");
    $display("PASS: tb_adpcm_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire