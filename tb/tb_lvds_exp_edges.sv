// tb/tb_lvds_exp_edges.sv
// =============================================================================
// Task 55 (Area 6, LEX v1): lvds_exp_framer / lvds_exp_deframer lane/telemetry
// sweep and corruption matrix.  Standalone, self-checking, deterministic,
// Icarus (-g2012) compatible.  Reuses rtl/ctrl_crc16.sv verbatim inside both
// DUTs; the TB carries its own CRC-16/CCITT-FALSE reference function anchored
// to the published check value ("123456789" -> 0x29B1, see rtl/ctrl_crc16.sv).
//
// Profiles (framer + deframer pairs, parameterized harness module):
//   a: LANES=1 NSLOTS=2 TELEM_BYTES=8  (default, serial)
//   b: LANES=2 NSLOTS=2 TELEM_BYTES=0  (multi-lane, zero telemetry)
//   c: LANES=4 NSLOTS=4 TELEM_BYTES=3  (4-lane, odd telemetry byte count)
//
// Checks per profile:
//   1. round-trip: framer words bit-exact vs TB pack model, lane striping,
//      first-word latency BODY_BITS+2, frame_sync single first-word pulse,
//      contiguous out_valid, deframer in_ready 1/L throttling (LANES>1),
//      frame_valid 1-cycle pulse, crc_ok/len_match, every header field,
//      audio_slots and telem_data bit-exact.
//   2. leading garbage incl. partial preamble 0xA5 and false 0xA5C2 -> lock
//      on 0xA5C3, clean decode.
//   3. corruption matrix: single-bit flips in protocol_version, n_audio_slots
//      (crc_ok==0 AND len_match==0), audio_slots, telem_data (T>0), received
//      CRC -> frame_valid==1, crc_ok==0, flipped field recovered.
//   4. start-while-busy ignored (mid-TX, inputs perturbed), corrupted frame
//      immediately followed by a valid frame (zero gap).
//   5. mid-TX and mid-RX synchronous rst_n abort: busy/out_valid/frame_sync/
//      frame_valid/crc_ok cleared, next complete frame passes cleanly.
//
// Race-free: stimulus driven only at negedge, DUT outputs sampled at
// posedge + 1 ns.  No RTL is modified; no hierarchical RTL references.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 5 ms
//   watchdog (schedule is ~0.1 ms sim time); TB-local constants mirror
//   rtl/lvds_exp_framer.sv / rtl/lvds_exp_deframer.sv (no params/*.yaml
//   values are needed).  Garbage prefixes are fixed directed patterns that
//   contain no 0xA5C3 window and no 15-bit preamble-prefix alias at the tail.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps

// -----------------------------------------------------------------------------
// Parameterized per-profile harness: DUT pair + TB golden model + drivers.
// Tasks are invoked hierarchically from tb_lvds_exp_edges.
// -----------------------------------------------------------------------------
module lex_edge_profile #(
    parameter integer L = 1,
    parameter integer N = 2,
    parameter integer T = 8
) (
    input wire clk,
    input wire rst_n
);
  localparam integer AUD   = N * 24;
  localparam integer TELB  = T * 8;
  localparam integer TELW  = (T > 0) ? TELB : 2;
  localparam integer BODY  = 72 + AUD + TELB;
  localparam integer FBITS = 32 + BODY;
  localparam integer WORDS = FBITS / L;
  localparam integer MAXB  = 1024;
  localparam integer MAXSNAP = 8;
  localparam integer TSAFE = (TELB > 0) ? TELB : 1;  // legal select when T==0

  localparam [15:0] PREAMBLE = 16'hA5C3;
  localparam [7:0]  PN  = N;
  localparam [7:0]  PT  = T;
  localparam [1:0]  PLL = (L == 4) ? 2'd2 : (L == 2) ? 2'd1 : 2'd0;

  // ---- DUT stimulus / observation -------------------------------------------
  reg                 start = 1'b0;
  reg [3:0]           version = 4'd0;
  reg [1:0]           endpoint = 2'd0;
  reg                 fs = 1'b0;
  reg [15:0]          cap = 16'd0;
  reg [3:0]           phase = 4'd0;
  reg [23:0]          fc = 24'd0;
  reg [AUD-1:0]       audio = {AUD{1'b0}};
  reg [TELW-1:0]      telem = {TELW{1'b0}};
  reg                 in_valid = 1'b0;
  reg [L-1:0]         in_data = {L{1'b0}};

  wire                busy, out_valid, frame_sync;
  wire [L-1:0]        out_data;
  wire                in_ready, frame_valid, crc_ok, len_match;
  wire [3:0]          d_version;
  wire [1:0]          d_endpoint;
  wire                d_fs;
  wire [1:0]          d_lanes;
  wire [2:0]          d_reserved;
  wire [15:0]         d_cap;
  wire [3:0]          d_phase;
  wire [23:0]         d_fc;
  wire [7:0]          d_nslots;
  wire [7:0]          d_tlen;
  wire [AUD-1:0]      d_audio;
  wire [TELW-1:0]     d_telem;
  wire [15:0]         d_rx_crc, d_calc_crc;

  lvds_exp_framer #(.LANES(L), .NSLOTS(N), .TELEM_BYTES(T)) u_framer (
      .clk(clk), .rst_n(rst_n), .start(start),
      .protocol_version(version), .endpoint_type(endpoint), .fs_mode(fs),
      .capability_mask(cap), .tdd_phase(phase), .frame_counter(fc),
      .audio_slots(audio), .telem_data(telem),
      .busy(busy), .out_valid(out_valid), .frame_sync(frame_sync),
      .out_data(out_data)
  );

  lvds_exp_deframer #(.LANES(L), .NSLOTS(N), .TELEM_BYTES(T)) u_deframer (
      .clk(clk), .rst_n(rst_n), .in_valid(in_valid), .in_data(in_data),
      .in_ready(in_ready), .frame_valid(frame_valid), .crc_ok(crc_ok),
      .len_match(len_match),
      .protocol_version(d_version), .endpoint_type(d_endpoint), .fs_mode(d_fs),
      .lanes_log2(d_lanes), .reserved(d_reserved), .capability_mask(d_cap),
      .tdd_phase(d_phase), .frame_counter(d_fc), .n_audio_slots(d_nslots),
      .telem_len(d_tlen), .audio_slots(d_audio), .telem_data(d_telem),
      .rx_crc(d_rx_crc), .calc_crc(d_calc_crc)
  );

  // ---- coverage counters (exact counts asserted by the top module) ----------
  integer cov_frames   = 0;  // framer frames captured bit-exact
  integer cov_clean    = 0;  // clean deframe decodes checked
  integer cov_corrupt  = 0;  // corrupted frames detected (crc_ok==0)
  integer cov_noise    = 0;  // garbage-prefix recoveries
  integer cov_busyign  = 0;  // start-while-busy ignored events
  integer cov_reset    = 0;  // shared reset pulses checked (2 mid-frame per profile)
  integer cov_stalls   = 0;  // in_ready backpressure stall cycles observed

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL [L=%0d N=%0d T=%0d] at %0t: %s", L, N, T, $time, msg);
    end
  endtask

  // ---- TB golden model -------------------------------------------------------
  // CRC-16/CCITT-FALSE definition: poly 0x1021, init 0xFFFF, xorout 0,
  // MSB-first, no reflection.  Anchored to the published check value below.
  function automatic [15:0] crc16_bits(input [BODY-1:0] data,
                                       input integer nbits);
    reg [15:0] r;
    reg fb;
    integer i;
    begin
      r = 16'hFFFF;
      for (i = nbits - 1; i >= 0; i = i - 1) begin
        fb = r[15] ^ data[i];
        r = {r[14:0], 1'b0};
        if (fb) r = r ^ 16'h1021;
      end
      crc16_bits = r;
    end
  endfunction

  function automatic [FBITS-1:0] pack(input [3:0] v, input [1:0] ep,
                                      input f, input [15:0] c,
                                      input [3:0] ph, input [23:0] cnt,
                                      input [AUD-1:0] aud,
                                      input [TELW-1:0] tel);
    reg [71:0] hdr;
    reg [BODY-1:0] body;
    begin
      hdr = {v, ep, f, PLL, 3'b000, c, ph, cnt, PN, PT};
      if (T > 0) body = {hdr, aud, tel};
      else       body = {hdr, aud};
      pack = {PREAMBLE, body, crc16_bits(body, BODY)};
    end
  endfunction

  task automatic crc_selftest;
    begin
      check(crc16_bits({{(BODY-72){1'b0}}, 72'h313233343536373839}, 72)
            == 16'h29B1, "TB CRC check value 123456789 != 0x29B1");
    end
  endtask

  // ---- serial stream buffer ---------------------------------------------------
  reg stream [0:MAXB-1];
  integer slen = 0;

  task automatic push_bit(input b);
    begin
      if (slen >= MAXB) $fatal(1, "FAIL: stream buffer overflow");
      stream[slen] = b;
      slen = slen + 1;
    end
  endtask

  task automatic push_frame(input [FBITS-1:0] fr);
    integer i;
    begin
      for (i = FBITS - 1; i >= 0; i = i - 1) push_bit(fr[i]);
    end
  endtask

  task automatic clear_stream;
    begin
      slen = 0;
    end
  endtask

  // ---- frame_valid monitor: 1-cycle pulse check + field snapshots -------------
  integer nsnap = 0;
  reg [3:0]      s_ver   [0:MAXSNAP-1];
  reg [1:0]      s_ep    [0:MAXSNAP-1];
  reg            s_fs    [0:MAXSNAP-1];
  reg [1:0]      s_ll    [0:MAXSNAP-1];
  reg [2:0]      s_rsv   [0:MAXSNAP-1];
  reg [15:0]     s_cap   [0:MAXSNAP-1];
  reg [3:0]      s_ph    [0:MAXSNAP-1];
  reg [23:0]     s_fc    [0:MAXSNAP-1];
  reg [7:0]      s_ns    [0:MAXSNAP-1];
  reg [7:0]      s_tl    [0:MAXSNAP-1];
  reg [AUD-1:0]  s_aud   [0:MAXSNAP-1];
  reg [TELW-1:0] s_tel   [0:MAXSNAP-1];
  reg [15:0]     s_rx    [0:MAXSNAP-1];
  reg [15:0]     s_calc  [0:MAXSNAP-1];
  reg            s_ok    [0:MAXSNAP-1];
  reg            s_len   [0:MAXSNAP-1];
  reg fv_prev = 1'b0;

  always @(posedge clk) begin
    #1;
    if (rst_n === 1'b1) begin
      if (frame_valid === 1'b1) begin
        if (fv_prev === 1'b1)
          $fatal(1, "FAIL [L=%0d]: frame_valid wider than 1 cycle", L);
        if (nsnap >= MAXSNAP)
          $fatal(1, "FAIL [L=%0d]: snapshot overflow", L);
        s_ver[nsnap]  = d_version;
        s_ep[nsnap]   = d_endpoint;
        s_fs[nsnap]   = d_fs;
        s_ll[nsnap]   = d_lanes;
        s_rsv[nsnap]  = d_reserved;
        s_cap[nsnap]  = d_cap;
        s_ph[nsnap]   = d_phase;
        s_fc[nsnap]   = d_fc;
        s_ns[nsnap]   = d_nslots;
        s_tl[nsnap]   = d_tlen;
        s_aud[nsnap]  = d_audio;
        s_tel[nsnap]  = d_telem;
        s_rx[nsnap]   = d_rx_crc;
        s_calc[nsnap] = d_calc_crc;
        s_ok[nsnap]   = crc_ok;
        s_len[nsnap]  = len_match;
        nsnap = nsnap + 1;
      end
      fv_prev = frame_valid;
    end else begin
      fv_prev = 1'b0;
    end
  end

  // ---- framer driver -----------------------------------------------------------
  // Captures WORDS out words, checks latency/sync/contiguity, returns the
  // re-serialized frame (MSB-first, lane 0 = earlier serial bit).
  task automatic framer_run(input [3:0] v, input [1:0] ep, input f,
                            input [15:0] c, input [3:0] ph, input [23:0] cnt,
                            input [AUD-1:0] aud, input [TELW-1:0] tel,
                            input bit disturb,
                            output [FBITS-1:0] got, output integer nwords);
    integer k, cycles;
    reg [L-1:0] w;
    reg started;
    begin
      got = {FBITS{1'b0}};
      nwords = 0;
      @(negedge clk);
      check(busy === 1'b0, "busy high before start");
      version = v; endpoint = ep; fs = f; cap = c; phase = ph; fc = cnt;
      audio = aud; telem = tel;
      start = 1'b1;
      @(posedge clk); #1;                 // E0: accept edge
      check(busy === 1'b1, "busy low after accept");
      @(negedge clk);
      start = 1'b0;
      cycles = 0;
      started = 1'b0;
      while (nwords < WORDS) begin
        @(posedge clk); #1;
        cycles = cycles + 1;
        if (out_valid === 1'b1) begin
          if (!started) begin
            started = 1'b1;
            check(cycles == BODY + 2, "first out word latency != BODY_BITS+2");
            check(frame_sync === 1'b1, "frame_sync not high on first word");
          end else begin
            check(frame_sync === 1'b0, "frame_sync high beyond first word");
          end
          w = out_data;
          for (k = 0; k < L; k = k + 1)
            got[FBITS-1-(nwords*L+k)] = w[k];
          nwords = nwords + 1;
          if (disturb && nwords == 2) begin
            // start + perturbed inputs while busy MUST be ignored mid-TX.
            @(negedge clk);
            check(busy === 1'b1, "busy low mid-frame before disturb");
            start = 1'b1;
            version = v ^ 4'hF;
            fc = cnt ^ 24'hFFFFFF;
            audio = ~aud;
            @(posedge clk); #1;
            cycles = cycles + 1;
            check(busy === 1'b1, "busy dropped on ignored start");
            check(out_valid === 1'b1, "out_valid gap during ignored start");
            check(frame_sync === 1'b0, "frame_sync re-pulsed on ignored start");
            w = out_data;
            for (k = 0; k < L; k = k + 1)
              got[FBITS-1-(nwords*L+k)] = w[k];
            nwords = nwords + 1;
            @(negedge clk);
            start = 1'b0;
            version = v; fc = cnt; audio = aud;
            cov_busyign = cov_busyign + 1;
          end
        end else if (started) begin
          $fatal(1, "FAIL [L=%0d]: out_valid gap mid-frame", L);
        end
        if (cycles > BODY + WORDS + 8)
          $fatal(1, "FAIL [L=%0d]: framer word timeout", L);
      end
      check(busy === 1'b0, "busy still high after last word");
      cov_frames = cov_frames + 1;
    end
  endtask

  // ---- deframer driver -----------------------------------------------------------
  // Stripes the serial stream into L-bit words (zero-padded tail), feeds with
  // in_valid held until in_ready, verifies the 1/L throttle duty cycle, then
  // drains until expect_n frame_valid pulses were snapshot.
  task automatic deframe_run(input integer expect_n);
    integer wi, i, stalls, accepts, guard, nwords_total;
    reg [L-1:0] w;
    begin
      nsnap = 0;
      stalls = 0;
      accepts = 0;
      nwords_total = (slen + L - 1) / L;
      for (wi = 0; wi < nwords_total; wi = wi + 1) begin
        w = {L{1'b0}};
        for (i = 0; i < L; i = i + 1)
          if (wi*L + i < slen) w[i] = stream[wi*L + i];
        @(negedge clk);
        in_data = w;
        in_valid = 1'b1;
        while (in_ready !== 1'b1) begin
          stalls = stalls + 1;
          @(negedge clk);
        end
        @(posedge clk);                   // accept edge
        accepts = accepts + 1;
      end
      @(negedge clk);
      in_valid = 1'b0;
      in_data = {L{1'b0}};
      check(accepts == nwords_total, "feed accept count mismatch");
      if (L > 1)
        check(stalls == (nwords_total - 1) * (L - 1),
              "in_ready throttle duty cycle != 1/L");
      else
        check(stalls == 0, "serial in_ready must be always ready");
      cov_stalls = cov_stalls + stalls;
      guard = 0;
      while (nsnap < expect_n && guard < slen + 64) begin
        @(posedge clk);
        guard = guard + 1;
      end
      check(nsnap == expect_n, "frame_valid pulse count mismatch");
      @(posedge clk);
      @(posedge clk);
      check(nsnap == expect_n, "extra frame_valid pulses after drain");
    end
  endtask

  // ---- snapshot checks -------------------------------------------------------------
  task automatic expect_clean(input integer idx, input [3:0] v, input [1:0] ep,
                              input f, input [15:0] c, input [3:0] ph,
                              input [23:0] cnt, input [AUD-1:0] aud,
                              input [TELW-1:0] tel);
    reg [71:0] hdr;
    reg [BODY-1:0] body;
    reg [15:0] crc;
    begin
      hdr = {v, ep, f, PLL, 3'b000, c, ph, cnt, PN, PT};
      if (T > 0) body = {hdr, aud, tel};
      else       body = {hdr, aud};
      crc = crc16_bits(body, BODY);
      check(s_ok[idx] === 1'b1, "clean: crc_ok != 1");
      check(s_len[idx] === 1'b1, "clean: len_match != 1");
      check(s_ver[idx] === v, "clean: protocol_version");
      check(s_ep[idx] === ep, "clean: endpoint_type");
      check(s_fs[idx] === f, "clean: fs_mode");
      check(s_ll[idx] === PLL, "clean: lanes_log2");
      check(s_rsv[idx] === 3'b000, "clean: reserved");
      check(s_cap[idx] === c, "clean: capability_mask");
      check(s_ph[idx] === ph, "clean: tdd_phase");
      check(s_fc[idx] === cnt, "clean: frame_counter");
      check(s_ns[idx] === PN, "clean: n_audio_slots");
      check(s_tl[idx] === PT, "clean: telem_len");
      check(s_aud[idx] === aud, "clean: audio_slots");
      check(s_tel[idx] === tel, "clean: telem_data");
      check(s_rx[idx] === crc, "clean: rx_crc");
      check(s_calc[idx] === crc, "clean: calc_crc");
      cov_clean = cov_clean + 1;
    end
  endtask

  task automatic expect_corrupt(input integer idx, input [FBITS-1:0] bad);
    reg [BODY-1:0] body;
    reg [15:0] crc;
    reg [71:0] hdr;
    begin
      body = bad[FBITS-17 -: BODY];
      hdr = body[BODY-1 -: 72];
      crc = crc16_bits(body, BODY);
      check(s_ok[idx] === 1'b0, "corrupt: crc_ok != 0");
      check(s_rx[idx] === bad[15:0], "corrupt: rx_crc field");
      check(s_calc[idx] === crc, "corrupt: calc_crc field");
      check(s_ver[idx] === hdr[71:68], "corrupt: version field");
      check(s_ns[idx] === hdr[15:8], "corrupt: n_audio_slots field");
      check(s_tl[idx] === hdr[7:0], "corrupt: telem_len field");
      check(s_aud[idx] === body[AUD+TELB-1 -: AUD], "corrupt: audio field");
      if (T > 0)
        check(s_tel[idx] === body[TSAFE-1 -: TSAFE], "corrupt: telem field");
      cov_corrupt = cov_corrupt + 1;
    end
  endtask

  // ---- reset observation ----------------------------------------------------------
  // rst_n is driven by the top module (shared across profiles); this task
  // only verifies the synchronous reset effect one posedge after assertion.
  task automatic check_reset;
    begin
      check(busy === 1'b0, "reset: busy != 0");
      check(out_valid === 1'b0, "reset: out_valid != 0");
      check(frame_sync === 1'b0, "reset: frame_sync != 0");
      check(frame_valid === 1'b0, "reset: frame_valid != 0");
      check(crc_ok === 1'b0, "reset: crc_ok != 0");
      nsnap = 0;
      cov_reset = cov_reset + 1;
    end
  endtask
endmodule

// -----------------------------------------------------------------------------
// Top: clock, reset, directed schedule across the three profiles.
// -----------------------------------------------------------------------------
module tb_lvds_exp_edges;

  reg clk = 1'b0;
  reg rst_n = 1'b0;
  always #5 clk = ~clk;

  lex_edge_profile #(.L(1), .N(2), .T(8)) pa (.clk(clk), .rst_n(rst_n));
  lex_edge_profile #(.L(2), .N(2), .T(0)) pb (.clk(clk), .rst_n(rst_n));
  lex_edge_profile #(.L(4), .N(4), .T(3)) pc (.clk(clk), .rst_n(rst_n));

  // Watchdog: generous margin over the ~0.1 ms deterministic schedule.
  initial begin
    #5000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // Directed field sets (deterministic; no randomization).
  localparam [3:0]  V0 = 4'd1,  V1 = 4'd2;
  localparam [1:0]  E0 = 2'd0,  E1 = 2'd1,  E2 = 2'd2;
  localparam [15:0] C0 = 16'h00BF, C1 = 16'hA5A5, C2 = 16'hFFFF;
  localparam [3:0]  P0 = 4'd0,  P1 = 4'd9,  P2 = 4'd15;
  localparam [23:0] F0 = 24'h000000, F1 = 24'h123456, F2 = 24'hABCDEF;

  localparam [47:0] A2A = 48'h8000007FFFFF;
  localparam [47:0] A2B = 48'h000000FFFFFF;
  localparam [47:0] A2C = 48'h123456FEDCBA;
  localparam [95:0] A4A = 96'h0123456789ABCDEF01234567;
  localparam [63:0] T8A = 64'h0001020304050607;
  localparam [63:0] T8B = 64'hDEADBEEFCAFEBABE;
  localparam [23:0] T3A = 24'hA1B2C3;
  localparam [23:0] T3B = 24'h0F1E2D;

  // Garbage prefixes: no 0xA5C3 window, tail is not preamble[15:1].
  // noise_a: partial preamble 0xA5 + zeros; noise_b: false 0xA5C2 + 8'hFF.
  localparam integer NOISE_A_LEN = 24;
  localparam [23:0] NOISE_A = 24'hA50000;
  localparam integer NOISE_B_LEN = 24;
  localparam [23:0] NOISE_B = 24'hA5C2FF;

  reg [215:0] fr_a;
  reg [151:0] fr_b;
  reg [223:0] fr_c;
  reg [215:0] bad_a;
  reg [151:0] bad_b;
  reg [223:0] bad_c;
  integer nw;
  integer i;

  // Synchronous active-low reset pulse shared by all profiles; verifies the
  // reset effect on every DUT pair one posedge after assertion.
  task automatic reset_pulse;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      pa.start = 1'b0; pa.in_valid = 1'b0;
      pb.start = 1'b0; pb.in_valid = 1'b0;
      pc.start = 1'b0; pc.in_valid = 1'b0;
      @(posedge clk); #1;
      pa.check_reset();
      pb.check_reset();
      pc.check_reset();
      @(negedge clk);
      rst_n = 1'b1;
    end
  endtask

  initial begin
    // ---- reset -------------------------------------------------------------
    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    pa.crc_selftest();
    pb.crc_selftest();
    pc.crc_selftest();

    // ========================================================================
    // Profile a: LANES=1 NSLOTS=2 TELEM_BYTES=8 (FBITS=216, BODY=184)
    // ========================================================================
    // 1. round-trip, two field sets
    pa.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, T8A, 1'b0, fr_a, nw);
    if (fr_a !== pa.pack(V0, E0, 1'b0, C0, P0, F0, A2A, T8A))
      $fatal(1, "FAIL a: framer frame != TB pack model (set 0)");
    pa.clear_stream();
    pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, T8A);

    pa.framer_run(V1, E1, 1'b1, C1, P1, F1, A2B, T8B, 1'b0, fr_a, nw);
    if (fr_a !== pa.pack(V1, E1, 1'b1, C1, P1, F1, A2B, T8B))
      $fatal(1, "FAIL a: framer frame != TB pack model (set 1)");
    pa.clear_stream();
    pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V1, E1, 1'b1, C1, P1, F1, A2B, T8B);

    // 2. leading noise: partial 0xA5, then false 0xA5C2, then valid frame
    pa.framer_run(V0, E2, 1'b1, C2, P2, F2, A2C, T8A, 1'b0, fr_a, nw);
    pa.clear_stream();
    for (i = NOISE_A_LEN - 1; i >= 0; i = i - 1) pa.push_bit(NOISE_A[i]);
    pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V0, E2, 1'b1, C2, P2, F2, A2C, T8A);
    pa.cov_noise = pa.cov_noise + 1;

    pa.clear_stream();
    for (i = NOISE_B_LEN - 1; i >= 0; i = i - 1) pa.push_bit(NOISE_B[i]);
    pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V0, E2, 1'b1, C2, P2, F2, A2C, T8A);
    pa.cov_noise = pa.cov_noise + 1;

    // 3. corruption matrix (serial indices: version 16..19, nslots 72..79,
    //    audio 88..135, telem 136..199, CRC 200..215)
    pa.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, T8A, 1'b0, fr_a, nw);

    bad_a = fr_a; bad_a[215-17] = ~bad_a[215-17];      // protocol_version
    pa.clear_stream(); pa.push_frame(bad_a);
    pa.deframe_run(1);
    pa.expect_corrupt(0, bad_a);
    if (pa.s_len[0] !== 1'b1)
      $fatal(1, "FAIL a: version flip must keep len_match==1");

    bad_a = fr_a; bad_a[215-79] = ~bad_a[215-79];      // n_audio_slots LSB
    pa.clear_stream(); pa.push_frame(bad_a);
    pa.deframe_run(1);
    pa.expect_corrupt(0, bad_a);
    if (pa.s_len[0] !== 1'b0)
      $fatal(1, "FAIL a: n_audio_slots flip must give len_match==0");

    bad_a = fr_a; bad_a[215-100] = ~bad_a[215-100];    // audio_slots
    pa.clear_stream(); pa.push_frame(bad_a);
    pa.deframe_run(1);
    pa.expect_corrupt(0, bad_a);

    bad_a = fr_a; bad_a[215-140] = ~bad_a[215-140];    // telem_data
    pa.clear_stream(); pa.push_frame(bad_a);
    pa.deframe_run(1);
    pa.expect_corrupt(0, bad_a);

    bad_a = fr_a; bad_a[215-205] = ~bad_a[215-205];    // received CRC
    pa.clear_stream(); pa.push_frame(bad_a);
    pa.deframe_run(1);
    pa.expect_corrupt(0, bad_a);

    // 4. start-while-busy ignored mid-TX (inputs perturbed during pulse)
    pa.framer_run(V1, E1, 1'b1, C1, P1, F1, A2B, T8B, 1'b1, fr_a, nw);
    if (fr_a !== pa.pack(V1, E1, 1'b1, C1, P1, F1, A2B, T8B))
      $fatal(1, "FAIL a: busy-ignore disturbed active frame");
    pa.clear_stream(); pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V1, E1, 1'b1, C1, P1, F1, A2B, T8B);

    // 4b. corrupted frame immediately followed by a valid frame (zero gap)
    bad_a = fr_a; bad_a[215-100] = ~bad_a[215-100];
    pa.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, T8A, 1'b0, fr_a, nw);
    pa.clear_stream();
    pa.push_frame(bad_a);
    pa.push_frame(fr_a);
    pa.deframe_run(2);
    pa.expect_corrupt(0, bad_a);
    pa.expect_clean(1, V0, E0, 1'b0, C0, P0, F0, A2A, T8A);

    // 5. mid-TX reset, then clean recovery
    pa.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, T8A, 1'b0, fr_a, nw);
    @(negedge clk);
    pa.version = V0; pa.endpoint = E0; pa.fs = 1'b0; pa.cap = C0;
    pa.phase = P0; pa.fc = F0; pa.audio = A2A; pa.telem = T8A;
    pa.start = 1'b1;
    @(posedge clk); #1;
    if (pa.busy !== 1'b1) $fatal(1, "FAIL a: not busy after accept (mid-TX)");
    @(negedge clk);
    pa.start = 1'b0;
    repeat (40) @(negedge clk);          // inside the CRC pre-pass (184 clks)
    reset_pulse();
    pa.clear_stream(); pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, T8A);

    // 5b. mid-RX reset, then clean recovery
    pa.clear_stream();
    pa.push_frame(fr_a);
    fork
      begin : a_rx_abort_feed
        integer wi, k;
        reg [0:0] w;
        for (wi = 0; wi < 60; wi = wi + 1) begin
          w[0] = pa.stream[wi];
          @(negedge clk);
          pa.in_data = w;
          pa.in_valid = 1'b1;
          @(posedge clk);
        end
        @(negedge clk);
        pa.in_valid = 1'b0;
      end
      begin : a_rx_abort_reset
        repeat (70) @(negedge clk);
        reset_pulse();
      end
    join
    pa.clear_stream(); pa.push_frame(fr_a);
    pa.deframe_run(1);
    pa.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, T8A);

    // ========================================================================
    // Profile b: LANES=2 NSLOTS=2 TELEM_BYTES=0 (FBITS=152, BODY=120)
    // ========================================================================
    pb.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00, 1'b0, fr_b, nw);
    if (fr_b !== pb.pack(V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00))
      $fatal(1, "FAIL b: framer frame != TB pack model (set 0)");
    pb.clear_stream(); pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00);

    pb.framer_run(V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00, 1'b0, fr_b, nw);
    if (fr_b !== pb.pack(V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00))
      $fatal(1, "FAIL b: framer frame != TB pack model (set 1)");
    pb.clear_stream(); pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00);

    // 2. leading noise (24 bits = 12 whole 2-lane words)
    pb.clear_stream();
    for (i = NOISE_A_LEN - 1; i >= 0; i = i - 1) pb.push_bit(NOISE_A[i]);
    pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00);
    pb.cov_noise = pb.cov_noise + 1;

    pb.clear_stream();
    for (i = NOISE_B_LEN - 1; i >= 0; i = i - 1) pb.push_bit(NOISE_B[i]);
    pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00);
    pb.cov_noise = pb.cov_noise + 1;

    // 3. corruption matrix (version 16..19, nslots 72..79, audio 88..135,
    //    CRC 136..151; no telemetry)
    pb.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00, 1'b0, fr_b, nw);

    bad_b = fr_b; bad_b[151-17] = ~bad_b[151-17];
    pb.clear_stream(); pb.push_frame(bad_b);
    pb.deframe_run(1);
    pb.expect_corrupt(0, bad_b);
    if (pb.s_len[0] !== 1'b1)
      $fatal(1, "FAIL b: version flip must keep len_match==1");

    bad_b = fr_b; bad_b[151-79] = ~bad_b[151-79];
    pb.clear_stream(); pb.push_frame(bad_b);
    pb.deframe_run(1);
    pb.expect_corrupt(0, bad_b);
    if (pb.s_len[0] !== 1'b0)
      $fatal(1, "FAIL b: n_audio_slots flip must give len_match==0");

    bad_b = fr_b; bad_b[151-100] = ~bad_b[151-100];
    pb.clear_stream(); pb.push_frame(bad_b);
    pb.deframe_run(1);
    pb.expect_corrupt(0, bad_b);

    bad_b = fr_b; bad_b[151-140] = ~bad_b[151-140];    // received CRC
    pb.clear_stream(); pb.push_frame(bad_b);
    pb.deframe_run(1);
    pb.expect_corrupt(0, bad_b);

    // 4. busy-ignore + corrupted->valid zero-gap recovery
    pb.framer_run(V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00, 1'b1, fr_b, nw);
    if (fr_b !== pb.pack(V1, E2, 1'b1, C1, P1, F1, A2B, 2'b00))
      $fatal(1, "FAIL b: busy-ignore disturbed active frame");
    bad_b = fr_b; bad_b[151-100] = ~bad_b[151-100];
    pb.framer_run(V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00, 1'b0, fr_b, nw);
    pb.clear_stream();
    pb.push_frame(bad_b);
    pb.push_frame(fr_b);
    pb.deframe_run(2);
    pb.expect_corrupt(0, bad_b);
    pb.expect_clean(1, V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00);

    // 5. mid-TX reset (inside 120-clk CRC pre-pass), then clean recovery
    @(negedge clk);
    pb.version = V0; pb.endpoint = E0; pb.fs = 1'b0; pb.cap = C0;
    pb.phase = P0; pb.fc = F0; pb.audio = A2A; pb.telem = 2'b00;
    pb.start = 1'b1;
    @(posedge clk); #1;
    if (pb.busy !== 1'b1) $fatal(1, "FAIL b: not busy after accept (mid-TX)");
    @(negedge clk);
    pb.start = 1'b0;
    repeat (40) @(negedge clk);
    reset_pulse();
    pb.clear_stream(); pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00);

    // 5b. mid-RX reset (30 of 76 words fed), then clean recovery
    pb.clear_stream();
    pb.push_frame(fr_b);
    fork
      begin : b_rx_abort_feed
        integer wi, k, stalls;
        reg [1:0] w;
        for (wi = 0; wi < 30; wi = wi + 1) begin
          w = 2'b00;
          for (k = 0; k < 2; k = k + 1) w[k] = pb.stream[wi*2+k];
          @(negedge clk);
          pb.in_data = w;
          pb.in_valid = 1'b1;
          stalls = 0;
          while (pb.in_ready !== 1'b1) begin
            stalls = stalls + 1;
            @(negedge clk);
          end
          if (stalls != ((wi == 0) ? 0 : 1))
            $fatal(1, "FAIL b: mid-RX feed throttle != 1 stall/word");
          @(posedge clk);
        end
        @(negedge clk);
        pb.in_valid = 1'b0;
      end
      begin : b_rx_abort_reset
        repeat (80) @(negedge clk);
        reset_pulse();
      end
    join
    pb.clear_stream(); pb.push_frame(fr_b);
    pb.deframe_run(1);
    pb.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A2A, 2'b00);

    // ========================================================================
    // Profile c: LANES=4 NSLOTS=4 TELEM_BYTES=3 (FBITS=224, BODY=192)
    // ========================================================================
    pc.framer_run(V0, E0, 1'b0, C0, P0, F0, A4A, T3A, 1'b0, fr_c, nw);
    if (fr_c !== pc.pack(V0, E0, 1'b0, C0, P0, F0, A4A, T3A))
      $fatal(1, "FAIL c: framer frame != TB pack model (set 0)");
    pc.clear_stream(); pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A4A, T3A);

    pc.framer_run(V1, E1, 1'b1, C1, P1, F1, A4A, T3B, 1'b0, fr_c, nw);
    if (fr_c !== pc.pack(V1, E1, 1'b1, C1, P1, F1, A4A, T3B))
      $fatal(1, "FAIL c: framer frame != TB pack model (set 1)");
    pc.clear_stream(); pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V1, E1, 1'b1, C1, P1, F1, A4A, T3B);

    // 2. leading noise (24 bits = 6 whole 4-lane words)
    pc.clear_stream();
    for (i = NOISE_A_LEN - 1; i >= 0; i = i - 1) pc.push_bit(NOISE_A[i]);
    pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V1, E1, 1'b1, C1, P1, F1, A4A, T3B);
    pc.cov_noise = pc.cov_noise + 1;

    pc.clear_stream();
    for (i = NOISE_B_LEN - 1; i >= 0; i = i - 1) pc.push_bit(NOISE_B[i]);
    pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V1, E1, 1'b1, C1, P1, F1, A4A, T3B);
    pc.cov_noise = pc.cov_noise + 1;

    // 3. corruption matrix (version 16..19, nslots 72..79, audio 88..183,
    //    telem 184..207, CRC 208..223)
    pc.framer_run(V0, E0, 1'b0, C0, P0, F0, A4A, T3A, 1'b0, fr_c, nw);

    bad_c = fr_c; bad_c[223-17] = ~bad_c[223-17];
    pc.clear_stream(); pc.push_frame(bad_c);
    pc.deframe_run(1);
    pc.expect_corrupt(0, bad_c);
    if (pc.s_len[0] !== 1'b1)
      $fatal(1, "FAIL c: version flip must keep len_match==1");

    bad_c = fr_c; bad_c[223-77] = ~bad_c[223-77];    // nslots bit2 (4 -> 0)
    pc.clear_stream(); pc.push_frame(bad_c);
    pc.deframe_run(1);
    pc.expect_corrupt(0, bad_c);
    if (pc.s_len[0] !== 1'b0)
      $fatal(1, "FAIL c: n_audio_slots flip must give len_match==0");

    bad_c = fr_c; bad_c[223-120] = ~bad_c[223-120];  // audio_slots
    pc.clear_stream(); pc.push_frame(bad_c);
    pc.deframe_run(1);
    pc.expect_corrupt(0, bad_c);

    bad_c = fr_c; bad_c[223-190] = ~bad_c[223-190];  // telem_data
    pc.clear_stream(); pc.push_frame(bad_c);
    pc.deframe_run(1);
    pc.expect_corrupt(0, bad_c);

    bad_c = fr_c; bad_c[223-210] = ~bad_c[223-210];  // received CRC
    pc.clear_stream(); pc.push_frame(bad_c);
    pc.deframe_run(1);
    pc.expect_corrupt(0, bad_c);

    // 4. busy-ignore + corrupted->valid zero-gap recovery
    pc.framer_run(V1, E1, 1'b1, C1, P1, F1, A4A, T3B, 1'b1, fr_c, nw);
    if (fr_c !== pc.pack(V1, E1, 1'b1, C1, P1, F1, A4A, T3B))
      $fatal(1, "FAIL c: busy-ignore disturbed active frame");
    bad_c = fr_c; bad_c[223-120] = ~bad_c[223-120];
    pc.framer_run(V0, E0, 1'b0, C0, P0, F0, A4A, T3A, 1'b0, fr_c, nw);
    pc.clear_stream();
    pc.push_frame(bad_c);
    pc.push_frame(fr_c);
    pc.deframe_run(2);
    pc.expect_corrupt(0, bad_c);
    pc.expect_clean(1, V0, E0, 1'b0, C0, P0, F0, A4A, T3A);

    // 5. mid-TX reset (inside 192-clk CRC pre-pass), then clean recovery
    @(negedge clk);
    pc.version = V0; pc.endpoint = E0; pc.fs = 1'b0; pc.cap = C0;
    pc.phase = P0; pc.fc = F0; pc.audio = A4A; pc.telem = T3A;
    pc.start = 1'b1;
    @(posedge clk); #1;
    if (pc.busy !== 1'b1) $fatal(1, "FAIL c: not busy after accept (mid-TX)");
    @(negedge clk);
    pc.start = 1'b0;
    repeat (40) @(negedge clk);
    reset_pulse();
    pc.clear_stream(); pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A4A, T3A);

    // 5b. mid-RX reset (20 of 56 words fed), then clean recovery
    pc.clear_stream();
    pc.push_frame(fr_c);
    fork
      begin : c_rx_abort_feed
        integer wi, k, stalls;
        reg [3:0] w;
        for (wi = 0; wi < 20; wi = wi + 1) begin
          w = 4'b0000;
          for (k = 0; k < 4; k = k + 1) w[k] = pc.stream[wi*4+k];
          @(negedge clk);
          pc.in_data = w;
          pc.in_valid = 1'b1;
          stalls = 0;
          while (pc.in_ready !== 1'b1) begin
            stalls = stalls + 1;
            @(negedge clk);
          end
          if (stalls != ((wi == 0) ? 0 : 3))
            $fatal(1, "FAIL c: mid-RX feed throttle != 3 stalls/word");
          @(posedge clk);
        end
        @(negedge clk);
        pc.in_valid = 1'b0;
      end
      begin : c_rx_abort_reset
        repeat (100) @(negedge clk);
        reset_pulse();
      end
    join
    pc.clear_stream(); pc.push_frame(fr_c);
    pc.deframe_run(1);
    pc.expect_clean(0, V0, E0, 1'b0, C0, P0, F0, A4A, T3A);

    // ---- exact coverage counts ------------------------------------------------
    if (pa.cov_frames != 7 || pa.cov_clean != 8 || pa.cov_corrupt != 6 ||
        pa.cov_noise != 2 || pa.cov_busyign != 1 || pa.cov_reset != 6 ||
        pa.cov_stalls != 0)
      $fatal(1, "FAIL a: coverage counts frames=%0d clean=%0d corrupt=%0d noise=%0d busyign=%0d reset=%0d stalls=%0d",
             pa.cov_frames, pa.cov_clean, pa.cov_corrupt, pa.cov_noise,
             pa.cov_busyign, pa.cov_reset, pa.cov_stalls);
    if (pb.cov_frames != 5 || pb.cov_clean != 7 || pb.cov_corrupt != 5 ||
        pb.cov_noise != 2 || pb.cov_busyign != 1 || pb.cov_reset != 6 ||
        pb.cov_stalls != 925)
      $fatal(1, "FAIL b: coverage counts frames=%0d clean=%0d corrupt=%0d noise=%0d busyign=%0d reset=%0d stalls=%0d",
             pb.cov_frames, pb.cov_clean, pb.cov_corrupt, pb.cov_noise,
             pb.cov_busyign, pb.cov_reset, pb.cov_stalls);
    if (pc.cov_frames != 5 || pc.cov_clean != 7 || pc.cov_corrupt != 6 ||
        pc.cov_noise != 2 || pc.cov_busyign != 1 || pc.cov_reset != 6 ||
        pc.cov_stalls != 2184)
      $fatal(1, "FAIL c: coverage counts frames=%0d clean=%0d corrupt=%0d noise=%0d busyign=%0d reset=%0d stalls=%0d",
             pc.cov_frames, pc.cov_clean, pc.cov_corrupt, pc.cov_noise,
             pc.cov_busyign, pc.cov_reset, pc.cov_stalls);

    $display("COVERAGE: a_frames=7 a_clean=8 a_corrupt=6 a_noise=2 a_busyign=1 a_reset=6 a_stalls=0");
    $display("COVERAGE: b_frames=5 b_clean=7 b_corrupt=5 b_noise=2 b_busyign=1 b_reset=6 b_stalls=925");
    $display("COVERAGE: c_frames=5 c_clean=7 c_corrupt=6 c_noise=2 c_busyign=1 c_reset=6 c_stalls=2184");
    $display("PASS: tb_lvds_exp_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
