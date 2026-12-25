// tb/tb_codec_pack_edges.sv
// =============================================================================
// Task 59 (M2 codec packetization & D5 gating, C §7.1, §8-9, M2-COD-2):
// codec_pack_tx + codec_unpack_rx standalone round-trip, D5 threshold sweep,
// and stall sweep.  Standalone, self-checking, deterministic, Icarus (-g2012)
// compatible.
//
// Checks: synchronous rst_n clear (initial + mid-run abort), exact 384/426-bit
// frame lengths with o_bit_idx progression 0..N-1, o_last only on final bit,
// all 42 SR-2 pad bits zero, bit-exact field round-trip with o_crc_ok==5'b11111,
// i_start ignored while busy (TX + RX), RX i_bit_valid stall safety with
// deterministic pseudo-random gaps, exhaustive 426-position single-bit
// corruption matrix (hdr/b0/b1/b2/b3/tail/pad), full D5 Q0.8 threshold sweep
// (all 256 codes x 3 bands, exact transitions at 231/205/154), and 50-frame
// deterministic pseudo-random sweep alternating pad42.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// Expected-value independence: TX stream checked against a TB-local frame
// assembler with independent MSB-first CRC computation (mirrors the reference
// crc_bits algorithm but written separately in the TB).  RX fields checked
// against the original TX input buses (true round-trip).  CRC polynomials and
// D5 thresholds mirror params/codec_decode.yaml and params/codec_adpcm.yaml
// via the RTL; no params/*.yaml values are loaded and no fallbacks exist.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 5 ms
// #   watchdog (schedule is ~2.4 ms); LFSR seed 0xDEADBEEF / taps 0x80200003
// #   for deterministic pseudo-random payloads and stall gaps (TB-local
// #   choices, not repo parameters).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_codec_pack_edges;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         tx_start = 1'b0;
  reg         tx_pad42 = 1'b0;
  reg  [3:0]  tx_mode_id = 4'd0;
  reg  [13:0] tx_anchor_val = 14'd0;
  reg  [3:0]  tx_b0_mid_e = 4'd0;
  reg  [95:0] tx_b0_mid_q = 96'd0;
  reg  [3:0]  tx_b0_side_e = 4'd0;
  reg  [95:0] tx_b0_side_q = 96'd0;
  reg  [59:0] tx_b1_mid_q = 60'd0;
  reg  [35:0] tx_b1_side_q = 36'd0;
  reg  [17:0] tx_b2_mid_q = 18'd0;
  reg  [11:0] tx_b2_side_q = 12'd0;

  wire        tx_busy;
  wire        tx_bit;
  wire        tx_bit_valid;
  wire [8:0]  tx_bit_idx;
  wire        tx_last;

  reg         rx_start = 1'b0;
  reg         rx_pad42 = 1'b0;
  reg         rx_bit = 1'b0;
  reg         rx_bit_valid = 1'b0;
  reg  [7:0]  rx_q1 = 8'd0;
  reg  [7:0]  rx_q2 = 8'd0;
  reg  [7:0]  rx_q3 = 8'd0;

  wire        rx_busy;
  wire        rx_valid;
  wire [3:0]  rx_mode_id;
  wire [13:0] rx_anchor_val;
  wire [3:0]  rx_b0_mid_e;
  wire [95:0] rx_b0_mid_q;
  wire [3:0]  rx_b0_side_e;
  wire [95:0] rx_b0_side_q;
  wire [59:0] rx_b1_mid_q;
  wire [35:0] rx_b1_side_q;
  wire [17:0] rx_b2_mid_q;
  wire [11:0] rx_b2_side_q;
  wire [4:0]  rx_crc_ok;
  wire        rx_frame_ok;
  wire        rx_b0_en;
  wire        rx_b1_en;
  wire        rx_b2_en;
  wire        rx_b3_en;

  codec_pack_tx u_tx (
      .clk          (clk),
      .rst_n        (rst_n),
      .i_start      (tx_start),
      .i_pad42      (tx_pad42),
      .i_mode_id    (tx_mode_id),
      .i_anchor_val (tx_anchor_val),
      .i_b0_mid_e   (tx_b0_mid_e),
      .i_b0_mid_q   (tx_b0_mid_q),
      .i_b0_side_e  (tx_b0_side_e),
      .i_b0_side_q  (tx_b0_side_q),
      .i_b1_mid_q   (tx_b1_mid_q),
      .i_b1_side_q  (tx_b1_side_q),
      .i_b2_mid_q   (tx_b2_mid_q),
      .i_b2_side_q  (tx_b2_side_q),
      .o_busy       (tx_busy),
      .o_bit        (tx_bit),
      .o_bit_valid  (tx_bit_valid),
      .o_bit_idx    (tx_bit_idx),
      .o_last       (tx_last)
  );

  codec_unpack_rx u_rx (
      .clk          (clk),
      .rst_n        (rst_n),
      .i_start      (rx_start),
      .i_pad42      (rx_pad42),
      .i_bit        (rx_bit),
      .i_bit_valid  (rx_bit_valid),
      .i_q1         (rx_q1),
      .i_q2         (rx_q2),
      .i_q3         (rx_q3),
      .o_busy       (rx_busy),
      .o_valid      (rx_valid),
      .o_mode_id    (rx_mode_id),
      .o_anchor_val (rx_anchor_val),
      .o_b0_mid_e   (rx_b0_mid_e),
      .o_b0_mid_q   (rx_b0_mid_q),
      .o_b0_side_e  (rx_b0_side_e),
      .o_b0_side_q  (rx_b0_side_q),
      .o_b1_mid_q   (rx_b1_mid_q),
      .o_b1_side_q  (rx_b1_side_q),
      .o_b2_mid_q   (rx_b2_mid_q),
      .o_b2_side_q  (rx_b2_side_q),
      .o_crc_ok     (rx_crc_ok),
      .o_frame_ok   (rx_frame_ok),
      .o_b0_en      (rx_b0_en),
      .o_b1_en      (rx_b1_en),
      .o_b2_en      (rx_b2_en),
      .o_b3_en      (rx_b3_en)
  );

  always #5 clk = ~clk;

  // ---- Coverage counters (exact deterministic counts asserted at the end) --
  integer cov_reset      = 0;  // synchronous rst_n clear events
  integer cov_tx_bits    = 0;  // TX bits checked against independent model
  integer cov_rx_bits    = 0;  // RX accepted bits driven
  integer cov_frames     = 0;  // completed round-trip frames with field check
  integer cov_start_ign  = 0;  // start-while-busy pulses ignored (TX+RX)
  integer cov_stall      = 0;  // RX stall cycles verified
  integer cov_flip       = 0;  // single-bit corruption positions
  integer cov_d5         = 0;  // D5 Q0.8 code checks
  integer cov_sweep      = 0;  // pseudo-random sweep frames

  // ---- Deterministic LFSR for pseudo-random payloads and stall gaps --------
  // # ASSUMPTION: seed 0xDEADBEEF, taps 0x80200003 (same convention as
  // #   tb_ms_roundtrip.sv; TB-local choice, not a repo parameter).
  localparam [31:0] LFSR_SEED = 32'hDEADBEEF;
  localparam [31:0] LFSR_TAPS = 32'h80200003;
  reg [31:0] lfsr;

  function automatic [31:0] lfsr_next(input [31:0] s);
    begin
      lfsr_next = (s >> 1) ^ (s[0] ? LFSR_TAPS : 32'h0);
    end
  endfunction

  // ---- TB-independent expected frame model ---------------------------------
  // Bit array exp_bits[0:425] in transmission order (MSB-first).
  reg exp_bits [0:425];

  // MSB-first CRC over exp_bits[lo:hi], width w, polynomial poly (zero-extended
  // to 12 bits).  Mirrors reference crc_bits: init=0, xorout=0, refin=false.
  function automatic [11:0] crc_calc(input integer lo, input integer hi,
                                     input integer w, input [11:0] poly);
    reg [11:0] r, mask;
    integer i;
    reg msb;
    begin
      r = 12'd0;
      mask = (13'd1 << w) - 13'd1;
      for (i = lo; i <= hi; i = i + 1) begin
        msb = r[w-1];
        r = ({r[10:0], 1'b0}) & mask;
        if (msb ^ exp_bits[i]) r = r ^ poly;
      end
      crc_calc = r;
    end
  endfunction

  // Build expected frame from current TX input regs.  n = 384 or 426.
  task automatic build_expected(input integer n);
    integer i, j, p;
    reg [11:0] c;
    begin
      // Header payload: mode_id[3:0] then anchor_val[13:0]
      for (i = 0; i < 4; i = i + 1) exp_bits[i] = tx_mode_id[3-i];
      for (i = 0; i < 14; i = i + 1) exp_bits[4+i] = tx_anchor_val[13-i];
      c = crc_calc(0, 17, 12, 12'h80F);
      for (i = 0; i < 12; i = i + 1) exp_bits[18+i] = c[11-i];

      // Band 0 mid: e[3:0] then 6x16-bit samples
      for (i = 0; i < 4; i = i + 1) exp_bits[30+i] = tx_b0_mid_e[3-i];
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 16; i = i + 1)
          exp_bits[34 + j*16 + i] = tx_b0_mid_q[16*j + 15 - i];
      // Band 0 side: e[3:0] then 6x16-bit samples
      for (i = 0; i < 4; i = i + 1) exp_bits[130+i] = tx_b0_side_e[3-i];
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 16; i = i + 1)
          exp_bits[134 + j*16 + i] = tx_b0_side_q[16*j + 15 - i];
      c = crc_calc(30, 229, 10, 12'h233);
      for (i = 0; i < 10; i = i + 1) exp_bits[230+i] = c[9-i];

      // Band 1 mid: 6x10-bit samples @240, side: 6x6-bit samples @300
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 10; i = i + 1)
          exp_bits[240 + j*10 + i] = tx_b1_mid_q[10*j + 9 - i];
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 6; i = i + 1)
          exp_bits[300 + j*6 + i] = tx_b1_side_q[6*j + 5 - i];
      c = crc_calc(240, 335, 4, 12'h3);
      for (i = 0; i < 4; i = i + 1) exp_bits[336+i] = c[3-i];

      // Band 2 mid: 6x3-bit samples @340, side: 6x2-bit samples @358
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 3; i = i + 1)
          exp_bits[340 + j*3 + i] = tx_b2_mid_q[3*j + 2 - i];
      for (j = 0; j < 6; j = j + 1)
        for (i = 0; i < 2; i = i + 1)
          exp_bits[358 + j*2 + i] = tx_b2_side_q[2*j + 1 - i];
      c = crc_calc(340, 369, 4, 12'h3);
      for (i = 0; i < 4; i = i + 1) exp_bits[370+i] = c[3-i];

      // Band 3 CRC over empty payload = init^xorout = 0
      c = crc_calc(0, -1, 4, 12'h3);
      for (i = 0; i < 4; i = i + 1) exp_bits[374+i] = c[3-i];
      // Tail [378..383] and SR-2 pad [384..425] are zero
      for (i = 378; i < 426; i = i + 1) exp_bits[i] = 1'b0;
    end
  endtask

  // ---- Helper tasks --------------------------------------------------------
  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Set random payload from LFSR.
  task automatic rand_payload;
    begin
      lfsr = lfsr_next(lfsr); tx_mode_id = lfsr[3:0];
      lfsr = lfsr_next(lfsr); tx_anchor_val = lfsr[13:0];
      lfsr = lfsr_next(lfsr); tx_b0_mid_e = lfsr[3:0];
      lfsr = lfsr_next(lfsr); tx_b0_side_e = lfsr[3:0];
      lfsr = lfsr_next(lfsr); tx_b0_mid_q[31:0] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b0_mid_q[63:32] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b0_mid_q[95:64] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b0_side_q[31:0] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b0_side_q[63:32] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b0_side_q[95:64] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b1_mid_q[31:0] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b1_mid_q[59:32] = lfsr[27:0];
      lfsr = lfsr_next(lfsr); tx_b1_side_q[31:0] = lfsr;
      lfsr = lfsr_next(lfsr); tx_b1_side_q[35:32] = lfsr[3:0];
      lfsr = lfsr_next(lfsr); tx_b2_mid_q = lfsr[17:0];
      lfsr = lfsr_next(lfsr); tx_b2_side_q = lfsr[11:0];
    end
  endtask

  // Capture TX frame into cap_bits[0:425], checking against exp_bits.
  // If tx_mid_at >= 0, pulse tx_start with garbage at that bit index.
  reg cap_bits [0:425];
  task automatic tx_capture(input integer n, input integer pad,
                            input integer tx_mid_at);
    integer k;
    reg [3:0] saved_mode;
    reg [13:0] saved_anchor;
    reg [95:0] saved_b0_mid;
    reg saved_pad;
    begin
      @(negedge clk);
      tx_pad42 = pad[0];
      tx_start = 1'b1;
      @(posedge clk); #1;  // E0: accept, bit 0 presented
      check(tx_busy === 1'b1, "tx_capture: busy not set at accept");
      for (k = 0; k < n; k = k + 1) begin
        check(tx_busy === 1'b1 && tx_bit_valid === 1'b1,
              "tx_capture: busy/valid during frame");
        check(tx_bit_idx === k[8:0], "tx_capture: bit_idx progression");
        check(tx_last === (k == n-1), "tx_capture: o_last only on final bit");
        check(tx_bit === exp_bits[k], "tx_capture: bit vs independent model");
        cap_bits[k] = tx_bit;
        cov_tx_bits = cov_tx_bits + 1;
        @(negedge clk);
        tx_start = 1'b0;
        if (k == tx_mid_at) begin
          // Pulse start with garbage while busy; must be ignored.
          saved_mode = tx_mode_id;
          saved_anchor = tx_anchor_val;
          saved_b0_mid = tx_b0_mid_q;
          saved_pad = tx_pad42;
          tx_start = 1'b1;
          tx_mode_id = 4'hF;
          tx_anchor_val = 14'h3FFF;
          tx_b0_mid_q = {96{1'b1}};
          tx_pad42 = ~pad[0];
        end
        @(posedge clk); #1;
        if (k == tx_mid_at) begin
          tx_start = 1'b0;
          tx_mode_id = saved_mode;
          tx_anchor_val = saved_anchor;
          tx_b0_mid_q = saved_b0_mid;
          tx_pad42 = saved_pad;
          cov_start_ign = cov_start_ign + 1;
        end
      end
      check(tx_busy === 1'b0 && tx_bit_valid === 1'b0 && tx_last === 1'b0,
            "tx_capture: busy/valid/last cleared after frame");
      if (pad) begin
        for (k = 384; k < 426; k = k + 1)
          check(cap_bits[k] === 1'b0, "tx_capture: SR-2 pad bit not zero");
      end
    end
  endtask

  // Feed RX with bits[0:n-1], checking fields against TX inputs at o_valid.
  // If rx_mid_at >= 0, pulse rx_start at that bit index.
  // If stall_en, insert LFSR-driven gaps before each bit.
  task automatic rx_feed(input integer n, input integer pad,
                         input integer rx_mid_at, input bit stall_en);
    integer k, g, gap;
    reg saved_pad;
    begin
      @(negedge clk);
      rx_pad42 = pad[0];
      rx_q1 = 8'd255; rx_q2 = 8'd255; rx_q3 = 8'd255;
      rx_bit_valid = 1'b0;
      rx_start = 1'b1;
      @(posedge clk); #1;  // E0: arm
      check(rx_busy === 1'b1 && rx_valid === 1'b0,
            "rx_feed: busy set, valid low at arm");
      @(negedge clk);
      rx_start = 1'b0;
      for (k = 0; k < n; k = k + 1) begin
        @(negedge clk);
        if (stall_en) begin
          lfsr = lfsr_next(lfsr);
          gap = lfsr[1:0];  // 0..3 idle cycles
          for (g = 0; g < gap; g = g + 1) begin
            rx_bit_valid = 1'b0;
            lfsr = lfsr_next(lfsr);
            rx_bit = lfsr[4];  // garbage bit during stall
            @(posedge clk); #1;
            check(rx_busy === 1'b1 && rx_valid === 1'b0,
                  "rx_feed: busy held, valid low during stall");
            cov_stall = cov_stall + 1;
            @(negedge clk);
          end
        end
        if (k == rx_mid_at) begin
          // Pulse start while busy; must be ignored.
          saved_pad = rx_pad42;
          rx_start = 1'b1;
          rx_pad42 = ~pad[0];
          rx_bit_valid = 1'b0;
          @(posedge clk); #1;
          check(rx_busy === 1'b1 && rx_valid === 1'b0,
                "rx_feed: start-while-busy ignored");
          @(negedge clk);
          rx_start = 1'b0;
          rx_pad42 = saved_pad;
          cov_start_ign = cov_start_ign + 1;
        end
        rx_bit = cap_bits[k];
        rx_bit_valid = 1'b1;
        @(posedge clk); #1;
        cov_rx_bits = cov_rx_bits + 1;
        if (k == n-1) begin
          check(rx_valid === 1'b1 && rx_busy === 1'b0,
                "rx_feed: o_valid pulse on final bit, busy cleared");
          check(rx_crc_ok === 5'b11111, "rx_feed: all CRCs pass");
          check(rx_frame_ok === 1'b1, "rx_feed: frame_ok");
          check(rx_b0_en === 1'b1 && rx_b1_en === 1'b1 &&
                rx_b2_en === 1'b1 && rx_b3_en === 1'b1,
                "rx_feed: all bands enabled at q=255");
          // Field round-trip: RX outputs must match original TX inputs.
          check(rx_mode_id === tx_mode_id, "rx_feed: mode_id round-trip");
          check(rx_anchor_val === tx_anchor_val, "rx_feed: anchor_val round-trip");
          check(rx_b0_mid_e === tx_b0_mid_e, "rx_feed: b0_mid_e round-trip");
          check(rx_b0_mid_q === tx_b0_mid_q, "rx_feed: b0_mid_q round-trip");
          check(rx_b0_side_e === tx_b0_side_e, "rx_feed: b0_side_e round-trip");
          check(rx_b0_side_q === tx_b0_side_q, "rx_feed: b0_side_q round-trip");
          check(rx_b1_mid_q === tx_b1_mid_q, "rx_feed: b1_mid_q round-trip");
          check(rx_b1_side_q === tx_b1_side_q, "rx_feed: b1_side_q round-trip");
          check(rx_b2_mid_q === tx_b2_mid_q, "rx_feed: b2_mid_q round-trip");
          check(rx_b2_side_q === tx_b2_side_q, "rx_feed: b2_side_q round-trip");
          cov_frames = cov_frames + 1;
        end else begin
          check(rx_busy === 1'b1 && rx_valid === 1'b0,
                "rx_feed: busy held, valid low mid-frame");
        end
      end
      @(negedge clk);
      rx_bit_valid = 1'b0;
      rx_bit = 1'b0;
      @(posedge clk); #1;
      check(rx_valid === 1'b0, "rx_feed: o_valid is a 1-cycle pulse");
    end
  endtask

  // Full round-trip: build expected, capture TX, feed RX.
  task automatic round_trip(input integer pad, input integer tx_mid_at,
                            input integer rx_mid_at, input bit stall_en);
    integer n;
    begin
      n = pad ? 426 : 384;
      build_expected(n);
      tx_capture(n, pad, tx_mid_at);
      rx_feed(n, pad, rx_mid_at, stall_en);
    end
  endtask

  // Feed corrupted frame and check CRC/enable mapping.
  reg flip_bits [0:425];
  task automatic rx_feed_corrupt(input integer p);
    integer k;
    reg [4:0] exp_crc;
    reg exp_frame, exp_b0, exp_b1, exp_b2, exp_b3;
    begin
      for (k = 0; k < 426; k = k + 1) flip_bits[k] = cap_bits[k];
      flip_bits[p] = ~flip_bits[p];
      // Expected mapping
      if (p < 30) begin
        exp_crc = 5'b11110; exp_frame = 0; exp_b0 = 0; exp_b1 = 0; exp_b2 = 0; exp_b3 = 0;
      end else if (p < 240) begin
        exp_crc = 5'b11101; exp_frame = 1; exp_b0 = 0; exp_b1 = 0; exp_b2 = 0; exp_b3 = 0;
      end else if (p < 340) begin
        exp_crc = 5'b11011; exp_frame = 1; exp_b0 = 1; exp_b1 = 0; exp_b2 = 1; exp_b3 = 1;
      end else if (p < 374) begin
        exp_crc = 5'b10111; exp_frame = 1; exp_b0 = 1; exp_b1 = 1; exp_b2 = 0; exp_b3 = 1;
      end else if (p < 378) begin
        exp_crc = 5'b01111; exp_frame = 1; exp_b0 = 1; exp_b1 = 1; exp_b2 = 1; exp_b3 = 0;
      end else begin
        exp_crc = 5'b11111; exp_frame = 1; exp_b0 = 1; exp_b1 = 1; exp_b2 = 1; exp_b3 = 1;
      end
      @(negedge clk);
      rx_pad42 = 1'b1;
      rx_q1 = 8'd255; rx_q2 = 8'd255; rx_q3 = 8'd255;
      rx_bit_valid = 1'b0;
      rx_start = 1'b1;
      @(posedge clk); #1;
      @(negedge clk);
      rx_start = 1'b0;
      for (k = 0; k < 426; k = k + 1) begin
        @(negedge clk);
        rx_bit = flip_bits[k];
        rx_bit_valid = 1'b1;
        @(posedge clk); #1;
        cov_rx_bits = cov_rx_bits + 1;
        if (k == 425) begin
          check(rx_valid === 1'b1 && rx_busy === 1'b0,
                "rx_feed_corrupt: o_valid on final bit");
          check(rx_crc_ok === exp_crc, "rx_feed_corrupt: crc_ok mapping");
          check(rx_frame_ok === exp_frame, "rx_feed_corrupt: frame_ok");
          check(rx_b0_en === exp_b0 && rx_b1_en === exp_b1 &&
                rx_b2_en === exp_b2 && rx_b3_en === exp_b3,
                "rx_feed_corrupt: D5 enables");
          if (p >= 378) begin
            // Tail/pad uncovered: fields still match original TX inputs.
            check(rx_mode_id === tx_mode_id && rx_anchor_val === tx_anchor_val &&
                  rx_b0_mid_e === tx_b0_mid_e && rx_b0_mid_q === tx_b0_mid_q &&
                  rx_b0_side_e === tx_b0_side_e && rx_b0_side_q === tx_b0_side_q &&
                  rx_b1_mid_q === tx_b1_mid_q && rx_b1_side_q === tx_b1_side_q &&
                  rx_b2_mid_q === tx_b2_mid_q && rx_b2_side_q === tx_b2_side_q,
                  "rx_feed_corrupt: uncovered flip preserves fields");
          end
        end
      end
      @(negedge clk);
      rx_bit_valid = 1'b0;
      @(posedge clk); #1;
      check(rx_valid === 1'b0, "rx_feed_corrupt: o_valid 1-cycle pulse");
      cov_flip = cov_flip + 1;
    end
  endtask

  // Watchdog: generous margin over the ~2.4 ms deterministic schedule.
  initial begin
    #5000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  integer i, k, band, qcode;
  integer cov_flip_hdr, cov_flip_b0, cov_flip_b1, cov_flip_b2, cov_flip_b3, cov_flip_uncov;
  integer cov_d5_boundary;
  reg [7:0] q_thr;

  initial begin
    lfsr = LFSR_SEED;
    cov_flip_hdr = 0; cov_flip_b0 = 0; cov_flip_b1 = 0;
    cov_flip_b2 = 0; cov_flip_b3 = 0; cov_flip_uncov = 0;
    cov_d5_boundary = 0;

    // ---- Phase 0: synchronous reset (requirement 1) -----------------------
    rx_q1 = 8'd255; rx_q2 = 8'd255; rx_q3 = 8'd255;
    repeat (3) @(posedge clk); #1;
    check(tx_busy === 1'b0 && tx_bit_valid === 1'b0 && tx_last === 1'b0 &&
          tx_bit_idx === 9'd0, "reset: TX outputs cleared");
    check(rx_busy === 1'b0 && rx_valid === 1'b0, "reset: RX busy/valid cleared");
    check(rx_crc_ok === 5'b00000, "reset: rx_crc_ok == 00000");
    check(rx_frame_ok === 1'b0, "reset: frame_ok == 0");
    check(rx_b0_en === 1'b0 && rx_b1_en === 1'b0 &&
          rx_b2_en === 1'b0 && rx_b3_en === 1'b0, "reset: all band enables == 0");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk); #1;
    check(tx_busy === 1'b0 && rx_busy === 1'b0 && rx_valid === 1'b0,
          "reset: no spurious activity after release");

    // ---- Phase 1: both frame lengths, full round-trip (requirement 2) -----
    // pad=0: all-zero payload corner
    tx_mode_id = 4'd0; tx_anchor_val = 14'd0;
    tx_b0_mid_e = 4'd0; tx_b0_mid_q = 96'd0;
    tx_b0_side_e = 4'd0; tx_b0_side_q = 96'd0;
    tx_b1_mid_q = 60'd0; tx_b1_side_q = 36'd0;
    tx_b2_mid_q = 18'd0; tx_b2_side_q = 12'd0;
    round_trip(0, -1, -1, 1'b0);
    // pad=1: random payload
    rand_payload;
    round_trip(1, -1, -1, 1'b0);

    // ---- Phase 2: start ignored while busy (requirement 3) ----------------
    // TX mid-start at bit 100, both lengths
    rand_payload;
    round_trip(0, 100, -1, 1'b0);
    rand_payload;
    round_trip(1, 100, -1, 1'b0);
    // RX mid-start at bit 150, both lengths
    rand_payload;
    round_trip(0, -1, 150, 1'b0);
    rand_payload;
    round_trip(1, -1, 150, 1'b0);

    // ---- Phase 3: RX stall safety (requirement 4) -------------------------
    rand_payload;
    round_trip(0, -1, -1, 1'b1);
    rand_payload;
    round_trip(1, -1, -1, 1'b1);

    // ---- Phase 4: single-bit corruption matrix (requirement 5) ------------
    rand_payload;
    build_expected(426);
    tx_capture(426, 1, -1);
    for (i = 0; i < 426; i = i + 1) begin
      rx_feed_corrupt(i);
      if (i < 30) cov_flip_hdr = cov_flip_hdr + 1;
      else if (i < 240) cov_flip_b0 = cov_flip_b0 + 1;
      else if (i < 340) cov_flip_b1 = cov_flip_b1 + 1;
      else if (i < 374) cov_flip_b2 = cov_flip_b2 + 1;
      else if (i < 378) cov_flip_b3 = cov_flip_b3 + 1;
      else cov_flip_uncov = cov_flip_uncov + 1;
    end
    check(cov_flip_hdr == 30, "corruption: hdr region count");
    check(cov_flip_b0 == 210, "corruption: b0 region count");
    check(cov_flip_b1 == 100, "corruption: b1 region count");
    check(cov_flip_b2 == 34, "corruption: b2 region count");
    check(cov_flip_b3 == 4, "corruption: b3 region count");
    check(cov_flip_uncov == 48, "corruption: tail+pad region count");

    // ---- Phase 5: D5 Q0.8 threshold sweep (requirement 6) -----------------
    // Feed base frame once clean to register crc_ok=11111.
    rx_feed(426, 1, -1, 1'b0);
    // Sweep all 256 codes for each band while idle.
    for (band = 1; band <= 3; band = band + 1) begin
      case (band)
        1: q_thr = 8'd231;
        2: q_thr = 8'd205;
        3: q_thr = 8'd154;
      endcase
      for (qcode = 0; qcode < 256; qcode = qcode + 1) begin
        @(negedge clk);
        rx_q1 = (band == 1) ? qcode[7:0] : 8'd255;
        rx_q2 = (band == 2) ? qcode[7:0] : 8'd255;
        rx_q3 = (band == 3) ? qcode[7:0] : 8'd255;
        @(posedge clk); #1;
        check(rx_crc_ok === 5'b11111, "D5: crc_ok still 11111");
        check(rx_frame_ok === 1'b1 && rx_b0_en === 1'b1,
              "D5: frame_ok and b0_en unaffected");
        if (band == 1) begin
          check(rx_b1_en === (qcode >= q_thr), "D5: b1_en threshold");
          check(rx_b2_en === 1'b1 && rx_b3_en === 1'b1,
                "D5: b2/b3 unaffected");
        end else if (band == 2) begin
          check(rx_b2_en === (qcode >= q_thr), "D5: b2_en threshold");
          check(rx_b1_en === 1'b1 && rx_b3_en === 1'b1,
                "D5: b1/b3 unaffected");
        end else begin
          check(rx_b3_en === (qcode >= q_thr), "D5: b3_en threshold");
          check(rx_b1_en === 1'b1 && rx_b2_en === 1'b1,
                "D5: b1/b2 unaffected");
        end
        cov_d5 = cov_d5 + 1;
        if (qcode == q_thr - 1 || qcode == q_thr)
          cov_d5_boundary = cov_d5_boundary + 1;
      end
    end
    check(cov_d5_boundary == 6, "D5: boundary codes checked");

    // ---- Phase 6: deterministic pseudo-random sweep (requirement 7) -------
    for (i = 0; i < 50; i = i + 1) begin
      rand_payload;
      round_trip(i % 2, -1, -1, 1'b0);
      cov_sweep = cov_sweep + 1;
    end

    // ---- Phase 7: mid-run reset abort + recovery --------------------------
    rand_payload;
    build_expected(384);
    @(negedge clk);
    tx_pad42 = 1'b0;
    tx_start = 1'b1;
    rx_pad42 = 1'b0;
    rx_q1 = 8'd255; rx_q2 = 8'd255; rx_q3 = 8'd255;
    rx_bit_valid = 1'b0;
    rx_start = 1'b1;
    @(posedge clk); #1;  // E0: TX accept + RX arm, TX bit 0 presented
    // Lockstep feed for 100 cycles: TX bit k drives RX bit k.
    for (k = 0; k < 100; k = k + 1) begin
      check(tx_bit_idx === k[8:0] && tx_busy === 1'b1,
            "abort: TX progressing");
      check(rx_busy === 1'b1 && rx_valid === 1'b0,
            "abort: RX busy, no valid yet");
      @(negedge clk);
      tx_start = 1'b0;
      rx_start = 1'b0;
      rx_bit = tx_bit;
      rx_bit_valid = tx_bit_valid;
      @(posedge clk); #1;
    end
    // Assert reset mid-frame with stimulus active (reset must win).
    @(negedge clk);
    rst_n = 1'b0;
    tx_start = 1'b1;
    rx_start = 1'b1;
    rx_bit_valid = 1'b1;
    @(posedge clk); #1;
    check(tx_busy === 1'b0 && tx_bit_valid === 1'b0 && tx_last === 1'b0 &&
          tx_bit_idx === 9'd0, "abort: TX cleared by reset");
    check(rx_busy === 1'b0 && rx_valid === 1'b0, "abort: RX cleared by reset");
    check(rx_crc_ok === 5'b00000, "abort: rx_crc_ok == 00000");
    check(rx_frame_ok === 1'b0, "abort: frame_ok == 0");
    check(rx_b0_en === 1'b0 && rx_b1_en === 1'b0 &&
          rx_b2_en === 1'b0 && rx_b3_en === 1'b0, "abort: all enables == 0");
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;
    tx_start = 1'b0;
    rx_start = 1'b0;
    rx_bit_valid = 1'b0;
    // Recovery: full round-trip with fresh payload.
    rand_payload;
    round_trip(0, -1, -1, 1'b0);

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_reset == 2, "coverage: reset events");
    check(cov_tx_bits == 24300, "coverage: TX bits checked");
    check(cov_rx_bits == 205776, "coverage: RX bits driven");
    check(cov_frames == 60, "coverage: round-trip frames");
    check(cov_start_ign == 4, "coverage: start-while-busy ignored");
    check(cov_flip == 426, "coverage: corruption positions");
    check(cov_d5 == 768, "coverage: D5 code checks");
    check(cov_sweep == 50, "coverage: sweep frames");
    check(cov_stall == 1074, "coverage: stall cycles");

    $display("COVERAGE: reset=%0d tx_bits=%0d rx_bits=%0d frames=%0d start_ign=%0d",
             cov_reset, cov_tx_bits, cov_rx_bits, cov_frames, cov_start_ign);
    $display("COVERAGE: stall=%0d flip=%0d d5=%0d sweep=%0d",
             cov_stall, cov_flip, cov_d5, cov_sweep);
    $display("PASS: tb_codec_pack_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
