// =============================================================================
// codec_unpack_rx.sv — WMAS Mode 0 DL depacketizer + 5-CRC checker + D5 gating
// (C §7.1, §8, §8.1, §9; ECO v6.3-rev1.15).
// Bit-exact target: reference/wmas_ref/codec_pack.py::unpack_dl_mode0() and
// codec_decode.py::partial_decode_gate() (D5 thresholds 0.90 / 0.80 / 0.60).
//
// Receives one Mode 0 DL block MSB-first, one bit per i_bit_valid cycle:
//   384 bits (i_pad42=0) or 426 bits (i_pad42=1, 42 SR-2 pad bits consumed but
//   not stored — unpack_dl_mode0 ignores bits beyond index 383).
// Five inline MSB-first CRC engines recompute each word over its covered
// payload and compare bit-by-bit against the received CRC field:
//   hdr CRC-12 0x80F over bits [0..17],    field [18..29]
//   b0  CRC-10 0x233 over bits [30..229],  field [230..239]
//   b1  CRC-4  0x3   over bits [240..335], field [336..339]
//   b2  CRC-4  0x3   over bits [340..369], field [370..373]
//   b3  CRC-4  0x3   over 0 payload bits (=0), field [374..377]
// Tail [378..383] and pad [384..425] are CRC-uncovered (C §7.1).
//
// o_crc_ok = {b3, b2, b1, b0, hdr} (1 = pass).  D5 band-enable flags (C §9):
//   o_frame_ok = hdr_ok                      (hdr failure invalidates the frame)
//   o_b0_en    = hdr_ok & b0_ok              (Band 0 strictly CRC-gated, no LLR)
//   o_b1_en    = hdr_ok & b0_ok & b1_ok & (q1 >= 0.90)
//   o_b2_en    = hdr_ok & b0_ok & b2_ok & (q2 >= 0.80)
//   o_b3_en    = hdr_ok & b0_ok & b3_ok & (q3 >= 0.60)
// ASSUMPTION A2 (interface quantization): q_b arrives as unsigned Q0.8
// (i_q*/256 in [0,1)); thresholds are the exact integer images
// ceil(0.90*256)=231, ceil(0.80*256)=205, ceil(0.60*256)=154, so the integer
// compare is bit-exact vs the float compare for every Q0.8 code (the TB sweeps
// all 256 codes against partial_decode_gate).  C §9 freezes only the thresholds
// and mute rule; the LLR->q mapping is the PHY-to-codec interface, out of scope.
// The flags are combinational over the last completed frame's registered CRC
// results and the live q inputs; sample them with o_valid (or while idle).
//
// Handshake (ASSUMPTION A1): i_start accepted only when !o_busy; i_bit_valid
// qualifies each bit (stalls allowed); bits while idle are ignored.  o_valid
// is a 1-cycle pulse N cycles after the arm edge when i_bit_valid is
// continuous (N=384/426); parsed fields hold until the next accepted frame.
// =============================================================================
`default_nettype none
module codec_unpack_rx (
    input  wire        clk,
    input  wire        rst_n,        // synchronous, active-low
    input  wire        i_start,      // arm reception (ignored while busy)
    input  wire        i_pad42,      // 1: expect 426 bits (42 SR-2 pad), else 384
    input  wire        i_bit,        // MSB-first serial input bit
    input  wire        i_bit_valid,  // qualifies i_bit
    input  wire [7:0]  i_q1,         // Band 1 confidence, Q0.8 (q = i_q1/256)
    input  wire [7:0]  i_q2,         // Band 2 confidence, Q0.8
    input  wire [7:0]  i_q3,         // Band 3 confidence, Q0.8
    output wire        o_busy,
    output wire        o_valid,      // 1-clk pulse: frame parsed, CRCs final
    output wire [3:0]  o_mode_id,
    output wire [13:0] o_anchor_val,
    output wire [3:0]  o_b0_mid_e,
    output wire [95:0] o_b0_mid_q,   // 6 x 16-bit two's complement, sample n at [16n+:16]
    output wire [3:0]  o_b0_side_e,
    output wire [95:0] o_b0_side_q,
    output wire [59:0] o_b1_mid_q,   // 6 x 10-bit two's complement, sample n at [10n+:10]
    output wire [35:0] o_b1_side_q,
    output wire [17:0] o_b2_mid_q,   // 6 x  3-bit two's complement, sample n at [ 3n+: 3]
    output wire [11:0] o_b2_side_q,
    output wire [4:0]  o_crc_ok,     // {b3, b2, b1, b0, hdr}, 1 = pass
    output wire        o_frame_ok,   // hdr CRC pass (whole-frame validity, C §9)
    output wire        o_b0_en,      // D5: Band 0 decode enable (else PLC, C §10)
    output wire        o_b1_en,      // D5: Band 1 decode enable (else mute)
    output wire        o_b2_en,      // D5: Band 2 decode enable (else mute)
    output wire        o_b3_en       // D5: Band 3 decode enable (else mute)
);
  localparam [11:0] HDR_POLY = 12'h80F;
  localparam [9:0]  B0_POLY  = 10'h233;
  localparam [3:0]  B4_POLY  = 4'h3;
  // D5 Q0.8 threshold images of params/codec_adpcm.yaml d5_q{1,2,3}_threshold.
  localparam [7:0]  Q1_THR   = 8'd231;  // ceil(0.90*256)
  localparam [7:0]  Q2_THR   = 8'd205;  // ceil(0.80*256)
  localparam [7:0]  Q3_THR   = 8'd154;  // ceil(0.60*256)

  reg         busy_r;
  reg         pad_r;
  reg         valid_r;
  reg  [8:0]  cnt_r;
  reg  [383:0] sh_r;
  reg  [11:0] hdr_crc_r;
  reg  [9:0]  b0_crc_r;
  reg  [3:0]  b1_crc_r, b2_crc_r;
  reg         hdr_err_r, b0_err_r, b1_err_r, b2_err_r, b3_err_r;

  wire step_w  = busy_r && i_bit_valid;
  wire hdr_p_w = step_w && (cnt_r <  9'd18);
  wire hdr_c_w = step_w && (cnt_r >= 9'd18)  && (cnt_r < 9'd30);
  wire b0_p_w  = step_w && (cnt_r >= 9'd30)  && (cnt_r < 9'd230);
  wire b0_c_w  = step_w && (cnt_r >= 9'd230) && (cnt_r < 9'd240);
  wire b1_p_w  = step_w && (cnt_r >= 9'd240) && (cnt_r < 9'd336);
  wire b1_c_w  = step_w && (cnt_r >= 9'd336) && (cnt_r < 9'd340);
  wire b2_p_w  = step_w && (cnt_r >= 9'd340) && (cnt_r < 9'd370);
  wire b2_c_w  = step_w && (cnt_r >= 9'd370) && (cnt_r < 9'd374);
  wire b3_c_w  = step_w && (cnt_r >= 9'd374) && (cnt_r < 9'd378);
  wire last_w  = step_w && (cnt_r == (pad_r ? 9'd425 : 9'd383));

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      busy_r    <= 1'b0;
      pad_r     <= 1'b0;
      valid_r   <= 1'b0;
      cnt_r     <= 9'd0;
      sh_r      <= 384'd0;
      hdr_crc_r <= 12'd0;
      b0_crc_r  <= 10'd0;
      b1_crc_r  <= 4'd0;
      b2_crc_r  <= 4'd0;
      hdr_err_r <= 1'b1;   // reset: no valid frame -> all CRCs report fail
      b0_err_r  <= 1'b1;
      b1_err_r  <= 1'b1;
      b2_err_r  <= 1'b1;
      b3_err_r  <= 1'b1;
    end else begin
      valid_r <= 1'b0;                     // o_valid is a 1-cycle pulse
      if (!busy_r) begin
        if (i_start) begin
          busy_r    <= 1'b1;
          pad_r     <= i_pad42;
          cnt_r     <= 9'd0;
          sh_r      <= 384'd0;
          hdr_crc_r <= 12'd0;
          b0_crc_r  <= 10'd0;
          b1_crc_r  <= 4'd0;
          b2_crc_r  <= 4'd0;
          hdr_err_r <= 1'b0;
          b0_err_r  <= 1'b0;
          b1_err_r  <= 1'b0;
          b2_err_r  <= 1'b0;
          b3_err_r  <= 1'b0;
        end
      end else if (step_w) begin
        // Store only the first 384 bits; SR-2 pad bits are consumed, not stored.
        if (cnt_r < 9'd384) sh_r <= {sh_r[382:0], i_bit};
        // Payload windows: recompute CRC MSB-first over received bits.
        if (hdr_p_w)
          hdr_crc_r <= {hdr_crc_r[10:0], 1'b0} ^ ((hdr_crc_r[11] ^ i_bit) ? HDR_POLY : 12'd0);
        if (b0_p_w)
          b0_crc_r  <= {b0_crc_r[8:0], 1'b0}  ^ ((b0_crc_r[9]  ^ i_bit) ? B0_POLY  : 10'd0);
        if (b1_p_w)
          b1_crc_r  <= {b1_crc_r[2:0], 1'b0}  ^ ((b1_crc_r[3]  ^ i_bit) ? B4_POLY  : 4'd0);
        if (b2_p_w)
          b2_crc_r  <= {b2_crc_r[2:0], 1'b0}  ^ ((b2_crc_r[3]  ^ i_bit) ? B4_POLY  : 4'd0);
        // CRC windows: compare received field bit vs computed MSB, then shift.
        if (hdr_c_w) begin
          hdr_err_r <= hdr_err_r | (i_bit ^ hdr_crc_r[11]);
          hdr_crc_r <= {hdr_crc_r[10:0], 1'b0};
        end
        if (b0_c_w) begin
          b0_err_r  <= b0_err_r | (i_bit ^ b0_crc_r[9]);
          b0_crc_r  <= {b0_crc_r[8:0], 1'b0};
        end
        if (b1_c_w) begin
          b1_err_r  <= b1_err_r | (i_bit ^ b1_crc_r[3]);
          b1_crc_r  <= {b1_crc_r[2:0], 1'b0};
        end
        if (b2_c_w) begin
          b2_err_r  <= b2_err_r | (i_bit ^ b2_crc_r[3]);
          b2_crc_r  <= {b2_crc_r[2:0], 1'b0};
        end
        // Band 3: zero-bit payload -> computed CRC = init^xorout = 0.
        if (b3_c_w) b3_err_r <= b3_err_r | i_bit;
        if (last_w) begin
          busy_r  <= 1'b0;
          valid_r <= 1'b1;
          cnt_r   <= 9'd0;
        end else begin
          cnt_r <= cnt_r + 9'd1;
        end
      end
    end
  end

  // ---- Field extraction (bit i of the frame lands in sh_r[383-i]) -----------
  assign o_mode_id    = sh_r[383:380];
  assign o_anchor_val = sh_r[379:366];
  assign o_b0_mid_e   = sh_r[353:350];
  assign o_b0_mid_q   = {sh_r[269:254], sh_r[285:270], sh_r[301:286],
                         sh_r[317:302], sh_r[333:318], sh_r[349:334]};
  assign o_b0_side_e  = sh_r[253:250];
  assign o_b0_side_q  = {sh_r[169:154], sh_r[185:170], sh_r[201:186],
                         sh_r[217:202], sh_r[233:218], sh_r[249:234]};
  assign o_b1_mid_q   = {sh_r[93:84], sh_r[103:94], sh_r[113:104],
                         sh_r[123:114], sh_r[133:124], sh_r[143:134]};
  assign o_b1_side_q  = {sh_r[53:48], sh_r[59:54], sh_r[65:60],
                         sh_r[71:66], sh_r[77:72], sh_r[83:78]};
  assign o_b2_mid_q   = {sh_r[28:26], sh_r[31:29], sh_r[34:32],
                         sh_r[37:35], sh_r[40:38], sh_r[43:41]};
  assign o_b2_side_q  = {sh_r[15:14], sh_r[17:16], sh_r[19:18],
                         sh_r[21:20], sh_r[23:22], sh_r[25:24]};

  wire hdr_ok = ~hdr_err_r;
  wire b0_ok  = ~b0_err_r;
  wire b1_ok  = ~b1_err_r;
  wire b2_ok  = ~b2_err_r;
  wire b3_ok  = ~b3_err_r;

  assign o_crc_ok   = {b3_ok, b2_ok, b1_ok, b0_ok, hdr_ok};
  assign o_frame_ok = hdr_ok;
  assign o_b0_en    = hdr_ok & b0_ok;
  assign o_b1_en    = hdr_ok & b0_ok & b1_ok & (i_q1 >= Q1_THR);
  assign o_b2_en    = hdr_ok & b0_ok & b2_ok & (i_q2 >= Q2_THR);
  assign o_b3_en    = hdr_ok & b0_ok & b3_ok & (i_q3 >= Q3_THR);
  assign o_busy     = busy_r;
  assign o_valid    = valid_r;
endmodule
`default_nettype wire
