// =============================================================================
// codec_pack_tx.sv — WMAS Mode 0 DL packetizer (C §7.1, §8, §8.1; ECO v6.3-rev1.15)
// Bit-exact target: reference/wmas_ref/codec_pack.py::pack_dl_mode0().
//
// Serializes one Mode 0 DL block MSB-first, one bit per clock:
//   [0..17]    header payload : {mode_id[3:0], anchor_val[13:0]}
//   [18..29]   CRC-12 0x80F over the 18-bit header payload (init 0, xorout 0)
//   [30..229]  Band 0 payload : Mid codeword {e[3:0], q0..q5 x16s} then Side (200 b)
//   [230..239] CRC-10 0x233 over the 200-bit Band 0 payload
//   [240..335] Band 1 payload : Mid 6x10s then Side 6x6s (96 b)
//   [336..339] CRC-4 0x3 over the 96-bit Band 1 payload
//   [340..369] Band 2 payload : Mid 6x3s then Side 6x2s (30 b)
//   [370..373] CRC-4 0x3 over the 30-bit Band 2 payload
//   [374..377] CRC-4 0x3 over the 0-bit Band 3 payload = init^xorout = 4'h0
//   [378..383] 6 zero convolutional tail bits
//   [384..425] optional 42 SR-2 known-zero pad bits (i_pad42=1 -> 426 total)
// All CRCs are generated inline (serial LFSR) MSB-first in transmitted bit
// order, mirroring codec_decode.crc_bits with refin=false, init=0, xorout=0.
// Samples arrive as flat two's-complement buses, sample n at [W*n +: W];
// no arithmetic is performed, so two's-complement patterns pass through exactly.
//
// Handshake (ASSUMPTION A1, same convention as cmfb_analysis):
//   i_start is accepted only when o_busy=0; pulses while busy are ignored.
//   The accept edge loads all inputs; bit k is presented in cycle k after the
//   accept edge (o_bit_valid=1, o_bit_idx=k); o_last marks bit N-1; o_busy
//   clears N cycles after accept (N=384 or 426).  Back-to-back period = N+1.
// =============================================================================
`default_nettype none
module codec_pack_tx (
    input  wire        clk,
    input  wire        rst_n,        // synchronous, active-low
    input  wire        i_start,      // frame request pulse (ignored while busy)
    input  wire        i_pad42,      // 1: append 42 SR-2 zero pad bits (426 total)
    input  wire [3:0]  i_mode_id,
    input  wire [13:0] i_anchor_val,
    input  wire [3:0]  i_b0_mid_e,
    input  wire [95:0] i_b0_mid_q,   // 6 x 16-bit two's complement, sample n at [16n+:16]
    input  wire [3:0]  i_b0_side_e,
    input  wire [95:0] i_b0_side_q,
    input  wire [59:0] i_b1_mid_q,   // 6 x 10-bit two's complement, sample n at [10n+:10]
    input  wire [35:0] i_b1_side_q,  // 6 x  6-bit two's complement, sample n at [ 6n+: 6]
    input  wire [17:0] i_b2_mid_q,   // 6 x  3-bit two's complement, sample n at [ 3n+: 3]
    input  wire [11:0] i_b2_side_q,  // 6 x  2-bit two's complement, sample n at [ 2n+: 2]
    output wire        o_busy,
    output wire        o_bit,        // MSB-first serial output bit
    output wire        o_bit_valid,  // high while a frame bit is presented
    output wire [8:0]  o_bit_idx,    // 0..383 (or 0..425 with pad)
    output wire        o_last        // high together with the final frame bit
);
  // CRC polynomials frozen in params/codec_decode.yaml (MSB-first, no reflection).
  localparam [11:0] HDR_POLY = 12'h80F;  // x^12+x^11+x^3+x^2+x+1
  localparam [9:0]  B0_POLY  = 10'h233;  // x^10+x^9+x^5+x^4+x+1
  localparam [3:0]  B4_POLY  = 4'h3;     // x^4+x+1
  // init = xorout = 0 for all five words (params/codec_decode.yaml).

  // ---- Transmission-order codeword assembly (pure wiring, C §8.1) -----------
  wire [17:0] hdr_pay_w = {i_mode_id, i_anchor_val};
  wire [99:0] b0_mid_w  = {i_b0_mid_e,
                           i_b0_mid_q[15:0],  i_b0_mid_q[31:16], i_b0_mid_q[47:32],
                           i_b0_mid_q[63:48], i_b0_mid_q[79:64], i_b0_mid_q[95:80]};
  wire [99:0] b0_side_w = {i_b0_side_e,
                           i_b0_side_q[15:0],  i_b0_side_q[31:16], i_b0_side_q[47:32],
                           i_b0_side_q[63:48], i_b0_side_q[79:64], i_b0_side_q[95:80]};
  wire [59:0] b1_mid_w  = {i_b1_mid_q[9:0],  i_b1_mid_q[19:10], i_b1_mid_q[29:20],
                           i_b1_mid_q[39:30], i_b1_mid_q[49:40], i_b1_mid_q[59:50]};
  wire [35:0] b1_side_w = {i_b1_side_q[5:0],  i_b1_side_q[11:6],  i_b1_side_q[17:12],
                           i_b1_side_q[23:18], i_b1_side_q[29:24], i_b1_side_q[35:30]};
  wire [17:0] b2_mid_w  = {i_b2_mid_q[2:0],  i_b2_mid_q[5:3],  i_b2_mid_q[8:6],
                           i_b2_mid_q[11:9], i_b2_mid_q[14:12], i_b2_mid_q[17:15]};
  wire [11:0] b2_side_w = {i_b2_side_q[1:0], i_b2_side_q[3:2], i_b2_side_q[5:4],
                           i_b2_side_q[7:6], i_b2_side_q[9:8], i_b2_side_q[11:10]};

  // 384-bit skeleton: payload in place, CRC/tail slots zero (filled by the mux).
  wire [383:0] frame_w = {hdr_pay_w, 12'd0,
                          b0_mid_w, b0_side_w, 10'd0,
                          b1_mid_w, b1_side_w, 4'd0,
                          b2_mid_w, b2_side_w, 4'd0,
                          4'd0, 6'd0};

  reg         busy_r;
  reg         pad_r;
  reg  [8:0]  cnt_r;
  reg  [383:0] sh_r;
  reg  [11:0] hdr_crc_r;
  reg  [9:0]  b0_crc_r;
  reg  [3:0]  b1_crc_r, b2_crc_r, b3_crc_r;

  // ---- Field-region decode (bit-index windows, C §7.1) ----------------------
  wire hdr_p_w = busy_r && (cnt_r <  9'd18);
  wire hdr_c_w = busy_r && (cnt_r >= 9'd18)  && (cnt_r < 9'd30);
  wire b0_p_w  = busy_r && (cnt_r >= 9'd30)  && (cnt_r < 9'd230);
  wire b0_c_w  = busy_r && (cnt_r >= 9'd230) && (cnt_r < 9'd240);
  wire b1_p_w  = busy_r && (cnt_r >= 9'd240) && (cnt_r < 9'd336);
  wire b1_c_w  = busy_r && (cnt_r >= 9'd336) && (cnt_r < 9'd340);
  wire b2_p_w  = busy_r && (cnt_r >= 9'd340) && (cnt_r < 9'd370);
  wire b2_c_w  = busy_r && (cnt_r >= 9'd370) && (cnt_r < 9'd374);
  wire b3_c_w  = busy_r && (cnt_r >= 9'd374) && (cnt_r < 9'd378);
  wire last_w  = busy_r && (cnt_r == (pad_r ? 9'd425 : 9'd383));

  // ---- Output bit mux: skeleton bit, overridden inside CRC windows ----------
  logic bit_mux;
  always_comb begin
    bit_mux = sh_r[383];
    if      (hdr_c_w) bit_mux = hdr_crc_r[11];
    else if (b0_c_w)  bit_mux = b0_crc_r[9];
    else if (b1_c_w)  bit_mux = b1_crc_r[3];
    else if (b2_c_w)  bit_mux = b2_crc_r[3];
    else if (b3_c_w)  bit_mux = b3_crc_r[3];
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      busy_r    <= 1'b0;
      pad_r     <= 1'b0;
      cnt_r     <= 9'd0;
      sh_r      <= 384'd0;
      hdr_crc_r <= 12'd0;
      b0_crc_r  <= 10'd0;
      b1_crc_r  <= 4'd0;
      b2_crc_r  <= 4'd0;
      b3_crc_r  <= 4'd0;
    end else if (!busy_r) begin
      if (i_start) begin
        busy_r    <= 1'b1;
        pad_r     <= i_pad42;
        cnt_r     <= 9'd0;
        sh_r      <= frame_w;
        hdr_crc_r <= 12'd0;   // INIT; xorout=0, register holds the final CRC at emission
        b0_crc_r  <= 10'd0;
        b1_crc_r  <= 4'd0;
        b2_crc_r  <= 4'd0;
        b3_crc_r  <= 4'd0;    // crc_bits([],4,...) = INIT^XOROUT = 0, never updated
      end
    end else begin
      // Inline MSB-first CRC over each payload bit as it is transmitted
      // (mirrors crc_bits: msb=reg[W-1]; reg<<=1; if (msb^bit) reg^=poly).
      if (hdr_p_w)
        hdr_crc_r <= {hdr_crc_r[10:0], 1'b0} ^ ((hdr_crc_r[11] ^ bit_mux) ? HDR_POLY : 12'd0);
      if (b0_p_w)
        b0_crc_r  <= {b0_crc_r[8:0], 1'b0}  ^ ((b0_crc_r[9]  ^ bit_mux) ? B0_POLY  : 10'd0);
      if (b1_p_w)
        b1_crc_r  <= {b1_crc_r[2:0], 1'b0}  ^ ((b1_crc_r[3]  ^ bit_mux) ? B4_POLY  : 4'd0);
      if (b2_p_w)
        b2_crc_r  <= {b2_crc_r[2:0], 1'b0}  ^ ((b2_crc_r[3]  ^ bit_mux) ? B4_POLY  : 4'd0);
      // CRC windows: emit the finalized register MSB-first (shift out).
      if (hdr_c_w) hdr_crc_r <= {hdr_crc_r[10:0], 1'b0};
      if (b0_c_w)  b0_crc_r  <= {b0_crc_r[8:0],  1'b0};
      if (b1_c_w)  b1_crc_r  <= {b1_crc_r[2:0],  1'b0};
      if (b2_c_w)  b2_crc_r  <= {b2_crc_r[2:0],  1'b0};
      if (b3_c_w)  b3_crc_r  <= {b3_crc_r[2:0],  1'b0};
      // Skeleton shifts every frame cycle; after 384 shifts it is all-zero,
      // which naturally emits the 42 SR-2 pad zeros (no byte alignment, C §8.1).
      sh_r <= {sh_r[382:0], 1'b0};
      if (last_w) begin
        busy_r <= 1'b0;
        cnt_r  <= 9'd0;
      end else begin
        cnt_r <= cnt_r + 9'd1;
      end
    end
  end

  assign o_busy      = busy_r;
  assign o_bit       = bit_mux;
  assign o_bit_valid = busy_r;
  assign o_bit_idx   = cnt_r;
  assign o_last      = last_w;
endmodule
`default_nettype wire
