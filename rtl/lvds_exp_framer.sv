// =============================================================================
// lvds_exp_framer.sv — LEX v1 ("LVDS Expansion") frame serializer (Area 6).
// Bit-exact target: tools/budget_lvds_expansion.py::pack_frame() (Qwen Task 15).
//
// Instantiates rtl/ctrl_crc16.sv directly (NO duplicate CRC engine).
//
// Wire layout (MSB-first, raw NRZ; budget_lvds_expansion.py section 3):
//   [preamble 16b = 0xA5C3][header 72b][audio 24b x NSLOTS]
//   [telemetry 8b x TELEM_BYTES][CRC 16b]
// header (72 b, MSB-first):
//   protocol_version[4] endpoint_type[2] fs_mode[1] lanes_log2[2] reserved[3]=0
//   capability_mask[16] tdd_phase[4] frame_counter[24] n_audio_slots[8] tlen[8]
// CRC-16-CCITT-FALSE (poly 0x1021, init 0xFFFF, xorout 0x0000, MSB-first, no
// reflection) covers header+audio+telemetry; preamble is EXCLUDED.  CRC is
// appended MSB-first.  Body bit count = 72 + 24*NSLOTS + 8*TELEM_BYTES is always
// a multiple of 8, so FRAME_BITS = body + 32 is a multiple of LANES in {1,2,4}
// and stripe_bits() needs no zero padding for this profile.
//
// Lane striping matches stripe_bits(): serial bit i -> lane (i % LANES),
// MSB-first.  out_data[l] carries lane l; lane 0 is the earlier serial bit of
// each word.  One out_data word per clk (word clock = per-lane line rate).
//
// ASSUMPTION: out_data[l] = lane l (lane 0 = earlier bit); one word/clk.  The
// Python model only defines the raw NRZ bit order, not the parallel port map.
// ASSUMPTION: start is accepted only when busy == 0 (pulses while busy ignored);
// all inputs are latched on the accept edge E0.  audio_slots packs slot 0 (ch0)
// at the MSB end, slot NSLOTS-1 at the LSB end; telem_data packs byte 0 at the
// MSB end (big-endian, first-on-wire = MSB), matching to_bytes(..., "big").
// ASSUMPTION: ctrl_crc16 is a 1-bit/clk serial engine, so the framer runs a
// bit-serial CRC pre-pass (BODY_BITS clk) before emitting the frame at LANES
// bits/clk.  First out word registers at E0+BODY_BITS+2; last at
// E0+BODY_BITS+1+WORDS (WORDS = FRAME_BITS/LANES).  A production ECO may swap in
// a parallel CRC update, but Task 17 mandates reusing ctrl_crc16 verbatim.
// =============================================================================
`default_nettype none
module lvds_exp_framer #(
    parameter integer LANES       = 1,   // 1, 2 or 4 (stripe_bits profile)
    parameter integer NSLOTS      = 2,   // 24-bit audio slots, 1..32 (stereo default)
    parameter integer TELEM_BYTES = 8    // telemetry/CSI bytes, 0..255 (tool CLI default 8)
) (
    input  wire        clk,
    input  wire        rst_n,            // synchronous, active-low
    input  wire        start,            // 1-cycle start pulse (ignored while busy)
    input  wire [3:0]  protocol_version,
    input  wire [1:0]  endpoint_type,    // 0 Base / 1 IEM_RX / 2 Mic_TX
    input  wire        fs_mode,          // 0 = 48 kHz, 1 = 96 kHz
    input  wire [15:0] capability_mask,
    input  wire [3:0]  tdd_phase,
    input  wire [23:0] frame_counter,
    input  wire [NSLOTS*24-1:0] audio_slots,                  // slot 0 (ch0) at MSB end
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_data, // byte 0 at MSB end
    output wire        busy,
    output wire        out_valid,        // high for WORDS consecutive words
    output wire        frame_sync,       // 1 on the first out word of a frame
    output wire [LANES-1:0] out_data     // out_data[l] = lane l
);
  localparam integer AUD_BITS   = NSLOTS * 24;
  localparam integer TEL_BITS   = TELEM_BYTES * 8;
  localparam integer BODY_BITS  = 72 + AUD_BITS + TEL_BITS;
  localparam integer FRAME_BITS = 32 + BODY_BITS;
  localparam integer WORDS      = FRAME_BITS / LANES;

  localparam [15:0] PREAMBLE    = 16'hA5C3;
  localparam [1:0]  LANES_LOG2  = (LANES == 4) ? 2'd2 : (LANES == 2) ? 2'd1 : 2'd0;
  localparam [7:0]  P_NSLOTS    = NSLOTS;        // truncated to 8 b (<= 32)
  localparam [7:0]  P_TLEN      = TELEM_BYTES;   // truncated to 8 b (<= 255)

  localparam [1:0] ST_IDLE = 2'd0;
  localparam [1:0] ST_CRC  = 2'd1;
  localparam [1:0] ST_LOAD = 2'd2;
  localparam [1:0] ST_TX   = 2'd3;

  // 72-bit header, MSB-first (bit 71 transmitted first).
  wire [71:0] hdr_w = {protocol_version, endpoint_type, fs_mode, LANES_LOG2,
                       3'b000, capability_mask, tdd_phase, frame_counter,
                       P_NSLOTS, P_TLEN};

  wire [BODY_BITS-1:0] body_w;
  generate
    if (TELEM_BYTES == 0) begin : g_body_notel
      assign body_w = {hdr_w, audio_slots};
    end else begin : g_body_tel
      assign body_w = {hdr_w, audio_slots, telem_data};
    end
  endgenerate

  reg [1:0]           state_r;
  reg [11:0]          bit_cnt_r;
  reg [11:0]          word_cnt_r;
  reg [BODY_BITS-1:0]  body_r;
  reg [FRAME_BITS-1:0] sh_r;
  reg                 out_valid_r;
  reg                 frame_sync_r;
  reg [LANES-1:0]     out_data_r;

  // Lane map: out_data[l] = lane l = serial bit (word*LANES + l), lane 0 first.
  // The frame shift register holds the next serial bit at its MSB, so lane l
  // taps sh_r[FRAME_BITS-1-l] (bit-reversed slice of the top LANES bits).
  wire [LANES-1:0] out_data_w;
  genvar gl;
  generate
    for (gl = 0; gl < LANES; gl = gl + 1) begin : g_lane_map
      assign out_data_w[gl] = sh_r[FRAME_BITS-1-gl];
    end
  endgenerate

  wire        accept_w   = (state_r == ST_IDLE) && start;
  wire        crc_init_w = accept_w;
  wire        crc_en_w   = (state_r == ST_CRC);
  wire        crc_bit_w  = sh_r[FRAME_BITS-1];
  wire [15:0] crc_w;

  ctrl_crc16 u_crc (
      .clk      (clk),
      .rst_n    (rst_n),
      .crc_init (crc_init_w),
      .crc_en   (crc_en_w),
      .crc_bit  (crc_bit_w),
      .crc      (crc_w)
  );

  always @(posedge clk) begin
    if (!rst_n) begin
      state_r      <= ST_IDLE;
      bit_cnt_r    <= 0;
      word_cnt_r   <= 0;
      body_r       <= 0;
      sh_r         <= 0;
      out_valid_r  <= 1'b0;
      frame_sync_r <= 1'b0;
      out_data_r   <= 0;
    end else begin
      out_valid_r  <= 1'b0;
      frame_sync_r <= 1'b0;
      case (state_r)
        ST_IDLE: begin
          if (start) begin
            body_r    <= body_w;
            sh_r      <= {body_w, 32'h0};   // body at MSB end, 32 zero placeholder
            bit_cnt_r <= 0;
            state_r   <= ST_CRC;
          end
        end

        ST_CRC: begin
          // Feed body MSB-first to ctrl_crc16, one bit per clk.
          sh_r <= {sh_r[FRAME_BITS-2:0], 1'b0};
          if (bit_cnt_r == BODY_BITS-1) begin
            bit_cnt_r <= 0;
            state_r   <= ST_LOAD;
          end else begin
            bit_cnt_r <= bit_cnt_r + 12'd1;
          end
        end

        ST_LOAD: begin
          // crc_w is final after the last ST_CRC edge; assemble the full frame.
          sh_r       <= {PREAMBLE, body_r, crc_w};
          word_cnt_r <= 0;
          state_r    <= ST_TX;
        end

        ST_TX: begin
          out_valid_r  <= 1'b1;
          frame_sync_r <= (word_cnt_r == 0);
          out_data_r   <= out_data_w;
          sh_r         <= {sh_r[FRAME_BITS-LANES-1:0], {LANES{1'b0}}};
          if (word_cnt_r == WORDS-1) begin
            word_cnt_r <= 0;
            state_r    <= ST_IDLE;
          end else begin
            word_cnt_r <= word_cnt_r + 12'd1;
          end
        end

        default: state_r <= ST_IDLE;
      endcase
    end
  end

  assign busy       = (state_r != ST_IDLE);
  assign out_valid  = out_valid_r;
  assign frame_sync = frame_sync_r;
  assign out_data   = out_data_r;
endmodule
`default_nettype wire
