// =============================================================================
// lvds_exp_deframer.sv — LEX v1 ("LVDS Expansion") frame deserializer (Area 6).
// Bit-exact target: tools/budget_lvds_expansion.py::unpack_frame() (Task 15).
//
// Instantiates rtl/ctrl_crc16.sv directly (NO duplicate CRC engine).
//
// Fixed-profile deframer: NSLOTS / TELEM_BYTES pin the expected body geometry
// (the task permits a fixed/parameterized telemetry length).  It hunts the
// 16-bit preamble 0xA5C3 on the incoming MSB-first serial stream (arbitrary
// leading idle/garbage bits are tolerated), then captures exactly
// 72 + 24*NSLOTS + 8*TELEM_BYTES body bits + 16 CRC bits.  CRC-16-CCITT-FALSE is
// recomputed over header+audio+telemetry (preamble excluded) and compared with
// the received CRC.  frame_valid pulses for 1 clk on the edge after the last CRC
// bit; crc_ok = (calc_crc == rx_crc).  len_match flags whether the header's
// n_audio_slots/tlen fields equal this instance's NSLOTS/TELEM_BYTES (a header
// bit flip in those fields still yields frame_valid with crc_ok == 0).
//
// ASSUMPTION: in_data[l] = lane l (lane 0 = earlier serial bit), matching
// stripe_bits()/the framer.  Because ctrl_crc16 absorbs 1 bit/clk, the deframer
// core runs at the serial bit rate: for LANES > 1 it accepts one LANES-bit word
// every LANES clks via in_valid/in_ready backpressure (in_ready = word buffer
// empty).  A production ECO may add a parallel CRC step; Task 17 mandates
// reusing ctrl_crc16 verbatim, so full-rate N-lane capture is out of scope.
// ASSUMPTION: the fixed profile pins the consumed bit count; frames whose
// on-wire length differs from this profile will fail CRC and the receiver
// returns to preamble hunt.  Protocol field validation beyond CRC/len_match
// (version/endpoint/range checks done by unpack_frame) is left to the consumer;
// raw fields are exposed for that.  All decoded outputs register atomically with
// frame_valid and hold until the next frame completes; reset clears frame_valid,
// crc_ok, len_match and all field registers.
// =============================================================================
`default_nettype none
module lvds_exp_deframer #(
    parameter integer LANES       = 1,   // 1, 2 or 4
    parameter integer NSLOTS      = 2,   // expected 24-bit audio slots (1..32)
    parameter integer TELEM_BYTES = 8    // expected telemetry bytes (0..255)
) (
    input  wire        clk,
    input  wire        rst_n,            // synchronous, active-low
    input  wire        in_valid,
    input  wire [LANES-1:0] in_data,     // in_data[l] = lane l
    output wire        in_ready,         // accept in_data when in_valid && in_ready
    output wire        frame_valid,      // 1-cycle pulse when decode & CRC final
    output wire        crc_ok,           // 1 when calc_crc == rx_crc
    output wire        len_match,        // 1 when header nslots/tlen == profile
    output wire [3:0]  protocol_version,
    output wire [1:0]  endpoint_type,
    output wire        fs_mode,
    output wire [1:0]  lanes_log2,
    output wire [2:0]  reserved,
    output wire [15:0] capability_mask,
    output wire [3:0]  tdd_phase,
    output wire [23:0] frame_counter,
    output wire [7:0]  n_audio_slots,
    output wire [7:0]  telem_len,
    output wire [NSLOTS*24-1:0] audio_slots,                 // slot 0 (ch0) at MSB end
    output wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_data, // byte 0 at MSB end
    output wire [15:0] rx_crc,
    output wire [15:0] calc_crc
);
  localparam integer AUD_BITS = NSLOTS * 24;
  localparam integer TEL_BITS = TELEM_BYTES * 8;
  localparam integer TEL_W    = (TELEM_BYTES > 0) ? TEL_BITS : 2; // dummy width when 0
  localparam integer TEL_LAST = (TEL_BITS > 0) ? TEL_BITS - 1 : 0;

  localparam [15:0] PREAMBLE = 16'hA5C3;
  localparam [7:0]  P_NSLOTS = NSLOTS;
  localparam [7:0]  P_TLEN   = TELEM_BYTES;

  localparam [2:0] ST_HUNT = 3'd0;
  localparam [2:0] ST_HDR  = 3'd1;
  localparam [2:0] ST_AUD  = 3'd2;
  localparam [2:0] ST_TEL  = 3'd3;
  localparam [2:0] ST_CRC  = 3'd4;

  // ---- Input lane unstriping: emit one serial bit per clk (lane 0 first). ----
  wire bit_valid_w;
  wire bit_w;
  generate
    if (LANES == 1) begin : g_in1
      assign in_ready    = 1'b1;
      assign bit_valid_w = in_valid;
      assign bit_w       = in_data[0];
    end else begin : g_inN
      reg [LANES-1:0] word_r;
      reg [3:0]       cnt_r;
      assign in_ready    = (cnt_r == 0);
      assign bit_valid_w = (cnt_r != 0) || in_valid;
      assign bit_w       = (cnt_r != 0) ? word_r[0] : in_data[0];
      always @(posedge clk) begin
        if (!rst_n) begin
          word_r <= 0;
          cnt_r  <= 0;
        end else if (cnt_r != 0) begin
          word_r <= {1'b0, word_r[LANES-1:1]};
          cnt_r  <= cnt_r - 4'd1;
        end else if (in_valid) begin
          word_r <= {1'b0, in_data[LANES-1:1]};
          cnt_r  <= LANES - 1;
        end
      end
    end
  endgenerate

  reg [2:0]          state_r;
  reg [15:0]         sync_r;
  reg [71:0]         hdr_r;
  reg [AUD_BITS-1:0]  audio_r;
  reg [TEL_W-1:0]    telem_r;
  reg [15:0]         rx_crc_r;
  reg [6:0]          hdr_cnt_r;
  reg [9:0]          aud_cnt_r;
  reg [10:0]         tel_cnt_r;
  reg [3:0]          crc_cnt_r;

  reg        frame_valid_r;
  reg        crc_ok_r;
  reg        len_match_r;
  reg [3:0]  version_r;
  reg [1:0]  endpoint_r;
  reg        fs_r;
  reg [1:0]  lanes_r;
  reg [2:0]  reserved_r;
  reg [15:0] cap_r;
  reg [3:0]  phase_r;
  reg [23:0] fc_r;
  reg [7:0]  nslots_r;
  reg [7:0]  tlen_r;
  reg [AUD_BITS-1:0] audio_out_r;
  reg [TEL_W-1:0]    telem_out_r;
  reg [15:0] rx_crc_out_r;
  reg [15:0] calc_crc_r;

  wire sync_match_w = ({sync_r[14:0], bit_w} == PREAMBLE);
  wire in_body_w    = (state_r == ST_HDR) || (state_r == ST_AUD) || (state_r == ST_TEL);
  wire crc_init_w   = bit_valid_w && (state_r == ST_HUNT) && sync_match_w;
  wire crc_en_w     = bit_valid_w && in_body_w;
  wire crc_bit_w    = bit_w;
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
      state_r       <= ST_HUNT;
      sync_r        <= 0;
      hdr_r         <= 0;
      audio_r       <= 0;
      telem_r       <= 0;
      rx_crc_r      <= 0;
      hdr_cnt_r     <= 0;
      aud_cnt_r     <= 0;
      tel_cnt_r     <= 0;
      crc_cnt_r     <= 0;
      frame_valid_r <= 1'b0;
      crc_ok_r      <= 1'b0;
      len_match_r   <= 1'b0;
      version_r     <= 0;
      endpoint_r    <= 0;
      fs_r          <= 1'b0;
      lanes_r       <= 0;
      reserved_r    <= 0;
      cap_r         <= 0;
      phase_r       <= 0;
      fc_r          <= 0;
      nslots_r      <= 0;
      tlen_r        <= 0;
      audio_out_r   <= 0;
      telem_out_r   <= 0;
      rx_crc_out_r  <= 0;
      calc_crc_r    <= 0;
    end else begin
      frame_valid_r <= 1'b0;
      if (bit_valid_w) begin
        case (state_r)
          ST_HUNT: begin
            if (sync_match_w) begin
              sync_r    <= 16'h0;
              hdr_cnt_r <= 0;
              state_r   <= ST_HDR;      // crc_init pulses this edge (preamble excluded)
            end else begin
              sync_r <= {sync_r[14:0], bit_w};
            end
          end

          ST_HDR: begin
            hdr_r <= {hdr_r[70:0], bit_w};
            if (hdr_cnt_r == 7'd71) begin
              hdr_cnt_r <= 0;
              aud_cnt_r <= 0;
              state_r   <= ST_AUD;
            end else begin
              hdr_cnt_r <= hdr_cnt_r + 7'd1;
            end
          end

          ST_AUD: begin
            audio_r <= {audio_r[AUD_BITS-2:0], bit_w};
            if (aud_cnt_r == AUD_BITS-1) begin
              aud_cnt_r <= 0;
              if (TELEM_BYTES > 0) begin
                tel_cnt_r <= 0;
                state_r   <= ST_TEL;
              end else begin
                crc_cnt_r <= 0;
                state_r   <= ST_CRC;
              end
            end else begin
              aud_cnt_r <= aud_cnt_r + 10'd1;
            end
          end

          ST_TEL: begin
            telem_r <= {telem_r[TEL_W-2:0], bit_w};
            if (tel_cnt_r == TEL_LAST) begin
              tel_cnt_r <= 0;
              crc_cnt_r <= 0;
              state_r   <= ST_CRC;
            end else begin
              tel_cnt_r <= tel_cnt_r + 11'd1;
            end
          end

          ST_CRC: begin
            rx_crc_r <= {rx_crc_r[14:0], bit_w};
            if (crc_cnt_r == 4'd15) begin
              crc_cnt_r     <= 0;
              version_r     <= hdr_r[71:68];
              endpoint_r    <= hdr_r[67:66];
              fs_r          <= hdr_r[65];
              lanes_r       <= hdr_r[64:63];
              reserved_r    <= hdr_r[62:60];
              cap_r         <= hdr_r[59:44];
              phase_r       <= hdr_r[43:40];
              fc_r          <= hdr_r[39:16];
              nslots_r      <= hdr_r[15:8];
              tlen_r        <= hdr_r[7:0];
              audio_out_r   <= audio_r;
              telem_out_r   <= telem_r;
              rx_crc_out_r  <= {rx_crc_r[14:0], bit_w};
              calc_crc_r    <= crc_w;
              crc_ok_r      <= (crc_w == {rx_crc_r[14:0], bit_w});
              len_match_r   <= (hdr_r[15:8] == P_NSLOTS) && (hdr_r[7:0] == P_TLEN);
              frame_valid_r <= 1'b1;
              state_r       <= ST_HUNT;   // resume hunt immediately (back-to-back safe)
            end else begin
              crc_cnt_r <= crc_cnt_r + 4'd1;
            end
          end

          default: state_r <= ST_HUNT;
        endcase
      end
    end
  end

  assign frame_valid      = frame_valid_r;
  assign crc_ok           = crc_ok_r;
  assign len_match        = len_match_r;
  assign protocol_version = version_r;
  assign endpoint_type    = endpoint_r;
  assign fs_mode          = fs_r;
  assign lanes_log2       = lanes_r;
  assign reserved         = reserved_r;
  assign capability_mask  = cap_r;
  assign tdd_phase        = phase_r;
  assign frame_counter    = fc_r;
  assign n_audio_slots    = nslots_r;
  assign telem_len        = tlen_r;
  assign audio_slots      = audio_out_r;
  assign telem_data       = telem_out_r;
  assign rx_crc           = rx_crc_out_r;
  assign calc_crc         = calc_crc_r;
endmodule
`default_nettype wire
