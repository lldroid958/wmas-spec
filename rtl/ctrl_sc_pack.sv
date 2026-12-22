// =============================================================================
// ctrl_sc_pack.sv — WMAS M2 DL Control SC 80-bit packetizer (D §2, M2-CTRL-1).
// Bit-exact target: reference/wmas_ref/ctrl_plane.py::pack_dl_control().
//
// Instantiates rtl/ctrl_crc16.sv directly (no duplicate CRC engine).
// Packed 80-bit payload layout (MSB-first, bit 0 at payload[79], D §2):
//   [79:76] epoch            ( 4 b)
//   [75:72] next_epoch       ( 4 b)
//   [71:60] activation_delta (12 b)
//   [59:56] map_id           ( 4 b)
//   [55:40] crc16            (16 b, CRC-16-CCITT-FALSE over 58 covered bits)
//   [39:6]  reserved         (34 b)
//   [5:0]   tail             ( 6 b, forced 6'd0 for K=7 FEC termination)
//
// Covered bits fed MSB-first to ctrl_crc16 (58 bits):
//   {epoch[3:0], next_epoch[3:0], activation_delta[11:0], map_id[3:0], reserved[33:0]}
//
// ASSUMPTION: start is accepted only when busy == 0 (pulses while busy are
// ignored); inputs are latched on the accept edge E0. ctrl_crc16 is loaded
// with INIT on E0, shifts 58 bits on E1..E58, and payload/valid register on
// E59 (latency = 59 clk, back-to-back period = 60 clk). valid is a 1-cycle
// pulse; payload holds its value until the next frame completes.
// =============================================================================
`default_nettype none
module ctrl_sc_pack (
    input  wire        clk,
    input  wire        rst_n,            // synchronous, active-low
    input  wire        start,            // 1-cycle frame start pulse (ignored while busy)
    input  wire [3:0]  epoch,
    input  wire [3:0]  next_epoch,
    input  wire [11:0] activation_delta,
    input  wire [3:0]  map_id,
    input  wire [33:0] reserved,
    output wire        busy,
    output wire        valid,            // 1-cycle pulse when payload is finalized
    output wire [79:0] payload           // MSB-first 80-bit DL Control SC payload
);
  localparam [1:0] ST_IDLE  = 2'd0;
  localparam [1:0] ST_CRC   = 2'd1;
  localparam [1:0] ST_FINAL = 2'd2;
  localparam [5:0] LAST_BIT = 6'd57;     // 58 covered bits: indices 0..57

  reg [1:0]  state_r;
  reg [5:0]  bit_cnt_r;
  reg [23:0] header_r;
  reg [33:0] reserved_r;
  reg [57:0] sh_r;
  reg [79:0] payload_r;
  reg        valid_r;

  wire        accept_w   = (state_r == ST_IDLE) && start;
  wire        crc_init_w = accept_w;
  wire        crc_en_w   = (state_r == ST_CRC);
  wire        crc_bit_w  = sh_r[57];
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
      state_r    <= ST_IDLE;
      bit_cnt_r  <= 6'd0;
      header_r   <= 24'd0;
      reserved_r <= 34'd0;
      sh_r       <= 58'd0;
      payload_r  <= 80'd0;
      valid_r    <= 1'b0;
    end else begin
      valid_r <= 1'b0;
      case (state_r)
        ST_IDLE: begin
          if (start) begin
            header_r   <= {epoch, next_epoch, activation_delta, map_id};
            reserved_r <= reserved;
            sh_r       <= {epoch, next_epoch, activation_delta, map_id, reserved};
            bit_cnt_r  <= 6'd0;
            state_r    <= ST_CRC;
          end
        end

        ST_CRC: begin
          sh_r <= {sh_r[56:0], 1'b0};
          if (bit_cnt_r == LAST_BIT) begin
            bit_cnt_r <= 6'd0;
            state_r   <= ST_FINAL;
          end else begin
            bit_cnt_r <= bit_cnt_r + 6'd1;
          end
        end

        ST_FINAL: begin
          // Tail bits [5:0] are explicitly forced to 6'd0 (D §2).
          payload_r <= {header_r, crc_w, reserved_r, 6'd0};
          valid_r   <= 1'b1;
          state_r   <= ST_IDLE;
        end

        default: begin
          state_r <= ST_IDLE;
        end
      endcase
    end
  end

  assign busy    = (state_r != ST_IDLE);
  assign valid   = valid_r;
  assign payload = payload_r;
endmodule
`default_nettype wire
