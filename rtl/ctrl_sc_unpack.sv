// =============================================================================
// ctrl_sc_unpack.sv — WMAS M2 DL Control SC 80-bit depacketizer (D §2, M2-CTRL-1).
// Bit-exact target: reference/wmas_ref/ctrl_plane.py::unpack_dl_control().
//
// Instantiates rtl/ctrl_crc16.sv directly (no duplicate CRC engine).
// Unpacks MSB-first 80-bit payload:
//   [79:76] epoch            ( 4 b)
//   [75:72] next_epoch       ( 4 b)
//   [71:60] activation_delta (12 b)
//   [59:56] map_id           ( 4 b)
//   [55:40] rx_crc           (16 b)
//   [39:6]  reserved         (34 b)
//   [5:0]   tail             ( 6 b, excluded from CRC coverage)
//
// Recomputes CRC-16-CCITT-FALSE over the 58 covered bits {payload[79:56], payload[39:6]}
// and reports crc_ok = (calc_crc == rx_crc) and tail_zero_ok = (tail == 6'd0).
//
// ASSUMPTION: start is accepted only when busy == 0 (pulses while busy are
// ignored); payload is latched on the accept edge E0. Latency = 59 clk from E0
// to the 1-cycle valid pulse (back-to-back period = 60 clk). All decoded
// outputs update atomically with valid and hold until the next frame completes;
// reset clears valid, crc_ok, tail_zero_ok, and all field registers to zero.
// =============================================================================
`default_nettype none
module ctrl_sc_unpack (
    input  wire        clk,
    input  wire        rst_n,            // synchronous, active-low
    input  wire        start,            // 1-cycle start pulse (ignored while busy)
    input  wire [79:0] payload,          // MSB-first 80-bit received frame
    output wire        busy,
    output wire        valid,            // 1-cycle pulse when decode & CRC are final
    output wire [3:0]  epoch,
    output wire [3:0]  next_epoch,
    output wire [11:0] activation_delta,
    output wire [3:0]  map_id,
    output wire [33:0] reserved,
    output wire [5:0]  tail,             // ASSUMPTION: exposed alongside tail_zero_ok
    output wire [15:0] rx_crc,
    output wire [15:0] calc_crc,
    output wire        crc_ok,           // 1 when calc_crc == rx_crc
    output wire        tail_zero_ok      // 1 when tail == 6'd0
);
  localparam [1:0] ST_IDLE  = 2'd0;
  localparam [1:0] ST_CRC   = 2'd1;
  localparam [1:0] ST_FINAL = 2'd2;
  localparam [5:0] LAST_BIT = 6'd57;     // 58 covered bits: indices 0..57

  reg [1:0]  state_r;
  reg [5:0]  bit_cnt_r;
  reg [79:0] rx_frame_r;
  reg [57:0] sh_r;

  reg        valid_r;
  reg [3:0]  epoch_r;
  reg [3:0]  next_epoch_r;
  reg [11:0] activation_delta_r;
  reg [3:0]  map_id_r;
  reg [33:0] reserved_r;
  reg [5:0]  tail_r;
  reg [15:0] rx_crc_r;
  reg [15:0] calc_crc_r;
  reg        crc_ok_r;
  reg        tail_zero_ok_r;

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
      state_r            <= ST_IDLE;
      bit_cnt_r          <= 6'd0;
      rx_frame_r         <= 80'd0;
      sh_r               <= 58'd0;
      valid_r            <= 1'b0;
      epoch_r            <= 4'd0;
      next_epoch_r       <= 4'd0;
      activation_delta_r <= 12'd0;
      map_id_r           <= 4'd0;
      reserved_r         <= 34'd0;
      tail_r             <= 6'd0;
      rx_crc_r           <= 16'd0;
      calc_crc_r         <= 16'd0;
      crc_ok_r           <= 1'b0;
      tail_zero_ok_r     <= 1'b0;
    end else begin
      valid_r <= 1'b0;
      case (state_r)
        ST_IDLE: begin
          if (start) begin
            rx_frame_r <= payload;
            // 58 covered bits: 24-bit header [79:56] + 34-bit reserved [39:6]
            sh_r       <= {payload[79:56], payload[39:6]};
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
          epoch_r            <= rx_frame_r[79:76];
          next_epoch_r       <= rx_frame_r[75:72];
          activation_delta_r <= rx_frame_r[71:60];
          map_id_r           <= rx_frame_r[59:56];
          rx_crc_r           <= rx_frame_r[55:40];
          reserved_r         <= rx_frame_r[39:6];
          tail_r             <= rx_frame_r[5:0];
          calc_crc_r         <= crc_w;
          crc_ok_r           <= (crc_w == rx_frame_r[55:40]);
          tail_zero_ok_r     <= (rx_frame_r[5:0] == 6'd0);
          valid_r            <= 1'b1;
          state_r            <= ST_IDLE;
        end

        default: begin
          state_r <= ST_IDLE;
        end
      endcase
    end
  end

  assign busy             = (state_r != ST_IDLE);
  assign valid            = valid_r;
  assign epoch            = epoch_r;
  assign next_epoch       = next_epoch_r;
  assign activation_delta = activation_delta_r;
  assign map_id           = map_id_r;
  assign reserved         = reserved_r;
  assign tail             = tail_r;
  assign rx_crc           = rx_crc_r;
  assign calc_crc         = calc_crc_r;
  assign crc_ok           = crc_ok_r;
  assign tail_zero_ok     = tail_zero_ok_r;
endmodule
`default_nettype wire
