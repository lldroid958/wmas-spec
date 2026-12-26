// =============================================================================
// phy_qam_mod.sv -- WMAS M2 Gray-coded QPSK / 16-QAM / 64-QAM symbol mapper
// Spec context: spec/sections/b-phy.adoc Sec 8 (DL 16-QAM data, QPSK ctrl) and
//               Sec 9 (UL QPSK data). 64-QAM included for headroom/extensibility.
//
// ASSUMPTION: spec/sections/b-phy.adoc does not freeze the exact Gray table,
//   fixed-point constellation scale, or 64-QAM option. Conventions used here:
//   * Q2.14 signed 16-bit I/Q (1.0 = 16384), unit average symbol energy (Es=1).
//     Exact odd multiples of unit spacing d_q keep adjacent points equidistant:
//       QPSK   (mod_sel=2'd0): d = 11585 (~16384/sqrt(2));  levels +/-1d
//       16-QAM (mod_sel=2'd1): d =  5181 (~16384/sqrt(10)); levels +/-1d,+/-3d
//       64-QAM (mod_sel=2'd2): d =  2528 (~16384/sqrt(42)); levels +/-1..+/-7d
//     Peak 64-QAM axis amplitude is 7*2528 = 17696 (+1.0801), leaving +5.35 dB
//     headroom in signed Q2.14 ([-32768, +32767]).
//   * Bit-to-symbol order matches MSB-first packing (params/bit_budget.yaml):
//       QPSK   : sym_bits[1] -> I,     sym_bits[0] -> Q
//       16-QAM : sym_bits[3:2] -> I,   sym_bits[1:0] -> Q
//       64-QAM : sym_bits[5:3] -> I,   sym_bits[2:0] -> Q
//   * Sign convention aligns with repo LLR convention (positive LLR => bit 0):
//       QPSK   1-bit Gray: 1 -> -1d, 0 -> +1d
//       16-QAM 2-bit Gray: 10 -> -3d, 11 -> -1d, 01 -> +1d, 00 -> +3d
//       64-QAM 3-bit Gray: 100->-7d, 101->-5d, 111->-3d, 110->-1d,
//                          010->+1d, 011->+3d, 001->+5d, 000->+7d
//   * mod_sel=2'd3 is reserved and produces out_valid=0 with zeroed I/Q.
//
// Latency: 1 clock cycle (registered outputs). Synchronous active-low rst_n.
// Icarus Verilog 12.0 (-g2012 -Wall) compatible.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module phy_qam_mod (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               in_valid,
    input  wire [1:0]         mod_sel,     // 0: QPSK, 1: 16-QAM, 2: 64-QAM, 3: reserved
    input  wire [5:0]         sym_bits,    // [1:0] QPSK, [3:0] 16-QAM, [5:0] 64-QAM
    output reg                out_valid,
    output reg  [1:0]         mod_sel_out,
    output reg  signed [15:0] out_i,       // Q2.14
    output reg  signed [15:0] out_q        // Q2.14
);
  localparam [1:0] MOD_QPSK   = 2'd0;
  localparam [1:0] MOD_16QAM  = 2'd1;
  localparam [1:0] MOD_64QAM  = 2'd2;

  localparam signed [15:0] QPSK_D  = 16'sd11585;
  localparam signed [15:0] QAM16_1 = 16'sd5181;
  localparam signed [15:0] QAM16_3 = 16'sd15543;
  localparam signed [15:0] QAM64_1 = 16'sd2528;
  localparam signed [15:0] QAM64_3 = 16'sd7584;
  localparam signed [15:0] QAM64_5 = 16'sd12640;
  localparam signed [15:0] QAM64_7 = 16'sd17696;

  function automatic signed [15:0] map_pam2(input b);
    begin
      map_pam2 = b ? (-QPSK_D) : QPSK_D;
    end
  endfunction

  function automatic signed [15:0] map_pam4(input [1:0] b);
    begin
      case (b)
        2'b10:   map_pam4 = -QAM16_3;
        2'b11:   map_pam4 = -QAM16_1;
        2'b01:   map_pam4 =  QAM16_1;
        default: map_pam4 =  QAM16_3; // 2'b00
      endcase
    end
  endfunction

  function automatic signed [15:0] map_pam8(input [2:0] b);
    begin
      case (b)
        3'b100:  map_pam8 = -QAM64_7;
        3'b101:  map_pam8 = -QAM64_5;
        3'b111:  map_pam8 = -QAM64_3;
        3'b110:  map_pam8 = -QAM64_1;
        3'b010:  map_pam8 =  QAM64_1;
        3'b011:  map_pam8 =  QAM64_3;
        3'b001:  map_pam8 =  QAM64_5;
        default: map_pam8 =  QAM64_7; // 3'b000
      endcase
    end
  endfunction

  always @(posedge clk) begin
    if (!rst_n) begin
      out_valid   <= 1'b0;
      mod_sel_out <= 2'd0;
      out_i       <= 16'sd0;
      out_q       <= 16'sd0;
    end else if (in_valid) begin
      case (mod_sel)
        MOD_QPSK: begin
          out_valid   <= 1'b1;
          mod_sel_out <= MOD_QPSK;
          out_i       <= map_pam2(sym_bits[1]);
          out_q       <= map_pam2(sym_bits[0]);
        end
        MOD_16QAM: begin
          out_valid   <= 1'b1;
          mod_sel_out <= MOD_16QAM;
          out_i       <= map_pam4(sym_bits[3:2]);
          out_q       <= map_pam4(sym_bits[1:0]);
        end
        MOD_64QAM: begin
          out_valid   <= 1'b1;
          mod_sel_out <= MOD_64QAM;
          out_i       <= map_pam8(sym_bits[5:3]);
          out_q       <= map_pam8(sym_bits[2:0]);
        end
        default: begin
          out_valid   <= 1'b0;
          mod_sel_out <= 2'd0;
          out_i       <= 16'sd0;
          out_q       <= 16'sd0;
        end
      endcase
    end else begin
      out_valid   <= 1'b0;
      mod_sel_out <= 2'd0;
      out_i       <= 16'sd0;
      out_q       <= 16'sd0;
    end
  end

endmodule
`default_nettype wire
