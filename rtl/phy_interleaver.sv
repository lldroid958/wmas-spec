// =============================================================================
// phy_interleaver.sv -- WMAS M2 block/frequency interleaver + deinterleaver
// Spec context: spec/sections/b-phy.adoc Sec 5.1, Sec 6.1, Sec 8, Sec 9:
//   mode_sel=2'd0: DL 10-pair R=3/4  -- 128 SC x 4 b/SC = 512 coded bits (4x128)
//   mode_sel=2'd1: DL  8-pair R=2/3  -- 160 SC x 4 b/SC = 640 coded bits (4x160)
//                  (also matches DL 8-pair R=3/4 block size = 640 coded bits)
//   mode_sel=2'd2: UL  6-mic  R=3/4  -- 125 SC x 2 b/SC = 250 coded bits (2x125)
//   mode_sel=2'd3: DL control SC     --  80 SC x 2 b/SC = 160 coded bits (2x80)
//
// ASSUMPTION: spec/sections/b-phy.adoc Sec 8 specifies "Depth-128 per-pair
//   interleaver" for 10-pair DL but does not freeze the exact permutation
//   polynomial or the 8-pair / UL / control permutations. This module uses a
//   deterministic, strictly bijective 2-step block/frequency matrix + bit-plane
//   rotation + coprime subcarrier scatter:
//     Write input k in 0..N-1 as row = floor(k/C), col = k mod C (N = R*C).
//     col_out  = (col * 33) mod C      (gcd(33, C) == 1 for C in {128,160,125,80})
//                                      (4-SC DL cluster gaps: 31/29 bits; 5-SC UL: 19)
//     row_out  = (row + col) mod R     (rotates bits across QAM/QPSK reliability)
//     pi(k)    = col_out * R + row_out
//   Forward interleave (deinterleave=0): writes mem[pi(k)] = in[k], reads mem[j].
//   Deinterleave       (deinterleave=1): writes mem[k] = in[k], reads mem[pi(j)].
//   Because the address steppers advance col_out += 33 mod C via a single
//   conditional subtract and row_out via low-bit add, zero multipliers/dividers
//   are inferred. Forward + inverse are exact inverses for any DATA_W (1-bit
//   hard coded bits or multi-bit soft LLRs).
//
// Handshake: pulse start when !busy to latch mode_sel and deinterleave, stream
//   N beats on in_valid && in_ready, then consume N beats on out_valid &&
//   out_ready (out_last=1 on beat N-1, block_done pulses on final transfer).
//   Full backpressure support on both ends; synchronous active-low rst_n.
//
// Icarus Verilog 12.0 (-g2012 -Wall) compatible.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module phy_interleaver #(
    parameter integer DATA_W = 8
)(
    input  wire              clk,
    input  wire              rst_n,
    input  wire              start,
    input  wire [1:0]        mode_sel,      // 0: 512, 1: 640, 2: 250, 3: 160
    input  wire              deinterleave,  // 0: interleave, 1: deinterleave
    input  wire              in_valid,
    output wire              in_ready,
    input  wire [DATA_W-1:0] in_data,
    output reg               out_valid,
    input  wire              out_ready,
    output reg  [DATA_W-1:0] out_data,
    output reg               out_last,
    output reg  [9:0]        out_idx,
    output wire              busy,
    output reg               block_done
);
  localparam [1:0] ST_IDLE  = 2'd0;
  localparam [1:0] ST_LOAD  = 2'd1;
  localparam [1:0] ST_DRAIN = 2'd2;

  localparam [8:0] COL_STRIDE = 9'd33;

  reg [1:0]        state;
  reg [1:0]        mode_r;
  reg              deint_r;
  reg [9:0]        block_len_r;
  reg [7:0]        col_len_r;
  reg [9:0]        cnt;
  reg [1:0]        row_c;
  reg [7:0]        col_c;
  reg [7:0]        col_perm;

  reg [DATA_W-1:0] mem [0:639];

  assign busy     = (state != ST_IDLE);
  assign in_ready = (state == ST_LOAD);

  // Mode table: length N and column count C (R=4 for mode_r[1]==0, R=2 for 1)
  function automatic [9:0] mode_block_len(input [1:0] m);
    begin
      case (m)
        2'd0:    mode_block_len = 10'd512; // 4 x 128
        2'd1:    mode_block_len = 10'd640; // 4 x 160
        2'd2:    mode_block_len = 10'd250; // 2 x 125
        default: mode_block_len = 10'd160; // 2 x 80
      endcase
    end
  endfunction

  function automatic [7:0] mode_col_len(input [1:0] m);
    begin
      case (m)
        2'd0:    mode_col_len = 8'd128;
        2'd1:    mode_col_len = 8'd160;
        2'd2:    mode_col_len = 8'd125;
        default: mode_col_len = 8'd80;
      endcase
    end
  endfunction

  // Current permuted address pi(cnt) computed strictly from stepper registers
  wire [1:0] row_perm_4 = row_c + col_c[1:0];
  wire       row_perm_2 = row_c[0] ^ col_c[0];
  wire [9:0] perm_addr  = mode_r[1] ? {1'b0, col_perm, row_perm_2}
                                    : {col_perm, row_perm_4};

  wire [9:0] wr_addr = deint_r ? cnt       : perm_addr;
  wire [9:0] rd_addr = deint_r ? perm_addr : cnt;

  wire [8:0] col_perm_sum = {1'b0, col_perm} + COL_STRIDE;
  wire [8:0] col_perm_sub = col_perm_sum - {1'b0, col_len_r};
  wire [7:0] col_perm_nxt = (col_perm_sum >= {1'b0, col_len_r})
                            ? col_perm_sub[7:0]
                            : col_perm_sum[7:0];
  wire       col_at_last  = (col_c == (col_len_r - 8'd1));

  wire can_issue = (!out_valid) || out_ready;
  wire out_fire  = out_valid && out_ready;
  wire in_fire   = in_valid && in_ready;

  always @(posedge clk) begin
    if (!rst_n) begin
      state       <= ST_IDLE;
      mode_r      <= 2'd0;
      deint_r     <= 1'b0;
      block_len_r <= 10'd512;
      col_len_r   <= 8'd128;
      cnt         <= 10'd0;
      row_c       <= 2'd0;
      col_c       <= 8'd0;
      col_perm    <= 8'd0;
      out_valid   <= 1'b0;
      out_data    <= {DATA_W{1'b0}};
      out_last    <= 1'b0;
      out_idx     <= 10'd0;
      block_done  <= 1'b0;
    end else begin
      block_done <= 1'b0;

      case (state)
        ST_IDLE: begin
          out_valid <= 1'b0;
          out_last  <= 1'b0;
          out_idx   <= 10'd0;
          if (start) begin
            mode_r      <= mode_sel;
            deint_r     <= deinterleave;
            block_len_r <= mode_block_len(mode_sel);
            col_len_r   <= mode_col_len(mode_sel);
            cnt         <= 10'd0;
            row_c       <= 2'd0;
            col_c       <= 8'd0;
            col_perm    <= 8'd0;
            state       <= ST_LOAD;
          end
        end

        ST_LOAD: begin
          if (in_fire) begin
            mem[wr_addr] <= in_data;
            if (cnt == (block_len_r - 10'd1)) begin
              cnt      <= 10'd0;
              row_c    <= 2'd0;
              col_c    <= 8'd0;
              col_perm <= 8'd0;
              state    <= ST_DRAIN;
            end else begin
              cnt <= cnt + 10'd1;
              if (col_at_last) begin
                col_c    <= 8'd0;
                col_perm <= 8'd0;
                row_c    <= row_c + 2'd1;
              end else begin
                col_c    <= col_c + 8'd1;
                col_perm <= col_perm_nxt;
              end
            end
          end
        end

        ST_DRAIN: begin
          if (out_fire && out_last) begin
            out_valid  <= 1'b0;
            out_data   <= {DATA_W{1'b0}};
            out_last   <= 1'b0;
            out_idx    <= 10'd0;
            block_done <= 1'b1;
            state      <= ST_IDLE;
          end else if (can_issue && (cnt < block_len_r)) begin
            out_valid <= 1'b1;
            out_data  <= mem[rd_addr];
            out_last  <= (cnt == (block_len_r - 10'd1));
            out_idx   <= cnt;
            cnt       <= cnt + 10'd1;
            if (col_at_last) begin
              col_c    <= 8'd0;
              col_perm <= 8'd0;
              row_c    <= row_c + 2'd1;
            end else begin
              col_c    <= col_c + 8'd1;
              col_perm <= col_perm_nxt;
            end
          end
        end

        default: begin
          state     <= ST_IDLE;
          out_valid <= 1'b0;
          out_last  <= 1'b0;
        end
      endcase
    end
  end

endmodule
`default_nettype wire
