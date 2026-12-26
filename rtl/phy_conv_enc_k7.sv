// WMAS M2 PHY K=7 punctured convolutional encoder (B §8-9).
// Bit-exact target: tools/study_dl_fec_short_block.py::k7_encode / k7_rate_plan.
//
// Parameters:
//   POLY_A, POLY_B : 7-bit generator polynomials presented delay 0..6 at bits
//                    6..0 (win = {u_t, u_{t-1}, ..., u_{t-6}}).
//                    Defaults match B §8 ([171, 133]_8) and
//                    tools/study_dl_fec_short_block.py (G1=0o171 -> X,
//                    G2=0o133 -> Y).  Override POLY_A=7'o133, POLY_B=7'o171
//                    for IEEE 802.11 [133o, 171o] output ordering.
//
// Runtime code rates (rate_sel latched on first accepted bit of each block):
//   2'b00 : R=1/2  X=[1],     Y=[1]     (2 coded bits/step; 384 -> 768)
//   2'b01 : R=2/3  X=[1,1],   Y=[1,0]   (period 2; 384 -> 576, 426 -> 639)
//   2'b10 : R=3/4  X=[1,1,0], Y=[1,0,1] (period 3; 384 -> 512, 187 -> 250)
//   2'b11 : reserved, safely treated as R=1/2.
//
// Termination:
//   Zero-terminated (state starts at 0 and resets to 0 after each block).
//   When append_tail=1 (latched on first accepted bit of a block), six zero
//   tail bits (K-1=6) are automatically flushed after the input bit marked
//   with in_last.  When append_tail=0, the caller supplies the full trellis
//   input sequence (including any zero tail bits).
//
// # ASSUMPTION: outer rate-matching repetition (e.g. 576 -> 640 in
//   study_dl_fec_short_block.py for 8-pair R=2/3) is outside this core
//   punctured encoder; exact punctured lengths are 768 / 576 / 512 (T=384),
//   639 (T=426 R=2/3), 640 (T=480 R=3/4), 250 (T=187 R=3/4), 160 (T=80 R=1/2).
// # ASSUMPTION: synchronous active-low rst_n matches repo RTL convention
//   (e.g. rtl/ctrl_crc16.sv).  1-bit/cycle streaming ready/valid interface.
`timescale 1ns/1ps
`default_nettype none
module phy_conv_enc_k7 #(
    parameter [6:0] POLY_A = 7'o171,
    parameter [6:0] POLY_B = 7'o133
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [1:0] rate_sel,
    input  wire       append_tail,
    input  wire       in_valid,
    output wire       in_ready,
    input  wire       in_bit,
    input  wire       in_last,
    output reg        out_valid,
    input  wire       out_ready,
    output reg        out_bit,
    output reg        out_last,
    output wire       busy
);
    localparam [1:0] RATE_12 = 2'b00;
    localparam [1:0] RATE_23 = 2'b01;
    localparam [1:0] RATE_34 = 2'b10;
    localparam [2:0] TAIL_LEN = 3'd6;

    reg [5:0] shift_reg;      // {u_{t-1}, ..., u_{t-6}}
    reg       in_block;
    reg [1:0] rate_r;
    reg       append_tail_r;
    reg [1:0] p_idx;
    reg [2:0] tail_cnt;

    reg       pend_valid;
    reg       pend_bit;
    reg       pend_last;

    wire       out_can_load = (~out_valid) || out_ready;
    wire       step_can_fire = (~pend_valid) && out_can_load;
    wire       step_is_tail = (tail_cnt != 3'd0);
    wire [1:0] rate_norm = (rate_sel == 2'b11) ? RATE_12 : rate_sel;
    wire [1:0] rate_eff = in_block ? rate_r : rate_norm;
    wire       append_tail_eff = in_block ? append_tail_r : append_tail;

    wire       u_t = step_is_tail ? 1'b0 : in_bit;
    wire [6:0] win = {u_t, shift_reg};
    wire       g_a = ^(win & POLY_A);
    wire       g_b = ^(win & POLY_B);

    wire       keep_a = (rate_eff == RATE_34) ? (p_idx != 2'd2) : 1'b1;
    wire       keep_b = (rate_eff == RATE_23) ? (p_idx == 2'd0) :
                        (rate_eff == RATE_34) ? (p_idx != 2'd1) : 1'b1;

    wire [1:0] p_next = (rate_eff == RATE_23) ? ((p_idx == 2'd1) ? 2'd0 : 2'd1) :
                        (rate_eff == RATE_34) ? ((p_idx == 2'd2) ? 2'd0 : (p_idx + 2'd1)) :
                        2'd0;

    wire       step_fire = step_can_fire && (step_is_tail || in_valid);
    wire       is_final_step = step_is_tail ? (tail_cnt == 3'd1) :
                               (in_last && (~append_tail_eff));

    assign in_ready = (~step_is_tail) && step_can_fire;
    assign busy = in_block || step_is_tail || pend_valid || out_valid;

    always @(posedge clk) begin
        if (!rst_n) begin
            shift_reg     <= 6'd0;
            in_block      <= 1'b0;
            rate_r        <= RATE_12;
            append_tail_r <= 1'b0;
            p_idx         <= 2'd0;
            tail_cnt      <= 3'd0;
            pend_valid    <= 1'b0;
            pend_bit      <= 1'b0;
            pend_last     <= 1'b0;
            out_valid     <= 1'b0;
            out_bit       <= 1'b0;
            out_last      <= 1'b0;
        end else if (step_fire) begin
            // Emit first kept bit immediately; buffer second kept bit (if any).
            out_valid <= 1'b1;
            if (keep_a && keep_b) begin
                out_bit    <= g_a;
                out_last   <= 1'b0;
                pend_valid <= 1'b1;
                pend_bit   <= g_b;
                pend_last  <= is_final_step;
            end else if (keep_a) begin
                out_bit    <= g_a;
                out_last   <= is_final_step;
                pend_valid <= 1'b0;
                pend_bit   <= 1'b0;
                pend_last  <= 1'b0;
            end else begin
                out_bit    <= g_b;
                out_last   <= is_final_step;
                pend_valid <= 1'b0;
                pend_bit   <= 1'b0;
                pend_last  <= 1'b0;
            end

            if (is_final_step) begin
                shift_reg     <= 6'd0;
                in_block      <= 1'b0;
                rate_r        <= RATE_12;
                append_tail_r <= 1'b0;
                p_idx         <= 2'd0;
                tail_cnt      <= 3'd0;
            end else begin
                shift_reg     <= {u_t, shift_reg[5:1]};
                in_block      <= 1'b1;
                rate_r        <= rate_eff;
                append_tail_r <= append_tail_eff;
                p_idx         <= p_next;
                if (step_is_tail)
                    tail_cnt <= tail_cnt - 3'd1;
                else if (in_last && append_tail_eff)
                    tail_cnt <= TAIL_LEN;
            end
        end else if (pend_valid && out_can_load) begin
            out_valid  <= 1'b1;
            out_bit    <= pend_bit;
            out_last   <= pend_last;
            pend_valid <= 1'b0;
            pend_bit   <= 1'b0;
            pend_last  <= 1'b0;
        end else if (out_ready) begin
            out_valid <= 1'b0;
            out_bit   <= 1'b0;
            out_last  <= 1'b0;
        end
    end
endmodule
`default_nettype wire
