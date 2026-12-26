// WMAS M2 PHY 64-state soft-decision punctured K=7 Viterbi decoder (B §8-9).
// Bit-exact target: tools/study_dl_fec_short_block.py::k7_depuncture /
// viterbi_decode for the supplied quantized signed LLRs.
//
// Parameters:
//   LLR_W         : signed two's-complement LLR width.  Values are clamped
//                   symmetrically to [-MAX_LLR, +MAX_LLR] where
//                   MAX_LLR = 2^(LLR_W-1) - 1; positive -> bit 0,
//                   negative -> bit 1, 0 -> erasure / punctured.
//                   Default 4 ([-7..+7]); set LLR_W=3 ([-3..+3]) to match
//                   B §8 3-bit LLR literally.
//   MAX_BLOCK_LEN : maximum trellis steps per block (default 512 covers
//                   DL 384/400/426/480, UL 187, DL ctrl 80).
//   POLY_A,POLY_B : 7-bit generator polynomials (delay 0..6 at bits 6..0).
//                   Defaults match B §8 ([171, 133]_8) and
//                   tools/study_dl_fec_short_block.py (G1=0o171, G2=0o133).
//                   Override POLY_A=7'o133, POLY_B=7'o171 for IEEE 802.11
//                   [133o, 171o] output ordering.
//
// Architecture & latency @ 40.000 MHz (params/latency_budget.yaml: dec_fast = 35 us = 1400 cyc):
//   - Streaming 1 channel LLR/cycle depuncturer + 64-state parallel radix-2 ACS
//     (1 trellis step finishes immediately when its kept bit(s) arrive).
//   - 4 interleaved survivor memory banks (64 bits x ceil(MAX_BLOCK_LEN/4) each)
//     enabling 4-bit/cycle traceback (ceil(T/4) cycles) into forward-order buf.
//   - Forward-order 1 bit/cycle output (first bit driven on exit from traceback).
//   - End-to-end cycles (first in_valid to out_last, inclusive):
//       T=384 R=3/4 (512 LLRs): 512 + 1 +  96 + 383 + 1 =  993 cyc (24.825 us)
//       T=384 R=2/3 (576 LLRs): 576 + 1 +  96 + 383 + 1 = 1057 cyc (26.425 us)
//       T=384 R=1/2 (768 LLRs): 768 + 1 +  96 + 383 + 1 = 1249 cyc (31.225 us)
//       T=400 R=1/2 (800 LLRs): 800 + 1 + 100 + 399 + 1 = 1301 cyc (32.525 us)
//       T=426 R=2/3 (639 LLRs): 639 + 1 + 107 + 425 + 1 = 1173 cyc (29.325 us)
//       T=480 R=3/4 (640 LLRs): 640 + 1 + 120 + 479 + 1 = 1241 cyc (31.025 us)
//
// # ASSUMPTION: non-renormalizing unsigned PM width PM_W = LLR_W + clog2(MAX) + 3
//   guarantees PM_MAX_VALID < PM_INF < PM_MAX with zero wraparound for any block
//   length <= MAX_BLOCK_LEN (512 * 28 = 14336 < 32768 at LLR_W=4).
// # ASSUMPTION: 4-bank async-read survivor storage maps to distributed LUTRAM
//   in Xilinx 7-series (or registers); exact SRAM macro mapping is deferred.
// # ASSUMPTION: SR-2 known-zero spare-bit pruning and outer 576->640 Chase
//   repetition combining are outside this core depuncturer/Viterbi block.
// # ASSUMPTION: synchronous active-low rst_n matches repo RTL convention.
`timescale 1ns/1ps
`default_nettype none
module phy_viterbi_k7 #(
    parameter integer LLR_W         = 4,
    parameter integer MAX_BLOCK_LEN = 512,
    parameter [6:0]   POLY_A        = 7'o171,
    parameter [6:0]   POLY_B        = 7'o133
) (
    input  wire                    clk,
    input  wire                    rst_n,
    input  wire [1:0]              rate_sel,
    input  wire                    term_zero,
    input  wire                    in_valid,
    output wire                    in_ready,
    input  wire signed [LLR_W-1:0] in_llr,
    input  wire                    in_last,
    output reg                     out_valid,
    input  wire                    out_ready,
    output reg                     out_bit,
    output reg                     out_last,
    output reg                     out_trunc,
    output reg                     busy
);
    localparam [1:0] RATE_12 = 2'b00;
    localparam [1:0] RATE_23 = 2'b01;
    localparam [1:0] RATE_34 = 2'b10;

    localparam [2:0] ST_IDLE = 3'd0;
    localparam [2:0] ST_LOAD = 3'd1;
    localparam [2:0] ST_TERM = 3'd2;
    localparam [2:0] ST_TB   = 3'd3;
    localparam [2:0] ST_OUT  = 3'd4;

    localparam integer CNT_W      = $clog2(MAX_BLOCK_LEN + 1);
    localparam integer BANK_DEPTH = (MAX_BLOCK_LEN + 3) / 4;
    localparam integer BANK_AW    = (BANK_DEPTH > 1) ? $clog2(BANK_DEPTH) : 1;
    localparam integer DEC_W      = BANK_DEPTH * 4;
    localparam integer MAX_LLR    = (1 << (LLR_W - 1)) - 1;
    localparam integer BM_W       = LLR_W + 2;
    localparam integer PM_W       = LLR_W + $clog2(MAX_BLOCK_LEN) + 3;

    localparam signed [LLR_W-1:0] LLR_NEG_MIN = -MAX_LLR;
    localparam signed [BM_W:0]    BM_MID      = 2 * MAX_LLR;
    localparam [PM_W-1:0]         PM_INF      = {1'b1, {(PM_W - 1){1'b0}}};
    localparam [PM_W-1:0]         PM_MAX      = {PM_W{1'b1}};
    localparam [CNT_W-1:0]        C_ZERO      = {CNT_W{1'b0}};
    localparam [CNT_W-1:0]        C_ONE       = {{(CNT_W - 1){1'b0}}, 1'b1};
    localparam [CNT_W-1:0]        C_TWO       = {{(CNT_W - 2){1'b0}}, 2'b10};
    localparam [CNT_W-1:0]        C_THREE     = {{(CNT_W - 2){1'b0}}, 2'b11};
    localparam [CNT_W-1:0]        MAX_BLK_C   = MAX_BLOCK_LEN;

    // Constant initial PM vector: state 0 = 0, states 1..63 = PM_INF.
    localparam [64*PM_W-1:0] INIT_PM_BUS = {{(63){PM_INF}}, {PM_W{1'b0}}};

    // Registers
    reg [2:0]              state;
    reg [1:0]              rate_r;
    reg                    term_zero_r;
    reg [1:0]              p_idx;
    reg                    pair_phase;
    reg signed [LLR_W-1:0] la_hold;
    reg [CNT_W-1:0]        step_cnt;
    reg                    trunc_r;

    reg [64*PM_W-1:0]      pm_bus;
    reg [BANK_AW-1:0]      tb_group;
    reg [5:0]              tb_state;
    reg [CNT_W-1:0]        out_idx;
    reg [DEC_W-1:0]        dec_buf;

    // 4-bank survivor memory (not reset for FPGA LUTRAM/BRAM cleanliness;
    // unread lanes are strictly masked by step_cnt during traceback).
    reg [63:0] surv0 [0:BANK_DEPTH-1];
    reg [63:0] surv1 [0:BANK_DEPTH-1];
    reg [63:0] surv2 [0:BANK_DEPTH-1];
    reg [63:0] surv3 [0:BANK_DEPTH-1];

    // ------------------------------------------------------------------
    // Depuncturer combinational logic
    // ------------------------------------------------------------------
    wire [1:0] rate_norm = (rate_sel == 2'b11) ? RATE_12 : rate_sel;
    wire       in_idle   = (state == ST_IDLE);
    wire       in_load   = (state == ST_LOAD);
    assign in_ready = in_idle || in_load;

    wire [1:0]       rate_eff  = in_idle ? rate_norm : rate_r;
    wire             tz_eff    = in_idle ? term_zero : term_zero_r;
    wire [1:0]       p_eff     = in_idle ? 2'd0      : p_idx;
    wire             ph_eff    = in_idle ? 1'b0      : pair_phase;
    wire [CNT_W-1:0] step_eff  = in_idle ? C_ZERO    : step_cnt;
    wire             in_accept = in_valid && in_ready;

    // Symmetric clamp: map -2^(LLR_W-1) to -(2^(LLR_W-1)-1).
    wire signed [LLR_W-1:0] llr_clamped =
        (in_llr < LLR_NEG_MIN) ? LLR_NEG_MIN : in_llr;

    wire need_two = (rate_eff == RATE_12) || (p_eff == 2'd0);
    wire drop_b   = ((rate_eff == RATE_23) && (p_eff == 2'd1)) ||
                    ((rate_eff == RATE_34) && (p_eff == 2'd1));
    wire drop_a   = (rate_eff == RATE_34) && (p_eff == 2'd2);

    reg                    acs_fire;
    reg signed [LLR_W-1:0] acs_la;
    reg signed [LLR_W-1:0] acs_lb;
    reg [1:0]              p_next;
    reg                    ph_next;
    reg                    early_trunc;

    always @* begin
        acs_fire    = 1'b0;
        acs_la      = {LLR_W{1'b0}};
        acs_lb      = {LLR_W{1'b0}};
        p_next      = p_eff;
        ph_next     = ph_eff;
        early_trunc = 1'b0;

        if (in_accept) begin
            if (need_two) begin
                if (!ph_eff) begin
                    if (in_last) begin
                        // Unexpected truncation mid-pair: treat missing Y as erasure.
                        acs_fire    = 1'b1;
                        acs_la      = llr_clamped;
                        acs_lb      = {LLR_W{1'b0}};
                        ph_next     = 1'b0;
                        early_trunc = 1'b1;
                    end else begin
                        ph_next = 1'b1;
                    end
                end else begin
                    acs_fire = 1'b1;
                    acs_la   = la_hold;
                    acs_lb   = llr_clamped;
                    ph_next  = 1'b0;
                    p_next   = (rate_eff == RATE_12) ? 2'd0 : 2'd1;
                end
            end else if (drop_b) begin
                acs_fire = 1'b1;
                acs_la   = llr_clamped;
                acs_lb   = {LLR_W{1'b0}};
                ph_next  = 1'b0;
                p_next   = (rate_eff == RATE_23) ? 2'd0 : 2'd2;
            end else if (drop_a) begin
                acs_fire = 1'b1;
                acs_la   = {LLR_W{1'b0}};
                acs_lb   = llr_clamped;
                ph_next  = 1'b0;
                p_next   = 2'd0;
            end
        end
    end

    // ------------------------------------------------------------------
    // Unsigned branch metrics (0 = perfect match, 4*MAX_LLR = worst)
    // ------------------------------------------------------------------
    wire signed [BM_W:0] la_s = {{(BM_W + 1 - LLR_W){acs_la[LLR_W-1]}}, acs_la};
    wire signed [BM_W:0] lb_s = {{(BM_W + 1 - LLR_W){acs_lb[LLR_W-1]}}, acs_lb};

    wire signed [BM_W:0] bm00_s = BM_MID - la_s - lb_s;
    wire signed [BM_W:0] bm01_s = BM_MID - la_s + lb_s;
    wire signed [BM_W:0] bm10_s = BM_MID + la_s - lb_s;
    wire signed [BM_W:0] bm11_s = BM_MID + la_s + lb_s;

    wire [BM_W-1:0] bm00 = bm00_s[BM_W-1:0];
    wire [BM_W-1:0] bm01 = bm01_s[BM_W-1:0];
    wire [BM_W-1:0] bm10 = bm10_s[BM_W-1:0];
    wire [BM_W-1:0] bm11 = bm11_s[BM_W-1:0];

    // ------------------------------------------------------------------
    // 64-state parallel radix-2 ACS
    // State convention: s = {u_{t-1}, u_{t-2}, ..., u_{t-6}}.
    //   prev0 = {s[4:0], 1'b0}, win0 = {s[5:0], 1'b0}
    //   prev1 = {s[4:0], 1'b1}, win1 = {s[5:0], 1'b1}
    //   surv[s] = 1 iff cand1 < cand0
    // ------------------------------------------------------------------
    wire [64*PM_W-1:0] acs_pm_in = (step_eff == C_ZERO) ? INIT_PM_BUS : pm_bus;
    wire [64*PM_W-1:0] next_pm_bus;
    wire [63:0]        surv_word;

    genvar gs;
    generate
        for (gs = 0; gs < 64; gs = gs + 1) begin : g_acs
            localparam [5:0] ST_IDX = gs;
            localparam [5:0] P0_IDX = {ST_IDX[4:0], 1'b0};
            localparam [5:0] P1_IDX = {ST_IDX[4:0], 1'b1};
            localparam [6:0] WIN0   = {ST_IDX, 1'b0};
            localparam [6:0] WIN1   = {ST_IDX, 1'b1};
            localparam [1:0] EXP0   = {^(WIN0 & POLY_A), ^(WIN0 & POLY_B)};
            localparam [1:0] EXP1   = {^(WIN1 & POLY_A), ^(WIN1 & POLY_B)};

            wire [BM_W-1:0] b0 = (EXP0 == 2'b00) ? bm00 :
                                 (EXP0 == 2'b01) ? bm01 :
                                 (EXP0 == 2'b10) ? bm10 : bm11;
            wire [BM_W-1:0] b1 = (EXP1 == 2'b00) ? bm00 :
                                 (EXP1 == 2'b01) ? bm01 :
                                 (EXP1 == 2'b10) ? bm10 : bm11;

            wire [PM_W-1:0] pm0 = acs_pm_in[P0_IDX * PM_W +: PM_W];
            wire [PM_W-1:0] pm1 = acs_pm_in[P1_IDX * PM_W +: PM_W];

            wire [PM_W:0] sum0 = {1'b0, pm0} + {{(PM_W + 1 - BM_W){1'b0}}, b0};
            wire [PM_W:0] sum1 = {1'b0, pm1} + {{(PM_W + 1 - BM_W){1'b0}}, b1};

            wire [PM_W-1:0] c0 = sum0[PM_W] ? PM_MAX : sum0[PM_W-1:0];
            wire [PM_W-1:0] c1 = sum1[PM_W] ? PM_MAX : sum1[PM_W-1:0];

            wire sel = (c1 < c0);
            assign surv_word[gs] = sel;
            assign next_pm_bus[gs * PM_W +: PM_W] = sel ? c1 : c0;
        end
    endgenerate

    // ------------------------------------------------------------------
    // Min-PM state finder (used when term_zero == 0)
    // ------------------------------------------------------------------
    reg [5:0]      min_pm_state;
    reg [PM_W-1:0] min_pm_val;
    integer        ms;

    always @* begin
        min_pm_val   = pm_bus[0 +: PM_W];
        min_pm_state = 6'd0;
        for (ms = 1; ms < 64; ms = ms + 1) begin
            if (pm_bus[ms * PM_W +: PM_W] < min_pm_val) begin
                min_pm_val   = pm_bus[ms * PM_W +: PM_W];
                min_pm_state = ms[5:0];
            end
        end
    end

    // ------------------------------------------------------------------
    // 4-step-per-cycle traceback combinational logic
    // ------------------------------------------------------------------
    wire [63:0] tb_s0 = surv0[tb_group];
    wire [63:0] tb_s1 = surv1[tb_group];
    wire [63:0] tb_s2 = surv2[tb_group];
    wire [63:0] tb_s3 = surv3[tb_group];

    wire [CNT_W-1:0] tb_base;
    generate
        if (CNT_W > BANK_AW + 2) begin : g_tb_pad
            assign tb_base = {{(CNT_W - BANK_AW - 2){1'b0}}, tb_group, 2'b00};
        end else begin : g_tb_nopad
            assign tb_base = {tb_group, 2'b00};
        end
    endgenerate

    wire [CNT_W-1:0] last_step_idx = step_cnt - C_ONE;
    wire [BANK_AW-1:0] init_tb_group = last_step_idx[BANK_AW+1:2];

    reg [5:0] tb_st_tmp;
    reg [5:0] tb_next_state;
    reg [3:0] tb_u_vec;
    reg [3:0] tb_en_vec;

    always @* begin
        tb_st_tmp = tb_state;
        tb_u_vec  = 4'b0000;
        tb_en_vec = 4'b0000;

        if ((tb_base + C_THREE) < step_cnt) begin
            tb_en_vec[3] = 1'b1;
            tb_u_vec[3]  = tb_st_tmp[5];
            tb_st_tmp    = {tb_st_tmp[4:0], tb_s3[tb_st_tmp]};
        end
        if ((tb_base + C_TWO) < step_cnt) begin
            tb_en_vec[2] = 1'b1;
            tb_u_vec[2]  = tb_st_tmp[5];
            tb_st_tmp    = {tb_st_tmp[4:0], tb_s2[tb_st_tmp]};
        end
        if ((tb_base + C_ONE) < step_cnt) begin
            tb_en_vec[1] = 1'b1;
            tb_u_vec[1]  = tb_st_tmp[5];
            tb_st_tmp    = {tb_st_tmp[4:0], tb_s1[tb_st_tmp]};
        end
        tb_en_vec[0]  = 1'b1;
        tb_u_vec[0]   = tb_st_tmp[5];
        tb_next_state = {tb_st_tmp[4:0], tb_s0[tb_st_tmp]};
    end

    // Write-bank address computed safely for any MAX_BLOCK_LEN >= 4.
    wire [BANK_AW-1:0] wr_addr = step_eff[BANK_AW+1:2];
    wire               can_write_step = (step_eff < MAX_BLK_C);

    // ------------------------------------------------------------------
    // Main FSM
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= ST_IDLE;
            rate_r      <= RATE_12;
            term_zero_r <= 1'b1;
            p_idx       <= 2'd0;
            pair_phase  <= 1'b0;
            la_hold     <= {LLR_W{1'b0}};
            step_cnt    <= C_ZERO;
            trunc_r     <= 1'b0;
            pm_bus      <= INIT_PM_BUS;
            tb_group    <= {BANK_AW{1'b0}};
            tb_state    <= 6'd0;
            out_idx     <= C_ZERO;
            dec_buf     <= {DEC_W{1'b0}};
            out_valid   <= 1'b0;
            out_bit     <= 1'b0;
            out_last    <= 1'b0;
            out_trunc   <= 1'b0;
            busy        <= 1'b0;
        end else begin
            case (state)
                ST_IDLE, ST_LOAD: begin
                    if (in_accept) begin
                        rate_r      <= rate_eff;
                        term_zero_r <= tz_eff;
                        p_idx       <= p_next;
                        pair_phase  <= ph_next;
                        if (in_idle)
                            trunc_r <= early_trunc;
                        else if (early_trunc)
                            trunc_r <= 1'b1;

                        if (need_two && !ph_eff && !in_last)
                            la_hold <= llr_clamped;

                        if (acs_fire) begin
                            if (can_write_step) begin
                                case (step_eff[1:0])
                                    2'd0: surv0[wr_addr] <= surv_word;
                                    2'd1: surv1[wr_addr] <= surv_word;
                                    2'd2: surv2[wr_addr] <= surv_word;
                                    default: surv3[wr_addr] <= surv_word;
                                endcase
                                pm_bus   <= next_pm_bus;
                                step_cnt <= step_eff + C_ONE;
                            end else begin
                                trunc_r <= 1'b1;
                            end
                        end

                        if (in_last) begin
                            state <= ST_TERM;
                            busy  <= 1'b1;
                        end else begin
                            state <= ST_LOAD;
                            busy  <= 1'b1;
                        end
                    end
                end

                ST_TERM: begin
                    tb_state <= term_zero_r ? 6'd0 : min_pm_state;
                    tb_group <= init_tb_group;
                    state    <= ST_TB;
                end

                ST_TB: begin
                    if (tb_en_vec[3]) dec_buf[tb_base + C_THREE] <= tb_u_vec[3];
                    if (tb_en_vec[2]) dec_buf[tb_base + C_TWO]   <= tb_u_vec[2];
                    if (tb_en_vec[1]) dec_buf[tb_base + C_ONE]   <= tb_u_vec[1];
                    dec_buf[tb_base] <= tb_u_vec[0];
                    tb_state         <= tb_next_state;

                    if (tb_group == {BANK_AW{1'b0}}) begin
                        // Present bit 0 immediately on exit from traceback.
                        out_valid <= 1'b1;
                        out_bit   <= tb_u_vec[0];
                        out_last  <= (step_cnt == C_ONE);
                        out_trunc <= trunc_r;
                        out_idx   <= C_ONE;
                        state     <= ST_OUT;
                    end else begin
                        tb_group <= tb_group - {{(BANK_AW - 1){1'b0}}, 1'b1};
                    end
                end

                ST_OUT: begin
                    if (out_ready) begin
                        if (out_last) begin
                            state       <= ST_IDLE;
                            rate_r      <= RATE_12;
                            term_zero_r <= 1'b1;
                            p_idx       <= 2'd0;
                            pair_phase  <= 1'b0;
                            la_hold     <= {LLR_W{1'b0}};
                            step_cnt    <= C_ZERO;
                            trunc_r     <= 1'b0;
                            pm_bus      <= INIT_PM_BUS;
                            tb_group    <= {BANK_AW{1'b0}};
                            tb_state    <= 6'd0;
                            out_idx     <= C_ZERO;
                            out_valid   <= 1'b0;
                            out_bit     <= 1'b0;
                            out_last    <= 1'b0;
                            out_trunc   <= 1'b0;
                            busy        <= 1'b0;
                        end else begin
                            out_valid <= 1'b1;
                            out_bit   <= dec_buf[out_idx];
                            out_last  <= ((out_idx + C_ONE) == step_cnt);
                            out_idx   <= out_idx + C_ONE;
                        end
                    end
                end

                default: begin
                    state     <= ST_IDLE;
                    out_valid <= 1'b0;
                    out_bit   <= 1'b0;
                    out_last  <= 1'b0;
                    out_trunc <= 1'b0;
                    busy      <= 1'b0;
                end
            endcase
        end
    end
endmodule
`default_nettype wire
