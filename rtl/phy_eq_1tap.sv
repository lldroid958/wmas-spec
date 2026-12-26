// =============================================================================
// phy_eq_1tap.sv -- WMAS M2 1-tap ZF/MMSE frequency-domain equalizer
// Spec: spec/sections/b-phy.adoc Sec 8, 10.
//
// Operation:
//   mode_mmse=1 (MMSE): X_hat = (H* * Y) / (|H|^2 + sigma2)
//   mode_mmse=0 (ZF)  : X_hat = (H* * Y) / |H|^2
//   Soft reliability  : h_pow2 = |H|^2 = H_r^2 + H_i^2 (UQ8.24 exact) for LLR
//                       weighting (spec B Sec 8).
//
// Fixed-point formats (aligned with phy_dl_ch_est_smoother / phy_ul_mrc_2x2):
//   y_i/q, h_i/q, x_hat_i/q : signed 16-bit Q3.12 (1.0 = 4096, range [-8, +8))
//   sigma2, h_pow2          : unsigned 32-bit UQ8.24 (1.0 = 2^24 = 16777216)
//
// Arithmetic:
//   Exact 33-bit signed numerator N = H* * Y (overflow-free for all 16-bit I/Q).
//   Exact 33-bit unsigned denominator D = |H|^2 + (mode_mmse ? sigma2 : 0).
//   15-iteration radix-2 restoring divider + round-half-away-from-zero bit;
//   zero LUT approximation error and zero DSP usage for division.
//   When D == 0: emits x_hat = 0, div_zero_flag = 1, sat_flag = 0 (safe erasure).
//
// Handshake:
//   in_ready asserted in S_IDLE. Accepted sample produces out_valid 1-cycle
//   pulse after 18 cycles (normal) or 2 cycles (div_zero).
// Synchronous active-low rst_n. Icarus 12.0 & 14.0 (-g2012 -Wall) clean.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module phy_eq_1tap #(
    parameter integer DATA_W  = 16,
    parameter integer SIGMA_W = 32,
    parameter integer SAT_SYM = 0
)(
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire                     in_valid,
    output wire                     in_ready,
    input  wire                     mode_mmse,
    input  wire signed [DATA_W-1:0] y_i,
    input  wire signed [DATA_W-1:0] y_q,
    input  wire signed [DATA_W-1:0] h_i,
    input  wire signed [DATA_W-1:0] h_q,
    input  wire [SIGMA_W-1:0]       sigma2,
    output reg                      out_valid,
    output reg  signed [DATA_W-1:0] x_hat_i,
    output reg  signed [DATA_W-1:0] x_hat_q,
    output reg  [SIGMA_W-1:0]       h_pow2,
    output reg                      sat_flag,
    output reg                      div_zero_flag
);
    localparam [1:0] S_IDLE = 2'd0;
    localparam [1:0] S_PREP = 2'd1;
    localparam [1:0] S_DIV  = 2'd2;
    localparam [1:0] S_OUT  = 2'd3;

    localparam signed [DATA_W-1:0] Q_MAX = 16'sh7FFF;
    localparam signed [DATA_W-1:0] Q_MIN = (SAT_SYM != 0) ? -16'sd32767 : -16'sd32768;

    reg [1:0]         st;
    reg [3:0]         iter;
    reg signed [32:0] num_i_r, num_q_r;
    reg [31:0]        hp2_r;
    reg [32:0]        den_r;
    reg [35:0]        den_sh_r;
    reg [36:0]        acc_i, acc_q;
    reg [14:0]        q_i, q_q;
    reg               neg_i, neg_q;
    reg               pre_sat_i, pre_sat_q;
    reg               pre_min_i, pre_min_q;

    assign in_ready = (st == S_IDLE);

    // Temps for S_IDLE and S_PREP / S_OUT
    reg signed [32:0] hr33, hi33, yr33, yi33;
    reg signed [32:0] p_hr2, p_hi2;
    reg [31:0]        hp2_c;
    reg [32:0]        abs_i, abs_q;
    reg [35:0]        mag_ext_i, mag_ext_q, den_8;
    reg [15:0]        qr_i, qr_q;
    reg signed [15:0] res_i, res_q;
    reg               sat_i, sat_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            st            <= S_IDLE;
            iter          <= 4'd0;
            num_i_r       <= 33'sd0;
            num_q_r       <= 33'sd0;
            hp2_r         <= 32'd0;
            den_r         <= 33'd0;
            den_sh_r      <= 36'd0;
            acc_i         <= 37'd0;
            acc_q         <= 37'd0;
            q_i           <= 15'd0;
            q_q           <= 15'd0;
            neg_i         <= 1'b0;
            neg_q         <= 1'b0;
            pre_sat_i     <= 1'b0;
            pre_sat_q     <= 1'b0;
            pre_min_i     <= 1'b0;
            pre_min_q     <= 1'b0;
            out_valid     <= 1'b0;
            x_hat_i       <= {DATA_W{1'b0}};
            x_hat_q       <= {DATA_W{1'b0}};
            h_pow2        <= {SIGMA_W{1'b0}};
            sat_flag      <= 1'b0;
            div_zero_flag <= 1'b0;
        end else begin
            out_valid <= 1'b0;

            case (st)
                S_IDLE: begin
                    if (in_valid) begin
                        hr33    = {{17{h_i[15]}}, h_i};
                        hi33    = {{17{h_q[15]}}, h_q};
                        yr33    = {{17{y_i[15]}}, y_i};
                        yi33    = {{17{y_q[15]}}, y_q};
                        num_i_r <= (hr33 * yr33) + (hi33 * yi33);
                        num_q_r <= (hr33 * yi33) - (hi33 * yr33);
                        p_hr2   = hr33 * hr33;
                        p_hi2   = hi33 * hi33;
                        hp2_c   = p_hr2[31:0] + p_hi2[31:0];
                        hp2_r   <= hp2_c;
                        den_r   <= {1'b0, hp2_c} + (mode_mmse ? {1'b0, sigma2} : 33'd0);
                        st      <= S_PREP;
                    end
                end

                S_PREP: begin
                    if (den_r == 33'd0) begin
                        x_hat_i       <= {DATA_W{1'b0}};
                        x_hat_q       <= {DATA_W{1'b0}};
                        h_pow2        <= hp2_r;
                        sat_flag      <= 1'b0;
                        div_zero_flag <= 1'b1;
                        out_valid     <= 1'b1;
                        st            <= S_IDLE;
                    end else begin
                        neg_i     <= num_i_r[32];
                        neg_q     <= num_q_r[32];
                        abs_i     = num_i_r[32] ? (-num_i_r) : num_i_r;
                        abs_q     = num_q_r[32] ? (-num_q_r) : num_q_r;
                        mag_ext_i = {4'd0, abs_i[31:0]};
                        mag_ext_q = {4'd0, abs_q[31:0]};
                        den_8     = {den_r, 3'b000};
                        den_sh_r  <= {1'b0, den_r, 2'b00};

                        if (SAT_SYM != 0) begin
                            pre_sat_i <= (mag_ext_i >= den_8);
                            pre_sat_q <= (mag_ext_q >= den_8);
                            pre_min_i <= 1'b0;
                            pre_min_q <= 1'b0;
                        end else begin
                            pre_sat_i <= num_i_r[32] ? (mag_ext_i > den_8) : (mag_ext_i >= den_8);
                            pre_sat_q <= num_q_r[32] ? (mag_ext_q > den_8) : (mag_ext_q >= den_8);
                            pre_min_i <= num_i_r[32] && (mag_ext_i == den_8);
                            pre_min_q <= num_q_r[32] && (mag_ext_q == den_8);
                        end

                        acc_i <= {1'b0, mag_ext_i};
                        acc_q <= {1'b0, mag_ext_q};
                        q_i   <= 15'd0;
                        q_q   <= 15'd0;
                        iter  <= 4'd0;
                        st    <= S_DIV;
                    end
                end

                S_DIV: begin
                    if (acc_i >= {1'b0, den_sh_r}) begin
                        q_i   <= {q_i[13:0], 1'b1};
                        acc_i <= (acc_i - {1'b0, den_sh_r}) << 1;
                    end else begin
                        q_i   <= {q_i[13:0], 1'b0};
                        acc_i <= acc_i << 1;
                    end

                    if (acc_q >= {1'b0, den_sh_r}) begin
                        q_q   <= {q_q[13:0], 1'b1};
                        acc_q <= (acc_q - {1'b0, den_sh_r}) << 1;
                    end else begin
                        q_q   <= {q_q[13:0], 1'b0};
                        acc_q <= acc_q << 1;
                    end

                    if (iter == 4'd14)
                        st <= S_OUT;
                    else
                        iter <= iter + 4'd1;
                end

                S_OUT: begin
                    qr_i = {1'b0, q_i} + ((acc_i >= {1'b0, den_sh_r}) ? 16'd1 : 16'd0);
                    qr_q = {1'b0, q_q} + ((acc_q >= {1'b0, den_sh_r}) ? 16'd1 : 16'd0);

                    // I channel sign + saturation
                    if (pre_sat_i) begin
                        res_i = neg_i ? Q_MIN : Q_MAX;
                        sat_i = 1'b1;
                    end else if (pre_min_i) begin
                        res_i = -16'sd32768;
                        sat_i = 1'b0;
                    end else if (neg_i) begin
                        if ((SAT_SYM != 0) && (qr_i >= 16'd32768)) begin
                            res_i = -16'sd32767;
                            sat_i = 1'b1;
                        end else begin
                            res_i = -$signed(qr_i);
                            sat_i = 1'b0;
                        end
                    end else begin
                        if (qr_i >= 16'd32768) begin
                            res_i = Q_MAX;
                            sat_i = 1'b1;
                        end else begin
                            res_i = $signed(qr_i);
                            sat_i = 1'b0;
                        end
                    end

                    // Q channel sign + saturation
                    if (pre_sat_q) begin
                        res_q = neg_q ? Q_MIN : Q_MAX;
                        sat_q = 1'b1;
                    end else if (pre_min_q) begin
                        res_q = -16'sd32768;
                        sat_q = 1'b0;
                    end else if (neg_q) begin
                        if ((SAT_SYM != 0) && (qr_q >= 16'd32768)) begin
                            res_q = -16'sd32767;
                            sat_q = 1'b1;
                        end else begin
                            res_q = -$signed(qr_q);
                            sat_q = 1'b0;
                        end
                    end else begin
                        if (qr_q >= 16'd32768) begin
                            res_q = Q_MAX;
                            sat_q = 1'b1;
                        end else begin
                            res_q = $signed(qr_q);
                            sat_q = 1'b0;
                        end
                    end

                    x_hat_i       <= res_i;
                    x_hat_q       <= res_q;
                    h_pow2        <= hp2_r;
                    sat_flag      <= sat_i || sat_q;
                    div_zero_flag <= 1'b0;
                    out_valid     <= 1'b1;
                    st            <= S_IDLE;
                end

                default: begin
                    st <= S_IDLE;
                end
            endcase
        end
    end
endmodule
`default_nettype wire
