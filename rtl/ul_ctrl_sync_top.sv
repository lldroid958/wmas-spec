// =============================================================================
// ul_ctrl_sync_top.sv — WMAS M2-PHY-UL unified UL control/sync subsystem.
// Integrates by direct instantiation (no logic duplication):
//   * ul_sync_est : Symbol-9 comb-6 estimator (B §4.2, §13)
//   * ul_ta_ctrl  : B §13 timing-advance tracking (done -> valid strobe)
//   * ul_pc_fsm   : D4 closed-loop UL power control (B §12)
// Bit-exact target: reference/wmas_ref/phy_ctrl_ta.py (D4 TPC + TA constants).
// The wrapper itself is stateless glue; all state resets synchronously via
// active-low rst_n inside the three children. Latency: done -> ta_out_valid
// = 1 clk; pc_valid -> pc_out_valid = 1 clk. Throughput: 1 TA update per
// estimated Symbol-9, 1 PC update/clk (>= 20 dB/s D4 slew at 2000 frames/s).
//
// ASSUMPTION W1 (tau -> timing_err_samples): tau_q106 (signed Q10.6 samples)
//   is rounded to whole samples, half away from zero, identical to
//   ul_sync_est's internal rha_sh(tau,6) and phy_ctrl_ta._round_half_away:
//     err = (tau >= 0) ? ((tau + 32) >>> 6) : -(((-tau + 32) >>> 6)
//   then saturated to signed 8-bit [-128, +127] (Q10.6 spans +-512 samples,
//   wider than the ul_ta_ctrl port). Positive err = burst arrives LATE ->
//   increase TA (ul_ta_ctrl ASSUMPTION T1). The rounded, saturated value is
//   exposed on timing_err_samples for observability (pre-override-mux).
// ASSUMPTION W2 (TA strobe): ul_ta_ctrl.valid is driven directly by
//   ul_sync_est.done (1-cycle pulse; tau_q106 has been stable since S_CVP,
//   many cycles before done), giving exactly 1 TA update per Symbol-9.
//   ta_out_valid therefore pulses 1 clk after done.
// ASSUMPTION W3 (test mux): ta_err_ovr_en = 1 bypasses W1/W2 for directed TA
//   tests: valid = ta_ovr_valid, err = ta_err_ovr. Default 0 = normal done
//   path. The estimator keeps running; only the TA stimulus is overridden.
// ASSUMPTION W4 (PC strobe): pc_valid is driven externally once per superframe
//   (D4: ul_pc_update_interval_frames = 1) and is NOT coupled to done: done
//   fires ~2.9k clks after sym_start (estimator pipeline at CPS = 10), which
//   is not the frame boundary, and D4 must also update in frames without a
//   Symbol-9 estimate. reset_erp semantics follow ul_pc_fsm ASSUMPTION P3.
// =============================================================================
`default_nettype none
module ul_ctrl_sync_top #(
    parameter integer NLANE = 3,
    parameter integer NTONE = 30,
    parameter integer CPS   = 10,
    parameter         F_PH  = "ul_phasor.mem",
    parameter         F_PIL = "ul_pilot.mem"
)(
    input  wire               clk,
    input  wire               rst_n,              // synchronous, active-low
    // ---- ul_sync_est stimulus / readout ----
    input  wire               sample_en,
    input  wire               sym_start,          // pulse @ first CP sample
    input  wire signed [11:0] s_i,
    input  wire signed [11:0] s_q,
    input  wire [2:0]         mic_sel,            // static per symbol
    output wire               busy,
    output wire               done,               // 1-cycle pulse
    output wire               est_valid,          // level after done
    output wire signed [15:0] tau_q106,           // Q10.6 samples
    output wire [3:0]         est_ta_samples,     // estimator clamp 0..7
    output wire signed [15:0] cfo_df_q15,         // Q1.15 df
    output wire signed [15:0] snr_q88,            // Q8.8 dB
    input  wire [4:0]         tone_idx,           // H readout query 0..29
    output wire signed [23:0] h_i,                // Q2.22
    output wire signed [23:0] h_q,
    // ---- TA test override (W3) ----
    input  wire               ta_err_ovr_en,
    input  wire               ta_ovr_valid,
    input  wire signed [7:0]  ta_err_ovr,
    // ---- ul_ta_ctrl ----
    output wire signed [7:0]  timing_err_samples, // W1 observability
    output wire [2:0]         ta_samples,         // 0..7 samples
    output wire [1:0]         ta_adj_dir,         // 01=+1, 00=hold, 11=-1
    output wire               ta_out_valid,
    // ---- ul_pc_fsm (W4) ----
    input  wire               pc_valid,
    input  wire               reset_erp,
    input  wire signed [15:0] rx_power_dbm_q8,    // Q8 dBm
    output wire [1:0]         tpc_cmd,            // 01=+1, 00=hold, 11=-1
    output wire signed [15:0] tx_erp_dbm_q8,      // Q8 dBm
    output wire               pc_out_valid
);

    wire               est_done;
    wire signed [15:0] est_tau;

    ul_sync_est #(
        .NLANE (NLANE),
        .NTONE (NTONE),
        .CPS   (CPS),
        .F_PH  (F_PH),
        .F_PIL (F_PIL)
    ) u_sync (
        .clk        (clk),
        .rst_n      (rst_n),
        .sample_en  (sample_en),
        .sym_start  (sym_start),
        .s_i        (s_i),
        .s_q        (s_q),
        .mic_sel    (mic_sel),
        .busy       (busy),
        .done       (est_done),
        .est_valid  (est_valid),
        .tau_q106   (est_tau),
        .ta_samples (est_ta_samples),
        .cfo_df_q15 (cfo_df_q15),
        .snr_q88    (snr_q88),
        .tone_idx   (tone_idx),
        .h_i        (h_i),
        .h_q        (h_q)
    );

    assign done     = est_done;
    assign tau_q106 = est_tau;

    // ---- W1: Q10.6 -> whole samples, round half away from zero, sat8 ----
    wire signed [16:0] tau_ext = {est_tau[15], est_tau};     // 17-bit headroom
    wire signed [16:0] tau_abs = (tau_ext < 17'sd0) ? -tau_ext : tau_ext;
    wire signed [16:0] rnd_abs = (tau_abs + 17'sd32) >>> 6;  // +0.5 sample
    wire signed [16:0] err_rnd = (tau_ext < 17'sd0) ? -rnd_abs : rnd_abs;
    wire signed [16:0] err_sat = (err_rnd >  17'sd127) ?  17'sd127  :
                                 (err_rnd < -17'sd128) ? -17'sd128 : err_rnd;

    assign timing_err_samples = err_sat[7:0];

    // ---- W2/W3: TA strobe + error mux ----
    wire              ta_valid_w = ta_err_ovr_en ? ta_ovr_valid : est_done;
    wire signed [7:0] ta_err_w   = ta_err_ovr_en ? ta_err_ovr
                                                 : timing_err_samples;

    ul_ta_ctrl u_ta (
        .clk                (clk),
        .rst_n              (rst_n),
        .valid              (ta_valid_w),
        .timing_err_samples (ta_err_w),
        .ta_samples         (ta_samples),
        .ta_adj_dir         (ta_adj_dir),
        .out_valid          (ta_out_valid)
    );

    // ---- W4: externally strobed D4 closed-loop power control ----
    ul_pc_fsm u_pc (
        .clk             (clk),
        .rst_n           (rst_n),
        .valid           (pc_valid),
        .reset_erp       (reset_erp),
        .rx_power_dbm_q8 (rx_power_dbm_q8),
        .tpc_cmd         (tpc_cmd),
        .tx_erp_dbm_q8   (tx_erp_dbm_q8),
        .out_valid       (pc_out_valid)
    );

endmodule
`default_nettype wire
