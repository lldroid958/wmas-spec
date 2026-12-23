// =============================================================================
// ul_pc_fsm.sv — WMAS M2/M4 UL closed-loop power control (D4, B §12).
// Bit-exact target: reference/wmas_ref/phy_ctrl_ta.py::ul_power_control_step:
//   * error = target - measured_rx, target = -55.0 dBm (ul_pc_target_dbm)
//   * error > +1.0 dB -> +1 step; error < -1.0 dB -> -1 step; else hold.
//     Deadband boundaries +-1.0 dB are INCLUSIVE hold (strict > / < in model).
//   * ERP' = clamp(ERP + steps * 1.0 dB, -19.0, +11.0 dBm); 1 step/cmd max.
// Interface: signed Q8 dBm (value = dBm * 256). All thresholds/steps are exact
// multiples of 1/256 dB, so integer Q8 arithmetic is bit-exact vs the float
// model for any Q8-quantized input (TB feeds the model rx_q8 / 256.0).
// Latency: 1 clk valid -> out_valid. Throughput: 1 update/clk, so the 500 us
// superframe rate (2000 frames/s) gives 1 dB/frame = 2000 dB/s >= 20 dB/s (D4).
// Sync active-low rst_n; ERP resets to nominal +11.0 dBm (ul_erp_dbm).
// ASSUMPTION P1: tpc_cmd[1:0] is the 2-bit two's-complement step decision:
//   2'b01 = +1 (step up), 2'b00 = hold, 2'b11 = -1 (step down); 2'b10 reserved,
//   never emitted. phy_ctrl_ta.py fixes the width (ul_pc_cmd_bits = 2) but not
//   the encoding; this mirrors the sign of `steps` in ul_power_control_step.
// ASSUMPTION P2: tpc_cmd is the PRE-clamp deadband decision (the model computes
//   `steps` before clamping ERP): at ERP saturation the command still requests
//   the step while tx_erp_dbm_q8 stays pinned at the rail.
// ASSUMPTION P3: reset_erp is sampled only on valid; it forces ERP to +11.0 dBm
//   and emits tpc_cmd = hold. tpc_cmd / tx_erp_dbm_q8 hold between updates.
// ASSUMPTION P4: rx_power_dbm_q8 is signed 16-bit Q8 (-128.0 .. +127.996 dBm),
//   covering the D4 measurement range with margin below a -100 dBm floor.
// =============================================================================
`default_nettype none
module ul_pc_fsm (
    input  wire               clk,
    input  wire               rst_n,           // synchronous, active-low
    input  wire               valid,           // 1 update strobe per superframe
    input  wire               reset_erp,       // P3: reseed ERP to +11.0 dBm
    input  wire signed [15:0] rx_power_dbm_q8, // measured UL RX power, Q8 dBm (P4)
    output reg  [1:0]         tpc_cmd,         // P1 encoding, P2 pre-clamp
    output wire signed [15:0] tx_erp_dbm_q8,   // mic TX ERP, Q8 dBm
    output reg                out_valid        // 1-cycle pulse: state updated
);

    // params/phy_ctrl_ta.yaml, exact Q8 (x256) images; 17-bit signed headroom
    localparam signed [16:0] TARGET_Q8  = -17'sd14080; // -55.0 dBm target
    localparam signed [16:0] DB_Q8      =  17'sd256;   // +-1.0 dB deadband
    localparam signed [16:0] STEP_Q8    =  17'sd256;   // 1.0 dB step, 1/cmd
    localparam signed [16:0] MIN_ERP_Q8 = -17'sd4864;  // -19.0 dBm clamp
    localparam signed [16:0] MAX_ERP_Q8 =  17'sd2816;  // +11.0 dBm clamp
    localparam signed [15:0] ERP_RST_Q8 =  16'sd2816;  // nominal reset ERP

    reg signed [15:0] erp_r;

    // |target - rx| <= 46847 < 2^16 for any 16-bit rx: 17-bit signed is safe
    wire signed [16:0] rx_ext  = {rx_power_dbm_q8[15], rx_power_dbm_q8};
    wire signed [16:0] err_w   = TARGET_Q8 - rx_ext;
    wire               cmd_up  = (err_w >  DB_Q8);    // strict > (boundary hold)
    wire               cmd_dn  = (err_w < -DB_Q8);    // strict < (boundary hold)
    wire [1:0]         cmd_w   = cmd_up ? 2'b01 : (cmd_dn ? 2'b11 : 2'b00);

    wire signed [16:0] erp_ext = {erp_r[15], erp_r};
    wire signed [16:0] delta_w = cmd_up ? STEP_Q8 : (cmd_dn ? -STEP_Q8 : 17'sd0);
    wire signed [16:0] sum_w   = erp_ext + delta_w;
    wire signed [16:0] clamp_w = (sum_w > MAX_ERP_Q8) ? MAX_ERP_Q8 :
                                 (sum_w < MIN_ERP_Q8) ? MIN_ERP_Q8 : sum_w;

    always @(posedge clk) begin
        if (!rst_n) begin
            erp_r     <= ERP_RST_Q8;
            tpc_cmd   <= 2'b00;
            out_valid <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            if (valid) begin
                out_valid <= 1'b1;
                if (reset_erp) begin
                    erp_r   <= ERP_RST_Q8;
                    tpc_cmd <= 2'b00;
                end else begin
                    erp_r   <= clamp_w[15:0]; // post-clamp value fits 16 bits
                    tpc_cmd <= cmd_w;
                end
            end
        end
    end

    assign tx_erp_dbm_q8 = erp_r;
endmodule
`default_nettype wire
