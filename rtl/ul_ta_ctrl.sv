// =============================================================================
// ul_ta_ctrl.sv — WMAS M2/M4 UL timing-advance tracking (B §13).
// Bit-exact target: reference/wmas_ref/phy_ctrl_ta.py (TA constants + clamp):
//   * ta_samples in [0, ta_max_samples = 7]; 1-sample resolution (104.167 ns,
//     109.3 m max one-way range); +-1-sample tracking; 1 update/frame.
//   * clamp semantics match timing_advance_samples: max(0, min(7, x)).
// The reference model gives the absolute distance->TA map but no per-frame
// tracking update; the policy below mirrors the D4 deadband structure using
// ta_tracking_error_samples (= 1) and is documented as ASSUMPTION.
// Latency: 1 clk valid -> out_valid. Throughput: 1 update/clk.
// Sync active-low rst_n; ta_samples resets to 0.
// ASSUMPTION T1: timing_err_samples is signed 8-bit, in whole samples (Symbol-9
//   comb-6 residual). Positive error = UL burst arrives LATE at the base ->
//   increase TA (mic transmits earlier).
// ASSUMPTION T2: deadband |err| <= ta_tracking_error_samples (= 1) -> hold
//   (inclusive boundary, mirroring D4); |err| > 1 -> one +-1-sample step
//   (ta_resolution_samples = 1, max 1 step/update).
// ASSUMPTION T3: ta_adj_dir[1:0] uses the same 2-bit two's-complement encoding
//   as tpc_cmd (2'b01 = +1, 2'b00 = hold, 2'b11 = -1; 2'b10 reserved, never
//   emitted) and is the PRE-clamp decision: at ta = 7 / 0 the direction still
//   requests the step while ta_samples stays pinned. Outputs hold between
//   updates.
// =============================================================================
`default_nettype none
module ul_ta_ctrl (
    input  wire              clk,
    input  wire              rst_n,              // synchronous, active-low
    input  wire              valid,              // 1 update strobe per superframe
    input  wire signed [7:0] timing_err_samples, // comb-6 residual, samples (T1)
    output wire [2:0]        ta_samples,         // 0..7 samples (104.167 ns each)
    output reg  [1:0]        ta_adj_dir,         // T3 encoding
    output reg               out_valid           // 1-cycle pulse: state updated
);

    localparam [2:0]        TA_MAX = 3'd7;   // ta_max_samples
    localparam signed [8:0] TA_DB  = 9'sd1;  // ta_tracking_error_samples

    reg [2:0] ta_r;

    wire signed [8:0] err_ext = {timing_err_samples[7], timing_err_samples};
    wire              dir_up  = (err_ext >  TA_DB);  // strict > (boundary hold)
    wire              dir_dn  = (err_ext < -TA_DB);  // strict < (boundary hold)
    wire [1:0]        dir_w   = dir_up ? 2'b01 : (dir_dn ? 2'b11 : 2'b00);

    reg [2:0] ta_next;
    always @* begin
        ta_next = ta_r;
        if (dir_up && (ta_r < TA_MAX))    ta_next = ta_r + 3'd1;
        else if (dir_dn && (ta_r > 3'd0)) ta_next = ta_r - 3'd1;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            ta_r       <= 3'd0;
            ta_adj_dir <= 2'b00;
            out_valid  <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            if (valid) begin
                out_valid  <= 1'b1;
                ta_r       <= ta_next;
                ta_adj_dir <= dir_w;
            end
        end
    end

    assign ta_samples = ta_r;
endmodule
`default_nettype wire
