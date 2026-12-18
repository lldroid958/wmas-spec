// =============================================================================
// remap_fsm.sv — WMAS M2 RemapStateMachine (D §3.2-3.3, ECO v6.3-rev1.14).
// Bit-exact target: reference/wmas_ref/ctrl_plane.py::RemapFixed:
//   * init_start seeds ema_q816 = primary_snr_q88 <<< 8,
//     t_swap = seed - 3.0 dB (-196608), t_ret = seed + 1.0 dB (+65536)
//   * E' = RH_A((49 * E + X) / 50),  X = snr_q88 <<< 8 (Q8.8 -> Q8.16)
//   * mode=0 (primary): if cooldown>0: cooldown--; elif E' < t_swap: mode<=1, standby<=0
//   * mode=1 (standby): standby++; if standby>=100 && E' >= t_ret: mode<=0, cooldown<=100
// Latency: 1 clk accept -> out_valid. Throughput: 1 frame/clk. Sync active-low rst_n.
// =============================================================================
`default_nettype none
module remap_fsm (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               init_start,       // seed from primary_snr_q88
    input  wire signed [15:0] primary_snr_q88,  // Q8.8 dB
    input  wire               in_valid,
    input  wire signed [15:0] snr_q88,          // Q8.8 dB
    output reg                out_valid,        // 1-cycle pulse: state updated
    output wire signed [23:0] ema_q816,         // Q8.16 EMA state E
    output wire               mode,             // 0 = primary, 1 = standby
    output wire [15:0]        standby_cnt,
    output wire [7:0]         cooldown_cnt
);

    localparam signed [23:0] T_SWAP_OFF   = -24'sd196608; // -3.0 dB in Q8.16
    localparam signed [23:0] T_RETURN_OFF =  24'sd65536;  // +1.0 dB in Q8.16
    localparam [7:0]         DWELL_MAX    = 8'd100;
    localparam [7:0]         COOLDOWN_MAX = 8'd100;

    reg signed [23:0] ema_r, t_swap_r, t_ret_r;
    reg               mode_r;
    reg [15:0]        standby_r;
    reg [7:0]         cool_r;

    // RH_A(num / 50): sign(num) * floor((|num| + 25) / 50)
    function automatic signed [23:0] rh_a_div50(input signed [31:0] num);
        reg [31:0] mag;
        reg [31:0] quo;
        reg signed [24:0] res;
        begin
            mag = (num < 32'sd0) ? (-num) : num;
            quo = (mag + 32'd25) / 32'd50;
            res = $signed({1'b0, quo[23:0]});
            if (num < 32'sd0) res = -res;
            rh_a_div50 = res[23:0];
        end
    endfunction

    wire signed [23:0] x_q816   = {snr_q88, 8'h00};
    wire signed [31:0] ema_ext  = {{8{ema_r[23]}}, ema_r};
    wire signed [31:0] x_ext    = {{8{x_q816[23]}}, x_q816};
    wire signed [31:0] num_w    = 32'sd49 * ema_ext + x_ext;
    wire signed [23:0] ema_next = rh_a_div50(num_w);
    wire signed [23:0] seed_w   = {primary_snr_q88, 8'h00};

    reg        mode_next;
    reg [15:0] standby_next;
    reg [7:0]  cool_next;
    wire [15:0] standby_inc = (standby_r == 16'hFFFF) ? 16'hFFFF : (standby_r + 16'd1);

    always @* begin
        mode_next    = mode_r;
        standby_next = standby_r;
        cool_next    = cool_r;
        if (mode_r == 1'b0) begin
            if (cool_r != 8'd0) begin
                cool_next = cool_r - 8'd1;
            end else if (ema_next < t_swap_r) begin
                mode_next    = 1'b1;
                standby_next = 16'd0;
            end
        end else begin
            standby_next = standby_inc;
            if ((standby_inc >= {8'd0, DWELL_MAX}) && (ema_next >= t_ret_r)) begin
                mode_next = 1'b0;
                cool_next = COOLDOWN_MAX;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            ema_r     <= 24'sd0;
            t_swap_r  <= T_SWAP_OFF;
            t_ret_r   <= T_RETURN_OFF;
            mode_r    <= 1'b0;
            standby_r <= 16'd0;
            cool_r    <= 8'd0;
            out_valid <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            if (init_start) begin
                ema_r     <= seed_w;
                t_swap_r  <= seed_w + T_SWAP_OFF;
                t_ret_r   <= seed_w + T_RETURN_OFF;
                mode_r    <= 1'b0;
                standby_r <= 16'd0;
                cool_r    <= 8'd0;
            end else if (in_valid) begin
                ema_r     <= ema_next;
                mode_r    <= mode_next;
                standby_r <= standby_next;
                cool_r    <= cool_next;
                out_valid <= 1'b1;
            end
        end
    end

    assign ema_q816     = ema_r;
    assign mode         = mode_r;
    assign standby_cnt  = standby_r;
    assign cooldown_cnt = cool_r;
endmodule
`default_nettype wire
