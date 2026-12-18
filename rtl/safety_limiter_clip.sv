// =============================================================================
// safety_limiter_clip.sv — WMAS M2 C4 feedback limiter (C §12.1, ECO v6.3-rev1.13).
// Bit-exact target: reference/wmas_ref/codec_decode.py::LimiterFixed.step(x2):
//   * x2 = 2 * L (25-bit signed)
//   * desired = UNITY (2^23) if |x2| <= 2^23 else min(UNITY, floor(2^46 / |x2|))
//   * coeff = ATK (2059843674) if desired < g else REL (2146589050)
//   * g' = RH_A((coeff * g + (2^31 - coeff) * desired) / 2^31)
//   * y2 = clip(RH_A(x2 * g' / 2^23), -8388608, +8388608)
//   * y_out = RH_A(y2 / 2)   (|y_out| <= 4194304 LSB structurally guaranteed)
// Latency: 27 clocks accept -> out_valid. Initiation interval: 28 clocks.
// =============================================================================
`default_nettype none
module safety_limiter_clip #(
    parameter integer W = 24
) (
    input  wire                clk,
    input  wire                rst_n,
    input  wire                in_valid,
    input  wire signed [W-1:0] l_in,       // L domain
    output wire                in_ready,
    output reg                 out_valid,
    output reg  signed [W-1:0] y_out,      // L domain, |y_out| <= 2^22
    output reg  [23:0]         gain_q123   // Q1.23 gain used for this output
);

    localparam [23:0] UNITY = 24'd8388608;     // 2^23
    localparam [24:0] CLIP  = 25'd8388608;     // 2^23
    localparam [30:0] ATK   = 31'd2059843674;  // Q0.31 attack
    localparam [30:0] REL   = 31'd2146589050;  // Q0.31 release

    localparam [2:0] S_IDLE = 3'd0, S_DIV = 3'd1, S_GMUL = 3'd2,
                     S_GRND = 3'd3, S_MUL = 3'd4, S_CLIP = 3'd5;

    reg [2:0]          state;
    reg signed [W:0]   x2_r;
    reg [W:0]          ax_r;
    reg [25:0]         rem_r;
    reg [22:0]         q_r;
    reg [4:0]          div_cnt;
    reg [23:0]         desired_r, g_r;
    reg [55:0]         blend_r;    // unsigned coeff*g + (2^31-coeff)*desired <= 2^54
    reg signed [49:0]  mprod_r;    // signed x2 * g'

    // RH_A(p / 2^23) for signed 50-bit p
    function automatic signed [25:0] rh_a_shr23(input signed [49:0] p);
        reg [49:0] mag;
        reg [26:0] q;
        reg signed [26:0] res;
        begin
            mag = (p < 50'sd0) ? (-p) : p;
            q   = (mag + 50'd4194304) >> 23;
            res = $signed({1'b0, q[25:0]});
            if (p < 50'sd0) res = -res;
            rh_a_shr23 = res[25:0];
        end
    endfunction

    // RH_A(y2 / 2) for signed 26-bit y2
    function automatic signed [23:0] rh_a_half(input signed [25:0] y2);
        reg [25:0] mag;
        reg [24:0] h;
        reg signed [24:0] res;
        begin
            mag = (y2 < 26'sd0) ? (-y2) : y2;
            h   = (mag + 26'd1) >> 1;
            res = $signed({1'b0, h[23:0]});
            if (y2 < 26'sd0) res = -res;
            rh_a_half = res[23:0];
        end
    endfunction

    wire signed [W:0] x2_c   = $signed({l_in, 1'b0});
    wire [W-1:0]      lmag_c = l_in[W-1] ? (-l_in) : l_in;

    wire [25:0] rem_shift = {rem_r[24:0], 1'b0};
    wire        div_sub   = (ax_r > CLIP) && (rem_shift >= {1'b0, ax_r});
    wire [25:0] rem_next  = div_sub ? (rem_shift - {1'b0, ax_r}) : rem_shift;
    wire [22:0] q_next    = {q_r[21:0], div_sub};

    wire [30:0] coeff     = (desired_r < g_r) ? ATK : REL;
    wire [31:0] one_m_c   = 32'd2147483648 - {1'b0, coeff};
    wire [55:0] blend_c   = ({25'd0, coeff} * {32'd0, g_r})
                          + ({24'd0, one_m_c} * {32'd0, desired_r});
    wire [23:0] g_next_c  = (blend_r + 56'd1073741824) >> 31;

    wire signed [25:0] y2_rnd  = rh_a_shr23(mprod_r);
    wire signed [25:0] y2_clip = (y2_rnd >  26'sd8388608) ?  26'sd8388608 :
                                 (y2_rnd < -26'sd8388608) ? -26'sd8388608 : y2_rnd;

    assign in_ready = (state == S_IDLE);

    always @(posedge clk) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            x2_r      <= {(W+1){1'b0}};
            ax_r      <= {(W+1){1'b0}};
            rem_r     <= 26'd0;
            q_r       <= 23'd0;
            div_cnt   <= 5'd0;
            desired_r <= UNITY;
            g_r       <= UNITY;
            blend_r   <= 56'd0;
            mprod_r   <= 50'sd0;
            y_out     <= {W{1'b0}};
            gain_q123 <= UNITY;
            out_valid <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (in_valid) begin
                        x2_r    <= x2_c;
                        ax_r    <= {lmag_c, 1'b0};
                        rem_r   <= 26'd8388608;
                        q_r     <= 23'd0;
                        div_cnt <= 5'd23;
                        state   <= S_DIV;
                    end
                end
                S_DIV: begin
                    if (ax_r > CLIP) begin
                        rem_r <= rem_next;
                        q_r   <= q_next;
                    end
                    if (div_cnt == 5'd1) begin
                        desired_r <= (ax_r > CLIP) ? {1'b0, q_next} : UNITY;
                        state     <= S_GMUL;
                    end else begin
                        div_cnt <= div_cnt - 5'd1;
                    end
                end
                S_GMUL: begin
                    blend_r <= blend_c;
                    state   <= S_GRND;
                end
                S_GRND: begin
                    g_r   <= g_next_c;
                    state <= S_MUL;
                end
                S_MUL: begin
                    mprod_r <= x2_r * $signed({1'b0, g_r});
                    state   <= S_CLIP;
                end
                S_CLIP: begin
                    y_out     <= rh_a_half(y2_clip);
                    gain_q123 <= g_r;
                    out_valid <= 1'b1;
                    state     <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
