// =============================================================================
// plc_band0.sv — WMAS M2 FPGA RTL (NEW file; does not touch frozen spec layers)
// Band 0 tiered Packet Loss Concealment (C §10) with D5 trigger (C §9).
// Target: reference/wmas_ref/codec_decode.py::PlcStateMachine (float64).
//
// ASSUMPTION A-PLC-1..9 (PLC is NOT yet fixed-point pinned in spec/params;
// candidate ECO: C §10.1 + plc_* params). Domain: six 31-bit signed Q25.6 raw
// words (value = raw/64), flat bus, identical to band0_bfp_dec o_xhat_flat.
//   Tier 1 (lost<=2): clamp(2*last - prev, +-2^28 raw)      [bit-exact]
//   Tier 2 (3..10)  : RH_A((11-lost)*last / 9)              [<=0.5 raw LSB]
//   Tier 3 (>10)    : hard silence                          [bit-exact]
//   Recovery        : 12-sample micro-fade, alpha=a/12, a=1..12 over 2 frames,
//                     snapshot = tier state at recovery; Tier-2 snapshot kept
//                     as exact rational (g*last)/9 (D tag) -> ONE final RH_A.
//   Exact reciprocal divides (eps*m < 2^S, proven + numerically checked):
//     /9  : ((|n|+4)      * 15270994831) >> 37
//     /12 : (((|n|+6)>>2) *  2863311531) >> 33
//     /108: (((|n|+54)>>2)* 40722652881) >> 40
// Tier 2 is intentionally NOT clamped (matches model; C4 §12 clips downstream).
// lost_frames: 16-bit saturating counter (tier depends on min(lost,11)).
// o_relock: C §10 upper-band relock_reset strobe, aligned with o_valid.
// Latency accept->o_valid = 9 clk (ALL modes). Initiation interval = 10 clk.
// One shared 35x36 reciprocal multiplier (4 DSP48E1), 6 lanes sequential.
// Sync active-low reset. No unpacked-array localparams, no signed 1-bit lits.
// =============================================================================
`default_nettype none
module plc_band0 (
    input  wire         clk,
    input  wire         rst_n,          // synchronous, active-low
    input  wire         i_valid,        // 1-clk frame strobe; accept when !o_busy
    input  wire         i_b0_en,        // D5: hdr CRC12 && band0 CRC10 OK; 0 = lost
    input  wire [185:0] i_x_flat,       // {x5..x0}, 31s Q25.6 each (raw = x*64)
    output wire         o_busy,
    output reg          o_valid,        // 1-cycle pulse, 9 clk after accept
    output reg  [185:0] o_x_flat,       // {x5..x0}, 31s Q25.6 each
    output reg  [1:0]   o_tier,         // 0 valid, 1/2/3 PLC tier (with o_valid)
    output reg  [15:0]  o_lost_frames,  // consecutive lost, sat 65535 (with o_valid)
    output reg          o_relock        // first valid after >=1 loss (with o_valid)
);

    localparam integer XW = 31;
    localparam signed [32:0] CLIP33 = 33'sd268435456;  // 2^28 raw = 2^22 x-LSB
    localparam signed [30:0] CLIP_R = 31'sd268435456;
    localparam [35:0] M9  = 36'd15270994831;           // ceil(2^37/9),  eps 7
    localparam [35:0] M3  = 36'd2863311531;            // ceil(2^33/3),  eps 1
    localparam [35:0] M27 = 36'd40722652881;           // ceil(2^40/27), eps 11
    localparam [2:0] M_PASS = 3'd0, M_T1 = 3'd1, M_T2 = 3'd2,
                     M_T3 = 3'd3, M_F12 = 3'd4, M_F108 = 3'd5;
    localparam S_IDLE = 1'b0, S_RUN = 1'b1;

    // ---- Tier-1 extrapolation with +-2^28 raw clamp (exact) ------------------
    function automatic signed [30:0] t1c(input signed [30:0] l,
                                         input signed [30:0] p);
        reg signed [32:0] pr;
        begin
            pr = $signed({l[30], l, 1'b0}) - $signed({{2{p[30]}}, p});
            if      (pr >  CLIP33) t1c = CLIP_R;
            else if (pr < -CLIP33) t1c = -CLIP_R;
            else                   t1c = pr[30:0];
        end
    endfunction

    function automatic signed [33:0] s34(input signed [30:0] v);
        begin s34 = {{3{v[30]}}, v}; end
    endfunction

    // ---- g*last, g in 1..8 (shift-add, exact, 34-bit signed) -----------------
    function automatic signed [33:0] gmul8(input [3:0] g, input signed [30:0] x);
        reg signed [33:0] x2, x4, x8, xs;
        begin
            xs = s34(x);
            x2 = {{2{x[30]}}, x, 1'b0};
            x4 = {x[30], x, 2'b00};
            x8 = {x, 3'b000};
            case (g)
                4'd1: gmul8 = xs;
                4'd2: gmul8 = x2;
                4'd3: gmul8 = x2 + xs;
                4'd4: gmul8 = x4;
                4'd5: gmul8 = x4 + xs;
                4'd6: gmul8 = x4 + x2;
                4'd7: gmul8 = x8 - xs;
                4'd8: gmul8 = x8;
                default: gmul8 = 34'sd0;
            endcase
        end
    endfunction

    // ---- c*x, c 7-bit unsigned, balanced adder tree (|c*x| < 2^37 here) ------
    function automatic signed [37:0] cmul7(input [6:0] c, input signed [37:0] x);
        reg signed [37:0] t0,t1,t2,t3,t4,t5,t6;
        reg signed [37:0] s01,s23,s45,s0123;
        begin
            t0 = c[0] ? x         : 38'sd0;
            t1 = c[1] ? (x <<< 1) : 38'sd0;
            t2 = c[2] ? (x <<< 2) : 38'sd0;
            t3 = c[3] ? (x <<< 3) : 38'sd0;
            t4 = c[4] ? (x <<< 4) : 38'sd0;
            t5 = c[5] ? (x <<< 5) : 38'sd0;
            t6 = c[6] ? (x <<< 6) : 38'sd0;
            s01   = t0 + t1;
            s23   = t2 + t3;
            s45   = t4 + t5;
            s0123 = s01 + s23;
            cmul7 = (s0123 + s45) + t6;
        end
    endfunction

    // ---- architectural state (updated at accept) -----------------------------
    reg [185:0] last_r, prev_r;      // 6 x 31s valid-frame history
    reg [15:0]  lost_r;              // saturating consecutive-lost counter
    reg [3:0]   rem_r;               // micro-fade remaining: 0 / 6 / 12
    reg [203:0] snap_r;              // 6 x 34s snapshot (raw sext, or g*last)
    reg         snap_d9_r;           // snapshot denominator tag: 1 -> /9

    // ---- single in-flight frame context (II=10 > L=9, no overlap) ------------
    reg [2:0]   mode_r;
    reg [185:0] wa_r;                // T1: clamped pred; PASS/FADE: new; T2: last
    reg [203:0] wb_r;                // FADE: snapshot; else 0
    reg [3:0]   ab_r;                // micro-fade a_base (0 or 6)
    reg [3:0]   g_r;                 // Tier-2 g = 11 - lost_next (1..8)
    reg [1:0]   ctx_tier_r;
    reg [15:0]  ctx_lost_r;
    reg         ctx_relock_r;

    // ---- lane pipeline: N -> m -> prod -> result -----------------------------
    reg         st;
    reg [3:0]   lane_r;              // 0..8
    reg signed [37:0] n_r;
    reg [34:0]  m_r;
    reg [70:0]  prod_r;
    reg         sg_n_r, sg_m_r, sg_p_r;

    reg         trig;
    reg [3:0]   rem_eff;
    reg         d9_eff;
    reg [203:0] snap_use;
    reg [15:0]  ln;

    assign o_busy = (st == S_RUN);

    // ---- accept-time combinational helpers (pre-edge state) ------------------
    wire signed [30:0] l0 = last_r[30:0];
    wire signed [30:0] l1 = last_r[61:31];
    wire signed [30:0] l2 = last_r[92:62];
    wire signed [30:0] l3 = last_r[123:93];
    wire signed [30:0] l4 = last_r[154:124];
    wire signed [30:0] l5 = last_r[185:155];
    wire signed [30:0] p0 = prev_r[30:0];
    wire signed [30:0] p1 = prev_r[61:31];
    wire signed [30:0] p2 = prev_r[92:62];
    wire signed [30:0] p3 = prev_r[123:93];
    wire signed [30:0] p4 = prev_r[154:124];
    wire signed [30:0] p5 = prev_r[185:155];

    wire [185:0] t1_flat = { t1c(l5,p5), t1c(l4,p4), t1c(l3,p3),
                             t1c(l2,p2), t1c(l1,p1), t1c(l0,p0) };
    wire [203:0] snap_t1 = { s34(t1c(l5,p5)), s34(t1c(l4,p4)), s34(t1c(l3,p3)),
                             s34(t1c(l2,p2)), s34(t1c(l1,p1)), s34(t1c(l0,p0)) };
    wire [3:0]   gsnap   = 4'd11 - lost_r[3:0];      // valid for lost 3..10
    wire [203:0] snap_t2 = { gmul8(gsnap,l5), gmul8(gsnap,l4), gmul8(gsnap,l3),
                             gmul8(gsnap,l2), gmul8(gsnap,l1), gmul8(gsnap,l0) };
    wire         snap_is_t2 = (lost_r > 16'd2) && (lost_r <= 16'd10);
    wire [203:0] snap_c = (lost_r <= 16'd2) ? snap_t1 :
                          (snap_is_t2       ? snap_t2 : 204'd0);
    wire         d9_c   = snap_is_t2;

    // ---- RUN-time numerator (lane lane_r) ------------------------------------
    wire [3:0] li = lane_r;
    wire num_en = (lane_r < 4'd6);
    wire signed [30:0] wa_lane = wa_r[li*31 +: 31];
    wire signed [33:0] wb_lane = wb_r[li*34 +: 34];
    wire [6:0] a_lane = {3'd0, ab_r} + {3'd0, li} + 7'd1;   // 1..12 when num_en
    wire [6:0] cA = !num_en          ? 7'd0 :
                    (mode_r == M_T2) ? {3'd0, g_r} :
                    (mode_r == M_F12)  ? a_lane :
                    (mode_r == M_F108) ? ((a_lane << 3) + a_lane) : 7'd0;
    wire [6:0] cB = (!num_en || ((mode_r != M_F12) && (mode_r != M_F108)))
                    ? 7'd0 : (7'd12 - a_lane);
    wire signed [37:0] wa38 = {{7{wa_lane[30]}}, wa_lane};
    wire signed [37:0] wb38 = {{4{wb_lane[33]}}, wb_lane};
    wire signed [37:0] N_c  = cmul7(cA, wa38) + cmul7(cB, wb38);

    // ---- magnitude + offset + reciprocal multiply ----------------------------
    wire [37:0] n_u  = $unsigned(n_r);
    wire [37:0] magN = n_r[37] ? (~n_u + 38'd1) : n_u;
    wire [37:0] off  = (mode_r == M_T2)  ? 38'd4  :
                       (mode_r == M_F12) ? 38'd6  :
                       (mode_r == M_F108)? 38'd54 : 38'd0;
    wire [37:0] moff = magN + off;
    wire [34:0] m_c  = (mode_r == M_T2) ? moff[34:0] : moff[36:2]; // >>2 for /12,/108
    wire [35:0] km   = (mode_r == M_T2) ? M9 : (mode_r == M_F12 ? M3 : M27);
    wire [5:0]  sh   = (mode_r == M_T2) ? 6'd37 : (mode_r == M_F12 ? 6'd33 : 6'd40);
    wire [70:0] prod_c = {36'd0, m_r} * {35'd0, km};
    wire [70:0] qv     = prod_r >> sh;
    wire signed [31:0] q32   = $signed({1'b0, qv[30:0]});
    wire signed [31:0] res32 = sg_p_r ? -q32 : q32;
    wire is_div = (mode_r == M_T2) || (mode_r == M_F12) || (mode_r == M_F108);
    wire [3:0] ol = lane_r - 4'd3;   // result-stage lane (valid when lane_r>=3)

    // ---- sequential -----------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            last_r <= 186'd0; prev_r <= 186'd0;
            lost_r <= 16'd0; rem_r <= 4'd0;
            snap_r <= 204'd0; snap_d9_r <= 1'b0;
            mode_r <= M_PASS; wa_r <= 186'd0; wb_r <= 204'd0;
            ab_r <= 4'd0; g_r <= 4'd0;
            ctx_tier_r <= 2'd0; ctx_lost_r <= 16'd0; ctx_relock_r <= 1'b0;
            st <= S_IDLE; lane_r <= 4'd0;
            n_r <= 38'sd0; m_r <= 35'd0; prod_r <= 71'd0;
            sg_n_r <= 1'b0; sg_m_r <= 1'b0; sg_p_r <= 1'b0;
            o_valid <= 1'b0; o_x_flat <= 186'd0;
            o_tier <= 2'd0; o_lost_frames <= 16'd0; o_relock <= 1'b0;
        end else begin
            o_valid  <= 1'b0;
            o_relock <= 1'b0;
            if (st == S_IDLE) begin
                if (i_valid) begin
                    if (i_b0_en) begin
                        // ---- valid Band 0 frame ----
                        trig     = (lost_r != 16'd0);
                        rem_eff  = trig ? 4'd12 : rem_r;
                        d9_eff   = trig ? d9_c : snap_d9_r;
                        snap_use = trig ? snap_c : snap_r;
                        if (trig) begin
                            snap_r    <= snap_c;
                            snap_d9_r <= d9_c;
                        end
                        if (rem_eff != 4'd0) begin
                            mode_r <= d9_eff ? M_F108 : M_F12;
                            wa_r   <= i_x_flat;
                            wb_r   <= snap_use;
                            ab_r   <= 4'd12 - rem_eff;
                        end else begin
                            mode_r <= M_PASS;
                            wa_r   <= i_x_flat;
                            wb_r   <= 204'd0;
                            ab_r   <= 4'd0;
                        end
                        rem_r  <= (rem_eff != 4'd0) ? (rem_eff - 4'd6) : 4'd0;
                        prev_r <= last_r;
                        last_r <= i_x_flat;
                        lost_r <= 16'd0;
                        ctx_tier_r <= 2'd0; ctx_lost_r <= 16'd0;
                        ctx_relock_r <= trig;
                    end else begin
                        // ---- lost frame (D5 b0_en=0): tiered concealment ----
                        ln = (lost_r == 16'hFFFF) ? 16'hFFFF : (lost_r + 16'd1);
                        if (ln <= 16'd2) begin
                            mode_r <= M_T1; wa_r <= t1_flat;
                        end else if (ln <= 16'd10) begin
                            mode_r <= M_T2; wa_r <= last_r;
                            g_r    <= 4'd11 - ln[3:0];
                        end else begin
                            mode_r <= M_T3; wa_r <= 186'd0;
                        end
                        wb_r <= 204'd0; ab_r <= 4'd0;
                        lost_r <= ln;
                        ctx_tier_r <= (ln <= 16'd2) ? 2'd1 :
                                      ((ln <= 16'd10) ? 2'd2 : 2'd3);
                        ctx_lost_r <= ln; ctx_relock_r <= 1'b0;
                    end
                    st <= S_RUN; lane_r <= 4'd0;
                    n_r <= 38'sd0; m_r <= 35'd0; prod_r <= 71'd0;
                    sg_n_r <= 1'b0; sg_m_r <= 1'b0; sg_p_r <= 1'b0;
                end
            end else begin
                // ---- S_RUN: 6 lanes through N -> m -> prod -> result ----
                n_r    <= N_c;
                sg_n_r <= N_c[37];
                m_r    <= m_c;
                sg_m_r <= sg_n_r;
                prod_r <= prod_c;
                sg_p_r <= sg_m_r;
                if (lane_r >= 4'd3) begin
                    if (is_div) o_x_flat[ol*31 +: 31] <= res32[30:0];
                    else        o_x_flat[ol*31 +: 31] <= wa_r[ol*31 +: 31];
                end
                if (lane_r == 4'd8) begin
                    o_valid       <= 1'b1;
                    o_tier        <= ctx_tier_r;
                    o_lost_frames <= ctx_lost_r;
                    o_relock      <= ctx_relock_r;
                    st            <= S_IDLE;
                end else begin
                    lane_r <= lane_r + 4'd1;
                end
            end
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n) begin
            if (i_valid && (st == S_RUN))
                $fatal(1, "plc_band0: i_valid while busy (II=10 violated)");
            if ((st == S_RUN) && (lane_r >= 4'd3) && is_div) begin
                if (qv[70:31] != 40'd0)
                    $fatal(1, "plc_band0: quotient overflow (>31 bits)");
                if (qv[30] && !sg_p_r)
                    $fatal(1, "plc_band0: +2^30 raw not representable in 31s");
            end
        end
    end
    // synthesis translate_on

endmodule
`default_nettype wire
