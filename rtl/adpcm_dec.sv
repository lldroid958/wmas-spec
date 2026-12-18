// =============================================================================
// adpcm_dec.sv — WMAS M2 FPGA RTL (NEW file; does not touch frozen spec layers)
// Bands 1-3 leak-free 2nd-order backward-adaptive ADPCM decoder / state engine.
// Bit-exact to reference/wmas_ref/adpcm.py::AdpcmFixed.decode_step()
// (ECO v6.3-rev1.13, spec C §5.2 / §5.2.1 / §5.3):
//   Delta Q25.10 (35-bit unsigned): D_min=1<<10, D_max=1<<(35-BITS)
//   a1/a2 signed 13-bit Q2.11: a1 step 2, a2 step 1 (sign-sign LMS)
//   exact integer stability triangle: |A2|<=1536, |A1|<=1945-A2
//   pred  = RH_A(A1*s1 + A2*s2, 2^11)  (one rounding after the exact sum)
//   r_hat = RH_A(q*D, 2^10) B>=2 ; RH_A(q*D, 2^11) B=1 (mid-rise +-0.5*Delta)
//   Jayant D' = clamp(RH_A(D*num/100), D_min, D_max), exact num/100
//   C3 relock_reset zeroes A1,A2,s1,s2,prev_q and anchors D (PRNG untouched).
// s_hat domain signed 32-bit (adpcm_shat_bits). Latency accept->o_valid = 3 clk,
// minimum sample period = 4 clk. Every multiplier level is register-separated.
// =============================================================================
`default_nettype none
module adpcm_dec #(
    parameter integer BITS = 10                  // 1, 2, 3, 4, 6, 7, 10
) (
    input  wire                     clk,
    input  wire                     rst_n,       // sync, active-low
    input  wire                     i_valid,
    input  wire signed [BITS:0]     i_q,         // QW = BITS+1
    output wire                     o_busy,
    input  wire                     relock_reset,
    input  wire                     anchor_valid,
    input  wire        [34:0]       anchor_delta_q10,
    output reg                      o_valid,     // 1-cycle pulse
    output reg  signed [31:0]       o_shat,
    output wire signed [12:0]       o_a1,
    output wire signed [12:0]       o_a2,
    output wire        [34:0]       o_delta,
    output wire signed [31:0]       o_s1,
    output wire signed [31:0]       o_s2,
    output wire signed [BITS:0]     o_prev_q
);

    localparam integer D_FRAC = 10;              // adpcm_delta_frac_bits
    localparam integer C_FRAC = 11;              // adpcm_coeff_frac_bits
    localparam integer QW     = BITS + 1;
    localparam integer RHN_W  = BITS + 36;       // q(QW) * D(35) signed width
    localparam integer RH_SH  = D_FRAC + ((BITS == 1) ? 1 : 0);
    localparam [34:0]  D_MIN  = 35'd1024;
    localparam [34:0]  D_MAX  = (35'd1 << (35 - BITS));
    localparam signed [13:0] A2_MAX  = 14'sd1536;
    localparam signed [13:0] A1_BASE = 14'sd1945;
    // exact floor(n/100) = (((n+50)>>2)*M25)>>44 for n <= 125*2^34
    // (eps = M25*25 - 2^44 = 9 ; m_max*eps < 2^44 ; verified numerically)
    localparam [39:0]  M25    = 40'd703687441777;
    localparam integer S25    = 44;

    localparam [2:0] S_IDLE = 3'd0, S_A = 3'd1, S_B = 3'd2, S_C = 3'd3;

    reg signed [12:0]     a1_r, a2_r;
    reg        [34:0]     d_r;
    reg signed [31:0]     s1_r, s2_r;
    reg signed [QW-1:0]   prev_q_r;
    reg [2:0]             st;

    reg signed [QW-1:0]   q_r;
    reg signed [44:0]     p1_r, p2_r;
    reg signed [RHN_W-1:0] rhn_r;
    reg        [41:0]     jn_r;
    reg signed [34:0]     st_r, rh_r;
    reg        [39:0]     jm_r;
    reg signed [12:0]     a1n_r, a2n_r;
    reg signed [35:0]     sh_r;
    reg        [35:0]     jq_r;

    assign o_a1 = a1_r;  assign o_a2 = a2_r;  assign o_delta = d_r;
    assign o_s1 = s1_r;  assign o_s2 = s2_r;  assign o_prev_q = prev_q_r;
    assign o_busy = (st != S_IDLE);

    // ---- jayant_num (exact integer numerator) --------------------------------
    function automatic [6:0] jnum_f(input integer b,
                                    input signed [QW-1:0] q,
                                    input signed [QW-1:0] pq);
        reg [QW-1:0] aq, aqp1;
        integer ell, k;
        begin
            if (b == 1) begin
                jnum_f = ((pq != 0) && (q == pq)) ? 7'd110 : 7'd90;
            end else begin
                aq   = q[QW-1] ? (~q + {{(QW-1){1'b0}},1'b1}) : q;
                aqp1 = aq + {{(QW-1){1'b0}},1'b1};
                if (b == 2) begin
                    case (aq)
                        0: jnum_f = 7'd85; 1: jnum_f = 7'd100; default: jnum_f = 7'd120;
                    endcase
                end else if (b == 3) begin
                    case (aq)
                        0: jnum_f = 7'd90; 1: jnum_f = 7'd95; 2: jnum_f = 7'd105;
                        3: jnum_f = 7'd115; default: jnum_f = 7'd125;
                    endcase
                end else if (b == 4) begin
                    case (aq)
                        0: jnum_f = 7'd92; 1: jnum_f = 7'd94; 2: jnum_f = 7'd96;
                        3: jnum_f = 7'd98; 4: jnum_f = 7'd102; 5: jnum_f = 7'd104;
                        6: jnum_f = 7'd106; 7: jnum_f = 7'd108; default: jnum_f = 7'd112;
                    endcase
                end else begin
                    ell = 0;
                    for (k = 0; k < QW; k = k + 1)
                        if ((aqp1 >> k) != 0) ell = k;   // floor(log2(aq+1))
                    if      (ell == 0)  jnum_f = 7'd95;
                    else if (ell == 1)  jnum_f = 7'd98;
                    else if (ell <= 3)  jnum_f = 7'd102;
                    else if (ell <= 7)  jnum_f = 7'd105;
                    else if (ell <= 15) jnum_f = 7'd110;
                    else                jnum_f = 7'd115;
                end
            end
        end
    endfunction

    // ---- RH_A(n / 2^11) on the 46-bit exact predictor sum --------------------
    function automatic signed [34:0] rh_pred(input signed [45:0] n);
        reg        neg;
        reg [45:0] mag, rnd;
        begin
            neg = n[45];
            mag = neg ? (~n + 46'd1) : n;
            rnd = (mag + (46'd1 << (C_FRAC-1))) >> C_FRAC;
            rh_pred = neg ? -$signed(rnd[34:0]) : $signed(rnd[34:0]);
        end
    endfunction

    // ---- RH_A(n / 2^RH_SH) for r_hat -----------------------------------------
    function automatic signed [34:0] rh_rhat(input signed [RHN_W-1:0] n);
        reg             neg;
        reg [RHN_W-1:0] mag, rnd;
        begin
            neg = n[RHN_W-1];
            mag = neg ? (~n + {{(RHN_W-1){1'b0}},1'b1}) : n;
            rnd = (mag + ({{(RHN_W-1){1'b0}},1'b1} << (RH_SH-1))) >> RH_SH;
            rh_rhat = neg ? -$signed(rnd[34:0]) : $signed(rnd[34:0]);
        end
    endfunction

    function automatic [34:0] sat_d(input [35:0] v);
        begin
            if      (v < {1'b0, D_MIN}) sat_d = D_MIN;
            else if (v > {1'b0, D_MAX}) sat_d = D_MAX;
            else                        sat_d = v[34:0];
        end
    endfunction

    // ---- combinational datapath ----------------------------------------------
    wire [6:0] jnum = jnum_f(BITS, i_q, prev_q_r);

    wire signed [44:0] a1x = {{32{a1_r[12]}}, a1_r};
    wire signed [44:0] s1x = {{13{s1_r[31]}}, s1_r};
    wire signed [44:0] a2x = {{32{a2_r[12]}}, a2_r};
    wire signed [44:0] s2x = {{13{s2_r[31]}}, s2_r};
    wire signed [44:0] p1_c = a1x * s1x;
    wire signed [44:0] p2_c = a2x * s2x;
    wire signed [45:0] psum = {p1_r[44], p1_r} + {p2_r[44], p2_r};
    wire signed [34:0] st_c = rh_pred(psum);

    wire signed [RHN_W-1:0] qx = {{35{i_q[QW-1]}}, i_q};
    wire signed [RHN_W-1:0] dx = $signed({{(RHN_W-36){1'b0}}, 1'b0, d_r});
    wire signed [RHN_W-1:0] rhn_c = qx * dx;
    wire signed [34:0] rh_c = rh_rhat(rhn_r);

    wire [41:0] jn_c  = d_r * {35'd0, jnum};
    wire [41:0] jadd  = jn_r + 42'd50;
    wire [39:0] jm_c  = jadd[41:2];
    wire [79:0] jprod = jm_r * M25;
    wire [35:0] jq_c  = jprod[79:S25];
    wire [34:0] d_next = sat_d(jq_r);

    wire signed [35:0] sh_c = {st_r[34], st_r} + {rh_r[34], rh_r};

    wire signed [2:0] sq  = (q_r == 0) ? 3'sd0 : (q_r[QW-1] ? -3'sd1 : 3'sd1);
    wire signed [2:0] ss1 = (s1_r == 0) ? 3'sd0 : (s1_r[31] ? -3'sd1 : 3'sd1);
    wire signed [2:0] ss2 = (s2_r == 0) ? 3'sd0 : (s2_r[31] ? -3'sd1 : 3'sd1);
    wire signed [3:0] pr1 = sq * ss1;
    wire signed [3:0] pr2 = sq * ss2;
    wire signed [3:0] inc1 = {pr1[2:0], 1'b0};          // 2*sign(q)*sign(s1)
    wire signed [13:0] a2_pre = {a2_r[12], a2_r} + {{10{pr2[3]}}, pr2};
    wire signed [13:0] a2n_c  = (a2_pre > A2_MAX) ? A2_MAX :
                                (a2_pre < -A2_MAX) ? -A2_MAX : a2_pre;
    wire signed [13:0] lim    = A1_BASE - {a2n_c[12], a2n_c};
    wire signed [13:0] a1_pre = {a1_r[12], a1_r} + {{10{inc1[3]}}, inc1};
    wire signed [13:0] a1n_c  = (a1_pre > lim) ? lim : (a1_pre < -lim) ? -lim : a1_pre;

    // ---- sequential -----------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE;
            a1_r <= 13'sd0; a2_r <= 13'sd0; d_r <= D_MIN;
            s1_r <= 32'sd0; s2_r <= 32'sd0; prev_q_r <= {QW{1'b0}};
            q_r <= {QW{1'b0}}; p1_r <= 45'sd0; p2_r <= 45'sd0;
            rhn_r <= {RHN_W{1'b0}}; jn_r <= 42'd0;
            st_r <= 35'sd0; rh_r <= 35'sd0; jm_r <= 40'd0;
            a1n_r <= 13'sd0; a2n_r <= 13'sd0; sh_r <= 36'sd0; jq_r <= 36'd0;
            o_valid <= 1'b0; o_shat <= 32'sd0;
        end else begin
            o_valid <= 1'b0;
            if (relock_reset) begin
                a1_r <= 13'sd0; a2_r <= 13'sd0;
                s1_r <= 32'sd0; s2_r <= 32'sd0; prev_q_r <= {QW{1'b0}};
                if (anchor_valid) d_r <= sat_d({1'b0, anchor_delta_q10});
                st <= S_IDLE; o_valid <= 1'b0;
            end else begin
                case (st)
                    S_IDLE: if (i_valid) begin
                        q_r <= i_q; p1_r <= p1_c; p2_r <= p2_c;
                        rhn_r <= rhn_c; jn_r <= jn_c; st <= S_A;
                    end
                    S_A: begin
                        st_r <= st_c; rh_r <= rh_c; jm_r <= jm_c;
                        a1n_r <= a1n_c[12:0]; a2n_r <= a2n_c[12:0]; st <= S_B;
                    end
                    S_B: begin
                        sh_r <= sh_c; jq_r <= jq_c; st <= S_C;
                    end
                    S_C: begin
                        a1_r <= a1n_r; a2_r <= a2n_r; d_r <= d_next;
                        s2_r <= s1_r; s1_r <= sh_r[31:0]; prev_q_r <= q_r;
                        o_shat <= sh_r[31:0]; o_valid <= 1'b1; st <= S_IDLE;
                    end
                    default: st <= S_IDLE;
                endcase
            end
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && !relock_reset && (st == S_B))
            if (sh_c !== {{4{sh_c[31]}}, sh_c[31:0]})
                $fatal(1, "adpcm_dec: s_hat overflow beyond 32-bit (adpcm_shat_bits)");
    end
    // synthesis translate_on

endmodule
`default_nettype wire
