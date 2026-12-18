// =============================================================================
// adpcm_enc.sv — WMAS M2 FPGA RTL (NEW file; does not touch frozen spec layers)
// Bands 1-3 ADPCM encoder. Bit-exact to AdpcmFixed.encode_step() (C §5.2/§5.2.1):
//   exact predictor + GAP-9 TPDF dither folded into the residual numerator
//     N = r*2^26 + tpdf_q16*D   over   P = D*2^16
//   B>=2 : q = clamp(RH_A(N/P), -2^(B-1), 2^(B-1)-1)   (GAP-1 half-away)
//   B=1  : q = +1 if N>=0 else -1                     (C2 mid-rise)
// The reconstruction / state engine is a literal adpcm_dec instance, so the
// internal update is decoder-identical BY CONSTRUCTION.
// Dither source: EXT_TPDF=0 -> internal rtl/tpdf_prng.sv (normative path);
//                EXT_TPDF=1 -> external i_tpdf_q16 sampled at accept.
// C3 relock_reset is forwarded ONLY to the state engine; it NEVER resets the
// PRNG (free-running across frames / sync resets, per GAP-3).
// Latency accept->o_valid: B=1 or saturating = 7 clk; else = B+6 clk.
// Minimum sample period = latency + 1 clk.
// =============================================================================
`default_nettype none
module adpcm_enc #(
    parameter integer BITS     = 10,   // 1, 2, 3, 4, 6, 7, 10
    parameter integer EXT_TPDF = 0,    // 0: internal tpdf_prng ; 1: external
    parameter integer X_BITS   = 25    // 25-bit signed M/S subband domain
) (
    input  wire                     clk,
    input  wire                     rst_n,        // sync, active-low
    // PRNG stream init (EXT_TPDF=0 only; pulse ONCE at stream init)
    input  wire                     init_start,
    input  wire        [31:0]       init_stream_id,
    output wire                     prng_ready,
    output wire        [31:0]       prng_state_o,
    // external dither (EXT_TPDF=1 only)
    input  wire signed [16:0]       i_tpdf_q16,
    // sample stream
    input  wire                     i_valid,
    input  wire signed [X_BITS-1:0] i_x,
    output wire                     o_busy,
    // C3 / relock
    input  wire                     relock_reset,
    input  wire                     anchor_valid,
    input  wire        [34:0]       anchor_delta_q10,
    // outputs
    output wire                     o_valid,
    output wire signed [BITS:0]     o_q,
    output wire signed [31:0]       o_shat,
    output wire signed [12:0]       o_a1,
    output wire signed [12:0]       o_a2,
    output wire        [34:0]       o_delta,
    output wire signed [31:0]       o_s1,
    output wire signed [31:0]       o_s2,
    output wire signed [BITS:0]     o_prev_q
);

    localparam integer QW   = BITS + 1;
    localparam integer QMW  = (BITS > 1) ? (BITS - 1) : 1;   // quotient bits
    localparam integer C_FRAC = 11;
    localparam signed [QW-1:0] Q_MAX = (1 << (BITS-1)) - 1;
    localparam signed [QW-1:0] Q_MIN = -(1 << (BITS-1));

    localparam [2:0] E_IDLE = 3'd0, E_P1 = 3'd1, E_N = 3'd2, E_C = 3'd3,
                     E_DIV  = 3'd4, E_Q  = 3'd5, E_WAIT = 3'd6;

    // ---- decoder-identical state engine --------------------------------------
    wire signed [12:0] sa1, sa2;
    wire        [34:0] sd;
    wire signed [31:0] ss1, ss2;
    wire signed [QW-1:0] spq;
    wire               dec_busy, dec_valid;
    wire signed [31:0] dec_sh;
    wire               dec_iv = (st == E_Q);

    adpcm_dec #(.BITS(BITS)) u_state (
        .clk(clk), .rst_n(rst_n),
        .i_valid(dec_iv), .i_q(q_r), .o_busy(dec_busy),
        .relock_reset(relock_reset), .anchor_valid(anchor_valid),
        .anchor_delta_q10(anchor_delta_q10),
        .o_valid(dec_valid), .o_shat(dec_sh),
        .o_a1(sa1), .o_a2(sa2), .o_delta(sd),
        .o_s1(ss1), .o_s2(ss2), .o_prev_q(spq)
    );

    assign o_a1 = sa1; assign o_a2 = sa2; assign o_delta = sd;
    assign o_s1 = ss1; assign o_s2 = ss2; assign o_prev_q = spq;
    assign o_valid = dec_valid;
    assign o_shat  = dec_sh;
    assign o_q     = q_r;

    // ---- PRNG (internal) / external tie-off ----------------------------------
    wire signed [16:0] tpdf_i;
    wire               tpdf_v;
    wire               pair_stb = (st == E_IDLE) && i_valid &&
                                  (EXT_TPDF != 0 ? 1'b1 : prng_ready) && !relock_reset;
    generate
        if (EXT_TPDF == 0) begin : g_dith
            tpdf_prng u_prng (
                .clk(clk), .rst_n(rst_n),
                .init_start(init_start), .init_stream_id(init_stream_id),
                .init_done(prng_ready), .busy(),
                .draw_stb(1'b0), .pair_stb(pair_stb),
                .tpdf_q16(tpdf_i), .tpdf_valid(tpdf_v),
                .state_o(prng_state_o)
            );
        end else begin : g_ext
            assign tpdf_i       = i_tpdf_q16;
            assign tpdf_v       = 1'b1;
            assign prng_ready   = 1'b1;
            assign prng_state_o = 32'd0;
        end
    endgenerate

    // ---- frontend registers ---------------------------------------------------
    reg [2:0]             st;
    reg signed [X_BITS-1:0] x_r;
    reg signed [16:0]     t_r;
    reg signed [44:0]     p1_r, p2_r;
    reg signed [31:0]     st_r;
    reg                   n_sign_r, psat_r, nsat_r;
    reg        [59:0]     a_r, rem_r, div_r;
    reg        [50:0]     bden_r;
    reg        [QMW-1:0]  qm_r;
    reg [3:0]             k_r, wc_r;
    reg signed [QW-1:0]   q_r;

    assign o_busy = (st != E_IDLE) || ((EXT_TPDF == 0) && !prng_ready);

    // ---- predictor (identical formula to adpcm_dec) --------------------------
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

    wire signed [44:0] a1x = {{32{sa1[12]}}, sa1};
    wire signed [44:0] s1x = {{13{ss1[31]}}, ss1};
    wire signed [44:0] a2x = {{32{sa2[12]}}, sa2};
    wire signed [44:0] s2x = {{13{ss2[31]}}, ss2};
    wire signed [44:0] p1_c = a1x * s1x;
    wire signed [44:0] p2_c = a2x * s2x;
    wire signed [45:0] psum = {p1_r[44], p1_r} + {p2_r[44], p2_r};
    wire signed [34:0] st_c = rh_pred(psum);

    // ---- residual numerator N = r*2^26 + t*D ; P = D*2^16 --------------------
    wire signed [32:0] r_c   = {{8{x_r[X_BITS-1]}}, x_r} - {{1{st_r[31]}}, st_r};
    wire signed [51:0] t_x   = {{35{t_r[16]}}, t_r};
    wire signed [51:0] d_x   = $signed({{17{1'b0}}, sd});
    wire signed [51:0] td_c  = t_x * d_x;
    wire signed [59:0] r_sh  = {{27{r_c[32]}}, r_c} <<< 26;
    wire signed [59:0] n_c   = r_sh + {{8{td_c[51]}}, td_c};
    wire        [59:0] n_mag = n_c[59] ? (~n_c + 60'd1) : n_c;
    wire        [59:0] a_c   = n_mag + {10'd0, sd, 15'd0};      // |N| + P/2
    wire        [50:0] bden_c = {sd, 16'd0};                    // P
    wire        [59:0] thrneg_c = {25'd0, sd} << (BITS + 15);   // P*2^(B-1)
    wire        [59:0] thrpos_c = thrneg_c - {9'd0, bden_c};    // P*(2^(B-1)-1)
    wire               psat_c = !n_c[59] && (a_c >= thrpos_c);
    wire               nsat_c =  n_c[59] && (a_c >= thrneg_c);

    wire               ge      = (rem_r >= div_r);
    wire        [59:0] rem_sub = rem_r - div_r;
    wire [QMW-1:0] qm_final = ge ? (qm_r | {{(QMW-1){1'b0}},1'b1}) : qm_r;

    wire signed [QW-1:0] q_b1_neg = -{{(QW-1){1'b0}}, 1'b1};
    wire signed [QW-1:0] q_b1_pos =  {{(QW-1){1'b0}}, 1'b1};
    wire signed [QW-1:0] q_sel = (BITS == 1) ? (n_sign_r ? q_b1_neg : q_b1_pos) :
                                 psat_r      ? Q_MAX :
                                 nsat_r      ? Q_MIN : q_r;

    // ---- sequential -----------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            st <= E_IDLE; x_r <= {X_BITS{1'b0}}; t_r <= 17'sd0;
            p1_r <= 45'sd0; p2_r <= 45'sd0; st_r <= 32'sd0;
            n_sign_r <= 1'b0; psat_r <= 1'b0; nsat_r <= 1'b0;
            a_r <= 60'd0; rem_r <= 60'd0; div_r <= 60'd0; bden_r <= 51'd0;
            qm_r <= {QMW{1'b0}}; k_r <= 4'd0; wc_r <= 4'd0; q_r <= {QW{1'b0}};
        end else if (relock_reset) begin
            st <= E_IDLE;                       // state engine handles the reset
        end else begin
            case (st)
                E_IDLE: if (i_valid && (EXT_TPDF != 0 || prng_ready)) begin
                    x_r <= i_x; p1_r <= p1_c; p2_r <= p2_c;
                    if (EXT_TPDF != 0) t_r <= i_tpdf_q16;
                    st <= E_P1;
                end
                E_P1: begin
                    st_r <= st_c[31:0];
                    if (EXT_TPDF == 0) t_r <= tpdf_i;   // tpdf_valid this cycle
                    st <= E_N;
                end
                E_N: begin
                    n_sign_r <= n_c[59]; a_r <= a_c; bden_r <= bden_c;
                    psat_r <= psat_c; nsat_r <= nsat_c; st <= E_C;
                end
                E_C: begin
                    if ((BITS == 1) || psat_r || nsat_r) begin
                        q_r <= q_sel; st <= E_Q;
                    end else begin
                        rem_r <= a_r;
                        div_r <= {9'd0, bden_r} << (BITS - 2);
                        qm_r  <= {QMW{1'b0}};
                        k_r   <= 4'(BITS - 2);
                        st <= E_DIV;
                    end
                end
                E_DIV: begin
                    if (ge) begin rem_r <= rem_sub; qm_r[k_r] <= 1'b1; end
                    div_r <= {1'b0, div_r[59:1]};
                    if (k_r == 0) begin
                        q_r <= n_sign_r ? -$signed({1'b0, qm_final})
                                        :  $signed({1'b0, qm_final});
                        st <= E_Q;
                    end else k_r <= k_r - 4'd1;
                end
                E_Q: begin
                    wc_r <= 4'd2; st <= E_WAIT;      // u_state accepts q_r here
                end
                E_WAIT: begin
                    if (wc_r == 0) st <= E_IDLE;
                    else wc_r <= wc_r - 4'd1;
                end
                default: st <= E_IDLE;
            endcase
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && !relock_reset) begin
            if ((st == E_P1) && (st_c !== {{3{st_c[31]}}, st_c[31:0]}))
                $fatal(1, "adpcm_enc: predictor overflow beyond 32-bit");
            if ((EXT_TPDF == 0) && (st == E_P1) && !tpdf_v)
                $fatal(1, "adpcm_enc: TPDF starvation (PRNG not keeping up)");
        end
    end
    // synthesis translate_on

endmodule
`default_nettype wire
