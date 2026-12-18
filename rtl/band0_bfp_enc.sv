// =============================================================================
// band0_bfp_enc.sv — WMAS M2 FPGA RTL (NEW file; does not touch frozen layers)
// Band 0 stateless Block-Floating-Point PCM encoder, spec C §5.1.
// Bit-exact to reference/wmas_ref/band0_bfp.py @ v6.3-rev1-m2-freeze:
//   e_b   : largest e in {0..15} with (peak << e) <= (32767 << 9); else 0
//           (== clamp(floor(9 + log2(32767/max(P,1))), 0, 15), GAP-2 closed)
//   scale : acc_Q16 = (x << (e_b + 7)) + tpdf_Q16   [exact: x*2^(e_b-9) + d]
//   round : half-away-from-zero: sign * ((|acc| + 32768) >> 16)   (GAP-1)
//   clamp : [-32768, +32767]  (+2^24 M/S peak clamps by 1 LSB; -2^24 fits)
//   dither: DITHER_EN=1 -> internal tpdf_prng (normative path, SHALL dither);
//           DITHER_EN=0 -> zero-dither conformance datapath (boundaries.json)
// Frame: 6 samples streamed via in_valid/in_ready. Latency from 6th-sample
// accept (posedge L): eb_valid @ L+3, first out_valid @ L+5, out_last @ L+10.
// Min frame period 15 cycles. PRNG free-runs across frames; never reseeded.
// =============================================================================
`default_nettype none
module band0_bfp_enc #(
    parameter integer DITHER_EN  = 1,   // 1 = normative TPDF path; 0 = zero-dither
    parameter integer INPUT_BITS = 25,  // 25-bit signed M/S domain (C §2)
    parameter integer PCM_BITS   = 16   // Band 0 quantizer bits (DL; UL 14-bit is ECO-1)
) (
    input  wire                          clk,
    input  wire                          rst_n,          // sync, active-low
    input  wire                          init_start,     // to PRNG, stream init only
    input  wire  [31:0]                  init_stream_id, // Mid Band0 = 0, Side Band0 = 4
    output wire                          prng_ready,
    input  wire                          in_valid,
    output wire                          in_ready,
    input  wire  signed [INPUT_BITS-1:0] in_data,        // x_0[n], n = 0..5 in order
    output reg                           eb_valid,       // 1-cycle pulse: e_b selected
    output wire  [3:0]                   eb_o,           // held stable until next frame
    output reg                           out_valid,      // 1 pulse per quantized sample
    output reg  signed [PCM_BITS-1:0]    out_data,       // q_0[n], n = 0..5 in order
    output reg                           out_last,       // with 6th out_valid
    output wire  [31:0]                  prng_state_o    // debug/TB cross-check
);

    localparam integer E_OFFSET = 9;                       // scale_offset (frozen)
    localparam integer E_MAX    = 15;                      // e_b_max (frozen)
    localparam integer NSAMP    = 6;                       // cmfb_frame_samples_subband
    localparam integer QBITS    = 16;                      // Q16 dither fraction bits
    localparam integer ACC_W    = INPUT_BITS + (E_MAX - E_OFFSET + QBITS) + 1; // 48
    localparam integer SH_W     = 5;                       // shift 7..22
    localparam [31:0]  PMAX     = (32'd1 << (PCM_BITS-1)) - 32'd1; // 32767
    localparam [31:0]  PMIN_MAG = (32'd1 << (PCM_BITS-1));         // 32768
    localparam [ACC_W-1:0] HALF = ({{(ACC_W-1){1'b0}}, 1'b1} << (QBITS-1)); // 0.5 LSB

    localparam [2:0] S_LOAD = 3'd0, S_PEAK = 3'd1, S_EXP = 3'd2,
                     S_QA   = 3'd3, S_DRAIN = 3'd4;

    reg [2:0] st;
    reg signed [INPUT_BITS-1:0] x [0:NSAMP-1];
    reg [2:0] cnt;
    reg [INPUT_BITS-1:0] peak_r;      // unsigned magnitude, max 2^24 fits 25 bits
    reg [3:0] e_r;
    reg [2:0] n;
    reg [ACC_W-1:0] acc_r;
    reg qb_v;
    reg [2:0] qcnt;
    integer i, k;

    // |x| as unsigned magnitude. For x = -2^24 the two's-complement negation
    // wraps to 2^24, which is the CORRECT unsigned magnitude in INPUT_BITS bits.
    function automatic [INPUT_BITS-1:0] mag(input signed [INPUT_BITS-1:0] v);
        reg [INPUT_BITS-1:0] u;
        begin
            u   = v;
            mag = u[INPUT_BITS-1] ? (~u + {{(INPUT_BITS-1){1'b0}}, 1'b1}) : u;
        end
    endfunction

    // Normative exponent rule: ascending loop keeping the LAST passing e,
    // exactly mirroring band0_bfp.select_exponent(). Thresholds are the
    // constants T(e) = (32767 << 9) >> e, monotonically decreasing.
    function automatic [3:0] sel_exp(input [INPUT_BITS-1:0] p);
        reg [3:0] best;
        reg [INPUT_BITS-1:0] thr;
        integer e;
        begin
            best = 4'd0;
            for (e = 0; e <= E_MAX; e = e + 1) begin
                thr = (PMAX << E_OFFSET) >> e;   // 16776704 >> e, fits INPUT_BITS
                if (p <= thr) best = e[3:0];
            end
            sel_exp = best;
        end
    endfunction

    // ---- peak detect (combinational over the 6 captured samples) -------------
    reg [INPUT_BITS-1:0] pk;
    always @* begin
        pk = mag(x[0]);
        for (i = 1; i < NSAMP; i = i + 1)
            if (mag(x[i]) > pk) pk = mag(x[i]);
    end

    // ---- PRNG instance / zero-dither tie-off ----------------------------------
    wire signed [16:0] tpdf_i;
    wire tpdf_v;
    wire pair_stb = (st == S_EXP) || ((st == S_QA) && (n < 3'(NSAMP-1)));

    generate
        if (DITHER_EN != 0) begin : g_dith
            tpdf_prng u_prng (
                .clk            (clk),
                .rst_n          (rst_n),
                .init_start     (init_start),
                .init_stream_id (init_stream_id),
                .init_done      (prng_ready),
                .busy           (),
                .draw_stb       (1'b0),
                .pair_stb       (pair_stb),
                .tpdf_q16       (tpdf_i),
                .tpdf_valid     (tpdf_v),
                .state_o        (prng_state_o)
            );
        end else begin : g_nodith
            assign tpdf_i       = 17'sd0;
            assign tpdf_v       = 1'b1;
            assign prng_ready   = 1'b1;
            assign prng_state_o = 32'd0;
        end
    endgenerate

    // ---- QA stage: exact Q16 scaling + dither (no intermediate rounding) -----
    wire [SH_W-1:0]    sh       = {1'b0, e_r} + 5'(E_OFFSET == 9 ? 7 : 0); // e_b + 7
    wire [ACC_W-1:0]   xs       = {{(ACC_W-INPUT_BITS){x[n][INPUT_BITS-1]}}, x[n]};
    wire [ACC_W-1:0]   tpdf_ext = {{(ACC_W-17){tpdf_i[16]}}, tpdf_i};
    wire [ACC_W-1:0]   acc_comb = (xs << sh) + tpdf_ext;

    // ---- QB stage: round half-away-from-zero + clamp [-32768, +32767] --------
    wire               neg     = acc_r[ACC_W-1];
    wire [ACC_W-1:0]   mag_acc = neg ? (~acc_r + {{(ACC_W-1){1'b0}}, 1'b1}) : acc_r;
    wire [ACC_W-1:0]   rnd_f   = (mag_acc + HALF) >> QBITS;   // floor(|v| + 0.5)
    wire [31:0]        rnd     = rnd_f[31:0];
    wire [PCM_BITS-1:0] q_pos  = (rnd > PMAX)     ? PMAX[PCM_BITS-1:0]
                                                  : rnd[PCM_BITS-1:0];
    wire [PCM_BITS-1:0] q_neg  = (rnd > PMIN_MAG) ? {1'b1, {(PCM_BITS-1){1'b0}}}
                                                  : (~rnd[PCM_BITS-1:0]
                                                     + {{(PCM_BITS-1){1'b0}}, 1'b1});
    wire [PCM_BITS-1:0] q_comb = neg ? q_neg : q_pos;

    assign in_ready = (st == S_LOAD) && prng_ready;
    assign eb_o     = e_r;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_LOAD; cnt <= 3'd0; peak_r <= {INPUT_BITS{1'b0}};
            e_r <= 4'd0; n <= 3'd0; acc_r <= {ACC_W{1'b0}};
            qb_v <= 1'b0; qcnt <= 3'd0;
            out_valid <= 1'b0; out_data <= {PCM_BITS{1'b0}}; out_last <= 1'b0;
            eb_valid <= 1'b0;
            for (k = 0; k < NSAMP; k = k + 1) x[k] <= {INPUT_BITS{1'b0}};
        end else begin
            out_valid <= 1'b0;
            out_last  <= 1'b0;
            eb_valid  <= (st == S_EXP);          // registered pulse, cycle after S_EXP

            if (qb_v) begin                      // QB: emit rounded/clamped sample
                out_data  <= q_comb;
                out_valid <= 1'b1;
                out_last  <= (qcnt == 3'(NSAMP-1));
                qcnt      <= (qcnt == 3'(NSAMP-1)) ? 3'd0 : qcnt + 3'd1;
            end
            qb_v <= (st == S_QA);

            case (st)
                S_LOAD: begin
                    if (in_valid && in_ready) begin
                        x[cnt] <= in_data;
                        if (cnt == 3'(NSAMP-1)) begin
                            cnt <= 3'd0; st <= S_PEAK;
                        end else begin
                            cnt <= cnt + 3'd1;
                        end
                    end
                end
                S_PEAK: begin
                    peak_r <= pk; st <= S_EXP;
                end
                S_EXP: begin
                    e_r <= sel_exp(peak_r);      // pair_stb high this cycle -> tpdf0 next
                    n   <= 3'd0; st <= S_QA;
                end
                S_QA: begin
                    acc_r <= acc_comb;           // tpdf for sample n valid this cycle
                    if (n == 3'(NSAMP-1)) st <= S_DRAIN;
                    else n <= n + 3'd1;
                end
                S_DRAIN: st <= S_LOAD;           // QB drains acc5 this cycle
                default: st <= S_LOAD;
            endcase
        end
    end

    // synthesis translate_off
    always @(posedge clk) begin
        if (rst_n && (DITHER_EN != 0) && (st == S_QA) && !tpdf_v)
            $fatal(1, "band0_bfp_enc: TPDF starvation (PRNG not keeping up)");
    end
    // synthesis translate_on

endmodule
`default_nettype wire
