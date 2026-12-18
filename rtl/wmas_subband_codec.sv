// =============================================================================
// rtl/wmas_subband_codec.sv — WMAS M2 Mode 0 DL end-to-end single-stereo-pair
// subband codec wrapper (NEW file; instantiates frozen rtl/*.sv blocks as-is,
// edits none of them; touches no spec/params/freeze/reference layer).
//
// Two modules:
//   wmas_subband_enc : 24-bit (L,R) -> M/S -> CMFB analysis -> Band0 BFP +
//                      Bands1-2 ADPCM (10/6/3/2) -> codec_pack_tx (384-bit DL).
//   wmas_subband_dec : codec_unpack_rx -> Band0 BFP dec + Bands1-2 ADPCM dec
//                      (D5/CRC gated) -> CMFB synthesis -> inverse M/S ->
//                      safety_limiter_clip (L & R), |L|,|R| <= 2^22 guaranteed.
//
// All interface adaptations are flagged ASSUMPTION in each module header and in
// tb/test_subband_codec_rtl.py. Conventions: Icarus -g2012, `default_nettype none,
// synchronous active-low rst_n, no unpacked-array localparams.
// =============================================================================

// =============================================================================
// wmas_subband_enc — Mode 0 DL single-stereo-pair subband ENCODER wrapper.
// Integrates the frozen rtl/*.sv blocks (instantiated as-is, no edits):
//   24-bit (L,R) -> ms_forward_25bit -> cmfb_analysis (M & S)
//     -> band0_bfp_enc (M id=0, S id=4) + adpcm_enc (Bands1-2 M/S, 10/6/3/2)
//     -> codec_pack_tx (384-bit Mode 0 DL block, +42 SR-2 pad optional).
//
// ASSUMPTION A-ENC-FRAME: cmfb_analysis takes a frame-parallel 24x25s bus, so
//   24 streaming (L,R) pairs are accumulated (ms_forward per sample) into M/S
//   frame registers before one analysis launch per channel. i_valid is accepted
//   only while o_in_ready (one frame in flight); o_in_ready drops during compute.
// ASSUMPTION A-ENC-ANCHOR: the 14-bit log-Delta header anchor is computed here as
//   the nearest-in-value LUT index of each stream's current Q25.10 Delta (frozen
//   codec_pack.anchor_lut/anchor_quantize), canonical order MidB1,SideB1,MidB2,
//   SideB2 with widths [4,4,3,3] MSB-first. At every C3 boundary (frame_idx%100==0)
//   the encoder re-anchors its OWN adpcm_enc state to LUT[idx] so encoder and
//   decoder anchor identically. i_anchor_ovr/i_anchor_val provides a pass-in
//   override (used verbatim in the header and at C3). Between C3 boundaries the
//   field is informational (decoder consumes it only on relock/C3).
// ASSUMPTION A-ENC-STREAMS: TPDF stream_id = 4*ch+band (C §5.1): Band0 M=0,S=4;
//   Band1 M=1,S=5; Band2 M=2,S=6. Band3 (ids 3,7) unused in Mode 0 (0 bits).
//   PRNGs auto-init once after reset and free-run; C3 never reseeds them.
// Latency (24th-pair accept -> o_tx_last): measured in tb/test_subband_codec_rtl.py
//   (~848 clk ~= 8.83 us @96MHz << 20 us M2-LAT-1 encode gate; analytical).
// Sync active-low reset. Icarus -g2012, default_nettype none, no unpacked-array
//   localparams.
// =============================================================================
`default_nettype none
module wmas_subband_enc (
    input  wire               clk,
    input  wire               rst_n,
    // streaming 24-bit stereo PCM input (one pair/clk while o_in_ready)
    input  wire               i_valid,
    input  wire signed [23:0] i_l,
    input  wire signed [23:0] i_r,
    output wire               o_in_ready,
    // frame options (sampled at first accepted pair)
    input  wire               i_pad42,        // 1: append 42 SR-2 zero pad bits
    input  wire               i_anchor_ovr,   // 1: use i_anchor_val pass-in
    input  wire        [13:0] i_anchor_val,   // pass-in anchor (when i_anchor_ovr)
    // serial TX (codec_pack_tx)
    output wire               o_tx_busy,
    output wire               o_tx_bit,
    output wire               o_tx_bit_valid,
    output wire        [8:0]  o_tx_bit_idx,
    output wire               o_tx_last,
    // status
    output wire               o_busy,
    output reg                o_frame_done,   // 1-clk pulse at o_tx_last
    output wire        [6:0]  o_frame_idx,    // 0..99 ; C3 when ==0
    output wire        [13:0] o_anchor_dbg
);

    // ---- Frozen log2-uniform Delta anchor LUT (reference/wmas_ref/codec_pack.py
    //      anchor_lut(), ECO v6.3-rev1.15). sel: 0=MidB1(B10,w4) 1=SideB1(B6,w4)
    //      2=MidB2(B3,w3) 3=SideB2(B2,w3). Values are Q25.10 Delta integers.
    function automatic [34:0] lut_val(input [1:0] sel, input [3:0] a);
        begin
            case ({sel, a})
                6'd0:  lut_val = 35'd1024;
                6'd1:  lut_val = 35'd2048;
                6'd2:  lut_val = 35'd4096;
                6'd3:  lut_val = 35'd8192;
                6'd4:  lut_val = 35'd16384;
                6'd5:  lut_val = 35'd32768;
                6'd6:  lut_val = 35'd65536;
                6'd7:  lut_val = 35'd131072;
                6'd8:  lut_val = 35'd262144;
                6'd9:  lut_val = 35'd524288;
                6'd10: lut_val = 35'd1048576;
                6'd11: lut_val = 35'd2097152;
                6'd12: lut_val = 35'd4194304;
                6'd13: lut_val = 35'd8388608;
                6'd14: lut_val = 35'd16777216;
                6'd15: lut_val = 35'd33554432;
                6'd16: lut_val = 35'd1024;
                6'd17: lut_val = 35'd2464;
                6'd18: lut_val = 35'd5928;
                6'd19: lut_val = 35'd14263;
                6'd20: lut_val = 35'd34318;
                6'd21: lut_val = 35'd82570;
                6'd22: lut_val = 35'd198668;
                6'd23: lut_val = 35'd478005;
                6'd24: lut_val = 35'd1150104;
                6'd25: lut_val = 35'd2767209;
                6'd26: lut_val = 35'd6658043;
                6'd27: lut_val = 35'd16019584;
                6'd28: lut_val = 35'd38543921;
                6'd29: lut_val = 35'd92738604;
                6'd30: lut_val = 35'd223133724;
                6'd31: lut_val = 35'd536870912;
                6'd32: lut_val = 35'd1024;
                6'd33: lut_val = 35'd9045;
                6'd34: lut_val = 35'd79889;
                6'd35: lut_val = 35'd705639;
                6'd36: lut_val = 35'd6232712;
                6'd37: lut_val = 35'd55051774;
                6'd38: lut_val = 35'd486256690;
                6'd39: lut_val = 35'd4294967296;
                6'd48: lut_val = 35'd1024;
                6'd49: lut_val = 35'd9986;
                6'd50: lut_val = 35'd97386;
                6'd51: lut_val = 35'd949720;
                6'd52: lut_val = 35'd9261774;
                6'd53: lut_val = 35'd90321833;
                6'd54: lut_val = 35'd880828381;
                6'd55: lut_val = 35'd8589934592;
                default: lut_val = 35'd1024;
            endcase
        end
    endfunction

    // Nearest-in-value anchor index (mirrors codec_pack.anchor_quantize: first
    // index wins ties). ASSUMPTION A-ENC-ANCHOR: encoder-side selection rule.
    function automatic [3:0] anchor_idx(input [1:0] sel, input [34:0] d);
        reg [34:0] best_diff, diff, lv;
        reg [3:0] best;
        integer a, n;
        begin
            n = (sel < 2'd2) ? 15 : 7;
            best = 4'd0; best_diff = 35'h7FFFFFFFF;
            for (a = 0; a <= n; a = a + 1) begin
                lv = lut_val(sel, a[3:0]);
                diff = (lv > d) ? (lv - d) : (d - lv);
                if (diff < best_diff) begin best_diff = diff; best = a[3:0]; end
            end
            anchor_idx = best;
        end
    endfunction

    // ---- FSM states ----------------------------------------------------------
    localparam [3:0] E_INITP=4'd0, E_INITW=4'd1, E_LOAD=4'd2, E_WAITMS=4'd3,
                     E_ANAGO=4'd4, E_ANAW=4'd5, E_C3=4'd6, E_B0=4'd7,
                     E_ADP=4'd8, E_ADW=4'd9, E_PACK=4'd10, E_TX=4'd11, E_DONE=4'd12;
    reg [3:0] st;
    reg       busy_r;
    reg [6:0] fidx;
    reg       pad_r, ovr_r;
    reg [13:0] anchor_ovr_r;
    reg [13:0] anchor_r;
    assign o_busy      = busy_r;
    assign o_frame_idx = fidx;
    assign o_anchor_dbg= anchor_r;
    assign o_in_ready  = (st == E_LOAD);

    // ---- M/S forward transform + frame accumulation --------------------------
    wire        ms_ov;
    wire signed [24:0] ms_m, ms_s;
    reg  [4:0]  acnt, wcnt;
    reg  [599:0] m_frame, s_frame;
    wire        ms_iv = i_valid && (st == E_LOAD);
    ms_forward_25bit u_ms (
        .clk(clk), .rst_n(rst_n), .i_valid(ms_iv), .i_l(i_l), .i_r(i_r),
        .o_valid(ms_ov), .o_m(ms_m), .o_s(ms_s));

    // ---- CMFB analysis (M & S, parallel) -------------------------------------
    reg         ana_iv;
    wire        ana_m_ov, ana_s_ov, ana_m_busy, ana_s_busy;
    wire [599:0] ana_m_sb, ana_s_sb;
    reg  [599:0] sbm, sbs;
    cmfb_analysis u_ana_m (.clk(clk), .rst_n(rst_n), .i_valid(ana_iv),
        .i_x_flat(m_frame), .o_valid(ana_m_ov), .o_busy(ana_m_busy), .o_sb_flat(ana_m_sb));
    cmfb_analysis u_ana_s (.clk(clk), .rst_n(rst_n), .i_valid(ana_iv),
        .i_x_flat(s_frame), .o_valid(ana_s_ov), .o_busy(ana_s_busy), .o_sb_flat(ana_s_sb));

    // ---- Band 0 BFP encoders (M id=0, S id=4) --------------------------------
    reg         b0_init;
    wire        b0m_prng_rdy, b0s_prng_rdy, b0m_in_rdy, b0s_in_rdy;
    wire        b0m_ov, b0s_ov, b0m_last, b0s_last;
    wire [3:0]  b0m_eb, b0s_eb;
    wire signed [15:0] b0m_q, b0s_q;
    reg  [95:0] b0m_qr, b0s_qr;
    reg  [3:0]  b0m_er, b0s_er;
    reg  [2:0]  b0j, b0mc, b0sc;
    reg         b0m_done, b0s_done;
    wire        b0_iv_w = (st == E_B0) && (b0j < 3'd6) && b0m_in_rdy && b0s_in_rdy;
    wire signed [24:0] b0_in_m = sbm[25*b0j +: 25];
    wire signed [24:0] b0_in_s = sbs[25*b0j +: 25];
    band0_bfp_enc #(.DITHER_EN(1), .INPUT_BITS(25), .PCM_BITS(16)) u_b0m (
        .clk(clk), .rst_n(rst_n), .init_start(b0_init), .init_stream_id(32'd0),
        .prng_ready(b0m_prng_rdy), .in_valid(b0_iv_w), .in_ready(b0m_in_rdy), .in_data(b0_in_m),
        .eb_valid(), .eb_o(b0m_eb), .out_valid(b0m_ov), .out_data(b0m_q),
        .out_last(b0m_last), .prng_state_o());
    band0_bfp_enc #(.DITHER_EN(1), .INPUT_BITS(25), .PCM_BITS(16)) u_b0s (
        .clk(clk), .rst_n(rst_n), .init_start(b0_init), .init_stream_id(32'd4),
        .prng_ready(b0s_prng_rdy), .in_valid(b0_iv_w), .in_ready(b0s_in_rdy), .in_data(b0_in_s),
        .eb_valid(), .eb_o(b0s_eb), .out_valid(b0s_ov), .out_data(b0s_q),
        .out_last(b0s_last), .prng_state_o());

    // ---- ADPCM encoders Bands 1-2 M/S (10/6/3/2), internal TPDF --------------
    reg         ad_iv, ad_init, ad_relock, ad_aval;
    wire [34:0] ad_delta_m1, ad_delta_s1, ad_delta_m2, ad_delta_s2;
    wire        am1_busy, as1_busy, am2_busy, as2_busy;
    wire        am1_prng_rdy, as1_prng_rdy, am2_prng_rdy, as2_prng_rdy;
    wire        am1_ov, as1_ov, am2_ov, as2_ov;
    wire signed [10:0] am1_q; wire signed [6:0] as1_q;
    wire signed [3:0]  am2_q; wire signed [2:0] as2_q;
    reg  [59:0] am1_qr; reg [35:0] as1_qr; reg [17:0] am2_qr; reg [11:0] as2_qr;
    reg  [2:0]  adj;
    wire signed [24:0] ad_x_m1 = sbm[25*(6*1+adj) +: 25];
    wire signed [24:0] ad_x_s1 = sbs[25*(6*1+adj) +: 25];
    wire signed [24:0] ad_x_m2 = sbm[25*(6*2+adj) +: 25];
    wire signed [24:0] ad_x_s2 = sbs[25*(6*2+adj) +: 25];
    wire [34:0] anc_m1 = lut_val(2'd0, anchor_r[13:10]);
    wire [34:0] anc_s1 = lut_val(2'd1, anchor_r[9:6]);
    wire [34:0] anc_m2 = lut_val(2'd2, {1'b0, anchor_r[5:3]});
    wire [34:0] anc_s2 = lut_val(2'd3, {1'b0, anchor_r[2:0]});
    adpcm_enc #(.BITS(10), .EXT_TPDF(0), .X_BITS(25)) u_am1 (
        .clk(clk), .rst_n(rst_n), .init_start(ad_init), .init_stream_id(32'd1),
        .prng_ready(am1_prng_rdy), .prng_state_o(), .i_tpdf_q16(17'sd0),
        .i_valid(ad_iv), .i_x(ad_x_m1), .o_busy(am1_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_m1),
        .o_valid(am1_ov), .o_q(am1_q), .o_shat(), .o_a1(), .o_a2(),
        .o_delta(ad_delta_m1), .o_s1(), .o_s2(), .o_prev_q());
    adpcm_enc #(.BITS(6), .EXT_TPDF(0), .X_BITS(25)) u_as1 (
        .clk(clk), .rst_n(rst_n), .init_start(ad_init), .init_stream_id(32'd5),
        .prng_ready(as1_prng_rdy), .prng_state_o(), .i_tpdf_q16(17'sd0),
        .i_valid(ad_iv), .i_x(ad_x_s1), .o_busy(as1_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_s1),
        .o_valid(as1_ov), .o_q(as1_q), .o_shat(), .o_a1(), .o_a2(),
        .o_delta(ad_delta_s1), .o_s1(), .o_s2(), .o_prev_q());
    adpcm_enc #(.BITS(3), .EXT_TPDF(0), .X_BITS(25)) u_am2 (
        .clk(clk), .rst_n(rst_n), .init_start(ad_init), .init_stream_id(32'd2),
        .prng_ready(am2_prng_rdy), .prng_state_o(), .i_tpdf_q16(17'sd0),
        .i_valid(ad_iv), .i_x(ad_x_m2), .o_busy(am2_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_m2),
        .o_valid(am2_ov), .o_q(am2_q), .o_shat(), .o_a1(), .o_a2(),
        .o_delta(ad_delta_m2), .o_s1(), .o_s2(), .o_prev_q());
    adpcm_enc #(.BITS(2), .EXT_TPDF(0), .X_BITS(25)) u_as2 (
        .clk(clk), .rst_n(rst_n), .init_start(ad_init), .init_stream_id(32'd6),
        .prng_ready(as2_prng_rdy), .prng_state_o(), .i_tpdf_q16(17'sd0),
        .i_valid(ad_iv), .i_x(ad_x_s2), .o_busy(as2_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_s2),
        .o_valid(as2_ov), .o_q(as2_q), .o_shat(), .o_a1(), .o_a2(),
        .o_delta(ad_delta_s2), .o_s1(), .o_s2(), .o_prev_q());
    wire ad_all_idle = !am1_busy && !as1_busy && !am2_busy && !as2_busy;

    // ---- packetizer ----------------------------------------------------------
    reg pack_iv;
    codec_pack_tx u_pack (
        .clk(clk), .rst_n(rst_n), .i_start(pack_iv), .i_pad42(pad_r),
        .i_mode_id(4'd0), .i_anchor_val(anchor_r),
        .i_b0_mid_e(b0m_er), .i_b0_mid_q(b0m_qr),
        .i_b0_side_e(b0s_er), .i_b0_side_q(b0s_qr),
        .i_b1_mid_q(am1_qr), .i_b1_side_q(as1_qr),
        .i_b2_mid_q(am2_qr), .i_b2_side_q(as2_qr),
        .o_busy(o_tx_busy), .o_bit(o_tx_bit), .o_bit_valid(o_tx_bit_valid),
        .o_bit_idx(o_tx_bit_idx), .o_last(o_tx_last));

    // ---- anchor computation (combinational over current D) -------------------
    wire [3:0] ai_m1 = anchor_idx(2'd0, ad_delta_m1);
    wire [3:0] ai_s1 = anchor_idx(2'd1, ad_delta_s1);
    wire [3:0] ai_m2 = anchor_idx(2'd2, ad_delta_m2);
    wire [3:0] ai_s2 = anchor_idx(2'd3, ad_delta_s2);
    wire [13:0] anchor_calc = {ai_m1, ai_s1, ai_m2[2:0], ai_s2[2:0]};

    // ---- per-stream output capture -------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            b0m_qr<=96'd0; b0s_qr<=96'd0; b0m_er<=4'd0; b0s_er<=4'd0;
            b0mc<=3'd0; b0sc<=3'd0; b0m_done<=1'b0; b0s_done<=1'b0;
            am1_qr<=60'd0; as1_qr<=36'd0; am2_qr<=18'd0; as2_qr<=12'd0;
        end else begin
            if (st==E_C3) begin
                b0mc<=3'd0; b0sc<=3'd0; b0m_done<=1'b0; b0s_done<=1'b0;
                b0m_qr<=96'd0; b0s_qr<=96'd0;
                am1_qr<=60'd0; as1_qr<=36'd0; am2_qr<=18'd0; as2_qr<=12'd0;
            end
            if (b0m_ov) begin b0m_qr[16*b0mc +: 16] <= b0m_q; b0mc<=b0mc+3'd1; end
            if (b0s_ov) begin b0s_qr[16*b0sc +: 16] <= b0s_q; b0sc<=b0sc+3'd1; end
            if (b0m_last) begin b0m_er<=b0m_eb; b0m_done<=1'b1; end
            if (b0s_last) begin b0s_er<=b0s_eb; b0s_done<=1'b1; end
            if (am1_ov) am1_qr[10*adj +: 10] <= am1_q[9:0];
            if (as1_ov) as1_qr[6*adj  +: 6]  <= as1_q[5:0];
            if (am2_ov) am2_qr[3*adj  +: 3]  <= am2_q[2:0];
            if (as2_ov) as2_qr[2*adj  +: 2]  <= as2_q[1:0];
        end
    end

    // ---- main FSM ------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            st<=E_INITP; busy_r<=1'b0; fidx<=7'd0; pad_r<=1'b0; ovr_r<=1'b0;
            anchor_ovr_r<=14'd0; anchor_r<=14'd0; acnt<=5'd0; wcnt<=5'd0;
            m_frame<=600'd0; s_frame<=600'd0; sbm<=600'd0; sbs<=600'd0;
            ana_iv<=1'b0; b0_init<=1'b0; b0j<=3'd0;
            ad_iv<=1'b0; ad_init<=1'b0; ad_relock<=1'b0; ad_aval<=1'b0; adj<=3'd0;
            pack_iv<=1'b0; o_frame_done<=1'b0;
        end else begin
            o_frame_done <= 1'b0;
            ana_iv<=1'b0; b0_init<=1'b0; ad_iv<=1'b0; ad_init<=1'b0;
            ad_relock<=1'b0; ad_aval<=1'b0; pack_iv<=1'b0;
            // M/S frame accumulation writes (ms_forward 1-clk pipeline)
            if (ms_ov) begin
                m_frame[25*wcnt +: 25] <= ms_m;
                s_frame[25*wcnt +: 25] <= ms_s;
                wcnt <= wcnt + 5'd1;
            end
            case (st)
                E_INITP: begin b0_init<=1'b1; ad_init<=1'b1; st<=E_INITW; end
                E_INITW: if (b0m_prng_rdy && b0s_prng_rdy && am1_prng_rdy && as1_prng_rdy && am2_prng_rdy && as2_prng_rdy && ad_all_idle) st<=E_LOAD;
                E_LOAD: begin
                    if (ms_iv) begin
                        if (acnt==5'd0) begin
                            busy_r<=1'b1; pad_r<=i_pad42; ovr_r<=i_anchor_ovr;
                            anchor_ovr_r<=i_anchor_val; acnt<=5'd1; wcnt<=5'd0;
                        end else acnt<=acnt+5'd1;
                        if (acnt==5'd23) st<=E_WAITMS;
                    end
                end
                E_WAITMS: if (wcnt==5'd24) st<=E_ANAGO;
                E_ANAGO: begin ana_iv<=1'b1; st<=E_ANAW; end
                E_ANAW: begin
                    if (ana_m_ov && ana_s_ov) begin
                        sbm<=ana_m_sb; sbs<=ana_s_sb;
                        anchor_r <= ovr_r ? anchor_ovr_r : anchor_calc;
                        st<=E_C3;
                    end
                end
                E_C3: begin
                    if (fidx==7'd0) begin           // C3 synchronized reset
                        ad_relock<=1'b1; ad_aval<=1'b1;
                    end
                    b0j<=3'd0; adj<=3'd0; st<=E_B0;
                end
                E_B0: begin
                    if (b0j<3'd6 && b0m_in_rdy && b0s_in_rdy) begin
                        b0j<=b0j+3'd1;
                    end
                    if (b0m_done && b0s_done) st<=E_ADP;
                end
                E_ADP: begin
                    if (adj<3'd6) begin ad_iv<=1'b1; st<=E_ADW; end
                    else st<=E_PACK;
                end
                E_ADW: begin
                    if (!ad_iv && ad_all_idle) begin
                        adj<=adj+3'd1; st<=E_ADP;
                    end
                end
                E_PACK: begin pack_iv<=1'b1; st<=E_TX; end
                E_TX: if (o_tx_last) st<=E_DONE;
                E_DONE: begin
                    o_frame_done<=1'b1; busy_r<=1'b0;
                    fidx <= (fidx==7'd99) ? 7'd0 : fidx+7'd1;
                    acnt<=5'd0; wcnt<=5'd0; st<=E_LOAD;
                end
                default: st<=E_INITP;
            endcase
        end
    end
endmodule
`default_nettype wire

// =============================================================================
// wmas_subband_dec — Mode 0 DL single-stereo-pair subband DECODER wrapper.
// Integrates the frozen rtl/*.sv blocks (instantiated as-is, no edits):
//   codec_unpack_rx -> band0_bfp_dec (M & S) + adpcm_dec (Bands1-2 M/S, gated by
//   o_b*_en / o_frame_ok) -> cmfb_synthesis (M & S) -> ms_inverse_25bit
//   -> safety_limiter_clip (L & R).
//
// ASSUMPTION A-DEC-B0: band0_bfp_dec emits 31-bit Q25.6; converted to the 25-bit
//   integer cmfb_synthesis domain with one GAP-1 RH_A(raw/64) rounding + sat25.
// ASSUMPTION A-DEC-SHAT: adpcm_dec o_shat is 32-bit; saturated to the 25-bit
//   subband domain (sat25) before cmfb_synthesis. ADPCM state itself stays 32-bit
//   and decoder-identical to the encoder (no lock impact).
// ASSUMPTION A-DEC-GATE: D5 gating uses codec_unpack_rx o_b*_en directly. A muted
//   band outputs zero and its adpcm_dec is NOT stepped (state frozen); sync is
//   restored at the next C3 boundary (C §9). Band 0 failure (o_b0_en=0) invokes
//   the fallback below and mutes all upper bands (o_b*_en already deasserted).
// ASSUMPTION A-DEC-PLC: full tiered PLC + micro-fade (C §10) is out of scope here.
//   Default Band 0 fallback = hold last valid decoded Band 0 frame (zero until the
//   first valid frame). Optional hook: when o_plc_req pulses, an external plc_band0
//   may drive i_plc_valid + i_plc_b0_mid/side (6x25s integer) during the frame's
//   Band 0 phase to supply concealed samples instead of the hold fallback.
// ASSUMPTION A-DEC-ANCHOR: C3 (frame_idx%100==0) and relock-after-loss anchor the
//   adpcm_dec Delta from the header log-Delta LUT. The anchor source is the current
//   header when o_frame_ok, else the last good header (held). On a C3 frame whose
//   header CRC failed the state reset still executes, anchoring from the held
//   anchor; bit-exact realignment is guaranteed at the next valid-header C3.
// ASSUMPTION A-DEC-FRAME: enc/dec frame counters start aligned at reset and advance
//   one per frame slot (a bad/lost frame still occupies a slot). In-system the TDD
//   DL frame counter provides this alignment.
// Latency (last RX bit -> o_valid): measured in tb (~1130 clk ~= 11.77 us @96MHz
//   << 35 us M2-LAT-1 decode gate; analytical). Sync active-low reset, Icarus -g2012.
// =============================================================================
`default_nettype none
module wmas_subband_dec (
    input  wire               clk,
    input  wire               rst_n,
    // serial RX (codec_unpack_rx)
    input  wire               i_rx_start,
    input  wire               i_rx_pad42,
    input  wire               i_rx_bit,
    input  wire               i_rx_bit_valid,
    input  wire        [7:0]  i_q1,          // D5 confidence Q0.8
    input  wire        [7:0]  i_q2,
    input  wire        [7:0]  i_q3,
    output wire               o_rx_busy,
    output wire               o_rx_valid,
    output wire        [4:0]  o_crc_ok,
    output wire               o_frame_ok,
    output wire               o_b0_en,
    output wire               o_b1_en,
    output wire               o_b2_en,
    output wire               o_b3_en,
    // optional external Band 0 PLC hook (6x25s integer subband frames)
    input  wire               i_plc_valid,
    input  wire        [149:0] i_plc_b0_mid,
    input  wire        [149:0] i_plc_b0_side,
    output reg                o_plc_req,
    // decoded 24-sample stereo PCM frame
    output reg                o_valid,
    output wire        [575:0] o_l_flat,      // 24 x 24s, sample n at [24*n+:24]
    output wire        [575:0] o_r_flat,
    output wire               o_busy,
    output wire        [6:0]  o_frame_idx,
    output wire        [13:0] o_anchor_dbg
);

    // ---- Frozen log2-uniform Delta anchor LUT (same table as encoder) ---------
    function automatic [34:0] lut_val(input [1:0] sel, input [3:0] a);
        begin
            case ({sel, a})
                6'd0:  lut_val = 35'd1024;
                6'd1:  lut_val = 35'd2048;
                6'd2:  lut_val = 35'd4096;
                6'd3:  lut_val = 35'd8192;
                6'd4:  lut_val = 35'd16384;
                6'd5:  lut_val = 35'd32768;
                6'd6:  lut_val = 35'd65536;
                6'd7:  lut_val = 35'd131072;
                6'd8:  lut_val = 35'd262144;
                6'd9:  lut_val = 35'd524288;
                6'd10: lut_val = 35'd1048576;
                6'd11: lut_val = 35'd2097152;
                6'd12: lut_val = 35'd4194304;
                6'd13: lut_val = 35'd8388608;
                6'd14: lut_val = 35'd16777216;
                6'd15: lut_val = 35'd33554432;
                6'd16: lut_val = 35'd1024;
                6'd17: lut_val = 35'd2464;
                6'd18: lut_val = 35'd5928;
                6'd19: lut_val = 35'd14263;
                6'd20: lut_val = 35'd34318;
                6'd21: lut_val = 35'd82570;
                6'd22: lut_val = 35'd198668;
                6'd23: lut_val = 35'd478005;
                6'd24: lut_val = 35'd1150104;
                6'd25: lut_val = 35'd2767209;
                6'd26: lut_val = 35'd6658043;
                6'd27: lut_val = 35'd16019584;
                6'd28: lut_val = 35'd38543921;
                6'd29: lut_val = 35'd92738604;
                6'd30: lut_val = 35'd223133724;
                6'd31: lut_val = 35'd536870912;
                6'd32: lut_val = 35'd1024;
                6'd33: lut_val = 35'd9045;
                6'd34: lut_val = 35'd79889;
                6'd35: lut_val = 35'd705639;
                6'd36: lut_val = 35'd6232712;
                6'd37: lut_val = 35'd55051774;
                6'd38: lut_val = 35'd486256690;
                6'd39: lut_val = 35'd4294967296;
                6'd48: lut_val = 35'd1024;
                6'd49: lut_val = 35'd9986;
                6'd50: lut_val = 35'd97386;
                6'd51: lut_val = 35'd949720;
                6'd52: lut_val = 35'd9261774;
                6'd53: lut_val = 35'd90321833;
                6'd54: lut_val = 35'd880828381;
                6'd55: lut_val = 35'd8589934592;
                default: lut_val = 35'd1024;
            endcase
        end
    endfunction

    // Saturate a signed value to the 25-bit two's-complement subband domain.
    function automatic signed [24:0] sat25(input signed [31:0] v);
        begin
            if (v > 32'sd16777215)       sat25 = 25'sh0FFFFFF;   //  2^24 - 1
            else if (v < -32'sd16777216) sat25 = 25'sh1000000;   // -2^24
            else                         sat25 = v[24:0];
        end
    endfunction

    // ASSUMPTION A-DEC-B0: band0_bfp_dec emits 31-bit Q25.6 (raw = x*64).
    // cmfb_synthesis wants a 25-bit integer LSB. Convert with a single GAP-1
    // round half-away-from-zero (RH_A(raw/64)) then saturate to 25-bit.
    // Exact (no rounding) for e_b <= 9; <= 0.5 LSB error for e_b > 9.
    function automatic signed [24:0] bfp_int(input signed [30:0] raw);
        reg signed [31:0] vs, mag, rnd, q;
        begin
            vs  = {{1{raw[30]}}, raw};
            mag = (vs < 0) ? -vs : vs;
            rnd = (mag + 32'sd32) >>> 6;          // floor((|raw| + 32) / 64)
            q   = (vs < 0) ? -rnd : rnd;
            bfp_int = sat25(q);
        end
    endfunction

    localparam [3:0] D_IDLE=4'd0, D_REL=4'd1, D_B0=4'd2, D_ADP=4'd3, D_ADW=4'd4,
                     D_SYNGO=4'd5, D_SYNW=4'd6, D_OUT=4'd7, D_DONE=4'd8;
    localparam [1:0] O_RDY=2'd0, O_MS=2'd1, O_LIM=2'd2, O_LIMW=2'd3;
    reg [3:0] st;
    reg [1:0] oph;
    reg       busy_r;
    reg [6:0] fidx;
    reg [9:0] lost_cnt;
    reg [13:0] anchor_hold, anchor_src_r;
    reg        b0_en_r, b1_en_r, b2_en_r, frame_ok_r;
    reg        relock_need;
    assign o_busy = busy_r;
    assign o_frame_idx = fidx;
    assign o_anchor_dbg = anchor_src_r;

    // ---- depacketizer --------------------------------------------------------
    wire        rx_ov;
    wire [3:0]  rx_mode;
    wire [13:0] rx_anchor;
    wire [3:0]  rx_b0m_e, rx_b0s_e;
    wire [95:0] rx_b0m_q, rx_b0s_q;
    wire [59:0] rx_b1m_q; wire [35:0] rx_b1s_q;
    wire [17:0] rx_b2m_q; wire [11:0] rx_b2s_q;
    codec_unpack_rx u_unpack (
        .clk(clk), .rst_n(rst_n), .i_start(i_rx_start), .i_pad42(i_rx_pad42),
        .i_bit(i_rx_bit), .i_bit_valid(i_rx_bit_valid),
        .i_q1(i_q1), .i_q2(i_q2), .i_q3(i_q3),
        .o_busy(o_rx_busy), .o_valid(rx_ov), .o_mode_id(rx_mode), .o_anchor_val(rx_anchor),
        .o_b0_mid_e(rx_b0m_e), .o_b0_mid_q(rx_b0m_q),
        .o_b0_side_e(rx_b0s_e), .o_b0_side_q(rx_b0s_q),
        .o_b1_mid_q(rx_b1m_q), .o_b1_side_q(rx_b1s_q),
        .o_b2_mid_q(rx_b2m_q), .o_b2_side_q(rx_b2s_q),
        .o_crc_ok(o_crc_ok), .o_frame_ok(o_frame_ok),
        .o_b0_en(o_b0_en), .o_b1_en(o_b1_en), .o_b2_en(o_b2_en), .o_b3_en(o_b3_en));
    assign o_rx_valid = rx_ov;

    // latched fields
    reg [3:0]  b0m_e_r, b0s_e_r;
    reg [95:0] b0m_q_r, b0s_q_r;
    reg [59:0] b1m_q_r; reg [35:0] b1s_q_r;
    reg [17:0] b2m_q_r; reg [11:0] b2s_q_r;

    // ---- Band 0 decoders -----------------------------------------------------
    reg         b0_iv;
    wire        b0m_ov, b0s_ov;
    wire [185:0] b0m_xhat, b0s_xhat;
    reg  [149:0] b0m_hold, b0s_hold;
    band0_bfp_dec u_b0m (.clk(clk), .rst_n(rst_n), .i_valid(b0_iv),
        .i_e_b(b0m_e_r), .i_q_flat(b0m_q_r), .o_valid(b0m_ov), .o_xhat_flat(b0m_xhat));
    band0_bfp_dec u_b0s (.clk(clk), .rst_n(rst_n), .i_valid(b0_iv),
        .i_e_b(b0s_e_r), .i_q_flat(b0s_q_r), .o_valid(b0s_ov), .o_xhat_flat(b0s_xhat));

    // ---- ADPCM decoders Bands 1-2 M/S ----------------------------------------
    reg         ad_iv, ad_relock, ad_aval;
    wire        dm1_ov, ds1_ov, dm2_ov, ds2_ov;
    wire        dm1_busy, ds1_busy, dm2_busy, ds2_busy;
    wire signed [31:0] dm1_sh, ds1_sh, dm2_sh, ds2_sh;
    reg  [2:0]  adj;
    wire [9:0] q_m1 = b1m_q_r[10*adj +: 10];
    wire [5:0] q_s1 = b1s_q_r[6*adj  +: 6];
    wire [2:0] q_m2 = b2m_q_r[3*adj  +: 3];
    wire [1:0] q_s2 = b2s_q_r[2*adj  +: 2];
    wire [34:0] anc_m1 = lut_val(2'd0, anchor_src_r[13:10]);
    wire [34:0] anc_s1 = lut_val(2'd1, anchor_src_r[9:6]);
    wire [34:0] anc_m2 = lut_val(2'd2, {1'b0, anchor_src_r[5:3]});
    wire [34:0] anc_s2 = lut_val(2'd3, {1'b0, anchor_src_r[2:0]});
    adpcm_dec #(.BITS(10)) u_dm1 (.clk(clk), .rst_n(rst_n),
        .i_valid(ad_iv && b1_en_r), .i_q({q_m1[9], q_m1}), .o_busy(dm1_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_m1),
        .o_valid(dm1_ov), .o_shat(dm1_sh), .o_a1(), .o_a2(), .o_delta(),
        .o_s1(), .o_s2(), .o_prev_q());
    adpcm_dec #(.BITS(6)) u_ds1 (.clk(clk), .rst_n(rst_n),
        .i_valid(ad_iv && b1_en_r), .i_q({q_s1[5], q_s1}), .o_busy(ds1_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_s1),
        .o_valid(ds1_ov), .o_shat(ds1_sh), .o_a1(), .o_a2(), .o_delta(),
        .o_s1(), .o_s2(), .o_prev_q());
    adpcm_dec #(.BITS(3)) u_dm2 (.clk(clk), .rst_n(rst_n),
        .i_valid(ad_iv && b2_en_r), .i_q({q_m2[2], q_m2}), .o_busy(dm2_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_m2),
        .o_valid(dm2_ov), .o_shat(dm2_sh), .o_a1(), .o_a2(), .o_delta(),
        .o_s1(), .o_s2(), .o_prev_q());
    adpcm_dec #(.BITS(2)) u_ds2 (.clk(clk), .rst_n(rst_n),
        .i_valid(ad_iv && b2_en_r), .i_q({q_s2[1], q_s2}), .o_busy(ds2_busy),
        .relock_reset(ad_relock), .anchor_valid(ad_aval), .anchor_delta_q10(anc_s2),
        .o_valid(ds2_ov), .o_shat(ds2_sh), .o_a1(), .o_a2(), .o_delta(),
        .o_s1(), .o_s2(), .o_prev_q());
    wire ad_all_idle = (!b1_en_r || (!dm1_busy && !ds1_busy)) &&
                       (!b2_en_r || (!dm2_busy && !ds2_busy));

    // ---- subband frame assembly + synthesis ----------------------------------
    reg  [599:0] sbm_dec, sbs_dec;
    reg          syn_iv;
    wire         syn_m_ov, syn_s_ov, syn_m_busy, syn_s_busy;
    wire [599:0] syn_m_x, syn_s_x;
    reg  [599:0] xm_r, xs_r;
    cmfb_synthesis u_syn_m (.clk(clk), .rst_n(rst_n), .i_valid(syn_iv),
        .i_sb_flat(sbm_dec), .o_valid(syn_m_ov), .o_busy(syn_m_busy), .o_x_flat(syn_m_x));
    cmfb_synthesis u_syn_s (.clk(clk), .rst_n(rst_n), .i_valid(syn_iv),
        .i_sb_flat(sbs_dec), .o_valid(syn_s_ov), .o_busy(syn_s_busy), .o_x_flat(syn_s_x));

    // ---- inverse M/S + safety limiters ---------------------------------------
    reg         msinv_iv, lim_iv;
    wire        msinv_ov, lim_l_rdy, lim_r_rdy, lim_l_ov, lim_r_ov;
    wire signed [23:0] msinv_l, msinv_r, lim_l_y, lim_r_y;
    reg  [4:0]  on_cnt;
    reg  [575:0] out_l_r, out_r_r;
    assign o_l_flat = out_l_r;
    assign o_r_flat = out_r_r;
    wire signed [24:0] om_hat = xm_r[25*on_cnt +: 25];
    wire signed [24:0] os_hat = xs_r[25*on_cnt +: 25];
    ms_inverse_25bit u_msinv (.clk(clk), .rst_n(rst_n), .i_valid(msinv_iv),
        .i_m_hat(om_hat), .i_s_hat(os_hat), .o_valid(msinv_ov),
        .o_l_hat(msinv_l), .o_r_hat(msinv_r),
        .o_l_sat(), .o_r_sat(), .o_l_half(), .o_r_half());
    safety_limiter_clip #(.W(24)) u_lim_l (.clk(clk), .rst_n(rst_n),
        .in_valid(lim_iv), .l_in(msinv_l), .in_ready(lim_l_rdy),
        .out_valid(lim_l_ov), .y_out(lim_l_y), .gain_q123());
    safety_limiter_clip #(.W(24)) u_lim_r (.clk(clk), .rst_n(rst_n),
        .in_valid(lim_iv), .l_in(msinv_r), .in_ready(lim_r_rdy),
        .out_valid(lim_r_ov), .y_out(lim_r_y), .gain_q123());

    // ---- Band 0 + upper-band subband capture (single driver of sbm/sbs_dec) --
    integer j;
    always @(posedge clk) begin
        if (!rst_n) begin
            b0m_hold<=150'd0; b0s_hold<=150'd0;
            sbm_dec<=600'd0; sbs_dec<=600'd0;
        end else begin
            // D_B0 setup: Band 3 always zero (Mode 0); zero muted upper bands;
            // Band 0 fallback (external PLC hook else hold-last-valid / zero).
            if (st==D_B0) begin
                sbm_dec[599:450]<=150'd0; sbs_dec[599:450]<=150'd0;
                if (!b1_en_r) begin sbm_dec[299:150]<=150'd0; sbs_dec[299:150]<=150'd0; end
                if (!b2_en_r) begin sbm_dec[449:300]<=150'd0; sbs_dec[449:300]<=150'd0; end
                if (!b0_en_r) begin
                    sbm_dec[149:0] <= i_plc_valid ? i_plc_b0_mid  : b0m_hold;
                    sbs_dec[149:0] <= i_plc_valid ? i_plc_b0_side : b0s_hold;
                end
            end
            if (b0m_ov) begin
                for (j=0;j<6;j=j+1) begin
                    sbm_dec[25*j +: 25] <= bfp_int(b0m_xhat[31*j +: 31]);
                    b0m_hold[25*j +: 25] <= bfp_int(b0m_xhat[31*j +: 31]);
                end
            end
            if (b0s_ov) begin
                for (j=0;j<6;j=j+1) begin
                    sbs_dec[25*j +: 25] <= bfp_int(b0s_xhat[31*j +: 31]);
                    b0s_hold[25*j +: 25] <= bfp_int(b0s_xhat[31*j +: 31]);
                end
            end
            if (dm1_ov) sbm_dec[25*(6+adj) +: 25] <= sat25(dm1_sh);
            if (ds1_ov) sbs_dec[25*(6+adj) +: 25] <= sat25(ds1_sh);
            if (dm2_ov) sbm_dec[25*(12+adj) +: 25] <= sat25(dm2_sh);
            if (ds2_ov) sbs_dec[25*(12+adj) +: 25] <= sat25(ds2_sh);
        end
    end

    // ---- main FSM ------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n) begin
            st<=D_IDLE; oph<=O_RDY; busy_r<=1'b0; fidx<=7'd0; lost_cnt<=10'd0;
            anchor_hold<=14'd0; anchor_src_r<=14'd0;
            b0_en_r<=1'b0; b1_en_r<=1'b0; b2_en_r<=1'b0; frame_ok_r<=1'b0;
            relock_need<=1'b0; adj<=3'd0; on_cnt<=5'd0;
            b0_iv<=1'b0; ad_iv<=1'b0; ad_relock<=1'b0; ad_aval<=1'b0;
            syn_iv<=1'b0; msinv_iv<=1'b0; lim_iv<=1'b0;
            xm_r<=600'd0; xs_r<=600'd0; out_l_r<=576'd0; out_r_r<=576'd0;
            o_valid<=1'b0; o_plc_req<=1'b0;
            b0m_e_r<=4'd0; b0s_e_r<=4'd0; b0m_q_r<=96'd0; b0s_q_r<=96'd0;
            b1m_q_r<=60'd0; b1s_q_r<=36'd0; b2m_q_r<=18'd0; b2s_q_r<=12'd0;
        end else begin
            o_valid<=1'b0; o_plc_req<=1'b0;
            b0_iv<=1'b0; ad_iv<=1'b0; ad_relock<=1'b0; ad_aval<=1'b0;
            syn_iv<=1'b0; msinv_iv<=1'b0; lim_iv<=1'b0;
            case (st)
                D_IDLE: begin
                    if (rx_ov) begin
                        busy_r<=1'b1;
                        b0_en_r<=o_b0_en; b1_en_r<=o_b1_en; b2_en_r<=o_b2_en;
                        frame_ok_r<=o_frame_ok;
                        anchor_src_r <= o_frame_ok ? rx_anchor : anchor_hold;
                        if (o_frame_ok) anchor_hold <= rx_anchor;
                        b0m_e_r<=rx_b0m_e; b0s_e_r<=rx_b0s_e;
                        b0m_q_r<=rx_b0m_q; b0s_q_r<=rx_b0s_q;
                        b1m_q_r<=rx_b1m_q; b1s_q_r<=rx_b1s_q;
                        b2m_q_r<=rx_b2m_q; b2s_q_r<=rx_b2s_q;
                        relock_need <= (fidx==7'd0) || ((lost_cnt>10'd0) && o_b0_en);
                        adj<=3'd0; st<=D_REL;
                    end
                end
                D_REL: begin
                    if (relock_need) begin ad_relock<=1'b1; ad_aval<=1'b1; end
                    if (!b0_en_r) o_plc_req<=1'b1;
                    st<=D_B0;
                end
                D_B0: begin
                    if (b0_en_r) b0_iv<=1'b1;   // subband setup done in capture block
                    st<=D_ADP;
                end
                D_ADP: begin
                    if (adj<3'd6) begin ad_iv<=1'b1; st<=D_ADW; end
                    else st<=D_SYNGO;
                end
                D_ADW: if (!ad_iv && ad_all_idle) begin adj<=adj+3'd1; st<=D_ADP; end
                D_SYNGO: begin syn_iv<=1'b1; st<=D_SYNW; end
                D_SYNW: if (syn_m_ov && syn_s_ov) begin
                    xm_r<=syn_m_x; xs_r<=syn_s_x; on_cnt<=5'd0; oph<=O_RDY; st<=D_OUT;
                end
                D_OUT: begin
                    case (oph)
                        O_RDY: if (lim_l_rdy && lim_r_rdy) begin
                            msinv_iv<=1'b1; oph<=O_MS;
                        end
                        O_MS: if (msinv_ov) begin lim_iv<=1'b1; oph<=O_LIM; end
                        O_LIM: oph<=O_LIMW;
                        O_LIMW: if (lim_l_ov && lim_r_ov) begin
                            out_l_r[24*on_cnt +: 24] <= lim_l_y;
                            out_r_r[24*on_cnt +: 24] <= lim_r_y;
                            if (on_cnt==5'd23) st<=D_DONE;
                            else begin on_cnt<=on_cnt+5'd1; oph<=O_RDY; end
                        end
                        default: oph<=O_RDY;
                    endcase
                end
                D_DONE: begin
                    o_valid<=1'b1; busy_r<=1'b0;
                    fidx <= (fidx==7'd99) ? 7'd0 : fidx+7'd1;
                    lost_cnt <= b0_en_r ? 10'd0 :
                                ((lost_cnt==10'd1023) ? 10'd1023 : lost_cnt+10'd1);
                    st<=D_IDLE;
                end
                default: st<=D_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
