// =============================================================================
// ul_sync_est.sv — WMAS M2 UL Symbol-9 comb-6 estimator (B §4.2, §13).
// Outputs: tau (Q10.6 samples), ta_samples (0..7), cfo_df (Q1.15 df),
//          snr_q88 (signed Q8.8 dB -> remap_fsm.snr_q88), per-tone H (Q2.22).
// ASSUMPTION A6..A12: comb map b=6j+m, pilot zc90(7); phasor Q1.15; H Q2.22 (ADC-norm);
//   timing = adj-tone diff phase; CFO = CP correlator (Van de Beek); SNR = CP-diff noise.
// 3 tone lanes x 10 tones accumulate during capture (30 tones, 10 cyc/sample).
// Sync active-low rst_n. No unpacked-array localparams. ROMs via $readmemh (A13).
// =============================================================================
`default_nettype none
module ul_sync_est #(
    parameter integer NLANE = 3,
    parameter integer NTONE = 30,
    parameter integer CPS   = 10,
    parameter         F_PH  = "ul_phasor.mem",
    parameter         F_PIL = "ul_pilot.mem"
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               sample_en,
    input  wire               sym_start,     // pulse @ first CP sample (ph==0)
    input  wire signed [11:0] s_i,
    input  wire signed [11:0] s_q,
    input  wire [2:0]         mic_sel,       // static per symbol
    output reg                busy,
    output reg                done,          // 1-cycle pulse
    output reg                est_valid,     // level after done until next sym_start
    output reg  signed [15:0] tau_q106,      // Q10.6 samples
    output reg  [3:0]         ta_samples,    // clamp 0..7
    output reg  signed [15:0] cfo_df_q15,    // Q1.15 df
    output reg  signed [15:0] snr_q88,       // Q8.8 dB
    input  wire [4:0]         tone_idx,      // H readout query 0..29
    output wire signed [23:0] h_i,           // Q2.22
    output wire signed [23:0] h_q
);
    // ---- ROMs ----
    reg [31:0] ph_rom  [0:255];   // {cos[15:0],sin[15:0]} Q1.15 of e^{-j2pi q/256}
    reg [23:0] pil_rom [0:29];    // {re[11:0],im[11:0]} Q1.11 zc90(7)
    initial begin $readmemh(F_PH,ph_rom); $readmemh(F_PIL,pil_rom); end

    // tone bin table b=6j+m (A6): packed function of (m,k)
    function automatic signed [8:0] tone_bin(input [2:0] m, input integer k);
        integer j;
        begin
            if (m==3'd0) j = (k<15) ? (k-15) : (k-14); // -15..-1, +1..+15
            else         j = k-15;                      // -15..14
            tone_bin = 6*j + m;
        end
    endfunction

    // ---- storage ----
    reg signed [11:0] cp_i [0:19], cp_q [0:19];
    reg signed [11:0] tl_i [0:19], tl_q [0:19];
    reg signed [39:0] acc_i [0:29], acc_q [0:29];
    reg signed [23:0] H_i [0:29],  H_q [0:29];
    reg signed [11:0] u_r_i, u_r_q;
    reg [8:0]  idx;                 // 0..275
    reg [3:0]  ph;
    reg [31:0] Pall;
    reg signed [51:0] Pr, Pi;
    reg signed [47:0] Cr, Ci;
    reg [31:0] Aen, Ben;
    reg [7:0]  dhat; reg [7:0] Npair;
    reg signed [15:0] tau_full;
    reg [2:0]  m_r;

    assign h_i = H_i[tone_idx];
    assign h_q = H_q[tone_idx];

    // ---- CORDIC vectoring (14 iter, Q4.12 angle) ----
    reg        cv_start; reg cv_done;
    reg signed [31:0] cv_x, cv_y; reg signed [15:0] cv_z;
    reg signed [31:0] cv_mag;
    reg [3:0] cv_i; reg cv_run;
    function automatic signed [15:0] atan_t(input integer i);
        begin
            case (i)
                0:  atan_t = 16'sd3217;
                1:  atan_t = 16'sd1899;
                2:  atan_t = 16'sd1003;
                3:  atan_t = 16'sd509;
                4:  atan_t = 16'sd256;
                5:  atan_t = 16'sd128;
                6:  atan_t = 16'sd64;
                7:  atan_t = 16'sd32;
                8:  atan_t = 16'sd16;
                9:  atan_t = 16'sd8;
                10: atan_t = 16'sd4;
                11: atan_t = 16'sd2;
                12: atan_t = 16'sd1;
                default: atan_t = 16'sd0;
            endcase
        end
    endfunction
    localparam signed [15:0] PI2 = 16'sd6434;
    always @(posedge clk) begin
        if (!rst_n) begin cv_run<=1'b0; cv_done<=1'b0; cv_i<=4'd0; cv_z<=16'sd0; end
        else begin
            cv_done<=1'b0;
            if (cv_start && !cv_run) begin
                cv_run<=1'b1; cv_i<=4'd0; cv_z<=16'sd0;
                if (cv_x<0) begin
                    if (cv_y>=0) begin cv_x<=cv_y; cv_y<=-cv_x; cv_z<=PI2; end
                    else         begin cv_x<=-cv_y; cv_y<=cv_x; cv_z<=-PI2; end
                end
            end else if (cv_run) begin
                if (cv_y>=0) begin
                    cv_x <= cv_x + (cv_y>>>cv_i);
                    cv_y <= cv_y - (cv_x>>>cv_i);
                    cv_z <= cv_z + atan_t(cv_i);
                end else begin
                    cv_x <= cv_x - (cv_y>>>cv_i);
                    cv_y <= cv_y + (cv_x>>>cv_i);
                    cv_z <= cv_z - atan_t(cv_i);
                end
                if (cv_i==4'd13) begin
                    cv_run<=1'b0; cv_done<=1'b1;
                    cv_mag <= (cv_y>=0) ? (cv_x + (cv_y>>>cv_i)) : (cv_x - (cv_y>>>cv_i));
                end
                else cv_i<=cv_i+4'd1;
            end
        end
    end

    // ---- log2 Q0.12 (33-entry LUT + linear interp) ----
    function automatic signed [31:0] log2_lut(input integer k);
        begin
            case (k)
                0:  log2_lut = 32'sd0;
                1:  log2_lut = 32'sd182;
                2:  log2_lut = 32'sd358;
                3:  log2_lut = 32'sd530;
                4:  log2_lut = 32'sd696;
                5:  log2_lut = 32'sd858;
                6:  log2_lut = 32'sd1016;
                7:  log2_lut = 32'sd1169;
                8:  log2_lut = 32'sd1319;
                9:  log2_lut = 32'sd1465;
                10: log2_lut = 32'sd1607;
                11: log2_lut = 32'sd1746;
                12: log2_lut = 32'sd1882;
                13: log2_lut = 32'sd2015;
                14: log2_lut = 32'sd2145;
                15: log2_lut = 32'sd2272;
                16: log2_lut = 32'sd2396;
                17: log2_lut = 32'sd2518;
                18: log2_lut = 32'sd2637;
                19: log2_lut = 32'sd2754;
                20: log2_lut = 32'sd2869;
                21: log2_lut = 32'sd2982;
                22: log2_lut = 32'sd3092;
                23: log2_lut = 32'sd3200;
                24: log2_lut = 32'sd3307;
                25: log2_lut = 32'sd3412;
                26: log2_lut = 32'sd3514;
                27: log2_lut = 32'sd3615;
                28: log2_lut = 32'sd3715;
                29: log2_lut = 32'sd3812;
                30: log2_lut = 32'sd3908;
                31: log2_lut = 32'sd4003;
                default: log2_lut = 32'sd4096;
            endcase
        end
    endfunction
    function automatic signed [31:0] log2q12(input [63:0] x);
        integer e, sh; reg [63:0] xs; integer kk, ff;
        reg signed [31:0] l0, l1;
        begin
            if (x == 64'd0) begin
                log2q12 = 32'sd0;
            end else begin
                e=0; while ((x>>e)!=64'd0 && e<64) e=e+1; e=e-1;
                sh=63-e; xs=x<<sh;
                kk=(xs>>58)&31; ff=(xs>>50)&255;
                l0=log2_lut(kk); l1=log2_lut(kk+1);
                log2q12=(e<<<12)+l0+(((l1-l0)*ff)>>>8);
            end
        end
    endfunction
    function automatic signed [15:0] rha_sh(input signed [47:0] v, input integer s);
        reg signed [47:0] h; begin h=48'sd1<<(s-1);
            if (v>=0) rha_sh=(v+h)>>>s; else rha_sh=-(((-v)+h)>>>s); end
    endfunction

    // ---- main FSM ----
    localparam S_IDLE=0,S_CAP=1,S_H=2,S_PAIR=3,S_CP=4,S_CVP=5,S_CVC=6,S_LOG=7,S_DONE=8;
    reg [3:0] st; reg [5:0] cnt; reg signed [31:0] Pt_r, Pt_i;
    reg [63:0] num, den; reg signed [31:0] diff; reg [63:0] D;
    integer kk2; reg signed [8:0] bb; reg [7:0] paddr;
    reg signed [15:0] phc, phs; reg signed [39:0] xr, xi;
    reg signed [23:0] pc_re, pc_im; reg signed [47:0] hf_r, hf_i;
    reg signed [51:0] h1r,h1i,h2r,h2i;

    always @(posedge clk) begin
        if (!rst_n) begin
            st<=S_IDLE; ph<=4'd0; idx<=9'd0; busy<=1'b0; done<=1'b0; est_valid<=1'b0;
            Pall<=32'd0; Pr<=52'sd0; Pi<=52'sd0; Cr<=48'sd0; Ci<=48'sd0;
            Aen<=32'd0; Ben<=32'd0; cnt<=6'd0; cv_start<=1'b0; m_r<=3'd0;
            tau_q106<=16'sd0; ta_samples<=4'd0; cfo_df_q15<=16'sd0; snr_q88<=16'sd0;
            u_r_i<=12'sd0; u_r_q<=12'sd0;
            for (kk2=0;kk2<30;kk2=kk2+1) begin acc_i[kk2]<=40'sd0;acc_q[kk2]<=40'sd0;
                H_i[kk2]<=24'sd0;H_q[kk2]<=24'sd0; end
        end else begin
            done<=1'b0; cv_start<=1'b0;
            case (st)
            S_IDLE: begin
                busy<=1'b0;
                if (sym_start && sample_en) begin
                    st<=S_CAP; idx<=9'd0; ph<=4'd1; busy<=1'b1; est_valid<=1'b0;
                    Pall<=32'd0; m_r<=mic_sel;
                    for (kk2=0;kk2<30;kk2=kk2+1) begin acc_i[kk2]<=40'sd0;acc_q[kk2]<=40'sd0; end
                    // capture first CP sample
                    cp_i[0]<=s_i; cp_q[0]<=s_q;
                end
            end
            S_CAP: begin
                if (sample_en && ph==4'd0) begin
                    // store CP / tail
                    if (idx<20) begin cp_i[idx]<=s_i; cp_q[idx]<=s_q; end
                    if (idx>=256 && idx<276) begin tl_i[idx-256]<=s_i; tl_q[idx-256]<=s_q; end
                    if (idx>=20 && idx<276) begin : pall_blk
                        reg signed [31:0] si32, sq32, psq;
                        si32 = s_i; sq32 = s_q;
                        psq  = (si32*si32) + (sq32*sq32);
                        Pall <= Pall + psq[31:0];
                        u_r_i<=s_i; u_r_q<=s_q;
                    end
                    ph<=4'd1;
                end else if (ph!=4'd0) begin
                    if (ph==CPS-1) begin
                        ph<=4'd0;
                        if (idx==275) begin st<=S_H; cnt<=6'd0; end
                        else idx<=idx+9'd1;
                    end else begin
                        ph<=ph+4'd1;
                    end
                end
                // tone MACs: lane L, iter t=ph -> tone k=10L+ph (only during useful)
                if (idx>=20 && idx<276) begin : toneblk
                    integer Lc, kc, nn; reg signed [8:0] bnc; reg [7:0] ad;
                    reg signed [15:0] wcr, wcs; reg signed [11:0] ui, uq;
                    reg signed [39:0] pr, pi;
                    nn = idx-20;
                    for (Lc=0; Lc<NLANE; Lc=Lc+1) begin
                        kc = 10*Lc + ph;
                        if (kc<NTONE) begin
                            bnc = tone_bin(m_r, kc);
                            ad  = (bnc*nn) & 255;
                            wcr = ph_rom[ad][31:16]; wcs = ph_rom[ad][15:0];
                            if (ph==4'd0) begin ui=s_i; uq=s_q; end
                            else begin ui=u_r_i; uq=u_r_q; end
                            pr = ui*wcr - uq*wcs;
                            pi = ui*wcs + uq*wcr;
                            acc_i[kc] <= acc_i[kc] + pr;
                            acc_q[kc] <= acc_q[kc] + pi;
                        end
                    end
                end
            end
            S_H: begin  // H_k = sat24((X>>>12 * conj(p))>>>3)
                xr = acc_i[cnt]>>>12; xi = acc_q[cnt]>>>12;
                pc_re = $signed(pil_rom[cnt][23:12]);
                pc_im = $signed(pil_rom[cnt][11:0]);
                hf_r = xr*pc_re + xi*pc_im;   // * conj(p): (xr+j xi)(pc_re - j pc_im)
                hf_i = xi*pc_re - xr*pc_im;
                H_i[cnt] <= sat24f(hf_r>>>3);
                H_q[cnt] <= sat24f(hf_i>>>3);
                if (cnt==29) begin st<=S_PAIR; cnt<=6'd0; Pr<=52'sd0; Pi<=52'sd0; end
                else cnt<=cnt+6'd1;
            end
            S_PAIR: begin // P += H[k+1]*conj(H[k]), skip m0 gap pair k==14
                if (cnt < 29) begin
                    if (!(m_r==3'd0 && cnt==6'd14)) begin
                        h1r=H_i[cnt+1]; h1i=H_q[cnt+1]; h2r=H_i[cnt]; h2i=H_q[cnt];
                        Pr <= Pr + (h1r*h2r + h1i*h2i);
                        Pi <= Pi + (h1i*h2r - h1r*h2i);
                    end
                    cnt<=cnt+6'd1;
                end else begin
                    Pt_r = Pr>>>24; Pt_i = Pi>>>24;
                    cv_x<=Pt_r; cv_y<=Pt_i; cv_start<=1'b1; st<=S_CVP;
                end
            end
            S_CVP: begin
                if (cv_done) begin
                    tau_full <= rha_sh(-(cv_z*6954),16);   // Q10.6
                    tau_q106 <= rha_sh(-(cv_z*6954),16);
                    st<=S_CP; cnt<=6'd0; Cr<=48'sd0; Ci<=48'sd0; Aen<=32'd0; Ben<=32'sd0;
                    // dhat from tau
                    begin : dh
                        reg signed [15:0] tq; reg signed [15:0] rnd;
                        tq = rha_sh(-(cv_z*6954),16);
                        rnd = rha_sh({{32{tq[15]}},tq},6);
                        if (rnd<0) dhat<=8'd0;
                        else if (rnd>8) dhat<=8'd8;
                        else dhat<=rnd[7:0];
                    end
                end
            end
            S_CP: begin // pairs n=dhat..19
                Npair <= 8'd20 - dhat;
                if (cnt < (8'd20-dhat)) begin : cpblk
                    integer n; reg signed [31:0] ar,ai,br,bi,pa,pb;
                    n = dhat + cnt;
                    ar=cp_i[n]; ai=cp_q[n]; br=tl_i[n]; bi=tl_q[n];
                    Cr <= Cr + (ar*br + ai*bi);   // conj(a)*b
                    Ci <= Ci + (ar*bi - ai*br);
                    pa = ar*ar + ai*ai;
                    pb = br*br + bi*bi;
                    Aen <= Aen + pa[31:0];
                    Ben <= Ben + pb[31:0];
                    cnt<=cnt+6'd1;
                end else begin
                    cv_x<=Cr[31:0]; cv_y<=Ci[31:0]; cv_start<=1'b1; st<=S_CVC;
                end
            end
            S_CVC: begin
                if (cv_done) begin
                    cfo_df_q15 <= rha_sh(cv_z*5215,12);
                    begin : snr
                        reg [63:0] absC, DD, np64, ae64, be64, pa64, npair64;
                        absC = ({32'd0, cv_mag} * 64'd19898) >> 15;
                        ae64 = {32'd0, Aen}; be64 = {32'd0, Ben};
                        pa64 = {32'd0, Pall}; npair64 = {56'd0, Npair};
                        DD = (ae64+be64 > 64'd2*absC) ? (ae64+be64-64'd2*absC) : 64'd1;
                        D <= DD;
                        np64 = 64'd2 * npair64 * pa64;
                        num <= (np64 > (64'd256*DD)) ? (np64 - 64'd256*DD) : 64'd1;
                        den <= 64'd256 * DD;
                    end
                    st<=S_LOG;
                end
            end
            S_LOG: begin
                diff = log2q12(num) - log2q12(den);
                snr_q88 <= rha_sh(diff*3082,14);
                begin : ta
                    reg signed [15:0] rnd;
                    rnd = rha_sh({{32{tau_q106[15]}},tau_q106},6);
                    if (rnd<0) ta_samples<=4'd0;
                    else if (rnd>7) ta_samples<=4'd7;
                    else ta_samples<=rnd[3:0];
                end
                st<=S_DONE;
            end
            S_DONE: begin
                done<=1'b1; est_valid<=1'b1; busy<=1'b0; st<=S_IDLE;
            end
            endcase
        end
    end
    function automatic signed [23:0] sat24f(input signed [47:0] v);
        begin
            if (v>48'sd8388607) sat24f=24'sh7FFFFF;
            else if (v<-48'sd8388608) sat24f=24'sh800000;
            else sat24f=v[23:0];
        end
    endfunction
endmodule
`default_nettype wire
