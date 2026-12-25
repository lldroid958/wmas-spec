// =============================================================================
// dl_sync_corr.sv — WMAS M2 DL Symbol-0 ZC-184 streaming matched filter (B §4.1).
// Bit-exact target: reference/wmas_ref/zc_sync.py::dl_sync_time_symbol(u), u in {7,13}.
// Folded correlator: 26 lanes x 10 taps = 260 >= 256, 10 fabric cycles / sample
// (9.6 MSPS @ 96 MHz). Karatsuba complex MAC (3 DSP48E1 / lane).
// ASSUMPTION A1..A5 (see report): Q1.11 I/Q & coeff, Q10.22 corr, mag2=(corr>>>16)^2,
//   CFAR det = mag2>thresh AND mag2>energy>>rel_shift. Single zero-CFO hypothesis;
//   +/-0.5 df covered by <=3.90 dB loss envelope (test_zc_sync.py method).
// Latency: 14 fabric cycles from last-window-sample accept edge to metric_valid.
// Sync active-low rst_n. No unpacked-array localparams. Coeff ROMs via $readmemh (A13).
// =============================================================================
`default_nettype none
module dl_sync_corr #(
    parameter integer NLANES = 26,
    parameter integer TAPS   = 256,
    parameter integer CPS    = 10,           // fabric cycles per sample
    parameter         F_U7   = "dl_coeff_u7.mem",
    parameter         F_U13  = "dl_coeff_u13.mem"
)(
    input  wire               clk,
    input  wire               rst_n,
    input  wire               sample_en,     // 1-in-CPS strobe, must align ph==0
    input  wire               root_sel,      // 0: u=7, 1: u=13 (static during search)
    input  wire signed [11:0] s_i,           // Q1.11
    input  wire signed [11:0] s_q,
    input  wire               search_restart,
    input  wire [32:0]        thresh_mag2,   // absolute mag^2 threshold
    input  wire [3:0]         rel_shift,     // CFAR: mag2 > energy>>rel_shift (def 7)
    input  wire [31:0]        nominal_start, // for timing_off
    output reg                metric_valid,  // 1 pulse / sample (after fill)
    output reg  signed [31:0] corr_i,        // Q10.22
    output reg  signed [31:0] corr_q,
    output reg  [32:0]        mag2,
    output reg  [31:0]        sample_idx,    // absolute end-sample index e of window
    output wire [31:0]        win_start,     // e - 255
    output reg                det_flag,      // level: this metric crosses both gates
    output reg                det_pulse,
    output reg  [32:0]        peak_mag2,
    output reg  [31:0]        peak_idx,      // window START of best peak
    output reg                peak_valid,
    output reg  signed [15:0] timing_off     // peak_start - nominal_start (sat)
);
    localparam integer LTAPS = TAPS;                 // 256
    localparam [31:0]  WIN   = TAPS - 1;             // 255

    // ---- coefficient ROMs (A2/A13): {c_re[11:0],c_im[11:0]} per line ----
    reg [23:0] rom7  [0:TAPS-1];
    reg [23:0] rom13 [0:TAPS-1];
    initial begin
        $readmemh(F_U7,  rom7);
        $readmemh(F_U13, rom13);
    end

    // ---- sample delay line (256 x 24, 26 read ports -> replicated LUTRAM) ----
    reg signed [11:0] mem_i [0:TAPS-1];
    reg signed [11:0] mem_q [0:TAPS-1];
    reg [7:0]  wp;                 // next write slot
    reg [3:0]  ph;                 // 0..CPS-1
    reg [31:0] ecount;             // accepted-sample count
    reg [31:0] acc_end_idx;        // end-sample index currently accumulating
    reg        have_prev;

    // ---- energy CFAR sliding sum (A4) ----
    reg [23:0] pwr_line [0:TAPS-1];
    reg [32:0] energy;

    // ---- per-lane Karatsuba accumulators ----
    reg signed [47:0] k1 [0:NLANES-1];
    reg signed [47:0] k2 [0:NLANES-1];
    reg signed [47:0] k3 [0:NLANES-1];

    // ---- reduction pipeline ----
    reg signed [31:0] stA_re [0:NLANES-1];
    reg signed [31:0] stA_im [0:NLANES-1];
    reg signed [31:0] stB_re [0:5];
    reg signed [31:0] stB_im [0:5];
    reg signed [31:0] stC_re, stC_im;
    reg [31:0]        stC_idx;
    reg [32:0]        stC_energy;
    reg [32:0]        stD_mag2;
    reg [31:0]        stD_idx;
    reg [32:0]        stD_energy;
    reg [4:0]         vpipe;
    wire              cap_event = sample_en && (ph==4'd0) && have_prev;

    assign win_start = sample_idx - WIN;

    // combinational coeff/sample fetch for lane L at iteration t=ph
    // k = 10*L + ph ; ph==0 & k==0 -> input bypass ; else mem read
    integer L, t, k, addr;
    reg signed [11:0] a_i, a_q, c_re, c_im;
    reg signed [23:0] cword;

    // lane products (combinational), registered into k1/k2/k3
    reg signed [47:0] p1 [0:NLANES-1];
    reg signed [47:0] p2 [0:NLANES-1];
    reg signed [47:0] p3 [0:NLANES-1];
    reg signed [12:0] apb;
    reg signed [12:0] dmc, cpd;
    integer j;
    always @* begin
        for (L=0; L<NLANES; L=L+1) begin
            t = ph;
            k = 10*L + t;
            // sample
            if (k==0 && ph==4'd0) begin
                a_i = s_i; a_q = s_q;
            end else begin
                addr = (ph==4'd0) ? ((wp - k) & 255) : ((wp - 1 - k) & 255);
                a_i = mem_i[addr]; a_q = mem_q[addr];
            end
            // coeff
            if (k < LTAPS) begin
                cword = root_sel ? rom13[k] : rom7[k];
                c_re = cword[23:12]; c_im = cword[11:0];
            end else begin
                c_re = 12'sd0; c_im = 12'sd0;
            end
            apb = {a_i[11],a_i} + {a_q[11],a_q};   // a+b (13-bit)
            dmc = {c_im[11],c_im} - {c_re[11],c_re}; // d-c
            cpd = {c_re[11],c_re} + {c_im[11],c_im}; // c+d
            p1[L] = apb * c_re;     // c*(a+b)
            p2[L] = a_i * dmc;      // a*(d-c)
            p3[L] = a_q * cpd;      // b*(c+d)
        end
    end

    // group sums for stage B (5,5,5,5,3,3)
    function automatic signed [31:0] gsum_re(input integer g);
        integer lo, hi, q; reg signed [31:0] acc;
        begin
            lo = (g<4) ? g*5 : 20 + (g-4)*3;
            hi = (g<4) ? lo+4  : lo+2;
            acc = 32'sd0;
            for (q=lo; q<=hi; q=q+1) acc = acc + stA_re[q];
            gsum_re = acc;
        end
    endfunction
    function automatic signed [31:0] gsum_im(input integer g);
        integer lo, hi, q; reg signed [31:0] acc;
        begin
            lo = (g<4) ? g*5 : 20 + (g-4)*3;
            hi = (g<4) ? lo+4  : lo+2;
            acc = 32'sd0;
            for (q=lo; q<=hi; q=q+1) acc = acc + stA_im[q];
            gsum_im = acc;
        end
    endfunction

    integer g;
    reg signed [31:0] fre, fim;
    reg signed [15:0] ri, rq;
    reg signed [31:0] ri2, rq2;
    reg [32:0] m2c;
    reg        d_abs, d_rel, fill_ok, df;
    reg signed [31:0] toff;
    // alignment delay regs for idx/energy/corr through stages C->D->E
    // (declared before use for IEEE 1800 / Icarus 14+)
    reg [31:0] idx_d1, idx_d2, idx_d3;
    reg [32:0] energy_d1, energy_d2, energy_d3;
    reg signed [31:0] corr_d3, corrq_d3;
    reg [32:0] m2c_d3;

    always @(posedge clk) begin
        if (!rst_n) begin
            ph<=4'd0; wp<=8'd0; ecount<=32'd0; acc_end_idx<=32'd0; have_prev<=1'b0;
            energy<=33'd0; vpipe<=5'd0;
            for (j=0;j<NLANES;j=j+1) begin k1[j]<=48'sd0;k2[j]<=48'sd0;k3[j]<=48'sd0;
                stA_re[j]<=32'sd0; stA_im[j]<=32'sd0; end
            for (j=0;j<TAPS;j=j+1) begin
                mem_i[j]<=12'sd0; mem_q[j]<=12'sd0; pwr_line[j]<=24'd0;
            end
            for (j=0;j<6;j=j+1) begin stB_re[j]<=32'sd0; stB_im[j]<=32'sd0; end
            stC_re<=32'sd0; stC_im<=32'sd0; stC_idx<=32'd0; stC_energy<=33'd0;
            stD_mag2<=33'd0; stD_idx<=32'd0; stD_energy<=33'd0;
            metric_valid<=1'b0; corr_i<=32'sd0; corr_q<=32'sd0; mag2<=33'd0;
            sample_idx<=32'd0; det_flag<=1'b0; det_pulse<=1'b0;
            peak_mag2<=33'd0; peak_idx<=32'd0; peak_valid<=1'b0; timing_off<=16'sd0;
        end else begin
            // phase: stall-safe (wait at ph0 for sample_en)
            if (sample_en) ph <= 4'd1;
            else if (ph!=4'd0) ph <= (ph==CPS-1) ? 4'd0 : ph + 4'd1;

            // ---- stage E outputs default ----
            metric_valid <= 1'b0;
            det_pulse    <= 1'b0;

            // ---- capture + lane load at ph0 ----
            if (sample_en && ph==4'd0) begin
                // write new sample
                mem_i[wp] <= s_i; mem_q[wp] <= s_q;
                // energy sliding sum
                begin : eblk
                    reg [23:0] pnew;
                    pnew = (s_i*s_i) + (s_q*s_q);
                    energy <= energy + pnew - pwr_line[TAPS-1];
                    for (j=TAPS-1;j>0;j=j-1) pwr_line[j] <= pwr_line[j-1];
                    pwr_line[0] <= pnew;
                end
                wp <= wp + 8'd1;
                // capture completed previous sum
                if (have_prev) begin
                    for (j=0;j<NLANES;j=j+1) begin
                        stA_re[j] <= k1[j] - k3[j];
                        stA_im[j] <= k1[j] + k2[j];
                    end
                    stC_idx    <= acc_end_idx;       // carry idx alongside
                    stC_energy <= energy;
                end
                vpipe <= {vpipe[3:0], cap_event};
                // load lane accumulators with t=0 product
                for (j=0;j<NLANES;j=j+1) begin
                    k1[j] <= p1[j]; k2[j] <= p2[j]; k3[j] <= p3[j];
                end
                acc_end_idx <= ecount;
                ecount      <= ecount + 32'd1;
                have_prev   <= 1'b1;
            end else if (ph!=4'd0) begin
                // accumulate t=ph
                for (j=0;j<NLANES;j=j+1) begin
                    k1[j] <= k1[j] + p1[j];
                    k2[j] <= k2[j] + p2[j];
                    k3[j] <= k3[j] + p3[j];
                end
                vpipe <= {vpipe[3:0], 1'b0};
            end else begin
                vpipe <= {vpipe[3:0], 1'b0};
            end

            // ---- stage B (T1): group sums ----
            for (g=0; g<6; g=g+1) begin
                stB_re[g] <= gsum_re(g);
                stB_im[g] <= gsum_im(g);
            end
            // ---- stage C (T2): final corr ----
            fre = 32'sd0; fim = 32'sd0;
            for (g=0; g<6; g=g+1) begin fre=fre+stB_re[g]; fim=fim+stB_im[g]; end
            stC_re <= fre; stC_im <= fim;
            // idx/energy pipeline (aligned to stage C)
            // (stC_idx/stC_energy captured at T0; delay 2 more via shift regs)
            // ---- stage D (T3): mag2 ----
            ri = stC_re[31:16]; rq = stC_im[31:16];
            ri2 = ri*ri; rq2 = rq*rq;
            m2c = {1'b0,ri2[31:0]} + {1'b0,rq2[31:0]};
            stD_mag2   <= m2c;
            stD_idx    <= idx_d2;
            stD_energy <= energy_d2;
            // ---- stage E (T4): detect / peak (aligned with vpipe[3]) ----
            fill_ok = (idx_d3 >= WIN);
            d_abs = (stD_mag2 > thresh_mag2);
            d_rel = (stD_mag2 > (energy_d3 >> rel_shift));
            df    = d_abs && d_rel && fill_ok;
            if (vpipe[3]) begin
                metric_valid <= 1'b1;
                corr_i   <= corr_d3; corr_q <= corrq_d3;
                mag2     <= stD_mag2;  sample_idx <= idx_d3;
                det_flag <= df;      det_pulse  <= df;
                if (fill_ok && (stD_mag2 > peak_mag2)) begin
                    peak_mag2 <= stD_mag2;
                    peak_idx  <= idx_d3 - WIN;
                end
                if (df) peak_valid <= 1'b1;
            end
            if (search_restart) begin
                peak_mag2<=33'd0; peak_idx<=32'd0; peak_valid<=1'b0;
                ecount<=32'd0; acc_end_idx<=32'd0; have_prev<=1'b0;
                wp<=8'd0; ph<=4'd0; energy<=33'd0; vpipe<=5'd0;
                for (j=0;j<TAPS;j=j+1) begin
                    mem_i[j]<=12'sd0; mem_q[j]<=12'sd0; pwr_line[j]<=24'd0;
                end
            end
            toff = $signed({peak_idx[31],peak_idx}) - $signed({nominal_start[31],nominal_start});
            if (toff > 32'sd32767)  timing_off <= 16'sh7FFF;
            else if (toff < -32'sd32768) timing_off <= 16'sh8000;
            else timing_off <= toff[15:0];
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            idx_d1<=32'd0; idx_d2<=32'd0; idx_d3<=32'd0;
            energy_d1<=33'd0; energy_d2<=33'd0; energy_d3<=33'd0;
            corr_d3<=32'sd0; corrq_d3<=32'sd0; m2c_d3<=33'd0;
        end else begin
            idx_d1<=stC_idx; idx_d2<=idx_d1; idx_d3<=idx_d2;
            energy_d1<=stC_energy; energy_d2<=energy_d1; energy_d3<=energy_d2;
            corr_d3<=stC_re; corrq_d3<=stC_im; m2c_d3<=stD_mag2;
        end
    end
endmodule
`default_nettype wire
