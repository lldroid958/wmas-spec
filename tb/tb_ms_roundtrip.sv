// path: tb/tb_ms_roundtrip.sv
// =============================================================================
// Task 44: lossless stereo M/S round trip (ms_forward_25bit -> ms_inverse_25bit).
// Deterministic, race-free: all stimulus drives and all checks happen on
// negedge clk; DUT samples on posedge clk, so no drive/sample race exists.
//
// Timing model (2-stage predictor, mirrors spec, NOT the RTL expressions):
//   stimulus driven at negedge t -> forward outputs visible at negedge t+1
//   -> inverse outputs visible at negedge t+2.
//   p1_* predicts forward outputs at the NEXT negedge; p2_* predicts inverse
//   outputs at the NEXT negedge. Both model sync reset (flush to zero) and
//   hold-on-!valid, so bubbles, hold and reset-in-flight are checked exactly.
//
// Independent widened checks (32-bit integer context, cannot wrap):
//   f_m == L+R, f_s == L-R (recomputed from originating stimulus),
//   f_m + f_s == 2*L, f_m - f_s == 2*R, both even.
//   Exact o_l_hat/o_r_hat plus all half/sat flags == 0 pins the inverse's
//   27-bit sum/diff to 2L/2R on every valid beat.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_ms_roundtrip;

    // # ASSUMPTION: 10 ns clock period (dispatch specifies no TB clock).
    localparam integer CLK_HALF_NS = 5;
    // # ASSUMPTION: watchdog budget 2 ms sim time (~200k cycles >> ~500 used).
    localparam integer WATCHDOG_NS = 2000000;
    // # ASSUMPTION: LFSR seed / tap mask for deterministic pseudo-random pairs.
    localparam [31:0] LFSR_SEED = 32'hDEADBEEF;
    localparam [31:0] LFSR_TAPS = 32'h80200003;

    localparam signed [23:0] PCM_MAX = 24'sh7FFFFF;  //  2^23-1 = 8388607
    localparam signed [23:0] PCM_MIN = 24'sh800000;  // -2^23   = -8388608

    reg               clk;
    reg               rst_n;
    reg               i_valid;
    reg signed [23:0] i_l;
    reg signed [23:0] i_r;

    wire               f_valid;
    wire signed [24:0] f_m, f_s;
    wire               o_valid;
    wire signed [23:0] o_l_hat, o_r_hat;
    wire               o_l_sat, o_r_sat, o_l_half, o_r_half;

    ms_forward_25bit u_fwd (
        .clk(clk), .rst_n(rst_n), .i_valid(i_valid), .i_l(i_l), .i_r(i_r),
        .o_valid(f_valid), .o_m(f_m), .o_s(f_s)
    );
    ms_inverse_25bit u_inv (
        .clk(clk), .rst_n(rst_n), .i_valid(f_valid),
        .i_m_hat(f_m), .i_s_hat(f_s),
        .o_valid(o_valid), .o_l_hat(o_l_hat), .o_r_hat(o_r_hat),
        .o_l_sat(o_l_sat), .o_r_sat(o_r_sat),
        .o_l_half(o_l_half), .o_r_half(o_r_half)
    );

    initial begin
        clk = 1'b0;
        forever #(CLK_HALF_NS) clk = ~clk;
    end

    initial begin
        #(WATCHDOG_NS);
        $fatal(1, "tb_ms_roundtrip WATCHDOG timeout after %0d ns", WATCHDOG_NS);
    end

    // ---- predictor state (spec model, independent of RTL internals) ----
    reg               p1_v;
    reg signed [24:0] p1_m, p1_s;
    reg signed [23:0] p1_l, p1_r;   // originating stimulus for cross-checks
    reg               p2_v;
    reg signed [23:0] p2_l, p2_r;
    reg               p2_ls, p2_rs, p2_lh, p2_rh;

    // ---- coverage counters ----
    integer cyc;
    integer n_flushed, n_checked, n_valid_in, n_recovered, n_extreme, n_zero;
    integer n_adjacent, n_odd, n_bubble, n_reset_cyc, n_random;
    integer n_hold_fwd, n_hold_inv;

    integer chk_sum, chk_dif;
    integer a_sum, a_dif;
    reg [31:0] lfsr;
    integer ci, cj, k;
    reg signed [23:0] corners [0:6];
    reg signed [23:0] rl, rr;

    task automatic die(input [8*64:1] msg);
        begin
            $display("FAIL: tb_ms_roundtrip cyc=%0d : %0s", cyc, msg);
            $fatal(1, "tb_ms_roundtrip: %0s", msg);
        end
    endtask

    function automatic [31:0] lfsr_next(input [31:0] s);
        begin
            lfsr_next = (s >> 1) ^ (s[0] ? LFSR_TAPS : 32'h0);
        end
    endfunction

    // Executed at negedge: DUT outputs now reflect the previous drive,
    // which the predictor advanced for exactly this observation.
    task automatic check_now;
        begin
            n_checked = n_checked + 1;
            if (f_valid !== p1_v) die("forward o_valid latency/reset/bubble");
            if (f_m !== p1_m)     die("forward o_m value or hold");
            if (f_s !== p1_s)     die("forward o_s value or hold");
            if (p1_v) begin
                // independent 32-bit recomputation from originating pair
                chk_sum = p1_l + p1_r;
                chk_dif = p1_l - p1_r;
                if (chk_sum != f_m) die("M != 32-bit L+R");
                if (chk_dif != f_s) die("S != 32-bit L-R");
                // widened cascade identities, 32-bit so no wrap possible
                chk_sum = f_m + f_s;
                chk_dif = f_m - f_s;
                if (chk_sum != 2*p1_l)  die("widened M+S != 2L");
                if (chk_dif != 2*p1_r)  die("widened M-S != 2R");
                if (chk_sum[0] !== 1'b0) die("M+S odd on lossless path");
                if (chk_dif[0] !== 1'b0) die("M-S odd on lossless path");
            end else begin
                n_hold_fwd = n_hold_fwd + 1; // f_m/f_s hold checked above
            end
            if (o_valid  !== p2_v)  die("inverse o_valid latency/reset/bubble");
            if (o_l_hat  !== p2_l)  die("L_hat exact recovery or hold");
            if (o_r_hat  !== p2_r)  die("R_hat exact recovery or hold");
            if (o_l_sat  !== p2_ls) die("o_l_sat not clear");
            if (o_r_sat  !== p2_rs) die("o_r_sat not clear");
            if (o_l_half !== p2_lh) die("o_l_half not clear");
            if (o_r_half !== p2_rh) die("o_r_half not clear");
            if (p2_v) n_recovered = n_recovered + 1;
            else      n_hold_inv  = n_hold_inv + 1;
        end
    endtask

    // Advance predictor for the posedge that follows the current drive.
    task automatic advance(input v, input signed [23:0] l,
                           input signed [23:0] r, input rst);
        begin
            // stage 2 samples current stage-1 prediction at that posedge
            if (!rst) begin
                p2_v = 1'b0; p2_l = 24'sd0; p2_r = 24'sd0;
                p2_ls = 1'b0; p2_rs = 1'b0; p2_lh = 1'b0; p2_rh = 1'b0;
            end else if (p1_v) begin
                // lossless spec: exact original pair, all flags clear
                p2_v = 1'b1; p2_l = p1_l; p2_r = p1_r;
                p2_ls = 1'b0; p2_rs = 1'b0; p2_lh = 1'b0; p2_rh = 1'b0;
            end else begin
                p2_v = 1'b0; // data and flags hold
            end
            // stage 1 samples the stimulus driven now
            if (!rst) begin
                p1_v = 1'b0; p1_m = 25'sd0; p1_s = 25'sd0;
                p1_l = 24'sd0; p1_r = 24'sd0;
            end else begin
                p1_v = v;
                if (v) begin
                    a_sum = l + r;   // 32-bit signed context: exact
                    a_dif = l - r;
                    p1_m = a_sum[24:0];
                    p1_s = a_dif[24:0];
                    p1_l = l;
                    p1_r = r;
                end
            end
        end
    endtask

    // One full cycle: check settled outputs, then drive (all on negedge).
    task automatic drive_cycle(input v, input signed [23:0] l,
                       input signed [23:0] r, input rst);
        begin
            @(negedge clk);
            check_now();
            i_valid = v; i_l = l; i_r = r; rst_n = rst;
            if (!rst) begin
                if (p1_v) n_flushed = n_flushed + 1;
                n_reset_cyc = n_reset_cyc + 1;
            end else if (!v) begin
                n_bubble = n_bubble + 1;
            end else begin
                n_valid_in = n_valid_in + 1;
                if (l == PCM_MIN || l == PCM_MAX ||
                    r == PCM_MIN || r == PCM_MAX) n_extreme = n_extreme + 1;
                if (l == 24'sd0 && r == 24'sd0)   n_zero = n_zero + 1;
                if (l == r || (l - r) == 24'sd1 || (r - l) == 24'sd1)
                    n_adjacent = n_adjacent + 1;
                if (l[0] && r[0])                 n_odd = n_odd + 1;
            end
            advance(v, l, r, rst);
            cyc = cyc + 1;
        end
    endtask

    initial begin
        // init
        rst_n = 1'b0; i_valid = 1'b0; i_l = 24'sd0; i_r = 24'sd0;
        p1_v = 1'b0; p1_m = 25'sd0; p1_s = 25'sd0;
        p1_l = 24'sd0; p1_r = 24'sd0;
        p2_v = 1'b0; p2_l = 24'sd0; p2_r = 24'sd0;
        p2_ls = 1'b0; p2_rs = 1'b0; p2_lh = 1'b0; p2_rh = 1'b0;
        n_flushed = 0; cyc = 0; n_checked = 0; n_valid_in = 0; n_recovered = 0;
        n_extreme = 0; n_zero = 0; n_adjacent = 0; n_odd = 0;
        n_bubble = 0; n_reset_cyc = 0; n_random = 0;
        n_hold_fwd = 0; n_hold_inv = 0;
        lfsr = LFSR_SEED;

        corners[0] = PCM_MIN;        corners[1] = PCM_MIN + 24'sd1;
        corners[2] = -24'sd1;        corners[3] = 24'sd0;
        corners[4] = 24'sd1;         corners[5] = PCM_MAX - 24'sd1;
        corners[6] = PCM_MAX;

        // reset flush from unknown state
        drive_cycle(1'b0, 24'sd0, 24'sd0, 1'b0);
        drive_cycle(1'b0, 24'sd0, 24'sd0, 1'b0);

        // 1) full cross of signed extrema / zero / adjacent / odd corners
        for (ci = 0; ci < 7; ci = ci + 1)
            for (cj = 0; cj < 7; cj = cj + 1)
                drive_cycle(1'b1, corners[ci], corners[cj], 1'b1);

        // 2) adjacent sweeps around zero and both extrema
        for (k = -4; k <= 4; k = k + 1) begin
            drive_cycle(1'b1, k, k,     1'b1);
            drive_cycle(1'b1, k, k + 1, 1'b1);
            drive_cycle(1'b1, k, k - 1, 1'b1);
        end
        drive_cycle(1'b1, PCM_MIN, PCM_MIN + 24'sd1, 1'b1);
        drive_cycle(1'b1, PCM_MIN + 24'sd1, PCM_MIN, 1'b1);
        drive_cycle(1'b1, PCM_MAX, PCM_MAX - 24'sd1, 1'b1);
        drive_cycle(1'b1, PCM_MAX - 24'sd1, PCM_MAX, 1'b1);

        // 3) deterministic odd-operand pairs (both LSBs set)
        for (k = 0; k < 64; k = k + 1) begin
            lfsr = lfsr_next(lfsr); rl = lfsr[23:0]; rl[0] = 1'b1;
            lfsr = lfsr_next(lfsr); rr = lfsr[23:0]; rr[0] = 1'b1;
            drive_cycle(1'b1, rl, rr, 1'b1);
            n_random = n_random + 1;
        end

        // 4) pseudo-random pairs with interleaved bubbles; garbage data on
        //    bubble inputs must not leak into held outputs
        for (k = 0; k < 256; k = k + 1) begin
            lfsr = lfsr_next(lfsr); rl = lfsr[23:0];
            lfsr = lfsr_next(lfsr); rr = lfsr[23:0];
            drive_cycle(1'b1, rl, rr, 1'b1);
            n_random = n_random + 1;
            lfsr = lfsr_next(lfsr);
            if (lfsr[3]) begin
                lfsr = lfsr_next(lfsr); rl = lfsr[23:0];
                lfsr = lfsr_next(lfsr); rr = lfsr[23:0];
                drive_cycle(1'b0, rl, rr, 1'b1);
            end
        end

        // 5) back-to-back full throughput, then a long bubble run (hold)
        for (k = 0; k < 32; k = k + 1)
            drive_cycle(1'b1, PCM_MAX - k, PCM_MIN + k, 1'b1);
        for (k = 0; k < 8; k = k + 1)
            drive_cycle(1'b0, PCM_MIN, PCM_MAX, 1'b1);

        // 6) reset flushing in flight: valid data in BOTH stages, reset
        //    asserted mid-stream with valid input still high
        drive_cycle(1'b1, 24'sd1234567, -24'sd7654321, 1'b1);
        drive_cycle(1'b1, -24'sd1,      24'sd1,       1'b1);
        drive_cycle(1'b1, PCM_MAX,      PCM_MIN,      1'b0); // flush both stages
        drive_cycle(1'b1, 24'sd5,       24'sd7,       1'b0); // held in reset
        drive_cycle(1'b0, 24'sd0,       24'sd0,       1'b1); // release, bubble
        drive_cycle(1'b1, -24'sd2,      24'sd3,       1'b1); // recovery
        drive_cycle(1'b1, PCM_MIN,      PCM_MAX,      1'b1);
        // second flush: single-cycle reset with one beat in stage 1 only
        drive_cycle(1'b0, 24'sd0,       24'sd0,       1'b1);
        drive_cycle(1'b1, 24'sd42,      -24'sd42,     1'b1);
        drive_cycle(1'b0, 24'sd0,       24'sd0,       1'b0);
        drive_cycle(1'b1, 24'sd9,       24'sd9,       1'b1);

        // 7) drain pipeline through bubbles
        for (k = 0; k < 4; k = k + 1)
            drive_cycle(1'b0, 24'sd0, 24'sd0, 1'b1);

        // ---- coverage gates: fail if any required class was not exercised ----
        if (n_checked   < 400) die("coverage: too few checked cycles");
        if (n_valid_in  < 300) die("coverage: too few valid inputs");
        if (n_flushed != 2) die("expected two in-flight reset losses");
        if (n_recovered + n_flushed != n_valid_in)
            die("coverage: recovered plus flushed != valid inputs (latency/flush)");
        if (n_extreme   < 20)  die("coverage: extrema not exercised");
        if (n_zero      < 1)   die("coverage: zero pair not exercised");
        if (n_adjacent  < 20)  die("coverage: adjacent pairs not exercised");
        if (n_odd       < 30)  die("coverage: odd pairs not exercised");
        if (n_bubble    < 20)  die("coverage: bubbles not exercised");
        if (n_reset_cyc < 4)   die("coverage: reset cycles not exercised");
        if (n_hold_fwd  < 20)  die("coverage: forward hold not exercised");
        if (n_hold_inv  < 20)  die("coverage: inverse hold not exercised");
        if (n_random    < 300) die("coverage: random pairs not exercised");

        $display("COVERAGE: checked=%0d valid_in=%0d recovered=%0d extreme=%0d zero=%0d adjacent=%0d odd=%0d bubble=%0d reset=%0d random=%0d hold_fwd=%0d hold_inv=%0d",
                 n_checked, n_valid_in, n_recovered, n_extreme, n_zero,
                 n_adjacent, n_odd, n_bubble, n_reset_cyc, n_random,
                 n_hold_fwd, n_hold_inv);
        $display("PASS: tb_ms_roundtrip lossless stereo round trip");
        $finish;
    end

endmodule
`default_nettype wire
