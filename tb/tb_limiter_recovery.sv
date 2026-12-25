// =============================================================================
// tb_limiter_recovery.sv — Task 45: limiter burst recovery (M2 C4).
// Target: rtl/safety_limiter_clip.sv @ 85f5b17ac9839ff335ef1cf13cc2b233c6d7b16f
// Checks, per documented update semantics (gain updates only on accepted
// samples, reset restores g = UNITY):
//   * bit-exact y_out / gain_q123 vs an integer model of LimiterFixed.step
//   * latency 27 clocks accept -> out_valid, single-cycle pulse, II 28
//   * identical accepted sequence with vs without idle gaps (from reset)
//   * mid-burst reset: aborted sample produces no output, full replay of the
//     same sequence is bit-identical (repeatability)
//   * output bounds |y_out| <= 2^22, 0 < gain <= 2^23, ready respected
// Race-free discipline: stimulus drives on negedge only; monitor samples on
// posedge + STEP (after NBA settle). Global watchdog + per-send timeout.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_limiter_recovery;

    localparam integer W        = 24;
    localparam integer STEP     = 1;      // # ASSUMPTION: post-NBA settle delay (ns), not a repo value
    localparam integer HALF     = 5;      // # ASSUMPTION: half clock period (ns), repo gives no clock spec
    localparam integer WD_CYC   = 100000; // # ASSUMPTION: global watchdog budget in clocks
    localparam integer SEND_TO  = 200;    // # ASSUMPTION: per-sample ready-wait timeout in clocks
    localparam integer N        = 20;     // # ASSUMPTION: stimulus sequence length
    localparam integer NABORT   = 7;      // # ASSUMPTION: samples accepted before mid-burst reset

    localparam [63:0] UNITY64 = 64'd8388608;      // 2^23
    localparam [63:0] TWO46   = 64'd70368744177664;
    localparam [63:0] ATK64   = 64'd2059843674;
    localparam [63:0] REL64   = 64'd2146589050;

    reg clk;
    reg rst_n;
    reg in_valid;
    reg signed [W-1:0] l_in;
    wire in_ready;
    wire out_valid;
    wire signed [W-1:0] y_out;
    wire [23:0] gain_q123;

    safety_limiter_clip #(.W(W)) dut (
        .clk(clk), .rst_n(rst_n),
        .in_valid(in_valid), .l_in(l_in), .in_ready(in_ready),
        .out_valid(out_valid), .y_out(y_out), .gain_q123(gain_q123)
    );

    initial clk = 1'b0;
    always #HALF clk = ~clk;

    // ------------------------------------------------------------------
    // Stimulus sequence: alternating overload signs, silence, threshold
    // neighbors (|L| = 2^22 and 2^22 +/- 1), plus full-scale extremes.
    // ------------------------------------------------------------------
    reg signed [23:0] seq [0:N-1];
    initial begin
        seq[0]  = 24'sd0;         // silence, g stays UNITY
        seq[1]  = 24'sd4194304;   // +2^22   threshold: |x2| == 2^23
        seq[2]  = -24'sd4194304;  // -2^22
        seq[3]  = 24'sd4194305;   // +2^22+1 first limiting sample
        seq[4]  = -24'sd4194305;  // -2^22-1
        seq[5]  = 24'sd8388607;   // +full scale - 1
        seq[6]  = -24'sd8388608;  // -full scale (min int24)
        seq[7]  = 24'sd0;         // silence during release
        seq[8]  = 24'sd6000000;
        seq[9]  = -24'sd6000000;
        seq[10] = 24'sd1;
        seq[11] = -24'sd1;
        seq[12] = 24'sd4194303;   // +2^22-1 below threshold
        seq[13] = -24'sd4194303;  // -2^22+1
        seq[14] = 24'sd8388607;
        seq[15] = -24'sd8388608;
        seq[16] = 24'sd0;
        seq[17] = 24'sd5000000;
        seq[18] = -24'sd7000000;
        seq[19] = 24'sd4194305;
    end

    // ------------------------------------------------------------------
    // Bit-exact model of the documented update semantics (64-bit math).
    // g_model updates only on accepted samples; reset restores UNITY.
    // ------------------------------------------------------------------
    reg signed [63:0] g_model;

    task automatic model_step(input signed [23:0] l,
                              output reg signed [63:0] y,
                              output reg signed [63:0] gnew);
        reg signed [63:0] x2, p, mag, y2, ay2;
        reg signed [63:0] ax, desired, coeff, blend;
        begin
            x2 = l;                 // sign-extends to 64 bits
            x2 = x2 * 64'sd2;
            ax = (x2 < 0) ? -x2 : x2;
            if (ax <= 64'sd8388608)
                desired = 64'sd8388608;
            else
                desired = $signed(TWO46 / ax[63:0]); // floor(2^46/|x2|), < 2^23 here
            coeff = (desired < g_model) ? $signed(ATK64) : $signed(REL64);
            blend = coeff * g_model
                  + (64'sd2147483648 - coeff) * desired;
            gnew  = (blend + 64'sd1073741824) >>> 31;  // RH_A(/2^31), blend >= 0
            p     = x2 * gnew;
            mag   = (p < 0) ? -p : p;
            y2    = (mag + 64'sd4194304) >>> 23;       // RH_A(/2^23)
            if (p < 0) y2 = -y2;
            if (y2 >  64'sd8388608) y2 =  64'sd8388608;
            if (y2 < -64'sd8388608) y2 = -64'sd8388608;
            ay2 = (y2 < 0) ? -y2 : y2;
            y   = (ay2 + 64'sd1) >>> 1;                // RH_A(/2)
            if (y2 < 0) y = -y;
        end
    endtask

    // ------------------------------------------------------------------
    // Scoreboard: at most one sample in flight (II 28 > latency 27),
    // depth 8 for safety. due = accept cycle + 27.
    // ------------------------------------------------------------------
    reg signed [63:0] exp_y   [0:7];
    reg signed [63:0] exp_g   [0:7];
    integer exp_due [0:7];
    integer q_wr, q_rd, q_cnt;

    integer cyc;
    integer last_accept;
    integer phase;            // 0 idle/reset, 1 gapless A, 2 gapped B, 3 abort C, 4 replay C
    integer idx_a, idx_b, idx_c;

    // recorded results of phase A for equivalence / repeatability compares
    reg signed [23:0] runA_y [0:N-1];
    reg [23:0]        runA_g [0:N-1];

    // coverage counters
    integer n_accept, n_out, n_pos_over, n_neg_over, n_silence, n_thresh;
    integer n_gap_idles, n_busy_waits, n_resets, n_ii28, n_abort_flushed;

    // monitor: posedge + STEP, after NBA settle; inputs were driven on the
    // preceding negedge and are stable across this posedge.
    always @(posedge clk) begin : monitor
        reg signed [63:0] my, mg;
        reg signed [23:0] s;
        reg ready_at_edge;
        ready_at_edge = in_ready; // Capture before the state transition.
        #STEP;
        cyc = cyc + 1;
        if (cyc > WD_CYC)
            $fatal(1, "WATCHDOG: exceeded %0d clocks (phase %0d)", WD_CYC, phase);
        if (!rst_n) begin
            if (out_valid !== 1'b0)
                $fatal(1, "cyc %0d: out_valid asserted during reset", cyc);
            if (in_ready !== 1'b1)
                $fatal(1, "cyc %0d: in_ready not high during reset", cyc);
            if (q_cnt != 0) n_abort_flushed = n_abort_flushed + q_cnt;
            q_wr = 0; q_rd = 0; q_cnt = 0;
            g_model = UNITY64;
            last_accept = -1000;
        end else begin
            // accept handshake (driver guarantees in_valid only when ready)
            if (in_valid === 1'b1) begin
                if (ready_at_edge !== 1'b1)
                    $fatal(1, "cyc %0d: in_valid asserted while in_ready low", cyc);
                s = l_in;
                model_step(s, my, mg);
                g_model = mg;
                if (q_cnt >= 8)
                    $fatal(1, "cyc %0d: scoreboard overflow", cyc);
                exp_y[q_wr] = my;
                exp_g[q_wr] = mg;
                exp_due[q_wr] = cyc + 27;
                q_wr = (q_wr + 1) % 8;
                q_cnt = q_cnt + 1;
                n_accept = n_accept + 1;
                if (s == 0) n_silence = n_silence + 1;
                if (s > 24'sd4194304)  n_pos_over = n_pos_over + 1;
                if (s < -24'sd4194304) n_neg_over = n_neg_over + 1;
                if (s == 24'sd4194304 || s == -24'sd4194304 ||
                    s == 24'sd4194305 || s == -24'sd4194305 ||
                    s == 24'sd4194303 || s == -24'sd4194303)
                    n_thresh = n_thresh + 1;
                if (phase == 1 || phase == 4) begin
                    if (last_accept > 0) begin
                        if (cyc - last_accept != 28)
                            $fatal(1, "cyc %0d: gapless II=%0d, expected 28",
                                   cyc, cyc - last_accept);
                        n_ii28 = n_ii28 + 1;
                    end
                end
                last_accept = cyc;
            end
            // output pulse
            if (out_valid === 1'b1) begin
                if (q_cnt == 0)
                    $fatal(1, "cyc %0d: spurious out_valid (no sample in flight)", cyc);
                if (cyc != exp_due[q_rd])
                    $fatal(1, "cyc %0d: out_valid latency %0d, expected 27",
                           cyc, cyc - (exp_due[q_rd] - 27));
                if (y_out !== exp_y[q_rd][23:0])
                    $fatal(1, "cyc %0d: y_out=%0d expected %0d", cyc, y_out, exp_y[q_rd]);
                if (gain_q123 !== exp_g[q_rd][23:0])
                    $fatal(1, "cyc %0d: gain=%0d expected %0d", cyc, gain_q123, exp_g[q_rd]);
                if (y_out > 24'sd4194304 || y_out < -24'sd4194304)
                    $fatal(1, "cyc %0d: |y_out| bound violated: %0d", cyc, y_out);
                if (gain_q123 == 24'd0 || gain_q123 > 24'd8388608)
                    $fatal(1, "cyc %0d: gain bound violated: %0d", cyc, gain_q123);
                n_out = n_out + 1;
                if (phase == 1) begin
                    runA_y[idx_a] = y_out;
                    runA_g[idx_a] = gain_q123;
                    idx_a = idx_a + 1;
                end else if (phase == 2) begin
                    if (y_out !== runA_y[idx_b] || gain_q123 !== runA_g[idx_b])
                        $fatal(1, "cyc %0d: gapped sample %0d differs: y=%0d/%0d g=%0d/%0d",
                               cyc, idx_b, y_out, runA_y[idx_b], gain_q123, runA_g[idx_b]);
                    idx_b = idx_b + 1;
                end else if (phase == 4) begin
                    if (y_out !== runA_y[idx_c] || gain_q123 !== runA_g[idx_c])
                        $fatal(1, "cyc %0d: post-reset replay sample %0d differs: y=%0d/%0d g=%0d/%0d",
                               cyc, idx_c, y_out, runA_y[idx_c], gain_q123, runA_g[idx_c]);
                    idx_c = idx_c + 1;
                end
                q_rd = (q_rd + 1) % 8;
                q_cnt = q_cnt - 1;
            end else if (out_valid !== 1'b0) begin
                $fatal(1, "cyc %0d: out_valid is X/Z", cyc);
            end
        end
    end

    // ------------------------------------------------------------------
    // Driver utilities (negedge-only stimulus)
    // ------------------------------------------------------------------
    task automatic do_reset;
        integer k;
        begin
            @(negedge clk);
            in_valid = 1'b0;
            l_in = 24'sd0;
            rst_n = 1'b0;
            for (k = 0; k < 3; k = k + 1) @(negedge clk);
            rst_n = 1'b1;
            n_resets = n_resets + 1;
            @(negedge clk);
            if (in_ready !== 1'b1)
                $fatal(1, "in_ready not high after reset release");
            if (out_valid !== 1'b0 || y_out !== 24'sd0 || gain_q123 !== 24'd8388608)
                $fatal(1, "reset state wrong: ov=%b y=%0d g=%0d", out_valid, y_out, gain_q123);
        end
    endtask

    // Accept one sample; respects in_ready; optional idle gap afterwards.
    task automatic send(input signed [23:0] s, input integer gap);
        integer waited;
        integer k;
        begin
            waited = 0;
            @(negedge clk);
            while (in_ready !== 1'b1) begin
                n_busy_waits = n_busy_waits + 1;
                waited = waited + 1;
                if (waited > SEND_TO)
                    $fatal(1, "send timeout: in_ready low for %0d clocks", waited);
                @(negedge clk);
            end
            in_valid = 1'b1;
            l_in = s;
            @(negedge clk);       // posedge in between performed the accept
            in_valid = 1'b0;
            l_in = 24'sd0;
            if (gap > 0) wait (in_ready === 1'b1); // Only count idle time after processing.
            for (k = 0; k < gap; k = k + 1) begin
                @(negedge clk);
                n_gap_idles = n_gap_idles + 1;
            end
        end
    endtask

    task automatic wait_idle;
        integer waited;
        begin
            waited = 0;
            @(negedge clk);
            while (q_cnt != 0) begin
                waited = waited + 1;
                if (waited > SEND_TO)
                    $fatal(1, "wait_idle timeout: %0d outputs pending", q_cnt);
                @(negedge clk);
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Main scenario
    // ------------------------------------------------------------------
    integer i;
    initial begin
        cyc = 0; last_accept = -1000; phase = 0;
        idx_a = 0; idx_b = 0; idx_c = 0;
        q_wr = 0; q_rd = 0; q_cnt = 0;
        g_model = UNITY64;
        n_accept = 0; n_out = 0; n_pos_over = 0; n_neg_over = 0;
        n_silence = 0; n_thresh = 0; n_gap_idles = 0; n_busy_waits = 0;
        n_resets = 0; n_ii28 = 0; n_abort_flushed = 0;
        rst_n = 1'b0; in_valid = 1'b0; l_in = 24'sd0;

        // Phase A: gapless burst from reset (II must be exactly 28)
        do_reset;
        phase = 1;
        for (i = 0; i < N; i = i + 1) send(seq[i], 0);
        wait_idle;
        if (idx_a != N) $fatal(1, "phase A: %0d outputs, expected %0d", idx_a, N);

        // Phase B: same accepted sequence from reset, with idle gaps.
        // Gain updates only on accept, so results must be bit-identical.
        do_reset;
        phase = 2;
        for (i = 0; i < N; i = i + 1) send(seq[i], 3 + (i % 4) * 5);
        wait_idle;
        if (idx_b != N) $fatal(1, "phase B: %0d outputs, expected %0d", idx_b, N);

        // Phase C: mid-burst reset. Accept NABORT samples, let the last one
        // get partway through the pipeline, then reset while busy.
        do_reset;
        phase = 3;
        for (i = 0; i < NABORT - 1; i = i + 1) send(seq[i], 0);
        send(seq[NABORT-1], 0);
        @(negedge clk); @(negedge clk); @(negedge clk); // 3 clocks into processing
        if (in_ready !== 1'b0)
            $fatal(1, "phase C: expected DUT busy before mid-burst reset");
        @(negedge clk);
        in_valid = 1'b0;
        rst_n = 1'b0;                       // abort in flight
        for (i = 0; i < 3; i = i + 1) @(negedge clk);
        rst_n = 1'b1;
        n_resets = n_resets + 1;
        @(negedge clk);
        if (in_ready !== 1'b1 || out_valid !== 1'b0)
            $fatal(1, "phase C: bad state after mid-burst reset");
        // no output may appear for the aborted sample
        for (i = 0; i < 40; i = i + 1) begin
            @(negedge clk);
            if (out_valid !== 1'b0)
                $fatal(1, "phase C: spurious out_valid after mid-burst reset");
        end
        if (q_cnt != 0) $fatal(1, "phase C: scoreboard not flushed by reset");

        // Phase C replay: full identical gapless sequence must reproduce A.
        phase = 4;
        for (i = 0; i < N; i = i + 1) send(seq[i], 0);
        wait_idle;
        if (idx_c != N) $fatal(1, "phase C replay: %0d outputs, expected %0d", idx_c, N);
        phase = 0;

        // Coverage gates (minimums derived from the stimulus plan)
        if (n_accept != 3*N + NABORT)
            $fatal(1, "coverage: accepts=%0d expected %0d", n_accept, 3*N + NABORT);
        if (n_out != 3*N + NABORT - 1)
            $fatal(1, "coverage: outputs=%0d expected %0d", n_out, 3*N + NABORT - 1);
        if (n_pos_over < 3 || n_neg_over < 3)
            $fatal(1, "coverage: overload signs pos=%0d neg=%0d", n_pos_over, n_neg_over);
        if (n_silence < 3)  $fatal(1, "coverage: silence=%0d", n_silence);
        if (n_thresh < 6)   $fatal(1, "coverage: threshold neighbors=%0d", n_thresh);
        if (n_gap_idles < 30) $fatal(1, "coverage: gap idles=%0d", n_gap_idles);
        if (n_busy_waits < 3*(N-1))
            $fatal(1, "coverage: busy waits=%0d", n_busy_waits);
        if (n_ii28 < 2*(N-1)) $fatal(1, "coverage: II28=%0d", n_ii28);
        if (n_resets < 4)   $fatal(1, "coverage: resets=%0d", n_resets);
        if (n_abort_flushed < 1)
            $fatal(1, "coverage: no in-flight sample aborted by reset");

        $display("PASS: tb_limiter_recovery accepts=%0d outputs=%0d pos_over=%0d neg_over=%0d silence=%0d thresh=%0d gap_idles=%0d busy_waits=%0d ii28=%0d resets=%0d aborted=%0d cycles=%0d",
                 n_accept, n_out, n_pos_over, n_neg_over, n_silence, n_thresh,
                 n_gap_idles, n_busy_waits, n_ii28, n_resets, n_abort_flushed, cyc);
        $finish;
    end

endmodule
`default_nettype wire
