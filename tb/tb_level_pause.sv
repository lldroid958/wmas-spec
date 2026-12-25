// tb/tb_level_pause.sv
// =============================================================================
// tb_level_pause.sv — WMAS Area 7, Task 42: stopped destination clock.
//
// DUT: rtl/cdc_level.sv (Task 35) at main 85f5b17ac9839ff335ef1cf13cc2b233c6d7b16f.
// Sweeps STAGES = 2, 3, 5 with three parallel instances sharing dst_clk,
// dst_rst_n and level_async.
//
// Scenarios:
//   1. Baseline exact edge latency (rise and fall) while the clock runs.
//   2. Destination clock stopped LOW, input toggled multiple times, settled,
//      then restarted; output must freeze during the stop and reach the
//      settled value exactly STAGES rising edges after restart.
//   3. Synchronous reset held LOW across a stop/restart with the input high;
//      output must clear on the first restart edge and refill exactly
//      STAGES edges after release.
//   4. Reset pulses entirely between clock edges (running clock, and while
//      stopped): a synchronous reset must have no effect.
//
// Oracle: sampled shift history. After k total rising edges, level_sync must
// equal the input sampled at edge (k - STAGES), or 0 if that index is at or
// before the last reset-sampling edge. Checked every negedge (after DUT NBA
// updates settle). Pending-transition trackers additionally verify that each
// observed input change appears at the output on exactly the STAGES-th
// sampling edge — never earlier, never later.
//
// Determinism / race freedom: the clock is ticked manually by the single
// stimulus process (no free-running oscillator). Stimulus changes only at
// negedge + 1 ns or while the clock is stopped low. Posedge monitors use
// blocking assignments on private state; the DUT samples inputs that are
// stable at every posedge. Digital RTL simulation only — no analog or
// metastability claims are made or tested.
//
// No parameters and no params/*.yaml files are used by this testbench.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module tb_level_pause;

    // # ASSUMPTION: 10 ns clock period (5 ns half) is a TB choice, not a repo value.
    localparam integer HALF = 5;
    // # ASSUMPTION: 1 ns stimulus offset after negedge keeps drives away from edges.
    localparam integer STEP = 1;
    // # ASSUMPTION: watchdog budget 1 ms of sim time; run needs ~5 us.
    localparam integer WATCHDOG_NS = 1000000;
    // # ASSUMPTION: history depth; run uses < 300 edges, overflow is fatal.
    localparam integer HIST_MAX = 4096;
    // # ASSUMPTION: sweep {2,3,5} comes from the Task 42 dispatch, not params/.
    localparam integer NCFG = 3;
    localparam integer SMAX = 5;

    reg dst_clk;
    reg dst_rst_n;
    reg level_async;

    wire [NCFG-1:0] sync_bus;

    // Scenario coverage (driven only by the single stimulus process).
    integer cov_pause_toggles   = 0;
    integer cov_restarts        = 0;
    integer cov_reset_hold_edges = 0;
    integer cov_inter_edge_pulses = 0;

    genvar gi;
    generate
        for (gi = 0; gi < NCFG; gi = gi + 1) begin : g_dut
            localparam integer S = (gi == 0) ? 2 : ((gi == 1) ? 3 : 5);

            wire w_sync;
            cdc_level #(.STAGES(S)) u_dut (
                .dst_clk     (dst_clk),
                .dst_rst_n   (dst_rst_n),
                .level_async (level_async),
                .level_sync  (w_sync)
            );
            assign sync_bus[gi] = w_sync;

            // ---- sampled shift oracle state (posedge monitor, blocking) ----
            integer edge_cnt        = 0;
            integer last_reset_edge = -1;
            reg     hist [0:HIST_MAX-1];
            reg     prev_rst_n      = 1'b0;

            // ---- exact-latency tracker ----
            integer pend_target = -1;  // total edge count where change must appear
            reg     pend_val    = 1'b0;
            reg     prev_out    = 1'b0;

            // ---- per-instance coverage ----
            integer cov_rise   = 0;
            integer cov_fall   = 0;
            integer cov_checks = 0;

            always @(posedge dst_clk) begin
                if (edge_cnt >= HIST_MAX)
                    $fatal(1, "tb_level_pause: S=%0d history overflow", S);
                hist[edge_cnt] = level_async;
                if (!dst_rst_n) begin
                    last_reset_edge = edge_cnt;
                    pend_target = -1;
                end else begin
                    if (!prev_rst_n) begin
                        // Reset release: refill latency is exactly S edges.
                        pend_target = edge_cnt + S;
                        pend_val    = level_async;
                    end else if (edge_cnt > 0 &&
                                 level_async !== hist[edge_cnt-1]) begin
                        pend_target = edge_cnt + S;
                        pend_val    = level_async;
                    end
                end
                prev_rst_n = dst_rst_n;
                edge_cnt   = edge_cnt + 1;
            end

            // ---- negedge checker: runs after DUT NBA updates settle ----
            integer idx;
            reg     exp_val;
            always @(negedge dst_clk) begin
                if (last_reset_edge >= 0) begin
                    idx = edge_cnt - S;
                    if (idx >= 0 && idx > last_reset_edge)
                        exp_val = hist[idx];
                    else
                        exp_val = 1'b0;
                    if (w_sync !== exp_val)
                        $fatal(1,
                            "tb_level_pause: S=%0d edge_cnt=%0d oracle mismatch: sync=%b expected=%b",
                            S, edge_cnt, w_sync, exp_val);
                    if (pend_target >= 0) begin
                        if (edge_cnt < pend_target) begin
                            if (w_sync !== prev_out)
                                $fatal(1,
                                    "tb_level_pause: S=%0d output changed early at edge_cnt=%0d (target %0d)",
                                    S, edge_cnt, pend_target);
                        end else if (edge_cnt == pend_target) begin
                            if (w_sync !== pend_val)
                                $fatal(1,
                                    "tb_level_pause: S=%0d latency miss at edge_cnt=%0d: sync=%b expected=%b",
                                    S, edge_cnt, w_sync, pend_val);
                            if (prev_out !== pend_val) begin
                                if (pend_val) cov_rise = cov_rise + 1;
                                else          cov_fall = cov_fall + 1;
                            end
                            pend_target = -1;
                        end else begin
                            $fatal(1,
                                "tb_level_pause: S=%0d pending transition overdue", S);
                        end
                    end
                    prev_out   = w_sync;
                    cov_checks = cov_checks + 1;
                end
            end
        end
    endgenerate

    // ---- watchdog ----
    initial begin
        #(WATCHDOG_NS);
        $fatal(1, "tb_level_pause: watchdog timeout after %0d ns", WATCHDOG_NS);
    end

    // ---- deterministic manual clock: one full cycle, ends low + STEP ----
    task automatic tick;
        begin
            #(HALF) dst_clk = 1'b1;
            #(HALF) dst_clk = 1'b0;
            #(STEP);
        end
    endtask

    task automatic ticks(input integer n);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) tick;
        end
    endtask

    // Pause-time check: no edges occur, so the negedge checker cannot run.
    task automatic expect_bus(input [NCFG-1:0] exp_val);
        begin
            if (sync_bus !== exp_val)
                $fatal(1,
                    "tb_level_pause: stopped-clock mismatch: sync_bus=%b expected=%b",
                    sync_bus, exp_val);
        end
    endtask

    // ---- stimulus ----
    initial begin
        dst_clk     = 1'b0;
        dst_rst_n   = 1'b0;
        level_async = 1'b0;

        // Phase 0: synchronous reset applied on real edges, then release.
        ticks(3);
        expect_bus(3'b000);
        dst_rst_n = 1'b1;
        ticks(2);

        // Phase 1: baseline exact latency, rise and fall, twice each.
        // Spacing (SMAX+3 edges) keeps at most one transition in flight.
        level_async = 1'b1; ticks(SMAX + 3);
        expect_bus(3'b111);
        level_async = 1'b0; ticks(SMAX + 3);
        expect_bus(3'b000);
        level_async = 1'b1; ticks(SMAX + 3);
        level_async = 1'b0; ticks(SMAX + 3);

        // Phase 2: clock stopped LOW (tick ends low), input toggled several
        // times, settled high, then restarted. Output must freeze, then
        // reach 1 exactly S edges after the first restart edge.
        expect_bus(3'b000);
        // # ASSUMPTION: inter-toggle delays while stopped are arbitrary TB values.
        level_async = 1'b1; #7;  expect_bus(3'b000);
        level_async = 1'b0; #3;  expect_bus(3'b000);
        level_async = 1'b1; #5;  expect_bus(3'b000);
        level_async = 1'b0; #2;  expect_bus(3'b000);
        level_async = 1'b1; #11; expect_bus(3'b000);
        cov_pause_toggles = cov_pause_toggles + 5;
        // # ASSUMPTION: 20 ns settle time before restart is a TB choice.
        #20;
        expect_bus(3'b000);
        ticks(1);                       // first restart edge samples 1
        expect_bus(3'b000);             // S >= 2: nothing visible yet
        ticks(SMAX + 2);
        expect_bus(3'b111);
        cov_restarts = cov_restarts + 1;
        level_async = 1'b0; ticks(SMAX + 3);
        expect_bus(3'b000);

        // Phase 2b: same pause scenario settling LOW with outputs high.
        level_async = 1'b1; ticks(SMAX + 3);
        expect_bus(3'b111);
        level_async = 1'b0; #4; expect_bus(3'b111);
        level_async = 1'b1; #6; expect_bus(3'b111);
        level_async = 1'b0; #9; expect_bus(3'b111);
        cov_pause_toggles = cov_pause_toggles + 3;
        #20;
        ticks(SMAX + 3);
        expect_bus(3'b000);
        cov_restarts = cov_restarts + 1;

        // Phase 3: synchronous reset held across stop/restart, input high.
        level_async = 1'b1; ticks(SMAX + 3);
        expect_bus(3'b111);
        dst_rst_n = 1'b0;               // clock stopped low: no clear yet
        level_async = 1'b0; #4; expect_bus(3'b111);
        level_async = 1'b1; #6; expect_bus(3'b111);
        level_async = 1'b0; #3; expect_bus(3'b111);
        level_async = 1'b1; #9; expect_bus(3'b111);
        cov_pause_toggles = cov_pause_toggles + 4;
        #20;
        ticks(1);                       // first restart edge applies reset
        expect_bus(3'b000);
        ticks(3);                       // reset held: stays 0 despite input 1
        expect_bus(3'b000);
        cov_reset_hold_edges = cov_reset_hold_edges + 4;
        cov_restarts = cov_restarts + 1;
        dst_rst_n = 1'b1;               // release at negedge + STEP
        ticks(SMAX + 3);                // refill: exactly S edges per instance
        expect_bus(3'b111);

        // Phase 4: reset pulse entirely between edges, clock RUNNING.
        // We are at negedge + STEP; pulse fits before the next posedge.
        // # ASSUMPTION: 2 ns pulse width fits the 4 ns negedge->posedge window.
        dst_rst_n = 1'b0; #2; dst_rst_n = 1'b1;
        cov_inter_edge_pulses = cov_inter_edge_pulses + 1;
        ticks(SMAX + 3);
        expect_bus(3'b111);             // synchronous reset: no effect

        // Phase 5: reset pulse entirely while clock stopped LOW.
        dst_rst_n = 1'b0; #3; dst_rst_n = 1'b1; #4;
        cov_inter_edge_pulses = cov_inter_edge_pulses + 1;
        expect_bus(3'b111);
        ticks(SMAX + 3);
        expect_bus(3'b111);

        // Return to a clean low state.
        level_async = 1'b0; ticks(SMAX + 3);
        expect_bus(3'b000);

        // ---- coverage gates ----
        // # ASSUMPTION: minimum coverage counts below are TB requirements,
        //   not repo/params values.
        if (cov_pause_toggles < 12)
            $fatal(1, "tb_level_pause: pause toggles coverage %0d < 12",
                   cov_pause_toggles);
        if (cov_restarts < 3)
            $fatal(1, "tb_level_pause: restart coverage %0d < 3", cov_restarts);
        if (cov_reset_hold_edges < 4)
            $fatal(1, "tb_level_pause: reset-held edges coverage %0d < 4",
                   cov_reset_hold_edges);
        if (cov_inter_edge_pulses < 2)
            $fatal(1, "tb_level_pause: inter-edge reset pulses coverage %0d < 2",
                   cov_inter_edge_pulses);
        if (g_dut[0].cov_rise < 2 || g_dut[0].cov_fall < 2 ||
            g_dut[1].cov_rise < 2 || g_dut[1].cov_fall < 2 ||
            g_dut[2].cov_rise < 2 || g_dut[2].cov_fall < 2)
            $fatal(1, "tb_level_pause: per-stage latency coverage too low");
        if (g_dut[0].cov_checks < 30 ||
            g_dut[1].cov_checks < 30 ||
            g_dut[2].cov_checks < 30)
            $fatal(1, "tb_level_pause: oracle check coverage too low");

        $display("tb_level_pause coverage: pause_toggles=%0d restarts=%0d reset_hold_edges=%0d inter_edge_pulses=%0d",
                 cov_pause_toggles, cov_restarts, cov_reset_hold_edges,
                 cov_inter_edge_pulses);
        $display("tb_level_pause S=2: rise=%0d fall=%0d checks=%0d edges=%0d",
                 g_dut[0].cov_rise, g_dut[0].cov_fall,
                 g_dut[0].cov_checks, g_dut[0].edge_cnt);
        $display("tb_level_pause S=3: rise=%0d fall=%0d checks=%0d edges=%0d",
                 g_dut[1].cov_rise, g_dut[1].cov_fall,
                 g_dut[1].cov_checks, g_dut[1].edge_cnt);
        $display("tb_level_pause S=5: rise=%0d fall=%0d checks=%0d edges=%0d",
                 g_dut[2].cov_rise, g_dut[2].cov_fall,
                 g_dut[2].cov_checks, g_dut[2].edge_cnt);
        $display("PASS: tb_level_pause STAGES sweep 2/3/5 stopped-clock, exact latency, reset scenarios");
        $finish;
    end

endmodule

`default_nettype wire
