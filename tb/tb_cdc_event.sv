// =============================================================================
// tb/tb_cdc_event.sv — standalone self-checking bench for rtl/cdc_event.sv
//   (Area 7 single-event CDC toggle bridge, Task 32). Simulation only.
//
// Build/run (from repo root):
//   iverilog -g2012 -s tb_cdc_event -o cdc_event.vvp rtl/cdc_event.sv tb/tb_cdc_event.sv
//   vvp cdc_event.vvp
// Success marker on stdout: "CDC_EVENT_TB_PASS". Any check failure or the
// global watchdog calls $fatal (non-zero exit). Driven by tb/test_cdc_event.py.
//
// Two DUT configs exercised concurrently:
//   cfg 0: dst FASTER than src, fractional phase offset.
//   cfg 1: dst SLOWER than src, fractional phase offset.
// The fractional offsets keep src/dst posedges from coinciding, which also
// removes scoreboard read/write races between the two clock domains.
//
// Checks: reset/idle, single event, sustained back-to-back traffic, gapped
// traffic, idle (no phantom), mid-transfer coordinated flush + staggered
// restart with no phantom transfers, and post-flush traffic. A per-config
// scoreboard asserts: every dst_pulse maps to a distinct prior accept
// (no phantom/duplicate), dst_pulse is exactly 1 dst cycle wide, and
// src_ready deasserts on the cycle after every accept (round-trip busy).
//
// # ASSUMPTION: clock periods/phase offsets below are TB choices, not params.
// # ASSUMPTION: event counts (1/40/10/1) and idle/flush cycle budgets are TB
//   choices, not repo values.
// # ASSUMPTION: flush protocol mirrors rtl/cdc_event.sv header — assert both
//   resets with both clocks running, hold >= SYNC_STAGES+1 cycles, release
//   dst first then src, src_valid held 0 until both domains are released.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_cdc_event;

    localparam integer NCFG = 2;
    localparam integer STAGES = 2;          // matches cdc_event default
    localparam integer HOLD = STAGES + 1;   // min reset hold / stagger cycles

    // # ASSUMPTION: src half-periods 5.0/3.0 ns; dst half-periods 2.0/13.0 ns;
    // dst phase offsets 1.3/7.9 ns (TB choices; fractional -> no edge align).
    reg [NCFG-1:0] src_clk;
    reg [NCFG-1:0] dst_clk;
    reg [NCFG-1:0] src_rst_n;
    reg [NCFG-1:0] dst_rst_n;
    reg [NCFG-1:0] src_valid;
    wire [NCFG-1:0] src_ready;
    wire [NCFG-1:0] dst_pulse;

    integer acc_cnt [0:NCFG-1];   // accepts (src domain)
    integer pls_cnt [0:NCFG-1];   // dst_pulse count (dst domain)
    reg [NCFG-1:0] chk_busy;
    reg [NCFG-1:0] pulse_d1;

    // Use constant bit selects for portable edge detection in Icarus.
    task automatic src_rise(input integer c);
        if (c == 0) @(posedge src_clk[0]); else @(posedge src_clk[1]);
    endtask

    task automatic src_fall(input integer c);
        if (c == 0) @(negedge src_clk[0]); else @(negedge src_clk[1]);
    endtask

    task automatic dst_rise(input integer c);
        if (c == 0) @(posedge dst_clk[0]); else @(posedge dst_clk[1]);
    endtask

    task automatic dst_fall(input integer c);
        if (c == 0) @(negedge dst_clk[0]); else @(negedge dst_clk[1]);
    endtask

    genvar gi;
    generate
        for (gi = 0; gi < NCFG; gi = gi + 1) begin : g_cfg
            cdc_event #(.SYNC_STAGES(STAGES)) u_dut (
                .src_clk   (src_clk[gi]),
                .src_rst_n (src_rst_n[gi]),
                .src_valid (src_valid[gi]),
                .src_ready (src_ready[gi]),
                .dst_clk   (dst_clk[gi]),
                .dst_rst_n (dst_rst_n[gi]),
                .dst_pulse (dst_pulse[gi])
            );

            initial begin
                src_clk[gi] = 1'b0;
                forever #(gi == 0 ? 5.0 : 3.0) src_clk[gi] = ~src_clk[gi];
            end
            initial begin
                dst_clk[gi] = 1'b0;
                #(gi == 0 ? 1.3 : 7.9);
                forever #(gi == 0 ? 2.0 : 13.0) dst_clk[gi] = ~dst_clk[gi];
            end

            // src scoreboard: count accepts; src_ready must fall next cycle.
            always @(posedge src_clk[gi]) begin
                if (src_rst_n[gi]) begin
                    if (chk_busy[gi] && src_ready[gi])
                        $fatal(1, "cfg%0d: src_ready did not deassert after accept", gi);
                    chk_busy[gi] = 1'b0;
                    if (src_valid[gi] && src_ready[gi]) begin
                        acc_cnt[gi] = acc_cnt[gi] + 1;
                        chk_busy[gi] = 1'b1;
                    end
                end else begin
                    chk_busy[gi] = 1'b0;
                end
            end

            // dst scoreboard: 1-cycle pulse width; no phantom/duplicate.
            always @(posedge dst_clk[gi]) begin
                if (dst_rst_n[gi]) begin
                    if (pulse_d1[gi] && dst_pulse[gi])
                        $fatal(1, "cfg%0d: dst_pulse wider than 1 dst cycle", gi);
                    pulse_d1[gi] = dst_pulse[gi];
                    if (dst_pulse[gi]) begin
                        if (pls_cnt[gi] >= acc_cnt[gi])
                            $fatal(1, "cfg%0d: phantom/duplicate dst_pulse (pls=%0d acc=%0d)",
                                   gi, pls_cnt[gi], acc_cnt[gi]);
                        pls_cnt[gi] = pls_cnt[gi] + 1;
                    end
                end else begin
                    pulse_d1[gi] = 1'b0;
                end
            end
        end
    endgenerate

    // ---- stimulus / check tasks (top-level, indexed by config) --------------
    task automatic send_events(input integer c, input integer n, input integer gap);
        integer k, j;
        begin
            for (k = 0; k < n; k = k + 1) begin
                src_fall(c);
                src_valid[c] = 1'b1;
                src_rise(c);
                while (!src_ready[c]) src_rise(c);
                src_fall(c);
                src_valid[c] = 1'b0;
                for (j = 0; j < gap; j = j + 1) src_fall(c);
            end
        end
    endtask

    // Sustained traffic: hold src_valid high for n accepts (back-to-back).
    // Reset-aware: drives valid only while out of reset, so a concurrent
    // flush cannot race a stale valid drive.
    task automatic send_burst(input integer c, input integer n);
        integer sent;
        begin
            sent = 0;
            src_fall(c);
            while (sent < n) begin
                src_valid[c] = src_rst_n[c];
                src_rise(c);
                if (src_rst_n[c] && src_ready[c]) sent = sent + 1;
                src_fall(c);
            end
            src_valid[c] = 1'b0;
        end
    endtask

    task automatic wait_drain(input integer c, input integer max_cycles);
        integer k;
        begin
            k = 0;
            while ((pls_cnt[c] != acc_cnt[c]) && (k < max_cycles)) begin
                src_rise(c);
                k = k + 1;
            end
            if (pls_cnt[c] != acc_cnt[c])
                $fatal(1, "cfg%0d: drain timeout acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);
        end
    endtask

    task automatic idle_check(input integer c, input integer cycles);
        integer a0, p0, k;
        begin
            a0 = acc_cnt[c];
            p0 = pls_cnt[c];
            for (k = 0; k < cycles; k = k + 1) begin
                src_rise(c);
                if (dst_pulse[c])
                    $fatal(1, "cfg%0d: dst_pulse during idle", c);
            end
            if ((acc_cnt[c] != a0) || (pls_cnt[c] != p0))
                $fatal(1, "cfg%0d: counts changed during idle", c);
        end
    endtask

    // Coordinated flush: assert both resets with both clocks running, hold
    // >= HOLD cycles each. Caller clears scoreboards after this returns.
    task automatic flush_assert(input integer c);
        integer k;
        begin
            src_rst_n[c] = 1'b0;
            dst_rst_n[c] = 1'b0;
            for (k = 0; k < HOLD + 2; k = k + 1) src_rise(c);
            for (k = 0; k < HOLD + 2; k = k + 1) dst_rise(c);
        end
    endtask

    // Staggered restart: dst first, then src; src_valid stays 0 throughout.
    task automatic restart_release(input integer c);
        integer k;
        begin
            dst_fall(c);
            dst_rst_n[c] = 1'b1;
            for (k = 0; k < HOLD; k = k + 1) dst_rise(c);
            src_fall(c);
            src_rst_n[c] = 1'b1;
            src_rise(c);
            if (!src_ready[c])
                $fatal(1, "cfg%0d: src_ready not high after restart", c);
        end
    endtask

    task automatic scenario(input integer c);
        integer base;
        begin
            // reset + idle
            src_valid[c] = 1'b0;
            src_rst_n[c] = 1'b0;
            dst_rst_n[c] = 1'b0;
            repeat (12) src_rise(c);
            repeat (12) dst_rise(c);
            if (dst_pulse[c]) $fatal(1, "cfg%0d: dst_pulse during reset", c);
            restart_release(c);
            idle_check(c, 40);
            if ((acc_cnt[c] != 0) || (pls_cnt[c] != 0))
                $fatal(1, "cfg%0d: nonzero counts after reset/idle", c);

            // single event
            send_events(c, 1, 0);
            wait_drain(c, 200);
            if ((acc_cnt[c] != 1) || (pls_cnt[c] != 1))
                $fatal(1, "cfg%0d: single event acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);

            // sustained back-to-back traffic
            send_burst(c, 40);
            wait_drain(c, 2000);
            if ((acc_cnt[c] != 41) || (pls_cnt[c] != 41))
                $fatal(1, "cfg%0d: burst acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);

            // gapped traffic
            send_events(c, 10, 3);
            wait_drain(c, 2000);
            if ((acc_cnt[c] != 51) || (pls_cnt[c] != 51))
                $fatal(1, "cfg%0d: gapped acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);

            // idle: no phantom
            idle_check(c, 100);

            // mid-transfer flush: start a burst, flush after >= 2 accepts.
            base = acc_cnt[c];
            send_burst(c, 2);
            if (acc_cnt[c] != base + 2 || pls_cnt[c] >= acc_cnt[c])
                $fatal(1, "cfg%0d: expected outstanding event before flush", c);
            flush_assert(c);
            acc_cnt[c] = 0;
            pls_cnt[c] = 0;
            restart_release(c);
            idle_check(c, 60);   // no phantom transfers after restart
            if ((acc_cnt[c] != 0) || (pls_cnt[c] != 0))
                $fatal(1, "cfg%0d: phantom after flush/restart", c);

            // post-flush traffic still works
            send_events(c, 1, 0);
            wait_drain(c, 200);
            if ((acc_cnt[c] != 1) || (pls_cnt[c] != 1))
                $fatal(1, "cfg%0d: post-flush event acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);
            $display("CFG%0d PASS (faster_dst=%0d)", c, (c == 0));
        end
    endtask

    initial begin
        integer c;
        for (c = 0; c < NCFG; c = c + 1) begin
            acc_cnt[c] = 0;
            pls_cnt[c] = 0;
        end
        chk_busy = {NCFG{1'b0}};
        pulse_d1 = {NCFG{1'b0}};
        fork
            scenario(0);
            scenario(1);
        join
        for (c = 0; c < NCFG; c = c + 1)
            if (acc_cnt[c] != pls_cnt[c])
                $fatal(1, "cfg%0d: final acc=%0d != pls=%0d", c, acc_cnt[c], pls_cnt[c]);
        $display("CDC_EVENT_TB_PASS");
        $finish;
    end

    // global watchdog timeout
    initial begin
        #5000000;
        $fatal(1, "TB timeout");
    end

endmodule
`default_nettype wire
