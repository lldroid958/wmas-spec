// =============================================================================
// tb/tb_event_pause.sv — standalone self-checking bench for rtl/cdc_event.sv
//   (Area 7 single-event CDC toggle bridge, Task 39: clock pauses during the
//   event handshake). Simulation only; RTL is instantiated unmodified.
//
// Build/run (from repo root):
//   iverilog -g2012 -s tb_event_pause -o event_pause.vvp rtl/cdc_event.sv tb/tb_event_pause.sv
//   vvp event_pause.vvp
// Success marker on stdout: "EVENT_PAUSE_TB_PASS". Any check failure or the
// global watchdog calls $fatal (non-zero exit). Driven by tb/test_event_pause.py.
//
// Two DUT configs exercised concurrently (same clock choices as tb_cdc_event):
//   cfg 0: dst FASTER than src, fractional phase offset.
//   cfg 1: dst SLOWER than src, fractional phase offset.
// Fractional offsets keep src/dst posedges from coinciding (race-free
// scoreboard sampling and glitch-free pause points).
//
// Each config runs BOTH pause scenarios separately, outside reset:
//   A) DST pause AFTER acceptance: dst_clk freezes in the same time step as
//      the accept posedge, before any dst edge can sample the new req toggle.
//      Pending src_valid is held per valid/ready protocol. While paused:
//      src_ready stays low, no premature accept, zero dst pulses, dst edge
//      counter frozen. After restart: the accepted event pulses exactly once,
//      src_ready returns high, the held pending event is accepted exactly
//      once, exact totals, quiet drain.
//   B) SRC pause DURING acknowledgement: src_clk stops after the first src
//      rising edge following dst_pulse assertion (ack partially propagated
//      through the src ack synchronizer). Pending src_valid held. While
//      paused: src edge counter frozen, src_ready low, no accepts, no further
//      pulses. After restart: src_ready returns high, pending accept, exact
//      totals, quiet drain.
//
// Clock gating: each generator checks its enable at every half-period tick;
// enable=0 holds the clock at its current level (no glitch edges), enable=1
// resumes toggling on the original time grid. Deterministic stimulus.
//
// # ASSUMPTION: clock half-periods 5.0/3.0 ns (src) and 2.0/13.0 ns (dst),
//   dst phase offsets 1.3/7.9 ns are TB choices, not params/ values.
// # ASSUMPTION: pause observation windows (24 cycles of the running domain),
//   idle windows (40/60 cycles), and wait budgets (400 src cycles) are TB
//   choices, not repo values.
// # ASSUMPTION: restart here means clock re-enable only (resets stay
//   deasserted); the staggered dst-first reset release mirrors the
//   rtl/cdc_event.sv header flush protocol and is used only at initial reset.
// # ASSUMPTION: holding src_valid across a pause follows standard valid/ready
//   semantics per the rtl/cdc_event.sv header (source holds until accept).
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_event_pause;

    localparam integer NCFG = 2;
    localparam integer STAGES = 2;          // matches cdc_event default
    localparam integer HOLD = STAGES + 1;   // min reset hold / stagger cycles
    // # ASSUMPTION: pause observation window, 24 cycles of the running domain
    //   (TB choice, not a repo value).
    localparam integer PAUSE_OBS = 24;

    reg [NCFG-1:0] src_clk;
    reg [NCFG-1:0] dst_clk;
    reg [NCFG-1:0] src_en;      // 1 = src_clk toggling, 0 = frozen (paused)
    reg [NCFG-1:0] dst_en;      // 1 = dst_clk toggling, 0 = frozen (paused)
    reg [NCFG-1:0] src_rst_n;
    reg [NCFG-1:0] dst_rst_n;
    reg [NCFG-1:0] src_valid;
    wire [NCFG-1:0] src_ready;
    wire [NCFG-1:0] dst_pulse;

    integer acc_cnt [0:NCFG-1];   // accepts (src domain scoreboard)
    integer pls_cnt [0:NCFG-1];   // dst_pulse count (dst domain scoreboard)
    integer src_edges [0:NCFG-1]; // src posedge counter (pause-freeze proof)
    integer dst_edges [0:NCFG-1]; // dst posedge counter (pause-freeze proof)
    // coverage counters
    integer cov_pause_dst [0:NCFG-1]; // src cycles observed with dst paused
    integer cov_pause_src [0:NCFG-1]; // dst cycles observed with src paused
    integer cov_restarts  [0:NCFG-1]; // clock restarts performed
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

            // Gated clock generators: enable sampled at each half-period tick.
            // # ASSUMPTION: half-periods/offsets are TB choices (see header).
            initial begin
                src_clk[gi] = 1'b0;
                src_en[gi]  = 1'b1;
                forever begin
                    #(gi == 0 ? 5.0 : 3.0);
                    if (src_en[gi]) src_clk[gi] = ~src_clk[gi];
                end
            end
            initial begin
                dst_clk[gi] = 1'b0;
                dst_en[gi]  = 1'b1;
                #(gi == 0 ? 1.3 : 7.9);
                forever begin
                    #(gi == 0 ? 2.0 : 13.0);
                    if (dst_en[gi]) dst_clk[gi] = ~dst_clk[gi];
                end
            end

            // src scoreboard: count accepts; src_ready must fall next cycle.
            always @(posedge src_clk[gi]) begin
                src_edges[gi] = src_edges[gi] + 1;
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
                dst_edges[gi] = dst_edges[gi] + 1;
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

    // ---- helper tasks -------------------------------------------------------

    task automatic wait_drain(input integer c, input integer max_cycles);
        integer k;
        begin
            k = 0;
            while (((pls_cnt[c] != acc_cnt[c]) || (src_ready[c] !== 1'b1)) && (k < max_cycles)) begin
                src_rise(c);
                k = k + 1;
            end
            if (pls_cnt[c] != acc_cnt[c])
                $fatal(1, "cfg%0d: drain timeout acc=%0d pls=%0d", c, acc_cnt[c], pls_cnt[c]);
        end
    endtask

    // Wait (bounded) until src_ready samples high at a src posedge. With
    // src_valid held, that edge IS the pending accept edge. While ready is
    // low, the accept count must not change (no premature acceptance).
    task automatic wait_ready_high(input integer c, input integer expect_acc,
                                   input integer max_cycles);
        integer k;
        begin
            k = 0;
            src_rise(c);
            while (!src_ready[c] && (k < max_cycles)) begin
                if (acc_cnt[c] != expect_acc)
                    $fatal(1, "cfg%0d: premature accept while src_ready low (acc=%0d exp=%0d)",
                           c, acc_cnt[c], expect_acc);
                src_rise(c);
                k = k + 1;
            end
            if (!src_ready[c])
                $fatal(1, "cfg%0d: src_ready did not return high after restart", c);
        end
    endtask

    // Quiet drain: no pulses, no count changes, and BOTH clocks must actually
    // be running (edge counters advance) so quiet is not a stopped-clock fake.
    task automatic idle_check(input integer c, input integer cycles);
        integer a0, p0, se0, de0, k;
        begin
            a0 = acc_cnt[c];
            p0 = pls_cnt[c];
            se0 = src_edges[c];
            de0 = dst_edges[c];
            for (k = 0; k < cycles; k = k + 1) begin
                src_rise(c);
                if (dst_pulse[c])
                    $fatal(1, "cfg%0d: dst_pulse during idle", c);
            end
            if ((acc_cnt[c] != a0) || (pls_cnt[c] != p0))
                $fatal(1, "cfg%0d: counts changed during idle", c);
            if ((src_edges[c] == se0) || (dst_edges[c] == de0))
                $fatal(1, "cfg%0d: clock not running during idle check", c);
        end
    endtask

    // Staggered reset release (dst first, then src), mirroring the
    // rtl/cdc_event.sv header. src_valid stays 0 throughout. Used at initial
    // reset only; scenario restarts are clock re-enables, not resets.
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
                $fatal(1, "cfg%0d: src_ready not high after reset release", c);
        end
    endtask

    // ---- scenario A: dst pause AFTER acceptance -----------------------------
    // Entry: idle, acc=pls=0, both clocks running, out of reset.
    // Exit:  acc=pls=2, quiet drain done.
    task automatic pause_dst_after_accept(input integer c);
        integer de0, k;
        begin
            // Event 1: drive valid at negedge; accept at the first posedge
            // where src_ready samples high. Keep valid held (pending event 2).
            src_fall(c);
            src_valid[c] = 1'b1;
            src_rise(c);
            while (!src_ready[c]) src_rise(c);
            // Accept happens at THIS posedge (valid=1, ready sampled high).
            // Freeze dst in the same time step: fractional phase offsets
            // guarantee no dst posedge coincides, so no dst edge can sample
            // the new req toggle while paused.
            dst_en[c] = 1'b0;
            de0 = dst_edges[c];
            // Paused window: ready low, no premature accept, no pulse,
            // dst edge counter frozen. Pending valid held per protocol.
            for (k = 0; k < PAUSE_OBS; k = k + 1) begin
                src_rise(c);
                if (src_ready[c])
                    $fatal(1, "cfg%0d: src_ready high while dst paused", c);
                if (acc_cnt[c] != 1)
                    $fatal(1, "cfg%0d: premature accept while dst paused (acc=%0d)",
                           c, acc_cnt[c]);
                if (pls_cnt[c] != 0)
                    $fatal(1, "cfg%0d: dst_pulse while dst paused (pls=%0d)", c, pls_cnt[c]);
                if (dst_pulse[c])
                    $fatal(1, "cfg%0d: dst_pulse asserted while dst paused", c);
                if (dst_edges[c] != de0)
                    $fatal(1, "cfg%0d: dst clock not frozen during pause", c);
            end
            cov_pause_dst[c] = cov_pause_dst[c] + PAUSE_OBS;
            // Restart dst clock; the accepted event must now cross and pulse.
            dst_en[c] = 1'b1;
            cov_restarts[c] = cov_restarts[c] + 1;
            // Observe ready immediately so a fast source cannot accept unnoticed.
            // Ready must eventually return high; that edge accepts the held
            // pending event exactly once (no premature accept before it).
            wait_ready_high(c, 1, 400);
            src_fall(c);
            if (acc_cnt[c] != 2)
                $fatal(1, "cfg%0d: pending event not accepted after dst restart (acc=%0d)",
                       c, acc_cnt[c]);
            src_valid[c] = 1'b0;
            wait_drain(c, 400);
            if ((acc_cnt[c] != 2) || (pls_cnt[c] != 2))
                $fatal(1, "cfg%0d: dst-pause totals acc=%0d pls=%0d (exp 2/2)",
                       c, acc_cnt[c], pls_cnt[c]);
            if (!src_ready[c])
                $fatal(1, "cfg%0d: src_ready not high after dst-pause drain", c);
            idle_check(c, 60);
        end
    endtask

    // ---- scenario B: src pause DURING acknowledgement -----------------------
    // Entry: idle, acc=pls=0, both clocks running, out of reset.
    // Exit:  acc=pls=2, quiet drain done.
    task automatic pause_src_during_ack(input integer c);
        integer se0, k;
        begin
            // Event 1 accepted; keep valid held (pending event 2).
            src_fall(c);
            src_valid[c] = 1'b1;
            src_rise(c);
            while (!src_ready[c]) src_rise(c);
            // Ack launches with the pulse, one destination edge before
            // the monitor counts it. Pause after exactly one sync edge.
            if (c == 0) @(posedge dst_pulse[0]); else @(posedge dst_pulse[1]);
            src_rise(c);
            src_fall(c);
            src_en[c] = 1'b0;
            se0 = src_edges[c];
            wait (pls_cnt[c] >= 1); // Bounded by the global watchdog.
            if (src_ready[c])
                $fatal(1, "cfg%0d: ack already complete at src pause point", c);
            if ((acc_cnt[c] != 1) || (pls_cnt[c] != 1))
                $fatal(1, "cfg%0d: bad state at src pause (acc=%0d pls=%0d)",
                       c, acc_cnt[c], pls_cnt[c]);
            // Let the in-flight 1-cycle pulse finish (width is also checked
            // by the dst scoreboard); bounded wait.
            k = 0;
            while (dst_pulse[c] && (k < 4)) begin
                dst_rise(c);
                k = k + 1;
            end
            if (dst_pulse[c])
                $fatal(1, "cfg%0d: dst_pulse did not fall during src pause", c);
            // Paused window (observed on the running dst clock): src frozen,
            // ready low, no accepts, no further pulses, quiet dst.
            for (k = 0; k < PAUSE_OBS; k = k + 1) begin
                dst_rise(c);
                if (src_edges[c] != se0)
                    $fatal(1, "cfg%0d: src clock not frozen during pause", c);
                if (src_ready[c])
                    $fatal(1, "cfg%0d: src_ready high while src paused", c);
                if (acc_cnt[c] != 1)
                    $fatal(1, "cfg%0d: accept while src paused (acc=%0d)", c, acc_cnt[c]);
                if (pls_cnt[c] != 1)
                    $fatal(1, "cfg%0d: extra pulse while src paused (pls=%0d)", c, pls_cnt[c]);
                if (dst_pulse[c])
                    $fatal(1, "cfg%0d: dst_pulse during src-pause quiet window", c);
            end
            cov_pause_src[c] = cov_pause_src[c] + PAUSE_OBS;
            // Restart src clock; the in-flight ack must complete and ready
            // must return high, accepting the held pending event exactly once.
            src_en[c] = 1'b1;
            cov_restarts[c] = cov_restarts[c] + 1;
            wait_ready_high(c, 1, 400);
            src_fall(c);
            if (acc_cnt[c] != 2)
                $fatal(1, "cfg%0d: pending event not accepted after src restart (acc=%0d)",
                       c, acc_cnt[c]);
            src_valid[c] = 1'b0;
            wait_drain(c, 400);
            if ((acc_cnt[c] != 2) || (pls_cnt[c] != 2))
                $fatal(1, "cfg%0d: src-pause totals acc=%0d pls=%0d (exp 2/2)",
                       c, acc_cnt[c], pls_cnt[c]);
            if (!src_ready[c])
                $fatal(1, "cfg%0d: src_ready not high after src-pause drain", c);
            idle_check(c, 60);
        end
    endtask

    task automatic scenario(input integer c);
        begin
            // Initial reset (both clocks running), staggered release.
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

            // Scenario A: dst pause after acceptance (outside reset).
            pause_dst_after_accept(c);
            acc_cnt[c] = 0;
            pls_cnt[c] = 0;

            // Scenario B: src pause during acknowledgement (outside reset).
            pause_src_during_ack(c);

            $display("CFG%0d PASS (faster_dst=%0d) cov: pause_dst_obs=%0d pause_src_obs=%0d restarts=%0d",
                     c, (c == 0), cov_pause_dst[c], cov_pause_src[c], cov_restarts[c]);
        end
    endtask

    initial begin
        integer c;
        for (c = 0; c < NCFG; c = c + 1) begin
            acc_cnt[c] = 0;
            pls_cnt[c] = 0;
            src_edges[c] = 0;
            dst_edges[c] = 0;
            cov_pause_dst[c] = 0;
            cov_pause_src[c] = 0;
            cov_restarts[c] = 0;
        end
        chk_busy = {NCFG{1'b0}};
        pulse_d1 = {NCFG{1'b0}};
        fork
            scenario(0);
            scenario(1);
        join
        for (c = 0; c < NCFG; c = c + 1) begin
            if (acc_cnt[c] != pls_cnt[c])
                $fatal(1, "cfg%0d: final acc=%0d != pls=%0d", c, acc_cnt[c], pls_cnt[c]);
            // # ASSUMPTION: expected coverage minimums (24 paused-cycle
            //   observations per scenario, 2 restarts) are TB choices.
            if ((cov_pause_dst[c] < PAUSE_OBS) || (cov_pause_src[c] < PAUSE_OBS)
                || (cov_restarts[c] != 2))
                $fatal(1, "cfg%0d: coverage shortfall dst_obs=%0d src_obs=%0d restarts=%0d",
                       c, cov_pause_dst[c], cov_pause_src[c], cov_restarts[c]);
        end
        $display("EVENT_PAUSE_TB_PASS");
        $finish;
    end

    // global watchdog timeout
    // # ASSUMPTION: 2 ms watchdog budget is a TB choice, not a repo value.
    initial begin
        #2000000;
        $fatal(1, "TB timeout");
    end

endmodule
`default_nettype wire
