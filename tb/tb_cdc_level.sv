// =============================================================================
// tb/tb_cdc_level.sv — standalone self-checking bench for rtl/cdc_level.sv
//   (Area 7 single-bit status level synchronizer, Task 35). Simulation only.
//
// Build/run (from repo root):
//   iverilog -g2012 -s tb_cdc_level -o cdc_level.vvp rtl/cdc_level.sv tb/tb_cdc_level.sv
//   vvp cdc_level.vvp
// Success marker on stdout: "CDC_LEVEL_TB_PASS". Any check failure or the
// global watchdog calls $fatal (non-zero exit). Driven by tb/test_cdc_level.py.
//
// Two DUT configs exercised concurrently:
//   cfg 0: STAGES = 2, dst half-period 3.0 ns, phase offset 0.7 ns.
//   cfg 1: STAGES = 3, dst half-period 5.0 ns, phase offset 1.9 ns.
//
// Checks per config:
//   * reset clears level_sync to 0 and holds it there;
//   * 0->1 and 1->0 transitions driven strictly OFF the sampling edge
//     (0.37 ns after a dst negedge) with EXACT sampled latency: level_sync
//     must not change on posedges 1..STAGES-1 and must equal the new level
//     on posedge STAGES after the drive;
//   * stability between transitions (no spurious toggles while idle);
//   * reset asserted while high: level_sync clears on the next posedge,
//     stays 0 while level_async remains 1, and no phantom 1 appears after
//     release once level_async has dropped;
//   * reset released while level_async is high: refill latency is exactly
//     STAGES posedges;
//   * glitch monitor: any level_sync change away from a dst_clk posedge
//     (outside the posedge->negedge window) is a fatal error.
//
// # ASSUMPTION: clock half-periods 3.0/5.0 ns and phase offsets 0.7/1.9 ns
//   are TB choices, not params.
// # ASSUMPTION: the 0.37 ns off-edge drive offset and 0.1 ns post-edge
//   sampling settle delay are TB choices; both are far from any clock edge
//   at the periods above, so sampled latency is deterministic.
// # ASSUMPTION: idle/stability budgets (20 cycles) and reset hold counts
//   (STAGES+2) are TB choices, not repo values.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_cdc_level;

    localparam integer NCFG = 2;

    reg  [NCFG-1:0] dst_clk;
    reg  [NCFG-1:0] dst_rst_n;
    reg  [NCFG-1:0] level_async;
    wire [NCFG-1:0] level_sync;

    // Use constant bit selects for portable edge detection in Icarus.
    task automatic dst_rise(input integer c);
        if (c == 0) @(posedge dst_clk[0]); else @(posedge dst_clk[1]);
    endtask

    task automatic dst_fall(input integer c);
        if (c == 0) @(negedge dst_clk[0]); else @(negedge dst_clk[1]);
    endtask

    function automatic integer stages(input integer c);
        stages = (c == 0) ? 2 : 3;
    endfunction

    genvar gi;
    generate
        for (gi = 0; gi < NCFG; gi = gi + 1) begin : g_cfg
            cdc_level #(.STAGES(gi == 0 ? 2 : 3)) u_dut (
                .dst_clk     (dst_clk[gi]),
                .dst_rst_n   (dst_rst_n[gi]),
                .level_async (level_async[gi]),
                .level_sync  (level_sync[gi])
            );

            initial begin
                dst_clk[gi] = 1'b0;
                #(gi == 0 ? 0.7 : 1.9);
                forever #(gi == 0 ? 3.0 : 5.0) dst_clk[gi] = ~dst_clk[gi];
            end

            // Check both halves of the cycle, including sub-ns changes.
            realtime last_rise;
            always @(posedge dst_clk[gi]) last_rise = $realtime;
            always @(level_sync[gi])
                if ($realtime != last_rise || (level_sync[gi] !== 1'b0 && level_sync[gi] !== 1'b1))
                    $fatal(1, "cfg%0d: glitch on level_sync away from dst_clk posedge", gi);
        end
    endgenerate

    // Drive a new level strictly off the sampling edge and check the exact
    // sampled latency: unchanged on posedges 1..n-1, updated on posedge n.
    task automatic drive_check(input integer c, input reg val);
        integer k, n;
        reg old;
        begin
            n = stages(c);
            old = level_sync[c];
            if (val === old)
                $fatal(1, "cfg%0d: drive_check called with unchanged level", c);
            dst_fall(c);
            #0.37;                      // # ASSUMPTION: off-edge drive offset (TB choice)
            level_async[c] = val;
            for (k = 1; k < n; k = k + 1) begin
                dst_rise(c);
                #0.1;                   // # ASSUMPTION: post-edge settle delay (TB choice)
                if (level_sync[c] !== old)
                    $fatal(1, "cfg%0d: level_sync changed early at edge %0d (want %0d)",
                           c, k, n);
            end
            dst_rise(c);
            #0.1;
            if (level_sync[c] !== val)
                $fatal(1, "cfg%0d: level_sync not updated at edge %0d", c, n);
        end
    endtask

    task automatic stable_check(input integer c, input reg val, input integer cycles);
        integer k;
        begin
            for (k = 0; k < cycles; k = k + 1) begin
                dst_rise(c);
                #0.1;
                if (level_sync[c] !== val)
                    $fatal(1, "cfg%0d: level_sync unstable (want %b got %b)",
                           c, val, level_sync[c]);
            end
        end
    endtask

    task automatic scenario(input integer c);
        integer k, n;
        begin
            n = stages(c);

            // reset + idle: chain cleared, output 0
            level_async[c] = 1'b0;
            dst_rst_n[c] = 1'b0;
            repeat (10) dst_rise(c);
            #0.1;
            if (level_sync[c] !== 1'b0)
                $fatal(1, "cfg%0d: level_sync not 0 during reset", c);
            dst_fall(c);
            dst_rst_n[c] = 1'b1;
            stable_check(c, 1'b0, 20);

            // both transitions off-edge with exact sampled latency
            drive_check(c, 1'b1);
            stable_check(c, 1'b1, 20);
            drive_check(c, 1'b0);
            stable_check(c, 1'b0, 20);

            // reset while high: output clears, stays 0 while input is 1
            drive_check(c, 1'b1);
            dst_fall(c);
            dst_rst_n[c] = 1'b0;
            dst_rise(c);
            #0.1;
            if (level_sync[c] !== 1'b0)
                $fatal(1, "cfg%0d: level_sync not cleared by reset while high", c);
            for (k = 0; k < n + 2; k = k + 1) begin
                dst_rise(c);
                #0.1;
                if (level_sync[c] !== 1'b0)
                    $fatal(1, "cfg%0d: level_sync nonzero during reset hold", c);
            end
            // input drops during reset; release must not produce a phantom 1
            dst_fall(c);
            level_async[c] = 1'b0;
            repeat (3) dst_rise(c);
            dst_fall(c);
            dst_rst_n[c] = 1'b1;
            stable_check(c, 1'b0, 20);

            // reset released while input high: refill latency exactly n
            dst_fall(c);
            dst_rst_n[c] = 1'b0;
            level_async[c] = 1'b1;
            repeat (n + 2) dst_rise(c);
            dst_fall(c);
            dst_rst_n[c] = 1'b1;        // release off-edge; input already 1
            for (k = 1; k < n; k = k + 1) begin
                dst_rise(c);
                #0.1;
                if (level_sync[c] !== 1'b0)
                    $fatal(1, "cfg%0d: refill early at edge %0d (want %0d)", c, k, n);
            end
            dst_rise(c);
            #0.1;
            if (level_sync[c] !== 1'b1)
                $fatal(1, "cfg%0d: refill not complete at edge %0d", c, n);
            stable_check(c, 1'b1, 20);

            // alternating traffic still exact after all the reset activity
            for (k = 0; k < 6; k = k + 1)
                drive_check(c, (k % 2) == 0 ? 1'b0 : 1'b1);
            stable_check(c, 1'b1, 20);

            $display("CFG%0d PASS (STAGES=%0d)", c, n);
        end
    endtask

    initial begin
        fork
            scenario(0);
            scenario(1);
        join
        $display("CDC_LEVEL_TB_PASS");
        $finish;
    end

    // global watchdog timeout
    initial begin
        #2000000;
        $fatal(1, "TB timeout");
    end

endmodule
`default_nettype wire
