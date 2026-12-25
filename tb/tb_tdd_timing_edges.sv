// tb/tb_tdd_timing_edges.sv
// =============================================================================
// Task 51 (M2 PHY timing & coexistence, B §14-15, M2-COEX-1): tdd_timing_gen
// superframe decode and coex-window edge sweep.  Standalone, self-checking,
// deterministic, Icarus (-g2012) compatible.
//
// Checks: exhaustive 4800-sample region/phase/index decode (all 17 decode
// outputs) at every sample, exact boundary transitions (275/276, 2483/2484,
// 2813/2814, 3089/3090, 4469/4470, 4799/0), exhaustive 3-sample-lookahead
// coex blanking for all four device outputs plus the dev_sel/ext_rx mux over
// all 8 combinations (incl. reserved dev_sel==3 behaving as beltpack),
// sample_en stall invariance mid-symbol and mid-guard, align_pulse re-phasing
// (and its suppression while stalled), frame_cnt_load + 24-bit wrap across two
// natural superframe wraps, and synchronous rst_n clear.
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// All decode outputs are combinational functions of sample_idx (RTL header),
// so they are checked against the current index on every cycle incl. stalls.
//
// Expected-value independence: the decode table is built by a counter walker
// that advances at region boundaries (no divide/modulo), deliberately a
// different expression than the RTL's dl_off/SYM_SAMPLES decode so a shared
// typo cannot pass both.  The coex model is the reference probe loop
// (coex_gating.py::mesh_tx_enable): enable(i) iff none of i,(i+1)%4800,
// (i+2)%4800 lies in the device RX window.  Window/phase constants mirror
// params/coex_windows.yaml, params/phy_ctrl_ta.yaml and the frozen reference
// (reference/wmas_ref/phy_ctrl_ta.py, coex_gating.py); no params/*.yaml values
// are loaded and no fallbacks exist.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 2 ms
// #   watchdog (deterministic schedule is ~0.54 ms); stall lengths 5 and 7
// #   cycles and the boundary-probe sample list are TB-local choices, not
// #   repo parameters.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_tdd_timing_edges;

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         sample_en = 1'b0;
  reg         align_pulse = 1'b0;
  reg         frame_cnt_load = 1'b0;
  reg  [23:0] frame_cnt_load_val = 24'd0;
  reg  [1:0]  dev_sel = 2'd0;
  reg         ext_rx = 1'b0;

  wire [12:0] sample_idx;
  wire [3:0]  tdd_phase;
  wire [3:0]  sym_idx;
  wire [8:0]  sym_sample_idx;
  wire [2:0]  dl_data_sym;
  wire [2:0]  ul_data_sym;
  wire        dl_sync_active;
  wire        dl_data_active;
  wire        dl_active;
  wire        ul_sync_active;
  wire        ul_data_active;
  wire        ul_active;
  wire        guard1_active;
  wire        guard2_active;
  wire        guard_active;
  wire        ta_active;
  wire        frame_tick;
  wire        sym_tick;
  wire [23:0] frame_count;
  wire        mesh_tx_enable;
  wire        mesh_tx_enable_bp;
  wire        mesh_tx_enable_mic;
  wire        mesh_tx_enable_mic_ext;
  wire        mesh_tx_enable_base;

  tdd_timing_gen u_dut (
      .clk                  (clk),
      .rst_n                (rst_n),
      .sample_en            (sample_en),
      .align_pulse          (align_pulse),
      .frame_cnt_load       (frame_cnt_load),
      .frame_cnt_load_val   (frame_cnt_load_val),
      .dev_sel              (dev_sel),
      .ext_rx               (ext_rx),
      .sample_idx           (sample_idx),
      .tdd_phase            (tdd_phase),
      .sym_idx              (sym_idx),
      .sym_sample_idx       (sym_sample_idx),
      .dl_data_sym          (dl_data_sym),
      .ul_data_sym          (ul_data_sym),
      .dl_sync_active       (dl_sync_active),
      .dl_data_active       (dl_data_active),
      .dl_active            (dl_active),
      .ul_sync_active       (ul_sync_active),
      .ul_data_active       (ul_data_active),
      .ul_active            (ul_active),
      .guard1_active        (guard1_active),
      .guard2_active        (guard2_active),
      .guard_active         (guard_active),
      .ta_active            (ta_active),
      .frame_tick           (frame_tick),
      .sym_tick             (sym_tick),
      .frame_count          (frame_count),
      .mesh_tx_enable       (mesh_tx_enable),
      .mesh_tx_enable_bp    (mesh_tx_enable_bp),
      .mesh_tx_enable_mic   (mesh_tx_enable_mic),
      .mesh_tx_enable_mic_ext(mesh_tx_enable_mic_ext),
      .mesh_tx_enable_base  (mesh_tx_enable_base)
  );

  always #5 clk = ~clk;

  // ---- TB-independent expected decode table (counter walker) --------------
  // Packed decode vector, MSB->LSB:
  //   tdd_phase[3:0], sym_idx[3:0], sym_sample_idx[8:0], dl_data_sym[2:0],
  //   ul_data_sym[2:0], dl_sync_active, dl_data_active, dl_active,
  //   ul_sync_active, ul_data_active, ul_active, guard1_active, guard2_active,
  //   guard_active, ta_active, frame_tick, sym_tick.
  reg [34:0] exp_vec [0:4799];

  integer w_region;          // 0 dl_sync 1 dl_data 2 g1 3 ul_sync 4 ul_data 5 g2
  reg [3:0] w_sym;
  reg [8:0] w_off;
  reg [2:0] w_s;
  reg [2:0] w_t;
  reg [3:0] w_phase;
  reg [2:0] w_dls;
  reg [2:0] w_uls;

  // ---- TB-independent coex model (reference probe loop) -------------------
  // enable(p) iff none of p,(p+1)%4800,(p+2)%4800 lies in [lo,hi].
  function automatic [0:0] exp_en(input integer p, input integer lo,
                                  input integer hi);
    integer k;
    integer probe;
    begin
      exp_en = 1'b1;
      for (k = 0; k < 3; k = k + 1) begin
        probe = (p + k) % 4800;
        if (probe >= lo && probe <= hi) exp_en = 1'b0;
      end
    end
  endfunction

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_decode   = 0;  // samples with full decode-vector check
  integer cov_coex     = 0;  // samples with all four individual enable checks
  integer cov_mux      = 0;  // samples with dev_sel/ext_rx mux check
  integer cov_boundary = 0;  // explicit boundary-transition assertions
  integer cov_stall    = 0;  // stalled cycles verified held
  integer cov_align    = 0;  // align_pulse re-phase events (sample_en==1)
  integer cov_align_ign = 0; // align_pulse ignored events (sample_en==0)
  integer cov_load     = 0;  // frame_cnt_load events
  integer cov_wrap     = 0;  // natural superframe wraps in the wrap phase
  integer cov_reset    = 0;  // synchronous rst_n clear events

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~0.54 ms deterministic schedule.
  initial begin
    #2000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  integer i;
  integer k;
  reg [23:0] fc;
  reg e_bp, e_mic, e_ext, e_base, e_mux;
  reg [12:0] idx_h;
  reg [23:0] fc_h;
  reg [34:0] dec_h;

  // Full decode-vector check at the current (settled) sample index.
  task automatic check_decode(input integer idx);
    begin
      check(sample_idx == idx[12:0], "decode: sample_idx");
      check({tdd_phase, sym_idx, sym_sample_idx, dl_data_sym, ul_data_sym,
             dl_sync_active, dl_data_active, dl_active,
             ul_sync_active, ul_data_active, ul_active,
             guard1_active, guard2_active, guard_active, ta_active,
             frame_tick, sym_tick} === exp_vec[idx],
            "decode: full decode vector");
      cov_decode = cov_decode + 1;
    end
  endtask

  // All four individual coex enables + the mux at the current sample index.
  task automatic check_coex(input integer idx, input [1:0] sel, input bit ext);
    begin
      e_bp   = exp_en(idx, 0,    2483);
      e_mic  = exp_en(idx, 0,    275);
      e_ext  = exp_en(idx, 0,    2483);
      e_base = exp_en(idx, 2814, 4469);
      check(mesh_tx_enable_bp      === e_bp,   "coex: beltpack enable");
      check(mesh_tx_enable_mic     === e_mic,  "coex: mic baseline enable");
      check(mesh_tx_enable_mic_ext === e_ext,  "coex: mic extended enable");
      check(mesh_tx_enable_base    === e_base, "coex: base enable");
      e_mux = (sel == 2'd2) ? e_base :
              (sel == 2'd1) ? (ext ? e_ext : e_mic) : e_bp;  // 0 and 3 -> bp
      check(mesh_tx_enable === e_mux, "coex: dev_sel/ext_rx mux");
      cov_coex = cov_coex + 1;
      cov_mux  = cov_mux + 1;
    end
  endtask

  // Explicit boundary-transition semantics (requirement 1).  Called at the
  // twelve boundary samples; the packed-vector check already covers them, this
  // adds named region/flag assertions and a dedicated coverage count.
  task automatic check_boundary(input integer idx);
    begin
      case (idx)
        275: begin
          check(dl_sync_active === 1'b1 && dl_data_active === 1'b0,
                "boundary 275: last DL sync sample");
          check(sym_idx === 4'd0 && sym_sample_idx === 9'd275 && tdd_phase === 4'd0,
                "boundary 275: symbol 0 offset 275");
        end
        276: begin
          check(dl_sync_active === 1'b0 && dl_data_active === 1'b1,
                "boundary 276: first DL data sample");
          check(sym_idx === 4'd1 && sym_sample_idx === 9'd0 && dl_data_sym === 3'd0
                && tdd_phase === 4'd1 && sym_tick === 1'b1,
                "boundary 276: symbol 1 start, sym_tick");
        end
        2483: begin
          check(dl_data_active === 1'b1 && guard1_active === 1'b0,
                "boundary 2483: last DL data sample");
          check(sym_idx === 4'd8 && dl_data_sym === 3'd7 && sym_sample_idx === 9'd275
                && tdd_phase === 4'd8,
                "boundary 2483: symbol 8 offset 275");
        end
        2484: begin
          check(dl_data_active === 1'b0 && guard1_active === 1'b1
                && guard_active === 1'b1 && ta_active === 1'b1,
                "boundary 2484: guard1 entry, ta_active");
          check(sym_idx === 4'd8 && sym_sample_idx === 9'd0 && tdd_phase === 4'd9
                && sym_tick === 1'b0,
                "boundary 2484: sym_idx holds 8, no sym_tick in guard");
        end
        2813: begin
          check(guard1_active === 1'b1 && ul_sync_active === 1'b0,
                "boundary 2813: last guard1 sample");
          check(sym_sample_idx === 9'd329 && sym_idx === 4'd8,
                "boundary 2813: guard offset 329");
        end
        2814: begin
          check(guard1_active === 1'b0 && ul_sync_active === 1'b1,
                "boundary 2814: first UL sync sample");
          check(sym_idx === 4'd9 && sym_sample_idx === 9'd0 && tdd_phase === 4'd10
                && sym_tick === 1'b1,
                "boundary 2814: symbol 9 start, sym_tick");
        end
        3089: begin
          check(ul_sync_active === 1'b1 && ul_data_active === 1'b0,
                "boundary 3089: last UL sync sample");
          check(sym_idx === 4'd9 && sym_sample_idx === 9'd275,
                "boundary 3089: symbol 9 offset 275");
        end
        3090: begin
          check(ul_sync_active === 1'b0 && ul_data_active === 1'b1,
                "boundary 3090: first UL data sample");
          check(sym_idx === 4'd10 && ul_data_sym === 3'd0 && sym_sample_idx === 9'd0
                && tdd_phase === 4'd11 && sym_tick === 1'b1,
                "boundary 3090: symbol 10 start, sym_tick");
        end
        4469: begin
          check(ul_data_active === 1'b1 && guard2_active === 1'b0,
                "boundary 4469: last UL data sample");
          check(sym_idx === 4'd14 && ul_data_sym === 3'd4 && sym_sample_idx === 9'd275
                && tdd_phase === 4'd15,
                "boundary 4469: symbol 14 offset 275");
        end
        4470: begin
          check(ul_data_active === 1'b0 && guard2_active === 1'b1
                && guard_active === 1'b1 && ta_active === 1'b1,
                "boundary 4470: guard2 entry, ta_active");
          check(sym_idx === 4'd14 && sym_sample_idx === 9'd0 && tdd_phase === 4'd9
                && sym_tick === 1'b0,
                "boundary 4470: sym_idx holds 14, no sym_tick in guard");
        end
        4799: begin
          check(guard2_active === 1'b1 && frame_tick === 1'b0,
                "boundary 4799: last superframe sample, no frame_tick");
          check(sym_sample_idx === 9'd329 && sym_idx === 4'd14,
                "boundary 4799: guard offset 329");
        end
        0: begin
          check(dl_sync_active === 1'b1 && frame_tick === 1'b1 && sym_tick === 1'b1,
                "boundary 0: frame_tick and sym_tick");
          check(sym_idx === 4'd0 && sym_sample_idx === 9'd0 && tdd_phase === 4'd0,
                "boundary 0: symbol 0 start");
        end
        default: ;
      endcase
      cov_boundary = cov_boundary + 1;
    end
  endtask

  // Sweep n samples starting at start_idx (precondition: idx_q == start_idx,
  // outputs settled).  Checks decode + coex + mux + frame_count every sample.
  task automatic sweep(input [1:0] sel, input bit ext, input integer start_idx,
                       input integer n, input [23:0] fc_start);
    begin
      @(negedge clk);
      dev_sel = sel; ext_rx = ext; sample_en = 1'b0;
      @(posedge clk); #1;                 // settle, index holds at start_idx
      fc = fc_start;
      for (k = 0; k < n; k = k + 1) begin
        i = (start_idx + k) % 4800;
        check_decode(i);
        check_coex(i, sel, ext);
        check(frame_count === fc, "sweep: frame_count");
        if (i == 275 || i == 276 || i == 2483 || i == 2484 || i == 2813 ||
            i == 2814 || i == 3089 || i == 3090 || i == 4469 || i == 4470 ||
            i == 4799 || i == 0)
          check_boundary(i);
        if (i == 4799) fc = fc + 24'd1;   // natural wrap on the next enabled edge
        @(negedge clk);
        sample_en = 1'b1;
        @(posedge clk); #1;
      end
    end
  endtask

  // Hold sample_en low for n cycles; index, frame_count and decode must freeze.
  task automatic stall(input integer n);
    begin
      idx_h = sample_idx; fc_h = frame_count; dec_h = exp_vec[sample_idx];
      for (k = 0; k < n; k = k + 1) begin
        @(negedge clk);
        sample_en = 1'b0;
        @(posedge clk); #1;
        check(sample_idx === idx_h, "stall: sample_idx held");
        check(frame_count === fc_h, "stall: frame_count held");
        check({tdd_phase, sym_idx, sym_sample_idx, dl_data_sym, ul_data_sym,
               dl_sync_active, dl_data_active, dl_active,
               ul_sync_active, ul_data_active, ul_active,
               guard1_active, guard2_active, guard_active, ta_active,
               frame_tick, sym_tick} === dec_h,
              "stall: decode outputs held");
        cov_stall = cov_stall + 1;
      end
    end
  endtask

  // Advance one enabled sample (align/load deasserted).
  task automatic step;
    begin
      @(negedge clk);
      sample_en = 1'b1; align_pulse = 1'b0; frame_cnt_load = 1'b0;
      @(posedge clk); #1;
    end
  endtask

  initial begin
    // ---- Build expected decode table by walking the superframe once -------
    w_region = 0; w_sym = 4'd0; w_off = 9'd0; w_s = 3'd0; w_t = 3'd0;
    for (i = 0; i < 4800; i = i + 1) begin
      w_phase = (w_region == 0) ? 4'd0 :
                (w_region == 1) ? (4'd1 + {1'b0, w_s}) :
                (w_region == 3) ? 4'd10 :
                (w_region == 4) ? (4'd11 + {1'b0, w_t}) : 4'd9;
      w_dls = (w_region == 1) ? w_s : 3'd0;
      w_uls = (w_region == 4) ? w_t : 3'd0;
      exp_vec[i] = {w_phase, w_sym, w_off, w_dls, w_uls,
                    (w_region == 0),                       // dl_sync_active
                    (w_region == 1),                       // dl_data_active
                    (w_region <= 1),                       // dl_active
                    (w_region == 3),                       // ul_sync_active
                    (w_region == 4),                       // ul_data_active
                    (w_region == 3) || (w_region == 4),    // ul_active
                    (w_region == 2),                       // guard1_active
                    (w_region == 5),                       // guard2_active
                    (w_region == 2) || (w_region == 5),    // guard_active
                    (w_region == 2) || (w_region == 5),    // ta_active
                    (i == 0),                              // frame_tick
                    (w_off == 9'd0) && (w_region != 2) && (w_region != 5)};
      w_off = w_off + 9'd1;
      case (w_region)
        0: if (i == 275) begin w_region = 1; w_off = 9'd0; w_sym = 4'd1; w_s = 3'd0; end
        1: if (w_off == 9'd276) begin
             w_off = 9'd0;
             if (i == 2483) begin w_region = 2; w_sym = 4'd8; end
             else begin w_s = w_s + 3'd1; w_sym = w_sym + 4'd1; end
           end
        2: if (i == 2813) begin w_region = 3; w_off = 9'd0; w_sym = 4'd9; end
        3: if (i == 3089) begin w_region = 4; w_off = 9'd0; w_sym = 4'd10; w_t = 3'd0; end
        4: if (w_off == 9'd276) begin
             w_off = 9'd0;
             if (i == 4469) begin w_region = 5; w_sym = 4'd14; end
             else begin w_t = w_t + 3'd1; w_sym = w_sym + 4'd1; end
           end
        5: ; // superframe wraps externally
        default: ;
      endcase
    end

    // ---- Phase 0: synchronous reset (requirement 6) -----------------------
    repeat (3) @(posedge clk); #1;
    check(sample_idx === 13'd0, "reset: sample_idx == 0");
    check(frame_count === 24'd0, "reset: frame_count == 0");
    check_decode(0);
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1;

    // ---- Phases 1+2: eight full superframe sweeps -------------------------
    // dev_sel 0..3 x ext_rx 0..1; decode + all four coex enables + mux checked
    // at every sample 0..4799 (requirements 1 and 2).  frame_count advances by
    // one per natural wrap.
    sweep(2'd0, 1'b0, 0, 4800, 24'd0);
    sweep(2'd0, 1'b1, 0, 4800, 24'd1);
    sweep(2'd1, 1'b0, 0, 4800, 24'd2);
    sweep(2'd1, 1'b1, 0, 4800, 24'd3);
    sweep(2'd2, 1'b0, 0, 4800, 24'd4);
    sweep(2'd2, 1'b1, 0, 4800, 24'd5);
    sweep(2'd3, 1'b0, 0, 4800, 24'd6);   // reserved 3 behaves as beltpack
    sweep(2'd3, 1'b1, 0, 4800, 24'd7);
    check(frame_count === 24'd8, "sweeps: frame_count == 8 after 8 wraps");
    check(sample_idx === 13'd0, "sweeps: index back at 0");

    // ---- Phase 3: sample_en stall invariance (requirement 3) --------------
    @(negedge clk);
    sample_en = 1'b0; align_pulse = 1'b0; frame_cnt_load = 1'b0;
    // Mid-symbol stall in DL data symbol 1 (advance to sample 400).
    for (k = 0; k < 400; k = k + 1) step;
    check(sample_idx === 13'd400, "stall prep: idx == 400 (DL data symbol 1)");
    check(dl_data_active === 1'b1, "stall prep: in DL data");
    stall(5);
    for (k = 0; k < 2100; k = k + 1) step;   // 400 -> 2500 (guard1)
    check(sample_idx === 13'd2500, "stall prep: idx == 2500 (guard1)");
    check(guard1_active === 1'b1, "stall prep: in guard1");
    stall(7);
    for (k = 0; k < 1000; k = k + 1) step;   // 2500 -> 3500 (UL data symbol 1)
    check(sample_idx === 13'd3500, "stall prep: idx == 3500 (UL data symbol 1)");
    check(ul_data_active === 1'b1, "stall prep: in UL data");
    stall(5);
    for (k = 0; k < 1000; k = k + 1) step;   // 3500 -> 4500 (guard2)
    check(sample_idx === 13'd4500, "stall prep: idx == 4500 (guard2)");
    check(guard2_active === 1'b1, "stall prep: in guard2");
    stall(7);

    // ---- Phase 4: align_pulse re-phasing (requirement 4) ------------------
    for (k = 0; k < 100; k = k + 1) step;    // 4500 -> 4600
    check(sample_idx === 13'd4600, "align prep: idx == 4600");
    check(frame_count === 24'd8, "align prep: frame_count == 8");
    @(negedge clk);
    sample_en = 1'b1; align_pulse = 1'b1;
    @(posedge clk); #1;
    check(sample_idx === 13'd0, "align: sample_idx jumps to 0");
    check(frame_count === 24'd8, "align: frame_count not falsely incremented");
    check_decode(0);
    cov_align = cov_align + 1;
    @(negedge clk);
    align_pulse = 1'b0; sample_en = 1'b0;
    // align_pulse must be ignored while sample_en == 0.
    for (k = 0; k < 50; k = k + 1) step;     // 0 -> 50
    check(sample_idx === 13'd50, "align-ign prep: idx == 50");
    @(negedge clk);
    sample_en = 1'b0; align_pulse = 1'b1;
    @(posedge clk); #1;
    check(sample_idx === 13'd50, "align-ign: idx held while stalled");
    check(frame_count === 24'd8, "align-ign: frame_count held");
    @(negedge clk);
    sample_en = 1'b0; align_pulse = 1'b1;
    @(posedge clk); #1;
    check(sample_idx === 13'd50, "align-ign: idx still held second cycle");
    cov_align_ign = cov_align_ign + 1;
    @(negedge clk);
    align_pulse = 1'b0;

    // ---- Phase 5: frame_cnt_load + 24-bit wrap (requirement 5) ------------
    for (k = 0; k < 4749; k = k + 1) step;   // 50 -> 4799
    check(sample_idx === 13'd4799, "wrap prep: idx == 4799");
    check(frame_count === 24'd8, "wrap prep: frame_count == 8");
    @(negedge clk);
    sample_en = 1'b0; frame_cnt_load = 1'b1; frame_cnt_load_val = 24'hFFFFFE;
    @(posedge clk); #1;
    check(frame_count === 24'hFFFFFE, "load: frame_count == 24'hFFFFFE");
    check(sample_idx === 13'd4799, "load: sample_idx unaffected");
    cov_load = cov_load + 1;
    @(negedge clk);
    frame_cnt_load = 1'b0;
    step;                                    // 4799 -> 0, first natural wrap
    check(sample_idx === 13'd0, "wrap1: idx wrapped to 0");
    check(frame_count === 24'hFFFFFF, "wrap1: frame_count == 24'hFFFFFF");
    cov_wrap = cov_wrap + 1;
    for (k = 0; k < 4799; k = k + 1) step;   // 0 -> 4799
    check(sample_idx === 13'd4799, "wrap2 prep: idx == 4799");
    check(frame_count === 24'hFFFFFF, "wrap2 prep: frame_count == 24'hFFFFFF");
    step;                                    // 4799 -> 0, second natural wrap
    check(sample_idx === 13'd0, "wrap2: idx wrapped to 0");
    check(frame_count === 24'h000000, "wrap2: frame_count wraps to 24'h000000");
    cov_wrap = cov_wrap + 1;

    // ---- Phase 6: mid-run synchronous rst_n clear (requirement 6) ---------
    for (k = 0; k < 1234; k = k + 1) step;   // 0 -> 1234, no wrap yet
    check(sample_idx === 13'd1234, "reset prep: idx == 1234");
    check(frame_count === 24'd0, "reset prep: frame_count == 0");
    @(negedge clk);
    rst_n = 1'b0; sample_en = 1'b1; align_pulse = 1'b1;  // reset must win
    @(posedge clk); #1;
    check(sample_idx === 13'd0, "reset: sample_idx cleared");
    check(frame_count === 24'd0, "reset: frame_count cleared");
    check_decode(0);
    cov_reset = cov_reset + 1;
    @(negedge clk);
    rst_n = 1'b1; sample_en = 1'b0; align_pulse = 1'b0;
    step;                                    // recovery: 0 -> 1
    check(sample_idx === 13'd1, "reset recovery: idx advances to 1");
    check(frame_count === 24'd0, "reset recovery: frame_count == 0");
    check_decode(1);

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_decode    == 38404, "coverage: decode samples");   // 8*4800 + 4
    check(cov_coex      == 38400, "coverage: coex samples");     // 8*4800
    check(cov_mux       == 38400, "coverage: mux samples");      // 8*4800
    check(cov_boundary  == 96,    "coverage: boundary assertions"); // 12*8
    check(cov_stall     == 24,    "coverage: stalled cycles");   // 5+7+5+7
    check(cov_align     == 1,     "coverage: align re-phase");
    check(cov_align_ign == 1,     "coverage: align ignored");
    check(cov_load      == 1,     "coverage: frame_cnt_load");
    check(cov_wrap      == 2,     "coverage: natural wraps");
    check(cov_reset     == 2,     "coverage: reset clears");

    $display("COVERAGE: decode=%0d coex=%0d mux=%0d boundary=%0d stall=%0d",
             cov_decode, cov_coex, cov_mux, cov_boundary, cov_stall);
    $display("COVERAGE: align=%0d align_ign=%0d load=%0d wrap=%0d reset=%0d",
             cov_align, cov_align_ign, cov_load, cov_wrap, cov_reset);
    $display("PASS: tb_tdd_timing_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
