// tb/tb_ctrl_sc_roundtrip.sv
// =============================================================================
// Task 46 (M2 control plane, D §2 / M2-CTRL-1): ctrl_sc_pack -> ctrl_sc_unpack
// cascade round-trip and corruption matrix. Self-checking, deterministic,
// Icarus (-g2012) compatible. No cocotb, no reference-model import needed:
// the TB golden CRC mirrors rtl/ctrl_crc16.sv (poly 16'h1021, init 16'hFFFF,
// xorout 0, MSB-first), which the RTL headers declare bit-exact to
// reference/wmas_ref/ctrl_plane.py.
//
// Checks:
//   1. Exact field round-trip over all-0, all-1, alternating, and boundary
//      patterns (tail == 0, rx_crc == calc_crc, crc_ok == 1, tail_zero_ok == 1).
//   2. Exact timing: accept edge E0 -> valid pulse at E59 (59 clk) on both
//      modules, back-to-back valid-to-valid period 60 clk, 1-cycle valid,
//      outputs hold until the next frame completes.
//   3. start pulses while busy == 1 are ignored (inputs also disturbed).
//   4. Exhaustive single-bit corruption sweep of all 80 payload bits:
//      header [79:56] + reserved [39:6] (58 covered) and crc [55:40] (16)
//      -> crc_ok == 0, calc_crc != rx_crc; tail [5:0] (6) -> crc_ok == 1,
//      tail_zero_ok == 0, exact tail value reported.
//   5. Mid-frame synchronous rst_n abort clears valid/crc_ok/tail_zero_ok and
//      all field registers on both modules; the next frame recovers exactly.
//
// Race-free stimulus: all inputs change on negedge clk (or after posedge+#1
// sampling), all synchronous outputs sampled 1 ns after posedge clk.
//
// # ASSUMPTION: clk period 10 ns, 1 ns post-edge sampling step, 500000 ns
//   watchdog (schedule is < 8000 clk ~= 80000 ns), 3-cycle idle hold window,
//   disturb offsets cyc 20 (pack) / cyc 25 (unpack), abort offsets 20/40 clk.
//   TB choices, not repo parameters. Latency 59 / period 60 are the RTL
//   header contract (D §2), not params/*.yaml values.
// No params/*.yaml values are used by this test (none needed).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_ctrl_sc_roundtrip;

  reg clk = 1'b0;
  always #5 clk = ~clk;

  reg         rst_n = 1'b0;
  reg         p_start = 1'b0;
  reg  [3:0]  p_epoch = 4'd0;
  reg  [3:0]  p_next_epoch = 4'd0;
  reg  [11:0] p_activation_delta = 12'd0;
  reg  [3:0]  p_map_id = 4'd0;
  reg  [33:0] p_reserved = 34'd0;
  wire        p_busy, p_valid;
  wire [79:0] p_payload;

  reg         u_start = 1'b0;
  reg  [79:0] u_payload = 80'd0;
  wire        u_busy, u_valid;
  wire [3:0]  u_epoch_w, u_next_epoch_w, u_map_id_w;
  wire [11:0] u_activation_delta_w;
  wire [33:0] u_reserved_w;
  wire [5:0]  u_tail_w;
  wire [15:0] u_rx_crc_w, u_calc_crc_w;
  wire        u_crc_ok_w, u_tail_zero_ok_w;

  ctrl_sc_pack u_pack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (p_start),
      .epoch            (p_epoch),
      .next_epoch       (p_next_epoch),
      .activation_delta (p_activation_delta),
      .map_id           (p_map_id),
      .reserved         (p_reserved),
      .busy             (p_busy),
      .valid            (p_valid),
      .payload          (p_payload)
  );

  ctrl_sc_unpack u_unpack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (u_start),
      .payload          (u_payload),
      .busy             (u_busy),
      .valid            (u_valid),
      .epoch            (u_epoch_w),
      .next_epoch       (u_next_epoch_w),
      .activation_delta (u_activation_delta_w),
      .map_id           (u_map_id_w),
      .reserved         (u_reserved_w),
      .tail             (u_tail_w),
      .rx_crc           (u_rx_crc_w),
      .calc_crc         (u_calc_crc_w),
      .crc_ok           (u_crc_ok_w),
      .tail_zero_ok     (u_tail_zero_ok_w)
  );

  // Decoded outputs captured at the valid edge (E59).
  reg [3:0]  r_epoch, r_next_epoch, r_map_id;
  reg [11:0] r_activation_delta;
  reg [33:0] r_reserved;
  reg [5:0]  r_tail;
  reg [15:0] r_rx_crc, r_calc_crc;
  reg        r_crc_ok, r_tail_zero_ok;

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_roundtrip     = 0;  // full pack->unpack round-trips
  integer cov_pack_frames   = 0;  // pack frames with 59-clk latency verified
  integer cov_unpack_frames = 0;  // unpack frames with 59-clk latency verified
  integer cov_b2b_pack      = 0;  // pack 60-clk back-to-back pairs
  integer cov_b2b_unpack    = 0;  // unpack 60-clk back-to-back pairs
  integer cov_gating_pack   = 0;  // start-while-busy pulses ignored (pack)
  integer cov_gating_unpack = 0;  // start-while-busy pulses ignored (unpack)
  integer cov_flip_header   = 0;  // single-bit flips in [79:56]
  integer cov_flip_crc      = 0;  // single-bit flips in [55:40]
  integer cov_flip_reserved = 0;  // single-bit flips in [39:6]
  integer cov_flip_tail     = 0;  // single-bit flips in [5:0]
  integer cov_reset_abort   = 0;  // mid-frame synchronous reset aborts

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the deterministic < 8000-clk schedule.
  initial begin
    #500000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // Golden CRC-16-CCITT-FALSE over the 58 covered bits (mirrors ctrl_crc16).
  function automatic [15:0] crc16_ccitt(input [57:0] covered);
    reg [15:0] r;
    integer i;
    begin
      r = 16'hFFFF;
      for (i = 57; i >= 0; i = i - 1) begin
        if (r[15] ^ covered[i]) r = {r[14:0], 1'b0} ^ 16'h1021;
        else                    r = {r[14:0], 1'b0};
      end
      crc16_ccitt = r;
    end
  endfunction

  function automatic [79:0] golden_payload(
      input [3:0]  e,
      input [3:0]  ne,
      input [11:0] ad,
      input [3:0]  mi,
      input [33:0] res);
    begin
      golden_payload = {e, ne, ad, mi, crc16_ccitt({e, ne, ad, mi, res}),
                        res, 6'd0};
    end
  endfunction

  task automatic check_all_clear(input string tag);
    begin
      check(p_busy === 1'b0,        {tag, ": p_busy not cleared"});
      check(p_valid === 1'b0,       {tag, ": p_valid not cleared"});
      check(p_payload === 80'd0,    {tag, ": p_payload not cleared"});
      check(u_busy === 1'b0,        {tag, ": u_busy not cleared"});
      check(u_valid === 1'b0,       {tag, ": u_valid not cleared"});
      check(u_epoch_w === 4'd0,     {tag, ": epoch not cleared"});
      check(u_next_epoch_w === 4'd0, {tag, ": next_epoch not cleared"});
      check(u_activation_delta_w === 12'd0, {tag, ": act_delta not cleared"});
      check(u_map_id_w === 4'd0,    {tag, ": map_id not cleared"});
      check(u_reserved_w === 34'd0, {tag, ": reserved not cleared"});
      check(u_tail_w === 6'd0,      {tag, ": tail not cleared"});
      check(u_rx_crc_w === 16'd0,   {tag, ": rx_crc not cleared"});
      check(u_calc_crc_w === 16'd0, {tag, ": calc_crc not cleared"});
      check(u_crc_ok_w === 1'b0,    {tag, ": crc_ok not cleared"});
      check(u_tail_zero_ok_w === 1'b0, {tag, ": tail_zero_ok not cleared"});
    end
  endtask

  task automatic capture_unpack;
    begin
      r_epoch            = u_epoch_w;
      r_next_epoch       = u_next_epoch_w;
      r_activation_delta = u_activation_delta_w;
      r_map_id           = u_map_id_w;
      r_reserved         = u_reserved_w;
      r_tail             = u_tail_w;
      r_rx_crc           = u_rx_crc_w;
      r_calc_crc         = u_calc_crc_w;
      r_crc_ok           = u_crc_ok_w;
      r_tail_zero_ok     = u_tail_zero_ok_w;
    end
  endtask

  task automatic check_unpack_hold(input string tag);
    begin
      check(u_epoch_w === r_epoch,                       {tag, ": epoch hold"});
      check(u_next_epoch_w === r_next_epoch,             {tag, ": next_epoch hold"});
      check(u_activation_delta_w === r_activation_delta, {tag, ": act_delta hold"});
      check(u_map_id_w === r_map_id,                     {tag, ": map_id hold"});
      check(u_reserved_w === r_reserved,                 {tag, ": reserved hold"});
      check(u_tail_w === r_tail,                         {tag, ": tail hold"});
      check(u_rx_crc_w === r_rx_crc,                     {tag, ": rx_crc hold"});
      check(u_calc_crc_w === r_calc_crc,                 {tag, ": calc_crc hold"});
      check(u_crc_ok_w === r_crc_ok,                     {tag, ": crc_ok hold"});
      check(u_tail_zero_ok_w === r_tail_zero_ok,         {tag, ": tail_zero_ok hold"});
    end
  endtask

  task automatic expect_unpack(input [79:0] pl, input string tag);
    reg [15:0] exp_calc;
    begin
      exp_calc = crc16_ccitt({pl[79:56], pl[39:6]});
      check(r_epoch === pl[79:76],            {tag, ": epoch mismatch"});
      check(r_next_epoch === pl[75:72],       {tag, ": next_epoch mismatch"});
      check(r_activation_delta === pl[71:60], {tag, ": act_delta mismatch"});
      check(r_map_id === pl[59:56],           {tag, ": map_id mismatch"});
      check(r_reserved === pl[39:6],          {tag, ": reserved mismatch"});
      check(r_tail === pl[5:0],               {tag, ": tail mismatch"});
      check(r_rx_crc === pl[55:40],           {tag, ": rx_crc mismatch"});
      check(r_calc_crc === exp_calc,          {tag, ": calc_crc mismatch"});
      check(r_crc_ok === (exp_calc == pl[55:40]), {tag, ": crc_ok mismatch"});
      check(r_tail_zero_ok === (pl[5:0] == 6'd0), {tag, ": tail_zero_ok mismatch"});
    end
  endtask

  // One pack frame with exact 59-clk latency, 1-clk valid, payload hold,
  // golden-payload comparison, and optional mid-frame start/input disturbance.
  task automatic pack_frame(
      input  [3:0]  e,
      input  [3:0]  ne,
      input  [11:0] ad,
      input  [3:0]  mi,
      input  [33:0] res,
      input  bit    disturb,
      input  string tag,
      output [79:0] payload);
    integer cyc;
    time t_accept, t_valid;
    reg [79:0] golden;
    begin
      golden = golden_payload(e, ne, ad, mi, res);
      @(negedge clk);
      check(p_busy === 1'b0, {tag, ": busy before start"});
      p_epoch = e; p_next_epoch = ne; p_activation_delta = ad;
      p_map_id = mi; p_reserved = res;
      p_start = 1'b1;
      @(posedge clk); t_accept = $time; #1;          // E0: accept
      check(p_busy === 1'b1,  {tag, ": busy not set at E0"});
      check(p_valid === 1'b0, {tag, ": valid early at E0"});
      @(negedge clk); p_start = 1'b0;
      for (cyc = 1; cyc <= 58; cyc = cyc + 1) begin  // E1..E58
        if (disturb && cyc == 20) begin
          p_start = 1'b1;                            // must be ignored
          p_epoch = e ^ 4'hF;
          p_reserved = res ^ 34'h3FFFFFFFF;
        end
        @(posedge clk); #1;
        check(p_busy === 1'b1,  {tag, ": busy dropped mid-frame"});
        check(p_valid === 1'b0, {tag, ": valid early mid-frame"});
        @(negedge clk);
        if (disturb && cyc == 20) begin
          p_start = 1'b0;
          p_epoch = e;
          p_reserved = res;
          cov_gating_pack = cov_gating_pack + 1;
        end
      end
      @(posedge clk); t_valid = $time; #1;           // E59: valid pulse
      check(p_valid === 1'b1, {tag, ": valid not set at E59"});
      check(p_busy === 1'b0,  {tag, ": busy not cleared at E59"});
      check(t_valid - t_accept == 590, {tag, ": latency != 59 clk"});
      payload = p_payload;
      check(payload === golden, {tag, ": payload != golden"});
      @(posedge clk); #1;                            // E60: 1-clk pulse + hold
      check(p_valid === 1'b0,       {tag, ": valid not a 1-cycle pulse"});
      check(p_payload === payload,  {tag, ": payload did not hold"});
      repeat (3) begin
        @(posedge clk); #1;
        check(p_valid === 1'b0,      {tag, ": spurious valid while idle"});
        check(p_payload === payload, {tag, ": payload hold window"});
      end
      cov_pack_frames = cov_pack_frames + 1;
    end
  endtask

  // One unpack frame with exact 59-clk latency, 1-clk valid, output hold,
  // and optional mid-frame start/payload disturbance. Results in r_* regs.
  task automatic unpack_frame(
      input [79:0]  pl,
      input bit     disturb,
      input string  tag);
    integer cyc;
    time t_accept, t_valid;
    begin
      @(negedge clk);
      check(u_busy === 1'b0, {tag, ": busy before start"});
      u_payload = pl;
      u_start = 1'b1;
      @(posedge clk); t_accept = $time; #1;          // E0: accept
      check(u_busy === 1'b1,  {tag, ": busy not set at E0"});
      check(u_valid === 1'b0, {tag, ": valid early at E0"});
      @(negedge clk); u_start = 1'b0;
      for (cyc = 1; cyc <= 58; cyc = cyc + 1) begin  // E1..E58
        if (disturb && cyc == 25) begin
          u_start = 1'b1;                            // must be ignored
          u_payload = pl ^ {80{1'b1}};
        end
        @(posedge clk); #1;
        check(u_busy === 1'b1,  {tag, ": busy dropped mid-frame"});
        check(u_valid === 1'b0, {tag, ": valid early mid-frame"});
        @(negedge clk);
        if (disturb && cyc == 25) begin
          u_start = 1'b0;
          u_payload = pl;
          cov_gating_unpack = cov_gating_unpack + 1;
        end
      end
      @(posedge clk); t_valid = $time; #1;           // E59: valid pulse
      check(u_valid === 1'b1, {tag, ": valid not set at E59"});
      check(u_busy === 1'b0,  {tag, ": busy not cleared at E59"});
      check(t_valid - t_accept == 590, {tag, ": latency != 59 clk"});
      capture_unpack;
      @(posedge clk); #1;                            // E60: 1-clk pulse + hold
      check(u_valid === 1'b0, {tag, ": valid not a 1-cycle pulse"});
      check_unpack_hold({tag, "/E60"});
      repeat (3) begin
        @(posedge clk); #1;
        check(u_valid === 1'b0, {tag, ": spurious valid while idle"});
        check_unpack_hold({tag, "/idle"});
      end
      cov_unpack_frames = cov_unpack_frames + 1;
    end
  endtask

  // Back-to-back pack: valid-to-valid period exactly 60 clk, re-arm on the
  // cycle immediately after valid (no extra idle cycle).
  task automatic b2b_pack;
    time t0, t1, t2, t3;
    reg [79:0] gA, gB;
    begin
      gA = golden_payload(4'd1, 4'd2, 12'd10, 4'd3, 34'd0);
      gB = golden_payload(4'd4, 4'd5, 12'd20, 4'd6, 34'h55555555);
      @(negedge clk);
      check(p_busy === 1'b0, "B2B/pack: busy before start");
      p_epoch = 4'd1; p_next_epoch = 4'd2; p_activation_delta = 12'd10;
      p_map_id = 4'd3; p_reserved = 34'd0;
      p_start = 1'b1;
      @(posedge clk); t0 = $time; #1;                // accept A
      @(negedge clk); p_start = 1'b0;
      repeat (58) @(posedge clk);
      @(posedge clk); t1 = $time; #1;                // valid A
      check(p_valid === 1'b1 && p_busy === 1'b0, "B2B/pack: valid A");
      check(p_payload === gA, "B2B/pack: payload A");
      check(t1 - t0 == 590, "B2B/pack: latency A != 59 clk");
      @(negedge clk);
      p_epoch = 4'd4; p_next_epoch = 4'd5; p_activation_delta = 12'd20;
      p_map_id = 4'd6; p_reserved = 34'h55555555;
      p_start = 1'b1;
      @(posedge clk); t2 = $time; #1;                // accept B (E60)
      check(t2 - t1 == 10, "B2B/pack: re-arm not 1 clk after valid");
      check(p_valid === 1'b0 && p_busy === 1'b1, "B2B/pack: pulse/Busy at re-arm");
      @(negedge clk); p_start = 1'b0;
      repeat (58) @(posedge clk);
      @(posedge clk); t3 = $time; #1;                // valid B
      check(p_valid === 1'b1, "B2B/pack: valid B");
      check(p_payload === gB, "B2B/pack: payload B");
      check(t3 - t1 == 600, "B2B/pack: period != 60 clk");
      @(posedge clk); #1;
      check(p_valid === 1'b0, "B2B/pack: valid B not a 1-cycle pulse");
      check(p_payload === gB, "B2B/pack: payload B hold");
      cov_b2b_pack = cov_b2b_pack + 1;
    end
  endtask

  // Back-to-back unpack: same 60-clk contract; decoded outputs must hold
  // frame A's fields while frame B is in flight.
  task automatic b2b_unpack;
    time t0, t1, t2, t3;
    reg [79:0] gA, gB;
    begin
      gA = golden_payload(4'd1, 4'd2, 12'd10, 4'd3, 34'd0);
      gB = golden_payload(4'd4, 4'd5, 12'd20, 4'd6, 34'h55555555);
      @(negedge clk);
      check(u_busy === 1'b0, "B2B/unpack: busy before start");
      u_payload = gA;
      u_start = 1'b1;
      @(posedge clk); t0 = $time; #1;                // accept A
      @(negedge clk); u_start = 1'b0;
      repeat (58) @(posedge clk);
      @(posedge clk); t1 = $time; #1;                // valid A
      check(u_valid === 1'b1 && u_busy === 1'b0, "B2B/unpack: valid A");
      check(t1 - t0 == 590, "B2B/unpack: latency A != 59 clk");
      capture_unpack;
      expect_unpack(gA, "B2B/unpack/A");
      @(negedge clk);
      u_payload = gB;
      u_start = 1'b1;
      @(posedge clk); t2 = $time; #1;                // accept B (E60)
      check(t2 - t1 == 10, "B2B/unpack: re-arm not 1 clk after valid");
      check(u_valid === 1'b0 && u_busy === 1'b1, "B2B/unpack: pulse/busy at re-arm");
      check_unpack_hold("B2B/unpack/hold-at-rearm");
      @(negedge clk); u_start = 1'b0;
      repeat (29) @(posedge clk);
      @(posedge clk); #1;                            // mid-frame B
      check(u_valid === 1'b0, "B2B/unpack: early valid mid-frame B");
      check_unpack_hold("B2B/unpack/hold-mid-B");
      repeat (28) @(posedge clk);
      @(posedge clk); t3 = $time; #1;                // valid B
      check(u_valid === 1'b1, "B2B/unpack: valid B");
      check(t3 - t1 == 600, "B2B/unpack: period != 60 clk");
      capture_unpack;
      expect_unpack(gB, "B2B/unpack/B");
      @(posedge clk); #1;
      check(u_valid === 1'b0, "B2B/unpack: valid B not a 1-cycle pulse");
      check_unpack_hold("B2B/unpack/hold-after-B");
      cov_b2b_unpack = cov_b2b_unpack + 1;
    end
  endtask

  integer k, b;
  reg [3:0]  e, ne, mi;
  reg [11:0] ad;
  reg [33:0] res;
  reg [79:0] pl, pl_base, bad;

  initial begin
    // ---- Phase 0: reset clears everything -------------------------------
    repeat (4) begin
      @(posedge clk); #1;
      check_all_clear("RESET/init");
    end
    @(negedge clk); rst_n = 1'b1;

    // ---- Phase 1: exact field round-trip across patterns -----------------
    for (k = 0; k < 10; k = k + 1) begin
      case (k)
        0: begin e=4'd0;    ne=4'd0;    ad=12'd0;    mi=4'd0;    res=34'd0; end
        1: begin e=4'hF;    ne=4'hF;    ad=12'hFFF;  mi=4'hF;    res=34'h3FFFFFFFF; end
        2: begin e=4'hA;    ne=4'h5;    ad=12'hAAA;  mi=4'h5;    res=34'h2AAAAAAAA; end
        3: begin e=4'h5;    ne=4'hA;    ad=12'h555;  mi=4'hA;    res=34'h155555555; end
        4: begin e=4'h8;    ne=4'h8;    ad=12'h800;  mi=4'h8;    res=34'h200000000; end
        5: begin e=4'd1;    ne=4'd1;    ad=12'd1;    mi=4'd1;    res=34'd1; end
        6: begin e=4'd0;    ne=4'd0;    ad=12'hFFF;  mi=4'd0;    res=34'd0; end
        7: begin e=4'd1;    ne=4'd2;    ad=12'd3;    mi=4'd4;    res=34'd0; end
        8: begin e=4'd5;    ne=4'd6;    ad=12'd100;  mi=4'd0;    res=34'd0; end
        9: begin e=4'd3;    ne=4'd4;    ad=12'd500;  mi=4'd7;    res=34'h123456789; end
        default: begin e=4'd0; ne=4'd0; ad=12'd0; mi=4'd0; res=34'd0; end
      endcase
      pack_frame(e, ne, ad, mi, res, (k == 2 || k == 4),
                 $sformatf("RT/pack%0d", k), pl);
      unpack_frame(pl, (k == 3 || k == 5), $sformatf("RT/unpack%0d", k));
      expect_unpack(pl, $sformatf("RT/fields%0d", k));
      check(r_epoch === e && r_next_epoch === ne &&
            r_activation_delta === ad && r_map_id === mi &&
            r_reserved === res && r_tail === 6'd0,
            $sformatf("RT%0d: field round-trip mismatch", k));
      check(r_rx_crc === r_calc_crc, $sformatf("RT%0d: rx_crc != calc_crc", k));
      check(r_crc_ok === 1'b1 && r_tail_zero_ok === 1'b1,
            $sformatf("RT%0d: crc_ok/tail_zero_ok not 1", k));
      cov_roundtrip = cov_roundtrip + 1;
    end

    // ---- Phase 2: back-to-back 60-clk period ------------------------------
    b2b_pack;
    b2b_unpack;

    // ---- Phase 3: exhaustive single-bit corruption sweep (80 bits) -------
    pack_frame(4'd3, 4'd4, 12'd500, 4'd7, 34'h123456789, 1'b0, "SWEEP/base", pl_base);
    for (b = 79; b >= 56; b = b - 1) begin           // header [79:56]
      bad = pl_base ^ (80'd1 << b);
      unpack_frame(bad, 1'b0, $sformatf("SWEEP/h%0d", b));
      expect_unpack(bad, $sformatf("SWEEP/h%0d", b));
      check(r_crc_ok === 1'b0, "SWEEP/header: crc_ok not 0");
      check(r_calc_crc !== r_rx_crc, "SWEEP/header: calc_crc == rx_crc");
      check(r_tail_zero_ok === 1'b1, "SWEEP/header: tail_zero_ok not 1");
      cov_flip_header = cov_flip_header + 1;
    end
    for (b = 55; b >= 40; b = b - 1) begin           // crc [55:40]
      bad = pl_base ^ (80'd1 << b);
      unpack_frame(bad, 1'b0, $sformatf("SWEEP/c%0d", b));
      expect_unpack(bad, $sformatf("SWEEP/c%0d", b));
      check(r_crc_ok === 1'b0, "SWEEP/crc: crc_ok not 0");
      check(r_calc_crc !== r_rx_crc, "SWEEP/crc: calc_crc == rx_crc");
      check(r_tail_zero_ok === 1'b1, "SWEEP/crc: tail_zero_ok not 1");
      cov_flip_crc = cov_flip_crc + 1;
    end
    for (b = 39; b >= 6; b = b - 1) begin            // reserved [39:6]
      bad = pl_base ^ (80'd1 << b);
      unpack_frame(bad, 1'b0, $sformatf("SWEEP/r%0d", b));
      expect_unpack(bad, $sformatf("SWEEP/r%0d", b));
      check(r_crc_ok === 1'b0, "SWEEP/reserved: crc_ok not 0");
      check(r_calc_crc !== r_rx_crc, "SWEEP/reserved: calc_crc == rx_crc");
      check(r_tail_zero_ok === 1'b1, "SWEEP/reserved: tail_zero_ok not 1");
      cov_flip_reserved = cov_flip_reserved + 1;
    end
    for (b = 5; b >= 0; b = b - 1) begin             // tail [5:0]
      bad = pl_base ^ (80'd1 << b);
      unpack_frame(bad, 1'b0, $sformatf("SWEEP/t%0d", b));
      expect_unpack(bad, $sformatf("SWEEP/t%0d", b));
      check(r_crc_ok === 1'b1, "SWEEP/tail: crc_ok not 1");
      check(r_tail_zero_ok === 1'b0, "SWEEP/tail: tail_zero_ok not 0");
      check(r_tail === (6'd1 << b), "SWEEP/tail: exact tail value wrong");
      cov_flip_tail = cov_flip_tail + 1;
    end

    // ---- Phase 4: mid-frame synchronous reset abort + recovery ------------
    @(negedge clk);                                  // abort pack mid-CRC
    p_epoch = 4'hF; p_next_epoch = 4'hF; p_activation_delta = 12'hFFF;
    p_map_id = 4'hF; p_reserved = 34'h3FFFFFFFF;
    p_start = 1'b1;
    @(posedge clk); #1;
    check(p_busy === 1'b1, "ABORT/pack: not busy after accept");
    @(negedge clk); p_start = 1'b0;
    repeat (20) @(posedge clk);
    @(negedge clk); rst_n = 1'b0;
    repeat (3) begin
      @(posedge clk); #1;
      check_all_clear("ABORT/pack");
    end
    @(negedge clk); rst_n = 1'b1;
    cov_reset_abort = cov_reset_abort + 1;
    pack_frame(4'd9, 4'd10, 12'd2048, 4'd12, 34'h3F00FF00F, 1'b0, "ABORT/pack-recover", pl);
    unpack_frame(pl, 1'b0, "ABORT/pack-recover-unpack");
    expect_unpack(pl, "ABORT/pack-recover");
    check(r_crc_ok === 1'b1 && r_tail_zero_ok === 1'b1, "ABORT/pack-recover: flags");

    @(negedge clk);                                  // abort unpack mid-CRC
    u_payload = pl_base;
    u_start = 1'b1;
    @(posedge clk); #1;
    check(u_busy === 1'b1, "ABORT/unpack: not busy after accept");
    @(negedge clk); u_start = 1'b0;
    repeat (40) @(posedge clk);
    @(negedge clk); rst_n = 1'b0;
    repeat (3) begin
      @(posedge clk); #1;
      check_all_clear("ABORT/unpack");
    end
    @(negedge clk); rst_n = 1'b1;
    cov_reset_abort = cov_reset_abort + 1;
    unpack_frame(pl_base, 1'b0, "ABORT/unpack-recover");
    expect_unpack(pl_base, "ABORT/unpack-recover");
    check(r_crc_ok === 1'b1 && r_tail_zero_ok === 1'b1, "ABORT/unpack-recover: flags");

    // ---- Coverage closure (exact deterministic counts) --------------------
    check(cov_roundtrip == 10,     "coverage: roundtrip count");
    check(cov_pack_frames == 12,   "coverage: pack frame count");
    check(cov_unpack_frames == 92, "coverage: unpack frame count");
    check(cov_b2b_pack == 1,       "coverage: pack back-to-back count");
    check(cov_b2b_unpack == 1,     "coverage: unpack back-to-back count");
    check(cov_gating_pack == 2,    "coverage: pack gating count");
    check(cov_gating_unpack == 2,  "coverage: unpack gating count");
    check(cov_flip_header == 24,   "coverage: header flip count");
    check(cov_flip_crc == 16,      "coverage: crc flip count");
    check(cov_flip_reserved == 34, "coverage: reserved flip count");
    check(cov_flip_tail == 6,      "coverage: tail flip count");
    check(cov_reset_abort == 2,    "coverage: reset abort count");

    $display("COVERAGE: roundtrip=%0d pack_frames=%0d unpack_frames=%0d b2b_pack=%0d b2b_unpack=%0d",
             cov_roundtrip, cov_pack_frames, cov_unpack_frames, cov_b2b_pack, cov_b2b_unpack);
    $display("COVERAGE: gating_pack=%0d gating_unpack=%0d reset_abort=%0d",
             cov_gating_pack, cov_gating_unpack, cov_reset_abort);
    $display("COVERAGE: flip_header=%0d flip_crc=%0d flip_reserved=%0d flip_tail=%0d",
             cov_flip_header, cov_flip_crc, cov_flip_reserved, cov_flip_tail);
    $display("PASS: tb_ctrl_sc_roundtrip all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
