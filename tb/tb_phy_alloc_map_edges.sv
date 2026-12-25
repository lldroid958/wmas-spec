// tb/tb_phy_alloc_map_edges.sv
// =============================================================================
// Task 54 (M2-PHY-2, B 5-7, PREREQ-1, ECO v6.3-rev1.4): phy_alloc_map
// bijection, mode-switch and wraparound sweep.  Standalone, self-checking,
// deterministic, Icarus (-g2012) compatible.
//
// Checks:
//  1. 10-pair bijection over a full mod-10 dl_n cycle plus high 27-bit
//     counters near 2^27-1: 40 clusters -> 10 owners (4 each), c4 == 0,
//     c4_valid == 0, pair lists are the exact ascending inverse.
//  2. 8-pair bijection over all 64 (s8, f8) combinations plus high 27-bit
//     counters: 40 clusters -> 8 owners (5 each), c4_valid == 1, pair lists
//     are the exact ascending inverse.
//  3. UL bijection over a full mod-6 ul_u cycle plus high 27-bit counters:
//     30 slots -> 6 mics (5 each), mic lists are the exact ascending inverse.
//  4. DL symbol partition for all 8 symbols: 14 pilots strictly ascending
//     (no DC), 10 control bins disjoint and strictly ascending, pilots +
//     control + 40x4 cluster bins cover all 184 active bins exactly once.
//  5. UL slot bins for all 30 slots: 6 bins strictly ascending (no DC),
//     covering all 180 active bins exactly once.
//  6. Mode switch 0 -> 1 -> 0 at identical dl_n restores the 10-pair outputs.
//
// Expected values are computed from the reference forms in
// reference/wmas_ref/phy_alloc.py (mathematical mod via mod_pos), not copied
// from the RTL's widened-sum expressions.
//
// Race-free: purely combinational DUT, stimulus driven then settled with #1
// before sampling.
//
// # ASSUMPTION: 1 ns combinational settling step and 1 ms watchdog (schedule
//   is ~5 us of sim time); TB-local constants 40/10/8/30/6/184/180/14/10/4/5
//   mirror rtl/phy_alloc_map.sv and reference/wmas_ref/phy_alloc.py (no
//   params/*.yaml values are needed).
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_phy_alloc_map_edges;

  reg         mode_8pair = 1'b0;
  reg  [26:0] dl_n = 27'd0;
  reg  [26:0] ul_u = 27'd0;
  reg  [5:0]  dl_cluster_q = 6'd0;
  reg  [4:0]  ul_slot_q = 5'd0;
  reg  [3:0]  dl_pair_q = 4'd0;
  reg  [2:0]  ul_mic_q = 3'd0;
  reg  [2:0]  dl_sym_q = 3'd0;

  wire [3:0]   dl_pair_owner;
  wire [2:0]   ul_mic_owner;
  wire [5:0]   dl_pair_c0, dl_pair_c1, dl_pair_c2, dl_pair_c3, dl_pair_c4;
  wire         dl_pair_c4_valid;
  wire [4:0]   ul_mic_k0, ul_mic_k1, ul_mic_k2, ul_mic_k3, ul_mic_k4;
  wire [125:0] dl_pilot_bins;
  wire [89:0]  dl_ctrl_bins;
  wire [35:0]  dl_cluster_bins;
  wire [53:0]  ul_slot_bins;

  phy_alloc_map u_dut (
      .mode_8pair       (mode_8pair),
      .dl_n             (dl_n),
      .ul_u             (ul_u),
      .dl_cluster_q     (dl_cluster_q),
      .dl_pair_owner    (dl_pair_owner),
      .ul_slot_q        (ul_slot_q),
      .ul_mic_owner     (ul_mic_owner),
      .dl_pair_q        (dl_pair_q),
      .dl_pair_c0       (dl_pair_c0),
      .dl_pair_c1       (dl_pair_c1),
      .dl_pair_c2       (dl_pair_c2),
      .dl_pair_c3       (dl_pair_c3),
      .dl_pair_c4       (dl_pair_c4),
      .dl_pair_c4_valid (dl_pair_c4_valid),
      .ul_mic_q         (ul_mic_q),
      .ul_mic_k0        (ul_mic_k0),
      .ul_mic_k1        (ul_mic_k1),
      .ul_mic_k2        (ul_mic_k2),
      .ul_mic_k3        (ul_mic_k3),
      .ul_mic_k4        (ul_mic_k4),
      .dl_sym_q         (dl_sym_q),
      .dl_pilot_bins    (dl_pilot_bins),
      .dl_ctrl_bins     (dl_ctrl_bins),
      .dl_cluster_bins  (dl_cluster_bins),
      .ul_slot_bins     (ul_slot_bins)
  );

  // ---- TB-independent expected-value helpers (reference forms) ------------
  function automatic integer mod_pos(input integer a, input integer m);
    integer r;
    begin
      r = a % m;
      if (r < 0) r = r + m;
      mod_pos = r;
    end
  endfunction

  // dl_assign_10pair: p = (r + n + q) mod 10, j = 10q + r.
  function automatic integer exp_own10(input integer j, input integer n10);
    exp_own10 = (j % 10 + n10 + j / 10) % 10;
  endfunction

  // dl_assign_8pair inverse: j = 8b + ((p + s + f) mod 8).
  function automatic integer exp_own8(input integer j, input integer s8,
                                      input integer f8);
    exp_own8 = mod_pos(j % 8 - s8 - f8, 8);
  endfunction

  // ul_assign_6mic: m = (r + u + q) mod 6, k = 6q + r.
  function automatic integer exp_ownul(input integer k, input integer u6);
    exp_ownul = (k % 6 + u6 + k / 6) % 6;
  endfunction

  // Active-index -> signed FFT bin (DL: 184 bins, UL: 180 bins).
  function automatic integer dl_idx2bin(input integer a);
    dl_idx2bin = (a < 92) ? (a - 92) : (a - 91);
  endfunction
  function automatic integer ul_idx2bin(input integer a);
    ul_idx2bin = (a < 90) ? (a - 90) : (a - 89);
  endfunction
  function automatic integer dl_bin2idx(input integer b);
    dl_bin2idx = (b < 0) ? (b + 92) : (b + 91);
  endfunction

  // Coverage counters (exact deterministic counts asserted at the end).
  integer cov_n10 = 0;          // 10-pair dl_n sweep points
  integer cov_j10 = 0;          // 10-pair cluster->owner checks
  integer cov_p10 = 0;          // 10-pair pair->cluster list checks
  integer cov_n8 = 0;           // 8-pair dl_n sweep points
  integer cov_j8 = 0;           // 8-pair cluster->owner checks
  integer cov_p8 = 0;           // 8-pair pair->cluster list checks
  integer cov_u6 = 0;           // UL ul_u sweep points
  integer cov_k6 = 0;           // UL slot->owner checks
  integer cov_m6 = 0;           // UL mic->slot list checks
  integer cov_mode_switch = 0;  // 0->1->0 mode-switch round trips
  integer cov_sym = 0;          // DL symbols partition-checked
  integer cov_clus = 0;         // cluster 4-bin reads checked
  integer cov_dl_bins = 0;      // DL active-bin coverage marks checked
  integer cov_ul_slots = 0;     // UL slots checked
  integer cov_ul_bins = 0;      // UL active-bin coverage marks checked

  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t: %s", $time, msg);
    end
  endtask

  // Watchdog: generous margin over the ~5 us deterministic schedule.
  initial begin
    #1000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // ---- sweep tables --------------------------------------------------------
  // 10-pair: full mod-10 cycle + high counters near 2^27-1.
  integer n10_vals [0:12];
  // 8-pair: all 64 (s8,f8) combos (n = 8f+s, f,s = 0..7) + high counters.
  integer n8_vals [0:66];
  // UL: full mod-6 cycle + high counters near 2^27-1.
  integer u6_vals [0:8];

  integer own10 [0:39];   // recorded cluster->owner map for current dl_n
  integer own8 [0:39];
  integer ownul [0:29];   // recorded slot->owner map for current ul_u
  integer cnt10 [0:9];
  integer cnt8 [0:7];
  integer cntul [0:5];
  integer pc [0:4];       // pair->cluster list snapshot
  integer mk [0:4];       // mic->slot list snapshot
  integer i, j, p, k, m, s, f, n, u, idx, hi;
  integer b0, b1, b2, b3, b4, b5;
  integer snap_own, snap_c0, snap_c1, snap_c2, snap_c3;

  // DL partition expected model (reference dl_partition).
  integer pbase [0:13];   // reference DL_PILOTS, sorted ascending
  integer pidx [0:13];
  integer exp_pilot [0:13];
  integer exp_ctrl [0:9];
  integer exp_data [0:159];
  integer pmark [0:183];
  integer seen [0:183];
  integer seen_ul [0:179];
  integer np_cnt, d_cnt, c_cnt, t, tmp;

  task automatic mark_dl(input integer bin);
    begin
      check(bin != 0, "DL partition: DC bin 0 emitted");
      check(bin >= -92 && bin <= 92, "DL partition: bin outside [-92,92]");
      seen[dl_bin2idx(bin)] = seen[dl_bin2idx(bin)] + 1;
    end
  endtask

  initial begin
    // Sweep tables.
    for (i = 0; i < 10; i = i + 1) n10_vals[i] = i;
    n10_vals[10] = 27'h7FF_FFFF;
    n10_vals[11] = 27'h7FF_FFFE;
    n10_vals[12] = 27'h400_0000;
    for (i = 0; i < 64; i = i + 1) n8_vals[i] = i;
    n8_vals[64] = 27'h7FF_FFFF;
    n8_vals[65] = 27'h7FF_FFFE;
    n8_vals[66] = 27'h400_0000;
    for (i = 0; i < 6; i = i + 1) u6_vals[i] = i;
    u6_vals[6] = 27'h7FF_FFFF;
    u6_vals[7] = 27'h7FF_FFFE;
    u6_vals[8] = 27'h400_0000;

    // Reference base pilots (sorted): +-6, +-19, ..., +-84.
    pbase[0] = -84; pbase[1] = -71; pbase[2] = -58; pbase[3] = -45;
    pbase[4] = -32; pbase[5] = -19; pbase[6] = -6;  pbase[7] = 6;
    pbase[8] = 19;  pbase[9] = 32;  pbase[10] = 45; pbase[11] = 58;
    pbase[12] = 71; pbase[13] = 84;

    // ---- 1. 10-pair bijection sweep ----------------------------------------
    mode_8pair = 1'b0;
    for (idx = 0; idx < 13; idx = idx + 1) begin
      n = n10_vals[idx];
      dl_n = n[26:0];
      for (p = 0; p < 10; p = p + 1) cnt10[p] = 0;
      for (j = 0; j < 40; j = j + 1) begin
        dl_cluster_q = j[5:0];
        #1;
        check(dl_pair_owner < 10, "10-pair: owner out of range");
        check(dl_pair_owner == exp_own10(j, n % 10),
              "10-pair: cluster->owner mismatch");
        own10[j] = dl_pair_owner;
        cnt10[dl_pair_owner] = cnt10[dl_pair_owner] + 1;
        cov_j10 = cov_j10 + 1;
      end
      for (p = 0; p < 10; p = p + 1)
        check(cnt10[p] == 4, "10-pair: owner does not hold 4 clusters");
      for (p = 0; p < 10; p = p + 1) begin
        dl_pair_q = p[3:0];
        #1;
        check(dl_pair_c4_valid === 1'b0, "10-pair: c4_valid not 0");
        check(dl_pair_c4 === 6'd0, "10-pair: c4 not 0");
        pc[0] = dl_pair_c0; pc[1] = dl_pair_c1;
        pc[2] = dl_pair_c2; pc[3] = dl_pair_c3;
        for (i = 0; i < 4; i = i + 1) begin
          check(pc[i] < 40, "10-pair: list cluster out of range");
          check(own10[pc[i]] == p, "10-pair: list not inverse of owner map");
          check(pc[i] == 10 * i + mod_pos(p - n % 10 - i, 10),
                "10-pair: list differs from reference dl_assign_10pair");
          if (i > 0)
            check(pc[i] > pc[i-1], "10-pair: list not strictly ascending");
        end
        cov_p10 = cov_p10 + 1;
      end
      cov_n10 = cov_n10 + 1;
    end

    // ---- 2. 8-pair bijection sweep (PREREQ-1) -------------------------------
    mode_8pair = 1'b1;
    for (idx = 0; idx < 67; idx = idx + 1) begin
      n = n8_vals[idx];
      dl_n = n[26:0];
      s = n % 8;
      f = (n / 8) % 8;
      for (p = 0; p < 8; p = p + 1) cnt8[p] = 0;
      for (j = 0; j < 40; j = j + 1) begin
        dl_cluster_q = j[5:0];
        #1;
        check(dl_pair_owner < 8, "8-pair: owner out of range");
        check(dl_pair_owner == exp_own8(j, s, f),
              "8-pair: cluster->owner mismatch");
        own8[j] = dl_pair_owner;
        cnt8[dl_pair_owner] = cnt8[dl_pair_owner] + 1;
        cov_j8 = cov_j8 + 1;
      end
      for (p = 0; p < 8; p = p + 1)
        check(cnt8[p] == 5, "8-pair: owner does not hold 5 clusters");
      for (p = 0; p < 8; p = p + 1) begin
        dl_pair_q = p[3:0];
        #1;
        check(dl_pair_c4_valid === 1'b1, "8-pair: c4_valid not 1");
        pc[0] = dl_pair_c0; pc[1] = dl_pair_c1; pc[2] = dl_pair_c2;
        pc[3] = dl_pair_c3; pc[4] = dl_pair_c4;
        for (i = 0; i < 5; i = i + 1) begin
          check(pc[i] < 40, "8-pair: list cluster out of range");
          check(own8[pc[i]] == p, "8-pair: list not inverse of owner map");
          check(pc[i] == 8 * i + mod_pos(p + s + f, 8),
                "8-pair: list differs from reference dl_assign_8pair");
          if (i > 0)
            check(pc[i] > pc[i-1], "8-pair: list not strictly ascending");
        end
        cov_p8 = cov_p8 + 1;
      end
      cov_n8 = cov_n8 + 1;
    end

    // ---- 3. UL bijection sweep ----------------------------------------------
    for (idx = 0; idx < 9; idx = idx + 1) begin
      u = u6_vals[idx];
      ul_u = u[26:0];
      for (m = 0; m < 6; m = m + 1) cntul[m] = 0;
      for (k = 0; k < 30; k = k + 1) begin
        ul_slot_q = k[4:0];
        #1;
        check(ul_mic_owner < 6, "UL: owner out of range");
        check(ul_mic_owner == exp_ownul(k, u % 6),
              "UL: slot->owner mismatch");
        ownul[k] = ul_mic_owner;
        cntul[ul_mic_owner] = cntul[ul_mic_owner] + 1;
        cov_k6 = cov_k6 + 1;
      end
      for (m = 0; m < 6; m = m + 1)
        check(cntul[m] == 5, "UL: owner does not hold 5 slots");
      for (m = 0; m < 6; m = m + 1) begin
        ul_mic_q = m[2:0];
        #1;
        mk[0] = ul_mic_k0; mk[1] = ul_mic_k1; mk[2] = ul_mic_k2;
        mk[3] = ul_mic_k3; mk[4] = ul_mic_k4;
        for (i = 0; i < 5; i = i + 1) begin
          check(mk[i] < 30, "UL: list slot out of range");
          check(ownul[mk[i]] == m, "UL: list not inverse of owner map");
          check(mk[i] == 6 * i + mod_pos(m - u % 6 - i, 6),
                "UL: list differs from reference ul_assign_6mic");
          if (i > 0)
            check(mk[i] > mk[i-1], "UL: list not strictly ascending");
        end
        cov_m6 = cov_m6 + 1;
      end
      cov_u6 = cov_u6 + 1;
    end

    // ---- 4. DL symbol partition sweep ---------------------------------------
    for (s = 0; s < 8; s = s + 1) begin
      dl_sym_q = s[2:0];
      // Expected pilots: base active indices + 2s mod 184, sorted ascending.
      for (i = 0; i < 14; i = i + 1)
        pidx[i] = (dl_bin2idx(pbase[i]) + 2 * s) % 184;
      for (i = 1; i < 14; i = i + 1) begin
        tmp = pidx[i];
        j = i - 1;
        while (j >= 0 && pidx[j] > tmp) begin
          pidx[j+1] = pidx[j];
          j = j - 1;
        end
        pidx[j+1] = tmp;
      end
      for (i = 0; i < 14; i = i + 1) exp_pilot[i] = dl_idx2bin(pidx[i]);
      for (i = 0; i < 184; i = i + 1) begin
        pmark[i] = 0;
        seen[i] = 0;
      end
      for (i = 0; i < 14; i = i + 1) pmark[pidx[i]] = 1;
      // Control at non-pilot ranks 8+17k; remaining 160 bins form clusters.
      np_cnt = 0; d_cnt = 0; c_cnt = 0;
      for (i = 0; i < 184; i = i + 1) begin
        if (pmark[i] == 0) begin
          if (np_cnt >= 8 && ((np_cnt - 8) % 17) == 0) begin
            exp_ctrl[c_cnt] = dl_idx2bin(i);
            c_cnt = c_cnt + 1;
          end else begin
            exp_data[d_cnt] = dl_idx2bin(i);
            d_cnt = d_cnt + 1;
          end
          np_cnt = np_cnt + 1;
        end
      end
      check(c_cnt == 10, "DL partition: expected model ctrl count");
      check(d_cnt == 160, "DL partition: expected model data count");
      #1;
      for (i = 0; i < 14; i = i + 1) begin
        b0 = $signed(dl_pilot_bins[9*i +: 9]);
        check(b0 == exp_pilot[i], "DL partition: pilot bin mismatch");
        if (i > 0) begin
          b1 = $signed(dl_pilot_bins[9*(i-1) +: 9]);
          check(b0 > b1, "DL partition: pilots not strictly ascending");
        end
        mark_dl(b0);
      end
      for (i = 0; i < 10; i = i + 1) begin
        b0 = $signed(dl_ctrl_bins[9*i +: 9]);
        check(b0 == exp_ctrl[i], "DL partition: control bin mismatch");
        check(pmark[dl_bin2idx(b0)] == 0,
              "DL partition: control bin overlaps a pilot");
        if (i > 0) begin
          b1 = $signed(dl_ctrl_bins[9*(i-1) +: 9]);
          check(b0 > b1, "DL partition: control not strictly ascending");
        end
        mark_dl(b0);
      end
      for (j = 0; j < 40; j = j + 1) begin
        dl_cluster_q = j[5:0];
        #1;
        for (i = 0; i < 4; i = i + 1) begin
          b0 = $signed(dl_cluster_bins[9*i +: 9]);
          check(b0 == exp_data[4*j + i],
                "DL partition: cluster bin mismatch");
          if (i > 0) begin
            b1 = $signed(dl_cluster_bins[9*(i-1) +: 9]);
            check(b0 > b1, "DL partition: cluster bins not ascending");
          end
          mark_dl(b0);
        end
        cov_clus = cov_clus + 1;
      end
      for (i = 0; i < 184; i = i + 1) begin
        check(seen[i] == 1, "DL partition: active bin not covered exactly once");
        cov_dl_bins = cov_dl_bins + 1;
      end
      cov_sym = cov_sym + 1;
    end

    // ---- 5. UL slot bin sweep ------------------------------------------------
    for (i = 0; i < 180; i = i + 1) seen_ul[i] = 0;
    for (k = 0; k < 30; k = k + 1) begin
      ul_slot_q = k[4:0];
      #1;
      for (i = 0; i < 6; i = i + 1) begin
        b0 = $signed(ul_slot_bins[9*i +: 9]);
        check(b0 == ul_idx2bin(6*k + i), "UL slots: bin mismatch");
        check(b0 != 0, "UL slots: DC bin 0 emitted");
        check(b0 >= -90 && b0 <= 90, "UL slots: bin outside [-90,90]");
        if (i > 0) begin
          b1 = $signed(ul_slot_bins[9*(i-1) +: 9]);
          check(b0 > b1, "UL slots: bins not strictly ascending");
        end
        seen_ul[(b0 < 0) ? (b0 + 90) : (b0 + 89)] =
            seen_ul[(b0 < 0) ? (b0 + 90) : (b0 + 89)] + 1;
      end
      cov_ul_slots = cov_ul_slots + 1;
    end
    for (i = 0; i < 180; i = i + 1) begin
      check(seen_ul[i] == 1, "UL slots: active bin not covered exactly once");
      cov_ul_bins = cov_ul_bins + 1;
    end

    // ---- 6. Mode switch 0 -> 1 -> 0 at identical dl_n ------------------------
    for (idx = 0; idx < 4; idx = idx + 1) begin
      case (idx)
        0: n = 0;
        1: n = 5;
        2: n = 63;
        default: n = 27'h7FF_FFFF;
      endcase
      dl_n = n[26:0];
      dl_cluster_q = 6'd0;
      dl_pair_q = 4'd0;
      mode_8pair = 1'b0;
      #1;
      snap_own = dl_pair_owner;
      snap_c0 = dl_pair_c0; snap_c1 = dl_pair_c1;
      snap_c2 = dl_pair_c2; snap_c3 = dl_pair_c3;
      check(snap_own == exp_own10(0, n % 10), "mode-switch: 10-pair owner");
      check(dl_pair_c4_valid === 1'b0, "mode-switch: 10-pair c4_valid");
      check(dl_pair_c4 === 6'd0, "mode-switch: 10-pair c4");
      mode_8pair = 1'b1;
      #1;
      check(dl_pair_owner == exp_own8(0, n % 8, (n / 8) % 8),
            "mode-switch: 8-pair owner");
      check(dl_pair_c4_valid === 1'b1, "mode-switch: 8-pair c4_valid");
      check(dl_pair_c4 < 40, "mode-switch: 8-pair c4 range");
      mode_8pair = 1'b0;
      #1;
      check(dl_pair_owner == snap_own[3:0], "mode-switch: owner not restored");
      check(dl_pair_c0 == snap_c0[5:0], "mode-switch: c0 not restored");
      check(dl_pair_c1 == snap_c1[5:0], "mode-switch: c1 not restored");
      check(dl_pair_c2 == snap_c2[5:0], "mode-switch: c2 not restored");
      check(dl_pair_c3 == snap_c3[5:0], "mode-switch: c3 not restored");
      check(dl_pair_c4_valid === 1'b0, "mode-switch: c4_valid not restored");
      check(dl_pair_c4 === 6'd0, "mode-switch: c4 not restored");
      cov_mode_switch = cov_mode_switch + 1;
    end

    // ---- Coverage closure (exact deterministic counts) -----------------------
    check(cov_n10 == 13,          "coverage: 10-pair dl_n points");
    check(cov_j10 == 520,         "coverage: 10-pair cluster checks");
    check(cov_p10 == 130,         "coverage: 10-pair pair lists");
    check(cov_n8 == 67,           "coverage: 8-pair dl_n points");
    check(cov_j8 == 2680,         "coverage: 8-pair cluster checks");
    check(cov_p8 == 536,          "coverage: 8-pair pair lists");
    check(cov_u6 == 9,            "coverage: UL ul_u points");
    check(cov_k6 == 270,          "coverage: UL slot checks");
    check(cov_m6 == 54,           "coverage: UL mic lists");
    check(cov_mode_switch == 4,   "coverage: mode-switch round trips");
    check(cov_sym == 8,           "coverage: DL symbols");
    check(cov_clus == 320,        "coverage: cluster bin reads");
    check(cov_dl_bins == 1472,    "coverage: DL active-bin marks");
    check(cov_ul_slots == 30,     "coverage: UL slots");
    check(cov_ul_bins == 180,     "coverage: UL active-bin marks");

    $display("COVERAGE: n10=%0d j10=%0d p10=%0d n8=%0d j8=%0d p8=%0d",
             cov_n10, cov_j10, cov_p10, cov_n8, cov_j8, cov_p8);
    $display("COVERAGE: u6=%0d k6=%0d m6=%0d mode_switch=%0d",
             cov_u6, cov_k6, cov_m6, cov_mode_switch);
    $display("COVERAGE: sym=%0d clus=%0d dl_bins=%0d ul_slots=%0d ul_bins=%0d",
             cov_sym, cov_clus, cov_dl_bins, cov_ul_slots, cov_ul_bins);
    $display("PASS: tb_phy_alloc_map_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
