// WMAS M2-PHY-2 unified PHY allocation subsystem (phy_alloc_top).
// Structural integration of the frozen tdd_timing_gen (v6.3-rev1-m2-freeze)
// and phy_alloc_map (B §5-7, PREREQ-1, ECO v6.3-rev1.4). No superframe timing
// or cluster-bijection math is duplicated here.
// Bit-exact target: reference/wmas_ref/phy_alloc.py (dl_assign_10pair,
// dl_assign_8pair, ul_assign_6mic, dl_partition, ul_slots).
// Glue: global data-symbol counters are formed combinationally from the
// 24-bit frame counter (B §14) and the per-region symbol indices:
//   dl_n = 8f+s = {frame_count, dl_data_sym}   (exact 27-bit concat)
//   ul_u = 5f+t = (f<<2) + f + t               (max 83886079 < 2^27)
// ASSUMPTION A8: zero-latency combinational alignment. tdd_timing_gen decodes
//                are f(sample_idx register) and phy_alloc_map is purely
//                combinational, so dl_n/ul_u, every mapped output and the
//                alloc_valid qualifiers describe the CURRENT sample in the
//                SAME cycle (this wrapper adds no pipeline registers).
// ASSUMPTION A9: dl_data_sym/ul_data_sym read 0 outside their data regions
//                (tdd_timing_gen convention), so dl_n=8f / ul_u=5f there and
//                mapper outputs are don't-care unless the matching
//                dl_alloc_valid / ul_alloc_valid is 1. Query inputs
//                (dl_pair_idx, dl_cluster_idx, ul_mic_idx, ul_slot_idx) are
//                consumer-driven and must be in range (phy_alloc_map A7:
//                j<40, p<10 (p<8 in 8-pair), k<30, m<6).
// rst_n is forwarded to tdd_timing_gen (synchronous active-low there); this
// wrapper is structural + combinational and adds no state of its own.
`default_nettype none
module phy_alloc_top (
    input  wire        clk,
    input  wire        rst_n,               // synchronous, active-low (A8 note above)
    input  wire        sample_en,           // 9.600 MSPS sample strobe
    input  wire        align_pulse,         // re-phase to sample 0 (ZC lock hook)
    input  wire        frame_cnt_load,      // B §14 frame-counter lock hook
    input  wire [23:0] frame_cnt_load_val,
    input  wire [1:0]  dev_sel,             // 0=beltpack 1=mic 2=base (timing A6)
    input  wire        ext_rx,              // D7 extended-RX alternative (mic only)
    // ---- timing / coexistence observability (tdd_timing_gen passthrough) ----
    output wire [12:0] sample_idx,          // 0..4799
    output wire [3:0]  tdd_phase,           // B §15 encoding
    output wire [3:0]  sym_idx,             // 0..14 (timing A3)
    output wire [8:0]  sym_sample_idx,      // 0..275 symbol / 0..329 guard
    output wire [2:0]  dl_data_sym,         // s=0..7, 0 when inactive
    output wire [2:0]  ul_data_sym,         // t=0..4, 0 when inactive
    output wire        dl_sync_active,
    output wire        dl_data_active,
    output wire        dl_active,
    output wire        ul_sync_active,
    output wire        ul_data_active,
    output wire        ul_active,
    output wire        guard1_active,
    output wire        guard2_active,
    output wire        guard_active,
    output wire        ta_active,
    output wire        frame_tick,          // sample_idx==0 (timing A4)
    output wire        sym_tick,            // first sample of each symbol (A4)
    output wire [23:0] frame_count,         // B §14, 24-bit
    output wire        mesh_tx_enable,      // muxed by dev_sel/ext_rx
    output wire        mesh_tx_enable_bp,
    output wire        mesh_tx_enable_mic,
    output wire        mesh_tx_enable_mic_ext,
    output wire        mesh_tx_enable_base,
    // ---- allocator query inputs (consumer-driven, A7/A9) ----
    input  wire        mode_8pair,          // 0: 10-pair R=3/4, 1: 8-pair PREREQ-1
    input  wire [3:0]  dl_pair_idx,         // p = 0..9 (0..7 in 8-pair)
    input  wire [5:0]  dl_cluster_idx,      // j = 0..39
    input  wire [2:0]  ul_mic_idx,          // m = 0..5
    input  wire [4:0]  ul_slot_idx,         // k = 0..29
    // ---- derived global data-symbol counters (observability, A8/A9) ----
    output wire [26:0] dl_n,                // n = 8f+s
    output wire [26:0] ul_u,                // u = 5f+t
    // ---- allocation qualifiers (same-cycle, A8) ----
    output wire        dl_alloc_valid,
    output wire        ul_alloc_valid,
    // ---- mapper outputs (names/widths == rtl/phy_alloc_map.sv) ----
    output wire [3:0]  dl_pair_owner,       // owner pair of cluster dl_cluster_idx
    output wire [2:0]  ul_mic_owner,        // owner mic of slot ul_slot_idx
    output wire [5:0]  dl_pair_c0,          // clusters of pair dl_pair_idx (ascending)
    output wire [5:0]  dl_pair_c1,
    output wire [5:0]  dl_pair_c2,
    output wire [5:0]  dl_pair_c3,
    output wire [5:0]  dl_pair_c4,          // 8-pair only
    output wire        dl_pair_c4_valid,
    output wire [4:0]  ul_mic_k0,           // slots of mic ul_mic_idx (ascending)
    output wire [4:0]  ul_mic_k1,
    output wire [4:0]  ul_mic_k2,
    output wire [4:0]  ul_mic_k3,
    output wire [4:0]  ul_mic_k4,
    output wire [125:0] dl_pilot_bins,      // 14 bins, packed LE 9-bit signed
    output wire [89:0]  dl_ctrl_bins,       // 10 bins, packed LE 9-bit signed
    output wire [35:0]  dl_cluster_bins,    // 4 bins of cluster dl_cluster_idx @ s
    output wire [53:0]  ul_slot_bins        // 6 bins of slot ul_slot_idx (static)
);

  // ---- timing & coexistence core (frozen; do not modify) ----
  tdd_timing_gen u_timing (
    .clk(clk), .rst_n(rst_n),
    .sample_en(sample_en), .align_pulse(align_pulse),
    .frame_cnt_load(frame_cnt_load), .frame_cnt_load_val(frame_cnt_load_val),
    .dev_sel(dev_sel), .ext_rx(ext_rx),
    .sample_idx(sample_idx), .tdd_phase(tdd_phase), .sym_idx(sym_idx),
    .sym_sample_idx(sym_sample_idx),
    .dl_data_sym(dl_data_sym), .ul_data_sym(ul_data_sym),
    .dl_sync_active(dl_sync_active), .dl_data_active(dl_data_active),
    .dl_active(dl_active),
    .ul_sync_active(ul_sync_active), .ul_data_active(ul_data_active),
    .ul_active(ul_active),
    .guard1_active(guard1_active), .guard2_active(guard2_active),
    .guard_active(guard_active), .ta_active(ta_active),
    .frame_tick(frame_tick), .sym_tick(sym_tick),
    .frame_count(frame_count),
    .mesh_tx_enable(mesh_tx_enable),
    .mesh_tx_enable_bp(mesh_tx_enable_bp),
    .mesh_tx_enable_mic(mesh_tx_enable_mic),
    .mesh_tx_enable_mic_ext(mesh_tx_enable_mic_ext),
    .mesh_tx_enable_base(mesh_tx_enable_base)
  );

  // ---- global symbol-counter glue (combinational, A8) ----
  // n = 8f+s: exact concatenation 24+3=27 bits; max 8*(2^24-1)+7 = 2^27-1.
  assign dl_n = {frame_count, dl_data_sym};

  // u = 5f+t: 5f = (f<<2)+f; max 5*(2^24-1)+4 = 83886079 < 2^27 (no overflow).
  wire [26:0] fc27 = {3'd0, frame_count};
  assign ul_u = (fc27 << 2) + fc27 + {24'd0, ul_data_sym};

  // ---- cluster & slot mapper (frozen; do not modify) ----
  phy_alloc_map u_alloc (
    .mode_8pair(mode_8pair),
    .dl_n(dl_n), .ul_u(ul_u),
    .dl_cluster_q(dl_cluster_idx), .dl_pair_owner(dl_pair_owner),
    .ul_slot_q(ul_slot_idx), .ul_mic_owner(ul_mic_owner),
    .dl_pair_q(dl_pair_idx),
    .dl_pair_c0(dl_pair_c0), .dl_pair_c1(dl_pair_c1),
    .dl_pair_c2(dl_pair_c2), .dl_pair_c3(dl_pair_c3),
    .dl_pair_c4(dl_pair_c4), .dl_pair_c4_valid(dl_pair_c4_valid),
    .ul_mic_q(ul_mic_idx),
    .ul_mic_k0(ul_mic_k0), .ul_mic_k1(ul_mic_k1),
    .ul_mic_k2(ul_mic_k2), .ul_mic_k3(ul_mic_k3),
    .ul_mic_k4(ul_mic_k4),
    .dl_sym_q(dl_data_sym),
    .dl_pilot_bins(dl_pilot_bins), .dl_ctrl_bins(dl_ctrl_bins),
    .dl_cluster_bins(dl_cluster_bins), .ul_slot_bins(ul_slot_bins)
  );

  // ---- same-cycle qualifiers (A8): mapped outputs are meaningful only while
  // the matching data region is active; sync/guard samples force both low. ----
  assign dl_alloc_valid = dl_data_active;
  assign ul_alloc_valid = ul_data_active;

endmodule
`default_nettype wire
