// Flat cocotb wrapper for the M2 timing/alloc/CRC DUTs (E §3).
`timescale 1ns/1ps
`default_nettype none
module tb_phy_timing_top (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sample_en,
    input  wire        align_pulse,
    input  wire        frame_cnt_load,
    input  wire [23:0] frame_cnt_load_val,
    input  wire [1:0]  dev_sel,
    input  wire        ext_rx,
    output wire [12:0] sample_idx,
    output wire [3:0]  tdd_phase,
    output wire [3:0]  sym_idx,
    output wire [8:0]  sym_sample_idx,
    output wire [2:0]  dl_data_sym,
    output wire [2:0]  ul_data_sym,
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
    output wire        frame_tick,
    output wire        sym_tick,
    output wire [23:0] frame_count,
    output wire        mesh_tx_enable,
    output wire        mesh_tx_enable_bp,
    output wire        mesh_tx_enable_mic,
    output wire        mesh_tx_enable_mic_ext,
    output wire        mesh_tx_enable_base,
    // alloc map
    input  wire        mode_8pair,
    input  wire [26:0] dl_n,
    input  wire [26:0] ul_u,
    input  wire [5:0]  dl_cluster_q,
    output wire [3:0]  dl_pair_owner,
    input  wire [4:0]  ul_slot_q,
    output wire [2:0]  ul_mic_owner,
    input  wire [3:0]  dl_pair_q,
    output wire [5:0]  dl_pair_c0,
    output wire [5:0]  dl_pair_c1,
    output wire [5:0]  dl_pair_c2,
    output wire [5:0]  dl_pair_c3,
    output wire [5:0]  dl_pair_c4,
    output wire        dl_pair_c4_valid,
    input  wire [2:0]  ul_mic_q,
    output wire [4:0]  ul_mic_k0,
    output wire [4:0]  ul_mic_k1,
    output wire [4:0]  ul_mic_k2,
    output wire [4:0]  ul_mic_k3,
    output wire [4:0]  ul_mic_k4,
    input  wire [2:0]  dl_sym_q,
    output wire [125:0] dl_pilot_bins,
    output wire [89:0]  dl_ctrl_bins,
    output wire [35:0]  dl_cluster_bins,
    output wire [53:0]  ul_slot_bins,
    // crc
    input  wire        crc_init,
    input  wire        crc_en,
    input  wire        crc_bit,
    output wire [15:0] crc
);
  tdd_timing_gen u_timing (
    .clk(clk), .rst_n(rst_n), .sample_en(sample_en), .align_pulse(align_pulse),
    .frame_cnt_load(frame_cnt_load), .frame_cnt_load_val(frame_cnt_load_val),
    .dev_sel(dev_sel), .ext_rx(ext_rx),
    .sample_idx(sample_idx), .tdd_phase(tdd_phase), .sym_idx(sym_idx),
    .sym_sample_idx(sym_sample_idx), .dl_data_sym(dl_data_sym), .ul_data_sym(ul_data_sym),
    .dl_sync_active(dl_sync_active), .dl_data_active(dl_data_active), .dl_active(dl_active),
    .ul_sync_active(ul_sync_active), .ul_data_active(ul_data_active), .ul_active(ul_active),
    .guard1_active(guard1_active), .guard2_active(guard2_active), .guard_active(guard_active),
    .ta_active(ta_active), .frame_tick(frame_tick), .sym_tick(sym_tick),
    .frame_count(frame_count),
    .mesh_tx_enable(mesh_tx_enable), .mesh_tx_enable_bp(mesh_tx_enable_bp),
    .mesh_tx_enable_mic(mesh_tx_enable_mic), .mesh_tx_enable_mic_ext(mesh_tx_enable_mic_ext),
    .mesh_tx_enable_base(mesh_tx_enable_base)
  );

  phy_alloc_map u_alloc (
    .mode_8pair(mode_8pair), .dl_n(dl_n), .ul_u(ul_u),
    .dl_cluster_q(dl_cluster_q), .dl_pair_owner(dl_pair_owner),
    .ul_slot_q(ul_slot_q), .ul_mic_owner(ul_mic_owner),
    .dl_pair_q(dl_pair_q),
    .dl_pair_c0(dl_pair_c0), .dl_pair_c1(dl_pair_c1), .dl_pair_c2(dl_pair_c2),
    .dl_pair_c3(dl_pair_c3), .dl_pair_c4(dl_pair_c4), .dl_pair_c4_valid(dl_pair_c4_valid),
    .ul_mic_q(ul_mic_q),
    .ul_mic_k0(ul_mic_k0), .ul_mic_k1(ul_mic_k1), .ul_mic_k2(ul_mic_k2),
    .ul_mic_k3(ul_mic_k3), .ul_mic_k4(ul_mic_k4),
    .dl_sym_q(dl_sym_q), .dl_pilot_bins(dl_pilot_bins), .dl_ctrl_bins(dl_ctrl_bins),
    .dl_cluster_bins(dl_cluster_bins), .ul_slot_bins(ul_slot_bins)
  );

  ctrl_crc16 u_crc (
    .clk(clk), .rst_n(rst_n), .crc_init(crc_init), .crc_en(crc_en),
    .crc_bit(crc_bit), .crc(crc)
  );
endmodule
`default_nettype wire
