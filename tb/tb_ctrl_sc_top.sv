// =============================================================================
// tb_ctrl_sc_top.sv — cocotb flat-port wrapper for ctrl_sc_pack,
// ctrl_sc_unpack, and ctrl_standby_sel (M2-CTRL-1 completion).
// Verification wrapper: no glue logic beyond wiring.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module tb_ctrl_sc_top (
    input  wire        clk,
    input  wire        rst_n,
    // ctrl_sc_pack
    input  wire        pack_start,
    input  wire [3:0]  pack_epoch,
    input  wire [3:0]  pack_next_epoch,
    input  wire [11:0] pack_activation_delta,
    input  wire [3:0]  pack_map_id,
    input  wire [33:0] pack_reserved,
    output wire        pack_busy,
    output wire        pack_valid,
    output wire [79:0] pack_payload,
    // ctrl_sc_unpack
    input  wire        unpack_start,
    input  wire [79:0] unpack_payload,
    output wire        unpack_busy,
    output wire        unpack_valid,
    output wire [3:0]  unpack_epoch,
    output wire [3:0]  unpack_next_epoch,
    output wire [11:0] unpack_activation_delta,
    output wire [3:0]  unpack_map_id,
    output wire [33:0] unpack_reserved,
    output wire [5:0]  unpack_tail,
    output wire [15:0] unpack_rx_crc,
    output wire [15:0] unpack_calc_crc,
    output wire        unpack_crc_ok,
    output wire        unpack_tail_zero_ok,
    // ctrl_standby_sel (MAX_CANDS=8, IDX_W=3, FREQ_W=24, MIN_SEP_KHZ=16000)
    input  wire [23:0]  sel_primary_freq_khz,
    input  wire [191:0] sel_cand_freq_khz,
    input  wire [7:0]   sel_cand_valid,
    output wire [2:0]   sel_idx,
    output wire [23:0]  sel_freq_khz,
    output wire         sel_valid
);
  ctrl_sc_pack u_pack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (pack_start),
      .epoch            (pack_epoch),
      .next_epoch       (pack_next_epoch),
      .activation_delta (pack_activation_delta),
      .map_id           (pack_map_id),
      .reserved         (pack_reserved),
      .busy             (pack_busy),
      .valid            (pack_valid),
      .payload          (pack_payload)
  );

  ctrl_sc_unpack u_unpack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (unpack_start),
      .payload          (unpack_payload),
      .busy             (unpack_busy),
      .valid            (unpack_valid),
      .epoch            (unpack_epoch),
      .next_epoch       (unpack_next_epoch),
      .activation_delta (unpack_activation_delta),
      .map_id           (unpack_map_id),
      .reserved         (unpack_reserved),
      .tail             (unpack_tail),
      .rx_crc           (unpack_rx_crc),
      .calc_crc         (unpack_calc_crc),
      .crc_ok           (unpack_crc_ok),
      .tail_zero_ok     (unpack_tail_zero_ok)
  );

  ctrl_standby_sel #(
      .MAX_CANDS   (8),
      .IDX_W       (3),
      .FREQ_W      (24),
      .MIN_SEP_KHZ (24'd16000)
  ) u_standby (
      .primary_freq_khz (sel_primary_freq_khz),
      .cand_freq_khz    (sel_cand_freq_khz),
      .cand_valid       (sel_cand_valid),
      .sel_idx          (sel_idx),
      .sel_freq_khz     (sel_freq_khz),
      .sel_valid        (sel_valid)
  );
endmodule
`default_nettype wire
