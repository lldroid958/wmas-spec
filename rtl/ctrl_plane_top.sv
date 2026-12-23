// =============================================================================
// ctrl_plane_top.sv — WMAS M2 unified Control Plane top (D §1-6, M2-CTRL-1).
// Structural glue only — NO duplicated CRC-16, EMA, or standby-selection logic.
// Instantiates the merged main-branch blocks directly:
//   * remap_fsm        : RK-1/RK-2 EMA quality monitor + swap/dwell/return/cooldown
//   * ctrl_standby_sel : lowest-index standby candidate with >= MIN_SEP_KHZ spacing
//   * ctrl_sc_pack     : BS TX 80-bit DL Control SC packetizer (CRC-16-CCITT-FALSE)
//   * ctrl_sc_unpack   : beltpack RX 80-bit depacketizer + CRC check
// Bit-exact targets: reference/wmas_ref/ctrl_plane.py (RemapFixed,
// select_standby_slot, pack_dl_control, unpack_dl_control).
//
// NOTE (brief-vs-main): main defines an 80-bit DL Control SC payload
//   (params ctrl_payload_bits=80: 24 header + 16 CRC + 34 reserved + 6 tail),
//   not the 28+16=44-bit frame mentioned in the task brief; port widths here
//   match ctrl_sc_pack.sv / ctrl_sc_unpack.sv exactly. Default separation is
//   16000 kHz (params remap_standby_min_sep_mhz=16.0), not 2.0 MHz. In the
//   reference model the 100-frame dwell gates the RETURN to primary; the swap
//   trigger is immediate on E' < t_swap (no dwell on trigger).
//
// Timing contract (frame_tick sampled at rising edge T):
//   T    : remap_fsm accepts (in_valid), EMA/mode/counters update; TX field
//          snapshot registers latch the per-frame scheduler inputs.
//   T+1  : remap_triggered / return_triggered 1-clk pulses; selected_standby_*
//          latch (on swap); pack launch attempt (tick delayed 2 clk).
//   T+2  : ctrl_sc_pack accept edge (if idle).
//   T+61 : tx_sc_valid 1-clk pulse (59-clk packer latency + 2-clk glue).
//   Minimum frame_tick period for zero drops: 60 clk (packer back-to-back
//   period); the cocotb TB paces >= 62 clk.
//
// ASSUMPTION A1: remap_enable gates remap_fsm.in_valid only. When 0, the FSM
//   state/EMA/counters freeze; TX beacons continue with the frozen state.
//   ctrl_plane.py models no enable; freezing (not masking) keeps the announced
//   map consistent with the FSM state. init_start is NOT gated (explicit
//   scheduler seeding action) and has priority over in_valid inside remap_fsm.
// ASSUMPTION A2: TX beacon cadence. Every frame_tick launches one pack attempt
//   2 clk later (fields all registered by then). A launch attempt while the
//   packer is busy pulses tx_dropped (1 clk) and sets tx_drop_sticky (until
//   reset); the FSM still advances on that frame (quality monitor is per-frame,
//   the SC beacon is best-effort). Same convention as hb96k_lvds_bridge_top.sv.
// ASSUMPTION A3: TX field mux (ctrl_plane.py fixes pack/unpack bit layout but
//   NOT the FSM->packer field mapping; the D §2 payload has no frequency/slot
//   field, so the selected slot index is exposed only on selected_standby_slot):
//     primary (or standby without eligible candidate):
//       {epoch, next_epoch=epoch, activation_delta=0, map_id=active_map_id}
//     standby with eligible candidate latched at the swap:
//       {epoch, next_epoch=epoch+1 (mod 16), activation_delta=remap_activation_delta,
//        map_id=remap_map_id}
//   active_map_id / remap_map_id / remap_activation_delta are coordinator/
//   scheduler inputs (remap_map_id = map containing the selected standby slot).
// ASSUMPTION A4: reserved is tied to 34'd0 (params ctrl_reserved_bits:
//   "reserved, transmitted zero"); the packer forces tail=6'd0 (D §2).
// ASSUMPTION A5: per-frame inputs (epoch, frame_seq, map ids, activation delta)
//   are snapshotted at the FSM accept edge T so the beacon always carries the
//   fields of the frame_tick that produced it, even if inputs change mid-frame.
//   frame_seq width 24 = ctrl_plane.py FRAME_COUNTER_BITS; tx_frame_seq latches
//   the snapshot at the packer accept edge (seq of the last accepted beacon).
// ASSUMPTION A6: swap with no eligible candidate (sel_valid=0 at the trigger
//   instant): the FSM still swaps (bit-exact behavior must not be gated);
//   selected_standby_valid latches 0 with slot/freq 0 (selector convention),
//   remap_no_candidate sets sticky-until-reset, and beacons keep active-map
//   fields until a later swap latches an eligible candidate.
// ASSUMPTION A7: RX handshake. ctrl_sc_unpack.start = rx_sc_valid && !busy;
//   pulses while busy are ignored by the unpacker and flagged via rx_dropped
//   (1 clk) / rx_drop_sticky (until reset). rx_payload_valid is the unpacker's
//   1-clk valid; decoded fields/crc_ok hold until the next frame completes.
// ASSUMPTION A8: candidates are coordinator pre-ranked (ctrl_plane.py
//   select_standby_slot docstring); "metrics" = kHz frequency table + valid
//   bitmap, lowest eligible index wins. No per-candidate SNR port exists on
//   main. remap_fsm / ctrl_sc_pack / ctrl_sc_unpack are non-parameterized on
//   main (dwell=cooldown=100 fixed per params); only selector params exposed.
// =============================================================================
`default_nettype none
module ctrl_plane_top #(
    parameter integer      MAX_CANDS   = 8,
    parameter integer      IDX_W       = 3,          // 2**IDX_W >= MAX_CANDS
    parameter integer      FREQ_W      = 24,         // unsigned integer kHz
    parameter [FREQ_W-1:0] MIN_SEP_KHZ = 24'd16000   // 16.000 MHz (params)
) (
    input  wire                         clk,
    input  wire                         rst_n,                     // synchronous, active-low
    // ---- frame / scheduler interface ----
    input  wire                         frame_tick,                // 1-clk per-frame strobe
    input  wire                         remap_enable,              // ASSUMPTION A1
    input  wire [23:0]                  frame_seq,                 // FRAME_COUNTER_BITS=24
    input  wire [3:0]                   epoch,                     // rolling epoch counter
    // ---- quality monitor seeding + per-frame metric ----
    input  wire                         fsm_init_start,            // seed from primary_snr_q88
    input  wire signed [15:0]           primary_snr_q88,           // Q8.8 dB
    input  wire signed [15:0]           snr_q88,                   // Q8.8 dB per-frame metric
    // ---- active channel + standby candidate state ----
    input  wire [FREQ_W-1:0]            primary_freq_khz,
    input  wire [MAX_CANDS*FREQ_W-1:0]  cand_freq_khz,             // flat: cand i at [FREQ_W*i +: FREQ_W]
    input  wire [MAX_CANDS-1:0]         cand_valid,
    input  wire [3:0]                   active_map_id,             // ASSUMPTION A3
    input  wire [3:0]                   remap_map_id,              // ASSUMPTION A3
    input  wire [11:0]                  remap_activation_delta,    // ASSUMPTION A3
    // ---- BS TX SC output + observability ----
    output wire                         tx_busy,
    output wire                         tx_dropped,                // 1-clk: launch attempt while busy
    output wire                         tx_drop_sticky,            // until reset
    output wire                         tx_sc_valid,               // 1-clk pulse
    output wire [79:0]                  tx_sc_bits,                // holds until next frame completes
    output wire [23:0]                  tx_frame_seq,              // seq of last accepted beacon
    output wire                         remap_triggered,           // 1-clk: primary->standby swap
    output wire                         return_triggered,          // 1-clk: standby->primary return
    output wire                         fsm_out_valid,             // remap_fsm 1-clk update pulse
    output wire                         fsm_state,                 // 0=primary, 1=standby
    output wire                         cooldown_active,
    output wire [7:0]                   cooldown_cnt,
    output wire [15:0]                  standby_cnt,
    output wire signed [23:0]           ema_q816,                  // Q8.16 EMA state
    output wire [IDX_W-1:0]             selected_standby_slot,     // latched at swap
    output wire [FREQ_W-1:0]            selected_standby_freq_khz, // latched at swap
    output wire                         selected_standby_valid,    // latched at swap (ASSUMPTION A6)
    output wire                         standby_sel_valid,         // live combinational eligibility
    output wire                         remap_no_candidate,        // sticky until reset (A6)
    // ---- beltpack RX SC input + decoded fields ----
    input  wire                         rx_sc_valid,
    input  wire [79:0]                  rx_sc_bits,
    output wire                         rx_busy,
    output wire                         rx_dropped,                // 1-clk: start while busy
    output wire                         rx_drop_sticky,            // until reset
    output wire                         rx_payload_valid,          // 1-clk pulse
    output wire                         rx_crc_ok,
    output wire                         rx_tail_zero_ok,
    output wire [3:0]                   rx_epoch,
    output wire [3:0]                   rx_next_epoch,
    output wire [11:0]                  rx_activation_delta,
    output wire [3:0]                   rx_map_id,
    output wire [33:0]                  rx_reserved,
    output wire [5:0]                   rx_tail,
    output wire [15:0]                  rx_crc,
    output wire [15:0]                  rx_calc_crc
);

  // ---------------------------------------------------------------------------
  // Sub-module interconnect
  // ---------------------------------------------------------------------------
  wire               fsm_ov_w;
  wire               mode_w;
  wire [15:0]        standby_cnt_w;
  wire [7:0]         cooldown_cnt_w;
  wire signed [23:0] ema_w;

  wire [IDX_W-1:0]   sel_idx_w;
  wire [FREQ_W-1:0]  sel_freq_w;
  wire               sel_valid_w;

  wire               pack_busy_w;
  wire               pack_valid_w;
  wire [79:0]        pack_payload_w;

  wire               unpack_busy_w;
  wire               unpack_valid_w;
  wire [3:0]         unpack_epoch_w;
  wire [3:0]         unpack_next_epoch_w;
  wire [11:0]        unpack_activation_delta_w;
  wire [3:0]         unpack_map_id_w;
  wire [33:0]        unpack_reserved_w;
  wire [5:0]         unpack_tail_w;
  wire [15:0]        unpack_rx_crc_w;
  wire [15:0]        unpack_calc_crc_w;
  wire               unpack_crc_ok_w;
  wire               unpack_tail_zero_ok_w;

  // ASSUMPTION A1: remap_enable gates frame acceptance (EMA + state freeze).
  wire fsm_in_valid_w = frame_tick && remap_enable;

  remap_fsm u_fsm (
      .clk             (clk),
      .rst_n           (rst_n),
      .init_start      (fsm_init_start),
      .primary_snr_q88 (primary_snr_q88),
      .in_valid        (fsm_in_valid_w),
      .snr_q88         (snr_q88),
      .out_valid       (fsm_ov_w),
      .ema_q816        (ema_w),
      .mode            (mode_w),
      .standby_cnt     (standby_cnt_w),
      .cooldown_cnt    (cooldown_cnt_w)
  );

  ctrl_standby_sel #(
      .MAX_CANDS   (MAX_CANDS),
      .IDX_W       (IDX_W),
      .FREQ_W      (FREQ_W),
      .MIN_SEP_KHZ (MIN_SEP_KHZ)
  ) u_sel (
      .primary_freq_khz (primary_freq_khz),
      .cand_freq_khz    (cand_freq_khz),
      .cand_valid       (cand_valid),
      .sel_idx          (sel_idx_w),
      .sel_freq_khz     (sel_freq_w),
      .sel_valid        (sel_valid_w)
  );

  // ---------------------------------------------------------------------------
  // Glue: frame_tick pipeline (launch attempt at T+2, all fields registered)
  // ---------------------------------------------------------------------------
  reg tick_d1_r;
  reg tick_d2_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      tick_d1_r <= 1'b0;
      tick_d2_r <= 1'b0;
    end else begin
      tick_d1_r <= frame_tick;
      tick_d2_r <= tick_d1_r;
    end
  end

  // ASSUMPTION A5: per-frame scheduler-input snapshot at the FSM accept edge.
  reg [3:0]  snap_epoch_r;
  reg [23:0] snap_seq_r;
  reg [3:0]  snap_amap_r;
  reg [3:0]  snap_rmap_r;
  reg [11:0] snap_ad_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      snap_epoch_r <= 4'd0;
      snap_seq_r   <= 24'd0;
      snap_amap_r  <= 4'd0;
      snap_rmap_r  <= 4'd0;
      snap_ad_r    <= 12'd0;
    end else if (frame_tick) begin
      snap_epoch_r <= epoch;
      snap_seq_r   <= frame_seq;
      snap_amap_r  <= active_map_id;
      snap_rmap_r  <= remap_map_id;
      snap_ad_r    <= remap_activation_delta;
    end
  end

  // Mode edge detect (out_valid pulses exactly on FSM update cycles, so the
  // delayed mode bit cannot produce spurious edges between frames or on init).
  reg mode_d_r;
  always @(posedge clk) begin
    if (!rst_n) mode_d_r <= 1'b0;
    else        mode_d_r <= mode_w;
  end
  wire swap_w   = fsm_ov_w &&  mode_w && !mode_d_r;   // primary -> standby
  wire return_w = fsm_ov_w && !mode_w &&  mode_d_r;   // standby -> primary

  // Trigger pulses (T+1) + standby-selection latch + no-candidate sticky.
  reg              remap_trig_r;
  reg              return_trig_r;
  reg              sel_ok_r;
  reg              no_cand_r;
  reg [IDX_W-1:0]  sel_slot_r;
  reg [FREQ_W-1:0] sel_freq_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      remap_trig_r  <= 1'b0;
      return_trig_r <= 1'b0;
      sel_ok_r      <= 1'b0;
      no_cand_r     <= 1'b0;
      sel_slot_r    <= {IDX_W{1'b0}};
      sel_freq_r    <= {FREQ_W{1'b0}};
    end else begin
      remap_trig_r  <= swap_w;
      return_trig_r <= return_w;
      if (swap_w) begin
        // ASSUMPTION A6: latch selector outputs unconditionally at the swap;
        // sel_valid=0 => slot/freq latch 0 (selector's no-candidate convention).
        sel_slot_r <= sel_idx_w;
        sel_freq_r <= sel_freq_w;
        sel_ok_r   <= sel_valid_w;
        if (!sel_valid_w) no_cand_r <= 1'b1;
      end
    end
  end

  // ASSUMPTION A2: TX launch gating + drop flags (bridge-top convention).
  wire pack_start_w = tick_d2_r && !pack_busy_w;
  reg  tx_dropped_r;
  reg  tx_drop_sticky_r;
  reg  [23:0] tx_seq_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      tx_dropped_r     <= 1'b0;
      tx_drop_sticky_r <= 1'b0;
      tx_seq_r         <= 24'd0;
    end else begin
      tx_dropped_r <= tick_d2_r && pack_busy_w;
      if (tick_d2_r && pack_busy_w) tx_drop_sticky_r <= 1'b1;
      if (pack_start_w)             tx_seq_r         <= snap_seq_r;
    end
  end

  // ASSUMPTION A3: TX field mux from registered FSM state + latched selection.
  wire        announce_w = mode_w && sel_ok_r;
  wire [3:0]  tx_epoch_w = snap_epoch_r;
  wire [3:0]  tx_next_w  = announce_w ? (snap_epoch_r + 4'd1) : snap_epoch_r;
  wire [11:0] tx_ad_w    = announce_w ? snap_ad_r  : 12'd0;
  wire [3:0]  tx_map_w   = announce_w ? snap_rmap_r : snap_amap_r;

  ctrl_sc_pack u_pack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (pack_start_w),
      .epoch            (tx_epoch_w),
      .next_epoch       (tx_next_w),
      .activation_delta (tx_ad_w),
      .map_id           (tx_map_w),
      .reserved         (34'd0),          // ASSUMPTION A4: transmitted zero
      .busy             (pack_busy_w),
      .valid            (pack_valid_w),
      .payload          (pack_payload_w)
  );

  // ASSUMPTION A7: RX start gating + drop flags.
  wire unpack_start_w = rx_sc_valid && !unpack_busy_w;
  reg  rx_dropped_r;
  reg  rx_drop_sticky_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      rx_dropped_r     <= 1'b0;
      rx_drop_sticky_r <= 1'b0;
    end else begin
      rx_dropped_r <= rx_sc_valid && unpack_busy_w;
      if (rx_sc_valid && unpack_busy_w) rx_drop_sticky_r <= 1'b1;
    end
  end

  ctrl_sc_unpack u_unpack (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (unpack_start_w),
      .payload          (rx_sc_bits),
      .busy             (unpack_busy_w),
      .valid            (unpack_valid_w),
      .epoch            (unpack_epoch_w),
      .next_epoch       (unpack_next_epoch_w),
      .activation_delta (unpack_activation_delta_w),
      .map_id           (unpack_map_id_w),
      .reserved         (unpack_reserved_w),
      .tail             (unpack_tail_w),
      .rx_crc           (unpack_rx_crc_w),
      .calc_crc         (unpack_calc_crc_w),
      .crc_ok           (unpack_crc_ok_w),
      .tail_zero_ok     (unpack_tail_zero_ok_w)
  );

  // ---------------------------------------------------------------------------
  // Observability / output wiring
  // ---------------------------------------------------------------------------
  assign tx_busy                   = pack_busy_w;
  assign tx_dropped                = tx_dropped_r;
  assign tx_drop_sticky            = tx_drop_sticky_r;
  assign tx_sc_valid               = pack_valid_w;
  assign tx_sc_bits                = pack_payload_w;
  assign tx_frame_seq              = tx_seq_r;
  assign remap_triggered           = remap_trig_r;
  assign return_triggered          = return_trig_r;
  assign fsm_out_valid             = fsm_ov_w;
  assign fsm_state                 = mode_w;
  assign cooldown_active           = (cooldown_cnt_w != 8'd0);
  assign cooldown_cnt              = cooldown_cnt_w;
  assign standby_cnt               = standby_cnt_w;
  assign ema_q816                  = ema_w;
  assign selected_standby_slot     = sel_slot_r;
  assign selected_standby_freq_khz = sel_freq_r;
  assign selected_standby_valid    = sel_ok_r;
  assign standby_sel_valid         = sel_valid_w;
  assign remap_no_candidate        = no_cand_r;

  assign rx_busy                   = unpack_busy_w;
  assign rx_dropped                = rx_dropped_r;
  assign rx_drop_sticky            = rx_drop_sticky_r;
  assign rx_payload_valid          = unpack_valid_w;
  assign rx_crc_ok                 = unpack_crc_ok_w;
  assign rx_tail_zero_ok           = unpack_tail_zero_ok_w;
  assign rx_epoch                  = unpack_epoch_w;
  assign rx_next_epoch             = unpack_next_epoch_w;
  assign rx_activation_delta       = unpack_activation_delta_w;
  assign rx_map_id                 = unpack_map_id_w;
  assign rx_reserved               = unpack_reserved_w;
  assign rx_tail                   = unpack_tail_w;
  assign rx_crc                    = unpack_rx_crc_w;
  assign rx_calc_crc               = unpack_calc_crc_w;

endmodule
`default_nettype wire
