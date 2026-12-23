// =============================================================================
// lex_ciem_endpoint.sv -- CIEM LEX v1 stage-endpoint wrapper (Area 6, Task 25).
// Targets the IEM RX Beltpack (ENDPOINT_TYPE=1, default) and Handheld Mic TX
// (ENDPOINT_TYPE=2) Artix-7 35T FPGAs; also usable on the Zynq-7020 base.
//
// Instantiates rtl/lvds_exp_framer.sv and rtl/lvds_exp_deframer.sv DIRECTLY
// (both reuse rtl/ctrl_crc16.sv; NO duplicated CRC-16 or framing logic here).
// Bit-exact wire target: tools/budget_lvds_expansion.py::pack_frame() /
// unpack_frame() via the two submodules (PR #55 regression tb/lvds_exp.mk).
//
// Area 6 5V aux-power safety interlock (eco/BACKLOG.adoc Area 6: the 5.0 V
// accessory rail MUST sit behind a current-limited load switch disabled by
// default until the accessory DETECT / ID handshake completes):
//   * aux_5v_enable deasserts IMMEDIATELY (combinational) on aux_5v_fault or
//     !ext_port_enable, and stays low while port_isolated is latched.
//   * port_isolated is a sticky latch set by aux_5v_fault OR by a trusted
//     (crc_ok) peer frame whose PROTOCOL_VERSION or required capability bits
//     mismatch; it clears only on fault_clear while aux_5v_fault == 0.
//   * While isolated: lvds_tx_valid is gated to 0, lvds_tx_data forced idle 0,
//     new TX requests are dropped, and lvds_rx_valid is ignored.  The internal
//     audio path (audio_bypass_*) keeps running undisturbed throughout.
//   * link_up latches on the first crc_ok frame with matching PROTOCOL_VERSION
//     and required peer capabilities while !port_isolated; it drops on
//     isolation, an active fault, or !ext_port_enable.
//
// ASSUMPTION: NSLOTS is fixed to 2 (stereo audio_tx_l/r pins; the budget tool's
// IEM profile default is 2 slots).  Mic mono use still frames 2 slots.
// ASSUMPTION: fs_mode is an input (0 = 48 kHz, 1 = 96 kHz) driven by the audio
// clock domain; the task pins 48/96 kHz audio but not the port name.
// ASSUMPTION: REQ_CAP_MASK (default CAP_AUDIO_48K = 16'h0001) is the mandatory
// peer capability subset; the budget tool's capability-bit allocation is a
// provisional pre-ECO ASSUMPTION, so the mask is a parameter for the dev-kit
// ECO to ratify.  cap_ok = ((peer_cap & REQ_CAP_MASK) == REQ_CAP_MASK).
// ASSUMPTION: version/capability mismatch isolation is evaluated ONLY on
// crc_ok frames (a corrupted header must not trip the safety interlock);
// plain CRC errors do NOT isolate (normal RF/line noise events).
// ASSUMPTION: port_isolated resets to 1 (rail/port disabled by default per the
// Area 6 BACKLOG warning); the host pulses fault_clear after power-on checks.
// ASSUMPTION: fault_clear is ignored while aux_5v_fault is still high; a new
// isolation event has priority over a simultaneous fault_clear.
// ASSUMPTION: TX requests (audio_tx_valid) while isolated, disabled, faulted
// or while the framer is busy are DROPPED, not queued (isochronous producer
// must pace at the frame rate; the serial-CRC framer timing is inherited
// from lvds_exp_framer.sv, see its header).
// ASSUMPTION: isolation gates the submodule INPUTS/OUTPUTS only (the task
// wording is "ignore lvds_rx_valid"); the submodules are not reset, so the
// last decoded frame status survives isolation.  A fault mid-TX-frame lets
// the framer finish silently (outputs gated).  A fault mid-RX-frame freezes
// the deframer; after fault_clear the first completion is the frozen garbage
// tail and fails CRC (no false link_up), and the next continuous-rate frame
// re-locks on its preamble.  CRC-16 protects every acceptance decision.
// ASSUMPTION: audio_bypass_{l,r,valid} is a 1-clk registered pass-through of
// the internal audio input, independent of the interlock (the task pins
// continuity of the internal 48/96 kHz path, not its latency).
// ASSUMPTION: lvds_rx_ready exposes the deframer word pacing (LANES>1 accepts
// one LANES-bit word every LANES clks; see lvds_exp_deframer.sv header).
// =============================================================================
`default_nettype none
module lex_ciem_endpoint #(
    parameter integer LANES            = 1,         // 1, 2 or 4 (stripe_bits profile)
    parameter integer TELEM_BYTES      = 8,         // telemetry/CSI bytes, 0..255
    parameter [1:0]   ENDPOINT_TYPE    = 2'd1,      // 1 = IEM RX beltpack, 2 = Mic TX
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,      // LEX v1
    parameter [15:0]  CAPABILITY_MASK  = 16'h0003,  // local advertisement (48k+96k)
    parameter [15:0]  REQ_CAP_MASK     = 16'h0001   // ASSUMPTION: mandatory peer bits
) (
    input  wire        clk,
    input  wire        rst_n,              // synchronous, active-low

    // ---- Area 6 5V aux-power / port-isolation interlock ----
    input  wire        ext_port_enable,
    input  wire        aux_5v_fault,       // active-high load-switch/eFuse fault
    input  wire        fault_clear,
    output wire        aux_5v_enable,
    output wire        port_isolated,
    output wire        link_up,

    // ---- internal audio / sync / telemetry ----
    input  wire signed [23:0] audio_tx_l,  // 24-bit signed PCM, slot 0 (ch0)
    input  wire signed [23:0] audio_tx_r,  // 24-bit signed PCM, slot 1 (ch1)
    input  wire        audio_tx_valid,     // 1-clk frame request (dropped if busy)
    input  wire        fs_mode,            // ASSUMPTION: 0 = 48 kHz, 1 = 96 kHz
    input  wire [3:0]  tdd_phase,
    input  wire [23:0] frame_counter,
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx, // byte 0 at MSB end
    output wire signed [23:0] audio_bypass_l,   // internal path, never gated
    output wire signed [23:0] audio_bypass_r,
    output wire        audio_bypass_valid,

    // ---- external LVDS TX (gated by the interlock) ----
    output wire        lvds_tx_valid,
    output wire        lvds_tx_frame_sync,
    output wire [LANES-1:0] lvds_tx_data,  // out_data[l] = lane l
    output wire        tx_busy,

    // ---- external LVDS RX (ignored while isolated) ----
    input  wire        lvds_rx_valid,
    input  wire [LANES-1:0] lvds_rx_data,
    output wire        lvds_rx_ready,

    // ---- decoded peer frame status / fields ----
    output wire        rx_frame_valid,     // 1-clk pulse per completed frame
    output wire        rx_crc_ok,          // held status, qualify with rx_frame_valid
    output wire        rx_version_ok,      // registered on rx_frame_valid
    output wire        rx_cap_ok,          // registered on rx_frame_valid
    output wire signed [23:0] rx_audio_l,
    output wire signed [23:0] rx_audio_r,
    output wire [3:0]  rx_tdd_phase,
    output wire [23:0] rx_frame_counter,
    output wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] rx_telem,
    output wire [15:0] rx_peer_cap_mask,
    output wire [15:0] rx_crc,
    output wire [15:0] rx_calc_crc
);
  // ASSUMPTION: stereo L/R pins pin NSLOTS = 2 (IEM profile default in the tool).
  localparam integer NSLOTS = 2;

  // ---- framer / deframer connections ----
  wire        fr_start_w;
  wire        fr_busy_w;
  wire        fr_out_valid_w;
  wire        fr_frame_sync_w;
  wire [LANES-1:0] fr_out_data_w;

  wire        df_in_valid_w;
  wire        df_in_ready_w;
  wire        df_frame_valid_w;
  wire        df_crc_ok_w;
  wire        df_len_match_w;
  wire [3:0]  df_version_w;
  wire [1:0]  df_endpoint_w;
  wire        df_fs_w;
  wire [1:0]  df_lanes_w;
  wire [2:0]  df_reserved_w;
  wire [15:0] df_cap_w;
  wire [3:0]  df_phase_w;
  wire [23:0] df_fc_w;
  wire [7:0]  df_nslots_w;
  wire [7:0]  df_tlen_w;
  wire [NSLOTS*24-1:0] df_audio_w;
  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] df_telem_w;
  wire [15:0] df_rx_crc_w;
  wire [15:0] df_calc_crc_w;

  reg               port_isolated_r;
  reg               link_up_r;
  reg               rx_version_ok_r;
  reg               rx_cap_ok_r;
  reg signed [23:0] audio_bypass_l_r;
  reg signed [23:0] audio_bypass_r_r;
  reg               audio_bypass_valid_r;

  wire df_ver_ok_w   = (df_version_w == PROTOCOL_VERSION);
  wire df_cap_ok_w   = ((df_cap_w & REQ_CAP_MASK) == REQ_CAP_MASK);
  wire mismatch_w    = df_frame_valid_w && df_crc_ok_w && (!df_ver_ok_w || !df_cap_ok_w);
  wire iso_set_w     = aux_5v_fault || mismatch_w;
  wire good_frame_w  = df_frame_valid_w && df_crc_ok_w && df_ver_ok_w && df_cap_ok_w;
  wire tx_gate_w     = !port_isolated_r && ext_port_enable && !aux_5v_fault;

  assign fr_start_w    = audio_tx_valid && ext_port_enable && !port_isolated_r && !aux_5v_fault;
  assign df_in_valid_w = lvds_rx_valid && !port_isolated_r && ext_port_enable;

  lvds_exp_framer #(
      .LANES       (LANES),
      .NSLOTS      (NSLOTS),
      .TELEM_BYTES (TELEM_BYTES)
  ) u_framer (
      .clk              (clk),
      .rst_n            (rst_n),
      .start            (fr_start_w),
      .protocol_version (PROTOCOL_VERSION),
      .endpoint_type    (ENDPOINT_TYPE),
      .fs_mode          (fs_mode),
      .capability_mask  (CAPABILITY_MASK),
      .tdd_phase        (tdd_phase),
      .frame_counter    (frame_counter),
      .audio_slots      ({audio_tx_l, audio_tx_r}),
      .telem_data       (telem_tx),
      .busy             (fr_busy_w),
      .out_valid        (fr_out_valid_w),
      .frame_sync       (fr_frame_sync_w),
      .out_data         (fr_out_data_w)
  );

  lvds_exp_deframer #(
      .LANES       (LANES),
      .NSLOTS      (NSLOTS),
      .TELEM_BYTES (TELEM_BYTES)
  ) u_deframer (
      .clk              (clk),
      .rst_n            (rst_n),
      .in_valid         (df_in_valid_w),
      .in_data          (lvds_rx_data),
      .in_ready         (df_in_ready_w),
      .frame_valid      (df_frame_valid_w),
      .crc_ok           (df_crc_ok_w),
      .len_match        (df_len_match_w),
      .protocol_version (df_version_w),
      .endpoint_type    (df_endpoint_w),
      .fs_mode          (df_fs_w),
      .lanes_log2       (df_lanes_w),
      .reserved         (df_reserved_w),
      .capability_mask  (df_cap_w),
      .tdd_phase        (df_phase_w),
      .frame_counter    (df_fc_w),
      .n_audio_slots    (df_nslots_w),
      .telem_len        (df_tlen_w),
      .audio_slots      (df_audio_w),
      .telem_data       (df_telem_w),
      .rx_crc           (df_rx_crc_w),
      .calc_crc         (df_calc_crc_w)
  );

  always @(posedge clk) begin
    if (!rst_n) begin
      // ASSUMPTION: isolated at reset (5V rail disabled by default, Area 6).
      port_isolated_r      <= 1'b1;
      link_up_r            <= 1'b0;
      rx_version_ok_r      <= 1'b0;
      rx_cap_ok_r          <= 1'b0;
      audio_bypass_l_r     <= 24'sd0;
      audio_bypass_r_r     <= 24'sd0;
      audio_bypass_valid_r <= 1'b0;
    end else begin
      // Sticky isolation: set has priority; clear only when the fault is gone.
      if (iso_set_w)                          port_isolated_r <= 1'b1;
      else if (fault_clear && !aux_5v_fault)  port_isolated_r <= 1'b0;

      if (port_isolated_r || iso_set_w || !ext_port_enable) link_up_r <= 1'b0;
      else if (good_frame_w)                              link_up_r <= 1'b1;

      if (df_frame_valid_w) begin
        rx_version_ok_r <= df_ver_ok_w;
        rx_cap_ok_r     <= df_cap_ok_w;
      end

      // Internal 48/96 kHz audio path: continues undisturbed during isolation.
      audio_bypass_l_r     <= audio_tx_l;
      audio_bypass_r_r     <= audio_tx_r;
      audio_bypass_valid_r <= audio_tx_valid;
    end
  end

  // Immediate (combinational) 5V rail deassert on fault / disable.
  assign aux_5v_enable      = ext_port_enable && !aux_5v_fault && !port_isolated_r;
  assign port_isolated      = port_isolated_r;
  assign link_up            = link_up_r;

  assign tx_busy            = fr_busy_w;
  assign lvds_tx_valid      = fr_out_valid_w && tx_gate_w;
  assign lvds_tx_frame_sync = fr_frame_sync_w && tx_gate_w;
  assign lvds_tx_data       = tx_gate_w ? fr_out_data_w : {LANES{1'b0}};
  assign lvds_rx_ready      = df_in_ready_w && !port_isolated_r;

  assign audio_bypass_l     = audio_bypass_l_r;
  assign audio_bypass_r     = audio_bypass_r_r;
  assign audio_bypass_valid = audio_bypass_valid_r;

  assign rx_frame_valid     = df_frame_valid_w;
  assign rx_crc_ok          = df_crc_ok_w;
  assign rx_version_ok      = rx_version_ok_r;
  assign rx_cap_ok          = rx_cap_ok_r;
  assign rx_audio_l         = df_audio_w[NSLOTS*24-1 -: 24];  // slot 0 (ch0)
  assign rx_audio_r         = df_audio_w[23:0];               // slot 1 (ch1)
  assign rx_tdd_phase       = df_phase_w;
  assign rx_frame_counter   = df_fc_w;
  assign rx_telem           = df_telem_w;
  assign rx_peer_cap_mask   = df_cap_w;
  assign rx_crc             = df_rx_crc_w;
  assign rx_calc_crc        = df_calc_crc_w;
endmodule
`default_nettype wire
