// =============================================================================
// lex_mic_endpoint.sv -- Handheld Mic TX LEX v1 endpoint wrapper (Area 6,
// Task 30).  Targets the Handheld Mic TX Artix-7 35T FPGA (ENDPOINT_TYPE=2
// default, PROTOCOL_VERSION=1); parameterizable for bench use.
//
// Instantiates rtl/lvds_exp_framer.sv and rtl/lvds_exp_deframer.sv DIRECTLY
// (both reuse rtl/ctrl_crc16.sv; NO duplicated CRC-16 or LEX framing logic).
// Bit-exact wire target: tools/budget_lvds_expansion.py::pack_frame() /
// unpack_frame() via the two submodules (PR #55 regression tb/lvds_exp.mk).
//
// Audio architecture (mono capsule):
//   * mic_adc_pcm / mic_adc_valid is the internal 24-bit signed capsule ADC
//     stream; fs_mode tags 48 kHz (0) / 96 kHz (1) in the LEX header.
//   * Every mic_adc_valid strobe (a) requests one LEX TX frame carrying the
//     RAW capsule sample + tdd_phase / frame_seq / telemetry to the accessory
//     (dropped if the framer is busy or the port is gated), and (b) produces
//     exactly one mic_tx_out sample one clk later, ALWAYS.
//   * mic_tx_out is a 1-clk registered substitution mux: the external DSP
//     return replaces the internal sample ONLY while link_up && !port_isolated
//     && ext_dsp_enable (plus the immediate kill terms below); otherwise the
//     internal capsule sample passes through undisturbed.  mic_tx_out_valid
//     is mic_adc_valid delayed 1 clk and is NEVER gated, so the wireless mic
//     TX path drops zero samples across any fault / disconnect / mismatch.
//
// Area 6 DETECT / aux-power safety interlock (eco/BACKLOG.adoc Area 6: the
// accessory rail MUST sit behind a current-limited load switch disabled by
// default until the accessory DETECT / ID handshake completes):
//   * aux_pwr_enable deasserts IMMEDIATELY (combinational) on !ext_port_enable,
//     !accessory_detect or aux_fault, and stays low while port_isolated.
//   * lvds_tx_valid / lvds_tx_frame_sync gate to 0 and lvds_tx_data forces
//     idle 0 under the same immediate terms; lvds_rx_valid is ignored.
//   * port_isolated is a sticky latch set by aux_fault, accessory hot-unplug
//     (!accessory_detect), host disable (!ext_port_enable) or a trusted
//     (crc_ok) peer frame whose PROTOCOL_VERSION / REQ_CAP_MASK mismatches;
//     it clears only on fault_clear while aux_fault == 0 (set has priority,
//     so enable + DETECT must also be present for the clear to stick).
//   * link_up latches on the first crc_ok frame with matching version and
//     required peer capabilities while !port_isolated; drops on isolation.
//
// ASSUMPTION: NSLOTS is fixed to 1 -- slot 0 (ch0) carries the mono capsule
// (budget_lvds_expansion.py TARGET_DEFAULT_SLOTS["mic_artix35t"] = 1;
// pack_frame() accepts 1..32 slots, so no zero-padded second slot is needed).
// ASSUMPTION: frame_seq[23:0] maps 1:1 to the LEX frame_counter field
// (params/phy_ctrl_ta.yaml frame_counter_bits = 24); tdd_phase[3:0] per
// tdd_phase_bits = 4.  The task pins the port name, not a field rename.
// ASSUMPTION: fs_mode is an input (0 = 48 kHz, 1 = 96 kHz) driven by the audio
// clock domain; the task pins the rates but not the port name.
// ASSUMPTION: CAPABILITY_MASK default 16'h0037 is the budget tool's Mic_TX
// advertisement (48K|96K|TELEMETRY|TDD_SYNC|CRC16; no CSI, no ISOLATED).
// REQ_CAP_MASK (default CAP_AUDIO_48K = 16'h0001) is the mandatory peer
// subset; the capability-bit allocation is provisional pre-ECO, so the mask
// is a parameter for the dev-kit ECO to ratify.
// cap_ok = ((peer_cap & REQ_CAP_MASK) == REQ_CAP_MASK).
// ASSUMPTION: version/capability mismatch isolation is evaluated ONLY on
// crc_ok frames (a corrupted header must not trip the safety interlock);
// plain CRC errors do NOT isolate (normal RF/line noise events).  The peer
// endpoint_type is NOT an isolation term (accessories may identify as Base /
// IEM_RX / Mic_TX profiles); raw rx_endpoint_type is exposed for host policy.
// ASSUMPTION: port_isolated resets to 1 (rail/port disabled by default per
// the Area 6 BACKLOG warning); the host pulses fault_clear after power-on
// checks with ext_port_enable = accessory_detect = 1.  Per the Task 30
// wording, ALL of !ext_port_enable / !accessory_detect / aux_fault both
// deassert immediately AND latch isolation (host disable is re-armed by
// fault_clear, unlike lex_ciem_endpoint where disable only gates).
// ASSUMPTION: accessory_detect is the connector DETECT presence pin and
// gates the rail combinationally (no accessory -> no rail); the crc_ok
// version/capability ID handshake gates link_up and DSP routing, not the
// rail itself (the accessory needs power to boot and answer the ID).
// ASSUMPTION: 1-clk registered bypass/mux semantics: mic_tx_out_valid is
// mic_adc_valid delayed 1 clk (never gated); mic_tx_out_pcm updates only on
// mic_adc_valid and holds otherwise.  Substitution uses the latest ext_dsp
// sample latched since the previous output sample (dsp_fresh); simultaneous
// ext_dsp_valid + mic_adc_valid substitutes the PREVIOUS ext sample (the new
// one is latched for the next output sample).  With no fresh ext sample the
// output sample falls back to the internal PCM even while routed (per-sample
// seamless fallback).  The route gate includes the immediate kill terms
// (!aux_fault, accessory_detect, ext_port_enable) so external audio cuts on
// the same edge the fault appears, before link_up/port_isolated register.
// ASSUMPTION: ext_dsp_pcm/ext_dsp_valid is the parallel DSP-return interface
// pinned by the task; a typical integration wires rx_audio + rx_frame_valid
// (crc-qualified) into it externally.  The wrapper does NOT auto-wire the
// deframer audio into the TX mux.
// ASSUMPTION: TX requests (mic_adc_valid) while isolated, disabled, faulted
// or while the framer is busy are DROPPED, not queued.  The serial-CRC framer
// occupies BODY_BITS+2+WORDS clks per frame (354 clks at LANES=1/TELEM_BYTES=8,
// 258 at LANES=2, 210 at LANES=4), so per-sample framing needs a word clock
// >= ~34 MHz @ 96 kHz (LANES=1); a parallel-CRC ECO is out of scope (Task 17
// mandates reusing ctrl_crc16 verbatim).
// ASSUMPTION: isolation gates the submodule INPUTS/OUTPUTS only; the
// submodules are not reset (same rationale as lex_ciem_endpoint.sv: a fault
// mid-RX freezes the deframer; after fault_clear the frozen garbage tail
// fails CRC -- no false link_up -- and the next frame re-locks on preamble).
// ASSUMPTION: lvds_rx_ready exposes the deframer word pacing AND the
// interlock (LANES>1 accepts one LANES-bit word every LANES clks).
// =============================================================================
`default_nettype none
module lex_mic_endpoint #(
    parameter integer LANES            = 1,         // 1, 2 or 4 (stripe_bits profile)
    parameter integer TELEM_BYTES      = 8,         // capsule/diagnostic telemetry bytes, 0..255
    parameter [1:0]   ENDPOINT_TYPE    = 2'd2,      // 2 = Handheld Mic TX (default)
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,      // LEX v1
    parameter [15:0]  CAPABILITY_MASK  = 16'h0037,  // local Mic_TX advertisement (tool nominal)
    parameter [15:0]  REQ_CAP_MASK     = 16'h0001   // ASSUMPTION: mandatory peer bits
) (
    input  wire        clk,
    input  wire        rst_n,              // synchronous, active-low

    // ---- Area 6 DETECT / aux-power / port-isolation interlock ----
    input  wire        ext_port_enable,
    input  wire        accessory_detect,   // connector DETECT presence, active-high
    input  wire        aux_fault,          // active-high load-switch/eFuse fault
    input  wire        fault_clear,
    output wire        aux_pwr_enable,
    output wire        port_isolated,
    output wire        link_up,

    // ---- internal mono capsule / sync / telemetry ----
    input  wire signed [23:0] mic_adc_pcm, // 24-bit signed PCM, slot 0 (mono)
    input  wire        mic_adc_valid,      // 1-clk sample strobe (TX req dropped if busy)
    input  wire        fs_mode,            // ASSUMPTION: 0 = 48 kHz, 1 = 96 kHz
    input  wire [3:0]  tdd_phase,
    input  wire [23:0] frame_seq,          // -> LEX frame_counter field
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx, // byte 0 at MSB end

    // ---- external DSP return (parallel sideband, see header) ----
    input  wire        ext_dsp_enable,
    input  wire signed [23:0] ext_dsp_pcm,
    input  wire        ext_dsp_valid,

    // ---- internal wireless TX feed (1-clk registered mux, never drops) ----
    output wire signed [23:0] mic_tx_out_pcm,
    output wire        mic_tx_out_valid,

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
    output wire        rx_len_match,       // held: header nslots/tlen == profile
    output wire [1:0]  rx_endpoint_type,   // raw peer ID (not an isolation term)
    output wire        rx_fs_mode,         // raw peer rate tag
    output wire signed [23:0] rx_audio,    // peer slot 0 (e.g. processed DSP return)
    output wire [3:0]  rx_tdd_phase,
    output wire [23:0] rx_frame_seq,
    output wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] rx_telem,
    output wire [15:0] rx_peer_cap_mask,
    output wire [15:0] rx_crc,
    output wire [15:0] rx_calc_crc
);
  // ASSUMPTION: mono capsule pins NSLOTS = 1 (mic profile default in the tool).
  localparam integer NSLOTS = 1;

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
  reg signed [23:0] dsp_hold_r;
  reg               dsp_fresh_r;
  reg signed [23:0] mic_tx_out_pcm_r;
  reg               mic_tx_out_valid_r;

  wire df_ver_ok_w   = (df_version_w == PROTOCOL_VERSION);
  wire df_cap_ok_w   = ((df_cap_w & REQ_CAP_MASK) == REQ_CAP_MASK);
  wire mismatch_w    = df_frame_valid_w && df_crc_ok_w && (!df_ver_ok_w || !df_cap_ok_w);
  wire iso_set_w     = aux_fault || !accessory_detect || !ext_port_enable || mismatch_w;
  wire good_frame_w  = df_frame_valid_w && df_crc_ok_w && df_ver_ok_w && df_cap_ok_w;
  wire tx_gate_w     = !port_isolated_r && ext_port_enable && accessory_detect && !aux_fault;

  // DSP substitution route: task terms + immediate kill terms (see header).
  wire dsp_route_w   = link_up_r && !port_isolated_r && ext_dsp_enable
                       && ext_port_enable && accessory_detect && !aux_fault;

  assign fr_start_w    = mic_adc_valid && tx_gate_w;
  assign df_in_valid_w = lvds_rx_valid && tx_gate_w;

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
      .frame_counter    (frame_seq),
      .audio_slots      (mic_adc_pcm),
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
      // ASSUMPTION: isolated at reset (rail/port disabled by default, Area 6).
      port_isolated_r      <= 1'b1;
      link_up_r            <= 1'b0;
      rx_version_ok_r      <= 1'b0;
      rx_cap_ok_r          <= 1'b0;
      dsp_hold_r           <= 24'sd0;
      dsp_fresh_r          <= 1'b0;
      mic_tx_out_pcm_r     <= 24'sd0;
      mic_tx_out_valid_r   <= 1'b0;
    end else begin
      // Sticky isolation: set has priority; clear only when the fault is gone
      // (and, via set priority, enable + DETECT are present).
      if (iso_set_w)                          port_isolated_r <= 1'b1;
      else if (fault_clear && !aux_fault)     port_isolated_r <= 1'b0;

      if (port_isolated_r || iso_set_w)       link_up_r <= 1'b0;
      else if (good_frame_w)                  link_up_r <= 1'b1;

      if (df_frame_valid_w) begin
        rx_version_ok_r <= df_ver_ok_w;
        rx_cap_ok_r     <= df_cap_ok_w;
      end

      // External DSP return capture (only while the route is armed).
      if (!dsp_route_w) begin
        dsp_fresh_r <= 1'b0;
      end else if (ext_dsp_valid) begin
        dsp_hold_r  <= ext_dsp_pcm;
        dsp_fresh_r <= 1'b1;
      end else if (mic_adc_valid) begin
        dsp_fresh_r <= 1'b0;   // consumed by this output sample
      end

      // Internal 48/96 kHz TX feed: 1-clk registered substitution mux.
      // Cadence follows mic_adc_valid unconditionally -> zero dropped samples.
      mic_tx_out_valid_r <= mic_adc_valid;
      if (mic_adc_valid) begin
        if (dsp_route_w && dsp_fresh_r) mic_tx_out_pcm_r <= dsp_hold_r;
        else                            mic_tx_out_pcm_r <= mic_adc_pcm;
      end
    end
  end

  // Immediate (combinational) rail deassert on fault / unplug / disable.
  assign aux_pwr_enable     = ext_port_enable && accessory_detect && !aux_fault && !port_isolated_r;
  assign port_isolated      = port_isolated_r;
  assign link_up            = link_up_r;

  assign tx_busy            = fr_busy_w;
  assign lvds_tx_valid      = fr_out_valid_w && tx_gate_w;
  assign lvds_tx_frame_sync = fr_frame_sync_w && tx_gate_w;
  assign lvds_tx_data       = tx_gate_w ? fr_out_data_w : {LANES{1'b0}};
  assign lvds_rx_ready      = df_in_ready_w && tx_gate_w;

  assign mic_tx_out_pcm     = mic_tx_out_pcm_r;
  assign mic_tx_out_valid   = mic_tx_out_valid_r;

  assign rx_frame_valid     = df_frame_valid_w;
  assign rx_crc_ok          = df_crc_ok_w;
  assign rx_version_ok      = rx_version_ok_r;
  assign rx_cap_ok          = rx_cap_ok_r;
  assign rx_len_match       = df_len_match_w;
  assign rx_endpoint_type   = df_endpoint_w;
  assign rx_fs_mode         = df_fs_w;
  assign rx_audio           = df_audio_w;   // NSLOTS=1: slot 0 (mono)
  assign rx_tdd_phase       = df_phase_w;
  assign rx_frame_seq       = df_fc_w;
  assign rx_telem           = df_telem_w;
  assign rx_peer_cap_mask   = df_cap_w;
  assign rx_crc             = df_rx_crc_w;
  assign rx_calc_crc        = df_calc_crc_w;
endmodule
`default_nettype wire
