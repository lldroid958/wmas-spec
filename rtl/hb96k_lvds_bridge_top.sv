// =============================================================================
// hb96k_lvds_bridge_top.sv — WMAS Area 4 + Area 6: unified Base-Station /
// Endpoint 96 kHz <-> 48 kHz half-band bridge + LEX v1 LVDS expansion top.
//
// Structural glue only — NO duplicated FIR or CRC logic. All arithmetic lives
// in the merged blocks:
//   * 2 x hb96k_decim2    : stereo host 96 kHz -> rf 48 kHz TX (even-index emit)
//   * 2 x hb96k_interp2   : stereo rf 48 kHz RX -> host 96 kHz (parallel pair)
//   * 1 x lvds_exp_framer   (NSLOTS=2) : LEX v1 TX, launched per host strobe
//   * 1 x lvds_exp_deframer (NSLOTS=2) : LEX v1 RX, preamble hunt + CRC check
//   * superframe counter  : sample_in_frame 0..47 @96 kHz, frame_counter[23:0],
//                           tdd_phase[3:0] = sample_in_frame / 3
//
// Bit-exact targets: reference/wmas_ref/halfband_96k.py (HalfBandDecim2 /
// HalfBandInterp2) and tools/budget_lvds_expansion.py (pack_frame/unpack_frame).
//
// ASSUMPTION: tdd_phase mapping. halfband_96k.py models 16 slots of 300 clocks
//   (31.25 us) per 500 us superframe, phase 0 at the boundary. At 100 clk per
//   96k sample that is 3 samples per phase slot: tdd_phase = sample_in_frame/3.
//   The framer latches PRE-increment counters on the accept edge, so the frame
//   for host sample n carries sample_in_frame = n%48, tdd_phase = (n%48)/3,
//   frame_counter = n/48. No tdd_phase_in port; phase is generated internally.
// ASSUMPTION: fs_mode = 1'b1 (96 kHz); the LEX frame carries the host 96 kHz
//   stereo pair {host_96k_l, host_96k_r}, slot 0 = L at the MSB end.
// ASSUMPTION: rf_48k_tx_valid / host_96k_rx_valid are taken from the L-core
//   out_valid; the R-core is structurally identical and phase-aligned.
// ASSUMPTION: the audio path is never back-pressured (zero clock slip). The
//   decimators and superframe counter advance on EVERY host_96k_valid; only the
//   LEX launch is gated by framer busy. A strobe arriving while busy pulses
//   tx_dropped (registered, 1 clk) and sets tx_drop_sticky (until reset); its
//   audio still flows to rf_48k_tx and the counters still advance.
// ASSUMPTION: serial-CRC framer cadence. lvds_exp_framer runs a bit-serial CRC
//   pre-pass (ctrl_crc16, 1 bit/clk), so one frame occupies BODY_BITS+2+WORDS
//   clks (WORDS = FRAME_BITS/LANES). For TELEM_BYTES=8 that is 402 / 294 / 240
//   clks at LANES = 1 / 2 / 4 — all > 100 clk per 96k sample at 9.6 MSPS.
//   Per-sample isochronous framing needs the parallel-CRC ECO noted in
//   lvds_exp_framer.sv; until then the TB paces host strobes >= that cadence and
//   tx_dropped flags overrun. Audio never slips regardless of LANES.
// ASSUMPTION: interp pairs are presented in parallel (out_even/out_odd) per
//   48 kHz input, inherited from hb96k_interp2.sv; the sample-domain round-trip
//   group delay remains exactly 46 samples @96 kHz (halfband_96k.py).
// =============================================================================
`default_nettype none
module hb96k_lvds_bridge_top #(
    parameter integer LANES            = 1,      // 1, 2 or 4 (stripe_bits profile)
    parameter integer TELEM_BYTES      = 8,      // telemetry/CSI bytes, 0..255
    parameter [1:0]   ENDPOINT_TYPE    = 2'd0,   // 0 Base / 1 IEM_RX / 2 Mic_TX
    parameter [3:0]   PROTOCOL_VERSION = 4'd1,   // LEX v1
    parameter [15:0]  CAPABILITY_MASK  = 16'h0001
) (
    input  wire        clk,
    input  wire        rst_n,                    // synchronous, active-low
    // stereo 96 kHz host input
    input  wire        host_96k_valid,
    input  wire [23:0] host_96k_l,
    input  wire [23:0] host_96k_r,
    // stereo 48 kHz RF TX (decimated)
    output wire        rf_48k_tx_valid,
    output wire [23:0] rf_48k_tx_l,
    output wire [23:0] rf_48k_tx_r,
    // stereo 48 kHz RF RX
    input  wire        rf_48k_rx_valid,
    input  wire [23:0] rf_48k_rx_l,
    input  wire [23:0] rf_48k_rx_r,
    // stereo 96 kHz host RX (interpolated, parallel even/odd pair)
    output wire        host_96k_rx_valid,
    output wire [23:0] host_96k_rx_even_l,
    output wire [23:0] host_96k_rx_odd_l,
    output wire [23:0] host_96k_rx_even_r,
    output wire [23:0] host_96k_rx_odd_r,
    // superframe / TDD alignment
    output wire [5:0]  sample_in_frame,          // 0..47 @96 kHz
    output wire [23:0] frame_counter,            // +1 every 48 host samples
    output wire [3:0]  tdd_phase,                // sample_in_frame / 3
    // LEX v1 TX
    input  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] telem_tx,
    output wire        framer_busy,
    output wire        tx_dropped,               // 1-clk pulse: strobe while busy
    output wire        tx_drop_sticky,           // set on any drop, cleared by reset
    output wire        lvds_tx_valid,
    output wire        lvds_tx_frame_sync,
    output wire [LANES-1:0] lvds_tx_data,
    // LEX v1 RX
    input  wire        lvds_rx_valid,
    input  wire [LANES-1:0] lvds_rx_data,
    output wire        lvds_rx_ready,
    output wire        rx_frame_valid,
    output wire        rx_crc_ok,
    output wire        rx_len_match,
    output wire [23:0] rx_audio_l,
    output wire [23:0] rx_audio_r,
    output wire [3:0]  rx_tdd_phase,
    output wire [23:0] rx_frame_counter,
    output wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] rx_telem,
    output wire [3:0]  rx_protocol_version,
    output wire [1:0]  rx_endpoint_type,
    output wire        rx_fs_mode,
    output wire [1:0]  rx_lanes_log2,
    output wire [2:0]  rx_reserved,
    output wire [15:0] rx_capability_mask,
    output wire [7:0]  rx_n_audio_slots,
    output wire [7:0]  rx_telem_len,
    output wire [15:0] rx_crc,
    output wire [15:0] rx_calc_crc
);
  localparam integer NSLOTS = 2;                 // stereo L / R

  // ---------------- Area 4: stereo decimation 96 kHz -> 48 kHz ----------------
  wire dec_l_valid, dec_r_valid;
  hb96k_decim2 u_dec_l (
      .clk(clk), .rst_n(rst_n),
      .in_valid(host_96k_valid), .in_sample(host_96k_l),
      .out_valid(dec_l_valid), .out_sample(rf_48k_tx_l)
  );
  hb96k_decim2 u_dec_r (
      .clk(clk), .rst_n(rst_n),
      .in_valid(host_96k_valid), .in_sample(host_96k_r),
      .out_valid(dec_r_valid), .out_sample(rf_48k_tx_r)
  );
  assign rf_48k_tx_valid = dec_l_valid;          // R-core phase-identical

  // ---------------- Area 4: stereo interpolation 48 kHz -> 96 kHz -------------
  wire itp_l_valid, itp_r_valid;
  hb96k_interp2 u_itp_l (
      .clk(clk), .rst_n(rst_n),
      .in_valid(rf_48k_rx_valid), .in_sample(rf_48k_rx_l),
      .out_valid(itp_l_valid),
      .out_even(host_96k_rx_even_l), .out_odd(host_96k_rx_odd_l)
  );
  hb96k_interp2 u_itp_r (
      .clk(clk), .rst_n(rst_n),
      .in_valid(rf_48k_rx_valid), .in_sample(rf_48k_rx_r),
      .out_valid(itp_r_valid),
      .out_even(host_96k_rx_even_r), .out_odd(host_96k_rx_odd_r)
  );
  assign host_96k_rx_valid = itp_l_valid;        // R-core phase-identical

  // ---------------- Superframe & tdd_phase alignment counter ------------------
  // sample_in_frame counts host strobes 0..47; frame_counter increments on wrap;
  // tdd_phase = sample_in_frame/3 via a 0..2 slot counter (16 slots x 3 samples).
  reg [5:0]  sif_r;
  reg [23:0] fc_r;
  reg [3:0]  phase_r;
  reg [1:0]  slot3_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      sif_r   <= 6'd0;
      fc_r    <= 24'd0;
      phase_r <= 4'd0;
      slot3_r <= 2'd0;
    end else if (host_96k_valid) begin
      if (sif_r == 6'd47) begin
        sif_r   <= 6'd0;
        fc_r    <= fc_r + 24'd1;                 // natural 24-bit wrap
        phase_r <= 4'd0;
        slot3_r <= 2'd0;
      end else begin
        sif_r <= sif_r + 6'd1;
        if (slot3_r == 2'd2) begin
          slot3_r <= 2'd0;
          phase_r <= phase_r + 4'd1;
        end else begin
          slot3_r <= slot3_r + 2'd1;
        end
      end
    end
  end
  assign sample_in_frame = sif_r;
  assign frame_counter   = fc_r;
  assign tdd_phase       = phase_r;

  // ---------------- LEX v1 TX launch gating + drop flags ----------------------
  wire framer_start_w = host_96k_valid && !framer_busy;
  reg  tx_dropped_r, tx_drop_sticky_r;
  always @(posedge clk) begin
    if (!rst_n) begin
      tx_dropped_r     <= 1'b0;
      tx_drop_sticky_r <= 1'b0;
    end else begin
      tx_dropped_r <= host_96k_valid && framer_busy;
      if (host_96k_valid && framer_busy) tx_drop_sticky_r <= 1'b1;
    end
  end
  assign tx_dropped     = tx_dropped_r;
  assign tx_drop_sticky = tx_drop_sticky_r;

  lvds_exp_framer #(
      .LANES(LANES), .NSLOTS(NSLOTS), .TELEM_BYTES(TELEM_BYTES)
  ) u_framer (
      .clk(clk), .rst_n(rst_n),
      .start(framer_start_w),
      .protocol_version(PROTOCOL_VERSION),
      .endpoint_type(ENDPOINT_TYPE),
      .fs_mode(1'b1),                            // 96 kHz host audio
      .capability_mask(CAPABILITY_MASK),
      .tdd_phase(phase_r),
      .frame_counter(fc_r),
      .audio_slots({host_96k_l, host_96k_r}),    // slot 0 = L at MSB end
      .telem_data(telem_tx),
      .busy(framer_busy),
      .out_valid(lvds_tx_valid),
      .frame_sync(lvds_tx_frame_sync),
      .out_data(lvds_tx_data)
  );

  // ---------------- LEX v1 RX deframer ----------------------------------------
  wire [47:0] rx_audio_w;
  wire [(TELEM_BYTES>0?TELEM_BYTES*8:2)-1:0] rx_telem_w;
  lvds_exp_deframer #(
      .LANES(LANES), .NSLOTS(NSLOTS), .TELEM_BYTES(TELEM_BYTES)
  ) u_deframer (
      .clk(clk), .rst_n(rst_n),
      .in_valid(lvds_rx_valid), .in_data(lvds_rx_data), .in_ready(lvds_rx_ready),
      .frame_valid(rx_frame_valid), .crc_ok(rx_crc_ok), .len_match(rx_len_match),
      .protocol_version(rx_protocol_version), .endpoint_type(rx_endpoint_type),
      .fs_mode(rx_fs_mode), .lanes_log2(rx_lanes_log2), .reserved(rx_reserved),
      .capability_mask(rx_capability_mask), .tdd_phase(rx_tdd_phase),
      .frame_counter(rx_frame_counter), .n_audio_slots(rx_n_audio_slots),
      .telem_len(rx_telem_len), .audio_slots(rx_audio_w), .telem_data(rx_telem_w),
      .rx_crc(rx_crc), .calc_crc(rx_calc_crc)
  );
  assign rx_audio_l = rx_audio_w[47:24];         // slot 0 = L
  assign rx_audio_r = rx_audio_w[23:0];          // slot 1 = R
  assign rx_telem   = rx_telem_w;
endmodule
`default_nettype wire
