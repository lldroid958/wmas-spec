// WMAS M2 TDD timing generator — frozen to WMAS-SPEC-v6.3-REV1 (v6.3-rev1-m2-freeze).
// Numbers: params/phy_numerology.yaml, params/phy_ctrl_ta.yaml, params/coex_windows.yaml.
// Bit-exact targets: reference/wmas_ref/phy_ctrl_ta.py::tdd_phase_code,
//                    reference/wmas_ref/coex_gating.py::mesh_tx_enable (M2-COEX-1).
// Convention: all decode outputs are combinational functions of the current
// sample_idx register, so outputs == f(sample_idx) on every cycle (incl. stalls).
// ASSUMPTION A1: clk is the system clock; sample_en is the 9.600 MSPS strobe.
// ASSUMPTION A2: ta_active = T/R turnaround (guard) indicator; B §13 timing advance
//                is a per-mic TX offset (0..7 samples), not a superframe phase.
// ASSUMPTION A3: during guards sym_idx holds the last symbol (8 / 14) and
//                sym_sample_idx counts guard samples 0..329 (0..275 in symbols).
// ASSUMPTION A4: frame_tick=1 at sample_idx==0; sym_tick=1 at each symbol's first sample.
// ASSUMPTION A5: align_pulse forces sample 0 (ZC ±1-sample lock hook); it does not
//                fabricate a frame_count increment (natural wrap at 4799 still counts).
// ASSUMPTION A6: dev_sel 0=beltpack, 1=mic, 2=base; 3 reserved (behaves as beltpack).
`default_nettype none
module tdd_timing_gen (
    input  wire        clk,
    input  wire        rst_n,               // synchronous, active-low
    input  wire        sample_en,           // 9.600 MSPS sample strobe
    input  wire        align_pulse,         // re-phase to sample 0 on enabled edge
    input  wire        frame_cnt_load,      // B §14 frame-counter lock hook
    input  wire [23:0] frame_cnt_load_val,
    input  wire [1:0]  dev_sel,             // coex device select (A6)
    input  wire        ext_rx,              // D7 extended-RX alternative (mic only)
    output wire [12:0] sample_idx,          // 0..4799
    output wire [3:0]  tdd_phase,           // B §15 encoding
    output wire [3:0]  sym_idx,             // 0..14 (A3)
    output wire [8:0]  sym_sample_idx,      // 0..275 symbol / 0..329 guard (A3)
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
    output wire        ta_active,           // turnaround alias (A2)
    output wire        frame_tick,          // (A4)
    output wire        sym_tick,            // (A4)
    output reg  [23:0] frame_count,         // B §14, 24-bit
    output wire        mesh_tx_enable,      // muxed by dev_sel/ext_rx
    output wire        mesh_tx_enable_bp,       // beltpack, both modes
    output wire        mesh_tx_enable_mic,      // mic D7 baseline
    output wire        mesh_tx_enable_mic_ext,  // mic D7 extended
    output wire        mesh_tx_enable_base      // base, both modes
);

  // coex_windows.yaml (inclusive)
  localparam [12:0] DL_SYNC_END   = 13'd275;
  localparam [12:0] DL_DATA_START = 13'd276;
  localparam [12:0] DL_DATA_END   = 13'd2483;
  localparam [12:0] GUARD1_START  = 13'd2484;
  localparam [12:0] GUARD1_END    = 13'd2813;
  localparam [12:0] UL_SYNC_START = 13'd2814;
  localparam [12:0] UL_SYNC_END   = 13'd3089;
  localparam [12:0] UL_DATA_START = 13'd3090;
  localparam [12:0] UL_DATA_END   = 13'd4469;
  localparam [12:0] GUARD2_START  = 13'd4470;
  localparam [12:0] SF_LAST       = 13'd4799;  // superframe_samples-1
  localparam [12:0] SYM_SAMPLES   = 13'd276;   // sym_samples

  // tdd_phase codes (phy_ctrl_ta.yaml)
  localparam [3:0] PH_DL_SYNC  = 4'd0;
  localparam [3:0] PH_DL_DATA1 = 4'd1;
  localparam [3:0] PH_GUARD    = 4'd9;
  localparam [3:0] PH_UL_SYNC  = 4'd10;
  localparam [3:0] PH_UL_DATA1 = 4'd11;

  reg [12:0] idx_q;

  always @(posedge clk) begin
    if (!rst_n)                 idx_q <= 13'd0;
    else if (sample_en) begin
      if (align_pulse)          idx_q <= 13'd0;
      else if (idx_q == SF_LAST) idx_q <= 13'd0;
      else                      idx_q <= idx_q + 13'd1;
    end
  end

  always @(posedge clk) begin
    if (!rst_n)                              frame_count <= 24'd0;
    else if (frame_cnt_load)                 frame_count <= frame_cnt_load_val;
    else if (sample_en && (idx_q == SF_LAST)) frame_count <= frame_count + 24'd1;
  end

  assign sample_idx = idx_q;

  wire in_dl_sync = (idx_q <= DL_SYNC_END);
  wire in_dl_data = (idx_q >= DL_DATA_START) && (idx_q <= DL_DATA_END);
  wire in_g1      = (idx_q >= GUARD1_START)  && (idx_q <= GUARD1_END);
  wire in_ul_sync = (idx_q >= UL_SYNC_START) && (idx_q <= UL_SYNC_END);
  wire in_ul_data = (idx_q >= UL_DATA_START) && (idx_q <= UL_DATA_END);
  wire in_g2      = (idx_q >= GUARD2_START);               // <= 4799 by construction

  wire [12:0] dl_off = idx_q - DL_DATA_START;              // meaningful in DL data
  wire [12:0] ul_off = idx_q - UL_DATA_START;              // meaningful in UL data
  wire [12:0] dl_s_full = dl_off / SYM_SAMPLES;            // constant divisor
  wire [12:0] ul_t_full = ul_off / SYM_SAMPLES;
  wire [12:0] dl_s_mod  = dl_off % SYM_SAMPLES;
  wire [12:0] ul_t_mod  = ul_off % SYM_SAMPLES;

  assign dl_data_sym = in_dl_data ? dl_s_full[2:0] : 3'd0;
  assign ul_data_sym = in_ul_data ? ul_t_full[2:0] : 3'd0;

  assign tdd_phase = in_dl_sync ? PH_DL_SYNC :
                     in_dl_data ? (PH_DL_DATA1 + {1'b0, dl_data_sym}) :
                     in_ul_sync ? PH_UL_SYNC :
                     in_ul_data ? (PH_UL_DATA1 + {1'b0, ul_data_sym}) :
                                  PH_GUARD;               // both guards (B §15)

  assign sym_idx = in_dl_sync ? 4'd0 :
                   in_dl_data ? (4'd1 + {1'b0, dl_data_sym}) :
                   in_g1      ? 4'd8 :                    // A3 hold
                   in_ul_sync ? 4'd9 :
                   in_ul_data ? (4'd10 + {1'b0, ul_data_sym}) :
                                4'd14;                    // A3 hold

  wire [12:0] region_off = in_dl_sync ? idx_q :
                           in_dl_data ? dl_s_mod :
                           in_g1      ? (idx_q - GUARD1_START) :
                           in_ul_sync ? (idx_q - UL_SYNC_START) :
                           in_ul_data ? ul_t_mod :
                                        (idx_q - GUARD2_START);
  assign sym_sample_idx = region_off[8:0];

  assign dl_sync_active = in_dl_sync;
  assign dl_data_active = in_dl_data;
  assign dl_active      = in_dl_sync | in_dl_data;
  assign ul_sync_active = in_ul_sync;
  assign ul_data_active = in_ul_data;
  assign ul_active      = in_ul_sync | in_ul_data;
  assign guard1_active  = in_g1;
  assign guard2_active  = in_g2;
  assign guard_active   = in_g1 | in_g2;
  assign ta_active      = guard_active;                    // A2
  assign frame_tick     = (idx_q == 13'd0);                // A4
  assign sym_tick       = (region_off == 13'd0) && !guard_active;

  // ---- coex gating: structural mirror of coex_gating.py probe loop ----
  // enable(i) iff none of i, i+1, i+2 (mod 4800) lies in the device RX window.
  wire [12:0] idx_p1 = (idx_q == SF_LAST)  ? 13'd0 : (idx_q + 13'd1);
  wire [12:0] idx_p2 = (idx_q >= 13'd4798) ? (idx_q - 13'd4798) : (idx_q + 13'd2);

  function automatic [0:0] win_hit(input [12:0] p, input [12:0] lo, input [12:0] hi);
    begin win_hit = (p >= lo) && (p <= hi); end
  endfunction

  function automatic [0:0] blank3(
      input [12:0] p0, input [12:0] p1, input [12:0] p2,
      input [12:0] lo, input [12:0] hi);
    begin
      blank3 = win_hit(p0, lo, hi) || win_hit(p1, lo, hi) || win_hit(p2, lo, hi);
    end
  endfunction

  // UHF_RX_WINDOWS (coex_gating.py / coex_windows.yaml)
  assign mesh_tx_enable_bp      = ~blank3(idx_q, idx_p1, idx_p2, 13'd0,    DL_DATA_END);   // 0..2483
  assign mesh_tx_enable_mic     = ~blank3(idx_q, idx_p1, idx_p2, 13'd0,    DL_SYNC_END);   // 0..275
  assign mesh_tx_enable_mic_ext = ~blank3(idx_q, idx_p1, idx_p2, 13'd0,    DL_DATA_END);   // 0..2483
  assign mesh_tx_enable_base    = ~blank3(idx_q, idx_p1, idx_p2, UL_SYNC_START, UL_DATA_END); // 2814..4469

  assign mesh_tx_enable = (dev_sel == 2'd2) ? mesh_tx_enable_base :
                          (dev_sel == 2'd1) ? (ext_rx ? mesh_tx_enable_mic_ext
                                                      : mesh_tx_enable_mic) :
                                              mesh_tx_enable_bp;    // A6
endmodule
`default_nettype wire
