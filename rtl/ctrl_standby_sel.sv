// =============================================================================
// ctrl_standby_sel.sv — WMAS M2 Standby-Slot Selector (D §3.3, §5, M2-CTRL-1).
// Bit-exact target: reference/wmas_ref/ctrl_plane.py::select_standby_slot().
//
// Architecture: purely combinational (zero-cycle latency).
// Selects the lowest-index (first in coordinator pre-ranked order) valid
// candidate satisfying |cand_freq_khz[i] - primary_freq_khz| >= MIN_SEP_KHZ.
// Default MIN_SEP_KHZ = 16000 kHz (exact integer image of REMAP_STANDBY_MIN_SEP_MHZ = 16.0 MHz).
//
// ASSUMPTION: frequencies are unsigned FREQ_W-bit integers in kHz (24 bits
// covers 0..16.777 GHz at exact 1 kHz / 0.001 MHz resolution without floating
// point). Candidate i occupies flat-bus slice cand_freq_khz[FREQ_W*i +: FREQ_W],
// with cand_valid[i] = 1 marking populated entries. IDX_W is parameterized
// explicitly (avoiding $clog2 in port lists for strict Icarus 12 portability)
// and must satisfy 2**IDX_W >= MAX_CANDS. When no candidate qualifies,
// sel_valid = 0, sel_idx = 0, sel_freq_khz = 0.
// =============================================================================
`default_nettype none
module ctrl_standby_sel #(
    parameter integer              MAX_CANDS   = 8,
    parameter integer              IDX_W       = 3,         // 2**IDX_W >= MAX_CANDS
    parameter integer              FREQ_W      = 24,        // unsigned integer kHz
    parameter [FREQ_W-1:0]         MIN_SEP_KHZ = 24'd16000  // 16.000 MHz
) (
    input  wire [FREQ_W-1:0]             primary_freq_khz,
    input  wire [MAX_CANDS*FREQ_W-1:0]   cand_freq_khz,     // flat-packed: cand i at [FREQ_W*i +: FREQ_W]
    input  wire [MAX_CANDS-1:0]          cand_valid,        // 1 = slot populated
    output wire [IDX_W-1:0]              sel_idx,           // winning candidate index (0 if !sel_valid)
    output wire [FREQ_W-1:0]             sel_freq_khz,      // winning candidate freq kHz (0 if !sel_valid)
    output wire                          sel_valid          // 1 if an eligible candidate exists
);
  // Parallel unsigned separation gates (no signed overflow across full [0, 2^FREQ_W-1] range).
  wire [MAX_CANDS-1:0] cand_elig;

  genvar g;
  generate
    for (g = 0; g < MAX_CANDS; g = g + 1) begin : gen_sep
      wire [FREQ_W-1:0] cf_w   = cand_freq_khz[FREQ_W*g +: FREQ_W];
      wire [FREQ_W-1:0] diff_w = (cf_w >= primary_freq_khz)
                                 ? (cf_w - primary_freq_khz)
                                 : (primary_freq_khz - cf_w);
      assign cand_elig[g] = cand_valid[g] && (diff_w >= MIN_SEP_KHZ);
    end
  endgenerate

  // Deterministic lowest-index priority encoder matching select_standby_slot().
  integer          i;
  reg              found_r;
  reg [IDX_W-1:0]  idx_r;

  always @* begin
    found_r = 1'b0;
    idx_r   = {IDX_W{1'b0}};
    for (i = 0; i < MAX_CANDS; i = i + 1) begin
      if (!found_r && cand_elig[i]) begin
        found_r = 1'b1;
        idx_r   = i[IDX_W-1:0];
      end
    end
  end

  assign sel_valid    = found_r;
  assign sel_idx      = idx_r;
  assign sel_freq_khz = found_r ? cand_freq_khz[FREQ_W*idx_r +: FREQ_W] : {FREQ_W{1'b0}};
endmodule
`default_nettype wire
