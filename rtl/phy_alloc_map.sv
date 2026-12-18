// WMAS M2 bijective DL cluster / UL slot rotation mapper + symbol partition.
// Bit-exact target: reference/wmas_ref/phy_alloc.py (B §5-7, PREREQ-1, ECO v6.3-rev1.4).
// Purely combinational. All multi-bin outputs are packed little-endian:
// element i occupies bits [9*i +: 9], signed 9-bit two's-complement FFT bin.
// ASSUMPTION A7: query inputs must be in range (j<40, p<10 (p<8 in 8-pair),
// k<30, m<6, s<8); out-of-range behavior is undefined (reference raises).
// dl_pair_c4 is 0 with dl_pair_c4_valid=0 in 10-pair mode.
// dl_n = 8f+s, ul_u = 5f+t sized for the full 24-bit frame counter (B §14).
`default_nettype none
module phy_alloc_map (
    input  wire        mode_8pair,       // 0: 10-pair R=3/4, 1: 8-pair (PREREQ-1)
    input  wire [26:0] dl_n,             // global DL data symbol counter n = 8f+s
    input  wire [26:0] ul_u,             // global UL data symbol counter u = 5f+t
    // rotation: cluster/slot -> owner
    input  wire [5:0]  dl_cluster_q,     // j = 0..39
    output wire [3:0]  dl_pair_owner,    // p
    input  wire [4:0]  ul_slot_q,        // k = 0..29
    output wire [2:0]  ul_mic_owner,     // m
    // rotation: pair/mic -> cluster/slot lists (ascending; == reference dict order)
    input  wire [3:0]  dl_pair_q,        // p
    output wire [5:0]  dl_pair_c0,
    output wire [5:0]  dl_pair_c1,
    output wire [5:0]  dl_pair_c2,
    output wire [5:0]  dl_pair_c3,
    output wire [5:0]  dl_pair_c4,       // 8-pair only
    output wire        dl_pair_c4_valid,
    input  wire [2:0]  ul_mic_q,         // m
    output wire [4:0]  ul_mic_k0,
    output wire [4:0]  ul_mic_k1,
    output wire [4:0]  ul_mic_k2,
    output wire [4:0]  ul_mic_k3,
    output wire [4:0]  ul_mic_k4,
    // DL symbol partition (function of dl_sym_q only)
    input  wire [2:0]  dl_sym_q,         // s = 0..7
    output wire [125:0] dl_pilot_bins,   // 14 bins, sorted ascending (reference order)
    output wire [89:0]  dl_ctrl_bins,    // 10 bins, k=0..9 order D[8+17k]
    output wire [35:0]  dl_cluster_bins, // 4 bins of cluster dl_cluster_q at symbol dl_sym_q
    // UL slot bins (static): 5 data + 1 guard, ascending
    output wire [53:0]  ul_slot_bins
);

  // ---- shared modular terms (mathematical mod; widened sums avoid truncation) ----
  wire [3:0] n10 = dl_n % 27'd10;        // 10-pair depends on n mod 10
  wire [2:0] s8  = dl_n[2:0];            // s = n mod 8
  wire [2:0] f8  = dl_n[5:3];            // f mod 8 (PREREQ-1 cross-frame term)
  wire [2:0] u6  = ul_u % 27'd6;         // UL depends on u mod 6

  // ---- DL cluster -> owner pair ----
  wire [3:0] j_div10 = dl_cluster_q / 6'd10;             // q = floor(j/10)
  wire [3:0] j_mod10 = dl_cluster_q % 6'd10;             // r = j mod 10
  wire [7:0] sum10 = {4'd0, j_mod10} + {4'd0, n10} + {4'd0, j_div10};
  wire [3:0] own10 = sum10 % 8'd10;                      // (r+n+q) mod 10
  wire [7:0] sum8  = {5'd0, dl_cluster_q[2:0]} + 8'd16
                     - {5'd0, s8} - {5'd0, f8};          // inverse of 8b+((p+s+f)%8)
  wire [3:0] own8  = sum8 % 8'd8;
  assign dl_pair_owner = mode_8pair ? own8 : own10;

  // ---- DL pair -> clusters ----
  // 10-pair: j = 10q + ((p - n - q) mod 10), q=0..3  (ascending j, == dl_assign_10pair)
  wire [7:0] b10 = {4'd0, dl_pair_q} + 8'd20 - {4'd0, n10};   // p+20-n10 in [11,29]
  wire [7:0] r0 = (b10)           % 8'd10;
  wire [7:0] r1 = (b10 - 8'd1)    % 8'd10;
  wire [7:0] r2 = (b10 - 8'd2)    % 8'd10;
  wire [7:0] r3 = (b10 - 8'd3)    % 8'd10;
  wire [7:0] c10_0 = 8'd0  + r0;
  wire [7:0] c10_1 = 8'd10 + r1;
  wire [7:0] c10_2 = 8'd20 + r2;
  wire [7:0] c10_3 = 8'd30 + r3;
  // 8-pair: j = 8b + ((p+s+f) mod 8), b=0..4  (== dl_assign_8pair, PREREQ-1)
  wire [7:0] x8 = ({4'd0, dl_pair_q} + {5'd0, s8} + {5'd0, f8}) % 8'd8;
  wire [7:0] c8_0 = 8'd0  + x8;
  wire [7:0] c8_1 = 8'd8  + x8;
  wire [7:0] c8_2 = 8'd16 + x8;
  wire [7:0] c8_3 = 8'd24 + x8;
  wire [7:0] c8_4 = 8'd32 + x8;

  assign dl_pair_c0 = mode_8pair ? c8_0[5:0] : c10_0[5:0];
  assign dl_pair_c1 = mode_8pair ? c8_1[5:0] : c10_1[5:0];
  assign dl_pair_c2 = mode_8pair ? c8_2[5:0] : c10_2[5:0];
  assign dl_pair_c3 = mode_8pair ? c8_3[5:0] : c10_3[5:0];
  assign dl_pair_c4 = mode_8pair ? c8_4[5:0] : 6'd0;
  assign dl_pair_c4_valid = mode_8pair;

  // ---- UL slot -> owner mic / mic -> slots ----
  wire [2:0] k_div6 = ul_slot_q / 5'd6;                  // q = floor(k/6)
  wire [2:0] k_mod6 = ul_slot_q % 5'd6;                  // r = k mod 6
  wire [7:0] sumu = {5'd0, k_mod6} + {5'd0, u6} + {5'd0, k_div6};
  assign ul_mic_owner = sumu % 8'd6;                     // (r+u+q) mod 6
  wire [7:0] bu = {5'd0, ul_mic_q} + 8'd12 - {5'd0, u6}; // m+12-u6 in [7,17]
  wire [7:0] v0 = (bu)        % 8'd6;
  wire [7:0] v1 = (bu - 8'd1) % 8'd6;
  wire [7:0] v2 = (bu - 8'd2) % 8'd6;
  wire [7:0] v3 = (bu - 8'd3) % 8'd6;
  wire [7:0] v4 = (bu - 8'd4) % 8'd6;
  assign ul_mic_k0 = (8'd0  + v0);
  assign ul_mic_k1 = (8'd6  + v1);
  assign ul_mic_k2 = (8'd12 + v2);
  assign ul_mic_k3 = (8'd18 + v3);
  assign ul_mic_k4 = (8'd24 + v4);

  // ---- DL partition for symbol dl_sym_q (pilots / control / cluster bins) ----
  // Base pilot active-index list (ascending) for s=0: bins +-6,+-19,...,+-84.
  // packed element i = PILOT_BASE[8*i +: 8]
  localparam [111:0] PILOT_BASE = {8'd175, 8'd162, 8'd149, 8'd136, 8'd123,
                                   8'd110, 8'd97,  8'd86,  8'd73,  8'd60,
                                   8'd47,  8'd34,  8'd21,  8'd8};

  function [8:0] idx2bin(input integer a);   // active index -> signed FFT bin
    begin idx2bin = (a < 92) ? (a - 92) : (a - 91); end
  endfunction

  reg [7:0]   pidx [0:13];
  reg [183:0] pmask;
  reg [125:0] pilot_r;
  reg [89:0]  ctrl_r;
  reg [35:0]  clus_r;
  integer i, a, t, wcnt, np_cnt, d_cnt, c_cnt, j4;

  always @* begin
    // stagger: +2 active bins per symbol mod 184 (dl_pilot_stagger_step)
    // two-pass fill reproduces the reference's sorted() order exactly:
    // wrapped indices (base+off>=184) map to the smallest bins and come first.
    wcnt = 0;
    for (i = 0; i < 14; i = i + 1) begin
      t = PILOT_BASE[8*i +: 8] + 2 * dl_sym_q;
      if (t >= 184) begin pidx[wcnt] = t - 184; wcnt = wcnt + 1; end
    end
    for (i = 0; i < 14; i = i + 1) begin
      t = PILOT_BASE[8*i +: 8] + 2 * dl_sym_q;
      if (t < 184)  begin pidx[wcnt] = t;       wcnt = wcnt + 1; end
    end
    pmask = 184'd0;
    pilot_r = 126'd0;
    for (i = 0; i < 14; i = i + 1) begin
      pmask[pidx[i]] = 1'b1;
      pilot_r[9*i +: 9] = idx2bin(pidx[i]);
    end
    // walk active bins ascending; control at non-pilot ranks 8+17k (k=0..9);
    // remaining 160 data SC form 40 contiguous 4-SC clusters (B §5.2).
    ctrl_r = 90'd0;
    clus_r = 36'd0;
    np_cnt = 0; d_cnt = 0; c_cnt = 0;
    j4 = 4 * dl_cluster_q;
    for (a = 0; a < 184; a = a + 1) begin
      if (!pmask[a]) begin
        if ((np_cnt >= 8) && (((np_cnt - 8) % 17) == 0)) begin
          ctrl_r[9*c_cnt +: 9] = idx2bin(a);
          c_cnt = c_cnt + 1;
        end else begin
          if ((d_cnt >= j4) && (d_cnt < j4 + 4))
            clus_r[9*(d_cnt - j4) +: 9] = idx2bin(a);
          d_cnt = d_cnt + 1;
        end
        np_cnt = np_cnt + 1;
      end
    end
  end

  assign dl_pilot_bins   = pilot_r;
  assign dl_ctrl_bins    = ctrl_r;
  assign dl_cluster_bins = clus_r;

  // ---- UL slot bins: 30 x 6 bins over [-90..-1,+1..+90], 5 data + 1 guard ----
  reg [53:0] ulslot_r;
  integer ui, ua;
  always @* begin
    ulslot_r = 54'd0;
    for (ui = 0; ui < 6; ui = ui + 1) begin
      ua = 6 * ul_slot_q + ui;
      ulslot_r[9*ui +: 9] = (ua < 90) ? (ua - 90) : (ua - 89);
    end
  end
  assign ul_slot_bins = ulslot_r;

endmodule
`default_nettype wire
