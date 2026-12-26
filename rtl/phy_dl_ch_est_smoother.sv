// =============================================================================
// phy_dl_ch_est_smoother.sv -- WMAS M2 DL DFT CP-windowed channel smoother
// Spec: spec/sections/b-phy.adoc Sec 4.1, 7, 10 (SR-1, M2-PHY-1).
// Reference: tools/sim_dl_ch_est_cp_smoother.py (CpSmoother closed-form LS).
//
// Algorithm:
//   Stage 1 (pilot_mode=0, Symbol 0 ZC-184 LS init): writes all 184 active-bin
//     observations (ascending natural order [-92..-1, +1..+92]) into obs_buf.
//   Stage 2 (pilot_mode=1, Symbols 1..8 staggered pilot refinement): EMA-blends
//     each incoming pilot observation with alpha_q15 into obs_buf[idx]:
//       obs <- round_half_away(((32768-alpha)*obs + alpha*z) / 32768)
//     When stagger_idx_en=1, obs_idx[3:0] (0..13) is the unsorted base-pilot
//     ordinal mapped via (base_pilot_idx(p) + 2*(sym_idx&7)) mod 184 (same
//     bin set as wmas_ref.phy_alloc.dl_pilots_for_symbol(sym_idx)).
//   CP-windowed projection ([0..N_CP-1] support, N_FFT=256, DC/guard nulled):
//     cir[n]   = sum_{m=0..183} pinv[n,m] * obs_buf[m],  n = 0..19
//     h_est[m] = sum_{n=0..19}  tw[(k_m*n)&255] * cir[n], m = 0..183
//     obs_buf  <= h_est  (re-projected for next symbol refinement)
//   Optional DL frame IIR smoothing (iir_en=1, spec B Sec 7/10 lambda=0.9):
//     h_out = round_half_away((lambda*h_iir + (32768-lambda)*h_est) / 32768)
//     When iir_commit=1, h_iir <= h_out and have_iir <= 1 after smoothing.
//
// ASSUMPTION: Tikhonov ridge reg=1e-3 on (A^H A + reg*I)^-1 A^H keeps pinv
//   coefficients within signed 18-bit Q1.16 (max |re,im|=95034 < 131071),
//   improves 30 dB SNR multi-symbol stability, and stays ~16-18 dB below the
//   -33 dB SR-1 gate at tau_rms<=200 ns, K=0 dB (and fails >CP 1200 ns stress).
// ASSUMPTION: Hermitian symmetry pinv[n, 183-m] = conj(pinv[n, m]) halves the
//   embedded ROM to 20x92 = 1840 words (zero external .mem dependency).
// ASSUMPTION: Fixed-point formats:
//   obs_i/q, h_out_i/q : signed 16-bit Q3.12 (1.0 = 4096, range [-8, +8))
//   pinv_rom           : signed 18-bit Q1.16 (1.0 = 65536, range [-2, +2))
//   cir_buf/cir_out    : signed 18-bit Q4.13 (1.0 = 8192, range [-16, +16))
//   tw_rom             : signed 16-bit Q0.15 (cos/sin * 32767)
//   alpha_q15/lambda   : unsigned 16-bit Q0.15 (clamped to 32768)
//   accumulators       : signed 42-bit (proven overflow-free for all-rail inputs)
// Latency: N_CP/N_LANES*(N_ACTIVE+1) + N_ACTIVE*(N_CP/N_LANES+1) + 1 = 1661 cycles
//   for default N_LANES=5 (17.30 us @ 96 MHz, inside 28.75 us symbol period).
// Synchronous active-low rst_n. Icarus 12.0 & 14.0 (-g2012 -Wall) clean.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none
module phy_dl_ch_est_smoother #(
    parameter integer N_FFT          = 256,
    parameter integer N_CP           = 20,
    parameter integer N_ACTIVE       = 184,
    parameter integer N_HALF         = 92,
    parameter integer N_LANES        = 5,
    parameter integer DATA_W         = 16,
    parameter integer COEFF_W        = 18,
    parameter integer CIR_W          = 18,
    parameter integer TW_W           = 16,
    parameter integer ACC_W          = 42,
    parameter integer SH_ANAL        = 15, // Q3.12 * Q1.16 -> Q4.13
    parameter integer SH_SYNTH       = 16, // Q4.13 * Q0.15 -> Q3.12
    parameter integer DEF_ALPHA_Q15  = 16384, // 0.50 ASSUMPTION
    parameter integer DEF_LAMBDA_Q15 = 29491  // 0.90 spec B Sec 7/10
)(
    input  wire                        clk,
    input  wire                        rst_n,
    input  wire                        sym_start,
    input  wire                        pilot_mode,
    input  wire                        stagger_idx_en,
    input  wire [3:0]                  sym_idx,
    input  wire                        iir_en,
    input  wire                        iir_commit,
    input  wire [15:0]                 alpha_q15,
    input  wire [15:0]                 iir_lambda_q15,
    input  wire                        obs_valid,
    input  wire                        obs_last,
    input  wire [7:0]                  obs_idx,
    input  wire signed [DATA_W-1:0]    obs_i,
    input  wire signed [DATA_W-1:0]    obs_q,
    input  wire                        smooth_start,
    output reg                         busy,
    output reg                         done,
    output reg                         est_valid,
    output reg                         sat_flag,
    input  wire [7:0]                  rd_bin_idx,
    output wire signed [DATA_W-1:0]    h_out_i,
    output wire signed [DATA_W-1:0]    h_out_q,
    input  wire [4:0]                  rd_cir_idx,
    output wire signed [CIR_W-1:0]     cir_out_i,
    output wire signed [CIR_W-1:0]     cir_out_q
);
    localparam integer N_GRP = (N_CP + N_LANES - 1) / N_LANES;
    localparam signed [ACC_W-1:0] D_MAX = (42'sd1 <<< (DATA_W - 1)) - 42'sd1;
    localparam signed [ACC_W-1:0] D_MIN = -(42'sd1 <<< (DATA_W - 1));
    localparam signed [ACC_W-1:0] C_MAX = (42'sd1 <<< (CIR_W - 1)) - 42'sd1;
    localparam signed [ACC_W-1:0] C_MIN = -(42'sd1 <<< (CIR_W - 1));
    localparam [15:0] DEF_ALPHA_U16  = DEF_ALPHA_Q15;
    localparam [15:0] DEF_LAMBDA_U16 = DEF_LAMBDA_Q15;
    localparam [2:0] S_IDLE     = 3'd0;
    localparam [2:0] S_ANAL     = 3'd1;
    localparam [2:0] S_ANAL_WR  = 3'd2;
    localparam [2:0] S_SYNTH    = 3'd3;
    localparam [2:0] S_SYNTH_WR = 3'd4;
    localparam [2:0] S_DONE     = 3'd5;

    // ---- Embedded Hermitian-symmetric pseudoinverse & twiddle ROMs ----
    // pinv_rom[n*92 + m] = {re[17:0], im[17:0]} in Q1.16 (reg=1e-3)
    reg [2*COEFF_W-1:0] pinv_rom [0:N_CP*N_HALF-1];
    // tw_rom[q] = {cos[15:0], sin[15:0]} of exp(-j*2*pi*q/256) in Q0.15
    reg [2*TW_W-1:0]    tw_rom   [0:N_FFT-1];

    initial begin
        // CP tap n=0
        pinv_rom[   0] = 36'h02d4bff81; pinv_rom[   1] = 36'h007effe5a; pinv_rom[   2] = 36'hff47bfc33; pinv_rom[   3] = 36'hfedd3fa8c;
        pinv_rom[   4] = 36'hfee7ffa18; pinv_rom[   5] = 36'hff1bffae1; pinv_rom[   6] = 36'hff457fc89; pinv_rom[   7] = 36'hff4bffe83;
        pinv_rom[   8] = 36'hff2cc004d; pinv_rom[   9] = 36'hfef74018f; pinv_rom[  10] = 36'hfebf8022b; pinv_rom[  11] = 36'hfe9940237;
        pinv_rom[  12] = 36'hfe90401ed; pinv_rom[  13] = 36'hfea6c0194; pinv_rom[  14] = 36'hfed64016a; pinv_rom[  15] = 36'hff1200192;
        pinv_rom[  16] = 36'hff4b80213; pinv_rom[  17] = 36'hff77002d3; pinv_rom[  18] = 36'hff8d803a9; pinv_rom[  19] = 36'hff8f40468;
        pinv_rom[  20] = 36'hff81c04e8; pinv_rom[  21] = 36'hff6e40518; pinv_rom[  22] = 36'hff5f004f8; pinv_rom[  23] = 36'hff5c8049f;
        pinv_rom[  24] = 36'hff6a8042f; pinv_rom[  25] = 36'hff88c03ce; pinv_rom[  26] = 36'hffb200399; pinv_rom[  27] = 36'hffdec039f;
        pinv_rom[  28] = 36'h0006c03df; pinv_rom[  29] = 36'h002380446; pinv_rom[  30] = 36'h0031004b9; pinv_rom[  31] = 36'h00304051a;
        pinv_rom[  32] = 36'h002540551; pinv_rom[  33] = 36'h001600550; pinv_rom[  34] = 36'h000a00518; pinv_rom[  35] = 36'h0007004b9;
        pinv_rom[  36] = 36'h00104044a; pinv_rom[  37] = 36'h0025803e6; pinv_rom[  38] = 36'h0043803a2; pinv_rom[  39] = 36'h00654038d;
        pinv_rom[  40] = 36'h0084403a7; pinv_rom[  41] = 36'h009b003e4; pinv_rom[  42] = 36'h00a640431; pinv_rom[  43] = 36'h00a5c0476;
        pinv_rom[  44] = 36'h009c0049e; pinv_rom[  45] = 36'h008d8049c; pinv_rom[  46] = 36'h00800046c; pinv_rom[  47] = 36'h0078c0419;
        pinv_rom[  48] = 36'h007ac03b2; pinv_rom[  49] = 36'h00878034d; pinv_rom[  50] = 36'h009cc02ff; pinv_rom[  51] = 36'h00b7002d5;
        pinv_rom[  52] = 36'h00d1002d4; pinv_rom[  53] = 36'h00e5c02f7; pinv_rom[  54] = 36'h00f180330; pinv_rom[  55] = 36'h00f30036a;
        pinv_rom[  56] = 36'h00eb80393; pinv_rom[  57] = 36'h00ddc039c; pinv_rom[  58] = 36'h00cec037d; pinv_rom[  59] = 36'h00c38033a;
        pinv_rom[  60] = 36'h00bf402de; pinv_rom[  61] = 36'h00c48027c; pinv_rom[  62] = 36'h00d280225; pinv_rom[  63] = 36'h00e6c01ea;
        pinv_rom[  64] = 36'h00fd001d4; pinv_rom[  65] = 36'h0111001e1; pinv_rom[  66] = 36'h011e4020a; pinv_rom[  67] = 36'h0122c023e;
        pinv_rom[  68] = 36'h011dc026a; pinv_rom[  69] = 36'h0111c0280; pinv_rom[  70] = 36'h010240273; pinv_rom[  71] = 36'h00f3c0242;
        pinv_rom[  72] = 36'h00ea801f4; pinv_rom[  73] = 36'h00e900196; pinv_rom[  74] = 36'h00f08013a; pinv_rom[  75] = 36'h00ff800f1;
        pinv_rom[  76] = 36'h0112c00c7; pinv_rom[  77] = 36'h0126000c2; pinv_rom[  78] = 36'h0134c00db; pinv_rom[  79] = 36'h013c00108;
        pinv_rom[  80] = 36'h013a00137; pinv_rom[  81] = 36'h012f80156; pinv_rom[  82] = 36'h011fc0158; pinv_rom[  83] = 36'h010ec0134;
        pinv_rom[  84] = 36'h0101400ed; pinv_rom[  85] = 36'h00fb0008d; pinv_rom[  86] = 36'h00fe40026; pinv_rom[  87] = 36'h010b3ffca;
        pinv_rom[  88] = 36'h011f3ff8a; pinv_rom[  89] = 36'h01367ff72; pinv_rom[  90] = 36'h014bfff84; pinv_rom[  91] = 36'h015afffb8;
        // CP tap n=1
        pinv_rom[  92] = 36'hf64ebfb16; pinv_rom[  93] = 36'hfde9803d7; pinv_rom[  94] = 36'h01b300dcd; pinv_rom[  95] = 36'h02e301490;
        pinv_rom[  96] = 36'h02b0c1671; pinv_rom[  97] = 36'h0217813d1; pinv_rom[  98] = 36'h01ba40e48; pinv_rom[  99] = 36'h01de407d4;
        pinv_rom[ 100] = 36'h027c0022f; pinv_rom[ 101] = 36'h035c3fe6d; pinv_rom[ 102] = 36'h0434bfcd8; pinv_rom[ 103] = 36'h04c6bfd0c;
        pinv_rom[ 104] = 36'h04ee3fe35; pinv_rom[ 105] = 36'h04a93ff65; pinv_rom[ 106] = 36'h04133ffd5; pinv_rom[ 107] = 36'h0359bff1a;
        pinv_rom[ 108] = 36'h02ad7fd36; pinv_rom[ 109] = 36'h0234ffa85; pinv_rom[ 110] = 36'h0203ff79c; pinv_rom[ 111] = 36'h0217ff518;
        pinv_rom[ 112] = 36'h025b3f372; pinv_rom[ 113] = 36'h02acff2e5; pinv_rom[ 114] = 36'h02eaff35e; pinv_rom[ 115] = 36'h02faff48a;
        pinv_rom[ 116] = 36'h02d0bf5f4; pinv_rom[ 117] = 36'h02707f71d; pinv_rom[ 118] = 36'h01ec3f7a8; pinv_rom[ 119] = 36'h015eff767;
        pinv_rom[ 120] = 36'h00e43f667; pinv_rom[ 121] = 36'h0091ff4e8; pinv_rom[ 122] = 36'h00723f34b; pinv_rom[ 123] = 36'h00823f1f6;
        pinv_rom[ 124] = 36'h00b33f138; pinv_rom[ 125] = 36'h00eeff138; pinv_rom[ 126] = 36'h011dff1ee; pinv_rom[ 127] = 36'h012cbf325;
        pinv_rom[ 128] = 36'h01117f48a; pinv_rom[ 129] = 36'h00cd3f5c5; pinv_rom[ 130] = 36'h006bff68a; pinv_rom[ 131] = 36'h00003f6b2;
        pinv_rom[ 132] = 36'hff9eff63c; pinv_rom[ 133] = 36'hff5a3f552; pinv_rom[ 134] = 36'hff3c3f439; pinv_rom[ 135] = 36'hff45bf341;
        pinv_rom[ 136] = 36'hff6dbf2ae; pinv_rom[ 137] = 36'hffa47f2ad; pinv_rom[ 138] = 36'hffd67f343; pinv_rom[ 139] = 36'hfff2ff452;
        pinv_rom[ 140] = 36'hffeebf5a0; pinv_rom[ 141] = 36'hffc6bf6e3; pinv_rom[ 142] = 36'hff81bf7d7; pinv_rom[ 143] = 36'hff2cbf84f;
        pinv_rom[ 144] = 36'hfed93f83c; pinv_rom[ 145] = 36'hfe97ff7b2; pinv_rom[ 146] = 36'hfe74bf6e1; pinv_rom[ 147] = 36'hfe73ff60d;
        pinv_rom[ 148] = 36'hfe923f575; pinv_rom[ 149] = 36'hfec3ff54c; pinv_rom[ 150] = 36'hfef9ff5a8; pinv_rom[ 151] = 36'hff237f67e;
        pinv_rom[ 152] = 36'hff343f7a7; pinv_rom[ 153] = 36'hff257f8e6; pinv_rom[ 154] = 36'hfef8bf9fe; pinv_rom[ 155] = 36'hfeb6bfab7;
        pinv_rom[ 156] = 36'hfe6d7faf6; pinv_rom[ 157] = 36'hfe2cbfabc; pinv_rom[ 158] = 36'hfe01ffa27; pinv_rom[ 159] = 36'hfdf4ff96b;
        pinv_rom[ 160] = 36'hfe06ff8c6; pinv_rom[ 161] = 36'hfe313f870; pinv_rom[ 162] = 36'hfe677f88c; pinv_rom[ 163] = 36'hfe9abf921;
        pinv_rom[ 164] = 36'hfebcffa1a; pinv_rom[ 165] = 36'hfec43fb4a; pinv_rom[ 166] = 36'hfeadbfc76; pinv_rom[ 167] = 36'hfe7dffd64;
        pinv_rom[ 168] = 36'hfe3effdeb; pinv_rom[ 169] = 36'hfdff3fdfb; pinv_rom[ 170] = 36'hfdcd7fda0; pinv_rom[ 171] = 36'hfdb47fd01;
        pinv_rom[ 172] = 36'hfdb9bfc57; pinv_rom[ 173] = 36'hfddabfbdb; pinv_rom[ 174] = 36'hfe0effbbe; pinv_rom[ 175] = 36'hfe483fc19;
        pinv_rom[ 176] = 36'hfe783fce8; pinv_rom[ 177] = 36'hfe917fe0b; pinv_rom[ 178] = 36'hfe8cfff4e; pinv_rom[ 179] = 36'hfe69c0072;
        pinv_rom[ 180] = 36'hfe2f00140; pinv_rom[ 181] = 36'hfde980196; pinv_rom[ 182] = 36'hfda84016b; pinv_rom[ 183] = 36'hfd7a400d4;
        // CP tap n=2
        pinv_rom[ 184] = 36'h156e4177b; pinv_rom[ 185] = 36'h052c7fb41; pinv_rom[ 186] = 36'hfd7afe07a; pinv_rom[ 187] = 36'hfb597cf9d;
        pinv_rom[ 188] = 36'hfbfabcb1d; pinv_rom[ 189] = 36'hfd353d11f; pinv_rom[ 190] = 36'hfdb9bdd75; pinv_rom[ 191] = 36'hfd0c7eb6c;
        pinv_rom[ 192] = 36'hfb587f72c; pinv_rom[ 193] = 36'hf92a7fe83; pinv_rom[ 194] = 36'hf72940109; pinv_rom[ 195] = 36'hf5dd3ffd4;
        pinv_rom[ 196] = 36'hf58affcd4; pinv_rom[ 197] = 36'hf62b3fa22; pinv_rom[ 198] = 36'hf7777f95e; pinv_rom[ 199] = 36'hf905bfb53;
        pinv_rom[ 200] = 36'hfa68fffda; pinv_rom[ 201] = 36'hfb4fc0609; pinv_rom[ 202] = 36'hfb9580c87; pinv_rom[ 203] = 36'hfb46011f8;
        pinv_rom[ 204] = 36'hfa970155c; pinv_rom[ 205] = 36'hf9d30164a; pinv_rom[ 206] = 36'hf945814ff; pinv_rom[ 207] = 36'hf925c1240;
        pinv_rom[ 208] = 36'hf98a80f1f; pinv_rom[ 209] = 36'hfa65c0cab; pinv_rom[ 210] = 36'hfb8b80baf; pinv_rom[ 211] = 36'hfcbf40c7f;
        pinv_rom[ 212] = 36'hfdc380ef0; pinv_rom[ 213] = 36'hfe6a41265; pinv_rom[ 214] = 36'hfea001604; pinv_rom[ 215] = 36'hfe6e818ef;
        pinv_rom[ 216] = 36'hfdf841a7a; pinv_rom[ 217] = 36'hfd7041a5a; pinv_rom[ 218] = 36'hfd0a418ac; pinv_rom[ 219] = 36'hfcef815f1;
        pinv_rom[ 220] = 36'hfd34012e1; pinv_rom[ 221] = 36'hfdd281043; pinv_rom[ 222] = 36'hfeaf00eb6; pinv_rom[ 223] = 36'hff9f00e8c;
        pinv_rom[ 224] = 36'h007400fbc; pinv_rom[ 225] = 36'h0107411e4; pinv_rom[ 226] = 36'h014381467; pinv_rom[ 227] = 36'h012941694;
        pinv_rom[ 228] = 36'h00cd417d4; pinv_rom[ 229] = 36'h0054c17ce; pinv_rom[ 230] = 36'hffe98167a; pinv_rom[ 231] = 36'hffb101421;
        pinv_rom[ 232] = 36'hffc2c114b; pinv_rom[ 233] = 36'h002340e97; pinv_rom[ 234] = 36'h00c380c9b; pinv_rom[ 235] = 36'h018440bb8;
        pinv_rom[ 236] = 36'h023f80c0b; pinv_rom[ 237] = 36'h02d0c0d62; pinv_rom[ 238] = 36'h031e40f4d; pinv_rom[ 239] = 36'h031ec1139;
        pinv_rom[ 240] = 36'h02dc41297; pinv_rom[ 241] = 36'h026fc12fa; pinv_rom[ 242] = 36'h01fc81237; pinv_rom[ 243] = 36'h01a601069;
        pinv_rom[ 244] = 36'h018800deb; pinv_rom[ 245] = 36'h01b040b42; pinv_rom[ 246] = 36'h021a408f9; pinv_rom[ 247] = 36'h02b200785;
        pinv_rom[ 248] = 36'h035880722; pinv_rom[ 249] = 36'h03eac07cd; pinv_rom[ 250] = 36'h044b8093d; pinv_rom[ 251] = 36'h046900afd;
        pinv_rom[ 252] = 36'h0442c0c86; pinv_rom[ 253] = 36'h03e700d5e; pinv_rom[ 254] = 36'h0371c0d39; pinv_rom[ 255] = 36'h030440c07;
        pinv_rom[ 256] = 36'h02bd809fb; pinv_rom[ 257] = 36'h02b24077a; pinv_rom[ 258] = 36'h02e940507; pinv_rom[ 259] = 36'h035800320;
        pinv_rom[ 260] = 36'h03e700220; pinv_rom[ 261] = 36'h047680228; pinv_rom[ 262] = 36'h04e6c031d; pinv_rom[ 263] = 36'h051f404a4;
        pinv_rom[ 264] = 36'h0514c0644; pinv_rom[ 265] = 36'h04cc8077a; pinv_rom[ 266] = 36'h045a807dd; pinv_rom[ 267] = 36'h03dcc0736;
        pinv_rom[ 268] = 36'h0374c058f; pinv_rom[ 269] = 36'h033ec032f; pinv_rom[ 270] = 36'h034b4008c; pinv_rom[ 271] = 36'h039b3fe2e;
        pinv_rom[ 272] = 36'h041ebfc8d; pinv_rom[ 273] = 36'h04ba3fbfa; pinv_rom[ 274] = 36'h054b7fc86; pinv_rom[ 275] = 36'h05b1ffdff;
        // CP tap n=3
        pinv_rom[ 276] = 36'hdb613c1b3; pinv_rom[ 277] = 36'hf674001a7; pinv_rom[ 278] = 36'h027e437af; pinv_rom[ 279] = 36'h0540c5788;
        pinv_rom[ 280] = 36'h03cc05f4d; pinv_rom[ 281] = 36'h01d2c540e; pinv_rom[ 282] = 36'h016c03e37; pinv_rom[ 283] = 36'h033442668;
        pinv_rom[ 284] = 36'h06b181339; pinv_rom[ 285] = 36'h0ad34081d; pinv_rom[ 286] = 36'h0e704054e; pinv_rom[ 287] = 36'h10a7c0889;
        pinv_rom[ 288] = 36'h111740e3a; pinv_rom[ 289] = 36'h0fe1c12c1; pinv_rom[ 290] = 36'h0d93c1378; pinv_rom[ 291] = 36'h0aed80f42;
        pinv_rom[ 292] = 36'h08aac06a6; pinv_rom[ 293] = 36'h0750bfb6e; pinv_rom[ 294] = 36'h07123f006; pinv_rom[ 295] = 36'h07cd3e6c2;
        pinv_rom[ 296] = 36'h091d3e141; pinv_rom[ 297] = 36'h0a7bfe010; pinv_rom[ 298] = 36'h0b697e29d; pinv_rom[ 299] = 36'h0b8c7e774;
        pinv_rom[ 300] = 36'h0ac6becb2; pinv_rom[ 301] = 36'h09387f087; pinv_rom[ 302] = 36'h0733ff1ac; pinv_rom[ 303] = 36'h05253efab;
        pinv_rom[ 304] = 36'h03743eaed; pinv_rom[ 305] = 36'h026bfe492; pinv_rom[ 306] = 36'h0228fde1e; pinv_rom[ 307] = 36'h02943d90b;
        pinv_rom[ 308] = 36'h036d3d673; pinv_rom[ 309] = 36'h045afd6c4; pinv_rom[ 310] = 36'h0503fd9b4; pinv_rom[ 311] = 36'h0524fde5a;
        pinv_rom[ 312] = 36'h04a03e36d; pinv_rom[ 313] = 36'h0382be79b; pinv_rom[ 314] = 36'h02007e9db; pinv_rom[ 315] = 36'h00647e9ae;
        pinv_rom[ 316] = 36'hfefefe736; pinv_rom[ 317] = 36'hfe0fbe328; pinv_rom[ 318] = 36'hfdb8fde98; pinv_rom[ 319] = 36'hfdf67dab6;
        pinv_rom[ 320] = 36'hfea07d880; pinv_rom[ 321] = 36'hff76bd885; pinv_rom[ 322] = 36'h00307dac5; pinv_rom[ 323] = 36'h008ebdeba;
        pinv_rom[ 324] = 36'h006b7e374; pinv_rom[ 325] = 36'hffc1be7de; pinv_rom[ 326] = 36'hfeadbeaff; pinv_rom[ 327] = 36'hfd65fec33;
        pinv_rom[ 328] = 36'hfc2cfeb55; pinv_rom[ 329] = 36'hfb403e8c4; pinv_rom[ 330] = 36'hfaca7e544; pinv_rom[ 331] = 36'hfad8fe1d3;
        pinv_rom[ 332] = 36'hfb59fdf67; pinv_rom[ 333] = 36'hfc1fbdeb2; pinv_rom[ 334] = 36'hfcee3dffa; pinv_rom[ 335] = 36'hfd887e30b;
        pinv_rom[ 336] = 36'hfdbffe742; pinv_rom[ 337] = 36'hfd7ebebbb; pinv_rom[ 338] = 36'hfccd7ef84; pinv_rom[ 339] = 36'hfbcfbf1dd;
        pinv_rom[ 340] = 36'hfabb7f25f; pinv_rom[ 341] = 36'hf9cc3f119; pinv_rom[ 342] = 36'hf933bee89; pinv_rom[ 343] = 36'hf90ebeb78;
        pinv_rom[ 344] = 36'hf95e7e8d1; pinv_rom[ 345] = 36'hfa07fe761; pinv_rom[ 346] = 36'hfadbbe7a9; pinv_rom[ 347] = 36'hfba0be9c0;
        pinv_rom[ 348] = 36'hfc223ed4d; pinv_rom[ 349] = 36'hfc3c7f19e; pinv_rom[ 350] = 36'hfbe57f5d6; pinv_rom[ 351] = 36'hfb2ebf91d;
        pinv_rom[ 352] = 36'hfa413fad9; pinv_rom[ 353] = 36'hf9533fad1; pinv_rom[ 354] = 36'hf89aff939; pinv_rom[ 355] = 36'hf841ff6a7;
        pinv_rom[ 356] = 36'hf85aff3ee; pinv_rom[ 357] = 36'hf8dd3f1ed; pinv_rom[ 358] = 36'hf9a67f155; pinv_rom[ 359] = 36'hfa837f284;
        pinv_rom[ 360] = 36'hfb3b3f569; pinv_rom[ 361] = 36'hfb9dff98a; pinv_rom[ 362] = 36'hfb8f7fe21; pinv_rom[ 363] = 36'hfb0e40247;
        pinv_rom[ 364] = 36'hfa344052d; pinv_rom[ 365] = 36'hf9310064f; pinv_rom[ 366] = 36'hf83e0058c; pinv_rom[ 367] = 36'hf79200338;
        // CP tap n=4
        pinv_rom[ 368] = 36'h335f87b8f; pinv_rom[ 369] = 36'h0e3000747; pinv_rom[ 370] = 36'hfefcbadd3; pinv_rom[ 371] = 36'hfc86b7ca9;
        pinv_rom[ 372] = 36'hff2ab7271; pinv_rom[ 373] = 36'h01ad784b3; pinv_rom[ 374] = 36'h0160fa55d; pinv_rom[ 375] = 36'hfdc6fc747;
        pinv_rom[ 376] = 36'hf7e1be11f; pinv_rom[ 377] = 36'hf1677eea6; pinv_rom[ 378] = 36'hec0bbf05c; pinv_rom[ 379] = 36'he8fbbea31;
        pinv_rom[ 380] = 36'he89ebe19b; pinv_rom[ 381] = 36'hea99bdbc5; pinv_rom[ 382] = 36'hee04fdc2c; pinv_rom[ 383] = 36'hf1bdbe3ed;
        pinv_rom[ 384] = 36'hf4babf1cd; pinv_rom[ 385] = 36'hf64d402e5; pinv_rom[ 386] = 36'hf64381399; pinv_rom[ 387] = 36'hf4e4820a5;
        pinv_rom[ 388] = 36'hf2d0827ef; pinv_rom[ 389] = 36'hf0cc428fa; pinv_rom[ 390] = 36'hef8a424e0; pinv_rom[ 391] = 36'hef7dc1de5;
        pinv_rom[ 392] = 36'hf0c1816cd; pinv_rom[ 393] = 36'hf3184121d; pinv_rom[ 394] = 36'hf6020117f; pinv_rom[ 395] = 36'hf8e141565;
        pinv_rom[ 396] = 36'hfb24c1d05; pinv_rom[ 397] = 36'hfc6a4269f; pinv_rom[ 398] = 36'hfc9583003; pinv_rom[ 399] = 36'hfbd10371c;
        pinv_rom[ 400] = 36'hfa8143a7b; pinv_rom[ 401] = 36'hf927439a9; pinv_rom[ 402] = 36'hf84003534; pinv_rom[ 403] = 36'hf82482e85;
        pinv_rom[ 404] = 36'hf8f74277a; pinv_rom[ 405] = 36'hfa9cc21ec; pinv_rom[ 406] = 36'hfcc581f3c; pinv_rom[ 407] = 36'hff0402002;
        pinv_rom[ 408] = 36'h00e8423f2; pinv_rom[ 409] = 36'h021b829f4; pinv_rom[ 410] = 36'h027483075; pinv_rom[ 411] = 36'h01ff835c9;
        pinv_rom[ 412] = 36'h00fa03899; pinv_rom[ 413] = 36'hffc203830; pinv_rom[ 414] = 36'hfebd834a4; pinv_rom[ 415] = 36'hfe4302eca;
        pinv_rom[ 416] = 36'hfe84027fb; pinv_rom[ 417] = 36'hff82421c2; pinv_rom[ 418] = 36'h011101d76; pinv_rom[ 419] = 36'h02e101bed;
        pinv_rom[ 420] = 36'h049481d49; pinv_rom[ 421] = 36'h05d6020f8; pinv_rom[ 422] = 36'h066cc25d6; pinv_rom[ 423] = 36'h064a02a7e;
        pinv_rom[ 424] = 36'h058b42d9b; pinv_rom[ 425] = 36'h047282e3d; pinv_rom[ 426] = 36'h0355c2c10; pinv_rom[ 427] = 36'h02898276d;
        pinv_rom[ 428] = 36'h024d42141; pinv_rom[ 429] = 36'h02bc41ad3; pinv_rom[ 430] = 36'h03c7c1573; pinv_rom[ 431] = 36'h053b0122b;
        pinv_rom[ 432] = 36'h06c94117f; pinv_rom[ 433] = 36'h081f8134f; pinv_rom[ 434] = 36'h08f8c16e6; pinv_rom[ 435] = 36'h092ec1b1f;
        pinv_rom[ 436] = 36'h08c281eb5; pinv_rom[ 437] = 36'h07db4208c; pinv_rom[ 438] = 36'h06bd01ff7; pinv_rom[ 439] = 36'h05b801cdd;
        pinv_rom[ 440] = 36'h0515417c3; pinv_rom[ 441] = 36'h0505011a6; pinv_rom[ 442] = 36'h059380bc0; pinv_rom[ 443] = 36'h06a6c073a;
        pinv_rom[ 444] = 36'h0804004ea; pinv_rom[ 445] = 36'h095f00519; pinv_rom[ 446] = 36'h0a6b80778; pinv_rom[ 447] = 36'h0af000b32;
        pinv_rom[ 448] = 36'h0ad400f1b; pinv_rom[ 449] = 36'h0a24411fe; pinv_rom[ 450] = 36'h0912012e2; pinv_rom[ 451] = 36'h07e5c114a;
        pinv_rom[ 452] = 36'h06ee40d50; pinv_rom[ 453] = 36'h066e807a2; pinv_rom[ 454] = 36'h068d80157; pinv_rom[ 455] = 36'h074cbfbb1;
        pinv_rom[ 456] = 36'h0886bf7d2; pinv_rom[ 457] = 36'h09f8bf674; pinv_rom[ 458] = 36'h0b523f7bf; pinv_rom[ 459] = 36'h0c463fb40;
        // CP tap n=5
        pinv_rom[ 460] = 36'hc3dfb3764; pinv_rom[ 461] = 36'hee847eabf; pinv_rom[ 462] = 36'hfdcac691a; pinv_rom[ 463] = 36'hfe8d0a908;
        pinv_rom[ 464] = 36'hfaa74b2e9; pinv_rom[ 465] = 36'hf84d498aa; pinv_rom[ 466] = 36'hfa3306e87; pinv_rom[ 467] = 36'h004e0459b;
        pinv_rom[ 468] = 36'h08e0c28d1; pinv_rom[ 469] = 36'h118fc1c19; pinv_rom[ 470] = 36'h1842c1d6b; pinv_rom[ 471] = 36'h1bb6426ee;
        pinv_rom[ 472] = 36'h1bb083182; pinv_rom[ 473] = 36'h18e343707; pinv_rom[ 474] = 36'h1498433df; pinv_rom[ 475] = 36'h104302785;
        pinv_rom[ 476] = 36'h0d1a4143b; pinv_rom[ 477] = 36'h0bd27fe0c; pinv_rom[ 478] = 36'h0c7efe982; pinv_rom[ 479] = 36'h0ea53da61;
        pinv_rom[ 480] = 36'h116bbd2c5; pinv_rom[ 481] = 36'h13defd2bf; pinv_rom[ 482] = 36'h1533bd884; pinv_rom[ 483] = 36'h14f6be10d;
        pinv_rom[ 484] = 36'h1323be8f4; pinv_rom[ 485] = 36'h101dfed5b; pinv_rom[ 486] = 36'h0c8efec92; pinv_rom[ 487] = 36'h09367e66f;
        pinv_rom[ 488] = 36'h06babdc37; pinv_rom[ 489] = 36'h057f7d038; pinv_rom[ 490] = 36'h05937c51d; pinv_rom[ 491] = 36'h06b07bd42;
        pinv_rom[ 492] = 36'h08537ba23; pinv_rom[ 493] = 36'h09dfbbc09; pinv_rom[ 494] = 36'h0ac67c207; pinv_rom[ 495] = 36'h0aa97ca47;
        pinv_rom[ 496] = 36'h096ffd283; pinv_rom[ 497] = 36'h07483d89c; pinv_rom[ 498] = 36'h049a3db17; pinv_rom[ 499] = 36'h01eb3d975;
        pinv_rom[ 500] = 36'hffbc3d443; pinv_rom[ 501] = 36'hfe6abcced; pinv_rom[ 502] = 36'hfe1c3c55f; pinv_rom[ 503] = 36'hfeb73bf83;
        pinv_rom[ 504] = 36'hffea7bcd1; pinv_rom[ 505] = 36'h0144bbdf6; pinv_rom[ 506] = 36'h024e7c2ae; pinv_rom[ 507] = 36'h02a97c9e0;
        pinv_rom[ 508] = 36'h02243d1e5; pinv_rom[ 509] = 36'h00c57d8f4; pinv_rom[ 510] = 36'hfec97dd8c; pinv_rom[ 511] = 36'hfc90bded3;
        pinv_rom[ 512] = 36'hfa893dcbf; pinv_rom[ 513] = 36'hf912fd818; pinv_rom[ 514] = 36'hf869fd240; pinv_rom[ 515] = 36'hf8983ccda;
        pinv_rom[ 516] = 36'hf975bc968; pinv_rom[ 517] = 36'hfab17c8ec; pinv_rom[ 518] = 36'hfbe6fcbaf; pinv_rom[ 519] = 36'hfcb5fd134;
        pinv_rom[ 520] = 36'hfcd9bd856; pinv_rom[ 521] = 36'hfc37bdf98; pinv_rom[ 522] = 36'hfae67e57a; pinv_rom[ 523] = 36'hf926fe8d7;
        pinv_rom[ 524] = 36'hf753be92a; pinv_rom[ 525] = 36'hf5cbbe6a9; pinv_rom[ 526] = 36'hf4dbfe238; pinv_rom[ 527] = 36'hf4ac7dd2d;
        pinv_rom[ 528] = 36'hf5383d900; pinv_rom[ 529] = 36'hf64e3d6f1; pinv_rom[ 530] = 36'hf79e3d7bb; pinv_rom[ 531] = 36'hf8cbfdb6b;
        pinv_rom[ 532] = 36'hf984be15f; pinv_rom[ 533] = 36'hf9937e86c; pinv_rom[ 534] = 36'hf8ecbef28; pinv_rom[ 535] = 36'hf7b13f442;
        pinv_rom[ 536] = 36'hf625ff6ce; pinv_rom[ 537] = 36'hf4a2ff681; pinv_rom[ 538] = 36'hf37ebf3be; pinv_rom[ 539] = 36'hf2f8fef83;
        pinv_rom[ 540] = 36'hf32cbeb27; pinv_rom[ 541] = 36'hf4087e80c; pinv_rom[ 542] = 36'hf552be74b; pinv_rom[ 543] = 36'hf6b7be96e;
        pinv_rom[ 544] = 36'hf7dc7ee50; pinv_rom[ 545] = 36'hf874ff527; pinv_rom[ 546] = 36'hf855ffcae; pinv_rom[ 547] = 36'hf77e40373;
        pinv_rom[ 548] = 36'hf6194082e; pinv_rom[ 549] = 36'hf47340a0a; pinv_rom[ 550] = 36'hf2e9808da; pinv_rom[ 551] = 36'hf1d380524;
        // CP tap n=6
        pinv_rom[ 552] = 36'h39a391583; pinv_rom[ 553] = 36'h11dcc241b; pinv_rom[ 554] = 36'h0708b8921; pinv_rom[ 555] = 36'h0974742d6;
        pinv_rom[ 556] = 36'h0e2f73dd5; pinv_rom[ 557] = 36'h0f33b5f88; pinv_rom[ 558] = 36'h0aa938e7a; pinv_rom[ 559] = 36'h01a3fb7a8;
        pinv_rom[ 560] = 36'hf6b73d0c9; pinv_rom[ 561] = 36'hecb1fd7f8; pinv_rom[ 562] = 36'he5b5fd194; pinv_rom[ 563] = 36'he2bdbc53e;
        pinv_rom[ 564] = 36'he3927badb; pinv_rom[ 565] = 36'he7113b84c; pinv_rom[ 566] = 36'heba1bc021; pinv_rom[ 567] = 36'hefb37d17f;
        pinv_rom[ 568] = 36'hf222fe8dc; pinv_rom[ 569] = 36'hf273c0159; pinv_rom[ 570] = 36'hf0d601638; pinv_rom[ 571] = 36'hee01c240f;
        pinv_rom[ 572] = 36'heaf442989; pinv_rom[ 573] = 36'he8a6c2778; pinv_rom[ 574] = 36'he7cc4206e; pinv_rom[ 575] = 36'he8ad417e3;
        pinv_rom[ 576] = 36'heb1c81144; pinv_rom[ 577] = 36'hee8ec0f1c; pinv_rom[ 578] = 36'hf24401286; pinv_rom[ 579] = 36'hf57c01b09;
        pinv_rom[ 580] = 36'hf7a4426d9; pinv_rom[ 581] = 36'hf87943365; pinv_rom[ 582] = 36'hf81003e05; pinv_rom[ 583] = 36'hf6cac44a8;
        pinv_rom[ 584] = 36'hf53b84647; pinv_rom[ 585] = 36'hf3fd84319; pinv_rom[ 586] = 36'hf38e03c6f; pinv_rom[ 587] = 36'hf43103457;
        pinv_rom[ 588] = 36'hf5e3c2d0d; pinv_rom[ 589] = 36'hf86042878; pinv_rom[ 590] = 36'hfb33027b5; pinv_rom[ 591] = 36'hfdd802adf;
        pinv_rom[ 592] = 36'hffdb43117; pinv_rom[ 593] = 36'h00f4438c8; pinv_rom[ 594] = 36'h01134400b; pinv_rom[ 595] = 36'h006504525;
        pinv_rom[ 596] = 36'hff43846e9; pinv_rom[ 597] = 36'hfe1f844fd; pinv_rom[ 598] = 36'hfd64c3fe8; pinv_rom[ 599] = 36'hfd60c38e7;
        pinv_rom[ 600] = 36'hfe31c319c; pinv_rom[ 601] = 36'hffc142ba9; pinv_rom[ 602] = 36'h01ca4284e; pinv_rom[ 603] = 36'h03ed0281f;
        pinv_rom[ 604] = 36'h05c442ae9; pinv_rom[ 605] = 36'h06fec2fc3; pinv_rom[ 606] = 36'h07714354a; pinv_rom[ 607] = 36'h071f839f9;
        pinv_rom[ 608] = 36'h063a83c84; pinv_rom[ 609] = 36'h051303c28; pinv_rom[ 610] = 36'h0406c38ce; pinv_rom[ 611] = 36'h036a43314;
        pinv_rom[ 612] = 36'h037442c1f; pinv_rom[ 613] = 36'h043282555; pinv_rom[ 614] = 36'h058742008; pinv_rom[ 615] = 36'h073181d26;
        pinv_rom[ 616] = 36'h08dc41d05; pinv_rom[ 617] = 36'h0a3381f53; pinv_rom[ 618] = 36'h0af7c2329; pinv_rom[ 619] = 36'h0b0c42745;
        pinv_rom[ 620] = 36'h0a7dc2a5b; pinv_rom[ 621] = 36'h097e82b5b; pinv_rom[ 622] = 36'h085a029ba; pinv_rom[ 623] = 36'h076382587;
        pinv_rom[ 624] = 36'h06e141f6d; pinv_rom[ 625] = 36'h06fe01888; pinv_rom[ 626] = 36'h07bdc121d; pinv_rom[ 627] = 36'h08fd40d54;
        pinv_rom[ 628] = 36'h0a7c00aee; pinv_rom[ 629] = 36'h0be9c0b1b; pinv_rom[ 630] = 36'h0cfa80d71; pinv_rom[ 631] = 36'h0d78410ff;
        pinv_rom[ 632] = 36'h0d4f0148f; pinv_rom[ 633] = 36'h0c92416e8; pinv_rom[ 634] = 36'h0b7881719; pinv_rom[ 635] = 36'h0a4d414b6;
        pinv_rom[ 636] = 36'h096180fea; pinv_rom[ 637] = 36'h08f700978; pinv_rom[ 638] = 36'h093280285; pinv_rom[ 639] = 36'h0a117fc5d;
        pinv_rom[ 640] = 36'h0b6aff823; pinv_rom[ 641] = 36'h0cf97f68d; pinv_rom[ 642] = 36'h0e68bf7bf; pinv_rom[ 643] = 36'h0f6a7fb3a;
        // CP tap n=7
        pinv_rom[ 644] = 36'hd6c82b333; pinv_rom[ 645] = 36'hf1713d294; pinv_rom[ 646] = 36'hf307077ee; pinv_rom[ 647] = 36'hec6a8b761;
        pinv_rom[ 648] = 36'he7d40b259; pinv_rom[ 649] = 36'he99508baa; pinv_rom[ 650] = 36'hf1a405f7e; pinv_rom[ 651] = 36'hfd74c3f6b;
        pinv_rom[ 652] = 36'h09ae43219; pinv_rom[ 653] = 36'h137303572; pinv_rom[ 654] = 36'h191e04231; pinv_rom[ 655] = 36'h1a7204f92;
        pinv_rom[ 656] = 36'h185dc5657; pinv_rom[ 657] = 36'h147c85297; pinv_rom[ 658] = 36'h108784432; pinv_rom[ 659] = 36'h0ddb02e33;
        pinv_rom[ 660] = 36'h0d2cc156c; pinv_rom[ 661] = 36'h0e7abfee6; pinv_rom[ 662] = 36'h11293ee82; pinv_rom[ 663] = 36'h14483e61e;
        pinv_rom[ 664] = 36'h16dcfe560; pinv_rom[ 665] = 36'h1827bea18; pinv_rom[ 666] = 36'h17cebf10b; pinv_rom[ 667] = 36'h15e8ff6e4;
        pinv_rom[ 668] = 36'h12ed7f90b; pinv_rom[ 669] = 36'h0f8a7f63b; pinv_rom[ 670] = 36'h0c74feea8; pinv_rom[ 671] = 36'h0a3afe3ca;
        pinv_rom[ 672] = 36'h0925bd7de; pinv_rom[ 673] = 36'h092e3cd46; pinv_rom[ 674] = 36'h0a067c5ea; pinv_rom[ 675] = 36'h0b347c2ce;
        pinv_rom[ 676] = 36'h0c32fc3e6; pinv_rom[ 677] = 36'h0c93bc82d; pinv_rom[ 678] = 36'h0c17fcdf8; pinv_rom[ 679] = 36'h0abbfd36d;
        pinv_rom[ 680] = 36'h08b37d6f2; pinv_rom[ 681] = 36'h06593d78f; pinv_rom[ 682] = 36'h04163d516; pinv_rom[ 683] = 36'h02483d026;
        pinv_rom[ 684] = 36'h012c7c9f1; pinv_rom[ 685] = 36'h00d2bc3eb; pinv_rom[ 686] = 36'h011dfbf6e; pinv_rom[ 687] = 36'h01ccbbd6a;
        pinv_rom[ 688] = 36'h028b7be33; pinv_rom[ 689] = 36'h03097c179; pinv_rom[ 690] = 36'h030abc660; pinv_rom[ 691] = 36'h02747cbbf;
        pinv_rom[ 692] = 36'h01523d069; pinv_rom[ 693] = 36'hffd07d370; pinv_rom[ 694] = 36'hfe2fbd459; pinv_rom[ 695] = 36'hfcb57d333;
        pinv_rom[ 696] = 36'hfb9bfd08c; pinv_rom[ 697] = 36'hfb043cd44; pinv_rom[ 698] = 36'hfaf0fca5e; pinv_rom[ 699] = 36'hfb467c8ba;
        pinv_rom[ 700] = 36'hfbd37c8ea; pinv_rom[ 701] = 36'hfc5bfcb0f; pinv_rom[ 702] = 36'hfca8bced8; pinv_rom[ 703] = 36'hfc927d39c;
        pinv_rom[ 704] = 36'hfc0b3d87d; pinv_rom[ 705] = 36'hfb1efdca5; pinv_rom[ 706] = 36'hf9f17df6d; pinv_rom[ 707] = 36'hf8b43e088;
        pinv_rom[ 708] = 36'hf79b3e00a; pinv_rom[ 709] = 36'hf6d0bde65; pinv_rom[ 710] = 36'hf66d3dc4a; pinv_rom[ 711] = 36'hf6713da7c;
        pinv_rom[ 712] = 36'hf6c6bd9ab; pinv_rom[ 713] = 36'hf7477da43; pinv_rom[ 714] = 36'hf7c4fdc5e; pinv_rom[ 715] = 36'hf813bdfbf;
        pinv_rom[ 716] = 36'hf814be3df; pinv_rom[ 717] = 36'hf7bcfe810; pinv_rom[ 718] = 36'hf715beba6; pinv_rom[ 719] = 36'hf63bbee1a;
        pinv_rom[ 720] = 36'hf557bef2c; pinv_rom[ 721] = 36'hf4947eeed; pinv_rom[ 722] = 36'hf415fedbb; pinv_rom[ 723] = 36'hf3f13ec2d;
        pinv_rom[ 724] = 36'hf427beaef; pinv_rom[ 725] = 36'hf4a6bea9d; pinv_rom[ 726] = 36'hf54bfeb9e; pinv_rom[ 727] = 36'hf5ecbee10;
        pinv_rom[ 728] = 36'hf65f3f1c1; pinv_rom[ 729] = 36'hf6847f638; pinv_rom[ 730] = 36'hf64dffad0; pinv_rom[ 731] = 36'hf5c13fed9;
        pinv_rom[ 732] = 36'hf4f7001c4; pinv_rom[ 733] = 36'hf41640338; pinv_rom[ 734] = 36'hf34b0032e; pinv_rom[ 735] = 36'hf2be001ee;
        // CP tap n=8
        pinv_rom[ 736] = 36'h0c5b55b02; pinv_rom[ 737] = 36'h081982b39; pinv_rom[ 738] = 36'h1350b9434; pinv_rom[ 739] = 36'h1e3236a6d;
        pinv_rom[ 740] = 36'h2147f7db3; pinv_rom[ 741] = 36'h1b78ba538; pinv_rom[ 742] = 36'h0f86fc5d9; pinv_rom[ 743] = 36'h01aebd349;
        pinv_rom[ 744] = 36'hf5cbbcd7d; pinv_rom[ 745] = 36'hee433bc0e; pinv_rom[ 746] = 36'hebaeba940; pinv_rom[ 747] = 36'hed1f79de1;
        pinv_rom[ 748] = 36'hf0be39ed0; pinv_rom[ 749] = 36'hf4863ac45; pinv_rom[ 750] = 36'hf6e07c2a2; pinv_rom[ 751] = 36'hf701bdc2a;
        pinv_rom[ 752] = 36'hf4fc3f304; pinv_rom[ 753] = 36'hf192c02e1; pinv_rom[ 754] = 36'hede3809f5; pinv_rom[ 755] = 36'heb0640917;
        pinv_rom[ 756] = 36'he9bf00323; pinv_rom[ 757] = 36'hea513fbee; pinv_rom[ 758] = 36'hec7aff715; pinv_rom[ 759] = 36'hef97ff70f;
        pinv_rom[ 760] = 36'hf2d73fca3; pinv_rom[ 761] = 36'hf577806e5; pinv_rom[ 762] = 36'hf6f9813a6; pinv_rom[ 763] = 36'hf7384202d;
        pinv_rom[ 764] = 36'hf66a82a00; pinv_rom[ 765] = 36'hf50a02f81; pinv_rom[ 766] = 36'hf3ad0304d; pinv_rom[ 767] = 36'hf2db42d34;
        pinv_rom[ 768] = 36'hf2ec427ea; pinv_rom[ 769] = 36'hf3f482280; pinv_rom[ 770] = 36'hf5c5c1ed5; pinv_rom[ 771] = 36'hf80001e1f;
        pinv_rom[ 772] = 36'hfa2fc20a8; pinv_rom[ 773] = 36'hfbebc25ce; pinv_rom[ 774] = 36'hfcf042c43; pinv_rom[ 775] = 36'hfd2dc326f;
        pinv_rom[ 776] = 36'hfcc7c36de; pinv_rom[ 777] = 36'hfc0a0389f; pinv_rom[ 778] = 36'hfb500377a; pinv_rom[ 779] = 36'hfaee433ee;
        pinv_rom[ 780] = 36'hfb1cc2f0a; pinv_rom[ 781] = 36'hfbea02a1a; pinv_rom[ 782] = 36'hfd3b02655; pinv_rom[ 783] = 36'hfed402489;
        pinv_rom[ 784] = 36'h006b024f4; pinv_rom[ 785] = 36'h01b98273d; pinv_rom[ 786] = 36'h029042a91; pinv_rom[ 787] = 36'h02dfc2de4;
        pinv_rom[ 788] = 36'h02bbc303b; pinv_rom[ 789] = 36'h0253830e3; pinv_rom[ 790] = 36'h01e382fa4; pinv_rom[ 791] = 36'h01a602cc3;
        pinv_rom[ 792] = 36'h01c4828e9; pinv_rom[ 793] = 36'h024d024f6; pinv_rom[ 794] = 36'h0330821c2; pinv_rom[ 795] = 36'h044901fe9;
        pinv_rom[ 796] = 36'h0562c1fa2; pinv_rom[ 797] = 36'h064b820bb; pinv_rom[ 798] = 36'h06de822a9; pinv_rom[ 799] = 36'h070dc24ad;
        pinv_rom[ 800] = 36'h06e38260b; pinv_rom[ 801] = 36'h067fc2637; pinv_rom[ 802] = 36'h060e824f5; pinv_rom[ 803] = 36'h05bc02269;
        pinv_rom[ 804] = 36'h05a9c1f05; pinv_rom[ 805] = 36'h05e641b6b; pinv_rom[ 806] = 36'h066ac183f; pinv_rom[ 807] = 36'h071dc15ff;
        pinv_rom[ 808] = 36'h07da014e4; pinv_rom[ 809] = 36'h0879414d8; pinv_rom[ 810] = 36'h08de0157b; pinv_rom[ 811] = 36'h08fac1644;
        pinv_rom[ 812] = 36'h08d4c16a2; pinv_rom[ 813] = 36'h088241625; pinv_rom[ 814] = 36'h08240149a; pinv_rom[ 815] = 36'h07dc41211;
        pinv_rom[ 816] = 36'h07c600ede; pinv_rom[ 817] = 36'h07eec0b7d; pinv_rom[ 818] = 36'h08530086f; pinv_rom[ 819] = 36'h08df8061c;
        pinv_rom[ 820] = 36'h0978804ba; pinv_rom[ 821] = 36'h09ff4043f; pinv_rom[ 822] = 36'h0a5bc0466; pinv_rom[ 823] = 36'h0a82004ca;
        pinv_rom[ 824] = 36'h0a74404fc; pinv_rom[ 825] = 36'h0a42804a6; pinv_rom[ 826] = 36'h0a04803a2; pinv_rom[ 827] = 36'h09d300200;
        // CP tap n=9
        pinv_rom[ 828] = 36'h17482c97c; pinv_rom[ 829] = 36'hffc5fe4ee; pinv_rom[ 830] = 36'he6be854c3; pinv_rom[ 831] = 36'hd8a545cb9;
        pinv_rom[ 832] = 36'hd874c3987; pinv_rom[ 833] = 36'he30681626; pinv_rom[ 834] = 36'hf27d0089d; pinv_rom[ 835] = 36'h010d8149c;
        pinv_rom[ 836] = 36'h0ac6c318b; pinv_rom[ 837] = 36'h0e40851ae; pinv_rom[ 838] = 36'h0c5e4685d; pinv_rom[ 839] = 36'h077c06e0f;
        pinv_rom[ 840] = 36'h0261461ce; pinv_rom[ 841] = 36'hff5384859; pinv_rom[ 842] = 36'hff7ec29c8; pinv_rom[ 843] = 36'h02ce00e95;
        pinv_rom[ 844] = 36'h0824ffd1a; pinv_rom[ 845] = 36'h0ddaff7ff; pinv_rom[ 846] = 36'h124ebfdfc; pinv_rom[ 847] = 36'h145d40ab4;
        pinv_rom[ 848] = 36'h13ab41856; pinv_rom[ 849] = 36'h10a8c216f; pinv_rom[ 850] = 36'h0c5ec2269; pinv_rom[ 851] = 36'h081741a60;
        pinv_rom[ 852] = 36'h04fcc0b21; pinv_rom[ 853] = 36'h03ca7f86f; pinv_rom[ 854] = 36'h04a2be6cf; pinv_rom[ 855] = 36'h0713bda3e;
        pinv_rom[ 856] = 36'h0a407d524; pinv_rom[ 857] = 36'h0d257d7ca; pinv_rom[ 858] = 36'h0ee17e06d; pinv_rom[ 859] = 36'h0eef3ebd7;
        pinv_rom[ 860] = 36'h0d43ff651; pinv_rom[ 861] = 36'h0a4a3fca7; pinv_rom[ 862] = 36'h06bfbfcfb; pinv_rom[ 863] = 36'h037dbf72a;
        pinv_rom[ 864] = 36'h013f3ecbe; pinv_rom[ 865] = 36'h00713e070; pinv_rom[ 866] = 36'h011a7d561; pinv_rom[ 867] = 36'h02debce41;
        pinv_rom[ 868] = 36'h051b3cca5; pinv_rom[ 869] = 36'h0714fd0a3; pinv_rom[ 870] = 36'h08293d8e3; pinv_rom[ 871] = 36'h07f77e301;
        pinv_rom[ 872] = 36'h06783ec38; pinv_rom[ 873] = 36'h03fa3f21a; pinv_rom[ 874] = 36'h010cbf32f; pinv_rom[ 875] = 36'hfe577ef47;
        pinv_rom[ 876] = 36'hfc6fbe781; pinv_rom[ 877] = 36'hfbb2fddf3; pinv_rom[ 878] = 36'hfc307d519; pinv_rom[ 879] = 36'hfda83cf37;
        pinv_rom[ 880] = 36'hff9d7cdbf; pinv_rom[ 881] = 36'h01783d100; pinv_rom[ 882] = 36'h02ac3d818; pinv_rom[ 883] = 36'h02dbfe136;
        pinv_rom[ 884] = 36'h01ef3ea15; pinv_rom[ 885] = 36'h00173f093; pinv_rom[ 886] = 36'hfdc07f339; pinv_rom[ 887] = 36'hfb753f195;
        pinv_rom[ 888] = 36'hf9babec51; pinv_rom[ 889] = 36'hf8eefe502; pinv_rom[ 890] = 36'hf932fddbc; pinv_rom[ 891] = 36'hfa61fd889;
        pinv_rom[ 892] = 36'hfc1d7d6e8; pinv_rom[ 893] = 36'hfde4bd96e; pinv_rom[ 894] = 36'hff367dfa3; pinv_rom[ 895] = 36'hffb0fe825;
        pinv_rom[ 896] = 36'hff297f104; pinv_rom[ 897] = 36'hfdb6ff83e; pinv_rom[ 898] = 36'hfbab3fc43; pinv_rom[ 899] = 36'hf97cffc52;
        pinv_rom[ 900] = 36'hf7ab7f8a8; pinv_rom[ 901] = 36'hf69cff270; pinv_rom[ 902] = 36'hf6873eb71; pinv_rom[ 903] = 36'hf761be59f;
        pinv_rom[ 904] = 36'hf8e97e29b; pinv_rom[ 905] = 36'hfab1be350; pinv_rom[ 906] = 36'hfc3ffe7b7; pinv_rom[ 907] = 36'hfd29feee0;
        pinv_rom[ 908] = 36'hfd30bf72d; pinv_rom[ 909] = 36'hfc4f3febb; pinv_rom[ 910] = 36'hfabb403dd; pinv_rom[ 911] = 36'hf8d800586;
        pinv_rom[ 912] = 36'hf71b8038b; pinv_rom[ 913] = 36'hf5f33feaa; pinv_rom[ 914] = 36'hf5a5bf85d; pinv_rom[ 915] = 36'hf6447f277;
        pinv_rom[ 916] = 36'hf7a57eeb4; pinv_rom[ 917] = 36'hf96ebee42; pinv_rom[ 918] = 36'hfb2c7f17f; pinv_rom[ 919] = 36'hfc6e3f7db;
        // CP tap n=10
        pinv_rom[ 920] = 36'hc6830e481; pinv_rom[ 921] = 36'hf93afffc1; pinv_rom[ 922] = 36'h1df47c8ea; pinv_rom[ 923] = 36'h2d49be840;
        pinv_rom[ 924] = 36'h299701990; pinv_rom[ 925] = 36'h1a72c3442; pinv_rom[ 926] = 36'h0890c2aad; pinv_rom[ 927] = 36'hfad08037d;
        pinv_rom[ 928] = 36'hf4bb3d03f; pinv_rom[ 929] = 36'hf65f7a424; pinv_rom[ 930] = 36'hfd3238d0d; pinv_rom[ 931] = 36'h0570f9009;
        pinv_rom[ 932] = 36'h0b8e7a949; pinv_rom[ 933] = 36'h0d41bceb4; pinv_rom[ 934] = 36'h0a02bf3e4; pinv_rom[ 935] = 36'h02f140e24;
        pinv_rom[ 936] = 36'hfa4601757; pinv_rom[ 937] = 36'hf285c0f24; pinv_rom[ 938] = 36'hedbdbfa65; pinv_rom[ 939] = 36'hecf67e129;
        pinv_rom[ 940] = 36'hf003bcc1b; pinv_rom[ 941] = 36'hf5aa7c1f6; pinv_rom[ 942] = 36'hfc117c5d2; pinv_rom[ 943] = 36'h01507d695;
        pinv_rom[ 944] = 36'h03f73ef8f; pinv_rom[ 945] = 36'h036900a0c; pinv_rom[ 946] = 36'hfff881f47; pinv_rom[ 947] = 36'hfac002a42;
        pinv_rom[ 948] = 36'hf54902901; pinv_rom[ 949] = 36'hf11c41ce4; pinv_rom[ 950] = 36'hef58c0a19; pinv_rom[ 951] = 36'hf06cff659;
        pinv_rom[ 952] = 36'hf402be754; pinv_rom[ 953] = 36'hf9203e132; pinv_rom[ 954] = 36'hfe703e592; pinv_rom[ 955] = 36'h029eff33a;
        pinv_rom[ 956] = 36'h04b20068e; pinv_rom[ 957] = 36'h044601a98; pinv_rom[ 958] = 36'h019fc2a5b; pinv_rom[ 959] = 36'hfd9543221;
        pinv_rom[ 960] = 36'hf9508305e; pinv_rom[ 961] = 36'hf5ff82603; pinv_rom[ 962] = 36'hf48841628; pinv_rom[ 963] = 36'hf54ec0530;
        pinv_rom[ 964] = 36'hf821bf7a0; pinv_rom[ 965] = 36'hfc4a3f0f8; pinv_rom[ 966] = 36'h00bfbf2da; pinv_rom[ 967] = 36'h046bbfcaa;
        pinv_rom[ 968] = 36'h067180bca; pinv_rom[ 969] = 36'h066501c4f; pinv_rom[ 970] = 36'h0460c2a07; pinv_rom[ 971] = 36'h00fe83185;
        pinv_rom[ 972] = 36'hfd2bc30fd; pinv_rom[ 973] = 36'hf9edc28aa; pinv_rom[ 974] = 36'hf81fc1ab9; pinv_rom[ 975] = 36'hf83c40aac;
        pinv_rom[ 976] = 36'hfa41bfc7d; pinv_rom[ 977] = 36'hfdb4ff398; pinv_rom[ 978] = 36'h01c1bf20a; pinv_rom[ 979] = 36'h0571ff803;
        pinv_rom[ 980] = 36'h07ea003d2; pinv_rom[ 981] = 36'h089fc1260; pinv_rom[ 982] = 36'h077a01ff1; pinv_rom[ 983] = 36'h04d502919;
        pinv_rom[ 984] = 36'h016a82b91; pinv_rom[ 985] = 36'hfe21426c4; pinv_rom[ 986] = 36'hfbd441be9; pinv_rom[ 987] = 36'hfb1b80db3;
        pinv_rom[ 988] = 36'hfc29bffa2; pinv_rom[ 989] = 36'hfebdff51e; pinv_rom[ 990] = 36'h0237bf0a6; pinv_rom[ 991] = 36'h05beff331;
        pinv_rom[ 992] = 36'h0878bfbf6; pinv_rom[ 993] = 36'h09bec08a2; pinv_rom[ 994] = 36'h0947415ef; pinv_rom[ 995] = 36'h073602071;
        pinv_rom[ 996] = 36'h041382572; pinv_rom[ 997] = 36'h00aac2396; pinv_rom[ 998] = 36'hfdd641b34; pinv_rom[ 999] = 36'hfc4b40e39;
        pinv_rom[1000] = 36'hfc6dbffb0; pinv_rom[1001] = 36'hfe36ff304; pinv_rom[1002] = 36'h01393eb24; pinv_rom[1003] = 36'h04bafe9d1;
        pinv_rom[1004] = 36'h07e2fef2f; pinv_rom[1005] = 36'h09ef7f9c0; pinv_rom[1006] = 36'h0a64406c3; pinv_rom[1007] = 36'h0929812de;
        pinv_rom[1008] = 36'h069041af5; pinv_rom[1009] = 36'h033f41cec; pinv_rom[1010] = 36'h000941826; pinv_rom[1011] = 36'hfdba00db2;
        // CP tap n=11
        pinv_rom[1012] = 36'h525578803; pinv_rom[1013] = 36'h0b0081f54; pinv_rom[1014] = 36'hdf61417c0; pinv_rom[1015] = 36'hd130bd464;
        pinv_rom[1016] = 36'hd90179a2d; pinv_rom[1017] = 36'heb9438b34; pinv_rom[1018] = 36'hfe427ab34; pinv_rom[1019] = 36'h09d33e9a1;
        pinv_rom[1020] = 36'h0b9142d93; pinv_rom[1021] = 36'h04dc8604b; pinv_rom[1022] = 36'hf9b907431; pinv_rom[1023] = 36'heefa46769;
        pinv_rom[1024] = 36'he89b0426f; pinv_rom[1025] = 36'he8a7413ee; pinv_rom[1026] = 36'heee6beb83; pinv_rom[1027] = 36'hf93afd50c;
        pinv_rom[1028] = 36'h047abd5b4; pinv_rom[1029] = 36'h0d7b3eb3f; pinv_rom[1030] = 36'h11f7c0d80; pinv_rom[1031] = 36'h112183144;
        pinv_rom[1032] = 36'h0bb604bc2; pinv_rom[1033] = 36'h03aa45595; pinv_rom[1034] = 36'hfb8604c85; pinv_rom[1035] = 36'hf5a8833bb;
        pinv_rom[1036] = 36'hf3a681280; pinv_rom[1037] = 36'hf5eaff201; pinv_rom[1038] = 36'hfbad7dab7; pinv_rom[1039] = 36'h033cfd229;
        pinv_rom[1040] = 36'h0a803d9aa; pinv_rom[1041] = 36'h0f897ee33; pinv_rom[1042] = 36'h11178096e; pinv_rom[1043] = 36'h0ee1c238d;
        pinv_rom[1044] = 36'h099e03561; pinv_rom[1045] = 36'h02c6c3a35; pinv_rom[1046] = 36'hfc30430e8; pinv_rom[1047] = 36'hf78c01c12;
        pinv_rom[1048] = 36'hf5fb80132; pinv_rom[1049] = 36'hf7cafe727; pinv_rom[1050] = 36'hfc667d465; pinv_rom[1051] = 36'h0287fcd52;
        pinv_rom[1052] = 36'h088fbd33d; pinv_rom[1053] = 36'h0cf1be422; pinv_rom[1054] = 36'h0e97ffb4b; pinv_rom[1055] = 36'h0d2441291;
        pinv_rom[1056] = 36'h0904023fa; pinv_rom[1057] = 36'h034d02b31; pinv_rom[1058] = 36'hfd7302693; pinv_rom[1059] = 36'hf8e901781;
        pinv_rom[1060] = 36'hf6c3c01f6; pinv_rom[1061] = 36'hf7783eb71; pinv_rom[1062] = 36'hfac0fd993; pinv_rom[1063] = 36'hffb5fd0b4;
        pinv_rom[1064] = 36'h0508bd2d5; pinv_rom[1065] = 36'h095a7df2f; pinv_rom[1066] = 36'h0b933f275; pinv_rom[1067] = 36'h0b25807b1;
        pinv_rom[1068] = 36'h082fc1985; pinv_rom[1069] = 36'h037082385; pinv_rom[1070] = 36'hfe1542344; pinv_rom[1071] = 36'hf96dc18ec;
        pinv_rom[1072] = 36'hf69980722; pinv_rom[1073] = 36'hf641bf25c; pinv_rom[1074] = 36'hf86ffdfbc; pinv_rom[1075] = 36'hfc90bd3d0;
        pinv_rom[1076] = 36'h0197bd175; pinv_rom[1077] = 36'h06437d929; pinv_rom[1078] = 36'h096d3e8f3; pinv_rom[1079] = 36'h0a4f7fce9;
        pinv_rom[1080] = 36'h08b60102a; pinv_rom[1081] = 36'h050881e0e; pinv_rom[1082] = 36'h002e8234d; pinv_rom[1083] = 36'hfb5701ec4;
        pinv_rom[1084] = 36'hf7acc11b7; pinv_rom[1085] = 36'hf60dfff7a; pinv_rom[1086] = 36'hf6d5fec9f; pinv_rom[1087] = 36'hf9c9fddd1;
        pinv_rom[1088] = 36'hfe273d6b4; pinv_rom[1089] = 36'h02d3fd900; pinv_rom[1090] = 36'h06a57e41b; pinv_rom[1091] = 36'h08a8ff543;
        pinv_rom[1092] = 36'h085e0083c; pinv_rom[1093] = 36'h05d70185b; pinv_rom[1094] = 36'h01b2821ab; pinv_rom[1095] = 36'hfcf4821e5;
        pinv_rom[1096] = 36'hf8c8418fa; pinv_rom[1097] = 36'hf6354091c; pinv_rom[1098] = 36'hf5e07f62f; pinv_rom[1099] = 36'hf7e37e4dc;
        pinv_rom[1100] = 36'hfbc63d96e; pinv_rom[1101] = 36'h009c3d6c5; pinv_rom[1102] = 36'h053d3dda6; pinv_rom[1103] = 36'h088cfec8c;
        // CP tap n=12
        pinv_rom[1104] = 36'ha33180b7a; pinv_rom[1105] = 36'hf44abc6e6; pinv_rom[1106] = 36'h20a68045e; pinv_rom[1107] = 36'h2ba50605e;
        pinv_rom[1108] = 36'h2067c9c0f; pinv_rom[1109] = 36'h0c4b49e85; pinv_rom[1110] = 36'hfa9b86d54; pinv_rom[1111] = 36'hf21f82051;
        pinv_rom[1112] = 36'hf47c7d48d; pinv_rom[1113] = 36'hff1e3a1ad; pinv_rom[1114] = 36'h0d0979393; pinv_rom[1115] = 36'h18e93a8dd;
        pinv_rom[1116] = 36'h1ec5bd588; pinv_rom[1117] = 36'h1d040081b; pinv_rom[1118] = 36'h148e02f91; pinv_rom[1119] = 36'h083bc4033;
        pinv_rom[1120] = 36'hfbc803654; pinv_rom[1121] = 36'hf2a701676; pinv_rom[1122] = 36'hef133eb29; pinv_rom[1123] = 36'hf18b3c17e;
        pinv_rom[1124] = 36'hf8d57a52c; pinv_rom[1125] = 36'h027ab9d6d; pinv_rom[1126] = 36'h0b8a7ab61; pinv_rom[1127] = 36'h11707ca2c;
        pinv_rom[1128] = 36'h129dff0ae; pinv_rom[1129] = 36'h0ee4c1441; pinv_rom[1130] = 36'h076c02b9c; pinv_rom[1131] = 36'hfe4c8313c;
        pinv_rom[1132] = 36'hf5f782496; pinv_rom[1133] = 36'hf08b809fd; pinv_rom[1134] = 36'hef4c7e93b; pinv_rom[1135] = 36'hf258bcb5e;
        pinv_rom[1136] = 36'hf8b07b853; pinv_rom[1137] = 36'h00843b4e1; pinv_rom[1138] = 36'h07b3fc19a; pinv_rom[1139] = 36'h0c5ffdad8;
        pinv_rom[1140] = 36'h0d5e3f9df; pinv_rom[1141] = 36'h0a81816ac; pinv_rom[1142] = 36'h049b82a0f; pinv_rom[1143] = 36'hfd3d02f71;
        pinv_rom[1144] = 36'hf64c025eb; pinv_rom[1145] = 36'hf18641060; pinv_rom[1146] = 36'hf011ff4a4; pinv_rom[1147] = 36'hf2387d9f5;
        pinv_rom[1148] = 36'hf75afc71b; pinv_rom[1149] = 36'hfe1f7c0bf; pinv_rom[1150] = 36'h04ccbc852; pinv_rom[1151] = 36'h09b97dbc0;
        pinv_rom[1152] = 36'h0bb63f614; pinv_rom[1153] = 36'h0a53c10bc; pinv_rom[1154] = 36'h05fc02538; pinv_rom[1155] = 36'hffd082eb0;
        pinv_rom[1156] = 36'hf960c2b1e; pinv_rom[1157] = 36'hf44481bbb; pinv_rom[1158] = 36'hf1b7404a3; pinv_rom[1159] = 36'hf24d7ebbf;
        pinv_rom[1160] = 36'hf5d2fd74e; pinv_rom[1161] = 36'hfb5b7cc54; pinv_rom[1162] = 36'h0180fcd6a; pinv_rom[1163] = 36'h06bcbda26;
        pinv_rom[1164] = 36'h09c87ef41; pinv_rom[1165] = 36'h09ec80772; pinv_rom[1166] = 36'h072a81cbf; pinv_rom[1167] = 36'h023b029fc;
        pinv_rom[1168] = 36'hfc5d02c04; pinv_rom[1169] = 36'hf7060227f; pinv_rom[1170] = 36'hf38700fe9; pinv_rom[1171] = 36'hf2b9ff8f0;
        pinv_rom[1172] = 36'hf4cd3e34a; pinv_rom[1173] = 36'hf93bfd450; pinv_rom[1174] = 36'hfeedbcfad; pinv_rom[1175] = 36'h047dfd680;
        pinv_rom[1176] = 36'h08923e71d; pinv_rom[1177] = 36'h0a2effd76; pinv_rom[1178] = 36'h08f281421; pinv_rom[1179] = 36'h052e425a5;
        pinv_rom[1180] = 36'hffcec2dd4; pinv_rom[1181] = 36'hfa23c2ac5; pinv_rom[1182] = 36'hf58d41d4e; pinv_rom[1183] = 36'hf326408c6;
        pinv_rom[1184] = 36'hf380ff23a; pinv_rom[1185] = 36'hf6837df2a; pinv_rom[1186] = 36'hfb6fbd43c; pinv_rom[1187] = 36'h0110fd417;
        pinv_rom[1188] = 36'h06073dec2; pinv_rom[1189] = 36'h091cff1a6; pinv_rom[1190] = 36'h09910082e; pinv_rom[1191] = 36'h074601ce4;
        pinv_rom[1192] = 36'h02c802ac0; pinv_rom[1193] = 36'hfd2bc2e66; pinv_rom[1194] = 36'hf7cac26ee; pinv_rom[1195] = 36'hf3f10161f;
        // CP tap n=13
        pinv_rom[1196] = 36'h585b84883; pinv_rom[1197] = 36'h09764468b; pinv_rom[1198] = 36'he220fe69b; pinv_rom[1199] = 36'hdb73f8224;
        pinv_rom[1200] = 36'he89e74ca1; pinv_rom[1201] = 36'hfc0cf5520; pinv_rom[1202] = 36'h0b2938f3f; pinv_rom[1203] = 36'h1048fdfd8;
        pinv_rom[1204] = 36'h0ad642997; pinv_rom[1205] = 36'hfe20856a9; pinv_rom[1206] = 36'hef6a85de2; pinv_rom[1207] = 36'he3e684336;
        pinv_rom[1208] = 36'hdf1ec145d; pinv_rom[1209] = 36'he223fe351; pinv_rom[1210] = 36'heb8ffc07c; pinv_rom[1211] = 36'hf83a7b632;
        pinv_rom[1212] = 36'h0452fc673; pinv_rom[1213] = 36'h0c85feb46; pinv_rom[1214] = 36'h0edf8192b; pinv_rom[1215] = 36'h0b36842da;
        pinv_rom[1216] = 36'h030f05d12; pinv_rom[1217] = 36'hf91086186; pinv_rom[1218] = 36'hf03685039; pinv_rom[1219] = 36'heafd82f08;
        pinv_rom[1220] = 36'heac2007bb; pinv_rom[1221] = 36'hef75fe52f; pinv_rom[1222] = 36'hf7ba7d065; pinv_rom[1223] = 36'h014f7ce46;
        pinv_rom[1224] = 36'h09b67de91; pinv_rom[1225] = 36'h0edc7fc37; pinv_rom[1226] = 36'h0f9cc1ee7; pinv_rom[1227] = 36'h0c01c3d59;
        pinv_rom[1228] = 36'h053404fc1; pinv_rom[1229] = 36'hfd21c51b9; pinv_rom[1230] = 36'hf5f78433b; pinv_rom[1231] = 36'hf19182879;
        pinv_rom[1232] = 36'hf10480899; pinv_rom[1233] = 36'hf4613ebd2; pinv_rom[1234] = 36'hfab7fd949; pinv_rom[1235] = 36'h025f3d550;
        pinv_rom[1236] = 36'h0965be06a; pinv_rom[1237] = 36'h0e0f7f748; pinv_rom[1238] = 36'h0f45013bc; pinv_rom[1239] = 36'h0cd4c2e5c;
        pinv_rom[1240] = 36'h0776c4062; pinv_rom[1241] = 36'h009a8455b; pinv_rom[1242] = 36'hfa05c3c2d; pinv_rom[1243] = 36'hf5624274e;
        pinv_rom[1244] = 36'hf3d5c0c0c; pinv_rom[1245] = 36'hf5ba7f134; pinv_rom[1246] = 36'hfa8f7dd54; pinv_rom[1247] = 36'h011bfd525;
        pinv_rom[1248] = 36'h07bffda6a; pinv_rom[1249] = 36'h0cdc7eb90; pinv_rom[1250] = 36'h0f3980421; pinv_rom[1251] = 36'h0e5041de8;
        pinv_rom[1252] = 36'h0a6843280; pinv_rom[1253] = 36'h0482c3cde; pinv_rom[1254] = 36'hfe19c3a8e; pinv_rom[1255] = 36'hf8c082c37;
        pinv_rom[1256] = 36'hf5c20156e; pinv_rom[1257] = 36'hf5d27fbc5; pinv_rom[1258] = 36'hf8e43e56d; pinv_rom[1259] = 36'hfe2f7d7b1;
        pinv_rom[1260] = 36'h0464fd5b3; pinv_rom[1261] = 36'h0a01bdfaf; pinv_rom[1262] = 36'h0dac7f2f9; pinv_rom[1263] = 36'h0e8980aae;
        pinv_rom[1264] = 36'h0c6e820e6; pinv_rom[1265] = 36'h07ea0302a; pinv_rom[1266] = 36'h021ec34c6; pinv_rom[1267] = 36'hfc7bc2da6;
        pinv_rom[1268] = 36'hf86201c94; pinv_rom[1269] = 36'hf6cfc05c3; pinv_rom[1270] = 36'hf8233eec1; pinv_rom[1271] = 36'hfc047dd1f;
        pinv_rom[1272] = 36'h017d3d513; pinv_rom[1273] = 36'h07353d877; pinv_rom[1274] = 36'h0bc63e659; pinv_rom[1275] = 36'h0e12ffb38;
        pinv_rom[1276] = 36'h0d8c411e1; pinv_rom[1277] = 36'h0a54824b1; pinv_rom[1278] = 36'h053482ef6; pinv_rom[1279] = 36'hff6d42e10;
        pinv_rom[1280] = 36'hfa6902215; pinv_rom[1281] = 36'hf76440dc9; pinv_rom[1282] = 36'hf720ff5fb; pinv_rom[1283] = 36'hf9b7be054;
        pinv_rom[1284] = 36'hfe917d204; pinv_rom[1285] = 36'h048bbce7d; pinv_rom[1286] = 36'h0a3dbd6a0; pinv_rom[1287] = 36'h0e4e7e88a;
        // CP tap n=14
        pinv_rom[1288] = 36'hb76d38a75; pinv_rom[1289] = 36'hfa42bba9c; pinv_rom[1290] = 36'h18b2424f3; pinv_rom[1291] = 36'h1b24481b0;
        pinv_rom[1292] = 36'h0df84ab4d; pinv_rom[1293] = 36'hfd3d89b59; pinv_rom[1294] = 36'hf1bdc617a; pinv_rom[1295] = 36'hefa7c17ea;
        pinv_rom[1296] = 36'hf6b73d8a8; pinv_rom[1297] = 36'h0375fb59e; pinv_rom[1298] = 36'h11077b4e0; pinv_rom[1299] = 36'h1aebfd106;
        pinv_rom[1300] = 36'h1e51bfca5; pinv_rom[1301] = 36'h1aac42770; pinv_rom[1302] = 36'h11954434f; pinv_rom[1303] = 36'h0613c4820;
        pinv_rom[1304] = 36'hfb98c3559; pinv_rom[1305] = 36'hf4fec1161; pinv_rom[1306] = 36'hf3cbbe715; pinv_rom[1307] = 36'hf7e4fc265;
        pinv_rom[1308] = 36'hffb97acef; pinv_rom[1309] = 36'h08cbfab93; pinv_rom[1310] = 36'h106ffbd74; pinv_rom[1311] = 36'h1484bdc99;
        pinv_rom[1312] = 36'h13fcfffd4; pinv_rom[1313] = 36'h0f1541d64; pinv_rom[1314] = 36'h073142d87; pinv_rom[1315] = 36'hfe6ec2c69;
        pinv_rom[1316] = 36'hf70dc1aea; pinv_rom[1317] = 36'hf2dbffe29; pinv_rom[1318] = 36'hf2c0bddfc; pinv_rom[1319] = 36'hf68efc2d0;
        pinv_rom[1320] = 36'hfd1a7b37a; pinv_rom[1321] = 36'h0490fb38b; pinv_rom[1322] = 36'h0af57c28b; pinv_rom[1323] = 36'h0ea2bdc40;
        pinv_rom[1324] = 36'h0eb2ff9e3; pinv_rom[1325] = 36'h0b30813eb; pinv_rom[1326] = 36'h050c823f7; pinv_rom[1327] = 36'hfdd942659;
        pinv_rom[1328] = 36'hf76101aed; pinv_rom[1329] = 36'hf33200502; pinv_rom[1330] = 36'hf23dfea6b; pinv_rom[1331] = 36'hf4a1fd1fc;
        pinv_rom[1332] = 36'hf9a6fc1cd; pinv_rom[1333] = 36'hfff3bbdc4; pinv_rom[1334] = 36'h05e77c6a9; pinv_rom[1335] = 36'h0a027da0d;
        pinv_rom[1336] = 36'h0b433f2f6; pinv_rom[1337] = 36'h0962c0b2e; pinv_rom[1338] = 36'h04e281cca; pinv_rom[1339] = 36'hfee6c23a4;
        pinv_rom[1340] = 36'hf8ebc1e50; pinv_rom[1341] = 36'hf466c0e6a; pinv_rom[1342] = 36'hf26abf820; pinv_rom[1343] = 36'hf3663e121;
        pinv_rom[1344] = 36'hf70c3cf31; pinv_rom[1345] = 36'hfc697c6bf; pinv_rom[1346] = 36'h0222fc9d9; pinv_rom[1347] = 36'h06cb7d7b1;
        pinv_rom[1348] = 36'h093d7ecde; pinv_rom[1349] = 36'h08e100434; pinv_rom[1350] = 36'h05cf81812; pinv_rom[1351] = 36'h00ca423bc;
        pinv_rom[1352] = 36'hfb0ac247f; pinv_rom[1353] = 36'hf5f441a55; pinv_rom[1354] = 36'hf2bec07de; pinv_rom[1355] = 36'hf22b3f1b5;
        pinv_rom[1356] = 36'hf455bdd50; pinv_rom[1357] = 36'hf8b1bcfac; pinv_rom[1358] = 36'hfe2bbcc1c; pinv_rom[1359] = 36'h036e3d37f;
        pinv_rom[1360] = 36'h0733fe40f; pinv_rom[1361] = 36'h08953f9d4; pinv_rom[1362] = 36'h074000f9f; pinv_rom[1363] = 36'h038a02047;
        pinv_rom[1364] = 36'hfe5a827ed; pinv_rom[1365] = 36'hf8f2024e2; pinv_rom[1366] = 36'hf49d0180c; pinv_rom[1367] = 36'hf262c04ac;
        pinv_rom[1368] = 36'hf2c7bef92; pinv_rom[1369] = 36'hf5ad3ddf1; pinv_rom[1370] = 36'hfa5afd421; pinv_rom[1371] = 36'hffaabd491;
        pinv_rom[1372] = 36'h044ffdf35; pinv_rom[1373] = 36'h0727ff18a; pinv_rom[1374] = 36'h077f40734; pinv_rom[1375] = 36'h053dc1b06;
        pinv_rom[1376] = 36'h00eac2847; pinv_rom[1377] = 36'hfb8d82bcd; pinv_rom[1378] = 36'hf66d024c6; pinv_rom[1379] = 36'hf2c3014e7;
        // CP tap n=15
        pinv_rom[1380] = 36'h337587afc; pinv_rom[1381] = 36'h022ac388e; pinv_rom[1382] = 36'heddcfd933; pinv_rom[1383] = 36'hee89f8fe8;
        pinv_rom[1384] = 36'hf9e9f7483; pinv_rom[1385] = 36'h069b38760; pinv_rom[1386] = 36'h0e327b924; pinv_rom[1387] = 36'h0e083f3e2;
        pinv_rom[1388] = 36'h06e302359; pinv_rom[1389] = 36'hfbdb03a9d; pinv_rom[1390] = 36'hf0e4c3673; pinv_rom[1391] = 36'he97201c86;
        pinv_rom[1392] = 36'he77dff84b; pinv_rom[1393] = 36'heb2a3d6d9; pinv_rom[1394] = 36'hf2f17c2ef; pinv_rom[1395] = 36'hfc46fc232;
        pinv_rom[1396] = 36'h04687d424; pinv_rom[1397] = 36'h09293f2ed; pinv_rom[1398] = 36'h097c0157c; pinv_rom[1399] = 36'h05a44324d;
        pinv_rom[1400] = 36'hff064420a; pinv_rom[1401] = 36'hf7b18415e; pinv_rom[1402] = 36'hf1c683191; pinv_rom[1403] = 36'heee4017e2;
        pinv_rom[1404] = 36'hefc23fbe2; pinv_rom[1405] = 36'hf40f3e554; pinv_rom[1406] = 36'hfa947da23; pinv_rom[1407] = 36'h0193bdcf1;
        pinv_rom[1408] = 36'h07417ec93; pinv_rom[1409] = 36'h0a3c8048f; pinv_rom[1410] = 36'h09e4c1e6c; pinv_rom[1411] = 36'h067a4336f;
        pinv_rom[1412] = 36'h0103c3e58; pinv_rom[1413] = 36'hfb04c3ca4; pinv_rom[1414] = 36'hf61682f1d; pinv_rom[1415] = 36'hf37f01980;
        pinv_rom[1416] = 36'hf3e300177; pinv_rom[1417] = 36'hf721fed1c; pinv_rom[1418] = 36'hfc64be170; pinv_rom[1419] = 36'h0257fe124;
        pinv_rom[1420] = 36'h0785fec00; pinv_rom[1421] = 36'h0ab23ff09; pinv_rom[1422] = 36'h0b278154d; pinv_rom[1423] = 36'h08e08292f;
        pinv_rom[1424] = 36'h0483435c9; pinv_rom[1425] = 36'hff358381c; pinv_rom[1426] = 36'hfa5082fbe; pinv_rom[1427] = 36'hf70c41ee8;
        pinv_rom[1428] = 36'hf632c09d4; pinv_rom[1429] = 36'hf7f33f5af; pinv_rom[1430] = 36'hfbd83e74e; pinv_rom[1431] = 36'h00e9fe204;
        pinv_rom[1432] = 36'h05ebfe6da; pinv_rom[1433] = 36'h09abff45f; pinv_rom[1434] = 36'h0b4c4070e; pinv_rom[1435] = 36'h0a7701a31;
        pinv_rom[1436] = 36'h07710290e; pinv_rom[1437] = 36'h03050300c; pinv_rom[1438] = 36'hfe5142d8b; pinv_rom[1439] = 36'hfa8002241;
        pinv_rom[1440] = 36'hf87e81101; pinv_rom[1441] = 36'hf8c67fe07; pinv_rom[1442] = 36'hfb403ede5; pinv_rom[1443] = 36'hff4cbe46e;
        pinv_rom[1444] = 36'h03ecbe3c6; pinv_rom[1445] = 36'h0800bebe6; pinv_rom[1446] = 36'h0a8effaa5; pinv_rom[1447] = 36'h0afe80c45;
        pinv_rom[1448] = 36'h093d01c60; pinv_rom[1449] = 36'h05bf426f7; pinv_rom[1450] = 36'h016542970; pinv_rom[1451] = 36'hfd430232a;
        pinv_rom[1452] = 36'hfa5c015a8; pinv_rom[1453] = 36'hf9660042b; pinv_rom[1454] = 36'hfa9d7f2e8; pinv_rom[1455] = 36'hfdb5be5ff;
        pinv_rom[1456] = 36'h01eefe07f; pinv_rom[1457] = 36'h0643be3a8; pinv_rom[1458] = 36'h09a77eea0; pinv_rom[1459] = 36'h0b493feaa;
        pinv_rom[1460] = 36'h0ac400fcd; pinv_rom[1461] = 36'h0838c1dcc; pinv_rom[1462] = 36'h04454252a; pinv_rom[1463] = 36'hffde42402;
        pinv_rom[1464] = 36'hfc1641a79; pinv_rom[1465] = 36'hf9d980ab9; pinv_rom[1466] = 36'hf9b7bf86e; pinv_rom[1467] = 36'hfbbf7e7e3;
        pinv_rom[1468] = 36'hff7b7dcff; pinv_rom[1469] = 36'h040e7da56; pinv_rom[1470] = 36'h0866be08c; pinv_rom[1471] = 36'h0b7f7ee2c;
        // CP tap n=16
        pinv_rom[1472] = 36'he10079c2e; pinv_rom[1473] = 36'h002dfd9c8; pinv_rom[1474] = 36'h0b84c20d3; pinv_rom[1475] = 36'h0952851ef;
        pinv_rom[1476] = 36'h00ec8606e; pinv_rom[1477] = 36'hf8a344f10; pinv_rom[1478] = 36'hf48042a47; pinv_rom[1479] = 36'hf5e3801dd;
        pinv_rom[1480] = 36'hfbdffe379; pinv_rom[1481] = 36'h04143d714; pinv_rom[1482] = 36'h0bb3fddc2; pinv_rom[1483] = 36'h10743f297;
        pinv_rom[1484] = 36'h112680d05; pinv_rom[1485] = 36'h0dec823db; pinv_rom[1486] = 36'h080542ff3; pinv_rom[1487] = 36'h015402dfe;
        pinv_rom[1488] = 36'hfbc941f04; pinv_rom[1489] = 36'hf8d9807ae; pinv_rom[1490] = 36'hf9227eea8; pinv_rom[1491] = 36'hfc52bdaa8;
        pinv_rom[1492] = 36'h01543d09c; pinv_rom[1493] = 36'h06a43d279; pinv_rom[1494] = 36'h0ac33deed; pinv_rom[1495] = 36'h0c987f1ee;
        pinv_rom[1496] = 36'h0bb6405f6; pinv_rom[1497] = 36'h086c4158c; pinv_rom[1498] = 36'h03a6c1cab; pinv_rom[1499] = 36'hfeaa819b9;
        pinv_rom[1500] = 36'hfabb40dd0; pinv_rom[1501] = 36'hf8c97fc51; pinv_rom[1502] = 36'hf9387e9ee; pinv_rom[1503] = 36'hfbcb7db62;
        pinv_rom[1504] = 36'hffbcfd442; pinv_rom[1505] = 36'h03f4bd620; pinv_rom[1506] = 36'h07537e036; pinv_rom[1507] = 36'h08fabefb3;
        pinv_rom[1508] = 36'h08824007e; pinv_rom[1509] = 36'h060f80e4e; pinv_rom[1510] = 36'h0245415ba; pinv_rom[1511] = 36'hfe190150a;
        pinv_rom[1512] = 36'hfa9280c9e; pinv_rom[1513] = 36'hf88a3fec1; pinv_rom[1514] = 36'hf873fef0b; pinv_rom[1515] = 36'hfa45fe178;
        pinv_rom[1516] = 36'hfd7dbd967; pinv_rom[1517] = 36'h01433d8c8; pinv_rom[1518] = 36'h049fbdfae; pinv_rom[1519] = 36'h06bb3ec51;
        pinv_rom[1520] = 36'h070fffb88; pinv_rom[1521] = 36'h058a80999; pinv_rom[1522] = 36'h028c0131e; pinv_rom[1523] = 36'hfed0015dc;
        pinv_rom[1524] = 36'hfb3d81149; pinv_rom[1525] = 36'hf8ae806a1; pinv_rom[1526] = 36'hf7bb3f897; pinv_rom[1527] = 36'hf895feaa7;
        pinv_rom[1528] = 36'hfb017e03b; pinv_rom[1529] = 36'hfe607dbd7; pinv_rom[1530] = 36'h01dcfde86; pinv_rom[1531] = 36'h049d7e79a;
        pinv_rom[1532] = 36'h05f77f4df; pinv_rom[1533] = 36'h059900329; pinv_rom[1534] = 36'h039b80f13; pinv_rom[1535] = 36'h007a415d7;
        pinv_rom[1536] = 36'hfcf5c15f4; pinv_rom[1537] = 36'hf9e400f81; pinv_rom[1538] = 36'hf7fcc0429; pinv_rom[1539] = 36'hf7aeff6bc;
        pinv_rom[1540] = 36'hf905fea81; pinv_rom[1541] = 36'hfba93e26b; pinv_rom[1542] = 36'hfef23e06a; pinv_rom[1543] = 36'h02143e4f2;
        pinv_rom[1544] = 36'h044efeee8; pinv_rom[1545] = 36'h051affbe8; pinv_rom[1546] = 36'h044a408db; pinv_rom[1547] = 36'h0212412b7;
        pinv_rom[1548] = 36'hfefdc1735; pinv_rom[1549] = 36'hfbcac155e; pinv_rom[1550] = 36'hf93cc0dc4; pinv_rom[1551] = 36'hf7eec0256;
        pinv_rom[1552] = 36'hf82d3f5ee; pinv_rom[1553] = 36'hf9e47eb9c; pinv_rom[1554] = 36'hfca67e5e9; pinv_rom[1555] = 36'hffc5be641;
        pinv_rom[1556] = 36'h027efec98; pinv_rom[1557] = 36'h04277f771; pinv_rom[1558] = 36'h0456c0439; pinv_rom[1559] = 36'h02ff80fe5;
        pinv_rom[1560] = 36'h0071c17b0; pinv_rom[1561] = 36'hfd48419c1; pinv_rom[1562] = 36'hfa43c159f; pinv_rom[1563] = 36'hf81bc0c49;
        // CP tap n=17
        pinv_rom[1564] = 36'h0f4784089; pinv_rom[1565] = 36'hfef0c14ce; pinv_rom[1566] = 36'hf9f43e968; pinv_rom[1567] = 36'hfc39bce69;
        pinv_rom[1568] = 36'h015dbc8fe; pinv_rom[1569] = 36'h05d17d5cd; pinv_rom[1570] = 36'h077c7ec85; pinv_rom[1571] = 36'h05dcc039d;
        pinv_rom[1572] = 36'h01bd41366; pinv_rom[1573] = 36'hfca8417e5; pinv_rom[1574] = 36'hf8490114a; pinv_rom[1575] = 36'hf5e4c0328;
        pinv_rom[1576] = 36'hf6093f2ec; pinv_rom[1577] = 36'hf877fe60e; pinv_rom[1578] = 36'hfc51be080; pinv_rom[1579] = 36'h0063be3bd;
        pinv_rom[1580] = 36'h0384fee9f; pinv_rom[1581] = 36'h04e5ffdeb; pinv_rom[1582] = 36'h044200d61; pinv_rom[1583] = 36'h01e6018f4;
        pinv_rom[1584] = 36'hfe9101ddc; pinv_rom[1585] = 36'hfb39c1b3f; pinv_rom[1586] = 36'hf8ca81245; pinv_rom[1587] = 36'hf7e4005af;
        pinv_rom[1588] = 36'hf8b8ff908; pinv_rom[1589] = 36'hfb05befb0; pinv_rom[1590] = 36'hfe29bec00; pinv_rom[1591] = 36'h01543eec2;
        pinv_rom[1592] = 36'h03bc3f70e; pinv_rom[1593] = 36'h04d20029c; pinv_rom[1594] = 36'h046200e68; pinv_rom[1595] = 36'h029c8177e;
        pinv_rom[1596] = 36'h000581bb2; pinv_rom[1597] = 36'hfd5041a26; pinv_rom[1598] = 36'hfb3081376; pinv_rom[1599] = 36'hfa2e8097b;
        pinv_rom[1600] = 36'hfa85bfed0; pinv_rom[1601] = 36'hfc1a3f625; pinv_rom[1602] = 36'hfe817f191; pinv_rom[1603] = 36'h0120ff216;
        pinv_rom[1604] = 36'h03543f76b; pinv_rom[1605] = 36'h049700018; pinv_rom[1606] = 36'h04a4009dd; pinv_rom[1607] = 36'h038401243;
        pinv_rom[1608] = 36'h018a0173e; pinv_rom[1609] = 36'hff3b817a5; pinv_rom[1610] = 36'hfd2fc1376; pinv_rom[1611] = 36'hfbe9c0bd0;
        pinv_rom[1612] = 36'hfbb8c02a6; pinv_rom[1613] = 36'hfca5bfa3c; pinv_rom[1614] = 36'hfe733f49c; pinv_rom[1615] = 36'h00ae7f316;
        pinv_rom[1616] = 36'h02cb3f5f1; pinv_rom[1617] = 36'h04477fc61; pinv_rom[1618] = 36'h04ca804bc; pinv_rom[1619] = 36'h043a40ce6;
        pinv_rom[1620] = 36'h02c0012da; pinv_rom[1621] = 36'h00bd81521; pinv_rom[1622] = 36'hfeb40132f; pinv_rom[1623] = 36'hfd25c0d84;
        pinv_rom[1624] = 36'hfc74c0583; pinv_rom[1625] = 36'hfcccbfd1e; pinv_rom[1626] = 36'hfe173f65d; pinv_rom[1627] = 36'h00043f2db;
        pinv_rom[1628] = 36'h021c3f366; pinv_rom[1629] = 36'h03de7f7d2; pinv_rom[1630] = 36'h04debfeff; pinv_rom[1631] = 36'h04e100726;
        pinv_rom[1632] = 36'h03e6c0e45; pinv_rom[1633] = 36'h022e4129c; pinv_rom[1634] = 36'h0022c1317; pinv_rom[1635] = 36'hfe4480f91;
        pinv_rom[1636] = 36'hfd07408db; pinv_rom[1637] = 36'hfcb8c008c; pinv_rom[1638] = 36'hfd6d3f899; pinv_rom[1639] = 36'hfef9bf2e4;
        pinv_rom[1640] = 36'h0100ff0c4; pinv_rom[1641] = 36'h03073f2b5; pinv_rom[1642] = 36'h0490ff838; pinv_rom[1643] = 36'h0540bfff6;
        pinv_rom[1644] = 36'h04ec0080d; pinv_rom[1645] = 36'h03a740e85; pinv_rom[1646] = 36'h01c0011c7; pinv_rom[1647] = 36'hffaa410ff;
        pinv_rom[1648] = 36'hfde600c4d; pinv_rom[1649] = 36'hfce0804c0; pinv_rom[1650] = 36'hfcda7fc14; pinv_rom[1651] = 36'hfdd83f44d;
        pinv_rom[1652] = 36'hffa13ef3b; pinv_rom[1653] = 36'h01ccbee0f; pinv_rom[1654] = 36'h03da3f110; pinv_rom[1655] = 36'h054fff78c;
        // CP tap n=18
        pinv_rom[1656] = 36'hfa593e01f; pinv_rom[1657] = 36'h00e8bf78f; pinv_rom[1658] = 36'h026480c0c; pinv_rom[1659] = 36'h00e301750;
        pinv_rom[1660] = 36'hfe74c181c; pinv_rom[1661] = 36'hfca9c10de; pinv_rom[1662] = 36'hfc52805f1; pinv_rom[1663] = 36'hfd80bfbd8;
        pinv_rom[1664] = 36'hffb3bf5e5; pinv_rom[1665] = 36'h02217f57e; pinv_rom[1666] = 36'h04037fa10; pinv_rom[1667] = 36'h04d10018b;
        pinv_rom[1668] = 36'h046200934; pinv_rom[1669] = 36'h02ee00e83; pinv_rom[1670] = 36'h00f300fda; pinv_rom[1671] = 36'hff0c00ce0;
        pinv_rom[1672] = 36'hfdc340681; pinv_rom[1673] = 36'hfd6dbfe90; pinv_rom[1674] = 36'hfe177f739; pinv_rom[1675] = 36'hff863f262;
        pinv_rom[1676] = 36'h014d3f131; pinv_rom[1677] = 36'h02ecbf3c7; pinv_rom[1678] = 36'h03f53f945; pinv_rom[1679] = 36'h042240015;
        pinv_rom[1680] = 36'h036c40659; pinv_rom[1681] = 36'h0205c0a6c; pinv_rom[1682] = 36'h004d40b48; pinv_rom[1683] = 36'hfeb2408c3;
        pinv_rom[1684] = 36'hfd99c0390; pinv_rom[1685] = 36'hfd447fd0c; pinv_rom[1686] = 36'hfdc03f6db; pinv_rom[1687] = 36'hfee6bf284;
        pinv_rom[1688] = 36'h0067bf10b; pinv_rom[1689] = 36'h01dfbf2b9; pinv_rom[1690] = 36'h02efbf70f; pinv_rom[1691] = 36'h03557fcea;
        pinv_rom[1692] = 36'h02f9802d1; pinv_rom[1693] = 36'h01f540752; pinv_rom[1694] = 36'h00894095e; pinv_rom[1695] = 36'hff0e80882;
        pinv_rom[1696] = 36'hfddf40505; pinv_rom[1697] = 36'hfd40fffcf; pinv_rom[1698] = 36'hfd54bfa2b; pinv_rom[1699] = 36'hfe103f577;
        pinv_rom[1700] = 36'hff413f2d1; pinv_rom[1701] = 36'h009a7f2d1; pinv_rom[1702] = 36'h01c6ff569; pinv_rom[1703] = 36'h027ebf9ed;
        pinv_rom[1704] = 36'h0296bff41; pinv_rom[1705] = 36'h020b8041e; pinv_rom[1706] = 36'h01010075f; pinv_rom[1707] = 36'hffb78084b;
        pinv_rom[1708] = 36'hfe7dc06b8; pinv_rom[1709] = 36'hfd9d00316; pinv_rom[1710] = 36'hfd477fe50; pinv_rom[1711] = 36'hfd8d3f991;
        pinv_rom[1712] = 36'hfe59bf5fc; pinv_rom[1713] = 36'hff783f468; pinv_rom[1714] = 36'h00a2bf52b; pinv_rom[1715] = 36'h0190bf80e;
        pinv_rom[1716] = 36'h020a3fc5a; pinv_rom[1717] = 36'h01f400105; pinv_rom[1718] = 36'h0155c04f4; pinv_rom[1719] = 36'h0056c0740;
        pinv_rom[1720] = 36'hff3500769; pinv_rom[1721] = 36'hfe3500572; pinv_rom[1722] = 36'hfd92801e1; pinv_rom[1723] = 36'hfd723fd9b;
        pinv_rom[1724] = 36'hfdd83f9aa; pinv_rom[1725] = 36'hfea93f703; pinv_rom[1726] = 36'hffb13f643; pinv_rom[1727] = 36'h00af7f794;
        pinv_rom[1728] = 36'h0166ffaa0; pinv_rom[1729] = 36'h01ac7fea9; pinv_rom[1730] = 36'h0170402b7; pinv_rom[1731] = 36'h00c3005d4;
        pinv_rom[1732] = 36'hffcf40748; pinv_rom[1733] = 36'hfed0006c4; pinv_rom[1734] = 36'hfe0300471; pinv_rom[1735] = 36'hfd98800e9;
        pinv_rom[1736] = 36'hfda93fd0e; pinv_rom[1737] = 36'hfe2eff9d5; pinv_rom[1738] = 36'hff087f807; pinv_rom[1739] = 36'hffffbf819;
        pinv_rom[1740] = 36'h00d83fa07; pinv_rom[1741] = 36'h015cbfd5c; pinv_rom[1742] = 36'h016c8014c; pinv_rom[1743] = 36'h0103804e7;
        pinv_rom[1744] = 36'h003a40751; pinv_rom[1745] = 36'hff40807f5; pinv_rom[1746] = 36'hfe52006af; pinv_rom[1747] = 36'hfda7403cc;
        // CP tap n=19
        pinv_rom[1748] = 36'h013980a37; pinv_rom[1749] = 36'hff99c0205; pinv_rom[1750] = 36'hff733fbc5; pinv_rom[1751] = 36'h000eff8e8;
        pinv_rom[1752] = 36'h00c97f95a; pinv_rom[1753] = 36'h0133bfc04; pinv_rom[1754] = 36'h011f7ff64; pinv_rom[1755] = 36'h0099c0218;
        pinv_rom[1756] = 36'hffd840341; pinv_rom[1757] = 36'hff1e002aa; pinv_rom[1758] = 36'hfea5c00b7; pinv_rom[1759] = 36'hfe8fffe34;
        pinv_rom[1760] = 36'hfedb7fc05; pinv_rom[1761] = 36'hff6b3fae2; pinv_rom[1762] = 36'h000fbfb25; pinv_rom[1763] = 36'h00967fcb8;
        pinv_rom[1764] = 36'h00d93ff23; pinv_rom[1765] = 36'h00c6801b7; pinv_rom[1766] = 36'h0066c03bf; pinv_rom[1767] = 36'hffd7004b4;
        pinv_rom[1768] = 36'hff410045e; pinv_rom[1769] = 36'hfece802e2; pinv_rom[1770] = 36'hfe9e800b2; pinv_rom[1771] = 36'hfebdffe6b;
        pinv_rom[1772] = 36'hff237fcac; pinv_rom[1773] = 36'hffb43fbef; pinv_rom[1774] = 36'h004abfc62; pinv_rom[1775] = 36'h00c07fde8;
        pinv_rom[1776] = 36'h00f7c001b; pinv_rom[1777] = 36'h00e48026a; pinv_rom[1778] = 36'h008cc0440; pinv_rom[1779] = 36'h000840528;
        pinv_rom[1780] = 36'hff79c04eb; pinv_rom[1781] = 36'hff058039c; pinv_rom[1782] = 36'hfec980191; pinv_rom[1783] = 36'hfed4fff50;
        pinv_rom[1784] = 36'hff24ffd68; pinv_rom[1785] = 36'hffa5ffc52; pinv_rom[1786] = 36'h00383fc51; pinv_rom[1787] = 36'h00b8ffd65;
        pinv_rom[1788] = 36'h0108bff47; pinv_rom[1789] = 36'h011500182; pinv_rom[1790] = 36'h00dc0038a; pinv_rom[1791] = 36'h006c004e0;
        pinv_rom[1792] = 36'hffe100533; pinv_rom[1793] = 36'hff5d4046f; pinv_rom[1794] = 36'hff00802c4; pinv_rom[1795] = 36'hfee200099;
        pinv_rom[1796] = 36'hff08ffe74; pinv_rom[1797] = 36'hff6bffcd6; pinv_rom[1798] = 36'hfff3bfc23; pinv_rom[1799] = 36'h00803fc82;
        pinv_rom[1800] = 36'h00f07fddd; pinv_rom[1801] = 36'h0129fffdf; pinv_rom[1802] = 36'h011fc020d; pinv_rom[1803] = 36'h00d4803e1;
        pinv_rom[1804] = 36'h005ac04ee; pinv_rom[1805] = 36'hffcfc04f2; pinv_rom[1806] = 36'hff54403ed; pinv_rom[1807] = 36'hff05c021b;
        pinv_rom[1808] = 36'hfef73ffea; pinv_rom[1809] = 36'hff2bbfdde; pinv_rom[1810] = 36'hff973fc6f; pinv_rom[1811] = 36'h0020bfbf3;
        pinv_rom[1812] = 36'h00a83fc86; pinv_rom[1813] = 36'h010e3fe04; pinv_rom[1814] = 36'h013a80012; pinv_rom[1815] = 36'h012400234;
        pinv_rom[1816] = 36'h00cf803e9; pinv_rom[1817] = 36'h0051004ca; pinv_rom[1818] = 36'hffc6c04a3; pinv_rom[1819] = 36'hff508037a;
        pinv_rom[1820] = 36'hff0a80196; pinv_rom[1821] = 36'hff04fff64; pinv_rom[1822] = 36'hff413fd68; pinv_rom[1823] = 36'hffb13fc16;
        pinv_rom[1824] = 36'h003b7fbbc; pinv_rom[1825] = 36'h00bf3fc6d; pinv_rom[1826] = 36'h011e7fdff; pinv_rom[1827] = 36'h0142c0013;
        pinv_rom[1828] = 36'h01240022c; pinv_rom[1829] = 36'h00c9403cb; pinv_rom[1830] = 36'h0047c048f; pinv_rom[1831] = 36'hffbd80446;
        pinv_rom[1832] = 36'hff4b00301; pinv_rom[1833] = 36'hff0b40107; pinv_rom[1834] = 36'hff0dbfecd; pinv_rom[1835] = 36'hff51ffcd5;
        pinv_rom[1836] = 36'hffc8ffb93; pinv_rom[1837] = 36'h00583fb51; pinv_rom[1838] = 36'h00debfc20; pinv_rom[1839] = 36'h013e3fdd0;
        tw_rom[  0] = 32'h7fff0000; tw_rom[  1] = 32'h7ff5fcdc; tw_rom[  2] = 32'h7fd8f9b8; tw_rom[  3] = 32'h7fa6f696;
        tw_rom[  4] = 32'h7f61f374; tw_rom[  5] = 32'h7f09f055; tw_rom[  6] = 32'h7e9ced38; tw_rom[  7] = 32'h7e1dea1e;
        tw_rom[  8] = 32'h7d89e707; tw_rom[  9] = 32'h7ce3e3f5; tw_rom[ 10] = 32'h7c29e0e6; tw_rom[ 11] = 32'h7b5cdddd;
        tw_rom[ 12] = 32'h7a7cdad8; tw_rom[ 13] = 32'h7989d7da; tw_rom[ 14] = 32'h7884d4e1; tw_rom[ 15] = 32'h776bd1ef;
        tw_rom[ 16] = 32'h7641cf05; tw_rom[ 17] = 32'h7504cc21; tw_rom[ 18] = 32'h73b5c946; tw_rom[ 19] = 32'h7254c674;
        tw_rom[ 20] = 32'h70e2c3aa; tw_rom[ 21] = 32'h6f5ec0e9; tw_rom[ 22] = 32'h6dc9be32; tw_rom[ 23] = 32'h6c23bb86;
        tw_rom[ 24] = 32'h6a6db8e4; tw_rom[ 25] = 32'h68a6b64c; tw_rom[ 26] = 32'h66cfb3c1; tw_rom[ 27] = 32'h64e8b141;
        tw_rom[ 28] = 32'h62f1aecd; tw_rom[ 29] = 32'h60ebac65; tw_rom[ 30] = 32'h5ed7aa0b; tw_rom[ 31] = 32'h5cb3a7be;
        tw_rom[ 32] = 32'h5a82a57e; tw_rom[ 33] = 32'h5842a34d; tw_rom[ 34] = 32'h55f5a129; tw_rom[ 35] = 32'h539b9f15;
        tw_rom[ 36] = 32'h51339d0f; tw_rom[ 37] = 32'h4ebf9b18; tw_rom[ 38] = 32'h4c3f9931; tw_rom[ 39] = 32'h49b4975a;
        tw_rom[ 40] = 32'h471c9593; tw_rom[ 41] = 32'h447a93dd; tw_rom[ 42] = 32'h41ce9237; tw_rom[ 43] = 32'h3f1790a2;
        tw_rom[ 44] = 32'h3c568f1e; tw_rom[ 45] = 32'h398c8dac; tw_rom[ 46] = 32'h36ba8c4b; tw_rom[ 47] = 32'h33df8afc;
        tw_rom[ 48] = 32'h30fb89bf; tw_rom[ 49] = 32'h2e118895; tw_rom[ 50] = 32'h2b1f877c; tw_rom[ 51] = 32'h28268677;
        tw_rom[ 52] = 32'h25288584; tw_rom[ 53] = 32'h222384a4; tw_rom[ 54] = 32'h1f1a83d7; tw_rom[ 55] = 32'h1c0b831d;
        tw_rom[ 56] = 32'h18f98277; tw_rom[ 57] = 32'h15e281e3; tw_rom[ 58] = 32'h12c88164; tw_rom[ 59] = 32'h0fab80f7;
        tw_rom[ 60] = 32'h0c8c809f; tw_rom[ 61] = 32'h096a805a; tw_rom[ 62] = 32'h06488028; tw_rom[ 63] = 32'h0324800b;
        tw_rom[ 64] = 32'h00008001; tw_rom[ 65] = 32'hfcdc800b; tw_rom[ 66] = 32'hf9b88028; tw_rom[ 67] = 32'hf696805a;
        tw_rom[ 68] = 32'hf374809f; tw_rom[ 69] = 32'hf05580f7; tw_rom[ 70] = 32'hed388164; tw_rom[ 71] = 32'hea1e81e3;
        tw_rom[ 72] = 32'he7078277; tw_rom[ 73] = 32'he3f5831d; tw_rom[ 74] = 32'he0e683d7; tw_rom[ 75] = 32'hdddd84a4;
        tw_rom[ 76] = 32'hdad88584; tw_rom[ 77] = 32'hd7da8677; tw_rom[ 78] = 32'hd4e1877c; tw_rom[ 79] = 32'hd1ef8895;
        tw_rom[ 80] = 32'hcf0589bf; tw_rom[ 81] = 32'hcc218afc; tw_rom[ 82] = 32'hc9468c4b; tw_rom[ 83] = 32'hc6748dac;
        tw_rom[ 84] = 32'hc3aa8f1e; tw_rom[ 85] = 32'hc0e990a2; tw_rom[ 86] = 32'hbe329237; tw_rom[ 87] = 32'hbb8693dd;
        tw_rom[ 88] = 32'hb8e49593; tw_rom[ 89] = 32'hb64c975a; tw_rom[ 90] = 32'hb3c19931; tw_rom[ 91] = 32'hb1419b18;
        tw_rom[ 92] = 32'haecd9d0f; tw_rom[ 93] = 32'hac659f15; tw_rom[ 94] = 32'haa0ba129; tw_rom[ 95] = 32'ha7bea34d;
        tw_rom[ 96] = 32'ha57ea57e; tw_rom[ 97] = 32'ha34da7be; tw_rom[ 98] = 32'ha129aa0b; tw_rom[ 99] = 32'h9f15ac65;
        tw_rom[100] = 32'h9d0faecd; tw_rom[101] = 32'h9b18b141; tw_rom[102] = 32'h9931b3c1; tw_rom[103] = 32'h975ab64c;
        tw_rom[104] = 32'h9593b8e4; tw_rom[105] = 32'h93ddbb86; tw_rom[106] = 32'h9237be32; tw_rom[107] = 32'h90a2c0e9;
        tw_rom[108] = 32'h8f1ec3aa; tw_rom[109] = 32'h8dacc674; tw_rom[110] = 32'h8c4bc946; tw_rom[111] = 32'h8afccc21;
        tw_rom[112] = 32'h89bfcf05; tw_rom[113] = 32'h8895d1ef; tw_rom[114] = 32'h877cd4e1; tw_rom[115] = 32'h8677d7da;
        tw_rom[116] = 32'h8584dad8; tw_rom[117] = 32'h84a4dddd; tw_rom[118] = 32'h83d7e0e6; tw_rom[119] = 32'h831de3f5;
        tw_rom[120] = 32'h8277e707; tw_rom[121] = 32'h81e3ea1e; tw_rom[122] = 32'h8164ed38; tw_rom[123] = 32'h80f7f055;
        tw_rom[124] = 32'h809ff374; tw_rom[125] = 32'h805af696; tw_rom[126] = 32'h8028f9b8; tw_rom[127] = 32'h800bfcdc;
        tw_rom[128] = 32'h80010000; tw_rom[129] = 32'h800b0324; tw_rom[130] = 32'h80280648; tw_rom[131] = 32'h805a096a;
        tw_rom[132] = 32'h809f0c8c; tw_rom[133] = 32'h80f70fab; tw_rom[134] = 32'h816412c8; tw_rom[135] = 32'h81e315e2;
        tw_rom[136] = 32'h827718f9; tw_rom[137] = 32'h831d1c0b; tw_rom[138] = 32'h83d71f1a; tw_rom[139] = 32'h84a42223;
        tw_rom[140] = 32'h85842528; tw_rom[141] = 32'h86772826; tw_rom[142] = 32'h877c2b1f; tw_rom[143] = 32'h88952e11;
        tw_rom[144] = 32'h89bf30fb; tw_rom[145] = 32'h8afc33df; tw_rom[146] = 32'h8c4b36ba; tw_rom[147] = 32'h8dac398c;
        tw_rom[148] = 32'h8f1e3c56; tw_rom[149] = 32'h90a23f17; tw_rom[150] = 32'h923741ce; tw_rom[151] = 32'h93dd447a;
        tw_rom[152] = 32'h9593471c; tw_rom[153] = 32'h975a49b4; tw_rom[154] = 32'h99314c3f; tw_rom[155] = 32'h9b184ebf;
        tw_rom[156] = 32'h9d0f5133; tw_rom[157] = 32'h9f15539b; tw_rom[158] = 32'ha12955f5; tw_rom[159] = 32'ha34d5842;
        tw_rom[160] = 32'ha57e5a82; tw_rom[161] = 32'ha7be5cb3; tw_rom[162] = 32'haa0b5ed7; tw_rom[163] = 32'hac6560eb;
        tw_rom[164] = 32'haecd62f1; tw_rom[165] = 32'hb14164e8; tw_rom[166] = 32'hb3c166cf; tw_rom[167] = 32'hb64c68a6;
        tw_rom[168] = 32'hb8e46a6d; tw_rom[169] = 32'hbb866c23; tw_rom[170] = 32'hbe326dc9; tw_rom[171] = 32'hc0e96f5e;
        tw_rom[172] = 32'hc3aa70e2; tw_rom[173] = 32'hc6747254; tw_rom[174] = 32'hc94673b5; tw_rom[175] = 32'hcc217504;
        tw_rom[176] = 32'hcf057641; tw_rom[177] = 32'hd1ef776b; tw_rom[178] = 32'hd4e17884; tw_rom[179] = 32'hd7da7989;
        tw_rom[180] = 32'hdad87a7c; tw_rom[181] = 32'hdddd7b5c; tw_rom[182] = 32'he0e67c29; tw_rom[183] = 32'he3f57ce3;
        tw_rom[184] = 32'he7077d89; tw_rom[185] = 32'hea1e7e1d; tw_rom[186] = 32'hed387e9c; tw_rom[187] = 32'hf0557f09;
        tw_rom[188] = 32'hf3747f61; tw_rom[189] = 32'hf6967fa6; tw_rom[190] = 32'hf9b87fd8; tw_rom[191] = 32'hfcdc7ff5;
        tw_rom[192] = 32'h00007fff; tw_rom[193] = 32'h03247ff5; tw_rom[194] = 32'h06487fd8; tw_rom[195] = 32'h096a7fa6;
        tw_rom[196] = 32'h0c8c7f61; tw_rom[197] = 32'h0fab7f09; tw_rom[198] = 32'h12c87e9c; tw_rom[199] = 32'h15e27e1d;
        tw_rom[200] = 32'h18f97d89; tw_rom[201] = 32'h1c0b7ce3; tw_rom[202] = 32'h1f1a7c29; tw_rom[203] = 32'h22237b5c;
        tw_rom[204] = 32'h25287a7c; tw_rom[205] = 32'h28267989; tw_rom[206] = 32'h2b1f7884; tw_rom[207] = 32'h2e11776b;
        tw_rom[208] = 32'h30fb7641; tw_rom[209] = 32'h33df7504; tw_rom[210] = 32'h36ba73b5; tw_rom[211] = 32'h398c7254;
        tw_rom[212] = 32'h3c5670e2; tw_rom[213] = 32'h3f176f5e; tw_rom[214] = 32'h41ce6dc9; tw_rom[215] = 32'h447a6c23;
        tw_rom[216] = 32'h471c6a6d; tw_rom[217] = 32'h49b468a6; tw_rom[218] = 32'h4c3f66cf; tw_rom[219] = 32'h4ebf64e8;
        tw_rom[220] = 32'h513362f1; tw_rom[221] = 32'h539b60eb; tw_rom[222] = 32'h55f55ed7; tw_rom[223] = 32'h58425cb3;
        tw_rom[224] = 32'h5a825a82; tw_rom[225] = 32'h5cb35842; tw_rom[226] = 32'h5ed755f5; tw_rom[227] = 32'h60eb539b;
        tw_rom[228] = 32'h62f15133; tw_rom[229] = 32'h64e84ebf; tw_rom[230] = 32'h66cf4c3f; tw_rom[231] = 32'h68a649b4;
        tw_rom[232] = 32'h6a6d471c; tw_rom[233] = 32'h6c23447a; tw_rom[234] = 32'h6dc941ce; tw_rom[235] = 32'h6f5e3f17;
        tw_rom[236] = 32'h70e23c56; tw_rom[237] = 32'h7254398c; tw_rom[238] = 32'h73b536ba; tw_rom[239] = 32'h750433df;
        tw_rom[240] = 32'h764130fb; tw_rom[241] = 32'h776b2e11; tw_rom[242] = 32'h78842b1f; tw_rom[243] = 32'h79892826;
        tw_rom[244] = 32'h7a7c2528; tw_rom[245] = 32'h7b5c2223; tw_rom[246] = 32'h7c291f1a; tw_rom[247] = 32'h7ce31c0b;
        tw_rom[248] = 32'h7d8918f9; tw_rom[249] = 32'h7e1d15e2; tw_rom[250] = 32'h7e9c12c8; tw_rom[251] = 32'h7f090fab;
        tw_rom[252] = 32'h7f610c8c; tw_rom[253] = 32'h7fa6096a; tw_rom[254] = 32'h7fd80648; tw_rom[255] = 32'h7ff50324;
    end

    // ---- State buffers (all cleared synchronously on rst_n) ----
    reg signed [DATA_W-1:0] obs_buf_i   [0:N_ACTIVE-1];
    reg signed [DATA_W-1:0] obs_buf_q   [0:N_ACTIVE-1];
    reg signed [DATA_W-1:0] h_out_buf_i [0:N_ACTIVE-1];
    reg signed [DATA_W-1:0] h_out_buf_q [0:N_ACTIVE-1];
    reg signed [DATA_W-1:0] h_iir_i     [0:N_ACTIVE-1];
    reg signed [DATA_W-1:0] h_iir_q     [0:N_ACTIVE-1];
    reg signed [CIR_W-1:0]  cir_buf_i   [0:N_CP-1];
    reg signed [CIR_W-1:0]  cir_buf_q   [0:N_CP-1];

    reg signed [ACC_W-1:0]  acc_i [0:N_LANES-1];
    reg signed [ACC_W-1:0]  acc_q [0:N_LANES-1];
    reg signed [ACC_W-1:0]  s_acc_i;
    reg signed [ACC_W-1:0]  s_acc_q;

    reg [2:0]  st;
    reg [3:0]  grp;
    reg [7:0]  m_cnt;
    reg        have_iir;
    reg        pilot_mode_r;
    reg        stagger_idx_en_r;
    reg [3:0]  sym_idx_r;
    reg        iir_en_r;
    reg        iir_commit_r;
    reg [15:0] alpha_r;
    reg [15:0] lambda_r;

    assign h_out_i   = (rd_bin_idx < N_ACTIVE) ? h_out_buf_i[rd_bin_idx] : {DATA_W{1'b0}};
    assign h_out_q   = (rd_bin_idx < N_ACTIVE) ? h_out_buf_q[rd_bin_idx] : {DATA_W{1'b0}};
    assign cir_out_i = (rd_cir_idx < N_CP)     ? cir_buf_i[rd_cir_idx]   : {CIR_W{1'b0}};
    assign cir_out_q = (rd_cir_idx < N_CP)     ? cir_buf_q[rd_cir_idx]   : {CIR_W{1'b0}};

    // ---- Helper functions ----
    function automatic [7:0] base_pilot_idx(input [3:0] p);
        begin
            case (p)
                4'd0: base_pilot_idx = 8'd8;
                4'd1: base_pilot_idx = 8'd21;
                4'd2: base_pilot_idx = 8'd34;
                4'd3: base_pilot_idx = 8'd47;
                4'd4: base_pilot_idx = 8'd60;
                4'd5: base_pilot_idx = 8'd73;
                4'd6: base_pilot_idx = 8'd86;
                4'd7: base_pilot_idx = 8'd97;
                4'd8: base_pilot_idx = 8'd110;
                4'd9: base_pilot_idx = 8'd123;
                4'd10: base_pilot_idx = 8'd136;
                4'd11: base_pilot_idx = 8'd149;
                4'd12: base_pilot_idx = 8'd162;
                4'd13: base_pilot_idx = 8'd175;
                default: base_pilot_idx = 8'd0;
            endcase
        end
    endfunction

    function automatic [7:0] stagger_active_idx(input [3:0] p, input [3:0] sidx);
        integer raw_idx;
        begin
            raw_idx = base_pilot_idx(p) + (2 * (sidx & 4'd7));
            if (raw_idx >= N_ACTIVE)
                raw_idx = raw_idx - N_ACTIVE;
            stagger_active_idx = raw_idx[7:0];
        end
    endfunction

    function automatic [15:0] clamp_q15(input [15:0] v);
        begin
            clamp_q15 = (v > 16'd32768) ? 16'd32768 : v;
        end
    endfunction

    function automatic signed [ACC_W-1:0] rha_shift(
        input signed [ACC_W-1:0] val,
        input integer            sh
    );
        reg signed [ACC_W-1:0] half;
        begin
            if (sh <= 0) begin
                rha_shift = val;
            end else begin
                half = {{(ACC_W-1){1'b0}}, 1'b1} << (sh - 1);
                if (val >= 0)
                    rha_shift = (val + half) >>> sh;
                else
                    rha_shift = -(((-val) + half) >>> sh);
            end
        end
    endfunction

    function automatic signed [DATA_W:0] sat_data_check(input signed [ACC_W-1:0] val);
        begin
            if (val > D_MAX)
                sat_data_check = {1'b1, D_MAX[DATA_W-1:0]};
            else if (val < D_MIN)
                sat_data_check = {1'b1, D_MIN[DATA_W-1:0]};
            else
                sat_data_check = {1'b0, val[DATA_W-1:0]};
        end
    endfunction

    function automatic signed [CIR_W:0] sat_cir_check(input signed [ACC_W-1:0] val);
        begin
            if (val > C_MAX)
                sat_cir_check = {1'b1, C_MAX[CIR_W-1:0]};
            else if (val < C_MIN)
                sat_cir_check = {1'b1, C_MIN[CIR_W-1:0]};
            else
                sat_cir_check = {1'b0, val[CIR_W-1:0]};
        end
    endfunction

    function automatic signed [DATA_W-1:0] blend_q15(
        input signed [DATA_W-1:0] a,
        input signed [DATA_W-1:0] b,
        input [15:0]              w_b_q15
    );
        reg signed [ACC_W-1:0] wa, wb, prod, rnd;
        begin
            wb   = $signed({26'd0, w_b_q15});
            wa   = 42'sd32768 - wb;
            prod = wa * $signed({{(ACC_W-DATA_W){a[DATA_W-1]}}, a})
                 + wb * $signed({{(ACC_W-DATA_W){b[DATA_W-1]}}, b});
            rnd  = rha_shift(prod, 15);
            if (rnd > 42'sd32767)
                blend_q15 = 16'sh7FFF;
            else if (rnd < -42'sd32768)
                blend_q15 = 16'sh8000;
            else
                blend_q15 = rnd[DATA_W-1:0];
        end
    endfunction

    // ---- Main sequential FSM ----
    integer j, lane, n_idx, m_sym;
    reg        eff_pilot;
    reg        eff_stag;
    reg [3:0]  eff_sym;
    reg [15:0] eff_alpha;
    reg        eff_wr_en;
    reg [7:0]  eff_idx;
    reg [2*COEFF_W-1:0] pword;
    reg signed [COEFF_W-1:0] p_re, p_im;
    reg signed [DATA_W-1:0]  oi, oq;
    reg signed [ACC_W-1:0]   pr_i, pr_q;
    reg signed [CIR_W:0]     cchk_i, cchk_q;
    reg signed [DATA_W:0]    dchk_i, dchk_q;
    reg signed [DATA_W-1:0]  he_i, he_q;
    reg signed [DATA_W-1:0]  he_out_i, he_out_q;
    reg signed [8:0]         k_bin;
    reg signed [31:0]        tw_prod;
    reg [7:0]                tw_addr;
    reg [2*TW_W-1:0]         tword;
    reg signed [TW_W-1:0]    tw_re, tw_im;
    reg signed [CIR_W-1:0]   ci, cq;
    reg signed [ACC_W-1:0]   sum_r, sum_i;

    always @(posedge clk) begin
        if (!rst_n) begin
            st               <= S_IDLE;
            grp              <= 4'd0;
            m_cnt            <= 8'd0;
            busy             <= 1'b0;
            done             <= 1'b0;
            est_valid        <= 1'b0;
            sat_flag         <= 1'b0;
            have_iir         <= 1'b0;
            pilot_mode_r     <= 1'b0;
            stagger_idx_en_r <= 1'b0;
            sym_idx_r        <= 4'd0;
            iir_en_r         <= 1'b0;
            iir_commit_r     <= 1'b0;
            alpha_r          <= DEF_ALPHA_U16;
            lambda_r         <= DEF_LAMBDA_U16;
            s_acc_i          <= {ACC_W{1'b0}};
            s_acc_q          <= {ACC_W{1'b0}};
            for (j = 0; j < N_LANES; j = j + 1) begin
                acc_i[j] <= {ACC_W{1'b0}};
                acc_q[j] <= {ACC_W{1'b0}};
            end
            for (j = 0; j < N_CP; j = j + 1) begin
                cir_buf_i[j] <= {CIR_W{1'b0}};
                cir_buf_q[j] <= {CIR_W{1'b0}};
            end
            for (j = 0; j < N_ACTIVE; j = j + 1) begin
                obs_buf_i[j]   <= {DATA_W{1'b0}};
                obs_buf_q[j]   <= {DATA_W{1'b0}};
                h_out_buf_i[j] <= {DATA_W{1'b0}};
                h_out_buf_q[j] <= {DATA_W{1'b0}};
                h_iir_i[j]     <= {DATA_W{1'b0}};
                h_iir_q[j]     <= {DATA_W{1'b0}};
            end
        end else begin
            done <= 1'b0;

            case (st)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (sym_start) begin
                        pilot_mode_r     <= pilot_mode;
                        stagger_idx_en_r <= stagger_idx_en;
                        sym_idx_r        <= sym_idx;
                        iir_en_r         <= iir_en;
                        iir_commit_r     <= iir_commit;
                        alpha_r          <= clamp_q15(alpha_q15);
                        lambda_r         <= clamp_q15(iir_lambda_q15);
                        sat_flag         <= 1'b0;
                        est_valid        <= 1'b0;
                    end

                    eff_pilot = sym_start ? pilot_mode          : pilot_mode_r;
                    eff_stag  = sym_start ? stagger_idx_en      : stagger_idx_en_r;
                    eff_sym   = sym_start ? sym_idx             : sym_idx_r;
                    eff_alpha = sym_start ? clamp_q15(alpha_q15): alpha_r;

                    if (obs_valid) begin
                        eff_wr_en = 1'b0;
                        eff_idx   = 8'd0;
                        if (eff_pilot && eff_stag) begin
                            if (obs_idx < 8'd14) begin
                                eff_idx   = stagger_active_idx(obs_idx[3:0], eff_sym);
                                eff_wr_en = 1'b1;
                            end
                        end else if (obs_idx < N_ACTIVE) begin
                            eff_idx   = obs_idx;
                            eff_wr_en = 1'b1;
                        end

                        if (eff_wr_en) begin
                            if (eff_pilot) begin
                                obs_buf_i[eff_idx] <= blend_q15(obs_buf_i[eff_idx], obs_i, eff_alpha);
                                obs_buf_q[eff_idx] <= blend_q15(obs_buf_q[eff_idx], obs_q, eff_alpha);
                            end else begin
                                obs_buf_i[eff_idx] <= obs_i;
                                obs_buf_q[eff_idx] <= obs_q;
                            end
                        end
                    end

                    if ((obs_valid && obs_last) || smooth_start) begin
                        busy  <= 1'b1;
                        grp   <= 4'd0;
                        m_cnt <= 8'd0;
                        for (j = 0; j < N_LANES; j = j + 1) begin
                            acc_i[j] <= {ACC_W{1'b0}};
                            acc_q[j] <= {ACC_W{1'b0}};
                        end
                        st <= S_ANAL;
                    end
                end

                S_ANAL: begin
                    m_sym = (m_cnt < N_HALF) ? m_cnt : (N_ACTIVE - 1 - m_cnt);
                    oi    = obs_buf_i[m_cnt];
                    oq    = obs_buf_q[m_cnt];
                    for (lane = 0; lane < N_LANES; lane = lane + 1) begin
                        n_idx = grp * N_LANES + lane;
                        if (n_idx < N_CP) begin
                            pword = pinv_rom[n_idx * N_HALF + m_sym];
                            p_re  = $signed(pword[2*COEFF_W-1:COEFF_W]);
                            p_im  = (m_cnt < N_HALF) ? $signed(pword[COEFF_W-1:0])
                                                     : -$signed(pword[COEFF_W-1:0]);
                            pr_i  = $signed({{(ACC_W-DATA_W){oi[DATA_W-1]}}, oi})
                                  * $signed({{(ACC_W-COEFF_W){p_re[COEFF_W-1]}}, p_re})
                                  - $signed({{(ACC_W-DATA_W){oq[DATA_W-1]}}, oq})
                                  * $signed({{(ACC_W-COEFF_W){p_im[COEFF_W-1]}}, p_im});
                            pr_q  = $signed({{(ACC_W-DATA_W){oi[DATA_W-1]}}, oi})
                                  * $signed({{(ACC_W-COEFF_W){p_im[COEFF_W-1]}}, p_im})
                                  + $signed({{(ACC_W-DATA_W){oq[DATA_W-1]}}, oq})
                                  * $signed({{(ACC_W-COEFF_W){p_re[COEFF_W-1]}}, p_re});
                            acc_i[lane] <= acc_i[lane] + pr_i;
                            acc_q[lane] <= acc_q[lane] + pr_q;
                        end
                    end
                    if (m_cnt == N_ACTIVE - 1) begin
                        st <= S_ANAL_WR;
                    end else begin
                        m_cnt <= m_cnt + 8'd1;
                    end
                end

                S_ANAL_WR: begin
                    for (lane = 0; lane < N_LANES; lane = lane + 1) begin
                        n_idx = grp * N_LANES + lane;
                        if (n_idx < N_CP) begin
                            cchk_i = sat_cir_check(rha_shift(acc_i[lane], SH_ANAL));
                            cchk_q = sat_cir_check(rha_shift(acc_q[lane], SH_ANAL));
                            cir_buf_i[n_idx] <= cchk_i[CIR_W-1:0];
                            cir_buf_q[n_idx] <= cchk_q[CIR_W-1:0];
                            if (cchk_i[CIR_W] || cchk_q[CIR_W])
                                sat_flag <= 1'b1;
                        end
                        acc_i[lane] <= {ACC_W{1'b0}};
                        acc_q[lane] <= {ACC_W{1'b0}};
                    end
                    m_cnt <= 8'd0;
                    if (grp == N_GRP - 1) begin
                        grp     <= 4'd0;
                        s_acc_i <= {ACC_W{1'b0}};
                        s_acc_q <= {ACC_W{1'b0}};
                        st      <= S_SYNTH;
                    end else begin
                        grp <= grp + 4'd1;
                        st  <= S_ANAL;
                    end
                end

                S_SYNTH: begin
                    k_bin = (m_cnt < N_HALF) ? ($signed({1'b0, m_cnt}) - 9'sd92)
                                             : ($signed({1'b0, m_cnt}) - 9'sd91);
                    sum_r = s_acc_i;
                    sum_i = s_acc_q;
                    for (lane = 0; lane < N_LANES; lane = lane + 1) begin
                        n_idx = grp * N_LANES + lane;
                        if (n_idx < N_CP) begin
                            tw_prod = k_bin * n_idx;
                            tw_addr = tw_prod[7:0];
                            tword   = tw_rom[tw_addr];
                            tw_re   = $signed(tword[2*TW_W-1:TW_W]);
                            tw_im   = $signed(tword[TW_W-1:0]);
                            ci      = cir_buf_i[n_idx];
                            cq      = cir_buf_q[n_idx];
                            pr_i    = $signed({{(ACC_W-CIR_W){ci[CIR_W-1]}}, ci})
                                    * $signed({{(ACC_W-TW_W){tw_re[TW_W-1]}}, tw_re})
                                    - $signed({{(ACC_W-CIR_W){cq[CIR_W-1]}}, cq})
                                    * $signed({{(ACC_W-TW_W){tw_im[TW_W-1]}}, tw_im});
                            pr_q    = $signed({{(ACC_W-CIR_W){ci[CIR_W-1]}}, ci})
                                    * $signed({{(ACC_W-TW_W){tw_im[TW_W-1]}}, tw_im})
                                    + $signed({{(ACC_W-CIR_W){cq[CIR_W-1]}}, cq})
                                    * $signed({{(ACC_W-TW_W){tw_re[TW_W-1]}}, tw_re});
                            sum_r   = sum_r + pr_i;
                            sum_i   = sum_i + pr_q;
                        end
                    end
                    s_acc_i <= sum_r;
                    s_acc_q <= sum_i;
                    if (grp == N_GRP - 1) begin
                        st <= S_SYNTH_WR;
                    end else begin
                        grp <= grp + 4'd1;
                    end
                end

                S_SYNTH_WR: begin
                    dchk_i = sat_data_check(rha_shift(s_acc_i, SH_SYNTH));
                    dchk_q = sat_data_check(rha_shift(s_acc_q, SH_SYNTH));
                    he_i   = dchk_i[DATA_W-1:0];
                    he_q   = dchk_q[DATA_W-1:0];
                    if (dchk_i[DATA_W] || dchk_q[DATA_W])
                        sat_flag <= 1'b1;

                    obs_buf_i[m_cnt] <= he_i;
                    obs_buf_q[m_cnt] <= he_q;

                    if (iir_en_r && have_iir) begin
                        he_out_i = blend_q15(h_iir_i[m_cnt], he_i, 16'd32768 - lambda_r);
                        he_out_q = blend_q15(h_iir_q[m_cnt], he_q, 16'd32768 - lambda_r);
                    end else begin
                        he_out_i = he_i;
                        he_out_q = he_q;
                    end

                    h_out_buf_i[m_cnt] <= he_out_i;
                    h_out_buf_q[m_cnt] <= he_out_q;
                    if (iir_commit_r) begin
                        h_iir_i[m_cnt] <= he_out_i;
                        h_iir_q[m_cnt] <= he_out_q;
                    end

                    grp     <= 4'd0;
                    s_acc_i <= {ACC_W{1'b0}};
                    s_acc_q <= {ACC_W{1'b0}};
                    if (m_cnt == N_ACTIVE - 1) begin
                        if (iir_commit_r)
                            have_iir <= 1'b1;
                        st <= S_DONE;
                    end else begin
                        m_cnt <= m_cnt + 8'd1;
                        st    <= S_SYNTH;
                    end
                end

                S_DONE: begin
                    done      <= 1'b1;
                    est_valid <= 1'b1;
                    busy      <= 1'b0;
                    st        <= S_IDLE;
                end

                default: begin
                    st   <= S_IDLE;
                    busy <= 1'b0;
                end
            endcase
        end
    end
endmodule
`default_nettype wire
