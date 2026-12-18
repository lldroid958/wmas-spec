// =============================================================================
// tpdf_prng.sv — WMAS M2 FPGA RTL (NEW file; does not touch frozen spec layers)
// Bit-exact to reference/wmas_ref/tpdf_prng.py @ v6.3-rev1-m2-freeze:
//   * 32-bit xorshift32, shifts (13, 17, 5)                      [GAP-3 closed]
//   * SplitMix32/fmix32 per-stream seed from (0x12345678, stream_id),
//     zero-state guard 0x9E3779B9
//   * 16-draw warm-up discarded at init; NEVER reseeded in operation
//     (init_start SHALL only be pulsed at stream initialization; C3 ADPCM
//      sync resets MUST NOT touch this module)
//   * TPDF variate = u1 + u2, two CONSECUTIVE draws, upper-16-bit Q16 slice:
//     tpdf_q16 = hi(u1) + hi(u2) - 65536  (Q16, i.e. value = tpdf_q16 / 65536,
//     range [-65536, +65534] => dither in [-1.0, +1.0) output LSB)
// All frozen constants are localparams (params/band0_bfp.yaml). Changing them
// breaks conformance. Init uses a shared 32-cycle shift-add multiplier (0 DSP).
// Latency: init_start -> init_done = 117 cycles; pair_stb -> tpdf_valid = 1.
// =============================================================================
`default_nettype none
module tpdf_prng #(
    parameter logic [31:0] BASE_SEED = 32'h12345678  // tpdf_prng_seed (frozen)
) (
    input  wire               clk,
    input  wire               rst_n,        // sync, active-low (ASSUMPTION A4)
    input  wire               init_start,   // pulse ONCE at stream init only
    input  wire  [31:0]       init_stream_id, // DL: 4*ch+band (0..7); UL: band (0..3)
    output wire               init_done,    // high in RUN
    output wire               busy,         // init sequence in progress
    input  wire               draw_stb,     // single xorshift32 advance (RUN only)
    input  wire               pair_stb,     // two-draw TPDF advance (RUN only; priority over draw_stb)
    output reg  signed [16:0] tpdf_q16,     // Q16 TPDF variate, valid with tpdf_valid
    output reg                tpdf_valid,   // 1-cycle pulse, 1 cycle after pair_stb
    output wire [31:0]        state_o       // current xorshift32 state (debug/TB)
);

    // ---- frozen constants (C §5.1, params/band0_bfp.yaml) --------------------
    localparam logic [31:0] K_ID       = 32'h9E3779B9; // SplitMix32 gamma / zero guard
    localparam logic [31:0] K_MIX1     = 32'h85EBCA6B; // fmix32 multiply 1
    localparam logic [31:0] K_MIX2     = 32'hC2B2AE35; // fmix32 multiply 2
    localparam integer      WARMUP     = 16;           // tpdf_prng_warmup_draws
    localparam integer      S1 = 13, S2 = 17, S3 = 5;  // tpdf_prng_shifts

    localparam [3:0] S_IDLE   = 4'd0, S_MUL_ID = 4'd1, S_X16A = 4'd2,
                     S_MUL1   = 4'd3, S_X13    = 4'd4, S_MUL2 = 4'd5,
                     S_X16B   = 4'd6, S_GUARD  = 4'd7, S_WARM = 4'd8,
                     S_RUN    = 4'd9;

    reg [3:0]  st;
    reg [31:0] z;                 // fmix32 working register
    reg [31:0] m_a, m_b, m_acc;   // shift-add multiplier (mod 2^32 by truncation)
    reg [4:0]  m_cnt;
    reg [3:0]  w_cnt;
    reg [31:0] state;

    // xorshift32: x ^= x<<13; x ^= x>>17; x ^= x<<5  (32-bit truncation implicit)
    function automatic [31:0] xs32(input [31:0] s);
        reg [31:0] t;
        begin
            t    = s ^ (s << S1);
            t    = t ^ (t >> S2);
            t    = t ^ (t << S3);
            xs32 = t;
        end
    endfunction

    // Two consecutive draws, unrolled combinationally (u1 then u2)
    wire [31:0] u1 = xs32(state);
    wire [31:0] u2 = xs32(u1);

    assign init_done = (st == S_RUN);
    assign busy      = (st != S_IDLE) && (st != S_RUN);
    assign state_o   = state;

    always @(posedge clk) begin
        if (!rst_n) begin
            st <= S_IDLE; z <= 32'd0;
            m_a <= 32'd0; m_b <= 32'd0; m_acc <= 32'd0; m_cnt <= 5'd0;
            w_cnt <= 4'd0; state <= 32'd0;
            tpdf_q16 <= 17'sd0; tpdf_valid <= 1'b0;
        end else begin
            tpdf_valid <= 1'b0;
            if (init_start) begin
                // z = (BASE_SEED + stream_id * K_ID) mod 2^32, via shift-add
                st <= S_MUL_ID; m_a <= K_ID; m_b <= init_stream_id;
                m_acc <= 32'd0; m_cnt <= 5'd0;
            end else begin
                case (st)
                    S_IDLE: ; // wait for init_start; state stays 0 (xorshift never runs pre-init)

                    S_MUL_ID, S_MUL1, S_MUL2: begin
                        m_acc <= m_acc + (m_b[0] ? m_a : 32'd0);
                        m_a   <= {m_a[30:0], 1'b0};
                        m_b   <= {1'b0, m_b[31:1]};
                        if (m_cnt == 5'd31) begin
                            case (st)
                                S_MUL_ID: begin
                                    z  <= BASE_SEED + m_acc + (m_b[0] ? m_a : 32'd0);
                                    st <= S_X16A;
                                end
                                S_MUL1: begin
                                    z  <= m_acc + (m_b[0] ? m_a : 32'd0);
                                    st <= S_X13;
                                end
                                default: begin // S_MUL2
                                    z  <= m_acc + (m_b[0] ? m_a : 32'd0);
                                    st <= S_X16B;
                                end
                            endcase
                        end else begin
                            m_cnt <= m_cnt + 5'd1;
                        end
                    end

                    // NOTE: multiplier operand is the POST-xor z (matches reference order)
                    S_X16A: begin
                        z <= z ^ (z >> 16);
                        m_a <= K_MIX1; m_b <= z ^ (z >> 16);
                        m_acc <= 32'd0; m_cnt <= 5'd0; st <= S_MUL1;
                    end
                    S_X13: begin
                        z <= z ^ (z >> 13);
                        m_a <= K_MIX2; m_b <= z ^ (z >> 13);
                        m_acc <= 32'd0; m_cnt <= 5'd0; st <= S_MUL2;
                    end
                    S_X16B: begin
                        z <= z ^ (z >> 16); st <= S_GUARD;
                    end
                    S_GUARD: begin
                        state <= (z == 32'd0) ? K_ID : z;  // zero-state lockup guard
                        w_cnt <= 4'd0; st <= S_WARM;
                    end
                    S_WARM: begin
                        state <= xs32(state);              // discard WARMUP draws
                        if (w_cnt == 4'(WARMUP-1)) st <= S_RUN;
                        else w_cnt <= w_cnt + 4'd1;
                    end
                    S_RUN: begin
                        if (pair_stb) begin
                            state    <= u2;
                            tpdf_q16 <= $signed({1'b0, u1[31:16]} +
                                                {1'b0, u2[31:16]} - 17'd65536);
                            tpdf_valid <= 1'b1;
                        end else if (draw_stb) begin
                            state <= u1;
                        end
                    end
                    default: st <= S_IDLE;
                endcase
            end
        end
    end
endmodule
`default_nettype wire
