// Standalone Icarus 12.0-compatible testbench for WMAS PHY K=7 FEC:
//   rtl/phy_conv_enc_k7.sv + rtl/phy_viterbi_k7.sv
//
// Checks:
//   1. Noiseless round-trip across R=1/2, R=2/3, R=3/4 at WMAS block lengths
//      (DL 384/400/426/480, UL 187, DL ctrl 80, edge T=7, append_tail=0,
//       reserved rate 2'b11 -> R=1/2, truncated term_zero=0, and LLR_W=3).
//   2. Bit-exact golden frames checked externally by tb/test_phy_fec_k7.py
//      against tools/study_dl_fec_short_block.py.
//   3. Soft-error correction under hard flips, burst erasures (LLR=0),
//      weak-wrong soft LLRs (4 errors at R=3/4 where hard decoding fails),
//      and two's-complement -8 -> -7 clamp saturation.
//   4. Cycle-counted decode latency <= 35 us (1400 cycles @ 40.000 MHz) and
//      encode latency <= 20 us (800 cycles @ 40.000 MHz).
//   5. Backpressure / bubble gaps, early truncation & overflow clamping
//      (out_trunc=1), mid-block reset recovery (LOAD/TB/OUT/TAIL), and
//      continuous zero-X monitoring on all DUT outputs.
`timescale 1ns/1ps
`default_nettype none
module tb_phy_fec_k7;
    localparam integer CLK_PERIOD_NS = 25;   // 40.000 MHz (latency_budget.yaml)
    localparam integer MAX_DEC_CYC   = 1400; // 35.000 us @ 40.000 MHz
    localparam integer MAX_ENC_CYC   = 800;  // 20.000 us @ 40.000 MHz
    localparam integer MAX_BITS      = 512;
    localparam integer MAX_CODED     = 1024;

    localparam [1:0] R12 = 2'b00;
    localparam [1:0] R23 = 2'b01;
    localparam [1:0] R34 = 2'b10;
    localparam [1:0] RRS = 2'b11;

    reg clk;
    initial clk = 1'b0;
    always #(CLK_PERIOD_NS / 2.0) clk = ~clk;

    integer cyc_cnt;
    always @(posedge clk) cyc_cnt <= cyc_cnt + 1;

    // ------------------------------------------------------------------
    // DUT 1: encoder (default POLY_A=171o, POLY_B=133o)
    // ------------------------------------------------------------------
    reg        rst_n;
    reg  [1:0] enc_rate_sel;
    reg        enc_append_tail;
    reg        enc_in_valid;
    wire       enc_in_ready;
    reg        enc_in_bit;
    reg        enc_in_last;
    wire       enc_out_valid;
    reg        enc_out_ready;
    wire       enc_out_bit;
    wire       enc_out_last;
    wire       enc_busy;

    phy_conv_enc_k7 u_enc (
        .clk         (clk),
        .rst_n       (rst_n),
        .rate_sel    (enc_rate_sel),
        .append_tail (enc_append_tail),
        .in_valid    (enc_in_valid),
        .in_ready    (enc_in_ready),
        .in_bit      (enc_in_bit),
        .in_last     (enc_in_last),
        .out_valid   (enc_out_valid),
        .out_ready   (enc_out_ready),
        .out_bit     (enc_out_bit),
        .out_last    (enc_out_last),
        .busy        (enc_busy)
    );

    // ------------------------------------------------------------------
    // DUT 2: decoder, default LLR_W=4 ([-7..+7]), MAX_BLOCK_LEN=512
    // ------------------------------------------------------------------
    reg  [1:0]        dec_rate_sel;
    reg               dec_term_zero;
    reg               dec_in_valid;
    wire              dec_in_ready;
    reg  signed [3:0] dec_in_llr;
    reg               dec_in_last;
    wire              dec_out_valid;
    reg               dec_out_ready;
    wire              dec_out_bit;
    wire              dec_out_last;
    wire              dec_out_trunc;
    wire              dec_busy;

    phy_viterbi_k7 #(
        .LLR_W         (4),
        .MAX_BLOCK_LEN (512)
    ) u_dec4 (
        .clk       (clk),
        .rst_n     (rst_n),
        .rate_sel  (dec_rate_sel),
        .term_zero (dec_term_zero),
        .in_valid  (dec_in_valid),
        .in_ready  (dec_in_ready),
        .in_llr    (dec_in_llr),
        .in_last   (dec_in_last),
        .out_valid (dec_out_valid),
        .out_ready (dec_out_ready),
        .out_bit   (dec_out_bit),
        .out_last  (dec_out_last),
        .out_trunc (dec_out_trunc),
        .busy      (dec_busy)
    );

    // ------------------------------------------------------------------
    // DUT 3: decoder, LLR_W=3 ([-3..+3], B §8 literal), MAX_BLOCK_LEN=384
    // ------------------------------------------------------------------
    reg  [1:0]        dec3_rate_sel;
    reg               dec3_term_zero;
    reg               dec3_in_valid;
    wire              dec3_in_ready;
    reg  signed [2:0] dec3_in_llr;
    reg               dec3_in_last;
    wire              dec3_out_valid;
    reg               dec3_out_ready;
    wire              dec3_out_bit;
    wire              dec3_out_last;
    wire              dec3_out_trunc;
    wire              dec3_busy;

    phy_viterbi_k7 #(
        .LLR_W         (3),
        .MAX_BLOCK_LEN (384)
    ) u_dec3 (
        .clk       (clk),
        .rst_n     (rst_n),
        .rate_sel  (dec3_rate_sel),
        .term_zero (dec3_term_zero),
        .in_valid  (dec3_in_valid),
        .in_ready  (dec3_in_ready),
        .in_llr    (dec3_in_llr),
        .in_last   (dec3_in_last),
        .out_valid (dec3_out_valid),
        .out_ready (dec3_out_ready),
        .out_bit   (dec3_out_bit),
        .out_last  (dec3_out_last),
        .out_trunc (dec3_out_trunc),
        .busy      (dec3_busy)
    );

    // ------------------------------------------------------------------
    // Continuous X-propagation monitor (active once initial reset completes)
    // ------------------------------------------------------------------
    reg xmon_en;
    integer err_cnt;
    integer x_err_cnt;

    always @(posedge clk) begin
        if (xmon_en) begin
            if ((^{enc_in_ready, enc_out_valid, enc_out_bit,
                   enc_out_last, enc_busy}) === 1'bx) begin
                $display("FAIL: X/Z on u_enc outputs at cycle %0d", cyc_cnt);
                x_err_cnt = x_err_cnt + 1;
                err_cnt   = err_cnt + 1;
            end
            if ((^{dec_in_ready, dec_out_valid, dec_out_bit,
                   dec_out_last, dec_out_trunc, dec_busy}) === 1'bx) begin
                $display("FAIL: X/Z on u_dec4 outputs at cycle %0d", cyc_cnt);
                x_err_cnt = x_err_cnt + 1;
                err_cnt   = err_cnt + 1;
            end
            if ((^{dec3_in_ready, dec3_out_valid, dec3_out_bit,
                   dec3_out_last, dec3_out_trunc, dec3_busy}) === 1'bx) begin
                $display("FAIL: X/Z on u_dec3 outputs at cycle %0d", cyc_cnt);
                x_err_cnt = x_err_cnt + 1;
                err_cnt   = err_cnt + 1;
            end
        end
    end

    // Watchdog (200,000 cycles = 5 ms @ 40 MHz)
    initial begin
        #5000000;
        $display("FAIL: watchdog timeout at cycle %0d", cyc_cnt);
        $finish;
    end

    // ------------------------------------------------------------------
    // Shared buffers & coverage counters
    // ------------------------------------------------------------------
    reg        tx_info   [0:MAX_BITS-1];
    reg        coded_buf [0:MAX_CODED-1];
    reg signed [3:0] llr4_buf [0:MAX_CODED-1];
    reg signed [2:0] llr3_buf [0:MAX_CODED-1];
    reg        rx_bits   [0:MAX_BITS-1];

    integer cov_rt;
    integer cov_soft;
    integer cov_lat;
    integer cov_rst;
    integer cov_edge;
    integer cov_golden;

    integer last_enc_len;
    integer last_enc_cyc;
    integer last_dec_len;
    integer last_dec_e2e;
    integer last_dec_post;
    integer last_dec_trunc;

    // ------------------------------------------------------------------
    // Deterministic LFSR helper (32-bit Galois)
    // ------------------------------------------------------------------
    task automatic fill_lfsr_info(
        input integer seed,
        input integer payload_len,
        input integer zero_tail
    );
        reg [31:0] s;
        integer i;
        begin
            s = seed;
            if (s == 32'd0) s = 32'hACE1_2026;
            for (i = 0; i < payload_len; i = i + 1) begin
                tx_info[i] = s[0];
                if (s[0]) s = (s >> 1) ^ 32'h8020_0003;
                else      s = (s >> 1);
            end
            if (zero_tail) begin
                for (i = payload_len; i < payload_len + 6; i = i + 1)
                    tx_info[i] = 1'b0;
            end
        end
    endtask

    task automatic coded_to_llr4_clean(input integer n_coded);
        integer i;
        begin
            for (i = 0; i < n_coded; i = i + 1)
                llr4_buf[i] = coded_buf[i] ? -4'sd7 : 4'sd7;
        end
    endtask

    task automatic coded_to_llr3_clean(input integer n_coded);
        integer i;
        begin
            for (i = 0; i < n_coded; i = i + 1)
                llr3_buf[i] = coded_buf[i] ? -3'sd3 : 3'sd3;
        end
    endtask

    // ------------------------------------------------------------------
    // Reset task (checks zero outputs immediately after reset)
    // ------------------------------------------------------------------
    task automatic apply_reset(input integer n_cyc);
        integer i;
        begin
            enc_in_valid    = 1'b0;
            enc_in_bit      = 1'b0;
            enc_in_last     = 1'b0;
            enc_out_ready   = 1'b1;
            dec_in_valid    = 1'b0;
            dec_in_llr      = 4'sd0;
            dec_in_last     = 1'b0;
            dec_out_ready   = 1'b1;
            dec3_in_valid   = 1'b0;
            dec3_in_llr     = 3'sd0;
            dec3_in_last    = 1'b0;
            dec3_out_ready  = 1'b1;
            rst_n           = 1'b0;
            for (i = 0; i < n_cyc; i = i + 1) @(posedge clk);
            #1;
            if (enc_out_valid !== 1'b0 || enc_out_bit !== 1'b0 ||
                enc_out_last  !== 1'b0 || enc_busy    !== 1'b0 ||
                enc_in_ready  !== 1'b1) begin
                $display("FAIL: u_enc reset state mismatch");
                err_cnt = err_cnt + 1;
            end
            if (dec_out_valid !== 1'b0 || dec_out_bit   !== 1'b0 ||
                dec_out_last  !== 1'b0 || dec_out_trunc !== 1'b0 ||
                dec_busy      !== 1'b0 || dec_in_ready  !== 1'b1) begin
                $display("FAIL: u_dec4 reset state mismatch");
                err_cnt = err_cnt + 1;
            end
            if (dec3_out_valid !== 1'b0 || dec3_out_bit   !== 1'b0 ||
                dec3_out_last  !== 1'b0 || dec3_out_trunc !== 1'b0 ||
                dec3_busy      !== 1'b0 || dec3_in_ready  !== 1'b1) begin
                $display("FAIL: u_dec3 reset state mismatch");
                err_cnt = err_cnt + 1;
            end
            @(negedge clk);
            rst_n   = 1'b1;
            xmon_en = 1'b1;
        end
    endtask

    // ------------------------------------------------------------------
    // Streaming encode task (supports optional input bubbles & backpressure)
    // ------------------------------------------------------------------
    task automatic run_encode(
        input [1:0]   rate,
        input         append_tail,
        input integer n_in_bits,
        input integer stall_mod
    );
        integer idx_in;
        integer idx_out;
        integer first_cyc;
        integer last_cyc;
        integer stall_cnt;
        reg     in_done;
        reg     out_done;
        reg     saw_first;
        begin
            idx_in       = 0;
            idx_out      = 0;
            first_cyc    = 0;
            last_cyc     = 0;
            stall_cnt    = 0;
            in_done      = 1'b0;
            out_done     = 1'b0;
            saw_first    = 1'b0;
            enc_rate_sel    = rate;
            enc_append_tail = append_tail;
            enc_in_valid    = 1'b0;
            enc_in_bit      = 1'b0;
            enc_in_last     = 1'b0;
            enc_out_ready   = 1'b1;

            while (!out_done) begin
                @(negedge clk);
                stall_cnt = stall_cnt + 1;
                if (stall_mod > 0 && ((stall_cnt % stall_mod) == 0))
                    enc_out_ready = 1'b0;
                else
                    enc_out_ready = 1'b1;

                if (!in_done && !(stall_mod > 0 && ((stall_cnt % (stall_mod + 2)) == 0))) begin
                    enc_in_valid = 1'b1;
                    enc_in_bit   = tx_info[idx_in];
                    enc_in_last  = (idx_in == (n_in_bits - 1));
                end else begin
                    enc_in_valid = 1'b0;
                    enc_in_bit   = 1'b0;
                    enc_in_last  = 1'b0;
                end

                @(posedge clk);
                if (enc_in_valid && enc_in_ready) begin
                    if (!saw_first) begin
                        first_cyc = cyc_cnt;
                        saw_first = 1'b1;
                    end
                    if (enc_in_last)
                        in_done = 1'b1;
                    idx_in = idx_in + 1;
                end
                if (enc_out_valid && enc_out_ready) begin
                    if (idx_out < MAX_CODED)
                        coded_buf[idx_out] = enc_out_bit;
                    idx_out = idx_out + 1;
                    if (enc_out_last) begin
                        last_cyc = cyc_cnt;
                        out_done = 1'b1;
                    end
                end
            end

            @(negedge clk);
            enc_in_valid  = 1'b0;
            enc_in_bit    = 1'b0;
            enc_in_last   = 1'b0;
            enc_out_ready = 1'b1;

            last_enc_len = idx_out;
            last_enc_cyc = (last_cyc - first_cyc) + 1;
        end
    endtask

    // ------------------------------------------------------------------
    // Streaming decode task for u_dec4 (LLR_W=4)
    // ------------------------------------------------------------------
    task automatic run_decode4(
        input [1:0]   rate,
        input         term_zero,
        input integer n_llr,
        input integer stall_mod
    );
        integer idx_in;
        integer idx_out;
        integer first_in_cyc;
        integer last_in_cyc;
        integer last_out_cyc;
        integer stall_cnt;
        reg     in_done;
        reg     out_done;
        begin
            idx_in       = 0;
            idx_out      = 0;
            first_in_cyc = 0;
            last_in_cyc  = 0;
            last_out_cyc = 0;
            stall_cnt    = 0;
            in_done      = 1'b0;
            out_done     = 1'b0;
            last_dec_trunc = 0;

            dec_rate_sel  = rate;
            dec_term_zero = term_zero;
            dec_in_valid  = 1'b0;
            dec_in_llr    = 4'sd0;
            dec_in_last   = 1'b0;
            dec_out_ready = 1'b1;

            while (!out_done) begin
                @(negedge clk);
                stall_cnt = stall_cnt + 1;
                if (stall_mod > 0 && ((stall_cnt % stall_mod) == 0))
                    dec_out_ready = 1'b0;
                else
                    dec_out_ready = 1'b1;

                if (!in_done && !(stall_mod > 0 && ((stall_cnt % (stall_mod + 3)) == 0))) begin
                    dec_in_valid = 1'b1;
                    dec_in_llr   = llr4_buf[idx_in];
                    dec_in_last  = (idx_in == (n_llr - 1));
                end else begin
                    dec_in_valid = 1'b0;
                    dec_in_llr   = 4'sd0;
                    dec_in_last  = 1'b0;
                end

                @(posedge clk);
                if (dec_in_valid && dec_in_ready) begin
                    if (idx_in == 0)
                        first_in_cyc = cyc_cnt;
                    if (dec_in_last) begin
                        last_in_cyc = cyc_cnt;
                        in_done     = 1'b1;
                    end
                    idx_in = idx_in + 1;
                end
                if (dec_out_valid && dec_out_ready) begin
                    if (idx_out < MAX_BITS)
                        rx_bits[idx_out] = dec_out_bit;
                    if (dec_out_trunc)
                        last_dec_trunc = 1;
                    idx_out = idx_out + 1;
                    if (dec_out_last) begin
                        last_out_cyc = cyc_cnt;
                        out_done     = 1'b1;
                    end
                end
            end

            @(negedge clk);
            dec_in_valid  = 1'b0;
            dec_in_llr    = 4'sd0;
            dec_in_last   = 1'b0;
            dec_out_ready = 1'b1;

            last_dec_len  = idx_out;
            last_dec_e2e  = (last_out_cyc - first_in_cyc) + 1;
            last_dec_post = (last_out_cyc - last_in_cyc);
        end
    endtask

    // ------------------------------------------------------------------
    // Streaming decode task for u_dec3 (LLR_W=3)
    // ------------------------------------------------------------------
    task automatic run_decode3(
        input [1:0]   rate,
        input         term_zero,
        input integer n_llr
    );
        integer idx_in;
        integer idx_out;
        integer first_in_cyc;
        integer last_in_cyc;
        integer last_out_cyc;
        reg     in_done;
        reg     out_done;
        begin
            idx_in       = 0;
            idx_out      = 0;
            first_in_cyc = 0;
            last_in_cyc  = 0;
            last_out_cyc = 0;
            in_done      = 1'b0;
            out_done     = 1'b0;
            last_dec_trunc = 0;

            dec3_rate_sel  = rate;
            dec3_term_zero = term_zero;
            dec3_in_valid  = 1'b0;
            dec3_in_llr    = 3'sd0;
            dec3_in_last   = 1'b0;
            dec3_out_ready = 1'b1;

            while (!out_done) begin
                @(negedge clk);
                if (!in_done) begin
                    dec3_in_valid = 1'b1;
                    dec3_in_llr   = llr3_buf[idx_in];
                    dec3_in_last  = (idx_in == (n_llr - 1));
                end else begin
                    dec3_in_valid = 1'b0;
                    dec3_in_llr   = 3'sd0;
                    dec3_in_last  = 1'b0;
                end

                @(posedge clk);
                if (dec3_in_valid && dec3_in_ready) begin
                    if (idx_in == 0)
                        first_in_cyc = cyc_cnt;
                    if (dec3_in_last) begin
                        last_in_cyc = cyc_cnt;
                        in_done     = 1'b1;
                    end
                    idx_in = idx_in + 1;
                end
                if (dec3_out_valid && dec3_out_ready) begin
                    if (idx_out < MAX_BITS)
                        rx_bits[idx_out] = dec3_out_bit;
                    if (dec3_out_trunc)
                        last_dec_trunc = 1;
                    idx_out = idx_out + 1;
                    if (dec3_out_last) begin
                        last_out_cyc = cyc_cnt;
                        out_done     = 1'b1;
                    end
                end
            end

            @(negedge clk);
            dec3_in_valid  = 1'b0;
            dec3_in_llr    = 3'sd0;
            dec3_in_last   = 1'b0;
            dec3_out_ready = 1'b1;

            last_dec_len  = idx_out;
            last_dec_e2e  = (last_out_cyc - first_in_cyc) + 1;
            last_dec_post = (last_out_cyc - last_in_cyc);
        end
    endtask

    // ------------------------------------------------------------------
    // Comparison helper
    // ------------------------------------------------------------------
    task automatic check_bits(
        input [191:0] label,
        input integer n_bits,
        input integer exp_trunc
    );
        integer i;
        integer mis;
        begin
            mis = 0;
            if (last_dec_len != n_bits) begin
                $display("FAIL: %0s len got=%0d exp=%0d", label, last_dec_len, n_bits);
                err_cnt = err_cnt + 1;
            end else begin
                for (i = 0; i < n_bits; i = i + 1) begin
                    if (rx_bits[i] !== tx_info[i]) begin
                        if (mis < 5)
                            $display("FAIL: %0s bit %0d got=%b exp=%b",
                                     label, i, rx_bits[i], tx_info[i]);
                        mis = mis + 1;
                    end
                end
                if (mis > 0) begin
                    $display("FAIL: %0s total_bit_errors=%0d", label, mis);
                    err_cnt = err_cnt + 1;
                end
            end
            if (last_dec_trunc != exp_trunc) begin
                $display("FAIL: %0s trunc got=%0d exp=%0d",
                         label, last_dec_trunc, exp_trunc);
                err_cnt = err_cnt + 1;
            end
        end
    endtask

    task automatic print_coded_hex(input [63:0] tag, input integer n_coded);
        integer i;
        reg [3:0] nib;
        begin
            $write("GOLDEN_CODED %0s %0d ", tag, n_coded);
            for (i = 0; i < n_coded; i = i + 4) begin
                nib = 4'd0;
                if (i + 0 < n_coded) nib[3] = coded_buf[i + 0];
                if (i + 1 < n_coded) nib[2] = coded_buf[i + 1];
                if (i + 2 < n_coded) nib[1] = coded_buf[i + 2];
                if (i + 3 < n_coded) nib[0] = coded_buf[i + 3];
                $write("%01x", nib);
            end
            $write("\n");
        end
    endtask

    task automatic print_rx_hex(input [63:0] tag, input integer n_bits);
        integer i;
        reg [3:0] nib;
        begin
            $write("GOLDEN_DEC %0s %0d ", tag, n_bits);
            for (i = 0; i < n_bits; i = i + 4) begin
                nib = 4'd0;
                if (i + 0 < n_bits) nib[3] = rx_bits[i + 0];
                if (i + 1 < n_bits) nib[2] = rx_bits[i + 1];
                if (i + 2 < n_bits) nib[1] = rx_bits[i + 2];
                if (i + 3 < n_bits) nib[0] = rx_bits[i + 3];
                $write("%01x", nib);
            end
            $write("\n");
        end
    endtask

    task automatic roundtrip_case(
        input [191:0] label,
        input integer seed,
        input [1:0]   rate,
        input         append_tail,
        input integer payload_len,
        input integer exp_coded,
        input integer check_lat,
        input integer check_enc_lat,
        input integer stall_mod
    );
        integer total_t;
        begin
            total_t = append_tail ? (payload_len + 6) : payload_len;
            fill_lfsr_info(seed, append_tail ? payload_len : (payload_len - 6), 1);
            run_encode(rate, append_tail, append_tail ? payload_len : payload_len, stall_mod);
            if (last_enc_len != exp_coded) begin
                $display("FAIL: %0s coded_len got=%0d exp=%0d",
                         label, last_enc_len, exp_coded);
                err_cnt = err_cnt + 1;
            end
            coded_to_llr4_clean(last_enc_len);
            run_decode4(rate, 1'b1, last_enc_len, stall_mod);
            check_bits(label, total_t, 0);
            cov_rt = cov_rt + 1;

            if (check_enc_lat) begin
                if (last_enc_cyc > MAX_ENC_CYC) begin
                    $display("FAIL: %0s enc_cyc=%0d > %0d",
                             label, last_enc_cyc, MAX_ENC_CYC);
                    err_cnt = err_cnt + 1;
                end
            end
            if (check_lat) begin
                $display("LATENCY %0s T=%0d N=%0d e2e_cyc=%0d post_cyc=%0d enc_cyc=%0d",
                         label, total_t, last_enc_len, last_dec_e2e,
                         last_dec_post, last_enc_cyc);
                if (last_dec_e2e > MAX_DEC_CYC) begin
                    $display("FAIL: %0s dec_e2e_cyc=%0d > %0d (35 us @ 40 MHz)",
                             label, last_dec_e2e, MAX_DEC_CYC);
                    err_cnt = err_cnt + 1;
                end
                cov_lat = cov_lat + 1;
            end
        end
    endtask

    // ------------------------------------------------------------------
    // Main test sequence
    // ------------------------------------------------------------------
    integer k;

    initial begin
        cyc_cnt    = 0;
        xmon_en    = 1'b0;
        err_cnt    = 0;
        x_err_cnt  = 0;
        cov_rt     = 0;
        cov_soft   = 0;
        cov_lat    = 0;
        cov_rst    = 0;
        cov_edge   = 0;
        cov_golden = 0;

        enc_rate_sel    = R12;
        enc_append_tail = 1'b1;
        enc_in_valid    = 1'b0;
        enc_in_bit      = 1'b0;
        enc_in_last     = 1'b0;
        enc_out_ready   = 1'b1;
        dec_rate_sel    = R12;
        dec_term_zero   = 1'b1;
        dec_in_valid    = 1'b0;
        dec_in_llr      = 4'sd0;
        dec_in_last     = 1'b0;
        dec_out_ready   = 1'b1;
        dec3_rate_sel   = R12;
        dec3_term_zero  = 1'b1;
        dec3_in_valid   = 1'b0;
        dec3_in_llr     = 3'sd0;
        dec3_in_last    = 1'b0;
        dec3_out_ready  = 1'b1;
        rst_n           = 1'b0;

        apply_reset(4);

        // 1. Noiseless round-trips + latency measurements (no stalls)
        roundtrip_case("DL384_R12", 32'h1357_9BDF, R12, 1'b1, 378, 768, 1, 1, 0);
        roundtrip_case("DL384_R23", 32'h2468_ACE1, R23, 1'b1, 378, 576, 1, 1, 0);
        roundtrip_case("DL384_R34", 32'h369C_F123, R34, 1'b1, 378, 512, 1, 1, 0);
        roundtrip_case("B400_R12",  32'h48C0_159D, R12, 1'b1, 394, 800, 1, 0, 0);
        roundtrip_case("DL426_R23", 32'h5AF1_3579, R23, 1'b1, 420, 639, 1, 0, 0);
        roundtrip_case("DL480_R34", 32'h6BD2_468A, R34, 1'b1, 474, 640, 1, 0, 0);
        roundtrip_case("UL187_R34", 32'h7CE3_579B, R34, 1'b1, 181, 250, 0, 0, 0);
        roundtrip_case("CTRL80_R12",32'h8DF4_68AC, R12, 1'b1,  74, 160, 0, 0, 0);
        roundtrip_case("MIN7_R12",  32'h9E05_79BD, R12, 1'b1,   1,  14, 0, 0, 0);
        roundtrip_case("MIN7_R23",  32'hAF16_8ACE, R23, 1'b1,   1,  11, 0, 0, 0);
        roundtrip_case("MIN7_R34",  32'hB027_9BDF, R34, 1'b1,   1,  10, 0, 0, 0);
        roundtrip_case("NOTAIL_R34",32'hC138_ACE0, R34, 1'b0, 384, 512, 0, 0, 0);
        roundtrip_case("RSRV_R12",  32'hD249_BDF1, RRS, 1'b1,  74, 160, 0, 0, 0);

        // Stalled / bubble-gap round-trip across UL R=3/4
        roundtrip_case("STALL_UL187_R34", 32'hE35A_CE02, R34, 1'b1, 181, 250, 0, 0, 4);
        cov_edge = cov_edge + 1;

        // 2. Golden reference vectors verified bit-exact by test_phy_fec_k7.py
        fill_lfsr_info(32'hCAFE_BABE, 378, 1);
        run_encode(R12, 1'b1, 378, 0);
        print_coded_hex("G_R12", last_enc_len);
        coded_to_llr4_clean(last_enc_len);
        run_decode4(R12, 1'b1, last_enc_len, 0);
        check_bits("G_R12", 384, 0);
        print_rx_hex("G_R12", 384);
        cov_golden = cov_golden + 1;

        fill_lfsr_info(32'hCAFE_BABE, 378, 1);
        run_encode(R23, 1'b1, 378, 0);
        print_coded_hex("G_R23", last_enc_len);
        coded_to_llr4_clean(last_enc_len);
        run_decode4(R23, 1'b1, last_enc_len, 0);
        check_bits("G_R23", 384, 0);
        print_rx_hex("G_R23", 384);
        cov_golden = cov_golden + 1;

        fill_lfsr_info(32'hCAFE_BABE, 378, 1);
        run_encode(R34, 1'b1, 378, 0);
        print_coded_hex("G_R34", last_enc_len);
        coded_to_llr4_clean(last_enc_len);
        run_decode4(R34, 1'b1, last_enc_len, 0);
        check_bits("G_R34", 384, 0);
        print_rx_hex("G_R34", 384);
        cov_golden = cov_golden + 1;

        // 3. Soft-error correction, erasures, weak-wrong soft win, and -8 clamp
        // 3a. R=1/2: 3 hard flips + 5 erasures
        fill_lfsr_info(32'h1122_3344, 378, 1);
        run_encode(R12, 1'b1, 378, 0);
        coded_to_llr4_clean(last_enc_len);
        llr4_buf[40]  = -llr4_buf[40];
        llr4_buf[210] = -llr4_buf[210];
        llr4_buf[500] = -llr4_buf[500];
        for (k = 100; k < 105; k = k + 1) llr4_buf[k] = 4'sd0;
        // Exercise asymmetric two's-complement -8 clamp on transmitted 1 bits
        for (k = 0; k < last_enc_len; k = k + 1)
            if (coded_buf[k] && (k > 600)) llr4_buf[k] = -4'sd8;
        run_decode4(R12, 1'b1, last_enc_len, 0);
        check_bits("SOFT_R12_FLIP_ERAS", 384, 0);
        cov_soft = cov_soft + 1;

        // 3b. R=2/3: 2 hard flips + 3 erasures
        fill_lfsr_info(32'h5566_7788, 378, 1);
        run_encode(R23, 1'b1, 378, 0);
        coded_to_llr4_clean(last_enc_len);
        llr4_buf[60]  = -llr4_buf[60];
        llr4_buf[300] = -llr4_buf[300];
        for (k = 150; k < 153; k = k + 1) llr4_buf[k] = 4'sd0;
        run_decode4(R23, 1'b1, last_enc_len, 0);
        check_bits("SOFT_R23_FLIP_ERAS", 384, 0);
        cov_soft = cov_soft + 1;

        // 3c. R=3/4: 2 hard flips + 3 erasures
        fill_lfsr_info(32'h99AA_BBCC, 378, 1);
        run_encode(R34, 1'b1, 378, 0);
        coded_to_llr4_clean(last_enc_len);
        llr4_buf[55]  = -llr4_buf[55];
        llr4_buf[320] = -llr4_buf[320];
        llr4_buf[180] = 4'sd0;
        llr4_buf[181] = 4'sd0;
        llr4_buf[182] = 4'sd0;
        run_decode4(R34, 1'b1, last_enc_len, 0);
        check_bits("SOFT_R34_FLIP_ERAS", 384, 0);
        cov_soft = cov_soft + 1;

        // 3d. Soft-vs-hard win at R=3/4: 4 clustered weak-wrong LLRs (-1/+1)
        // surrounded by strong right LLRs (+7/-7)
        fill_lfsr_info(32'hDEAD_F00D, 378, 1);
        run_encode(R34, 1'b1, 378, 0);
        coded_to_llr4_clean(last_enc_len);
        llr4_buf[200] = coded_buf[200] ? 4'sd1 : -4'sd1;
        llr4_buf[201] = coded_buf[201] ? 4'sd1 : -4'sd1;
        llr4_buf[203] = coded_buf[203] ? 4'sd1 : -4'sd1;
        llr4_buf[205] = coded_buf[205] ? 4'sd1 : -4'sd1;
        run_decode4(R34, 1'b1, last_enc_len, 0);
        check_bits("SOFT_R34_WEAK4", 384, 0);
        print_rx_hex("G_S34", 384);
        cov_soft = cov_soft + 1;
        cov_golden = cov_golden + 1;

        // 4. LLR_W=3 literal B §8 parameterization checks + overflow flag
        fill_lfsr_info(32'h0123_4567, 378, 1);
        run_encode(R34, 1'b1, 378, 0);
        coded_to_llr3_clean(last_enc_len);
        llr3_buf[90]  = -llr3_buf[90];
        llr3_buf[250] = 3'sd0;
        llr3_buf[251] = 3'sd0;
        // Exercise 3-bit -4 -> -3 clamp on transmitted 1s
        for (k = 400; k < last_enc_len; k = k + 1)
            if (coded_buf[k]) llr3_buf[k] = -3'sd4;
        run_decode3(R34, 1'b1, last_enc_len);
        check_bits("LLR3_R34_SOFT", 384, 0);
        cov_soft = cov_soft + 1;

        // Overflow truncation test on u_dec3 (MAX_BLOCK_LEN=384, feed 385 steps = 770 LLRs)
        for (k = 0; k < 770; k = k + 1) llr3_buf[k] = 3'sd3;
        run_decode3(R12, 1'b1, 770);
        if (last_dec_len != 384 || last_dec_trunc != 1) begin
            $display("FAIL: OVF_DEC3 len=%0d trunc=%0d (exp 384, 1)",
                     last_dec_len, last_dec_trunc);
            err_cnt = err_cnt + 1;
        end
        cov_edge = cov_edge + 1;

        // 5. Truncated non-zero-terminated block (term_zero=0)
        fill_lfsr_info(32'hFEDC_BA98, 64, 0);
        run_encode(R12, 1'b0, 64, 0);
        coded_to_llr4_clean(last_enc_len);
        run_decode4(R12, 1'b0, last_enc_len, 0);
        check_bits("TRUNC_TZ0_R12", 64, 0);
        cov_edge = cov_edge + 1;

        // 6. Early mid-pair truncation (in_last on phase 0 of R=1/2) + clean recovery
        for (k = 0; k < 15; k = k + 1) llr4_buf[k] = 4'sd7;
        run_decode4(R12, 1'b1, 15, 0);
        if (last_dec_len != 8 || last_dec_trunc != 1) begin
            $display("FAIL: EARLY_TRUNC len=%0d trunc=%0d (exp 8, 1)",
                     last_dec_len, last_dec_trunc);
            err_cnt = err_cnt + 1;
        end
        cov_edge = cov_edge + 1;
        roundtrip_case("POST_TRUNC_REC", 32'hAAAA_5555, R34, 1'b1, 378, 512, 0, 0, 0);

        // 7. Mid-block reset recovery tests (encoder tail, decoder LOAD, TB, OUT)
        // 7a. Encoder mid-tail reset
        @(negedge clk);
        enc_rate_sel    = R12;
        enc_append_tail = 1'b1;
        enc_in_valid    = 1'b1;
        enc_in_bit      = 1'b1;
        enc_in_last     = 1'b1;
        @(posedge clk);
        @(negedge clk);
        enc_in_valid    = 1'b0;
        enc_in_last     = 1'b0;
        @(posedge clk);
        apply_reset(3);
        cov_rst = cov_rst + 1;

        // 7b. Decoder mid-LOAD reset
        @(negedge clk);
        dec_rate_sel  = R12;
        dec_term_zero = 1'b1;
        dec_in_valid  = 1'b1;
        dec_in_llr    = 4'sd7;
        dec_in_last   = 1'b0;
        for (k = 0; k < 20; k = k + 1) @(posedge clk);
        apply_reset(3);
        cov_rst = cov_rst + 1;

        // 7c. Decoder mid-TB reset (drive 200 LLRs with in_last, wait 10 cycles)
        for (k = 0; k < 200; k = k + 1) begin
            @(negedge clk);
            dec_rate_sel  = R12;
            dec_term_zero = 1'b1;
            dec_in_valid  = 1'b1;
            dec_in_llr    = 4'sd7;
            dec_in_last   = (k == 199);
            @(posedge clk);
        end
        @(negedge clk);
        dec_in_valid = 1'b0;
        dec_in_last  = 1'b0;
        for (k = 0; k < 10; k = k + 1) @(posedge clk);
        if (dec_busy !== 1'b1) begin
            $display("FAIL: expected dec_busy=1 during mid-TB reset test");
            err_cnt = err_cnt + 1;
        end
        apply_reset(3);
        cov_rst = cov_rst + 1;

        // 7d. Decoder mid-OUT reset
        for (k = 0; k < 160; k = k + 1) begin
            @(negedge clk);
            dec_rate_sel  = R12;
            dec_term_zero = 1'b1;
            dec_in_valid  = 1'b1;
            dec_in_llr    = 4'sd7;
            dec_in_last   = (k == 159);
            @(posedge clk);
        end
        @(negedge clk);
        dec_in_valid = 1'b0;
        dec_in_last  = 1'b0;
        while (!dec_out_valid) @(posedge clk);
        for (k = 0; k < 5; k = k + 1) @(posedge clk);
        apply_reset(3);
        cov_rst = cov_rst + 1;

        // Full clean recovery immediately after resets
        roundtrip_case("POST_RST_R12", 32'h1234_5678, R12, 1'b1, 378, 768, 0, 0, 0);
        roundtrip_case("POST_RST_R23", 32'h2345_6789, R23, 1'b1, 378, 576, 0, 0, 0);
        roundtrip_case("POST_RST_R34", 32'h3456_789A, R34, 1'b1, 378, 512, 0, 0, 0);

        $display("COVERAGE: rt=%0d soft=%0d lat=%0d rst=%0d edge=%0d golden=%0d x_err=%0d",
                 cov_rt, cov_soft, cov_lat, cov_rst, cov_edge, cov_golden, x_err_cnt);

        if (err_cnt == 0)
            $display("PASS: tb_phy_fec_k7 all checks complete");
        else
            $display("FAIL: tb_phy_fec_k7 error_count=%0d", err_cnt);
        $finish;
    end
endmodule
`default_nettype wire
