// =============================================================================
// tb_band0_bfp.sv — self-checking M2 TB for tpdf_prng + band0_bfp_enc.
// Consumes (read-only):
//   reference/vectors/band0_bfp_boundaries.json   (100 vectors, zero dither)
//   reference/vectors/band0_bfp_tpdf_vectors.json ( 16 vectors, stream_id 0)
// Run from repo root:
//   iverilog -g2012 -o sim_b0 rtl/tpdf_prng.sv rtl/band0_bfp_enc.sv tb/tb_band0_bfp.sv
//   vvp sim_b0 +BND=reference/vectors/band0_bfp_boundaries.json \
//              +TPDF=reference/vectors/band0_bfp_tpdf_vectors.json [+STRESS=2000]
// =============================================================================
`timescale 1ns/1ps
module tb_band0_bfp;

    // ---------------- clock / reset / cycle counter ----------------
    reg clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;                       // 100 MHz sim clock (cycle counts == 96 MHz fabric)
    int cyc = 0;
    always @(posedge clk) cyc <= cyc + 1;

    // ---------------- DUT wiring ----------------
    reg         init_start_z = 0, init_start_d = 0, init_start_p = 0;
    reg  [31:0] sid_z = 0, sid_d = 0, sid_p = 0;
    reg         in_valid_z = 0, in_valid_d = 0;
    reg  signed [24:0] in_data_z = 0, in_data_d = 0;
    wire        in_ready_z, in_ready_d, prng_ready_z, prng_ready_d;
    wire        eb_valid_z, eb_valid_d, out_valid_z, out_valid_d, out_last_z, out_last_d;
    wire [3:0]  eb_o_z, eb_o_d;
    wire signed [15:0] out_data_z, out_data_d;
    wire [31:0] prng_state_z, prng_state_d;
    reg         draw_stb_p = 0, pair_stb_p = 0;
    wire        init_done_p, busy_p, tpdf_valid_p;
    wire signed [16:0] tpdf_q16_p;
    wire [31:0] state_o_p;

    band0_bfp_enc #(.DITHER_EN(0)) u_enc_zero (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_z), .init_stream_id(sid_z),
        .prng_ready(prng_ready_z), .in_valid(in_valid_z), .in_ready(in_ready_z),
        .in_data(in_data_z), .eb_valid(eb_valid_z), .eb_o(eb_o_z),
        .out_valid(out_valid_z), .out_data(out_data_z), .out_last(out_last_z),
        .prng_state_o(prng_state_z));

    band0_bfp_enc #(.DITHER_EN(1)) u_enc_dith (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_d), .init_stream_id(sid_d),
        .prng_ready(prng_ready_d), .in_valid(in_valid_d), .in_ready(in_ready_d),
        .in_data(in_data_d), .eb_valid(eb_valid_d), .eb_o(eb_o_d),
        .out_valid(out_valid_d), .out_data(out_data_d), .out_last(out_last_d),
        .prng_state_o(prng_state_d));

    tpdf_prng u_prng (
        .clk(clk), .rst_n(rst_n), .init_start(init_start_p), .init_stream_id(sid_p),
        .init_done(init_done_p), .busy(busy_p), .draw_stb(draw_stb_p), .pair_stb(pair_stb_p),
        .tpdf_q16(tpdf_q16_p), .tpdf_valid(tpdf_valid_p), .state_o(state_o_p));

    // ---------------- vector storage ----------------
    int bx [0:255][0:5]; int bq [0:255][0:5]; int be [0:255]; int n_b = 0;
    int tx [0:255][0:5]; int tq [0:255][0:5]; int te [0:255]; int td [0:255][0:5]; int n_t = 0;
    bit saw_rounding_b = 0, saw_rounding_t = 0, saw_warmup = 0, saw_stream0 = 0;

    // ---------------- string helpers ----------------
    function automatic string strip(input string s);
        int a, b;
        begin
            a = 0; b = s.len() - 1;
            while (a <= b && (s.getc(a) == 8'h20 || s.getc(a) == 8'h09 ||
                              s.getc(a) == 8'h0A || s.getc(a) == 8'h0D)) a++;
            while (b >= a && (s.getc(b) == 8'h20 || s.getc(b) == 8'h09 ||
                              s.getc(b) == 8'h0A || s.getc(b) == 8'h0D)) b--;
            if (b < a) return "";
            return s.substr(a, b);
        end
    endfunction

    function automatic bit prefix(input string s, input string p);
        return (s.len() >= p.len()) && (s.substr(0, p.len()-1) == p);
    endfunction

    // ---------------- JSON line parser (frozen gen_vectors.py schema) ----------------
    task automatic load_json(input string path, input bit is_tpdf);
        int fd, rc, v, num, den, key, idx;
        bit in_vec, seen_e;
        int cx[6]; int cq[6]; int cd[6]; int ce;
        string line, t;
        byte ch;
        begin
            fd = $fopen(path, "r");
            if (fd == 0) $fatal(1, "TB: cannot open %s", path);
            key = 0; idx = 0; in_vec = 0; seen_e = 0; ce = 0;
            while ($fgets(line, fd) > 0) begin
                line = strip(line);
                if (line.len() == 0) continue;
                if (prefix(line, "\"rounding\": \"half_away_from_zero\"")) begin
                    if (is_tpdf) saw_rounding_t = 1; else saw_rounding_b = 1;
                end
                if (prefix(line, "\"warmup_draws\": 16")) saw_warmup = 1;
                if (prefix(line, "\"stream_id\": 0"))    saw_stream0 = 1;
                if (line.getc(0) == "{") begin
                    in_vec = 1; seen_e = 0; key = 0; idx = 0; ce = 0;
                    for (int kk = 0; kk < 6; kk++) begin cx[kk]=0; cq[kk]=0; cd[kk]=0; end
                    continue;
                end
                if (line.getc(0) == "}") begin
                    if (in_vec && seen_e) begin
                        if (is_tpdf) begin
                            for (int kk = 0; kk < 6; kk++) begin
                                tx[n_t][kk]=cx[kk]; tq[n_t][kk]=cq[kk]; td[n_t][kk]=cd[kk];
                            end
                            te[n_t]=ce; n_t++;
                        end else begin
                            for (int kk = 0; kk < 6; kk++) begin
                                bx[n_b][kk]=cx[kk]; bq[n_b][kk]=cq[kk];
                            end
                            be[n_b]=ce; n_b++;
                        end
                    end
                    in_vec = 0; key = 0; continue;
                end
                if (prefix(line, "\"x\": ["))      begin key=1; idx=0; continue; end
                if (prefix(line, "\"q\": ["))      begin key=2; idx=0; continue; end
                if (prefix(line, "\"dither\": [")) begin key=3; idx=0; continue; end
                if (prefix(line, "\"x_hat\": ["))  begin key=4; idx=0; continue; end
                if (line.getc(0) == "]")           begin key=0; continue; end
                if (prefix(line, "\"e_b\":")) begin
                    rc = $sscanf(line, "\"e_b\": %d", ce);
                    if (rc != 1) $fatal(1, "TB: bad e_b line: %s", line);
                    seen_e = 1; continue;
                end
                if (key == 1 || key == 2) begin
                    t = line;
                    if (t.getc(t.len()-1) == ",") t = t.substr(0, t.len()-2);
                    rc = $sscanf(t, "%d%c", v, ch);
                    if (rc == 1) begin
                        if (key == 1) cx[idx] = v; else cq[idx] = v;
                        idx++;
                    end
                    continue;
                end
                if (key == 3) begin
                    rc = $sscanf(line, "\"%d/%d\"", num, den);
                    if (rc == 2) begin
                        if ((num * 65536) % den != 0)
                            $fatal(1, "TB: dither fraction not Q16-exact: %s", line);
                        cd[idx] = (num * 65536) / den; idx++;
                    end
                    continue;
                end
            end
            $fclose(fd);
        end
    endtask

    // ---------------- independent 64-bit TB reference (stress only) ----------------
    function automatic longint unsigned fmix32_ref(input int unsigned base, input int unsigned sid);
        longint unsigned z;
        begin
            z = (longint'(base) + longint'(sid) * 64'h9E3779B9) & 64'hFFFFFFFF;
            z = z ^ (z >> 16); z = (z * 64'h85EBCA6B) & 64'hFFFFFFFF;
            z = z ^ (z >> 13); z = (z * 64'hC2B2AE35) & 64'hFFFFFFFF;
            z = z ^ (z >> 16);
            if (z == 0) z = 64'h9E3779B9;
            return z;
        end
    endfunction
    function automatic int unsigned xs32_ref(input int unsigned s);
        longint unsigned t;
        begin
            t = s;
            t = (t ^ (t << 13)) & 64'hFFFFFFFF;
            t = t ^ (t >> 17);
            t = (t ^ (t << 5)) & 64'hFFFFFFFF;
            return int'(t);
        end
    endfunction
    task automatic ref_encode(input int xv[6], input int d17[6], output int e, output int q[6]);
        int p, ee; longint acc, mag, rnd; int qq;
        begin
            p = 0;
            for (int kk = 0; kk < 6; kk++) begin
                int a; a = (xv[kk] < 0) ? -xv[kk] : xv[kk];
                if (a > p) p = a;
            end
            ee = 0;
            for (int e2 = 0; e2 <= 15; e2++)
                if ((longint'(p) << e2) <= (longint'(32767) << 9)) ee = e2;
            e = ee;
            for (int kk = 0; kk < 6; kk++) begin
                acc = (longint'(xv[kk]) << (ee + 7)) + longint'(d17[kk]);
                mag = (acc < 0) ? -acc : acc;
                rnd = (mag + 32768) >> 16;
                qq  = int'(rnd);
                if (acc >= 0) q[kk] = (qq > 32767) ? 32767 : qq;
                else          q[kk] = (qq > 32768) ? -32768 : -qq;
            end
        end
    endtask

    // ---------------- frame drive / check ----------------
    int cur_x[6]; int cur_q[6]; int cur_e; int cur_d[6];
    int got_q[6]; int got_e; int nq; int t_last, t_eb, t_first, t_outlast;

    task automatic send_frame(input bit use_dith, input int vec_idx);
        int k;
        begin
            k = 0; nq = 0; got_e = -1; t_last = -1; t_eb = -1; t_first = -1; t_outlast = -1;
            while (k < 6) begin
                @(negedge clk);
                if (use_dith) begin in_valid_d = 1; in_data_d = 25'(cur_x[k]); end
                else          begin in_valid_z = 1; in_data_z = 25'(cur_x[k]); end
                @(posedge clk);                       // active-region read = pre-edge values
                if (use_dith ? in_ready_d : in_ready_z) begin
                    k++;
                    if (k == 6) t_last = cyc;
                end
            end
            @(negedge clk); in_valid_z = 0; in_valid_d = 0;
            while (nq < 6) begin
                @(posedge clk);
                if (use_dith ? eb_valid_d : eb_valid_z) begin
                    got_e = use_dith ? eb_o_d : eb_o_z; t_eb = cyc;
                end
                if (use_dith ? out_valid_d : out_valid_z) begin
                    got_q[nq] = use_dith ? out_data_d : out_data_z;
                    if (t_first < 0) t_first = cyc;
                    nq++;
                    if (use_dith ? out_last_d : out_last_z) begin
                        t_outlast = cyc;
                        if (nq != 6) $fatal(1, "vec %0d: out_last at nq=%0d", vec_idx, nq);
                    end
                end
                if (cyc - t_last > 40) $fatal(1, "vec %0d: output timeout", vec_idx);
            end
            if (got_e != cur_e)
                $fatal(1, "vec %0d: e_b got %0d exp %0d", vec_idx, got_e, cur_e);
            for (int kk = 0; kk < 6; kk++)
                if (got_q[kk] != cur_q[kk])
                    $fatal(1, "vec %0d sample %0d: q got %0d exp %0d (x=%0d)",
                           vec_idx, kk, got_q[kk], cur_q[kk], cur_x[kk]);
            if ((t_eb - t_last != 3) || (t_first - t_last != 5) || (t_outlast - t_last != 10))
                $fatal(1, "vec %0d: latency (%0d,%0d,%0d) != (3,5,10)",
                       vec_idx, t_eb - t_last, t_first - t_last, t_outlast - t_last);
        end
    endtask

    // ---------------- main ----------------
    string bnd_path, tpdf_path;
    int stress_n = 0;
    longint unsigned s_expect;
    int unsigned s_work;
    int rd17[6]; int rq[6]; int re;
    int seed_ok = 0, var_ok = 0;

    initial begin
        if (!$value$plusargs("BND=%s",  bnd_path))
            bnd_path  = "reference/vectors/band0_bfp_boundaries.json";
        if (!$value$plusargs("TPDF=%s", tpdf_path))
            tpdf_path = "reference/vectors/band0_bfp_tpdf_vectors.json";
        void'($value$plusargs("STRESS=%d", stress_n));

        load_json(bnd_path, 0);
        load_json(tpdf_path, 1);
        if (n_b != 100) $fatal(1, "expected 100 boundary vectors, got %0d", n_b);
        if (n_t != 16)  $fatal(1, "expected 16 TPDF vectors, got %0d", n_t);
        if (!saw_rounding_b || !saw_rounding_t || !saw_warmup || !saw_stream0)
            $fatal(1, "vector header fields missing/unexpected");

        repeat (4) @(negedge clk);
        rst_n = 1;
        @(negedge clk);

        // ---- PRNG seed derivation + 16-draw warm-up, all 8 DL stream ids ----
        for (int sid = 0; sid < 8; sid++) begin
            @(negedge clk); init_start_p = 1; sid_p = sid;
            @(negedge clk); init_start_p = 0;
            while (!init_done_p) @(posedge clk);
            s_expect = fmix32_ref(32'h12345678, sid);
            s_work = int'(s_expect);
            for (int w = 0; w < 16; w++) s_work = xs32_ref(s_work);
            @(posedge clk);
            if (state_o_p !== s_work)
                $fatal(1, "PRNG sid %0d: post-warmup state %08x != %08x", sid, state_o_p, s_work);
            seed_ok++;
        end

        // ---- re-init sid 0; check all 96 TPDF variates vs JSON dither strings ----
        @(negedge clk); init_start_p = 1; sid_p = 0;
        @(negedge clk); init_start_p = 0;
        while (!init_done_p) @(posedge clk);
        for (int vi = 0; vi < 16; vi++) begin
            for (int kk = 0; kk < 6; kk++) begin
                @(negedge clk); pair_stb_p = 1;
                @(negedge clk); pair_stb_p = 0;
                @(posedge clk);
                if (!tpdf_valid_p || (tpdf_q16_p !== 17'(td[vi][kk])))
                    $fatal(1, "PRNG variate %0d/%0d: got %0d exp %0d",
                           vi, kk, tpdf_q16_p, td[vi][kk]);
                var_ok++;
            end
        end

        // ---- 100 boundary vectors on zero-dither DUT ----
        for (int vi = 0; vi < 100; vi++) begin
            for (int kk = 0; kk < 6; kk++) begin cur_x[kk]=bx[vi][kk]; cur_q[kk]=bq[vi][kk]; end
            cur_e = be[vi];
            send_frame(0, vi);
        end
        $display("TB: 100/100 boundary vectors PASS (e_b, q, latency 3/5/10)");

        // ---- 16 TPDF vectors on dithered DUT: init ONCE, free-run across frames ----
        @(negedge clk); init_start_d = 1; sid_d = 0;
        @(negedge clk); init_start_d = 0;
        while (!prng_ready_d) @(posedge clk);
        for (int vi = 0; vi < 16; vi++) begin
            for (int kk = 0; kk < 6; kk++) begin cur_x[kk]=tx[vi][kk]; cur_q[kk]=tq[vi][kk]; end
            cur_e = te[vi];
            send_frame(1, 1000 + vi);
        end
        // encoder PRNG must be in lockstep with the standalone PRNG (96 pairs each)
        @(posedge clk);
        if (prng_state_d !== state_o_p)
            $fatal(1, "encoder PRNG state %08x != standalone %08x after 96 variates",
                   prng_state_d, state_o_p);
        $display("TB: 16/16 TPDF vectors PASS (free-running PRNG, no reseed, state lockstep)");

        // ---- optional randomized stress vs independent 64-bit reference ----
        if (stress_n > 0) begin
            int unsigned rs = 32'hC001D00D;
            for (int f = 0; f < stress_n; f++) begin
                for (int kk = 0; kk < 6; kk++) begin
                    rs = xs32_ref(rs);
                    cur_x[kk] = int'($signed(rs[24:0]));   // full 25-bit signed range
                    rs = xs32_ref(rs); rd17[kk] = int'(rs[31:16]);
                    rs = xs32_ref(rs); rd17[kk] = rd17[kk] + int'(rs[31:16]) - 65536;
                end
                // zero-dither check
                for (int kk = 0; kk < 6; kk++) rd17[kk] = 0;
                ref_encode(cur_x, rd17, re, rq);
                cur_e = re; for (int kk = 0; kk < 6; kk++) cur_q[kk] = rq[kk];
                send_frame(0, 2000 + f);
            end
            $display("TB: %0d randomized zero-dither stress frames PASS", stress_n);
        end

        $display("==================================================================");
        $display("PASS: tb_band0_bfp — %0d boundary + %0d TPDF vectors bit-exact,", n_b, n_t);
        $display("      PRNG seeds/warm-up OK (%0d ids), %0d variates OK, latency 3/5/10 cycles.", seed_ok, var_ok);
        $display("==================================================================");
        $finish;
    end

    initial begin
        #5_000_000;
        $fatal(1, "TB: global timeout");
    end

endmodule
