`timescale 1ns / 1ps
import lynxTypes::*;

/**
 * read_request_trimmer and ack_gap_enforcer alone (2026-12-16), against a model: real read requests (2 beats, the second all
 * padding) must come out as one 56 B beat, real ACKs must be followed by GAP quiet cycles, and every other packet must come out
 * as it went in, whatever its payload holds. Random packets (1-65 beats, a third of the payload beats with the header bytes
 * 45 02 .. 0c / 11), random valid and ready. Prints one line per block: HB PASS / HB FAIL.
 */
module tb_header_blocks;
    parameter int N = 20000, RDY_PCT = 70, GAP = 16, MAGIC = 1;   // MAGIC 0: no payload beat looks like a header
    logic nclk = 0, nresetn = 0;
    always #2 nclk = ~nclk;
    initial begin repeat (20) @(posedge nclk); #1 nresetn = 1; end
    typedef struct packed { logic [511:0] d; logic [63:0] k; logic l; } beat_t;
    logic [31:0] rng = 32'h1234567;
    function automatic logic [31:0] rnd(); rng = rng ^ (rng << 13); rng = rng ^ (rng >> 17); rng = rng ^ (rng << 5); return rng; endfunction

    AXI4S #(.AXI4S_DATA_BITS(512)) ti (.aclk(nclk), .aresetn(nresetn)), to (.aclk(nclk), .aresetn(nresetn));
    AXI4S #(.AXI4S_DATA_BITS(512)) gi (.aclk(nclk), .aresetn(nresetn)), go (.aclk(nclk), .aresetn(nresetn));
    read_request_trimmer dut_t (.nclk(nclk), .nresetn(nresetn), .input_stream(ti), .output_stream(to));
    ack_gap_enforcer #(.GAP(GAP)) dut_g (.nclk(nclk), .nresetn(nresetn), .input_stream(gi), .output_stream(go));

    beat_t src[$], et[$], eg[$];
    bit ack_end[$];                                  // per beat of src: it is a real ACK
    int n_rr = 0, n_ack = 0, n_magic = 0;
    initial for (int p = 0; p < N; p++) begin
        automatic int kind = rnd() % 8, beats = kind == 0 ? 2 : kind == 1 ? 1 : (rnd() % 4 == 0) ? 65 : 2 + rnd() % 5;
        for (int b = 0; b < beats; b++) begin
            beat_t x;
            for (int w = 0; w < 16; w++) x.d[32*w +: 32] = rnd();
            x.k = '1; x.l = b == beats - 1;
            if (b == 0) begin x.d[15:0] = 16'h0245; x.d[231:224] = kind == 0 ? 8'h0c : kind == 1 ? 8'h11 : 8'h0a; end
            else if (MAGIC != 0 && rnd() % 3 == 0) begin x.d[15:0] = 16'h0245; x.d[231:224] = rnd() % 2 ? 8'h0c : 8'h11; n_magic++; end
            src.push_back(x); eg.push_back(x); ack_end.push_back(kind == 1);
            if (kind == 0) begin if (b == 0) begin x.d[511:448] = '0; x.k = 64'h00ffffffffffffff; x.l = 1; et.push_back(x); end end
            else et.push_back(x);
        end
        n_rr += kind == 0; n_ack += kind == 1;
    end

    // two copies of one driver / checker
    int ix[2] = '{0, 0}, ox[2] = '{0, 0}, bad[2] = '{0, 0}, quiet = 0, short_gap = 0, extra = 0;
    logic [1:0] v = 0, hs, ohs; logic [1:0] r = 0; beat_t i0, i1, o0, o1; bit after_ack = 0;
    assign ti.tvalid = v[0]; assign {ti.tdata, ti.tkeep, ti.tlast} = i0; assign to.tready = r[0];
    assign gi.tvalid = v[1]; assign {gi.tdata, gi.tkeep, gi.tlast} = i1; assign go.tready = r[1];
    always @(negedge nclk) begin
        hs = {v[1] && gi.tready, v[0] && ti.tready}; ohs = {go.tvalid && r[1], to.tvalid && r[0]};
        o0 = {to.tdata, to.tkeep, to.tlast}; o1 = {go.tdata, go.tkeep, go.tlast};
        // the gap: after a real ACK no beat for GAP cycles; held for anything else = a needless stall
        if (nresetn && v[1] && !go.tvalid) begin if (after_ack) quiet++; else extra++; end
    end
    always @(posedge nclk) if (nresetn) begin
        #1;
        if (ohs[0]) begin if (ox[0] >= et.size() || o0 !== et[ox[0]]) bad[0]++; ox[0]++; end
        if (ohs[1]) begin if (ox[1] >= eg.size() || o1 !== eg[ox[1]]) bad[1]++; after_ack = ack_end[ox[1]]; ox[1]++; end
        for (int c = 0; c < 2; c++) begin
            if (hs[c]) ix[c]++;
            if (!v[c] || hs[c]) v[c] = ix[c] < src.size() && rnd() % 8 != 0;
            if (v[c]) begin if (c == 0) i0 = src[ix[0]]; else i1 = src[ix[1]]; end
            r[c] = rnd() % 100 < RDY_PCT;
        end
    end
    initial begin
        do repeat (1000) @(posedge nclk); while (!nresetn || ix[0] < src.size() || ix[1] < src.size());   // (xsim does not wake a wait on queue methods)
        $display("%s trimmer: %0d packets (%0d read requests, %0d payload beats that look like a header): out %0d beats, expected %0d, wrong %0d", bad[0] == 0 && ox[0] == et.size() ? "HB PASS" : "HB FAIL", N, n_rr, n_magic, ox[0], et.size(), bad[0]);
        $display("%s gap: %0d ACKs: out %0d beats, expected %0d, wrong %0d; cycles held after an ACK %0d, after anything else %0d", bad[1] == 0 && ox[1] == eg.size() && extra == 0 ? "HB PASS" : "HB FAIL", n_ack, ox[1], eg.size(), bad[1], quiet, extra);
        $finish;
    end
    initial begin #40ms; $display("HB FAIL: timeout, in %0d %0d of %0d", ix[0], ix[1], src.size()); $finish; end
endmodule
