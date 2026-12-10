`timescale 1ns / 1ps

import lynxTypes::*;

/**
 * tb_shell_cred_wr - the shell's host write path between a vFPGA and the MMU, as the U280 shell builds it
 * (user_wrapper: local_credits_host_wr with EN_CRED_LOCAL: per dest a request queue, req_parser and req_credits_wr,
 * then dest_req_arb, which hands each request to the MMU and queues its beat count (N_OUTSTANDING_REGION entries) for
 * the data mux, axis_mux_user_wr), with the real Coyote RTL and stand-ins for the register-slice IPs.
 *
 * Why (loom_switch DESIGN.md 31, regress.sh step H): on rose 14 of loom_rx's masked writes left loom_rx (sq_wr and
 * their beat taken) but never reached the MMU, after page faults had held the host write path. The MMU takes
 * requests during a fault (it queues them behind the miss), but their data waits for the faulting one: the data mux
 * stops, and its queue of beat counts fills up behind it.
 *
 * Traffic as loom_rx makes it on dest 1 (and the ingress's local writes on dest 0): requests posted up to LEAD ahead
 * of their data, each followed by its beats (a 4 B masked write: one beat, its bytes from lane 0, tlast). The MMU:
 * m_req ready (taking requests, as during a miss) while m_axis is held (a fault), or random gaps on both.
 * Checks: every request reaches m_req exactly once with its fields, in order per dest; each request's beats leave on
 * m_axis right behind the beats of the requests before it (in m_req order), each beat the one written for that
 * request; nothing left over.
 *   C1  step H's 19 line writes + 26 masked writes on dest 1, no stall
 *   C2  the same with m_axis held for 40,000 cycles from the first write (a page fault), m_req ready
 *   C3  C2's stall with dest 0 and dest 1 interleaved (the arbiter's two inputs)
 *   C4  2,000 writes of random size on both dests, random gaps on m_req and m_axis and stalls of up to 20,000 cycles
 */
module tb_shell_cred_wr;

logic aclk = 0;
logic aresetn = 0;
always #2 aclk = ~aclk;

metaIntf #(.STYPE(req_t)) s_req (.*);
metaIntf #(.STYPE(req_t)) m_req (.*);
AXI4SR s_axis [2] (.*);
AXI4S  m_axis (.*);
logic [1:0] dbg_wait_data, dbg_wait_out;

local_credits_host_wr #(.N_DESTS(2)) inst_dut (
    .s_req(s_req), .m_req(m_req), .s_axis(s_axis), .m_axis(m_axis),
    .dbg_wait_data(dbg_wait_data), .dbg_wait_out(dbg_wait_out),
    .aclk(aclk), .aresetn(aresetn)
);

int errors = 0;
`undef CHECK
`define CHECK(c, msg) if (!(c)) begin errors++; if (errors < 40) $display("FAIL [%0t] %s", $time, msg); end

typedef struct { int dest; int len; bit last; logic [47:0] va; } wr_t;
wr_t   wl [$];                 // this case's writes, in the order produced
int    n_req_out = 0;
req_t  out_req [$];            // m_req handshakes
logic [AXI_DATA_BITS-1:0] out_d [$];
logic [AXI_DATA_BITS/8-1:0] out_k [$];
bit    out_l [$];
int    lead = 8;               // requests posted ahead of their data (loom_rx: RX_WR_OUTSTANDING)
int    tag = 0;                // the case, in every beat
longint cyc = 0;
longint stall_until = 0;       // m_axis held until this cycle
bit    gaps = 0;               // random gaps on m_req.ready and m_axis.tready
int    posted [2], sent [2];   // per producer: requests posted, data sent (indices into its own list)

function automatic int nbeats(input int len); return (len + 63) / 64; endfunction
// beat b of write i of this case: {tag, i, b} in every 64-bit lane
function automatic logic [AXI_DATA_BITS-1:0] bdata(input int i, input int b);
    logic [AXI_DATA_BITS-1:0] d;
    for (int l = 0; l < 8; l++) d[64*l +: 64] = {16'(tag), 16'(l), 16'(i), 16'(b)};
    return d;
endfunction

always @(posedge aclk) begin
    cyc++;
    m_req.ready   <= gaps ? ($urandom_range(0, 3) != 0) : 1'b1;
    m_axis.tready <= (cyc >= stall_until) && (gaps ? ($urandom_range(0, 3) != 0) : 1'b1);
    if (aresetn && m_req.valid && m_req.ready) begin out_req.push_back(m_req.data); n_req_out++; end
    if (aresetn && m_axis.tvalid && m_axis.tready) begin
        out_d.push_back(m_axis.tdata); out_k.push_back(m_axis.tkeep); out_l.push_back(m_axis.tlast);
    end
end

// the producers drive these (an interface array takes constant indices only)
logic                       sx_tvalid [2] = '{0, 0};
logic                       sx_tlast [2]  = '{0, 0};
logic [AXI_DATA_BITS-1:0]   sx_tdata [2]  = '{'0, '0};
logic [AXI_DATA_BITS/8-1:0] sx_tkeep [2]  = '{'0, '0};
logic                       sx_tready [2];
for (genvar g = 0; g < 2; g++) begin : g_sx
    assign s_axis[g].tvalid = sx_tvalid[g];
    assign s_axis[g].tlast  = sx_tlast[g];
    assign s_axis[g].tdata  = sx_tdata[g];
    assign s_axis[g].tkeep  = sx_tkeep[g];
    assign s_axis[g].tid    = '0;
    assign sx_tready[g]     = s_axis[g].tready;
end

initial begin
    s_req.valid = 0; s_req.data = '0;
end

// One producer per dest (loom_rx on 1, the ingress on 0), sharing s_req: post write k once fewer than `lead` of this
// producer's writes are posted ahead of their data; send its beats once it is posted
semaphore req_lock = new(1);
task automatic producer(input int dest, input int idx [$]);
    fork
        begin   // requests
            foreach (idx[k]) begin
                wr_t w;
                w = wl[idx[k]];
                while (k - sent[dest] >= lead) @(posedge aclk);
                req_lock.get();
                @(negedge aclk);
                s_req.data = '0;
                s_req.data.opcode = LOCAL_WRITE; s_req.data.strm = STRM_HOST; s_req.data.dest = DEST_BITS'(dest);
                s_req.data.pid = PID_BITS'(dest ? 7 : 3); s_req.data.vaddr = w.va; s_req.data.len = LEN_BITS'(w.len);
                s_req.data.last = w.last;
                s_req.valid = 1;
                do @(posedge aclk); while (!s_req.ready);
                @(negedge aclk);
                s_req.valid = 0;
                req_lock.put();
                posted[dest] = k + 1;
            end
        end
        begin   // data
            foreach (idx[k]) begin
                wr_t w;
                int nb;
                w = wl[idx[k]];
                while (posted[dest] <= k) @(posedge aclk);
                nb = nbeats(w.len);
                for (int b = 0; b < nb; b++) begin
                    int bytes;
                    bytes = (b == nb - 1) ? w.len - 64 * b : 64;
                    @(negedge aclk);
                    sx_tdata[dest]  = bdata(idx[k], b);
                    sx_tkeep[dest]  = (bytes >= 64) ? '1 : ((AXI_DATA_BITS/8)'(1) << bytes) - 1;
                    sx_tlast[dest]  = w.last && (b == nb - 1);
                    sx_tvalid[dest] = 1;
                    do @(posedge aclk); while (!sx_tready[dest]);
                end
                @(negedge aclk);
                sx_tvalid[dest] = 0;
                sent[dest] = k + 1;
            end
        end
    join
endtask

// Run this case's writes (wl), then check what reached the MMU
task automatic run_case(input string name, input longint max_cycles = 400000);
    int idx0 [$], idx1 [$];
    longint t0, idle;
    int last_n;
    out_req.delete(); out_d.delete(); out_k.delete(); out_l.delete(); n_req_out = 0;
    posted[0] = 0; posted[1] = 0; sent[0] = 0; sent[1] = 0;
    foreach (wl[i]) if (wl[i].dest == 0) idx0.push_back(i); else idx1.push_back(i);
    t0 = cyc;
    fork
        producer(0, idx0);
        producer(1, idx1);
    join_none
    // until both producers are done and nothing has left for 2,000 cycles past the stall, or max_cycles
    idle = 0; last_n = -1;
    while (cyc - t0 < max_cycles) begin
        @(posedge aclk);
        if (sent[0] == idx0.size() && sent[1] == idx1.size() && cyc > stall_until &&
            out_d.size() + out_req.size() == last_n) idle++;
        else idle = 0;
        last_n = out_d.size() + out_req.size();
        if (idle >= 2000) break;
    end
    disable fork;
    `CHECK(sent[0] == idx0.size() && sent[1] == idx1.size(),
           $sformatf("%s: producers stuck: dest 0 sent %0d of %0d, dest 1 %0d of %0d (posted %0d, %0d)", name,
                     sent[0], idx0.size(), sent[1], idx1.size(), posted[0], posted[1]))
    check(name);
endtask

// Every write reaches m_req once, in order per dest, fields intact; m_axis carries, in m_req order, each request's
// beats; nothing extra
task automatic check(input string name);
    int want [2][$];
    int at [2];
    int beat = 0, nreq_ok = 0, nbeat_ok = 0, tot_beats = 0;
    foreach (wl[i]) begin want[wl[i].dest].push_back(i); tot_beats += nbeats(wl[i].len); end
    at[0] = 0; at[1] = 0;
    `CHECK(out_req.size() == wl.size(), $sformatf("%s: %0d requests reached the MMU, %0d were written", name,
                                                  out_req.size(), wl.size()))
    `CHECK(out_d.size() == tot_beats, $sformatf("%s: %0d beats reached the MMU, %0d were written", name,
                                                out_d.size(), tot_beats))
    foreach (out_req[j]) begin
        req_t r;
        int d, i;
        bit ok;
        r = out_req[j];
        d = int'(r.dest);
        if (d > 1 || at[d] >= want[d].size()) begin
            `CHECK(0, $sformatf("%s: request %0d at the MMU (dest %0d va %h len %0d): none expected", name, j, d, r.vaddr, r.len))
            continue;
        end
        i = want[d][at[d]];
        ok = (r.vaddr == wl[i].va) && (int'(r.len) == wl[i].len) && (r.last == wl[i].last) && (r.opcode == LOCAL_WRITE) &&
             (r.strm == STRM_HOST) && (r.pid == PID_BITS'(d ? 7 : 3));
        `CHECK(ok, $sformatf("%s: request %0d at the MMU (dest %0d): va %h len %0d last %0d, want write %0d va %h len %0d last %0d",
                             name, j, d, r.vaddr, r.len, r.last, i, wl[i].va, wl[i].len, wl[i].last))
        nreq_ok += ok;
        at[d]++;
        // its beats, next on m_axis
        for (int b = 0; b < nbeats(int'(r.len)); b++) begin
            if (beat >= out_d.size()) begin
                `CHECK(0, $sformatf("%s: request %0d (write %0d): beat %0d never reached the MMU", name, j, i, b))
                break;
            end
            `CHECK(out_d[beat] == bdata(i, b), $sformatf("%s: request %0d (write %0d) beat %0d: data of write %0d beat %0d",
                                                         name, j, i, b, out_d[beat][31:16], out_d[beat][15:0]))
            nbeat_ok += (out_d[beat] == bdata(i, b));
            beat++;
        end
    end
    $display("%s %s: %0d writes (%0d beats): %0d requests reached the MMU (%0d right), %0d beats (%0d right)",
             (nreq_ok == wl.size() && nbeat_ok == tot_beats && out_req.size() == wl.size() && out_d.size() == tot_beats)
             ? "ok  " : "FAIL", name, wl.size(), tot_beats, out_req.size(), nreq_ok, out_d.size(), nbeat_ok);
endtask

// Step H on rose: the line stores at the probe points (64 B lines, the two lines around 2^k as one 128 B write),
// then the 4 B masked stores (one at each point but the last); export base X
localparam logic [47:0] XB = 48'h7de2_9760_0000;
task automatic step_h_writes(input int dest);
    longint pts [$];
    pts = '{0, 4096 + 64};
    for (int k = 28; k < 36; k++) begin
        longint e;
        e = longint'(1) << k;
        pts.push_back(e - 64); pts.push_back(e + 64'h1200);
    end
    pts.push_back((longint'(1) << 36) - 64);
    // lines: e - 64 and e as one 128 B write (merged), the others 64 B
    foreach (pts[p]) begin
        wr_t w;
        w.dest = dest; w.last = 1; w.va = XB + 48'(pts[p]);
        w.len = (p >= 2 && p < pts.size() - 1 && (p % 2 == 0)) ? 128 : 64;
        wl.push_back(w);
    end
    // the 4 B stores: e + 4, e + 0x44, e + 0x1244 around every power of two, 0x44 and 0x1084 first
    begin
        longint st [$];
        st = '{64'h44, 64'h1084};
        for (int k = 28; k < 36; k++) begin
            longint e;
            e = longint'(1) << k;
            st.push_back(e + 4); st.push_back(e + 64'h44); st.push_back(e + 64'h1244);
        end
        foreach (st[s]) begin
            wr_t w;
            w.dest = dest; w.last = 1; w.va = XB + 48'(st[s]); w.len = 4;
            wl.push_back(w);
        end
    end
endtask

initial begin
    repeat (20) @(posedge aclk);
    aresetn = 1;
    repeat (20) @(posedge aclk);

    // C1: step H's writes, no stall
    tag = 1; wl.delete(); step_h_writes(1);
    stall_until = 0; gaps = 0;
    run_case("C1 step H writes on dest 1, no stall");

    // C2: the same while the data side is held (a page fault): the MMU takes requests, m_axis waits
    tag = 2; wl.delete(); step_h_writes(1);
    stall_until = cyc + 40000; gaps = 0;
    run_case("C2 step H writes on dest 1, m_axis held 40,000 cycles");

    // C3: both dests, interleaved, the same stall
    tag = 3; wl.delete();
    for (int i = 0; i < 60; i++) begin
        wr_t w;
        w.dest = i % 2; w.last = 1; w.va = 48'h7000_0000_0000 + 48'(i * 4096); w.len = (i % 3 == 0) ? 4 : 64 * (1 + i % 4);
        wl.push_back(w);
    end
    stall_until = cyc + 40000; gaps = 0;
    run_case("C3 60 writes on dests 0 and 1, m_axis held 40,000 cycles");

    // C4: random sizes on both dests, random gaps, a stall now and then
    tag = 4; wl.delete();
    for (int i = 0; i < 2000; i++) begin
        wr_t w;
        int r;
        r = $urandom_range(0, 9);
        w.dest = $urandom_range(0, 1); w.last = $urandom_range(0, 1);
        w.va = 48'h7100_0000_0000 + 48'(i) * 48'h1_0000;
        w.len = (r < 4) ? $urandom_range(1, 8) : (r < 8) ? 64 * $urandom_range(1, 4) : 64 * $urandom_range(5, 64);
        wl.push_back(w);
    end
    gaps = 1;
    fork
        begin
            repeat (6) begin
                repeat ($urandom_range(2000, 20000)) @(posedge aclk);
                stall_until = cyc + $urandom_range(1000, 20000);
            end
        end
        run_case("C4 2,000 random writes on both dests, random gaps and stalls", 2000000);
    join

    $display("%s (tb_shell_cred_wr): %0d errors", errors == 0 ? "TB PASS" : "TB FAIL", errors);
    $finish;
end

endmodule
