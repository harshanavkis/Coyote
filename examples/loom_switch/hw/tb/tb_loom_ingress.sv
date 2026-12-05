`timescale 1ns / 1ps

import lynxTypes::*;

/**
 * tb_loom_ingress - loom_table + loom_ingress; the TB drives AXI4 bursts on
 * the uwin and mocks the shell (sq_wr, the host and rdma send streams, the
 * ack window).
 *
 * Every test lists its bursts; a reference packetiser turns them into the
 * packets expected (route, pid, target, beats, payload), and the checker
 * compares the requests, messages and payload beats exactly, in order. An rdma packet is self-describing: its request's vaddr (the RETH)
 * is the binding's far export reference plus the offset, and its payload
 * follows with no header.
 *
 * Covers: aligned packets on both routes, a run that starts mid-packet,
 * back-to-back bursts over several packets, 1-beat bursts at one a cycle,
 * alternating windows, an offset gap in one window, drops (past the
 * window's end, unmapped, invalid entry), a 64 MiB window, partial beats as
 * masked writes (lone words, several runs in one beat, an empty beat, bytes
 * that are not whole words, inside a run, a flag behind bulk; on the rdma
 * route one message with the byte mask and the line, on the local route one
 * write per run of bytes), writes that start inside a line (32 B
 * half-lines, 8 B stores at their own address, a burst from line+32),
 * backpressure everywhere, the
 * debug counters (drop reasons, burst sizes, misaligned bursts, and every
 * cycle a W beat waits counted under exactly one reason), a discarded burst
 * inside a run, get requests in a stream (after a burst is answered, after
 * some beats on the bus, with a packet open; each must leave after every
 * write answered, and every beat taken, before it arrived), and the drain
 * (a window that never opens again: the bus stalls, then after drain_cycles
 * every burst is answered and the rdma packets are dropped and counted,
 * nothing reaching sq_wr or the stack; the local route still lands).
 *
 * The suite runs with three masters: AW and W independent (AW runs ahead),
 * AW in the same cycle as its burst's first W beat, and AW only two cycles
 * after the previous burst's last beat was taken (so W runs ahead of its
 * AW); each without and with backpressure. The rate tests time 64
 * back-to-back 4-beat bursts against the AW timing and check cycles per
 * burst. Reads are loom_read's (tb_loom_switch_top).
 */
module tb_loom_ingress;

localparam integer UWIN_BITS = AXI_BPSS_BAR_BITS - 1;     // as vfpga_top: the uwin is the BAR's upper half
localparam longint UWIN_BASE = 64'h1 << UWIN_BITS;        // its BAR offset (28-bit BAR: 0x0800_0000)
localparam integer FLUSH     = 16;
localparam integer DRAIN     = 20000;   // loom_ingress drain_cycles (10 ms on the card): above every shut window of the suite
localparam integer PKT_BEATS = PMTU_BYTES / 64;

logic aclk = 0;
logic aresetn = 0;
always #2 aclk = ~aclk;

AXI4 #(.AXI4_ADDR_BITS(64)) axi (.aclk(aclk));

// table programming
logic                  tbl_commit = 0;
logic [3:0]            tbl_idx = 0;
logic                  tbl_valid = 0, tbl_route = 0;
logic [PID_BITS-1:0]   tbl_pid = 0, tbl_dst_pid = 0;
logic [VADDR_BITS-1:0] tbl_base = 0;
logic [UWIN_BITS:0]    tbl_len = 0;
logic [UWIN_BITS-1:0]  tbl_ustart = 0;

logic [UWIN_BITS-1:0]  ua_addr;
logic                  ua_hit, ua_route;
logic [3:0]            ua_idx;
logic [PID_BITS-1:0]   ua_pid, ua_dst_pid;
logic [VADDR_BITS-1:0] ua_base;
logic [UWIN_BITS-1:0]  ua_ustart;
logic [UWIN_BITS+1:0]  ua_end;
logic                  ua_ce1, ua_ce2;

localparam logic [VADDR_BITS-1:0] STAGING = 48'h7f00_0000_0000;

req_t wr_req;
logic wr_valid, wr_ready;
logic win_ok, rdma_post;
logic [AXI_DATA_BITS-1:0]   m_host_tdata, m_net_tdata;
logic [AXI_DATA_BITS/8-1:0] m_host_tkeep, m_net_tkeep;
logic m_host_tvalid, m_host_tready, m_host_tlast;
logic m_net_tvalid, m_net_tready, m_net_tlast;
logic cnt_burst, cnt_drop, cnt_pkt_local, cnt_pkt_rdma, cnt_store, cnt_store_drop, cnt_flush;
logic cnt_rdma_full, cnt_rdma_flush, cnt_rdma_cut, cnt_get;
logic win_drain, cnt_drain;
logic                  s_get_valid = 0, s_get_ready;
logic [PID_BITS-1:0]   s_get_pid = 0;
logic [VADDR_BITS-1:0] s_get_ref = 0;
logic [63:0]           s_get_word = 0;
localparam integer N_DBG = 14;
logic [N_DBG-1:0] cnt_dbg;

loom_table #(.UWIN_BITS(UWIN_BITS)) inst_table (
    .aclk(aclk), .aresetn(aresetn),
    .commit(tbl_commit), .prog_idx(tbl_idx), .prog_valid(tbl_valid),
    .prog_route(tbl_route), .prog_pid(tbl_pid), .prog_dst_pid(tbl_dst_pid),
    .prog_base(tbl_base), .prog_len(tbl_len), .prog_ustart(tbl_ustart),
    .lu_idx(4'd0), .lu_valid(), .lu_route(), .lu_pid(), .lu_dst_pid(),
    .lu_base(), .lu_len(),
    .ua_ce1(ua_ce1), .ua_ce2(ua_ce2),
    .ua_addr(ua_addr), .ua_hit(ua_hit), .ua_idx(ua_idx), .ua_route(ua_route),
    .ua_pid(ua_pid), .ua_dst_pid(ua_dst_pid), .ua_base(ua_base),
    .ua_ustart(ua_ustart), .ua_end(ua_end),
    .ub_ce1(1'b0), .ub_ce2(1'b0), .ub_addr('0), .ub_hit(), .ub_route(), .ub_pid(), .ub_base(),
    .ub_ustart(), .ub_end()
);

loom_ingress #(.UWIN_BITS(UWIN_BITS), .FLUSH_CYCLES(FLUSH)) dut (
    .aclk(aclk), .aresetn(aresetn), .axi_udata(axi),
    .ua_ce1(ua_ce1), .ua_ce2(ua_ce2),
    .ua_addr(ua_addr), .ua_hit(ua_hit), .ua_route(ua_route), .ua_pid(ua_pid),
    .ua_dst_pid(ua_dst_pid), .ua_base(ua_base), .ua_ustart(ua_ustart),
    .ua_end(ua_end), .ua_idx(ua_idx),
    .s_get_valid(s_get_valid), .s_get_ready(s_get_ready), .s_get_pid(s_get_pid),
    .s_get_ref(s_get_ref), .s_get_word(s_get_word),
    .s_rdt_valid(1'b0), .s_rdt_ready(), .rd_turn(), .rd_done(1'b0), .rd_netwait(1'b0),
    .wr_req(wr_req), .wr_valid(wr_valid), .wr_ready(wr_ready),
    .win_ok(win_ok), .rdma_post(rdma_post), .win_drain(win_drain), .drain_cycles(32'(DRAIN)),
    .rd_quiet(16'd0), .cnt_rd_busy(), .cnt_rd_qwait(),
    .m_host_tdata(m_host_tdata), .m_host_tkeep(m_host_tkeep),
    .m_host_tvalid(m_host_tvalid), .m_host_tready(m_host_tready),
    .m_host_tlast(m_host_tlast),
    .m_net_tdata(m_net_tdata), .m_net_tkeep(m_net_tkeep),
    .m_net_tvalid(m_net_tvalid), .m_net_tready(m_net_tready),
    .m_net_tlast(m_net_tlast),
    .cnt_burst(cnt_burst), .cnt_drop(cnt_drop), .cnt_pkt_local(cnt_pkt_local),
    .cnt_pkt_rdma(cnt_pkt_rdma), .cnt_store(cnt_store), .cnt_store_drop(cnt_store_drop),
    .cnt_flush(cnt_flush), .cnt_win_wait(), .cnt_req_wait(),
    .cnt_rdma_full(cnt_rdma_full), .cnt_rdma_flush(cnt_rdma_flush), .cnt_rdma_cut(cnt_rdma_cut),
    .cnt_get(cnt_get), .cnt_drain(cnt_drain), .cnt_dbg(cnt_dbg)
);

int errors = 0;
`define CHECK(c, msg) if (!(c)) begin errors++; $display("FAIL [%0t] %s", $time, msg); end

// ---------------------------------------------------------------------------
// The windows every test uses
// ---------------------------------------------------------------------------
typedef struct {
    bit                    valid;
    bit                    route;
    logic [PID_BITS-1:0]   pid, dst_pid;
    logic [VADDR_BITS-1:0] base;
    longint                len;
    longint                ustart;
} win_t;
win_t W [16];

task automatic program_win(input int i, input win_t w);
    W[i] = w;
    @(posedge aclk);
    tbl_idx <= 4'(i); tbl_valid <= w.valid; tbl_route <= w.route;
    tbl_pid <= w.pid; tbl_dst_pid <= w.dst_pid; tbl_base <= w.base;
    tbl_len <= (UWIN_BITS+1)'(w.len); tbl_ustart <= UWIN_BITS'(w.ustart);
    tbl_commit <= 1;
    @(posedge aclk);
    tbl_commit <= 0;
endtask

// Payload of the beat at a uwin address: unique per address and per run
int unsigned salt = 0;
function automatic logic [AXI_DATA_BITS-1:0] pat(input longint uaddr);
    logic [AXI_DATA_BITS-1:0] d;
    for (int l = 0; l < 8; l++) d[64*l +: 64] = {32'(salt + l), 32'(uaddr)};
    return d;
endfunction

// ---------------------------------------------------------------------------
// Bursts and the reference packetiser
// ---------------------------------------------------------------------------
typedef struct {
    longint      uaddr;      // uwin address (the first beat's line is uaddr rounded down to 64 B)
    int          beats;
    bit          gap_after;  // idle past the flush timer after this burst
    bit          gap_held;   // the same idle while the output is held: no close
    logic [63:0] strb [64];  // per beat
} burst_t;

typedef struct {
    bit                    store;   // a masked write (rdma: the message; local: one run); else a packet
    logic [63:0]           data;
    logic [63:0]           mask;    // rdma masked write: its byte mask
    int                    rstart;  // local run: its first byte in the line, and its bytes
    int                    rlen;
    bit                    route;
    logic [PID_BITS-1:0]   pid, dst_pid;
    logic [VADDR_BITS-1:0] va;
    longint                uaddr;   // uwin address of the first beat
    int                    beats;
} pkt_t;

burst_t bursts [$];
pkt_t   exp_pkts [$];
longint exp_units [$];   // per burst: packet beats and masked-write units (a message, a run) up to and including it
longint cuts [$];        // where get requests left (units before each)
int     exp_drops, exp_masked;
int     exp_nowin, exp_oob, exp_b1, exp_b4, exp_bmore, exp_mis;

function automatic longint line_of(input longint uaddr);
    return uaddr & ~64'd63;
endfunction

// Which window holds a burst's first line, and whether it is taken (the
// RTL's rule); oob says a window holds it but its lines end past the window
function automatic int win_of(input burst_t b, output longint off, output bit oob);
    longint a = line_of(b.uaddr);
    oob = 0;
    for (int i = 1; i < 16; i++)
        if (W[i].valid && a >= W[i].ustart && a < W[i].ustart + W[i].len) begin
            off = a - W[i].ustart;
            if (off + 64*b.beats > W[i].len) begin oob = 1; return -1; end
            return i;
        end
    return -1;
endfunction

task automatic model();
    bit     open = 0;
    int     p_win;
    longint p_next;
    longint units = 0;
    pkt_t   p;
    exp_pkts.delete();
    exp_units.delete();
    exp_drops = 0;
    exp_masked = 0;
    exp_nowin = 0; exp_oob = 0; exp_b1 = 0; exp_b4 = 0; exp_bmore = 0; exp_mis = 0;
    p.store = 0; p.data = 0; p.mask = 0; p.rstart = 0; p.rlen = 0;
    foreach (bursts[k]) begin
        longint off;
        bit oob;
        int wi = win_of(bursts[k], off, oob);
        if (bursts[k].beats == 1)     exp_b1++;
        else if (bursts[k].beats <= 4) exp_b4++;
        else                           exp_bmore++;
        exp_mis += (bursts[k].uaddr % 64 != 0);
        if (wi < 0) begin
            exp_drops++;
            if (oob) exp_oob++; else exp_nowin++;
            exp_units.push_back(units);
            continue;
        end
        for (int j = 0; j < bursts[k].beats; j++) begin
            longint o = off + 64*j;
            int cap = PKT_BEATS;
            logic [63:0] sb = bursts[k].strb[j];
            if (sb != '1) begin
                // a masked write: nothing for an empty beat; else close the
                // open packet, then one message (rdma) or one write per run
                // of bytes (local)
                pkt_t st;
                logic [63:0] m;
                if (sb == '0) continue;
                if (open) begin exp_pkts.push_back(p); open = 0; end
                st.store = 1; st.route = W[wi].route; st.pid = W[wi].pid; st.dst_pid = W[wi].dst_pid;
                st.uaddr = W[wi].ustart + o; st.beats = 0; st.data = 0; st.mask = sb;
                exp_masked++;
                if (W[wi].route) begin
                    st.va = W[wi].base + o; st.rstart = 0; st.rlen = 0;
                    exp_pkts.push_back(st);
                    units++;
                end else begin
                    m = sb;
                    while (m != 0) begin
                        int s = 0, n = 0;
                        while (!m[s]) s++;
                        while (s + n < 64 && m[s + n]) n++;
                        st.va = W[wi].base + o + s; st.rstart = s; st.rlen = n;
                        exp_pkts.push_back(st);
                        units++;
                        for (int i = 0; i < n; i++) m[s + i] = 1'b0;
                    end
                end
                continue;
            end
            // a get request that left here closed the open packet
            foreach (cuts[c]) if (open && cuts[c] == units) begin exp_pkts.push_back(p); open = 0; end
            units++;
            if (open && p_win == wi && p_next == o) begin
                p.beats++;
            end else begin
                if (open) exp_pkts.push_back(p);
                p.route = W[wi].route; p.pid = W[wi].pid; p.dst_pid = W[wi].dst_pid;
                p.va = W[wi].base + o; p.uaddr = W[wi].ustart + o; p.beats = 1;
                p_win = wi; open = 1;
            end
            p_next = o + 64;
            if (p.beats == cap) begin exp_pkts.push_back(p); open = 0; end
        end
        if (bursts[k].gap_after && open) begin exp_pkts.push_back(p); open = 0; end
        exp_units.push_back(units);
    end
    if (open) exp_pkts.push_back(p);
endtask

// ---------------------------------------------------------------------------
// AXI master: AW and W run independently, so bursts go back to back
// ---------------------------------------------------------------------------
bit bp = 0;          // random backpressure and W bubbles
bit win_shut = 0;    // hold the ack window shut until every burst is answered
// the send state as a plain vector: xsim reads int'(dut.ostate) in a wait
// as 0 while it is not
wire [2:0] dut_ost = dut.ostate;
int aw_q [$];        // indices into bursts
int w_q  [$];
int b_seen = 0, b_expect_id = 0;

initial begin
    axi.awvalid = 0; axi.wvalid = 0; axi.arvalid = 0; axi.bready = 1; axi.rready = 1;
    axi.awburst = 2'b01; axi.awsize = 3'd6; axi.awcache = 0; axi.awlock = 0;
    axi.awprot = 0; axi.awqos = 0; axi.awregion = 0;
    axi.arburst = 2'b01; axi.arsize = 3'd6; axi.arcache = 0; axi.arlock = 0;
    axi.arprot = 0; axi.arqos = 0; axi.arregion = 0;
    axi.wstrb = '1; axi.wlast = 0; axi.wdata = 0;
end

always begin
    if (aw_q.size() == 0) @(posedge aclk);
    else begin
        int k = aw_q.pop_front();
        axi.awaddr  <= UWIN_BASE + bursts[k].uaddr;       // the BAR offset, as the shell passes it
        axi.awlen   <= 8'(bursts[k].beats - 1);
        axi.awid    <= AXI_ID_BITS'(k);
        axi.awvalid <= 1;
        do @(posedge aclk); while (!axi.awready);
        axi.awvalid <= 0;
    end
end

always begin
    if (w_q.size() == 0) @(posedge aclk);
    else begin
        int k = w_q.pop_front();
        for (int j = 0; j < bursts[k].beats; j++) begin
            if (bp) repeat ($urandom_range(0, 1) ? 0 : $urandom_range(1, 3)) @(posedge aclk);
            axi.wdata  <= pat(line_of(bursts[k].uaddr) + 64*j);
            axi.wstrb  <= bursts[k].strb[j];
            axi.wlast  <= (j == bursts[k].beats - 1);
            axi.wvalid <= 1;
            do @(posedge aclk); while (!axi.wready);
            axi.wvalid <= 0;
        end
        if (bursts[k].gap_after || bursts[k].gap_held) repeat (4*FLUSH) @(posedge aclk);
    end
end

// Paced master (pace 1, 2): one process drives AW and W cycle by cycle, W
// beats back to back (the same bubbles under bp). pace 1: a burst's AW is
// presented with the W beat `lead` beats before its first one (lead 0: in
// the same cycle as its first beat); pace 2: only once the previous burst's
// last beat has been taken, `lag` cycles later (lag 1: the next cycle, in
// the cycle its first beat can be presented; more sends W ahead of its AW)
int pace = 0, lead = 0, lag = 1;
int p_q [$];
always begin
    if (p_q.size() == 0) @(posedge aclk);
    else begin
        automatic int ks [$], first [$];
        automatic int n, tot = 0, ai = 0, wi = 0, wj = 0, g = 0, wgap = 0;
        automatic longint t = 0, wl_at [$];    // the cycle each burst's last beat was taken
        automatic bit av = 0, wv = 0;
        ks = p_q; p_q.delete();
        n = ks.size();
        foreach (ks[i]) begin first.push_back(tot); tot += bursts[ks[i]].beats; end
        while (ai < n || wi < n) begin
            // this cycle (t): a presented beat stays until taken
            if (!wv && wi < n && wgap == 0) begin
                axi.wdata  <= pat(line_of(bursts[ks[wi]].uaddr) + 64*wj);
                axi.wstrb  <= bursts[ks[wi]].strb[wj];
                axi.wlast  <= (wj == bursts[ks[wi]].beats - 1);
                axi.wvalid <= 1;
                wv = 1;
            end
            if (!av && ai < n && (pace == 1 ? (g > first[ai] - lead || (g == first[ai] - lead && wv))
                                            : (ai == 0 || (wi >= ai && t >= wl_at[ai-1] + lag)))) begin
                axi.awaddr  <= UWIN_BASE + bursts[ks[ai]].uaddr;
                axi.awlen   <= 8'(bursts[ks[ai]].beats - 1);
                axi.awid    <= AXI_ID_BITS'(ks[ai]);
                axi.awvalid <= 1;
                av = 1;
            end
            @(posedge aclk);
            // its handshakes
            if (av && axi.awready) begin av = 0; ai++; axi.awvalid <= 0; end
            if (wv && axi.wready) begin
                wv = 0; axi.wvalid <= 0; g++;
                if (wj == bursts[ks[wi]].beats - 1) begin
                    if (bursts[ks[wi]].gap_after || bursts[ks[wi]].gap_held) wgap = 4*FLUSH;
                    wl_at.push_back(t); wi++; wj = 0;
                end else wj++;
                if (bp && wgap == 0) wgap = $urandom_range(0, 1) ? 0 : $urandom_range(1, 3);
            end else if (!wv && wgap > 0) wgap--;
            t++;
        end
    end
end

// ---------------------------------------------------------------------------
// Shell mocks and capture
// ---------------------------------------------------------------------------
req_t reqs [$];
logic [AXI_DATA_BITS-1:0] host_beats [$], net_beats [$];
logic [AXI_DATA_BITS/8-1:0] host_keep [$];
bit   host_last [$], net_last [$];
int   n_burst = 0, n_drop = 0, n_pkt_local = 0, n_pkt_rdma = 0, n_post = 0;
int   n_store = 0, n_store_drop = 0;
// runs of consecutive bytes in a mask (the local route's writes for it)
function automatic int nruns(input logic [63:0] m);
    int n = 0;
    for (int i = 0; i < 64; i++) if (m[i] && (i == 0 || !m[i-1])) n++;
    return n;
endfunction
int   n_full = 0, n_part = 0;
int   n_dbg [N_DBG];
int   n_get = 0;
int   n_drained = 0;
bit   check_rate = 0;    // the next run's bursts must go in at one beat a cycle
// Input rate: W beats taken between the first and the last; the cycle each
// burst's first beat was taken
longint cyc = 0, w_first = -1, w_last = 0, w_beats = 0;
longint w_starts [$];
bit     w_mid = 0;
// For the get order: B answered, and packet beats and masked-write units the
// write path queued or gathered, so far; a get's snapshot of both when it
// arrives
int     b_hs = 0;
longint units_taken = 0;
bit     g_armed = 0;
int     g_snap_b;
longint g_snap_u;
// Get requests: their triggers, and what each was when it arrived
typedef struct { int after_b; int after_w; } gtrig_t;
typedef struct {
    logic [PID_BITS-1:0]   pid;
    logic [VADDR_BITS-1:0] ref_;
    logic [63:0]           word;
    int                    bseen;   // bursts answered before it was presented
    longint                taken;   // packet beats and masked-write units the write path had queued or gathered by then
} grec_t;
gtrig_t gtrigs [$];      // the next run's
gtrig_t g_q [$];
grec_t  g_rec [$];
int     g_n = 0;         // gets issued, over all runs (their fields differ)
always @(posedge aclk) cyc++;

always @(posedge aclk) begin
    wr_ready      <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    win_ok        <= win_shut ? 1'b0 : bp ? ($urandom_range(0, 3) != 0) : 1'b1;
    m_host_tready <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    m_net_tready  <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
end

always @(posedge aclk) if (aresetn) begin
    if (wr_valid && wr_ready) reqs.push_back(wr_req);
    if (m_host_tvalid && m_host_tready) begin
        host_beats.push_back(m_host_tdata); host_last.push_back(m_host_tlast);
        host_keep.push_back(m_host_tkeep);
    end
    if (m_net_tvalid && m_net_tready) begin
        net_beats.push_back(m_net_tdata); net_last.push_back(m_net_tlast);
        `CHECK(m_net_tkeep == '1, "net tkeep not full")
    end
    n_burst     += cnt_burst;
    n_drop      += cnt_drop;
    n_pkt_local += cnt_pkt_local;
    n_pkt_rdma  += cnt_pkt_rdma;
    n_post      += rdma_post;
    n_store     += cnt_store;
    n_store_drop += cnt_store_drop;
    n_full      += cnt_rdma_full;
    n_part      += cnt_rdma_flush + cnt_rdma_cut;
    n_get       += cnt_get;
    n_drained   += cnt_drain;
    `CHECK(!(win_drain && (m_net_tvalid || (wr_valid && wr_req.strm == STRM_RDMA))), "rdma output while draining")
    for (int i = 0; i < N_DBG; i++) n_dbg[i] += cnt_dbg[i];
    // a W beat that waits is counted under exactly one reason
    `CHECK(dut.w_wait == (cnt_dbg[7:3] != 0) && $onehot0(cnt_dbg[7:3]),
           $sformatf("W wait reasons %b with a beat waiting %0d", cnt_dbg[7:3], dut.w_wait))
    `CHECK(cnt_dbg[0] == (m_host_tvalid && !m_host_tready) && cnt_dbg[1] == (m_net_tvalid && !m_net_tready),
           "output backpressure pulses")
    if (axi.wvalid && axi.wready) begin
        if (w_first < 0) w_first = cyc;
        if (!w_mid) w_starts.push_back(cyc);
        w_mid = !axi.wlast;
        w_last = cyc;
        w_beats++;
    end
    // a get's snapshot: what was answered and taken in the cycles before
    // the one it is first presented in
    if (s_get_valid && !g_armed) begin
        g_armed  = 1;
        g_snap_b = b_hs;
        g_snap_u = units_taken;
    end
    if (s_get_valid && s_get_ready) begin
        g_rec.push_back('{pid: s_get_pid, ref_: s_get_ref, word: s_get_word, bseen: g_snap_b, taken: g_snap_u});
        g_armed = 0;
    end
    b_hs        += axi.bvalid && axi.bready;
    units_taken += dut.good_beat + (dut.part_push ? (dut.b_route ? 1 : nruns(dut.wb.strb)) : 0);
    if (wr_valid && wr_req.strm == STRM_RDMA) `CHECK(win_ok, "rdma request presented while the window is shut")
end

// Get requests: each waits for its trigger - burst after_b answered (B), or
// after_w W beats taken on the bus - then is presented until taken
always begin
    if (g_q.size() == 0) @(posedge aclk);
    else begin
        automatic gtrig_t tr = g_q.pop_front();
        while (tr.after_b >= 0 ? b_seen <= tr.after_b : w_beats < tr.after_w) @(posedge aclk);
        s_get_valid <= 1;
        s_get_pid   <= PID_BITS'(20 + g_n % 8);
        s_get_ref   <= {8'd9, 40'(64'h1000 * g_n + 8)};
        s_get_word  <= {16'd1, 48'(g_n)};
        g_n++;
        do @(posedge aclk); while (!s_get_ready);
        s_get_valid <= 0;
    end
end

always @(posedge aclk) begin
    if (axi.bvalid && axi.bready) begin
        `CHECK(axi.bid == AXI_ID_BITS'(b_expect_id), $sformatf("bid %0d, expected %0d", axi.bid, b_expect_id))
        `CHECK(axi.bresp == 2'b00, "bresp not OKAY")
        b_expect_id++;
        b_seen++;
    end
    if (bp) axi.bready <= $urandom_range(0, 3) != 0;
    else    axi.bready <= 1;
end

// ---------------------------------------------------------------------------
// Run one test: send, wait for everything to drain, compare
// ---------------------------------------------------------------------------
// What left, in order: a packet (its payload beats from `first` in pay), an
// rdma masked write (data = its mask, its line at `first`), a get request (va
// = the far reference, data = the request word), or a local run (va, beats =
// its bytes, its beat at `first`)
typedef struct {
    int                    kind;    // 0 packet, 1 rdma masked write, 2 get, 3 local run
    bit                    route;
    logic [PID_BITS-1:0]   pid;
    logic [VADDR_BITS-1:0] va;
    int                    beats;
    int                    first;
    logic [63:0]           data;
} obs_t;

real cpb;                // the last run's cycles per burst (first beats taken)

task automatic run(input string name);
    int n_local = 0, n_rdma = 0, n_st = 0, n_st_rdma = 0, n_gt = 0, n_bursts, n_gets;
    int e_full = 0, e_part = 0;
    int e0 = errors;
    obs_t   obs [$], ng [$];
    longint ng_at [$], g_at [$];          // packet beats and stores before each
    logic [AXI_DATA_BITS-1:0] pay [$];
    reqs.delete(); host_beats.delete(); net_beats.delete();
    host_last.delete(); net_last.delete(); host_keep.delete();
    n_burst = 0; n_drop = 0; n_pkt_local = 0; n_pkt_rdma = 0; n_post = 0; b_seen = 0;
    n_store = 0; n_store_drop = 0; n_full = 0; n_part = 0; n_get = 0;
    for (int i = 0; i < N_DBG; i++) n_dbg[i] = 0;
    w_first = -1; w_beats = 0; w_starts.delete(); w_mid = 0;
    b_hs = 0; units_taken = 0; g_rec.delete();
    salt = $urandom();
    cuts.delete();
    model();

    b_expect_id = 0;
    if (pace == 0) foreach (bursts[k]) begin aw_q.push_back(k); w_q.push_back(k); end
    else           foreach (bursts[k]) p_q.push_back(k);
    foreach (gtrigs[i]) g_q.push_back(gtrigs[i]);
    n_bursts = bursts.size();
    n_gets   = gtrigs.size();
    // done when every burst answered, every get taken, and the output has
    // gone quiet; a run that stops short ends the TB, naming it
    begin
        longint t0 = cyc;
        while (b_seen != n_bursts || g_rec.size() != n_gets) begin
            @(posedge aclk);
            if (cyc - t0 > 200000) begin
                $display("FAIL %s: hung, %0d of %0d bursts answered, %0d of %0d gets taken",
                         name, b_seen, n_bursts, g_rec.size(), n_gets);
                $display("TB FAIL (tb_loom_ingress): %0d errors", errors + 1);
                $finish;
            end
        end
    end
    repeat (8*FLUSH + 200) @(posedge aclk);
    win_shut = 0;
    // a packet held open by the shut window flushes once it opens
    do @(posedge aclk); while (dut.pk_open);
    repeat (4) @(posedge aclk);
    wait (dut_ost == 3'd0 && dut.pq_empty);
    repeat (20) @(posedge aclk);

    // what left, from the requests and their beats
    foreach (reqs[i]) begin
        req_t r = reqs[i];
        obs_t o;
        o.route = (r.strm == STRM_RDMA); o.pid = r.pid; o.beats = 0; o.first = pay.size(); o.data = 0;
        `CHECK(r.last == 1'b1, $sformatf("%s req %0d: last not set", name, i))
        if (o.route) begin
            `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.mode == 1'b1 && r.rdma && r.remote && r.dest == 0,
                   $sformatf("%s req %0d: rdma request op %0h mode %0d dest %0d", name, i, r.opcode, r.mode, r.dest))
        end else begin
            `CHECK(r.opcode == LOCAL_WRITE && r.strm == STRM_HOST && r.dest == 0,
                   $sformatf("%s req %0d: local request op %0h strm %0d dest %0d", name, i, r.opcode, r.strm, r.dest))
        end
        if (o.route && r.vaddr == {8'hFF, 40'd0}) begin
            // a message for the far switch: a get (op GET_REQ, one beat) or a
            // masked write (op WRITE_MASKED: the header, then the line)
            logic [AXI_DATA_BITS-1:0] h = net_beats.pop_front();
            bit hl = net_last.pop_front();
            o.kind = (h[7:0] == 8'd3) ? 2 : 1;
            `CHECK(r.len == ((o.kind == 2) ? 64 : 128) && hl == (o.kind == 2),
                   $sformatf("%s req %0d: message len %0d, header tlast %0d", name, i, r.len, hl))
            `CHECK(h[63:0] == ((o.kind == 2) ? {28'd0, 28'd8, 8'd3} : {28'd0, 28'd64, 8'd4}) &&
                   h[127:64+VADDR_BITS] == '0 && h[AXI_DATA_BITS-1:192] == '0,
                   $sformatf("%s req %0d: message header %h", name, i, h[191:0]))
            o.va = h[64 +: VADDR_BITS]; o.data = h[191:128];
            if (o.kind == 1) begin
                pay.push_back(net_beats.pop_front());
                `CHECK(net_last.pop_front(), $sformatf("%s req %0d: masked write's line without tlast", name, i))
            end
        end else if (!o.route && r.len < 64) begin
            logic [63:0] k = host_keep.pop_front();
            pay.push_back(host_beats.pop_front());
            `CHECK(k == ~(64'hFFFF_FFFF_FFFF_FFFF << r.len) && host_last.pop_front(),
                   $sformatf("%s req %0d: local run of %0d B: keep %h / last", name, i, r.len, k))
            o.kind = 3; o.va = r.vaddr; o.beats = int'(r.len);
        end else begin
            o.kind = 0; o.va = r.vaddr; o.beats = r.len / 64;
            `CHECK(r.len % 64 == 0 && o.beats > 0 && o.beats <= PKT_BEATS, $sformatf("%s req %0d: packet len %0d", name, i, r.len))
            for (int j = 0; j < o.beats; j++) begin
                if (o.route) begin
                    pay.push_back(net_beats.pop_front());
                    `CHECK(net_last.pop_front() == (j == o.beats - 1), $sformatf("%s req %0d: tlast at beat %0d", name, i, j))
                end else begin
                    pay.push_back(host_beats.pop_front());
                    `CHECK(host_last.pop_front() == (j == o.beats - 1), $sformatf("%s req %0d: tlast at beat %0d", name, i, j))
                    `CHECK(host_keep.pop_front() == '1, $sformatf("%s req %0d: tkeep at beat %0d", name, i, j))
                end
            end
        end
        obs.push_back(o);
    end
    `CHECK(host_beats.size() == 0 && net_beats.size() == 0,
           $sformatf("%s: %0d host / %0d net beats left over", name, host_beats.size(), net_beats.size()))

    // gets: in the order presented, each where it left among the writes
    begin
        longint u = 0;
        int gi = 0;
        foreach (obs[i]) begin
            if (obs[i].kind == 2) begin
                `CHECK(gi < g_rec.size() && obs[i].pid == g_rec[gi].pid && obs[i].va == g_rec[gi].ref_ &&
                       obs[i].data == g_rec[gi].word,
                       $sformatf("%s get %0d: pid %0d ref %h word %h", name, gi, obs[i].pid, obs[i].va, obs[i].data))
                g_at.push_back(u);
                gi++; n_gt++;
            end else begin
                ng.push_back(obs[i]); ng_at.push_back(u);
                u += (obs[i].kind == 0) ? obs[i].beats : 1;
                if (obs[i].kind == 1) begin n_st++; n_st_rdma++; end
                else if (obs[i].kind == 3) n_st++;
                else if (obs[i].route) begin
                    n_rdma++;
                    if (obs[i].beats == PKT_BEATS) e_full++; else e_part++;
                end else n_local++;
            end
        end
        `CHECK(gi == n_gets, $sformatf("%s: %0d get requests, expected %0d", name, gi, n_gets))
    end

    // the writes, exactly as the model has them, with the open packet
    // closed wherever a get request left
    cuts = g_at;
    model();
    `CHECK(ng.size() == exp_pkts.size(), $sformatf("%s: %0d writes, expected %0d", name, ng.size(), exp_pkts.size()))
    foreach (exp_pkts[i]) begin
        pkt_t e = exp_pkts[i];
        obs_t o;
        if (i >= ng.size()) break;
        o = ng[i];
        if (e.store) begin
            // a masked write: an rdma message (its masked bytes on their
            // lanes) or a local run (its bytes from lane 0)
            logic [AXI_DATA_BITS-1:0] want, got;
            int bad;
            want = pat(e.uaddr);
            got  = (o.first < pay.size()) ? pay[o.first] : '0;
            bad  = 0;
            if (e.route) begin
                `CHECK(o.kind == 1 && o.pid == e.pid && o.va == e.va && o.data == e.mask,
                       $sformatf("%s pkt %0d: kind %0d route %0d va %h mask %h, expected a masked write at %h mask %h",
                                 name, i, o.kind, o.route, o.va, o.data, e.va, e.mask))
                for (int b = 0; b < 64; b++) if (e.mask[b] && got[8*b +: 8] !== want[8*b +: 8]) bad++;
            end else begin
                `CHECK(o.kind == 3 && o.pid == e.pid && o.va == e.va && o.beats == e.rlen,
                       $sformatf("%s pkt %0d: kind %0d route %0d va %h x %0d B, expected a local run at %h x %0d B",
                                 name, i, o.kind, o.route, o.va, o.beats, e.va, e.rlen))
                for (int b = 0; b < e.rlen; b++) if (got[8*b +: 8] !== want[8*(e.rstart + b) +: 8]) bad++;
            end
            `CHECK(bad == 0, $sformatf("%s pkt %0d: %0d bytes wrong", name, i, bad))
        end else begin
            `CHECK(o.kind == 0 && o.route == e.route && o.pid == e.pid && o.va == e.va && o.beats == e.beats,
                   $sformatf("%s pkt %0d: kind %0d route %0d pid %0d va %h x %0d, expected route %0d pid %0d va %h x %0d",
                             name, i, o.kind, o.route, o.pid, o.va, o.beats, e.route, e.pid, e.va, e.beats))
            if (o.kind == 0)
                for (int j = 0; j < o.beats && j < e.beats; j++)
                    `CHECK(pay[o.first + j] == pat(e.uaddr + 64*j), $sformatf("%s pkt %0d: payload beat %0d", name, i, j))
        end
    end

    // each get after every write answered before it was presented, and
    // after every beat and store the write path had taken by then
    foreach (g_rec[x]) if (x < g_at.size()) begin
        longint need = (g_rec[x].bseen > 0) ? exp_units[g_rec[x].bseen - 1] : 0;
        `CHECK(g_at[x] >= need && g_at[x] >= g_rec[x].taken,
               $sformatf("%s get %0d: left after %0d beats and stores, but %0d were answered and %0d taken before it",
                         name, x, g_at[x], need, g_rec[x].taken))
    end

    `CHECK(n_drop == exp_drops && n_burst == n_bursts - exp_drops,
           $sformatf("%s: %0d bursts %0d drops, expected %0d / %0d", name, n_burst, n_drop, n_bursts - exp_drops, exp_drops))
    `CHECK(n_pkt_local == n_local && n_pkt_rdma == n_rdma && n_post == n_rdma + n_st_rdma + n_gt && n_get == n_gt,
           $sformatf("%s: counters local %0d rdma %0d post %0d get %0d", name, n_pkt_local, n_pkt_rdma, n_post, n_get))
    `CHECK(n_full == e_full && n_part == e_part,
           $sformatf("%s: rdma packets full %0d partial %0d, expected %0d / %0d", name, n_full, n_part, e_full, e_part))
    `CHECK(n_store == exp_masked && n_store_drop == 0,
           $sformatf("%s: counters masked writes %0d store_drop %0d, expected %0d / 0",
                     name, n_store, n_store_drop, exp_masked))
    `CHECK(n_dbg[8] == exp_nowin && n_dbg[9] == exp_oob,
           $sformatf("%s: drops no window %0d past end %0d, expected %0d / %0d", name, n_dbg[8], n_dbg[9], exp_nowin, exp_oob))
    `CHECK(n_dbg[10] == exp_b1 && n_dbg[11] == exp_b4 && n_dbg[12] == exp_bmore && n_dbg[13] == exp_mis,
           $sformatf("%s: bursts 1 / 2-4 / >4 / misaligned %0d %0d %0d %0d, expected %0d %0d %0d %0d", name,
                     n_dbg[10], n_dbg[11], n_dbg[12], n_dbg[13], exp_b1, exp_b4, exp_bmore, exp_mis))
    if (!bp) `CHECK(n_dbg[0] == 0 && n_dbg[1] == 0, $sformatf("%s: output backpressure with none applied", name))
    // the first beat waits for its burst's lookup; after that, one a cycle
    if (check_rate && !bp)
        `CHECK(w_last - w_first + 1 == w_beats && n_dbg[3] <= 4,
               $sformatf("%s: %0d beats in %0d cycles, %0d cycles waiting on a lookup", name,
                         w_beats, w_last - w_first + 1, n_dbg[3]))
    check_rate = 0;
    cpb = (w_starts.size() > 1) ? real'(w_starts[$] - w_starts[0]) / (w_starts.size() - 1) : 0.0;
    $display("%s %s: %0d bursts, %0d local + %0d rdma packets, %0d masked writes, %0d gets, %0d drops, input %0d beats in %0d cycles (%0.2f a burst, %0d waiting on a lookup)",
             (errors == e0) ? "ok  " : "FAIL", name, n_bursts, n_local, n_rdma, exp_masked, n_gt, exp_drops,
             w_beats, w_last - w_first + 1, cpb, n_dbg[3]);
    bursts.delete();
    gtrigs.delete();
endtask

function automatic void add(input longint uaddr, input int beats, input bit gap = 0);
    burst_t b;
    b.uaddr = uaddr; b.beats = beats; b.gap_after = gap; b.gap_held = 0;
    for (int j = 0; j < 64; j++) b.strb[j] = '1;
    bursts.push_back(b);
endfunction

// One beat with these strobes (a masked write)
function automatic void add_st(input longint uaddr, input logic [63:0] strb, input bit gap = 0);
    add(uaddr, 1, gap);
    bursts[bursts.size()-1].strb[0] = strb;
endfunction

// 8 B word w's strobes
function automatic logic [63:0] word(input int w);
    return 64'hFF << (8*w);
endfunction

localparam logic [63:0] LO32 = 64'h0000_0000_FFFF_FFFF;   // a line's first 32 B
localparam logic [63:0] HI32 = 64'hFFFF_FFFF_0000_0000;   // its last 32 B

// Bursts of `per` beats covering `total` beats from uaddr
function automatic void add_run(input longint uaddr, input int total, input int per);
    for (int k = 0; k < total; k += per) add(uaddr + 64*k, (total - k < per) ? total - k : per);
endfunction

localparam longint W1 = 64'h0000_0000;   // local, 1 MB
localparam longint W2 = 64'h0010_0000;   // rdma, 1 MB
localparam longint W3 = 64'h0020_0000;   // local, 512 B
localparam longint W4 = 64'h0030_0000;   // programmed invalid
localparam longint W5 = 64'h0400_0000;   // rdma, 64 MiB, up to the uwin's end

task automatic suite(input string tag);
    // aligned: one full packet on each route
    add(W1, 64);
    add(W2, 63);
    run({tag, "aligned"});

    // a run starting mid-packet: 64 beats from offset 7*64 in 4-beat bursts
    add_run(W2 + 7*64, 64, 4);
    run({tag, "unaligned start"});

    // back to back over several packets on both routes
    add_run(W1 + 4096, 256, 4);
    add_run(W2 + 65536, 256, 4);
    add_run(W1 + 8192, 256, 8);
    run({tag, "back-to-back"});

    // 1-beat bursts, back to back: the lookup keeps up at one a cycle
    add_run(W1 + 64'hC000, 128, 1);
    add_run(W2 + 64'hC000, 126, 1);
    check_rate = 1;
    run({tag, "1-beat bursts"});

    // alternating windows: every switch closes the open packet
    for (int k = 0; k < 8; k++) begin
        add(W1 + 32768 + 256*k, 4);
        add(W2 + 32768 + 256*k, 4);
    end
    run({tag, "mixed windows"});

    // an offset gap inside one window, and an idle gap inside a run
    add(W1, 4); add(W1 + 1024, 4); add(W1 + 1280, 4, 1); add(W1 + 1536, 4);
    run({tag, "gaps"});

    // a run that pauses past the timer while the window is shut stays one
    // packet: the timer closes a packet only when it could leave at once.
    // (Closing on every pause under backpressure split 16 MiB copies into
    // ~11k packets.) The window opens after the last burst, which then
    // flushes the open packet.
    for (int k = 0; k < 8; k++) begin
        add(W2 + 64'hE000 + 256*k, 4);
        bursts[bursts.size()-1].gap_held = 1;
    end
    win_shut = 1;
    run({tag, "pauses behind a shut window"});

    // drops: past the end, unmapped, invalid entry; good ones around them
    add(W3, 8);                // exactly fills the 512 B window
    add(W3 + 64, 8);           // one beat past its end
    add(64'h0100_0000, 4);     // no window
    add(W3 + 448 + 32, 2);     // from line+32, its second line past the end
    bursts[bursts.size()-1].strb[0] = HI32;
    add_st(W3 + 512 + 8, word(1));   // the line after the window's end
    add(W4, 4);                // invalid entry
    add(W1 + 65536, 4);
    run({tag, "drops"});

    // a 64 MiB window: its last bytes are taken, one beat past is not
    add(W5, 4);
    add(W5 + 64'h400_0000 - 256, 4);
    add(W5 + 64'h400_0000 - 128, 4);
    run({tag, "64 MiB window"});

    // masked writes: lone words on both routes, several runs in one beat, an
    // empty beat, bytes that are not whole words next to a whole one, and a
    // single byte
    add_st(W1 + 64'h2000, word(3));
    add_st(W2 + 64'h2000, word(7));
    add_st(W1 + 64'h2040, word(0) | word(2) | word(5));
    add_st(W2 + 64'h2040, word(1) | word(6));
    add_st(W1 + 64'h2080, 64'h0);
    add_st(W1 + 64'h20C0, 64'h0F << 8 | word(4));
    add_st(W2 + 64'h20C0, 64'h01);
    add_st(W1 + 64'h2100, 64'h5555_5555_5555_5555);
    add_st(W2 + 64'h2100, 64'hAAAA_AAAA_AAAA_AAAA);
    add_st(W1 + 64'h2140, ~(64'd1 << 17));
    add_st(W2 + 64'h2140, 64'h8000_0000_0000_0001);
    add_st(W1 + 64'h2180, 64'h8000_0000_0000_0000);
    add_st(W1 + 64'h21C0, 64'h00FF_00FF_00FF_00FF);
    run({tag, "stores"});

    // a flag behind bulk, on each route; a store inside a run closes the
    // packet before it; a whole line after a run joins its packet
    add_run(W2 + 64'h4000, 64, 4);
    add_st(W2 + 64'h8000, word(0));
    add_run(W1 + 64'h4000, 16, 4);
    add_st(W1 + 64'h8000, word(0));
    add(W1 + 64'hA000, 3);
    bursts[bursts.size()-1].strb[1] = word(7);
    add(W1 + 64'hB000, 4);
    add(W1 + 64'hB100, 1);
    run({tag, "flag behind bulk"});

    // writes that start inside a line, as a Zen 3 host sends them: each
    // write-combined line as two 32 B halves (line+0, then line+32), and 8 B
    // stores at their own address; a burst from line+32, whose first beat
    // is stores and the rest a packet; a half line inside a run closes its
    // packet; a half line ending at a window's end is taken
    for (int k = 0; k < 4; k++) begin
        add_st(W1 + 64'hD000 + 64*k,      LO32);
        add_st(W1 + 64'hD000 + 64*k + 32, HI32);
        add_st(W2 + 64'hD000 + 64*k,      LO32);
        add_st(W2 + 64'hD000 + 64*k + 32, HI32);
    end
    for (int w = 0; w < 8; w++) add_st(W1 + 64'hD400 + 8*w, word(w));
    add_st(W2 + 64'hD400 + 40, word(5));
    add(W1 + 64'hD800 + 32, 3);
    bursts[bursts.size()-1].strb[0] = HI32;
    add(W2 + 64'hD900 + 32, 5);
    bursts[bursts.size()-1].strb[0] = HI32;
    add_run(W1 + 64'hDC00, 8, 4);
    add_st(W1 + 64'hDC00 + 8*64 + 32, HI32);
    add_run(W1 + 64'hDC00 + 9*64, 4, 4);
    add_st(W3 + 512 - 32, HI32);
    run({tag, "inside a line"});

    // a burst with no window inside a run: discarded, and the run around it
    // stays one packet
    add_run(W1 + 64'hE800, 16, 4);
    add(64'h0100_0000, 4);
    add_run(W1 + 64'hE800 + 16*64, 16, 4);
    run({tag, "drop inside a run"});

    // get requests in a stream: once burst 3 is answered, after 150 W beats
    // on the bus and one right behind it, once burst 40 is answered (stores
    // and a burst from line+32 between); the last with the packet open and
    // no beat coming, which closes it
    add_run(W2 + 64'h5_0000, 128, 4);        // bursts 0-31
    add_st(W2 + 64'h6_0000, word(2));        // 32
    add(W2 + 64'h6_1000 + 32, 3);            // 33
    bursts[bursts.size()-1].strb[0] = HI32;
    add_run(W1 + 64'h5_0000, 64, 4);         // 34-49
    add_run(W2 + 64'h6_2000, 8, 4);          // 50-51
    gtrigs = '{'{3, 0}, '{-1, 150}, '{-1, 151}, '{40, 0}, '{51, 0}};
    run({tag, "gets in a stream"});
endtask

// Rate: 64 back-to-back 4-beat bursts (four full rdma packets; with drop, a
// discarded burst between the second and third) from the paced master, AW
// timed by p (pace) and l (its lead or lag); cycles a burst from the first
// beats taken, checked against want
task automatic rate(input string name, input int p, input int l, input real want, input bit drop = 0);
    pace = p; lead = l; lag = l;
    add_run(W2 + 64'h4_0000, 128, 4);
    if (drop) add(64'h0100_0000, 4);
    add_run(W2 + 64'h4_0000 + 128*64, 128, 4);
    run(name);
    if (want > 0) `CHECK(cpb == want, $sformatf("%s: %0.2f cycles a burst, expected %0.2f", name, cpb, want))
    pace = 0;
endtask

// Drain: a stack that never acks again (the window shut for good). 1024
// beats on the rdma window = 16 full packets, more than the data FIFO and the
// W buffer hold, so the bus stalls - the host's posted writes would wait
// forever - until the route has been stuck DRAIN cycles; then every burst is
// answered, the 16 packets are dropped and counted, nothing reaches sq_wr or
// the stack, and win_drain stays. The local route lands as before (a normal
// run behind it, the window open again: the drain stays until reset).
task automatic drain_test();
    int nb;
    longint t0, took;
    reqs.delete(); net_beats.delete(); net_last.delete();
    n_drained = 0; b_seen = 0; b_expect_id = 0;
    win_shut = 1;
    add_run(W2 + 64'h8_0000, 1024, 4);
    nb = bursts.size();
    foreach (bursts[k]) begin aw_q.push_back(k); w_q.push_back(k); end
    t0 = cyc;
    while (b_seen != nb && cyc - t0 < 10*DRAIN) @(posedge aclk);
    took = cyc - t0;
    `CHECK(b_seen == nb, $sformatf("drain: %0d of %0d bursts answered after %0d cycles", b_seen, nb, took))
    `CHECK(took > DRAIN, $sformatf("drain: all bursts answered in %0d cycles, the bus never waited for the drain", took))
    `CHECK(win_drain, "drain: not draining")
    t0 = cyc;
    while (!(dut_ost == 3'd0 && dut.pq_empty && !dut.pk_open) && cyc - t0 < 1000) @(posedge aclk);
    repeat (20) @(posedge aclk);
    `CHECK(n_drained == 1024 / PKT_BEATS, $sformatf("drain: %0d rdma packets dropped, expected %0d", n_drained, 1024 / PKT_BEATS))
    `CHECK(reqs.size() == 0 && net_beats.size() == 0, $sformatf("drain: %0d requests, %0d net beats out", reqs.size(), net_beats.size()))
    $display("drain: bus waited %0d cycles (DRAIN %0d), %0d packets dropped", took, DRAIN, n_drained);
    bursts.delete();
    win_shut = 0;
    add_run(W1 + 64'hF000, 64, 4);
    run("after the drain: local packets");
    `CHECK(win_drain, "drain: cleared without a reset")
endtask

initial begin
    win_t w;
    repeat (10) @(posedge aclk);
    aresetn = 1;
    repeat (10) @(posedge aclk);

    w = '{valid: 1, route: 0, pid: 3, dst_pid: 0, base: 48'h1000_0000, len: 64'h10_0000, ustart: W1};
    program_win(1, w);
    // rdma bindings: base is the far export reference {index, offset}
    w = '{valid: 1, route: 1, pid: 5, dst_pid: 0, base: {8'd3, 40'h10_0000}, len: 64'h10_0000, ustart: W2};
    program_win(2, w);
    w = '{valid: 1, route: 0, pid: 4, dst_pid: 0, base: 48'h3000_0000, len: 512, ustart: W3};
    program_win(3, w);
    w = '{valid: 0, route: 0, pid: 4, dst_pid: 0, base: 48'h4000_0000, len: 64'h10_0000, ustart: W4};
    program_win(4, w);
    w = '{valid: 1, route: 1, pid: 6, dst_pid: 0, base: {8'd7, 40'h0}, len: 64'h400_0000, ustart: W5};
    program_win(5, w);

    bp = 0;
    suite("");
    bp = 1;
    suite("bp: ");
    // AW in the same cycle as its first W beat; AW two cycles after the
    // previous burst's last beat was taken (W one cycle ahead of its AW)
    pace = 1; lead = 0;
    bp = 0; suite("aw with w: ");
    bp = 1; suite("aw with w, bp: ");
    pace = 2; lag = 2;
    bp = 0; suite("w ahead: ");
    bp = 1; suite("w ahead, bp: ");
    bp = 0; pace = 0;

    rate("rate, AW with the first W", 1, 0, 4.0);
    rate("rate, AW 1 beat ahead", 1, 1, 4.0);
    rate("rate, AW 2 beats ahead", 1, 2, 4.0);
    rate("rate, AW 4 beats ahead", 1, 4, 4.0);
    rate("rate, AW the cycle after the last W", 2, 1, 4.0);
    rate("rate, AW 2 cycles after the last W", 2, 2, 4.0);
    rate("rate, AW 4 cycles after the last W", 2, 4, 4.0);
    rate("rate, AW with the first W, a drop inside", 1, 0, 4.0, 1);
    // W far ahead of its AW: the W buffer fills, the bus waits (no rate)
    rate("rate, AW 12 cycles after the last W", 2, 12, 0.0);
    // last: the drain lasts until reset
    drain_test();

    if (errors == 0) $display("TB PASS (tb_loom_ingress)");
    else             $display("TB FAIL (tb_loom_ingress): %0d errors", errors);
    $finish;
end

initial begin
    #20ms;
    $display("TB FAIL (tb_loom_ingress): timeout: ostate %0d pq_empty %0d pk_open %0d w_v %0d b_act %0d df_tvalid %0d b_seen %0d",
             dut_ost, dut.pq_empty, dut.pk_open, dut.w_v, dut.b_act, dut.df_tvalid, b_seen);
    $finish;
end

endmodule
