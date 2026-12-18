`timescale 1ns / 1ps

import lynxTypes::*;

/**
 * tb_loom_switch_top - the generated wrapper (design_user_logic_c0_0, which
 * includes vfpga_top.svh) with the TB as the shell: AXI-Lite on the CSR page,
 * AXI4 on the uwin, sq_wr / cq_wr, the host and rdma send streams, and
 * rq_wr + axis_rrsp_recv for incoming messages.
 *
 * Covers: window and export programming and CSR readback; bulk and stores
 * through the uwin on both routes, exact (an rdma packet is self-describing:
 * RETH = the binding's far export reference + offset, no header); the ack
 * window holding rdma packets and releasing them on acks; loom_rx landing
 * every packet on its own inside an export (inline stores, bulk packets,
 * writes posted ahead of their data, drops for no export and out of bounds,
 * orphan beats), under backpressure; the ingress and loom_rx racing for
 * sq_wr, with the arbitration invariants checked every cycle; a long copy
 * through the uwin replayed into loom_rx as the far stack delivers it,
 * landing byte-exact; the counters, including the shell's write path ones.
 * Gets: loom_rd answers an incoming get (host read, response packets,
 * completion), rejects bad ones with the error completion, stays under the
 * ack window, and shares the payload stream with the ingress in request
 * order. Reads on the uwin (loom_read): a read of an rdma window becomes a
 * get request; window 3 is bound to export 7 HERE, so the request is
 * replayed into loom_rx as the far side, loom_rd answers, and the answer is
 * replayed into loom_rx as the reader, which answers R: a CPU-sized load,
 * bursts in flight answered out of order (whole, unaligned, narrow, fixed),
 * reads that fail (all ones), a read after an open write packet, and all
 * slots in use, then wrapping, under backpressure. Reads that continue each
 * other share one get: a page of 256 B reads, the reads that must not join
 * (a gap, going back, the next page, the next window), the timer, a page
 * boundary, CPU loads inside lines, a shared get the far side rejects, and
 * the shared answer kept until its last read is answered. Read-ahead (T26-T33,
 * T35): streams answered from blocks, every drop, rejected blocks, the ring
 * wrapping, pages wanted after a drop, the ramp's bounds, no stream while old
 * blocks are out, read-ahead switched off mid-stream, the default start rule
 * (T37), no quiet time after a drop by a read (T38); T34 reads in flight
 * across the slot pointers' wrap. PCIe's rules (jigsaw/DESIGN.md,
 * T40-T47, written to fail on the build before the transaction layer):
 * exact bytes for stores, unaligned DMA, loads and MSI messages; a read's
 * answer behind the device's earlier writes, at both switches; a read
 * behind the same requester's earlier write, at both switches. Exact bytes
 * in depth (T48-T52): every mask shape on both routes, export bounds, every
 * load size at every lane and the burst kinds, the realigner with reads the
 * shell splits anywhere, narrow loads in flight. Order under load
 * (T53-T55): answers behind the device's writes with W ahead of AW and
 * random acks; gets behind every earlier landing with late, jittered
 * completions; R behind 0-3 packets and a masked write.
 */
module tb_loom_switch_top;

logic aclk = 0;
logic aresetn = 0;
always #2 aclk = ~aclk;

AXI4L axi_ctrl (.aclk(aclk), .aresetn(aresetn));
AXI4  axi_udata (.aclk(aclk));
metaIntf #(.STYPE(irq_not_t)) notify (.*);
metaIntf #(.STYPE(req_t)) sq_rd (.*);
metaIntf #(.STYPE(req_t)) sq_wr (.*);
metaIntf #(.STYPE(ack_t)) cq_rd (.*);
metaIntf #(.STYPE(ack_t)) cq_wr (.*);
metaIntf #(.STYPE(req_t)) rq_rd (.*);
metaIntf #(.STYPE(req_t)) rq_wr (.*);
AXI4SR axis_host_recv [N_STRM_AXI] (.*);
AXI4SR axis_host_send [N_STRM_AXI] (.*);
AXI4SR axis_rreq_recv [N_RDMA_AXI] (.*);
AXI4SR axis_rreq_send [N_RDMA_AXI] (.*);
AXI4SR axis_rrsp_recv [N_RDMA_AXI] (.*);
AXI4SR axis_rrsp_send [N_RDMA_AXI] (.*);

// The shell's host DMA boundary pulses (dynamic_top dbg_host_out), driven by T9
logic [16:0] dbg_host_out = '0;

design_user_logic_c0_0 inst_dut (
    .axi_ctrl(axi_ctrl), .dbg_host_out(dbg_host_out), .axi_udata(axi_udata), .notify(notify),
    .sq_rd(sq_rd), .sq_wr(sq_wr), .cq_rd(cq_rd), .cq_wr(cq_wr),
    .rq_rd(rq_rd), .rq_wr(rq_wr),
    .axis_host_recv(axis_host_recv), .axis_host_send(axis_host_send),
    .axis_rreq_recv(axis_rreq_recv), .axis_rreq_send(axis_rreq_send),
    .axis_rrsp_recv(axis_rrsp_recv), .axis_rrsp_send(axis_rrsp_send),
    .aclk(aclk), .aresetn(aresetn)
);

int errors = 0;
`define CHECK(c, msg) if (!(c)) begin errors++; $display("FAIL [%0t] %s", $time, msg); end

localparam integer      UWIN_BITS = AXI_BPSS_BAR_BITS - 1;   // as vfpga_top: the uwin is the BAR's upper half
localparam longint      UWIN_BASE = 64'h1 << UWIN_BITS;      // its BAR offset (28-bit BAR: 0x0800_0000)
localparam logic [47:0] STAGING = 48'h7d24_8ca0_0000;
localparam logic [47:0] B1 = 48'h7f10_0000_0000;   // window 1: local, pid 3
localparam logic [47:0] B2 = {8'd2, 40'h0};        // window 2: rdma, QP pid 5, far export 2
// This host's exports: 2 (pid 9, 1 MiB) and 7 (pid 7, 4 MiB)
localparam logic [47:0] X2 = 48'h7e20_0000_0000;
localparam logic [47:0] X7 = 48'h7e70_0000_0000;
localparam longint      U1 = 64'h000_0000;
localparam longint      U2 = 64'h010_0000;
localparam longint      U3 = 64'h020_0000;            // window 3: rdma, QP pid 5, export 7 HERE at 0x3000
localparam logic [47:0] R3 = {8'd7, 40'h3000};
localparam longint      U4 = 64'h030_0000;            // window 4: rdma, export 5 here (not programmed)
localparam logic [47:0] R4 = {8'd5, 40'h0};
localparam longint      U5 = 64'h040_0000;            // windows 5 and 6: rdma, export 7 here, 2 KiB each,
localparam logic [47:0] R5 = {8'd7, 40'h10_0000};     // meeting in the middle of one page
localparam longint      U6 = 64'h040_0800;
localparam logic [47:0] R6 = {8'd7, 40'h20_0000};
localparam logic [63:0] RA_EARLY = 64'h200;         // RD_CTL[9]: a stream starts on the second consecutive read
localparam logic [63:0] RA_FIRST = RA_EARLY | (64'd2 << 24);   // ... and 2 pages ahead at the start: the first build
localparam logic [63:0] RA_OLD   = 64'h400;         // RD_CTL[10]: the old start rule (T26-T38; T58/T59 the new one)
localparam longint      U7 = 64'h050_0000;            // window 7: rdma, export 7 here at 0, 1 MiB (read-ahead)
localparam longint      U8 = 64'h060_0000;            // window 8 (T51): rdma, export 7 here at 0x5800 (half a page off)
localparam logic [47:0] R7 = {8'd7, 40'h0};

function automatic logic [AXI_DATA_BITS-1:0] pat(input longint uaddr);
    logic [AXI_DATA_BITS-1:0] d;
    for (int l = 0; l < 8; l++) d[64*l +: 64] = {32'hC0DE_0000 + 32'(l), 32'(uaddr)};
    return d;
endfunction
function automatic logic [63:0] word(input int w);
    return 64'hFF << (8*w);
endfunction
// What the host-read mock returns for a read at addr (hrnd, T62: random data, every bit of a line 0 and 1 over lines)
bit hrnd = 0;
function automatic logic [AXI_DATA_BITS-1:0] hpat(input logic [47:0] addr);
    logic [AXI_DATA_BITS-1:0] d;
    if (hrnd) begin
        for (int l = 0; l < 8; l++) begin                   // splitmix64 of the word's address
            logic [63:0] x;
            x = 64'(addr) + 64'(8*l) + 64'h9e3779b97f4a7c15;
            x = (x ^ (x >> 30)) * 64'hbf58476d1ce4e5b9; x = (x ^ (x >> 27)) * 64'h94d049bb133111eb;
            d[64*l +: 64] = x ^ (x >> 31);
        end
        return d;
    end
    for (int l = 0; l < 8; l++) d[64*l +: 64] = {32'hBEEF_0000 + 32'(l), 32'(addr)};
    return d;
endfunction
// A byte of host memory as the host-read mock holds it, and a beat of the
// bytes [a, a + n) packed from lane 0 (n > 64: the first 64)
function automatic logic [7:0] hbyte(input longint a);
    logic [AXI_DATA_BITS-1:0] l;
    l = hpat(48'(a & ~64'h3F));
    return l[8 * (a & 64'h3F) +: 8];
endfunction
function automatic logic [AXI_DATA_BITS-1:0] hbeat(input longint a, input int n);
    logic [AXI_DATA_BITS-1:0] d = '0;
    for (int i = 0; i < 64 && i < n; i++) d[8*i +: 8] = hbyte(a + i);
    return d;
endfunction
function automatic logic [AXI_DATA_BITS/8-1:0] hkeep(input int n);
    return (n >= 64) ? '1 : ((AXI_DATA_BITS/8)'(1) << n) - 1;
endfunction
// A get request word: len bytes back to reference ret
function automatic logic [63:0] gword(input int len, input logic [47:0] ret);
    return {16'(len), ret};
endfunction

// ---------------------------------------------------------------------------
// Shell mocks
// ---------------------------------------------------------------------------
bit bp = 0;            // random backpressure on sq_wr and the send streams
bit acks_on = 1;       // the far side acknowledges rdma packets
int acks_owed = 0;

initial begin
    sq_rd.ready = 1;
    cq_rd.valid = 0; cq_rd.data = '0;
    rq_rd.valid = 0; rq_rd.data = '0;
    rq_wr.valid = 0; rq_wr.data = '0;
    axis_host_recv[0].tvalid = 0; axis_host_recv[0].tdata = '0; axis_host_recv[0].tkeep = '0;
    axis_host_recv[0].tlast = 0; axis_host_recv[0].tid = '0;
    axis_host_recv[1].tvalid = 0; axis_host_recv[1].tdata = '0; axis_host_recv[1].tkeep = '0;
    axis_host_recv[1].tlast = 0; axis_host_recv[1].tid = '0;
    axis_rreq_recv[0].tvalid = 0; axis_rreq_recv[0].tdata = '0; axis_rreq_recv[0].tkeep = '0;
    axis_rreq_recv[0].tlast = 0; axis_rreq_recv[0].tid = '0;
    axis_rrsp_recv[0].tvalid = 0; axis_rrsp_recv[0].tdata = '0; axis_rrsp_recv[0].tkeep = '0;
    axis_rrsp_recv[0].tlast = 0; axis_rrsp_recv[0].tid = '0;
    axis_rrsp_send[0].tready = 1;
    notify.ready = 1;
end

// T63: a landing misses the shell's TLB and its MMU waits for the driver. While pf_on, the first landing (dest 1)
// taken from then on misses: it and every landing after it stay in the shell's local write path and none completes
// (pf_first, below). That path holds PF_Q landings behind the shell's one sq_wr register (user_req_mux; then
// local_credits_host_wr's 4-deep queue, its parser and credit stages, the MMU); the next landing stays in that
// register, and sq_wr takes nothing more, rdma requests included (pf_sink), until the driver's fix arrives
// (pf_release). n_wb counts the W beats the card took from the bus.
localparam int PF_Q = 6;
bit     pf_on = 0, pf_sink = 0;
int     pf_n = 0, pf_first = -1;
longint n_wb = 0;
always @(posedge aclk) if (aresetn && axi_udata.wvalid && axi_udata.wready) n_wb++;

always @(posedge aclk) begin
    axi_udata.rready        <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    if (pf_on && sq_wr.valid && sq_wr.ready && sq_wr.data.strm == STRM_HOST && sq_wr.data.dest == 1) begin
        pf_n++;
        if (pf_n > PF_Q) pf_sink = 1;
    end
    sq_wr.ready             <= pf_sink ? 1'b0 : (bp ? ($urandom_range(0, 2) != 0) : 1'b1);
    sq_rd.ready             <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    axis_host_send[0].tready <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    axis_host_send[1].tready <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
    axis_rreq_send[0].tready <= bp ? ($urandom_range(0, 2) != 0) : 1'b1;
end

// Acks: one per rdma request, some cycles later, while acks_on. The shell's
// completion of a landing write (dest 1) that asks for one (last = 1),
// lcmp_dly cycles after it was posted, in order (LCMP_DEF; T44 and T46 make
// them late). Every landing write is logged (wr1_post: the cycle it was
// posted; wr1_cmp: completed, -1 not), and so are the host reads (rd_t) and
// the R beats (r_t), on the same clock.
localparam int LCMP_DEF = 16;
int     lcmp_dly = LCMP_DEF;
int     lcmp_jit = 0;          // T54: up to this many cycles more, still in order
longint lc_last = 0;
longint lc_cyc = 0;
longint wr1_post [$], wr1_cmp [$], lc_due [$], rd_t [$], r_t [$];
int     lc_idx [$];
always @(posedge aclk) begin
    lc_cyc++;
    cq_wr.valid <= 1'b0;
    cq_wr.data  <= '0;
    if (aresetn && sq_wr.valid && sq_wr.ready && sq_wr.data.strm == STRM_HOST && sq_wr.data.dest == 1) begin
        if (pf_on && pf_first < 0) pf_first = wr1_post.size();
        wr1_post.push_back(lc_cyc); wr1_cmp.push_back(-1);
        if (lcmp_dly > 0 && sq_wr.data.last) begin
            longint due;
            due = lc_cyc + lcmp_dly + ((lcmp_jit > 0) ? longint'($urandom_range(lcmp_jit, 0)) : 0);
            if (due < lc_last) due = lc_last;
            lc_last = due;
            lc_due.push_back(due); lc_idx.push_back(wr1_post.size() - 1);
        end
    end
    if (aresetn && sq_rd.valid && sq_rd.ready) rd_t.push_back(lc_cyc);
    if (aresetn && axi_udata.rvalid && axi_udata.rready) r_t.push_back(lc_cyc);
    if (sq_wr.valid && sq_wr.ready && sq_wr.data.strm == STRM_RDMA) acks_owed++;
    if (acks_on && acks_owed > 0 && $urandom_range(0, 3) == 0) begin
        cq_wr.valid       <= 1'b1;
        cq_wr.data.remote <= 1'b1;
        acks_owed--;
    end else if (lc_due.size() != 0 && lc_due[0] <= lc_cyc && !(pf_on && pf_first >= 0 && lc_idx[0] >= pf_first)) begin
        cq_wr.valid     <= 1'b1;
        cq_wr.data.dest <= 1;
        wr1_cmp[lc_idx[0]] = lc_cyc;
        void'(lc_due.pop_front()); void'(lc_idx.pop_front());
    end
end

// ---------------------------------------------------------------------------
// Capture
// ---------------------------------------------------------------------------
req_t wr_ing [$], wr_rx [$], wr_rd [$];   // sq_wr handshakes, by producer
typedef struct { bit rd; int beats; int len; logic [47:0] va; } netreq_t;
netreq_t net_req [$];                      // rdma requests in the order taken
req_t rd_log [$];                          // sq_rd handshakes
logic [AXI_DATA_BITS-1:0]   h0_d [$], h1_d [$], n_d [$], r_d [$];
logic [AXI_DATA_BITS/8-1:0] h0_k [$], h1_k [$];
bit                         h0_l [$], h1_l [$], n_l [$], r_l [$];
int                         r_id [$];
logic [1:0]                 r_rs [$];

always @(posedge aclk) if (aresetn) begin
    if (sq_wr.valid && sq_wr.ready) begin
        if (inst_dut.rx_takes_wr)  wr_rx.push_back(sq_wr.data);
        else if (inst_dut.sel_rd)  wr_rd.push_back(sq_wr.data);
        else                       wr_ing.push_back(sq_wr.data);
        if (!inst_dut.rx_takes_wr && sq_wr.data.strm == STRM_RDMA) begin
            netreq_t nr;
            nr.rd    = inst_dut.sel_rd;
            nr.beats = int'(sq_wr.data.len + 63) / 64;
            nr.len   = int'(sq_wr.data.len);
            nr.va    = sq_wr.data.vaddr;
            net_req.push_back(nr);
        end
    end
    if (sq_rd.valid && sq_rd.ready) rd_log.push_back(sq_rd.data);
    if (axis_host_send[0].tvalid && axis_host_send[0].tready) begin
        h0_d.push_back(axis_host_send[0].tdata); h0_k.push_back(axis_host_send[0].tkeep);
        h0_l.push_back(axis_host_send[0].tlast);
    end
    if (axis_host_send[1].tvalid && axis_host_send[1].tready) begin
        h1_d.push_back(axis_host_send[1].tdata); h1_l.push_back(axis_host_send[1].tlast);
        h1_k.push_back(axis_host_send[1].tkeep);
    end
    if (axis_rreq_send[0].tvalid && axis_rreq_send[0].tready) begin
        n_d.push_back(axis_rreq_send[0].tdata); n_l.push_back(axis_rreq_send[0].tlast);
    end
    if (axi_udata.rvalid && axi_udata.rready) begin
        r_d.push_back(axi_udata.rdata); r_l.push_back(axi_udata.rlast);
        r_id.push_back(int'(axi_udata.rid)); r_rs.push_back(axi_udata.rresp);
    end
end

// loom_read: the cycle of the last AR taken and of the last get request
// handed to the ingress, the get requests so far, and the head slot pointer
// when the last AR was taken
longint cyc = 0, t_ar = 0, t_get = 0;
int     n_get = 0;
logic [6:0] rp_at_ar;
always @(posedge aclk) begin
    cyc++;
    if (axi_udata.arvalid && axi_udata.arready) begin t_ar = cyc; rp_at_ar = inst_dut.inst_loom_read.rp; end
    if (inst_dut.get_valid && inst_dut.get_ready) begin t_get = cyc; n_get++; end
end
int CO;     // loom_read's timer
initial CO = inst_dut.inst_loom_read.CO_WAIT;

// Arbitration invariants: sq_wr carries loom_rx's request whenever it has
// one, else the ingress's or loom_rd's (whichever is selected, and it has
// one), and never a request nobody presented
always @(posedge aclk) if (aresetn) begin
    if (sq_wr.valid) begin
        `CHECK(inst_dut.rx_wr_valid || inst_dut.ing_wr_valid || inst_dut.rd_wr_valid, "sq_wr valid with no producer")
        if (inst_dut.rx_wr_valid) begin
            `CHECK(sq_wr.data === inst_dut.rx_wr_req, "rx had a request, sq_wr carried another")
        end else if (inst_dut.sel_rd) begin
            `CHECK(inst_dut.rd_wr_valid && sq_wr.data === inst_dut.rd_wr_req, "loom_rd selected, sq_wr carried another")
        end else begin
            `CHECK(inst_dut.ing_wr_valid && sq_wr.data === inst_dut.ing_wr_req, "sq_wr carried something other than the ingress's request")
        end
    end
    `CHECK(!(inst_dut.cnt_wr_blk_rx), "loom_rx waited its turn")
end

// Host-read mock: every sq_rd answered in order on axis_host_recv[1] with
// exactly the len bytes at vaddr, packed from lane 0 as the shell's DMA read
// delivers them: one DMA read per host page touched (hfrag bytes, 4 KiB; T51
// sets it smaller to split reads anywhere), each from lane 0 with its last
// beat partial (tkeep from the byte count) and tlast; gaps under bp. Memory
// holds hpat(line) in every 64 B line: a read of whole lines returns
// hpat(vaddr + 64 j).
int hfrag = 4096;
req_t rdq [$];
always @(posedge aclk) if (aresetn && sq_rd.valid && sq_rd.ready) rdq.push_back(sq_rd.data);
initial begin
    forever begin
        @(negedge aclk);
        if (rdq.size() > 0) begin
            req_t r;
            int n;
            longint fa, fe, re;
            r = rdq[0];
            fa = longint'(r.vaddr);
            re = fa + longint'(r.len);
            n = 0;
            while (fa < re) begin
                fe = (fa / hfrag + 1) * hfrag;
                if (fe > re) fe = re;
                for (longint b = fa; b < fe; b += 64) begin
                    int nb;
                    nb = int'((fe - b > 64) ? 64 : fe - b);
                    while (bp && $urandom_range(0, 2) == 0) @(negedge aclk);
                    axis_host_recv[1].tdata = hbeat(b, nb);
                    axis_host_recv[1].tkeep = hkeep(nb);
                    axis_host_recv[1].tlast = (b + 64 >= fe); axis_host_recv[1].tvalid = 1;
                    do @(posedge aclk); while (!axis_host_recv[1].tready);
                    @(negedge aclk);
                    axis_host_recv[1].tvalid = 0;
                end
                fa = fe;
            end
            rdl_t.push_back(lc_cyc);
            void'(rdq.pop_front());
        end
    end
end


// T58 (read-ahead performance): the network as a wire with a fixed one-way delay and a fixed rate. While wire_on,
// every rdma packet this switch sends (get requests, loom_rd's answers) goes back into loom_rx as the far side or
// the reader would receive it, in a fixed order: a packet leaves once its last beat has been handed over and its
// direction's link is free (WIRE_BPC bytes a cycle; get requests travel one direction, everything else the other),
// arrives wire_dly cycles after its last byte left, and arrivals are delivered in arrival order. The far side's
// host reads are the host-read mock above. n_rlast counts the reads answered (R beats with rlast).
localparam int WIRE_BPC = 48;          // 12 GB/s at 250 MHz: 100 Gb/s less the headers
bit     wire_on = 0, w_busy = 0;
int     wire_dly = 800;
typedef struct { longint due; int len; logic [47:0] va; int nb; } wpkt_t;
wpkt_t  wq0 [$], wq1 [$];              // in flight: get requests, answers
logic [AXI_DATA_BITS-1:0] wb0 [$], wb1 [$];
longint wfree [2] = '{0, 0};
longint n_rlast = 0;
always @(posedge aclk) if (aresetn && axi_udata.rvalid && axi_udata.rready && axi_udata.rlast) n_rlast++;
initial forever begin
    @(negedge aclk);
    if (wire_on) begin
        while (net_req.size() != 0 && n_d.size() >= net_req[0].beats) begin
            netreq_t nr;
            wpkt_t   p;
            int      d;
            longint  leave;
            nr = net_req.pop_front();
            d  = (nr.va == {8'hFF, 40'd0} && n_d[0][7:0] == 8'd3) ? 0 : 1;
            leave = (wfree[d] > lc_cyc) ? wfree[d] : lc_cyc;
            wfree[d] = leave + (nr.beats * 64 + WIRE_BPC - 1) / WIRE_BPC;
            p.due = wfree[d] + wire_dly; p.len = nr.beats * 64; p.va = nr.va; p.nb = nr.beats;
            if (d == 0) wq0.push_back(p); else wq1.push_back(p);
            for (int j = 0; j < nr.beats; j++) begin
                if (d == 0) wb0.push_back(n_d.pop_front()); else wb1.push_back(n_d.pop_front());
                void'(n_l.pop_front());
            end
        end
    end
end
initial forever begin
    @(negedge aclk);
    if (wire_on) begin
        int d;
        d = -1;
        if (wq0.size() != 0 && wq0[0].due <= lc_cyc) d = 0;
        if (wq1.size() != 0 && wq1[0].due <= lc_cyc && (d < 0 || wq1[0].due < wq0[0].due)) d = 1;
        if (d >= 0) begin
            wpkt_t p;
            logic [AXI_DATA_BITS-1:0] b [$];
            w_busy = 1;
            b.delete();
            p = (d == 0) ? wq0.pop_front() : wq1.pop_front();
            for (int j = 0; j < p.nb; j++) b.push_back((d == 0) ? wb0.pop_front() : wb1.pop_front());
            rx_lock.get();
            rx_packet(p.len, b, p.va);
            rx_lock.put();
            w_busy = 0;
        end
    end
end

// Until nothing is on the wire and the switch is idle
task automatic wire_drain();
    do begin
        while (wq0.size() != 0 || wq1.size() != 0 || w_busy || net_req.size() != 0) @(posedge aclk);
        quiesce();
    end while (wq0.size() != 0 || wq1.size() != 0 || w_busy || net_req.size() != 0);
endtask

// T24 (latency at zero load): the cycle of every handshake on the switch's
// edges while lat_on
bit lat_on = 0;
longint ev_aw [$], ev_w1 [$], ev_wl [$], ev_ing [$], ev_nb1 [$], ev_nbl [$], ev_rq [$], ev_rr1 [$], ev_rrl [$],
        ev_rx [$], ev_h1 [$], ev_ar [$], ev_sqrd [$], ev_hr [$], ev_rd [$], ev_r [$];
bit w_mid = 0, nb_mid = 0, rr_mid = 0;
always @(posedge aclk) if (aresetn && lat_on) begin
    if (axi_udata.awvalid && axi_udata.awready) ev_aw.push_back(cyc);
    if (axi_udata.wvalid && axi_udata.wready) begin
        if (!w_mid) ev_w1.push_back(cyc);
        if (axi_udata.wlast) ev_wl.push_back(cyc);
        w_mid = !axi_udata.wlast;
    end
    if (sq_wr.valid && sq_wr.ready) begin
        if (inst_dut.rx_takes_wr) ev_rx.push_back(cyc);
        else if (inst_dut.sel_rd) ev_rd.push_back(cyc);
        else                      ev_ing.push_back(cyc);
    end
    if (axis_rreq_send[0].tvalid && axis_rreq_send[0].tready) begin
        if (!nb_mid) ev_nb1.push_back(cyc);
        if (axis_rreq_send[0].tlast) ev_nbl.push_back(cyc);
        nb_mid = !axis_rreq_send[0].tlast;
    end
    if (rq_wr.valid && rq_wr.ready) ev_rq.push_back(cyc);
    if (axis_rrsp_recv[0].tvalid && axis_rrsp_recv[0].tready) begin
        if (!rr_mid) ev_rr1.push_back(cyc);
        if (axis_rrsp_recv[0].tlast) ev_rrl.push_back(cyc);
        rr_mid = !axis_rrsp_recv[0].tlast;
    end
    if (axis_host_send[1].tvalid && axis_host_send[1].tready) ev_h1.push_back(cyc);
    if (axi_udata.arvalid && axi_udata.arready) ev_ar.push_back(cyc);
    if (sq_rd.valid && sq_rd.ready) ev_sqrd.push_back(cyc);
    if (axis_host_recv[1].tvalid && axis_host_recv[1].tready) ev_hr.push_back(cyc);
    if (axi_udata.rvalid && axi_udata.rready) ev_r.push_back(cyc);
end
task automatic lat_clear();
    ev_aw = {}; ev_w1 = {}; ev_wl = {}; ev_ing = {}; ev_nb1 = {}; ev_nbl = {}; ev_rq = {}; ev_rr1 = {}; ev_rrl = {};
    ev_rx = {}; ev_h1 = {}; ev_ar = {}; ev_sqrd = {}; ev_hr = {}; ev_rd = {}; ev_r = {};
    w_mid = 0; nb_mid = 0; rr_mid = 0;
endtask
// one latency line: cycles (and ns at 250 MHz) from a to b; a missing event is an error
task automatic lat(input string what, input longint a [$], input int ia, input longint b [$], input int ib);
    longint d;
    `CHECK(a.size() > ia && b.size() > ib, $sformatf("T24 %s: event missing (%0d, %0d)", what, a.size(), b.size()))
    if (a.size() <= ia || b.size() <= ib) return;
    d = b[ib] - a[ia];
    `CHECK(d >= 0 && d < 2000, $sformatf("T24 %s: %0d cycles", what, d))
    $display("lat  %-58s %5d cycles %7.1f ns", what, d, 4.0 * d);
endtask

// ---------------------------------------------------------------------------
// AXI-Lite (CSR page) and AXI4 (uwin) masters
// ---------------------------------------------------------------------------
task automatic csr_wr(input int word, input logic [63:0] data);
    @(negedge aclk);
    axi_ctrl.awaddr = 64'(word * 8); axi_ctrl.awvalid = 1;
    axi_ctrl.wdata = data; axi_ctrl.wstrb = 8'hFF; axi_ctrl.wvalid = 1; axi_ctrl.bready = 1;
    do @(posedge aclk); while (!(axi_ctrl.awready && axi_ctrl.wready));
    @(negedge aclk);
    axi_ctrl.awvalid = 0; axi_ctrl.wvalid = 0;
    while (!axi_ctrl.bvalid) @(posedge aclk);
    @(negedge aclk);
endtask

task automatic csr_rd(input int word, output logic [63:0] data);
    @(negedge aclk);
    axi_ctrl.araddr = 64'(word * 8); axi_ctrl.arvalid = 1; axi_ctrl.rready = 1;
    do @(posedge aclk); while (!axi_ctrl.arready);
    @(negedge aclk);
    axi_ctrl.arvalid = 0;
    while (!axi_ctrl.rvalid) @(posedge aclk);
    data = axi_ctrl.rdata;
    @(negedge aclk);
endtask

task automatic program_win(input int idx, input bit route, input int pid, input int dst_pid,
                           input logic [47:0] base, input longint len, input longint ustart);
    csr_wr(0, 64'(idx));
    csr_wr(1, {62'b0, route, 1'b1});
    csr_wr(2, 64'(pid) | (64'(dst_pid) << 8));
    csr_wr(3, 64'(base));
    csr_wr(4, 64'(len));
    csr_wr(80, 64'(ustart));
    csr_wr(5, 64'd1);
endtask

semaphore uwin_lock = new(1);
int uwin_id = 0;
longint wt [longint];      // T53: the cycle each uwin line's W beat was handed over (uwr)
longint rdl_t [$];         // T53: the cycle each host read's last beat was handed over
task automatic uwr(input longint uaddr, input int beats, input logic [63:0] strb = '1);
    uwin_lock.get();
    @(negedge aclk);
    axi_udata.awaddr = UWIN_BASE + uaddr; axi_udata.awlen = 8'(beats - 1);
    axi_udata.awid = 6'(uwin_id++); axi_udata.awvalid = 1;
    do @(posedge aclk); while (!axi_udata.awready);
    @(negedge aclk);
    axi_udata.awvalid = 0;
    for (int j = 0; j < beats; j++) begin
        axi_udata.wdata = pat(uaddr + 64*j); axi_udata.wstrb = strb;
        axi_udata.wlast = (j == beats - 1); axi_udata.wvalid = 1;
        do @(posedge aclk); while (!axi_udata.wready);
        wt[uaddr + 64*j] = lc_cyc;
        @(negedge aclk);
    end
    axi_udata.wvalid = 0;
    while (!axi_udata.bvalid) @(posedge aclk);
    @(negedge aclk);
    uwin_lock.put();
endtask

initial begin
    axi_udata.awburst = 2'b01; axi_udata.awsize = 3'd6; axi_udata.awcache = 0; axi_udata.awlock = 0;
    axi_udata.awprot = 0; axi_udata.awqos = 0; axi_udata.awregion = 0; axi_udata.awvalid = 0;
    axi_udata.arvalid = 0; axi_udata.wvalid = 0; axi_udata.bready = 1;
    axi_udata.araddr = 0; axi_udata.arlen = 0; axi_udata.arid = 0; axi_udata.arburst = 1;
    axi_udata.arsize = 6; axi_udata.arcache = 0; axi_udata.arlock = 0; axi_udata.arprot = 0;
    axi_udata.arqos = 0; axi_udata.arregion = 0;
end

// ---------------------------------------------------------------------------
// Incoming messages: rq_wr per packet, then its beats on axis_rrsp_recv
// ---------------------------------------------------------------------------
semaphore rx_lock = new(1);
task automatic program_export(input int idx, input int pid, input logic [47:0] base, input longint len);
    csr_wr(176, 64'(idx));
    csr_wr(177, 64'd1);
    csr_wr(178, 64'(pid));
    csr_wr(179, 64'(base));
    csr_wr(180, 64'(len));
    csr_wr(181, 64'd1);
endtask

// One packet as the far stack delivers it: rq_wr {RETH address, payload
// length, last} first, then the beats
task automatic rx_packet(input int len, input logic [AXI_DATA_BITS-1:0] beats [$], input logic [47:0] reth);
    @(negedge aclk);
    rq_wr.data = '0; rq_wr.data.pid = 6'd2; rq_wr.data.vaddr = reth; rq_wr.data.len = len[LEN_BITS-1:0];
    rq_wr.data.last = 1;
    rq_wr.valid = 1;
    do @(posedge aclk); while (!rq_wr.ready);
    @(negedge aclk);
    rq_wr.valid = 0;
    foreach (beats[i]) begin
        axis_rrsp_recv[0].tdata = beats[i]; axis_rrsp_recv[0].tkeep = '1;
        axis_rrsp_recv[0].tlast = (i == beats.size() - 1); axis_rrsp_recv[0].tvalid = 1;
        do @(posedge aclk); while (!axis_rrsp_recv[0].tready);
        @(negedge aclk);
    end
    axis_rrsp_recv[0].tvalid = 0;
endtask

// An incoming get request: RETH {0xFF, 0}, one beat {op 3, len 8; the
// reference to read here {idx, off}; the request word}
task automatic rx_get(input int idx, input longint off, input logic [63:0] gw);
    logic [AXI_DATA_BITS-1:0] b [$];
    logic [AXI_DATA_BITS-1:0] h = '0;
    h[63:0] = {28'd0, 28'd8, 8'd3}; h[127:64] = {16'b0, 8'(idx), 40'(off)}; h[191:128] = gw;
    b.push_back(h);
    rx_lock.get();
    rx_packet(64, b, {8'hFF, 40'd0});
    rx_lock.put();
endtask

// The response to a get of len bytes (whole lines) from export base + soff,
// back to ret: the read, then wr_rd's packets (each its own beats in n_d),
// then the completion: a masked write of cval (8 B) at ret + len
task automatic exp_get(input string name, input logic [47:0] base, input longint soff, input int len,
                       input int pid, input logic [47:0] ret, input logic [63:0] cval);
    int at = 0;
    req_t r;
    logic [AXI_DATA_BITS-1:0] h;
    `CHECK(rd_log.size() == 1, $sformatf("%s: %0d host reads", name, rd_log.size()))
    if (rd_log.size() != 0) begin
        r = rd_log.pop_front();
        `CHECK(r.opcode == LOCAL_READ && r.strm == STRM_HOST && r.dest == 1 && r.pid == pid &&
               r.vaddr == base + 48'(soff) && r.len == LEN_BITS'(len),
               $sformatf("%s: read op %0d dest %0d pid %0d va %h len %0d", name, r.opcode, r.dest, r.pid, r.vaddr, r.len))
    end
    while (at < len) begin
        int plen = (len - at > PMTU_BYTES) ? PMTU_BYTES : len - at;
        `CHECK(wr_rd.size() != 0, $sformatf("%s: response packet at %0d missing", name, at))
        if (wr_rd.size() == 0) return;
        r = wr_rd.pop_front();
        `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.strm == STRM_RDMA && r.mode && r.dest == 0 && r.pid == 5 &&
               r.last && r.vaddr == ret + 48'(at) && r.len == LEN_BITS'(plen),
               $sformatf("%s: response at %0d: op %0d va %h len %0d pid %0d", name, at, r.opcode, r.vaddr, r.len, r.pid))
        for (int j = 0; j < plen / 64; j++)
            `CHECK(n_d.size() != 0 && n_d.pop_front() == hpat(base + 48'(soff + at + 64*j)) &&
                   n_l.pop_front() == (j == plen/64 - 1), $sformatf("%s: response beat %0d", name, at/64 + j))
        at += plen;
    end
    `CHECK(wr_rd.size() == 1, $sformatf("%s: %0d requests after the data, want the completion", name, wr_rd.size()))
    if (wr_rd.size() == 0) return;
    r = wr_rd.pop_front();
    `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.vaddr == {8'hFF, 40'd0} && r.len == 128 && r.pid == 5,
           $sformatf("%s: completion request va %h len %0d", name, r.vaddr, r.len))
    `CHECK(n_d.size() >= 2, $sformatf("%s: completion: %0d beats", name, n_d.size()))
    if (n_d.size() < 2) return;
    h = n_d.pop_front(); void'(n_l.pop_front());
    `CHECK(h[63:0] == {28'd0, 28'd64, 8'd4} && h[127:64] == 64'(ret + 48'(len)) && h[191:128] == 64'hFF,
           $sformatf("%s: completion header %h, want 8 B at %h", name, h[191:0], ret + 48'(len)))
    h = n_d.pop_front();
    `CHECK(h[63:0] == cval && n_l.pop_front(), $sformatf("%s: completion %h, want %h", name, h[63:0], cval))
endtask

// An 8 B store as a masked write: RETH {0xFF, 0}, a header beat {op 4, len
// 64; the line's reference {idx, off rounded down to 64}; the mask of the
// word}, then the line with data on the word's lanes (off 8 B-aligned)
task automatic rx_inline(input int idx, input longint off, input logic [63:0] data);
    logic [AXI_DATA_BITS-1:0] b [$];
    logic [AXI_DATA_BITS-1:0] h = '0, d = '0;
    int lane;
    lane = int'(off % 64);
    h[63:0] = {28'd0, 28'd64, 8'd4}; h[127:64] = {16'b0, 8'(idx), 40'(off - lane)}; h[191:128] = 64'hFF << lane;
    d[8*lane +: 64] = data;
    b.push_back(h); b.push_back(d);
    rx_lock.get();
    rx_packet(128, b, {8'hFF, 40'd0});
    rx_lock.put();
endtask

// len bytes into export idx at off, in PMTU packets, each self-describing
// (RETH = {idx, off + its offset}); payload pat(0), pat(1), ...
task automatic rx_bulk(input int idx, input longint off, input int len);
    logic [AXI_DATA_BITS-1:0] b [$];
    int left = len, k = 0, at = 0;
    rx_lock.get();
    while (left > 0) begin
        int n = (left > PMTU_BYTES) ? PMTU_BYTES / 64 : left / 64;
        b.delete();
        for (int j = 0; j < n; j++) begin b.push_back(pat(64'(k))); k++; end
        rx_packet(64*n, b, {8'(idx), 40'(off + at)});
        at += 64*n; left -= 64*n;
    end
    rx_lock.put();
endtask

// The landing of rx_bulk(idx, off, len) into an export at base, pid: one
// write per packet, contiguous; the payload in order. A write asks for its
// completion (last = 1, tlast on its last beat) unless the next packet was
// already announced (DESIGN.md 3.3); the transfer's last one always does.
task automatic exp_bulk(input string name, input logic [47:0] base, input longint off, input int len, input int pid);
    int at = 0;
    bit tl [$];          // tlast expected per beat
    while (at < len) begin
        int plen = (len - at > PMTU_BYTES) ? PMTU_BYTES : len - at;
        req_t r;
        `CHECK(wr_rx.size() != 0, $sformatf("%s: write at %0d missing", name, at))
        if (wr_rx.size() == 0) return;
        r = wr_rx.pop_front();
        `CHECK(r.opcode == LOCAL_WRITE && r.strm == STRM_HOST && r.dest == 1 && r.pid == pid &&
               r.vaddr == base + 48'(off + at) && r.len == LEN_BITS'(plen) && (r.last || at + plen < len),
               $sformatf("%s: write at %0d: va %h len %0d last %0d pid %0d", name, at, r.vaddr, r.len, r.last, r.pid))
        for (int j = 0; j < plen / 64; j++) tl.push_back(r.last && (j == plen / 64 - 1));
        at += plen;
    end
    `CHECK(wr_rx.size() == 0, $sformatf("%s: %0d extra writes", name, wr_rx.size()))
    `CHECK(h1_d.size() == len / 64, $sformatf("%s: %0d beats landed, want %0d", name, h1_d.size(), len / 64))
    foreach (h1_d[j]) begin
        `CHECK(h1_d[j] == pat(64'(j)), $sformatf("%s: beat %0d", name, j))
        `CHECK(j < tl.size() && h1_l[j] == tl[j], $sformatf("%s: tlast %0d at beat %0d", name, h1_l[j], j))
    end
endtask

// T63: the driver's fix arrives - the MMU goes on; the held landings complete in order
task automatic pf_release();
    @(negedge aclk);
    pf_on = 0; pf_sink = 0; pf_n = 0; pf_first = -1;
endtask

task automatic quiesce();
    int idle = 0;
    while (idle < 64) begin
        @(posedge aclk);
        if (!sq_wr.valid && !inst_dut.inst_loom_rx.busy && inst_dut.inst_loom_ingress.pq_empty &&
            !inst_dut.inst_loom_rd.busy && rdq.size() == 0 && !sq_rd.valid &&
            int'(inst_dut.inst_loom_ingress.ostate) == 0 && !inst_dut.inst_loom_ingress.pk_open &&
            !axis_host_send[0].tvalid && !axis_host_send[1].tvalid && !axis_rreq_send[0].tvalid &&
            !inst_dut.inst_loom_read.busy && !axi_udata.rvalid)
            idle++;
        else idle = 0;
    end
endtask

// Everything captured but the R beats (the loopback keeps those)
task automatic clear_net();
    wr_ing.delete(); wr_rx.delete(); wr_rd.delete(); net_req.delete(); rd_log.delete();
    h0_d.delete(); h0_k.delete(); h0_l.delete(); h1_d.delete(); h1_l.delete(); h1_k.delete(); n_d.delete(); n_l.delete();
    rd_t.delete();
endtask

task automatic clear();
    clear_net();
    r_d.delete(); r_l.delete(); r_id.delete(); r_rs.delete(); r_t.delete();
endtask

// Checks: the next ingress request and its beats
task automatic exp_local(input string name, input logic [47:0] va, input longint uaddr, input int beats);
    req_t r;
    `CHECK(wr_ing.size() != 0, {name, ": no ingress request"})
    if (wr_ing.size() == 0) return;
    r = wr_ing.pop_front();
    `CHECK(r.opcode == LOCAL_WRITE && r.strm == STRM_HOST && r.dest == 0 && r.pid == 3 &&
           r.vaddr == va && r.len == LEN_BITS'(64*beats),
           $sformatf("%s: request op %0d dest %0d pid %0d va %h len %0d", name, r.opcode, r.dest, r.pid, r.vaddr, r.len))
    for (int j = 0; j < beats; j++) begin
        `CHECK(h0_d.size() != 0 && h0_d.pop_front() == pat(uaddr + 64*j) && h0_l.pop_front() == (j == beats-1) &&
               h0_k.pop_front() == '1, $sformatf("%s: beat %0d", name, j))
    end
endtask

task automatic exp_rdma(input string name, input logic [47:0] va, input longint uaddr, input int beats);
    req_t r;
    logic [AXI_DATA_BITS-1:0] h;
    `CHECK(wr_ing.size() != 0, {name, ": no ingress request"})
    if (wr_ing.size() == 0) return;
    r = wr_ing.pop_front();
    `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.strm == STRM_RDMA && r.mode && r.dest == 0 && r.pid == 5 &&
           r.vaddr == va && r.len == LEN_BITS'(64*beats),
           $sformatf("%s: rdma request op %0d va %h len %0d", name, r.opcode, r.vaddr, r.len))
    for (int j = 0; j < beats; j++)
        `CHECK(n_d.size() != 0 && n_d.pop_front() == pat(uaddr + 64*j) && n_l.pop_front() == (j == beats-1),
               $sformatf("%s: beat %0d", name, j))
endtask

// ---------------------------------------------------------------------------
// T40-T47: exact bytes. uwr_s writes beats of pat() with its own first and
// last strobes and records every byte it writes in wexp (by uwin address);
// replay_net hands every rdma packet sent so far to loom_rx as the far stack
// delivers it (window 3 is export 7 here); landed_* rebuild the bytes the
// shell wrote from the write requests and their payload (each write's len
// bytes, packed from lane 0); chk_landed compares them with wexp.
// ---------------------------------------------------------------------------
byte unsigned wexp [longint];      // bytes written into the uwin, by uwin address
byte unsigned lm [longint];        // bytes the shell wrote, by address
int e0;                            // errors before a case

task automatic uwr_s(input longint uaddr, input int beats, input logic [63:0] fstrb, input logic [63:0] lstrb,
                     input int aw_delay = 0);
    uwin_lock.get();
    fork
        begin
            repeat (aw_delay) @(negedge aclk);
            @(negedge aclk);
            axi_udata.awaddr = UWIN_BASE + uaddr; axi_udata.awlen = 8'(beats - 1);
            axi_udata.awid = 6'(uwin_id++); axi_udata.awvalid = 1;
            do @(posedge aclk); while (!axi_udata.awready);
            @(negedge aclk);
            axi_udata.awvalid = 0;
        end
        begin
            @(negedge aclk);
            for (int j = 0; j < beats; j++) begin
                logic [63:0] st;
                logic [AXI_DATA_BITS-1:0] d;
                st = (j == 0 && j == beats - 1) ? (fstrb & lstrb) : (j == 0) ? fstrb : (j == beats - 1) ? lstrb : '1;
                d  = pat(uaddr + 64*j);
                for (int i = 0; i < 64; i++) if (st[i]) wexp[uaddr + 64*j + i] = d[8*i +: 8];
                axi_udata.wdata = d; axi_udata.wstrb = st;
                axi_udata.wlast = (j == beats - 1); axi_udata.wvalid = 1;
                do @(posedge aclk); while (!axi_udata.wready);
                wt[uaddr + 64*j] = lc_cyc;
                @(negedge aclk);
            end
            axi_udata.wvalid = 0;
        end
    join
    while (!axi_udata.bvalid) @(posedge aclk);
    @(negedge aclk);
    uwin_lock.put();
endtask

// Runs of consecutive bytes in a mask: the writes it lands as
function automatic int nruns(input logic [63:0] m);
    int n = 0;
    for (int i = 0; i < 64; i++) if (m[i] && (i == 0 || !m[i-1])) n++;
    return n;
endfunction

// A masked write from the far side: RETH {0xFF, 0}, the header {op 4, len 64;
// the line's reference {idx, line_off}; mask}, then the line d
task automatic rx_masked(input int idx, input longint line_off, input logic [63:0] mask,
                         input logic [AXI_DATA_BITS-1:0] d);
    logic [AXI_DATA_BITS-1:0] b [$];
    logic [AXI_DATA_BITS-1:0] h = '0;
    h[63:0] = {28'd0, 28'd64, 8'd4}; h[127:64] = {16'b0, 8'(idx), 40'(line_off)}; h[191:128] = mask;
    b.push_back(h); b.push_back(d);
    rx_lock.get();
    rx_packet(128, b, {8'hFF, 40'd0});
    rx_lock.put();
endtask

task automatic replay_net();
    netreq_t pk [$];
    logic [AXI_DATA_BITS-1:0] nd [$], b [$];
    quiesce();
    foreach (net_req[i]) pk.push_back(net_req[i]);
    foreach (n_d[i]) nd.push_back(n_d[i]);
    clear_net();
    rx_lock.get();
    foreach (pk[i]) begin
        b.delete();
        for (int j = 0; j < pk[i].beats; j++) b.push_back(nd.pop_front());
        rx_packet(pk[i].len, b, pk[i].va);
    end
    rx_lock.put();
    quiesce();
endtask

task automatic landed_rx();
    int at = 0;
    lm.delete();
    foreach (wr_rx[i]) begin
        for (int j = 0; j < int'(wr_rx[i].len); j++)
            if (at + j / 64 < h1_d.size()) lm[longint'(wr_rx[i].vaddr) + j] = h1_d[at + j / 64][8 * (j % 64) +: 8];
        at += (int'(wr_rx[i].len) + 63) / 64;
    end
endtask

task automatic landed_local();
    int at = 0;
    lm.delete();
    foreach (wr_ing[i]) if (wr_ing[i].opcode == LOCAL_WRITE) begin
        for (int j = 0; j < int'(wr_ing[i].len); j++)
            if (at + j / 64 < h0_d.size()) lm[longint'(wr_ing[i].vaddr) + j] = h0_d[at + j / 64][8 * (j % 64) +: 8];
        at += (int'(wr_ing[i].len) + 63) / 64;
    end
endtask

// The bytes written at uwin address u land at dbase + (u - ubase), and
// nothing else lands
task automatic chk_landed(input string name, input longint ubase, input logic [47:0] dbase);
    int miss = 0, wrong = 0, extra = 0;
    foreach (wexp[u]) begin
        longint d;
        d = longint'(dbase) + (u - ubase);
        if (!lm.exists(d)) miss++;
        else if (lm[d] != wexp[u]) wrong++;
    end
    foreach (lm[d]) if (!wexp.exists(d - longint'(dbase) + ubase)) extra++;
    `CHECK(miss == 0 && wrong == 0 && extra == 0,
           $sformatf("%s: %0d bytes written; %0d did not land, %0d landed wrong, %0d landed that were not written",
                     name, wexp.num(), miss, wrong, extra))
endtask

// ---------------------------------------------------------------------------
// Reads on the uwin
// ---------------------------------------------------------------------------
semaphore ar_lock = new(1);
task automatic uread(input longint uaddr, input int arlen, input int size = 6, input int burst = 1,
                     input int id = 0);
    ar_lock.get();
    @(negedge aclk);
    axi_udata.araddr = UWIN_BASE + uaddr; axi_udata.arlen = 8'(arlen);
    axi_udata.arsize = 3'(size); axi_udata.arburst = 2'(burst); axi_udata.arid = 6'(id);
    axi_udata.arvalid = 1;
    do @(posedge aclk); while (!axi_udata.arready);
    @(negedge aclk);
    axi_udata.arvalid = 0;
    ar_lock.put();
endtask

// The address of a read's beat i (AXI INCR or FIXED)
function automatic longint beat_addr(input longint a, input int i, input int size, input int burst);
    longint al = a & ~((64'd1 << size) - 1);
    if (burst == 0 || i == 0) return a;
    return al + (longint'(i) << size);
endfunction

// The R beats of a read at window offset woff: on each beat the bytes it
// carries (AXI: from its address to the end of its 2^size container), as the
// far host holds them (hpat at the window's far address fbase + line;
// window 3: export 7 + 0x3000), or all ones for a read that fails
task automatic exp_read(input string name, input longint woff, input int arlen, input int size = 6,
                        input int burst = 1, input int id = 0, input bit fail = 0,
                        input logic [47:0] fbase = X7 + 48'h3000);
    for (int i = 0; i <= arlen; i++) begin
        longint a    = beat_addr(woff, i, size, burst);
        longint line = a & ~64'h3F;
        int     lo   = int'(a % 64);
        int     hi   = int'((a & ~((64'd1 << size) - 1)) % 64) + (1 << size);
        logic [AXI_DATA_BITS-1:0] want, got;
        want = fail ? '1 : hpat(fbase + 48'(line));
        `CHECK(r_d.size() != 0, $sformatf("%s: R beat %0d missing", name, i))
        if (r_d.size() == 0) return;
        got = r_d.pop_front();
        for (int l = lo; l < hi; l++)
            `CHECK(got[8*l +: 8] == want[8*l +: 8], $sformatf("%s: R beat %0d (line %h) byte %0d", name, i, line, l))
        `CHECK(r_id.pop_front() == id && r_l.pop_front() == (i == arlen) &&
               r_rs.pop_front() == 2'b00, $sformatf("%s: R beat %0d (line %h)", name, i, line))
    end
endtask

// Read-ahead: end any stream (a read where no window is: answered all ones
// here, nothing on the network), then wait out the quiet time after a drop
task automatic ra_settle();
    uread(64'h070_0000, 0, 6, 1, 63);
    repeat (800) @(posedge aclk);
    clear();
endtask

// The far side and the way back, by loopback: the get requests sent so far
// (other rdma packets' beats skipped) are replayed into loom_rx as the far
// side; loom_rd's answers, one packet per get (its lines, or a rejection's
// completion), are replayed into loom_rx as the reader, in order or last get
// first. The get request messages are kept in lg_reqs.
logic [AXI_DATA_BITS-1:0] lg_reqs [$];
req_t lg_rd [$];    // loop_gets: the far side's host reads for them
// loop_gets: lg_hold >= 0 keeps that get's answer back (lg_hb, lg_hva, lg_hlen) for the case to replay later, as a
// second far side would deliver it; reset to -1 after each loop
int lg_hold = -1;
logic [AXI_DATA_BITS-1:0] lg_hb [$];
logic [47:0] lg_hva;
int lg_hlen;
int last_gets;      // loop_gets: the get requests it answered (want_gets < 0: any number)
task automatic loop_gets(input string name, input int want_gets, input bit reverse = 0);
    logic [AXI_DATA_BITS-1:0] reqs [$], beats [$], b [$];
    logic [47:0] pva [$];
    int plen [$], pfirst [$], gfirst [$], gcnt [$];
    quiesce();
    foreach (net_req[i]) begin
        for (int j = 0; j < net_req[i].beats; j++) begin
            logic [AXI_DATA_BITS-1:0] d;
            d = n_d.pop_front(); void'(n_l.pop_front());
            if (net_req[i].va == {8'hFF, 40'd0} && j == 0 && d[7:0] == 8'd3) reqs.push_back(d);
        end
    end
    if (want_gets >= 0)
        `CHECK(reqs.size() == want_gets, $sformatf("%s: %0d get requests out, want %0d", name, reqs.size(), want_gets))
    last_gets = reqs.size();
    lg_reqs = reqs;
    clear_net();
    rx_lock.get();
    foreach (reqs[i]) begin b.delete(); b.push_back(reqs[i]); rx_packet(64, b, {8'hFF, 40'd0}); end
    rx_lock.put();
    quiesce();
    lg_rd = rd_log;
    foreach (net_req[i]) begin
        // one packet per get: its lines, or a rejection's completion
        `CHECK(net_req[i].rd, $sformatf("%s: a request other than an answer", name))
        gfirst.push_back(pva.size()); gcnt.push_back(1);
        pva.push_back(net_req[i].va); plen.push_back(net_req[i].beats * 64); pfirst.push_back(beats.size());
        for (int j = 0; j < net_req[i].beats; j++) begin beats.push_back(n_d.pop_front()); void'(n_l.pop_front()); end
    end
    `CHECK(gcnt.size() == reqs.size() && gfirst.size() == gcnt.size(),
           $sformatf("%s: %0d answers for %0d requests", name, gcnt.size(), reqs.size()))
    clear_net();
    rx_lock.get();
    for (int k = 0; k < gcnt.size(); k++) begin
        int g = reverse ? gcnt.size() - 1 - k : k;
        for (int p = gfirst[g]; p < gfirst[g] + gcnt[g]; p++) begin
            b.delete();
            for (int j = 0; j < plen[p] / 64; j++) b.push_back(beats[pfirst[p] + j]);
            if (g == lg_hold) begin lg_hb = b; lg_hva = pva[p]; lg_hlen = plen[p]; end
            else rx_packet(plen[p], b, pva[p]);
        end
    end
    rx_lock.put();
    lg_hold = -1;
    quiesce();
endtask

// Get request k of the last loop_gets: from far reference fref, bytes
// bytes, back to read slot slot (any slot if negative); chk_get: whole lines
task automatic chk_getb(input string name, input int k, input logic [47:0] fref, input int bytes, input int slot = -1);
    `CHECK(lg_reqs.size() > k, $sformatf("%s: no get request %0d", name, k))
    if (lg_reqs.size() <= k) return;
    `CHECK(lg_reqs[k][127:64] == 64'(fref) && lg_reqs[k][191:176] == 16'(bytes) && lg_reqs[k][175:168] == 8'hFE &&
           (slot < 0 || lg_reqs[k][167:128] == 40'(slot * 8192)),
           $sformatf("%s: get from %h, %0d B, back to %h; want %h, %0d B, slot %0d", name,
                     lg_reqs[k][127:64], lg_reqs[k][191:176], lg_reqs[k][167:128], fref, bytes, slot))
endtask
task automatic chk_get(input string name, input int k, input logic [47:0] fref, input int lines, input int slot = -1);
    chk_getb(name, k, fref, 64 * lines, slot);
endtask

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------
logic [63:0] v, c0 [7], c1 [7], rxf0;
int n_local_t7;

initial begin
    axi_ctrl.awvalid = 0; axi_ctrl.wvalid = 0; axi_ctrl.arvalid = 0;
    axi_ctrl.bready = 0; axi_ctrl.rready = 0;
    axi_ctrl.awaddr = 0; axi_ctrl.wdata = 0; axi_ctrl.wstrb = 0; axi_ctrl.araddr = 0;
    repeat (5) @(negedge aclk);
    aresetn = 1;
    repeat (5) @(negedge aclk);

    // --- T0: programming and readback ---
    program_win(1, 0, 3, 0, B1, 64'h10_0000, U1);
    program_win(2, 1, 5, 9, B2, 64'h10_0000, U2);
    csr_wr(16, 64'(STAGING));
    csr_rd(80, v); `CHECK(v == U2, $sformatf("T0: TBL_USTART reads %h", v))
    csr_rd(66, v); `CHECK(v == 16, $sformatf("T0: TX_CTL reset %0d", v))
    csr_rd(76, v); `CHECK(v == 4, $sformatf("T0: RX_CTL (the landing limit) reset %0d", v))
    csr_rd(16, v); `CHECK(v == 64'(STAGING), "T0: staging VA readback")
    program_export(2, 9, X2, 64'h10_0000);
    program_export(7, 7, X7, 64'h40_0000);
    csr_rd(179, v); `CHECK(v == 64'(X7), $sformatf("T0: EXP_BASE reads %h", v))
    $display("ok   T0 programming");
    for (int i = 0; i < 7; i++) csr_rd(88 + i, c0[i]);

    // --- T1/T2: bulk through the uwin, both routes ---
    uwr(U1 + 64'h100, 16);
    uwr(U2 + 64'h40, 8);
    quiesce();
    exp_local("T1 local bulk", B1 + 48'h100, U1 + 64'h100, 16);
    exp_rdma("T2 rdma bulk", B2 + 48'h40, U2 + 64'h40, 8);
    `CHECK(wr_ing.size() == 0 && h0_d.size() == 0 && n_d.size() == 0, "T1/T2: extra traffic")
    $display("ok   T1/T2 bulk");
    clear();

    // --- T3: stores through the uwin ---
    uwr(U1 + 64'h200, 1, word(2));
    uwr(U2 + 64'h200, 1, word(0));
    quiesce();
    begin
        req_t r; logic [AXI_DATA_BITS-1:0] h, p1, p2;
        p1 = pat(U1 + 64'h200); p2 = pat(U2 + 64'h200);
        r = wr_ing.pop_front();
        `CHECK(r.opcode == LOCAL_WRITE && r.dest == 0 && r.vaddr == B1 + 48'h210 && r.len == 8,
               $sformatf("T3 local store: va %h len %0d", r.vaddr, r.len))
        h = h0_d.pop_front();
        `CHECK(h[63:0] == p1[191:128] && h0_k.pop_front() == 64'hFF, "T3 local store: data")
        r = wr_ing.pop_front();
        `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.len == 128 && r.vaddr == {8'hFF, 40'd0}, "T3 rdma store: request")
        h = n_d.pop_front();
        `CHECK(h[63:0] == {28'd0, 28'd64, 8'd4} && h[127:64] == 64'(B2 + 48'h200) &&
               h[191:128] == 64'hFF, "T3 rdma store: masked write header")
        h = n_d.pop_front();
        `CHECK(h[63:0] == p2[63:0], "T3 rdma store: masked write line")
    end
    $display("ok   T3 stores");
    clear();

    // --- T4: the ack window holds rdma packets until acks return ---
    csr_wr(66, 64'd2);
    acks_on = 0;
    for (int k = 0; k < 4; k++) uwr(U2 + 64'h1000 * (k + 1), 1);
    repeat (300) @(posedge aclk);
    `CHECK(wr_ing.size() == 2, $sformatf("T4: %0d rdma packets posted with the window at 2 and no acks", wr_ing.size()))
    csr_rd(67, v); `CHECK(v == 2, $sformatf("T4: TX_STATE %0d while shut", v))
    csr_rd(69, v); `CHECK(v > 0, "T4: TX_WINFULL did not count")
    acks_on = 1;
    quiesce();
    repeat (100) @(posedge aclk);
    `CHECK(wr_ing.size() == 4, $sformatf("T4: %0d rdma packets after the acks", wr_ing.size()))
    csr_rd(67, v); `CHECK(v == 0, $sformatf("T4: TX_STATE %0d after the acks", v))
    csr_wr(66, 64'd16);
    $display("ok   T4 ack window");
    clear();

    // --- T5: loom_rx lands an inline message on host stream 1 ---
    rx_inline(7, 64'h1008, 64'hFEED_F00D);
    quiesce();
    `CHECK(wr_rx.size() == 1 && wr_rx[0].opcode == LOCAL_WRITE && wr_rx[0].pid == 7 && wr_rx[0].last &&
           wr_rx[0].vaddr == X7 + 48'h1008 && wr_rx[0].len == 8, "T5: rx landing request")
    `CHECK(h1_d.size() == 1 && h1_d[0][63:0] == 64'hFEED_F00D, "T5: rx landing data")
    $display("ok   T5 rx inline");
    clear();

    // --- T6: bulk packets land on their own: 9 KiB into export 7 at 0x2000
    //     (4096 + 4096 + 1024), each packet's write at its own RETH ---
    rx_bulk(7, 64'h2000, 4096 + 4096 + 1024);
    quiesce();
    exp_bulk("T6 bulk", X7, 64'h2000, 4096 + 4096 + 1024, 7);
    clear();
    bp = 1;
    $assertoff(0, tb_loom_switch_top.sq_wr);
    rx_bulk(2, 64'h40, 4096 + 4096 + 1024);
    quiesce();
    bp = 0;
    $asserton(0, tb_loom_switch_top.sq_wr);
    exp_bulk("T6 backpressure", X2, 64'h40, 4096 + 4096 + 1024, 9);
    clear();
    $display("ok   T6 rx bulk packets");

    // --- T6b: writes are posted AHEAD of the data: with the host stream
    //     stalled, every packet of a 3-packet transfer has its write posted ---
    force axis_host_send[1].tready = 1'b0;
    fork rx_bulk(7, 64'h8000, 4096 + 4096 + 1024); join_none
    repeat (3000) @(posedge aclk);
    `CHECK(wr_rx.size() == 3 && h1_d.size() == 0,
           $sformatf("T6b: %0d writes posted with the host stream stalled, %0d beats landed", wr_rx.size(), h1_d.size()))
    release axis_host_send[1].tready;
    wait fork;
    quiesce();
    exp_bulk("T6b", X7, 64'h8000, 4096 + 4096 + 1024, 7);
    clear();
    $display("ok   T6b rx writes posted ahead");

    // --- T6c: drops and orphans: a packet for an export that is not there,
    //     one past an export's end, an inline store out of bounds, two beats
    //     nothing announced; then good ones still land ---
    begin
        logic [63:0] d0, d1, o0, o1;
        csr_rd(41, d0); csr_rd(26, o0);
        rx_bulk(5, 64'h0, 1024);                         // export 5: not programmed
        rx_bulk(2, 64'h10_0000 - 512, 1024);             // past export 2's 1 MiB
        rx_inline(2, 64'h10_0000, 64'h1);                // the word after export 2
        @(negedge aclk);
        for (int j = 0; j < 2; j++) begin
            axis_rrsp_recv[0].tdata = pat(64'(1000 + j)); axis_rrsp_recv[0].tkeep = '1;
            axis_rrsp_recv[0].tlast = (j == 1); axis_rrsp_recv[0].tvalid = 1;
            do @(posedge aclk); while (!axis_rrsp_recv[0].tready);
            @(negedge aclk);
        end
        axis_rrsp_recv[0].tvalid = 0;
        repeat (100) @(posedge aclk);      // the orphans drain before the next announcement
        rx_inline(7, 64'h3000, 64'hABCD);
        rx_bulk(7, 64'h4000, 512);
        quiesce();
        csr_rd(41, d1); csr_rd(26, o1);
        `CHECK(d1 - d0 == 3, $sformatf("T6c: %0d packets dropped, want 3", d1 - d0))
        `CHECK(o1 - o0 == 2, $sformatf("T6c: %0d orphan beats", o1 - o0))
        `CHECK(wr_rx.size() == 2 && wr_rx[0].vaddr == X7 + 48'h3000 && wr_rx[0].len == 8 &&
               wr_rx[1].vaddr == X7 + 48'h4000 && wr_rx[1].len == 512,
               $sformatf("T6c: %0d writes after the drops", wr_rx.size()))
        `CHECK(h1_d.size() == 9 && h1_d[0][63:0] == 64'hABCD, $sformatf("T6c: %0d beats landed", h1_d.size()))
        clear();
    end
    $display("ok   T6c rx drops and orphans");

    // --- T7: ingress and loom_rx race for sq_wr under backpressure ---
    // With sq_wr.ready low, loom_rx's request replaces the ingress's one
    // already presented: the arbiter's known defect 2 (examples/loom
    // vfpga_top.svh), kept until the shell's per-branch request queues. The
    // interface's stability assertion flags exactly that, so it is off here;
    // what must hold instead is that neither producer loses a request.
    $assertoff(0, tb_loom_switch_top.sq_wr);
    csr_rd(36, rxf0);
    bp = 1;
    fork
        for (int k = 0; k < 32; k++) uwr(U1 + 64'h8000 + 256*k, 4);
        for (int k = 0; k < 16; k++) uwr(U2 + 64'h8000 + 64*k, 1, word(k % 8));
        for (int k = 0; k < 24; k++) rx_inline(7, 64'h10_0000 + 64'(8*k), 64'(k));
    join
    quiesce();
    bp = 0;
    repeat (50) @(posedge aclk);
    $asserton(0, tb_loom_switch_top.sq_wr);
    begin
        int n_local = 0, n_st = 0, beats = 0;
        foreach (wr_ing[i]) if (wr_ing[i].strm == STRM_HOST) begin n_local++; beats += wr_ing[i].len / 64; end
                            else n_st++;
        // 128 contiguous beats in at least two local packets (the store
        // bursts interleave and each one closes the packet being gathered);
        // 16 rdma stores
        n_local_t7 = n_local;
        `CHECK(n_local >= 2 && beats == 128 && n_st == 16,
               $sformatf("T7: ingress %0d local packets (%0d beats), %0d rdma stores", n_local, beats, n_st))
        // (each rdma store a masked write: header and line)
        `CHECK(h0_d.size() == 128 && n_d.size() == 32, $sformatf("T7: %0d host / %0d net beats", h0_d.size(), n_d.size()))
        for (int j = 0; j < 128; j++) `CHECK(h0_d[j] == pat(U1 + 64'h8000 + 64*j), $sformatf("T7: host beat %0d", j))
        `CHECK(wr_rx.size() == 24 && h1_d.size() == 24, $sformatf("T7: %0d rx landings", wr_rx.size()))
        for (int k = 0; k < 24 && k < wr_rx.size(); k++)
            `CHECK(wr_rx[k].vaddr == X7 + 48'h10_0000 + 48'(8*k) && h1_d[k][63:0] == 64'(k),
                   $sformatf("T7: rx landing %0d", k))
    end
    $display("ok   T7 ingress and rx racing for sq_wr");

    // --- T8: counters ---
    for (int i = 0; i < 7; i++) csr_rd(88 + i, c1[i]);
    // bursts: 2 + 2 + 4 + 32 + 16; local packets: 1 + T7's; rdma packets: 1 + 4;
    // stores: 2 + 16; no drops
    `CHECK(c1[0] - c0[0] == 56 && c1[1] == c0[1], $sformatf("T8: bursts %0d, dropped %0d", c1[0] - c0[0], c1[1] - c0[1]))
    `CHECK(c1[2] - c0[2] == 1 + n_local_t7 && c1[3] - c0[3] == 5, $sformatf("T8: packets local %0d rdma %0d", c1[2] - c0[2], c1[3] - c0[3]))
    `CHECK(c1[4] - c0[4] == 18 && c1[5] == c0[5], $sformatf("T8: stores %0d, partial %0d", c1[4] - c0[4], c1[5] - c0[5]))
    csr_rd(36, v); `CHECK(v - rxf0 == 24, $sformatf("T8: rx forwarded %0d in T7", v - rxf0))
    csr_rd(75, v); `CHECK(v == 0, "T8: WR_BLK_RX nonzero")
    $display("ok   T8 counters");

    // --- T9: the host DMA boundary counters (81-84): 10 cycles moving, then
    //     a 7-cycle and a 25-cycle engine stall, 4 cycles of request stall ---
    begin
        logic [63:0] h0 [4], h1 [4];
        for (int i = 0; i < 4; i++) csr_rd(81 + i, h0[i]);
        @(negedge aclk); dbg_host_out = 3'b001; repeat (10) @(negedge aclk);
        dbg_host_out = 3'b010; repeat (7) @(negedge aclk);
        dbg_host_out = 3'b001; repeat (2) @(negedge aclk);
        dbg_host_out = 3'b010; repeat (25) @(negedge aclk);
        dbg_host_out = 3'b100; repeat (4) @(negedge aclk);
        dbg_host_out = 3'b000; repeat (4) @(negedge aclk);
        for (int i = 0; i < 4; i++) csr_rd(81 + i, h1[i]);
        `CHECK(h1[0] - h0[0] == 12, $sformatf("T9: moved %0d, want 12", h1[0] - h0[0]))
        `CHECK(h1[1] - h0[1] == 32, $sformatf("T9: engine stall %0d, want 32", h1[1] - h0[1]))
        `CHECK(h1[2] == 25,          $sformatf("T9: longest engine stall %0d, want 25", h1[2]))
        `CHECK(h1[3] - h0[3] == 4,  $sformatf("T9: request stall %0d, want 4", h1[3] - h0[3]))
    end
    $display("ok   T9 host DMA boundary counters");

    // --- T9b: the shell's further pulses (dbg_host_out[16:3]) reach words
    //     122-135, each with its longest run at 154-167; one bit at a time
    //     checks the mapping: [9:3] -> 122-128, [15] -> 129, [16] -> 130,
    //     [14:10] (the MMU write FSM) -> 131-135 ---
    begin
        int map [14] = '{3, 4, 5, 6, 7, 8, 9, 15, 16, 10, 11, 12, 13, 14};
        logic [63:0] a0 [14], a1 [14], m [14];
        for (int i = 0; i < 14; i++) csr_rd(122 + i, a0[i]);
        for (int i = 0; i < 14; i++) begin
            @(negedge aclk); dbg_host_out = 17'(1) << map[i]; repeat (i + 1) @(negedge aclk);
            dbg_host_out = '0; repeat (2) @(negedge aclk);
        end
        repeat (4) @(negedge aclk);
        for (int i = 0; i < 14; i++) begin csr_rd(122 + i, a1[i]); csr_rd(154 + i, m[i]); end
        for (int i = 0; i < 14; i++)
            `CHECK(a1[i] - a0[i] == i + 1 && m[i] >= i + 1,
                   $sformatf("T9b: word %0d (bit %0d) moved %0d, longest %0d, want %0d", 122 + i, map[i], a1[i] - a0[i], m[i], i + 1))
    end
    $display("ok   T9b shell write-path counters");

    // --- T10: a long copy through the uwin on the rdma route (PCIe-sized
    //     4-beat bursts, 300 beats from window offset 0x20000), then its
    //     packets replayed into loom_rx exactly as the far stack delivers
    //     them (rq_wr = the packet's RETH and length, then its beats). Window
    //     2's reference is export 2 here, so the copy must land byte-exact at
    //     X2 + 0x20000, one write per packet, and the counters must agree ---
    begin
        req_t pk [$];
        logic [AXI_DATA_BITS-1:0] nd [$];
        int nbeats = 300;
        logic [63:0] p0, p1, f0, f1, c0x, c1x;
        csr_rd(112, p0); csr_rd(119, f0); csr_rd(121, c0x);
        clear();
        for (int k = 0; k < nbeats; k += 4) uwr(U2 + 64'h20000 + 64*k, 4);
        quiesce();
        `CHECK(wr_ing.size() == 5, $sformatf("T10: %0d rdma packets for 300 beats (want 4 x 64 + 44)", wr_ing.size()))
        foreach (wr_ing[i])
            `CHECK(wr_ing[i].opcode == RC_RDMA_WRITE_ONLY && wr_ing[i].last &&
                   wr_ing[i].vaddr == B2 + 48'h20000 + 48'(4096 * i) &&
                   wr_ing[i].len == ((i == 4) ? 44*64 : 4096),
                   $sformatf("T10: packet %0d op %0h len %0d va %h", i, wr_ing[i].opcode, wr_ing[i].len, wr_ing[i].vaddr))
        `CHECK(n_d.size() == nbeats, $sformatf("T10: %0d wire beats, want %0d (no headers)", n_d.size(), nbeats))
        foreach (wr_ing[i]) pk.push_back(wr_ing[i]);
        foreach (n_d[i]) nd.push_back(n_d[i]);
        clear();
        rx_lock.get();
        foreach (pk[i]) begin
            logic [AXI_DATA_BITS-1:0] b [$];
            b.delete();     // static in this block: one per packet
            for (int j = 0; j < pk[i].len / 64; j++) b.push_back(nd.pop_front());
            rx_packet(int'(pk[i].len), b, pk[i].vaddr);
        end
        rx_lock.put();
        quiesce();
        begin
            int off = 0;
            `CHECK(wr_rx.size() == 5, $sformatf("T10: %0d landing writes", wr_rx.size()))
            foreach (wr_rx[i]) begin
                int plen = (i == 4) ? 44*64 : 4096;
                `CHECK(wr_rx[i].vaddr == X2 + 48'h20000 + 48'(off) && wr_rx[i].len == plen &&
                       wr_rx[i].pid == 9 && (wr_rx[i].last || i < 4),
                       $sformatf("T10: landing %0d va %h len %0d pid %0d last %0d", i, wr_rx[i].vaddr, wr_rx[i].len, wr_rx[i].pid, wr_rx[i].last))
                off += plen;
            end
            `CHECK(h1_d.size() == nbeats, $sformatf("T10: %0d beats landed", h1_d.size()))
            foreach (h1_d[j])
                `CHECK(h1_d[j] == pat(U2 + 64'h20000 + 64*j),
                       $sformatf("T10: landed beat %0d: addr %h want %h", j, h1_d[j][31:0], 32'(U2 + 64'h20000 + 64*j)))
        end
        csr_rd(112, p1); csr_rd(119, f1); csr_rd(121, c1x);
        `CHECK(p1 - p0 == 5, $sformatf("T10: rx landed %0d packets", p1 - p0))
        `CHECK(f1 - f0 == 4, $sformatf("T10: ingress counted %0d full packets", f1 - f0))
        csr_rd(118, v); `CHECK(v == 0, $sformatf("T10: %0d rq_wr lost to a full queue", v))
        clear();
    end
    $display("ok   T10 long copy, uwin to landing");

    // --- T11: a read of an rdma window is a get request: an 8 B load at
    //     window 3 offset 0x48 asks export 7 (window 3's far reference) for
    //     exactly its 8 B at 0x3048, back to read slot 0 (op 3; lane1 = the
    //     reference, lane2 = {8 B, {0xFE, slot 0}}); answered by loopback,
    //     R carries them on their lanes ---
    begin
        logic [63:0] g0, g1, y0 [8], y1 [8];
        program_win(3, 1, 5, 0, R3, 64'h1_0000, U3);
        // T11-T25 test reads without read-ahead (RD_CTL[8]); T26-T33 with it
        csr_wr(184, 64'h105);
        clear();
        csr_rd(136, g0);
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'h48, 0, 3, 1, 9);
        quiesce();
        `CHECK(wr_ing.size() == 1 && wr_ing[0].opcode == RC_RDMA_WRITE_ONLY && wr_ing[0].vaddr == {8'hFF, 40'd0} &&
               wr_ing[0].len == 64 && wr_ing[0].pid == 5, $sformatf("T11: %0d ingress requests", wr_ing.size()))
        `CHECK(n_d.size() == 1 && n_d[0][63:0] == {28'd0, 28'd8, 8'd3} && n_d[0][127:64] == 64'(R3 + 48'h48) &&
               n_d[0][191:128] == {16'd8, 8'hFE, 40'd0}, $sformatf("T11: get request message %h", n_d[0][191:0]))
        `CHECK(r_d.size() == 0 && rd_log.size() == 0 && wr_rd.size() == 0, "T11: answered before the far side")
        csr_rd(136, g1); `CHECK(g1 - g0 == 1, $sformatf("T11: %0d get requests counted", g1 - g0))
        loop_gets("T11", 1);
        exp_read("T11", 64'h48, 0, 3, 1, 9);
        `CHECK(r_d.size() == 0, $sformatf("T11: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[0] - y0[0] == 1 && y1[1] - y0[1] == 1 && y1[2] == y0[2] && y1[5] == y0[5] && y1[6] - y0[6] == 1,
               $sformatf("T11: reads %0d answered %0d failed %0d stray %0d lines %0d",
                         y1[0] - y0[0], y1[1] - y0[1], y1[2] - y0[2], y1[5] - y0[5], y1[6] - y0[6]))
        clear();
    end
    $display("ok   T11 a load is a get");

    // --- T12: loom_rd answers a get of 9 KiB from export 7 at 0x3000: one
    //     host read, packets of 4096 + 4096 + 1024 to the return reference,
    //     then the completion (the request word at ret + len) ---
    begin
        logic [63:0] c [8], cc [8], gw;
        logic [47:0] ret;
        csr_wr(184, 64'h105); csr_rd(184, v); `CHECK(v == 64'h105, $sformatf("T12: RD_CTL reads %0h", v))
        for (int i = 0; i < 8; i++) csr_rd(136 + i, c[i]);
        ret = {8'd2, 40'h8000};
        gw  = gword(9216, ret);
        rx_get(7, 64'h3000, gw);
        quiesce();
        exp_get("T12 get", X7, 64'h3000, 9216, 7, ret, gw);
        `CHECK(wr_rd.size() == 0 && wr_ing.size() == 0 && wr_rx.size() == 0 && n_d.size() == 0, "T12: extra traffic")
        for (int i = 0; i < 8; i++) csr_rd(136 + i, cc[i]);
        `CHECK(cc[2] - c[2] == 1 && cc[3] == c[3] && cc[4] - c[4] == 3 && cc[5] - c[5] == 1,
               $sformatf("T12: jobs %0d err %0d packets %0d completions %0d", cc[2] - c[2], cc[3] - c[3], cc[4] - c[4], cc[5] - c[5]))
        clear();
    end
    $display("ok   T12 get answered");

    // --- T12b: bad requests get the error completion only (8 B of all ones
    //     after the lines the bytes fall in) and no read: no export, past the
    //     export's end, len 0, a source not on a line into memory, misaligned
    //     return ---
    begin
        logic [63:0] e0, e1;
        logic [47:0] ret [5];
        int lens [5] = '{1024, 128, 0, 64, 64};
        ret[0] = {8'd2, 40'h9000}; ret[1] = {8'd2, 40'h9400}; ret[2] = {8'd2, 40'h9800};
        ret[3] = {8'd2, 40'h9C00}; ret[4] = {8'd2, 40'hA008};
        csr_rd(139, e0);
        rx_get(5, 64'h0,               gword(lens[0], ret[0]));
        rx_get(2, 64'h10_0000 - 64,    gword(lens[1], ret[1]));
        rx_get(7, 64'h3000,            gword(lens[2], ret[2]));
        rx_get(7, 64'h3008,            gword(lens[3], ret[3]));
        rx_get(7, 64'h3000,            gword(lens[4], ret[4]));
        quiesce();
        `CHECK(rd_log.size() == 0, $sformatf("T12b: %0d host reads for bad requests", rd_log.size()))
        `CHECK(wr_rd.size() == 5 && n_d.size() == 10, $sformatf("T12b: %0d completions", wr_rd.size()))
        for (int i = 0; i < 5 && 2*i + 1 < n_d.size(); i++) begin
            int src  = (i == 3) ? 8 : 0;                       // the source's byte in its line
            int alen = (src + lens[i] + 63) / 64 * 64;
            `CHECK(wr_rd[i].vaddr == {8'hFF, 40'd0} && wr_rd[i].len == 128 && n_d[2*i][191:128] == 64'hFF &&
                   n_d[2*i][127:64] == 64'(ret[i] + 48'(alen)) && n_d[2*i+1][63:0] == '1,
                   $sformatf("T12b: completion %0d: %h at %h", i, n_d[2*i+1][63:0], n_d[2*i][127:64]))
        end
        csr_rd(139, e1);
        `CHECK(e1 - e0 == 5, $sformatf("T12b: %0d error completions counted", e1 - e0))
        clear();
    end
    $display("ok   T12b bad gets");

    // --- T12c: responses are held by the ack window like any rdma packet ---
    begin
        logic [63:0] w0, w1, gw;
        gw = gword(4 * 4096, {8'd2, 40'h0});
        csr_wr(66, 64'd2);
        acks_on = 0;
        csr_rd(142, w0);
        rx_get(7, 64'h0, gw);
        repeat (3000) @(posedge aclk);
        `CHECK(wr_rd.size() == 2, $sformatf("T12c: %0d responses posted with the window at 2 and no acks", wr_rd.size()))
        csr_rd(142, w1); `CHECK(w1 > w0, "T12c: the wait did not count")
        acks_on = 1;
        quiesce();
        repeat (100) @(posedge aclk);
        exp_get("T12c", X7, 64'h0, 4 * 4096, 7, {8'd2, 40'h0}, gw);
        csr_wr(66, 64'd16);
        clear();
    end
    $display("ok   T12c responses under the ack window");

    // --- T12d: ingress rdma packets and get responses share sq_wr and the
    //     payload stream under backpressure: every request's beats follow
    //     it, in the order the requests were taken ---
    $assertoff(0, tb_loom_switch_top.sq_wr);
    bp = 1;
    fork
        for (int k = 0; k < 16; k++) uwr(U2 + 64'h4_0000 + 256*k, 4);
        for (int k = 0; k < 4; k++) rx_get(7, 64'h1_0000 * k, gword(4096 + 1024, {8'd2, 40'(64'h2_0000 * k)}));
    join
    quiesce();
    bp = 0;
    repeat (50) @(posedge aclk);
    $asserton(0, tb_loom_switch_top.sq_wr);
    begin
        int ing_beats = 0, rsp_beats = 0, cmps = 0, bad = 0;
        foreach (net_req[i]) begin
            for (int j = 0; j < net_req[i].beats; j++) begin
                logic [AXI_DATA_BITS-1:0] d;
                bit l;
                if (n_d.size() == 0) begin bad++; break; end
                d = n_d.pop_front(); l = n_l.pop_front();
                if (l != (j == net_req[i].beats - 1)) bad++;
                if (!net_req[i].rd) begin
                    if (d != pat(U2 + longint'(net_req[i].va - B2) + 64*j)) bad++;
                    ing_beats++;
                end else if (net_req[i].va == {8'hFF, 40'd0}) begin
                    cmps += (j == 0);
                end else begin
                    longint k = longint'(net_req[i].va[39:0]) / 64'h2_0000;
                    longint at = longint'(net_req[i].va[39:0]) % 64'h2_0000;
                    if (d != hpat(X7 + 48'(64'h1_0000 * k + at + 64*j))) bad++;
                    rsp_beats++;
                end
            end
        end
        `CHECK(bad == 0 && ing_beats == 64 && rsp_beats == 4 * 80 && cmps == 4 && n_d.size() == 0,
               $sformatf("T12d: %0d bad beats; ingress %0d, responses %0d, completions %0d, %0d left over",
                         bad, ing_beats, rsp_beats, cmps, n_d.size()))
        clear();
    end
    $display("ok   T12d ingress and responses share the payload stream");

    // --- T13: reads in flight, as a copy engine issues them, answered out
    //     of order (last get first): R still answers in AR order, each beat
    //     the line its address falls in. A whole 4 KiB burst, a 64 B one, a
    //     burst starting mid-line (4 lines), a narrow one (8 B beats over 3
    //     lines), a fixed one (4 beats of one line) ---
    begin
        longint off [5] = '{64'h1000, 64'h40, 64'h2010, 64'h22F8, 64'h500};
        int     len [5] = '{63, 0, 3, 15, 3};
        int     sz  [5] = '{6, 6, 6, 3, 6};
        int     bu  [5] = '{1, 1, 1, 1, 0};
        clear();
        for (int k = 0; k < 5; k++) uread(U3 + off[k], len[k], sz[k], bu[k], 20 + k);
        loop_gets("T13", 5, 1);
        for (int k = 0; k < 5; k++) exp_read($sformatf("T13 read %0d", k), off[k], len[k], sz[k], bu[k], 20 + k);
        `CHECK(r_d.size() == 0, $sformatf("T13: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T13 reads in flight, answered out of order");

    // --- T14: reads that fail are answered with all ones, and the reads
    //     behind them still complete: no window, a local window, lines past
    //     a window's end (window 4 is 0x1040 long), a burst crossing its 4 KiB
    //     page; and one the far side rejects (window 4: export 5 is not
    //     there) ---
    begin
        logic [63:0] y0 [8], y1 [8];
        program_win(4, 1, 5, 0, R4, 64'h1040, U4);
        clear();
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y0[i]);
        uread(64'h070_0000, 0, 6, 1, 1);                 // no window
        uread(U1 + 64'h40, 1, 6, 1, 2);                  // local window 1
        uread(U4 + 64'h1000, 1, 6, 1, 3);                // its second line past the end
        uread(U3 + 64'h0FC0, 1, 6, 1, 4);                // crosses 0x1000
        uread(U4 + 64'h80, 0, 6, 1, 5);                  // the far side rejects it
        uread(U3 + 64'h80, 0, 6, 1, 6);                  // a good one behind them
        loop_gets("T14", 2);
        exp_read("T14 no window", 0, 0, 6, 1, 1, 1);
        exp_read("T14 local",     0, 1, 6, 1, 2, 1);
        exp_read("T14 past end",  0, 1, 6, 1, 3, 1);
        exp_read("T14 crossing",  0, 1, 6, 1, 4, 1);
        exp_read("T14 rejected",  0, 0, 6, 1, 5, 1);
        exp_read("T14 good",      64'h80, 0, 6, 1, 6);
        `CHECK(r_d.size() == 0, $sformatf("T14: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[0] - y0[0] == 6 && y1[1] - y0[1] == 6 && y1[2] - y0[2] == 5 && y1[3] - y0[3] == 1 && y1[5] == y0[5],
               $sformatf("T14: reads %0d answered %0d failed %0d far %0d stray %0d",
                         y1[0] - y0[0], y1[1] - y0[1], y1[2] - y0[2], y1[3] - y0[3], y1[5] - y0[5]))
        clear();
    end
    $display("ok   T14 failed reads");

    // --- T15: a read goes out after the writes taken before it: 8 lines
    //     written to window 3, then read at once, while their packet is still
    //     open (the idle timer has not closed it): the read closes it, the
    //     packet leaves whole, then the get request. The read runs to the
    //     page's end, so its get leaves without waiting for a continuing read ---
    begin
        logic [63:0] c0x, c1x;
        clear();
        csr_rd(121, c0x);
        uwr(U3 + 64'h100, 8);
        uread(U3 + 64'h100, 59, 6, 1, 7);
        quiesce();
        `CHECK(net_req.size() == 2 && !net_req[0].rd && net_req[0].va == R3 + 48'h100 && net_req[0].beats == 8 &&
               net_req[1].va == {8'hFF, 40'd0} && net_req[1].beats == 1,
               $sformatf("T15: %0d requests on the wire, first %h x %0d", net_req.size(),
                         net_req.size() ? net_req[0].va : 48'd0, net_req.size() ? net_req[0].beats : 0))
        csr_rd(121, c1x); `CHECK(c1x - c0x == 1, $sformatf("T15: %0d packets cut", c1x - c0x))
        loop_gets("T15", 1);
        exp_read("T15", 64'h100, 59, 6, 1, 7);
        clear();
    end
    $display("ok   T15 a read after an open write packet");

    // --- T16: every slot in use, under backpressure: 64 one-line reads
    //     (every other line, so each is a get of its own) take all 64 slots,
    //     a 65th waits for one (counted), and gets it once the first 64 are
    //     answered; the ring wraps ---
    $assertoff(0, tb_loom_switch_top.sq_wr);
    bp = 1;
    begin
        logic [63:0] w0, w1;
        bit took = 0;
        clear();
        csr_rd(196, w0);
        for (int k = 0; k < 64; k++) uread(U3 + 64'h4000 + 128*k, 0, 6, 1, k);
        fork begin uread(U3 + 64'h8000, 0, 6, 1, 40); took = 1; end join_none
        repeat (300) @(posedge aclk);
        `CHECK(!took, "T16: a 65th read was taken with every slot in use")
        csr_rd(196, w1); `CHECK(w1 - w0 > 100, $sformatf("T16: %0d cycles waiting for a slot", w1 - w0))
        loop_gets("T16", 64);
        wait (took);
        for (int k = 0; k < 64; k++) exp_read($sformatf("T16 read %0d", k), 64'h4000 + 128*k, 0, 6, 1, k);
        loop_gets("T16 65th", 1);
        exp_read("T16 65th", 64'h8000, 0, 6, 1, 40);
        `CHECK(r_d.size() == 0, $sformatf("T16: %0d extra R beats", r_d.size()))
        clear();
    end
    bp = 0;
    repeat (50) @(posedge aclk);
    $asserton(0, tb_loom_switch_top.sq_wr);
    $display("ok   T16 every slot in use, then wrapping");

    // --- T17: reads that continue each other share one get: 16 x 256 B (a
    //     copy engine's reads) over one page of window 3 are one 4 KiB get
    //     back to the first read's slot, sent as soon as the page is done
    //     (before the timer); every read is answered from it, exact ---
    begin
        logic [63:0] g0, g1, y0, y1;
        int s0;
        clear();
        s0 = int'(inst_dut.inst_loom_read.wp[5:0]);
        csr_rd(136, g0); csr_rd(192, y0);
        for (int k = 0; k < 16; k++) uread(U3 + 64'h5000 + 256*k, 3, 6, 1, k);
        quiesce();
        `CHECK(t_get - t_ar < CO, $sformatf("T17: the get left %0d cycles after the last read", t_get - t_ar))
        csr_rd(136, g1); csr_rd(192, y1);
        `CHECK(g1 - g0 == 1 && y1 - y0 == 16, $sformatf("T17: %0d get requests for %0d reads", g1 - g0, y1 - y0))
        loop_gets("T17", 1);
        chk_get("T17", 0, R3 + 48'h5000, 64, s0);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T17 read %0d", k), 64'h5000 + 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T17: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T17 a page of reads, one get");

    // --- T18: a read that does not continue the open get starts its own: a
    //     gap of one line, going back, the same place in the next page, the
    //     next window inside the same page (windows 5 and 6 meet in the middle
    //     of a page); each get carries only its read's lines ---
    begin
        longint      off [6] = '{64'h6000, 64'h6140, 64'h6040, 64'h7140, 64'h700, 64'h0};
        longint      ua [6];
        logic [47:0] fr [6], fb [6];
        program_win(5, 1, 5, 0, R5, 64'h800, U5);
        program_win(6, 1, 5, 0, R6, 64'h800, U6);
        clear();
        for (int k = 0; k < 6; k++) begin
            ua[k] = (k < 4) ? U3 : (k == 4) ? U5 : U6;
            fr[k] = (k < 4) ? R3 : (k == 4) ? R5 : R6;
            fb[k] = (k < 4) ? X7 + 48'h3000 : (k == 4) ? X7 + 48'h10_0000 : X7 + 48'h20_0000;
            uread(ua[k] + off[k], 3, 6, 1, k);
        end
        loop_gets("T18", 6);
        for (int k = 0; k < 6; k++) chk_get($sformatf("T18 get %0d", k), k, fr[k] + 48'(off[k]), 4);
        for (int k = 0; k < 6; k++) exp_read($sformatf("T18 read %0d", k), off[k], 3, 6, 1, k, 0, fb[k]);
        `CHECK(r_d.size() == 0, $sformatf("T18: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T18 reads that do not continue, a get each");

    // --- T19: an open get waits for a continuing read up to the timer: 3 x
    //     256 B, CO/2 cycles apart, are one get of 12 lines, sent only once
    //     the timer runs out after the third; a 4th read continuing them
    //     after that is a get of its own ---
    begin
        int n0;
        clear();
        n0 = n_get;
        for (int k = 0; k < 3; k++) begin
            uread(U3 + 64'h8000 + 256*k, 3, 6, 1, k);
            repeat (CO / 2) @(posedge aclk);
        end
        `CHECK(n_get == n0, "T19: the get left before the timer ran out")
        `CHECK(inst_dut.inst_loom_read.busy, "T19: not busy with a get open")
        quiesce();
        `CHECK(n_get == n0 + 1 && t_get - t_ar >= CO,
               $sformatf("T19: %0d gets, the last %0d cycles after the last read", n_get - n0, t_get - t_ar))
        uread(U3 + 64'h8300, 3, 6, 1, 3);
        loop_gets("T19", 2);
        chk_get("T19 shared", 0, R3 + 48'h8000, 12);
        chk_get("T19 after the timer", 1, R3 + 48'h8300, 4);
        for (int k = 0; k < 4; k++) exp_read($sformatf("T19 read %0d", k), 64'h8000 + 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T19: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T19 the timer closes a get");

    // --- T20: a get stays inside its page: 24 x 256 B from 0x9800 run into
    //     the next page: a get of the first page's 8 reads (32 lines) and one
    //     of the next page's 16 (64 lines) ---
    begin
        clear();
        for (int k = 0; k < 24; k++) uread(U3 + 64'h9800 + 256*k, 3, 6, 1, k);
        loop_gets("T20", 2);
        chk_get("T20 first page", 0, R3 + 48'h9800, 32);
        chk_get("T20 next page", 1, R3 + 48'hA000, 64);
        for (int k = 0; k < 24; k++) exp_read($sformatf("T20 read %0d", k), 64'h9800 + 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T20: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T20 a page boundary splits");

    // --- T21: CPU loads chain inside lines: 12 x 32 B loads (arsize 5) from
    //     0xB020, each where the last ended, then two 64 B loads (the first
    //     unaligned, 0xB1A0: its bytes end at its 64 B container's end,
    //     0xB1C0): one get of exactly the bytes 0xB020-0xB1FF (480 B) ---
    begin
        clear();
        for (int k = 0; k < 12; k++) uread(U3 + 64'hB020 + 32*k, 0, 5, 1, k);
        uread(U3 + 64'hB1A0, 0, 6, 1, 12);
        uread(U3 + 64'hB1C0, 0, 6, 1, 13);
        loop_gets("T21", 1);
        chk_getb("T21", 0, R3 + 48'hB020, 480);
        for (int k = 0; k < 12; k++) exp_read($sformatf("T21 load %0d", k), 64'hB020 + 32*k, 0, 5, 1, k);
        exp_read("T21 load 12", 64'hB1A0, 0, 6, 1, 12);
        exp_read("T21 load 13", 64'hB1C0, 0, 6, 1, 13);
        `CHECK(r_d.size() == 0, $sformatf("T21: %0d extra R beats", r_d.size()))
        clear();
    end
    $display("ok   T21 CPU loads inside lines");

    // --- T22: the far side rejects a shared get (window 4: export 5 is not
    //     there): every read of it is answered all ones, each counted, the
    //     rejection once. A read that fails here (it continues the open get
    //     but runs past window 5's end) does not join it; good reads around
    //     them still complete ---
    begin
        logic [63:0] y0 [8], y1 [8];
        clear();
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 4; k++) uread(U4 + 64'h400 + 256*k, 3, 6, 1, k);
        uread(U5 + 64'h700, 1, 6, 1, 4);
        uread(U5 + 64'h780, 2, 6, 1, 5);                 // 0x780-0x83F: past 0x800
        uread(U3 + 64'hB400, 0, 6, 1, 6);
        loop_gets("T22", 3);
        chk_get("T22 rejected", 0, R4 + 48'h400, 16);
        chk_get("T22 window 5", 1, R5 + 48'h700, 2);
        for (int k = 0; k < 4; k++) exp_read($sformatf("T22 read %0d", k), 0, 3, 6, 1, k, 1);
        exp_read("T22 window 5", 64'h700, 1, 6, 1, 4, 0, X7 + 48'h10_0000);
        exp_read("T22 past the end", 0, 2, 6, 1, 5, 1);
        exp_read("T22 good", 64'hB400, 0, 6, 1, 6);
        `CHECK(r_d.size() == 0, $sformatf("T22: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 8; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[0] - y0[0] == 7 && y1[1] - y0[1] == 7 && y1[2] - y0[2] == 5 && y1[3] - y0[3] == 1 && y1[5] == y0[5],
               $sformatf("T22: reads %0d answered %0d failed %0d far %0d stray %0d",
                         y1[0] - y0[0], y1[1] - y0[1], y1[2] - y0[2], y1[3] - y0[3], y1[5] - y0[5]))
        clear();
    end
    $display("ok   T22 a shared get rejected");

    // --- T23: a shared get's lines stay in its first slot's buffer until its
    //     last read is answered: a 16-read get, then 48 one-line reads (every
    //     other line, a get each) take every slot; under backpressure the 65th
    //     read, which takes the shared get's first slot, is taken only once
    //     all 16 of its reads are answered ---
    $assertoff(0, tb_loom_switch_top.sq_wr);
    bp = 1;
    begin
        logic [6:0] wp0;
        bit took = 0;
        clear();
        wp0 = inst_dut.inst_loom_read.wp;
        for (int k = 0; k < 16; k++) uread(U3 + 64'hC000 + 256*k, 3, 6, 1, k);
        for (int k = 0; k < 48; k++) uread(U3 + 64'hD000 + 128*k, 0, 6, 1, 16 + k);
        fork begin uread(U3 + 64'hF000, 0, 6, 1, 0); took = 1; end join_none
        repeat (300) @(posedge aclk);
        `CHECK(!took, "T23: a 65th read was taken with every slot in use")
        loop_gets("T23", 49);
        wait (took);
        `CHECK(7'(rp_at_ar - wp0) >= 16,
               $sformatf("T23: the 65th read was taken with %0d of the shared get's 16 reads answered", 7'(rp_at_ar - wp0)))
        for (int k = 0; k < 16; k++) exp_read($sformatf("T23 shared %0d", k), 64'hC000 + 256*k, 3, 6, 1, k);
        for (int k = 0; k < 48; k++) exp_read($sformatf("T23 own %0d", k), 64'hD000 + 128*k, 0, 6, 1, 16 + k);
        loop_gets("T23 65th", 1);
        exp_read("T23 65th", 64'hF000, 0, 6, 1, 0);
        `CHECK(r_d.size() == 0, $sformatf("T23: %0d extra R beats", r_d.size()))
        clear();
    end
    bp = 0;
    repeat (50) @(posedge aclk);
    $asserton(0, tb_loom_switch_top.sq_wr);
    $display("ok   T23 a shared answer kept until its last read");

    // --- T24: latency at zero load, cycles through the switch's own logic
    //     (the edges: uwin AXI in, sq_wr + the rdma send stream out; rq_wr +
    //     the receive stream in, the landing write out; the host read and
    //     R for gets). Printed as "lat" lines for the simulator; the shell,
    //     the RoCE stack, PCIe and the wire are outside ---
    bp = 0; acks_on = 1;
    clear(); quiesce();
    // sender: a lone 8 B store, one 64 B line, 4 KiB as P2P hands it over (16 x 256 B)
    lat_clear(); lat_on = 1;
    uwr(U2 + 64'h3_0000, 1, word(1));
    quiesce(); lat_on = 0;
    lat("put out: 8 B store, W -> rdma request", ev_w1, 0, ev_ing, 0);
    lat("put out: 8 B store, W -> first beat on the send stream", ev_w1, 0, ev_nb1, 0);
    lat_clear(); lat_on = 1;
    uwr(U2 + 64'h3_1000, 1);
    quiesce(); lat_on = 0;
    lat("put out: 64 B line, W -> rdma request", ev_w1, 0, ev_ing, 0);
    lat("put out: 64 B line, W -> first beat on the send stream", ev_w1, 0, ev_nb1, 0);
    lat_clear(); lat_on = 1;
    for (int k = 0; k < 16; k++) uwr(U2 + 64'h3_2000 + 256*k, 4);
    quiesce(); lat_on = 0;
    `CHECK(ev_ing.size() == 1, $sformatf("T24: 4 KiB went out as %0d packets", ev_ing.size()))
    lat("put out: 4 KiB (16 x 256 B), first W -> rdma request", ev_w1, 0, ev_ing, 0);
    lat("put out: 4 KiB, first W -> first beat out", ev_w1, 0, ev_nb1, 0);
    lat("put out: 4 KiB, last W -> last beat out", ev_wl, 15, ev_nbl, 0);
    clear();
    // receiver: an inline store message, a 4 KiB packet
    lat_clear(); lat_on = 1;
    rx_inline(7, 64'h5008, 64'h1234);
    quiesce(); lat_on = 0;
    lat("put in: inline store, request in -> landing write", ev_rq, 0, ev_rx, 0);
    lat("put in: inline store, payload beat in -> landing beat", ev_rr1, 0, ev_h1, 0);
    lat_clear(); lat_on = 1;
    rx_bulk(7, 64'h6000, 4096);
    quiesce(); lat_on = 0;
    lat("put in: 4 KiB packet, request in -> landing write", ev_rq, 0, ev_rx, 0);
    lat("put in: 4 KiB, first beat in -> first landing beat", ev_rr1, 0, ev_h1, 0);
    lat("put in: 4 KiB, last beat in -> last landing beat", ev_rrl, 0, ev_h1, 63);
    clear();
    // gets: an 8 B load on window 3 (export 7 here, by loopback)
    lat_clear(); lat_on = 1;
    uread(U3 + 64'hA048, 0, 3, 1, 4);
    loop_gets("T24", 1);
    lat_on = 0;
    lat("get, reader: AR -> get request out (incl. the coalescer timer)", ev_ar, 0, ev_ing, 0);
    lat("get, reader: AR -> first beat of the request out", ev_ar, 0, ev_nb1, 0);
    lat("get, far side: request in -> host read", ev_rq, 0, ev_sqrd, 0);
    lat("get, far side: host data in -> answer request out", ev_hr, 0, ev_rd, 0);
    lat("get, far side: host data in -> first answer beat out", ev_hr, 0, ev_nb1, 1);
    lat("get, reader: answer in -> R", ev_rq, 1, ev_r, 0);
    exp_read("T24", 64'hA048, 0, 3, 1, 4);
    clear();
    $display("ok   T24 latency at zero load (lat lines)");

    // --- T25: stamps (stamp_rec, CSR 224-240): one stamp per point for an
    //     8 B store out and a 4 KiB packet in, the counts, and the stamps'
    //     differences equal to the cycles the testbench saw; a second arm
    //     clears the counts ---
    begin
        logic [63:0] v, n [9], s [9];
        bp = 0; acks_on = 1;
        clear(); quiesce();
        csr_wr(224, 64'd1);
        lat_clear(); lat_on = 1;
        uwr(U2 + 64'h3_0000, 1, word(1));
        quiesce();
        rx_bulk(7, 64'h6000, 4096);
        quiesce(); repeat (100) @(posedge aclk);
        lat_on = 0;
        csr_rd(224, v);
        `CHECK(v == {32'd4096, 32'd9}, $sformatf("T25: ST_CTL info %h", v))
        for (int p = 0; p < 9; p++) begin
            csr_rd(232 + p, n[p]);
            csr_wr(225, 64'(p) << 16);
            csr_rd(226, s[p]);
            `CHECK(n[p] == 1, $sformatf("T25: point %0d counted %0d events, want 1", p, n[p]))
            `CHECK(!$isunknown(s[p]), $sformatf("T25: point %0d stamp unknown", p))
        end
        `CHECK(s[1] - s[0] == 64'(ev_ing[0] - ev_w1[0]), $sformatf("T25: W -> post %0d, tb %0d", s[1] - s[0], ev_ing[0] - ev_w1[0]))
        `CHECK(s[2] - s[0] == 64'(ev_nb1[0] - ev_w1[0]), $sformatf("T25: W -> beat out %0d, tb %0d", s[2] - s[0], ev_nb1[0] - ev_w1[0]))
        // the mock acks a random 1-4 cycles after the request is posted (it
        // may be the cycle of the first beat): the ack comes after the post
        `CHECK(s[3] > s[1], $sformatf("T25: ack before the packet: post %0d, first beat %0d, ack %0d", s[1], s[2], s[3]))
        `CHECK(s[5] - s[4] == 64'(ev_rr1[0] - ev_rq[0]), $sformatf("T25: rq -> beat in %0d, tb %0d", s[5] - s[4], ev_rr1[0] - ev_rq[0]))
        `CHECK(s[6] - s[4] == 64'(ev_rx[0] - ev_rq[0]), $sformatf("T25: rq -> landing write %0d, tb %0d", s[6] - s[4], ev_rx[0] - ev_rq[0]))
        `CHECK(s[7] - s[4] == 64'(ev_h1[0] - ev_rq[0]), $sformatf("T25: rq -> landing beat %0d, tb %0d", s[7] - s[4], ev_h1[0] - ev_rq[0]))
        `CHECK(s[8] > s[6], "T25: landing completion before the landing write")
        `CHECK(s[4] - s[0] == 64'(ev_rq[0] - ev_w1[0]), $sformatf("T25: one clock for both %0d, tb %0d", s[4] - s[0], ev_rq[0] - ev_w1[0]))
        for (int p = 0; p < 9; p++) $display("st   point %0d: cycle %0d", p, s[p]);
        // a 16 KiB message (4 packets) and an inline store: one stamp per landing at points 6 and 7
        csr_wr(224, 64'd1);
        lat_clear(); lat_on = 1;
        rx_bulk(7, 64'h8000, 16384);
        rx_inline(7, 64'h5010, 64'h55);
        quiesce(); lat_on = 0;
        for (int p = 6; p <= 7; p++) begin
            csr_rd(232 + p, v);
            `CHECK(v == 5, $sformatf("T25: point %0d counted %0d landings, want 5", p, v))
        end
        for (int k = 0; k < 5; k++) begin
            logic [63:0] a, b;
            csr_wr(225, (64'd6 << 16) | 64'(k)); csr_rd(226, a);
            csr_wr(225, (64'd7 << 16) | 64'(k)); csr_rd(226, b);
            `CHECK(b - a == 64'(ev_h1[k == 4 ? 256 : 64*k] - ev_rx[k]),
                   $sformatf("T25: landing %0d write -> first beat %0d, tb %0d", k, b - a, ev_h1[k == 4 ? 256 : 64*k] - ev_rx[k]))
        end
        csr_wr(224, 64'd1);
        csr_rd(232, v);
        `CHECK(v == 0, $sformatf("T25: count after the second arm %0d", v))
        csr_rd(227, v);
        `CHECK(v > 0 && v < 100, $sformatf("T25: ST_NOW %0d after the second arm", v))
        clear();
    end
    $display("ok   T25 stamps");

    // --- T26-T33: read-ahead (DESIGN.md 17), on from here (RD_CTL[8] = 0);
    //     T26-T36 as the first build: streams start on the second
    //     consecutive read (RD_CTL[9]), 2 pages ahead; T37/T38 the defaults
    //     (a page of reads, then entering the next; 4 pages ahead). T26-T38
    //     keep the start rule they were written for (RD_CTL[10]: a new stream
    //     only on an empty ring, page p in ring entry p mod 32); T58/T59 test
    //     the new one.
    //     Counters 192+i: 199 reads answered from read-ahead, 200 blocks,
    //     201 starts, drops by 202 a read, 203 a store, 204 a packet, 205 a
    //     write. The prefetcher starts 2 pages ahead and doubles that on
    //     every new page the reads enter ---
    csr_wr(184, RA_OLD | RA_FIRST | 64'd5);
    program_win(7, 1, 5, 0, R7, 64'h10_0000, U7);

    // --- T26: 64 consecutive 256 B reads (a copy engine's) of window 3
    //     from 0x8000: the first is its own get, the second starts a stream;
    //     the window is fetched ahead in pages up to its end (8 blocks,
    //     0x8000 .. 0xF000) and the other 63 reads are answered from them ---
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 64; k++) uread(U3 + 64'h8000 + 256*k, 3, 6, 1, k);
        loop_gets("T26", 9);
        chk_get("T26 own get", 0, R3 + 48'h8000, 4, -1);
        for (int k = 0; k < 8; k++) chk_get($sformatf("T26 block %0d", k), 1 + k, R3 + 48'h8000 + 48'(4096*k), 64, 64 + ((8 + k) % 32));
        for (int k = 0; k < 64; k++) exp_read($sformatf("T26 read %0d", k), 64'h8000 + 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T26: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[0] - y0[0] == 64 && y1[1] - y0[1] == 64 && y1[2] == y0[2] && y1[5] == y0[5] &&
               y1[7] - y0[7] == 63 && y1[8] - y0[8] == 8 && y1[9] - y0[9] == 1 &&
               y1[10] == y0[10] && y1[11] == y0[11] && y1[12] == y0[12] && y1[13] == y0[13],
               $sformatf("T26: reads %0d answered %0d failed %0d stray %0d; read-ahead reads %0d blocks %0d starts %0d drops %0d/%0d/%0d/%0d",
                         y1[0] - y0[0], y1[1] - y0[1], y1[2] - y0[2], y1[5] - y0[5], y1[7] - y0[7], y1[8] - y0[8],
                         y1[9] - y0[9], y1[10] - y0[10], y1[11] - y0[11], y1[12] - y0[12], y1[13] - y0[13]))
        clear();
    end
    $display("ok   T26 read-ahead: a stream answered from blocks, up to the window's end");

    // --- T27: a store landing here drops the stream: 8 consecutive reads
    //     from 0 (a stream from the second; pages 0 and 1 requested), then an
    //     inline store lands in export 2, then 8 more consecutive reads: one
    //     shared get. After the quiet time, with the old blocks back, reads
    //     continuing read 15 start a new stream at 0x1000 (pages 1, 2) ---
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 8; k++) uread(U3 + 256*k, 3, 6, 1, k);
        repeat (100) @(posedge aclk);
        rx_inline(2, 64'h40, 64'h1234);
        repeat (20) @(posedge aclk);
        for (int k = 8; k < 16; k++) uread(U3 + 256*k, 3, 6, 1, k);
        loop_gets("T27", 1 + 2 + 1);
        chk_get("T27 after the drop", 3, R3 + 48'h800, 32, -1);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T27 read %0d", k), 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T27: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[7] - y0[7] == 7 && y1[8] - y0[8] == 2 && y1[9] - y0[9] == 1 && y1[11] - y0[11] == 1 &&
               y1[10] == y0[10] && y1[12] == y0[12] && y1[13] == y0[13],
               $sformatf("T27: read-ahead reads %0d blocks %0d starts %0d drops by read %0d store %0d packet %0d write %0d",
                         y1[7] - y0[7], y1[8] - y0[8], y1[9] - y0[9], y1[10] - y0[10], y1[11] - y0[11],
                         y1[12] - y0[12], y1[13] - y0[13]))
        clear();
        repeat (700) @(posedge aclk);
        for (int k = 16; k < 20; k++) uread(U3 + 256*k, 3, 6, 1, k);
        loop_gets("T27 new stream", 2);
        chk_get("T27 new stream block 0", 0, R3 + 48'h1000, 64, 64 + 1);
        for (int k = 16; k < 20; k++) exp_read($sformatf("T27 read %0d", k), 256*k, 3, 6, 1, k);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        `CHECK(y0[9] - y1[9] == 1 && y0[7] - y1[7] == 4,
               $sformatf("T27: new stream: starts %0d, read-ahead reads %0d", y0[9] - y1[9], y0[7] - y1[7]))
        clear();
    end
    $display("ok   T27 a store landing drops the stream; a new one after the quiet time");

    // --- T28: the same bytes again are never answered from read-ahead (a
    //     reader polling): reads at 0x8000, 0x8100, 0x8200, then 0x8200
    //     again (drops the stream: a fresh get), then 0x8300 (joins that
    //     get: no new stream while the old blocks are out) ---
    begin
        logic [63:0] y0 [16], y1 [16];
        longint off [5] = '{64'h8000, 64'h8100, 64'h8200, 64'h8200, 64'h8300};
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 3; k++) uread(U3 + off[k], 3, 6, 1, k);
        repeat (100) @(posedge aclk);
        for (int k = 3; k < 5; k++) uread(U3 + off[k], 3, 6, 1, k);
        loop_gets("T28", 1 + 2 + 1);
        chk_get("T28 fresh", 3, R3 + 48'h8200, 8, -1);
        for (int k = 0; k < 5; k++) exp_read($sformatf("T28 read %0d", k), off[k], 3, 6, 1, k);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[7] - y0[7] == 2 && y1[10] - y0[10] == 1 && y1[9] - y0[9] == 1,
               $sformatf("T28: read-ahead reads %0d, drops by read %0d, starts %0d",
                         y1[7] - y0[7], y1[10] - y0[10], y1[9] - y0[9]))
        clear();
    end
    $display("ok   T28 the same bytes again: a fresh get, the stream dropped");

    // --- T29 / T30: a write into the uwin (a put to window 3) and a packet
    //     landing here (4 KiB into export 2) drop a stream likewise ---
    for (int t = 0; t < 2; t++) begin
        logic [63:0] y0 [16], y1 [16];
        string nm;
        nm = t ? "T30" : "T29";
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'hC000, 3, 6, 1, 1);
        uread(U3 + 64'hC100, 3, 6, 1, 2);
        repeat (100) @(posedge aclk);
        if (t) rx_bulk(2, 64'h1000, 4096);
        else   uwr(U3 + 64'h100, 1);
        repeat (20) @(posedge aclk);
        uread(U3 + 64'hC200, 3, 6, 1, 3);
        loop_gets(nm, 1 + 2 + 1);
        exp_read({nm, " read 1"}, 64'hC000, 3, 6, 1, 1);
        exp_read({nm, " read 2"}, 64'hC100, 3, 6, 1, 2);
        exp_read({nm, " read 3"}, 64'hC200, 3, 6, 1, 3);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[7] - y0[7] == 1 && y1[9] - y0[9] == 1 && y1[12] - y0[12] == t && y1[13] - y0[13] == 1 - t &&
               y1[10] == y0[10] && y1[11] == y0[11],
               $sformatf("%s: read-ahead reads %0d starts %0d drops by read %0d store %0d packet %0d write %0d", nm,
                         y1[7] - y0[7], y1[9] - y0[9], y1[10] - y0[10], y1[11] - y0[11], y1[12] - y0[12], y1[13] - y0[13]))
        clear();
    end
    $display("ok   T29 a write into the uwin drops the stream");
    $display("ok   T30 a packet landing drops the stream");

    // --- T31: blocks the far side rejects, and a partial last page:
    //     window 4 (0x1040 long, export 5 not on the far side): 16
    //     consecutive 256 B reads and a 64 B one at 0x1000; a stream from the
    //     second read, 2 blocks (0, and 0x1000 with one line); every read
    //     all ones ---
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 16; k++) uread(U4 + 256*k, 3, 6, 1, k);
        uread(U4 + 64'h1000, 0, 6, 1, 16);
        loop_gets("T31", 1 + 2);
        chk_get("T31 partial page", 2, R4 + 48'h1000, 1, 64 + 1);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T31 read %0d", k), 0, 3, 6, 1, k, 1);
        exp_read("T31 read 16", 0, 0, 6, 1, 16, 1);
        `CHECK(r_d.size() == 0, $sformatf("T31: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[2] - y0[2] == 17 && y1[3] - y0[3] == 3 && y1[5] == y0[5] && y1[7] - y0[7] == 16 && y1[8] - y0[8] == 2,
               $sformatf("T31: failed %0d far-rejected %0d stray %0d read-ahead reads %0d blocks %0d",
                         y1[2] - y0[2], y1[3] - y0[3], y1[5] - y0[5], y1[7] - y0[7], y1[8] - y0[8]))
        clear();
    end
    $display("ok   T31 rejected blocks answer all ones; a partial last page");

    // --- T32: the block ring wraps, and a reader that runs ahead of it
    //     waits. Window 7 (1 MiB of export 7): 1024 consecutive 256 B reads
    //     (256 KiB, 64 pages through 32 blocks), then 64 consecutive 4 KiB
    //     reads (64 slots of whole pages: more than the ring holds, so reads
    //     wait for the oldest page to be given back). Gets are answered as
    //     they go out; every beat is checked ---
    begin
        logic [63:0] y0 [16], y1 [16];
        int sz [2] = '{256, 4096};
        int nr [2] = '{1024, 64};
        for (int t = 0; t < 2; t++) begin
            int got = 0, gets = 0, rounds = 0;
            bit issued = 0;
            longint base = t ? 64'h4_0000 : 64'h0;
            ra_settle();
            for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
            fork
                begin
                    for (int k = 0; k < nr[t]; k++) uread(U7 + base + longint'(sz[t]) * k, sz[t] / 64 - 1, 6, 1, k % 64);
                    issued = 1;
                end
            join_none
            while (got < nr[t] && rounds < 400) begin
                loop_gets($sformatf("T32.%0d", t), -1);
                gets += last_gets;
                rounds++;
                while (r_d.size() >= sz[t] / 64 && got < nr[t]) begin
                    for (int i = 0; i < sz[t] / 64; i++) begin
                        longint line = base + longint'(sz[t]) * got + 64 * i;
                        `CHECK(r_d.pop_front() == hpat(X7 + 48'(line)) && r_id.pop_front() == got % 64 &&
                               r_l.pop_front() == (i == sz[t] / 64 - 1) && r_rs.pop_front() == 2'b00,
                               $sformatf("T32.%0d: read %0d beat %0d (line %h)", t, got, i, line))
                    end
                    got++;
                end
            end
            wait (issued);
            // the stream keeps fetching ahead after the last read: answer
            // those gets too (the far side always does), so its blocks drain
            do begin loop_gets($sformatf("T32.%0d tail", t), -1); gets += last_gets; end while (last_gets != 0);
            `CHECK(got == nr[t] && r_d.size() == 0, $sformatf("T32.%0d: %0d of %0d reads answered, %0d beats left", t, got, nr[t], r_d.size()))
            for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
            `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == nr[t] - 1 && y1[2] == y0[2] && y1[5] == y0[5] &&
                   y1[10] == y0[10] && y1[11] == y0[11] && y1[12] == y0[12] && y1[13] == y0[13],
                   $sformatf("T32.%0d: starts %0d read-ahead reads %0d failed %0d stray %0d drops %0d/%0d/%0d/%0d", t,
                             y1[9] - y0[9], y1[7] - y0[7], y1[2] - y0[2], y1[5] - y0[5],
                             y1[10] - y0[10], y1[11] - y0[11], y1[12] - y0[12], y1[13] - y0[13]))
            $display("     T32.%0d: %0d reads of %0d B, %0d gets (%0d blocks) in %0d rounds", t, nr[t], sz[t], gets,
                     y1[8] - y0[8], rounds);
            clear();
        end
    end
    $display("ok   T32 the block ring wraps; a reader ahead of it waits");

    // --- T33: reads attached to pages not yet requested when the stream is
    //     dropped still get their pages. Window 7 at 0x8_0000: one 4 KiB read
    //     (its own get), then the get port is held (the ingress's request
    //     queue forced full: it takes no get), four more consecutive 4 KiB
    //     reads attach to pages the prefetcher has not requested yet, a store
    //     lands (the drop), the port is let go: the four pages are fetched all
    //     the same and every read is answered ---
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U7 + 64'h8_0000, 63, 6, 1, 0);
        wait (int'(inst_dut.inst_loom_read.ast) == 0 && !inst_dut.inst_loom_read.m_get_valid);
        repeat (5) @(posedge aclk);
        force inst_dut.inst_loom_ingress.pq_full = 1'b1;
        for (int k = 1; k < 5; k++) uread(U7 + 64'h8_0000 + 4096*k, 63, 6, 1, k);
        repeat (20) @(posedge aclk);
        `CHECK(inst_dut.inst_loom_read.s_need - inst_dut.inst_loom_read.s_fetch >= 3 * 4096,
               $sformatf("T33: pages wanted %h, requested up to %h", inst_dut.inst_loom_read.s_need,
                         inst_dut.inst_loom_read.s_fetch))
        rx_inline(2, 64'h80, 64'h5678);
        repeat (20) @(posedge aclk);
        force inst_dut.inst_loom_ingress.pq_full = 1'b0;
        @(posedge aclk);
        release inst_dut.inst_loom_ingress.pq_full;
        loop_gets("T33", 1 + 4);
        for (int k = 0; k < 5; k++)
            for (int i = 0; i < 64; i++) begin
                longint line = 64'h8_0000 + 4096*k + 64*i;
                `CHECK(r_d.size() != 0, $sformatf("T33: read %0d beat %0d missing", k, i))
                if (r_d.size() == 0) break;
                `CHECK(r_d.pop_front() == hpat(X7 + 48'(line)) && r_id.pop_front() == k && r_l.pop_front() == (i == 63) &&
                       r_rs.pop_front() == 2'b00, $sformatf("T33: read %0d beat %0d", k, i))
            end
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == 4 && y1[8] - y0[8] == 4 && y1[11] - y0[11] == 1,
               $sformatf("T33: starts %0d read-ahead reads %0d blocks %0d drops by store %0d",
                         y1[9] - y0[9], y1[7] - y0[7], y1[8] - y0[8], y1[11] - y0[11]))
        clear();
    end
    $display("ok   T33 pages wanted by attached reads are fetched after a drop");

    // --- T34: reads in flight across the slot pointers' wrap: with
    //     read-ahead off, single-line reads 128 B apart (a get each) bring
    //     the write pointer to 120 of its 128 values; then 16 reads are
    //     issued and none answered: all 16 are taken at once (the 8 after
    //     the wrap too), no cycle waiting for a slot; then answered, exact ---
    csr_wr(184, RA_OLD | RA_FIRST | 64'h105);
    begin
        logic [63:0] y0, y1, w0, w1;
        int n;
        ra_settle();
        n = (120 - int'(inst_dut.inst_loom_read.wp)) & 127;
        while (n > 0) begin
            int b = (n > 48) ? 48 : n;
            for (int k = 0; k < b; k++) uread(U3 + 64'h2000 + 128*k, 0, 6, 1, k);
            loop_gets("T34 fill", b);
            for (int k = 0; k < b; k++) exp_read($sformatf("T34 fill %0d", k), 64'h2000 + 128*k, 0, 6, 1, k);
            clear();
            n -= b;
        end
        `CHECK(int'(inst_dut.inst_loom_read.wp) == 120, $sformatf("T34: write pointer %0d, want 120", inst_dut.inst_loom_read.wp))
        csr_rd(192, y0); csr_rd(196, w0);
        fork
            for (int k = 0; k < 16; k++) uread(U3 + 64'h6000 + 128*k, 0, 6, 1, k);
        join_none
        repeat (300) @(posedge aclk);
        csr_rd(192, y1); csr_rd(196, w1);
        `CHECK(y1 - y0 == 16 && w1 == w0, $sformatf("T34: %0d of 16 reads taken across the wrap, %0d cycles waiting for a slot",
                                                   y1 - y0, w1 - w0))
        wait fork;
        loop_gets("T34", 16);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T34 read %0d", k), 64'h6000 + 128*k, 0, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T34: %0d extra R beats", r_d.size()))
        clear();
    end
    csr_wr(184, RA_OLD | RA_FIRST | 64'd5);
    $display("ok   T34 reads in flight across the slot pointers' wrap");

    // --- T35: the ramp's bounds from RD_CTL: at most 2 pages ahead
    //     ([21:16] = 2), 64 consecutive 256 B reads of window 7 from
    //     0x1_0000 (4 pages) fetch pages 0x10 .. 0x14 (5 blocks); with 8
    //     pages at the start ([29:24] = 8) two reads fetch 8 pages ---
    begin
        logic [63:0] y0 [16], y1 [16];
        csr_wr(184, RA_OLD | RA_FIRST | 64'd5 | (64'd2 << 16));
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 64; k++) uread(U7 + 64'h1_0000 + 256*k, 3, 6, 1, k);
        loop_gets("T35 at most 2 ahead", 1 + 5);
        for (int k = 0; k < 64; k++) exp_read($sformatf("T35 read %0d", k), 64'h1_0000 + 256*k, 3, 6, 1, k, 0, X7);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[7] - y0[7] == 63 && y1[8] - y0[8] == 5 && y1[9] - y0[9] == 1,
               $sformatf("T35: read-ahead reads %0d blocks %0d starts %0d", y1[7] - y0[7], y1[8] - y0[8], y1[9] - y0[9]))
        clear();
        csr_wr(184, RA_OLD | RA_EARLY | 64'd5 | (64'd8 << 24));
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U7 + 64'h2_0000, 3, 6, 1, 0);
        uread(U7 + 64'h2_0100, 3, 6, 1, 1);
        loop_gets("T35 8 at the start", 1 + 8);
        for (int k = 0; k < 2; k++) exp_read($sformatf("T35 start read %0d", k), 64'h2_0000 + 256*k, 3, 6, 1, k, 0, X7);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[8] - y0[8] == 8, $sformatf("T35: %0d blocks at the start, want 8", y1[8] - y0[8]))
        clear();
        csr_wr(184, RA_OLD | RA_FIRST | 64'd5);
        ra_settle();
    end
    $display("ok   T35 the ramp's bounds from RD_CTL");

    // --- T36: no new stream while a dropped one's blocks are out, and
    //     RD_CTL bit 8 drops a running stream. (a) A stream on window 3 at
    //     0x8000 (blocks for pages 8, 9 out, unanswered), a read elsewhere
    //     drops it; after the quiet time two consecutive reads of window 7
    //     at 0x2_8000 (page 0x28: the same ring entries as pages 8, 9) start
    //     no stream: one shared get, and every read gets its own page's data
    //     though the old blocks are answered first. (b) A stream on window 3
    //     at 0xA000, then read-ahead off: the next consecutive reads are not
    //     answered from it (one shared get) ---
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'h8000, 3, 6, 1, 0);
        uread(U3 + 64'h8100, 3, 6, 1, 1);
        repeat (50) @(posedge aclk);
        uread(U3 + 64'hE000, 0, 6, 1, 2);
        repeat (700) @(posedge aclk);
        uread(U7 + 64'h2_8000, 3, 6, 1, 3);
        uread(U7 + 64'h2_8100, 3, 6, 1, 4);
        loop_gets("T36 (a)", 1 + 2 + 1 + 1);
        exp_read("T36 read 0", 64'h8000, 3, 6, 1, 0);
        exp_read("T36 read 1", 64'h8100, 3, 6, 1, 1);
        exp_read("T36 read 2", 64'hE000, 0, 6, 1, 2);
        exp_read("T36 read 3", 64'h2_8000, 3, 6, 1, 3, 0, X7);
        exp_read("T36 read 4", 64'h2_8100, 3, 6, 1, 4, 0, X7);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == 1 && y1[10] - y0[10] == 1,
               $sformatf("T36 (a): starts %0d read-ahead reads %0d drops by read %0d", y1[9] - y0[9], y1[7] - y0[7], y1[10] - y0[10]))
        clear();
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'hA000, 3, 6, 1, 0);
        uread(U3 + 64'hA100, 3, 6, 1, 1);
        repeat (50) @(posedge aclk);
        csr_wr(184, RA_OLD | RA_FIRST | 64'h105);
        uread(U3 + 64'hA200, 3, 6, 1, 2);
        uread(U3 + 64'hA300, 3, 6, 1, 3);
        loop_gets("T36 (b)", 1 + 2 + 1);
        for (int k = 0; k < 4; k++) exp_read($sformatf("T36 (b) read %0d", k), 64'hA000 + 256*k, 3, 6, 1, k);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == 1,
               $sformatf("T36 (b): starts %0d read-ahead reads %0d", y1[9] - y0[9], y1[7] - y0[7]))
        clear();
        csr_wr(184, RA_OLD | RA_FIRST | 64'd5);
        ra_settle();
    end
    $display("ok   T36 no stream while old blocks are out; read-ahead off drops a stream");

    // --- T37: the default start rule: a stream starts where consecutive
    //     reads, a whole page already, enter the next page. (a) 16 x 256 B
    //     in one page (window 3 at 0x8000): no stream, one get. (b) 16 x
    //     256 B from 0x9800, entering 0xA000 after 2 KiB: no stream, two
    //     gets. (c) 64 x 256 B from 0xC000: page 0xC is one get, the stream
    //     starts at 0xD000 (pages 0xD, 0xE, then 0xF as the reads enter 0xE:
    //     the window's end); 48 reads from read-ahead ---
    csr_wr(184, RA_OLD | 64'd5);
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 16; k++) uread(U3 + 64'h8000 + 256*k, 3, 6, 1, k);
        loop_gets("T37 (a) one page", 1);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T37 (a) read %0d", k), 64'h8000 + 256*k, 3, 6, 1, k);
        repeat (40) @(posedge aclk);
        for (int k = 0; k < 16; k++) uread(U3 + 64'h9800 + 256*k, 3, 6, 1, k);
        loop_gets("T37 (b) across a page after 2 KiB", 2);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T37 (b) read %0d", k), 64'h9800 + 256*k, 3, 6, 1, k);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] == y0[9] && y1[7] == y0[7], $sformatf("T37 (a, b): starts %0d read-ahead reads %0d, want 0",
                                                         y1[9] - y0[9], y1[7] - y0[7]))
        clear();
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 64; k++) uread(U3 + 64'hC000 + 256*k, 3, 6, 1, k);
        loop_gets("T37 (c)", 1 + 3);
        chk_get("T37 (c) page 0xC", 0, R3 + 48'hC000, 64, -1);
        chk_get("T37 (c) block 0xD", 1, R3 + 48'hD000, 64, 64 + (13 % 32));
        for (int k = 0; k < 64; k++) exp_read($sformatf("T37 (c) read %0d", k), 64'hC000 + 256*k, 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T37: %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == 48 && y1[8] - y0[8] == 3,
               $sformatf("T37 (c): starts %0d read-ahead reads %0d blocks %0d", y1[9] - y0[9], y1[7] - y0[7], y1[8] - y0[8]))
        clear();
        // (d) 32 x 256 B from 0x9800: a page of reads by 0xA800, but the
        // stream starts only where they enter 0xB000 (pages 0xB-0xE, 4
        // ahead by default); page 0xA is one get
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        for (int k = 0; k < 32; k++) uread(U3 + 64'h9800 + 256*k, 3, 6, 1, k);
        loop_gets("T37 (d)", 2 + 4);
        chk_get("T37 (d) page 0xA", 1, R3 + 48'hA000, 64, -1);
        chk_get("T37 (d) block 0xB", 2, R3 + 48'hB000, 64, 64 + 11);
        for (int k = 0; k < 32; k++) exp_read($sformatf("T37 (d) read %0d", k), 64'h9800 + 256*k, 3, 6, 1, k);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 1 && y1[7] - y0[7] == 8,
               $sformatf("T37 (d): starts %0d read-ahead reads %0d", y1[9] - y0[9], y1[7] - y0[7]))
        clear();
        ra_settle();
    end
    $display("ok   T37 a stream starts entering a page after a whole page of reads");

    // --- T38: a read that drops a stream does not hold back the next one
    //     (no quiet time after a drop by a read): a stream on window 3 at
    //     0x4000 (first rule), answered; then reads at 0x6000, 0x6100 at
    //     once: the first drops the stream, the second starts the next ---
    csr_wr(184, RA_OLD | RA_FIRST | 64'd5);
    begin
        logic [63:0] y0 [16], y1 [16];
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'h4000, 3, 6, 1, 0);
        uread(U3 + 64'h4100, 3, 6, 1, 1);
        loop_gets("T38 first stream", 1 + 2);
        exp_read("T38 read 0", 64'h4000, 3, 6, 1, 0);
        exp_read("T38 read 1", 64'h4100, 3, 6, 1, 1);
        uread(U3 + 64'h6000, 3, 6, 1, 2);
        uread(U3 + 64'h6100, 3, 6, 1, 3);
        loop_gets("T38 next stream", 1 + 2);
        exp_read("T38 read 2", 64'h6000, 3, 6, 1, 2);
        exp_read("T38 read 3", 64'h6100, 3, 6, 1, 3);
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 2 && y1[10] - y0[10] == 1,
               $sformatf("T38: starts %0d, drops by a read %0d", y1[9] - y0[9], y1[10] - y0[10]))
        clear();
        csr_wr(184, RA_OLD | 64'd5);
        ra_settle();
    end
    $display("ok   T38 a read that drops a stream does not hold back the next");

    // --- T39 (2026-10-29): DRAIN_CTL (word 208) resets to 10 ms, is writable and reaches the ingress; the whole suite
    // drained nothing (word 207 = cycles draining, 137 = rdma messages dropped while draining)
    begin
        logic [63:0] v;
        csr_rd(208, v); `CHECK(v == 64'd2_500_000, $sformatf("T39: DRAIN_CTL reset %0d", v))
        csr_wr(208, 64'd12345); csr_rd(208, v); `CHECK(v == 64'd12345, $sformatf("T39: DRAIN_CTL reads %0d", v))
        `CHECK(inst_dut.inst_loom_ingress.drain_cycles == 32'd12345, "T39: the ingress does not see DRAIN_CTL")
        csr_wr(208, 64'd2_500_000);
        csr_rd(207, v); `CHECK(v == 64'd0, $sformatf("T39: %0d cycles draining", v))
        csr_rd(137, v); `CHECK(v == 64'd0, $sformatf("T39: %0d messages dropped while draining", v))
        `CHECK(!inst_dut.inst_loom_ingress.win_drain, "T39: draining")
    end
    $display("ok   T39 DRAIN_CTL: reset 10 ms, writable, at the ingress; nothing drained");

    // =====================================================================
    // T40-T47: PCIe's rules (jigsaw/DESIGN.md section 1, C1-C5).
    // Each case drives, in a fixed order, the events a PCIe driver relies on
    // and checks the outcome. They reproduce the problems: on the build of
    // 2026-12-03 every one of them fails.
    // =====================================================================
    csr_wr(184, 64'h105);      // read-ahead off, as for a register window
    ra_settle();
    bp = 0; acks_on = 1;

    // --- T40 (C1): a store of 4, 2 or 1 B lands exactly its bytes, on a
    //     local window (window 1) and through Loom (window 3 -> export 7) ---
    e0 = errors;
    wexp.delete();
    uwr_s(U1 + 64'h300, 1, 64'hF << 8,  64'hF << 8);       // 4 B at +0x308
    uwr_s(U1 + 64'h340, 1, 64'h3 << 20, 64'h3 << 20);      // 2 B at +0x354
    uwr_s(U1 + 64'h380, 1, 64'h1 << 29, 64'h1 << 29);      // 1 B at +0x39D
    quiesce();
    landed_local();
    chk_landed("T40 local window", U1, B1);
    clear();
    wexp.delete();
    uwr_s(U3 + 64'h300, 1, 64'hF << 8,  64'hF << 8);
    uwr_s(U3 + 64'h340, 1, 64'h3 << 20, 64'h3 << 20);
    uwr_s(U3 + 64'h380, 1, 64'h1 << 29, 64'h1 << 29);
    replay_net();
    landed_rx();
    chk_landed("T40 window 3", U3, X7 + 48'h3000);
    clear();
    $display("%s T40 (C1) stores of 4, 2 and 1 B land exactly their bytes", (errors == e0) ? "ok  " : "FAIL");

    // --- T41 (C1): a DMA write that starts and ends inside lines (bytes 3
    //     of its first line to 10 of its fourth) lands exactly its bytes ---
    e0 = errors;
    wexp.delete();
    uwr_s(U3 + 64'h400, 4, ~64'h7, 64'h7FF);
    replay_net();
    landed_rx();
    chk_landed("T41 unaligned DMA write", U3, X7 + 48'h3000);
    clear();
    $display("%s T41 (C1) an unaligned DMA write lands exactly its bytes", (errors == e0) ? "ok  " : "FAIL");

    // --- T42 (C2): a load of 4, 2, 1 or 8 B reads exactly those bytes at the
    //     far side, and answers them on their lanes ---
    e0 = errors;
    begin
        longint off [4];
        int     sz  [4];
        off = '{64'h104, 64'h10A, 64'h117, 64'h108};
        sz  = '{2, 1, 0, 3};
        for (int k = 0; k < 4; k++) begin
            uread(U3 + off[k], 0, sz[k], 1, k);
            loop_gets($sformatf("T42 %0d B load", 1 << sz[k]), 1);
            `CHECK(lg_rd.size() == 1 && lg_rd[0].vaddr == X7 + 48'h3000 + 48'(off[k]) && lg_rd[0].len == (1 << sz[k]),
                   $sformatf("T42: a %0d B load at +%0h: the far side read %0d B at +%0h", 1 << sz[k], off[k],
                             (lg_rd.size() != 0) ? int'(lg_rd[0].len) : -1,
                             (lg_rd.size() != 0) ? lg_rd[0].vaddr - X7 - 48'h3000 : 48'h0))
            `CHECK(r_d.size() == 1, $sformatf("T42: %0d R beats for one load", r_d.size()))
            if (r_d.size() != 0)
                for (int i = 0; i < (1 << sz[k]); i++)
                    `CHECK(r_d[0][8 * ((off[k] % 64) + i) +: 8] == hbyte(longint'(X7) + 64'h3000 + off[k] + i),
                           $sformatf("T42: a %0d B load at +%0h: byte %0d wrong", 1 << sz[k], off[k], i))
            clear();
        end
    end
    $display("%s T42 (C2) a load reads exactly its bytes at the far side", (errors == e0) ? "ok  " : "FAIL");

    // --- T43 (C3), at the device's switch: three 4 KiB writes into window 2
    //     are taken (B answered) while the ack window holds all but one;
    //     then a get arrives. Its answer must not go out ahead of them ---
    e0 = errors;
    clear();
    csr_wr(66, 64'd1);
    acks_on = 0;
    uwr(U2 + 64'h3_0000, 64);
    uwr(U2 + 64'h3_1000, 64);
    uwr(U2 + 64'h3_2000, 64);
    rx_get(7, 64'h3000, gword(64, {8'd2, 40'h4_0000}));
    repeat (300) @(posedge aclk);
    acks_on = 1;
    quiesce();
    begin
        int n_ing = 0, at = -1;
        foreach (net_req[i]) begin
            if (net_req[i].rd && at < 0) at = n_ing;
            if (!net_req[i].rd) n_ing++;
        end
        `CHECK(n_ing == 3 && at == 3,
               $sformatf("T43: the get's answer went out after %0d of the %0d packets taken before the get came", at, n_ing))
    end
    csr_wr(66, 64'd16);
    clear();
    $display("%s T43 (C3) the answer to a read does not pass the device's earlier writes", (errors == e0) ? "ok  " : "FAIL");

    // --- T44 (C3), at the driver's switch: a 64 B load's get goes to the far
    //     side and is answered; at the reader, the device's data (4 KiB into
    //     export 2) arrives before the answer. R must not reach the CPU
    //     before the data's host write is complete (the shell completes a
    //     write that asks for it 300 cycles after it was posted) ---
    e0 = errors;
    begin
        logic [AXI_DATA_BITS-1:0] gb [$], ab [$];
        logic [47:0] ava;
        int alen, i_d, k;
        bit ok;
        clear();
        uread(U3 + 64'h500, 0, 6, 1, 5);
        quiesce();
        k = 0;
        foreach (net_req[i]) begin
            if (net_req[i].va == {8'hFF, 40'd0} && n_d[k][7:0] == 8'd3) gb.push_back(n_d[k]);
            k += net_req[i].beats;
        end
        `CHECK(gb.size() == 1, $sformatf("T44: %0d get requests", gb.size()))
        clear_net();
        rx_lock.get(); rx_packet(64, gb, {8'hFF, 40'd0}); rx_lock.put();
        quiesce();
        `CHECK(net_req.size() == 1, $sformatf("T44: %0d answers", net_req.size()))
        ava = net_req[0].va; alen = net_req[0].len;
        foreach (n_d[i]) ab.push_back(n_d[i]);
        clear_net();
        lcmp_dly = 300;
        i_d = wr1_post.size();
        rx_bulk(2, 64'h8000, 4096);
        rx_lock.get(); rx_packet(alen, ab, ava); rx_lock.put();
        quiesce();
        repeat (400) @(posedge aclk);
        ok = 0;
        for (int j = i_d; j < wr1_post.size(); j++) if (wr1_cmp[j] >= 0 && r_t.size() != 0 && wr1_cmp[j] <= r_t[0]) ok = 1;
        `CHECK(r_t.size() == 1 && wr1_post.size() > i_d && ok,
               $sformatf("T44: R at cycle %0d; the data's write, posted at %0d, completed at %0d", (r_t.size() != 0) ? r_t[0] : -1,
                         (wr1_post.size() > i_d) ? wr1_post[i_d] : -1, (wr1_post.size() > i_d) ? wr1_cmp[i_d] : -1))
        lcmp_dly = LCMP_DEF;
        clear();
    end
    $display("%s T44 (C3) R does not pass the host writes of data that arrived before the answer", (errors == e0) ? "ok  " : "FAIL");

    // --- T45 (C4), at the requester's switch: an 8 B store whose W beat is
    //     taken 50 cycles before its AW, then a load of the same 8 B. The
    //     get request must not leave ahead of the store ---
    e0 = errors;
    begin
        int i_st = -1, i_get = -1, k = 0;
        clear();
        fork
            uwr_s(U3 + 64'h600, 1, 64'hFF, 64'hFF, 50);
            begin repeat (3) @(posedge aclk); uread(U3 + 64'h600, 0, 3, 1, 6); end
        join
        quiesce();
        foreach (net_req[i]) begin
            if (net_req[i].va == {8'hFF, 40'd0} && n_d[k][7:0] == 8'd3) begin if (i_get < 0) i_get = i; end
            else if (i_st < 0) i_st = i;
            k += net_req[i].beats;
        end
        `CHECK(i_st >= 0 && i_get >= 0 && i_st < i_get,
               $sformatf("T45: the store left as message %0d, the load's get request as message %0d", i_st, i_get))
        loop_gets("T45", 1);
        clear();
    end
    $display("%s T45 (C4) a load does not pass the same requester's earlier store", (errors == e0) ? "ok  " : "FAIL");

    // --- T46 (C4), at the far switch: a store to export 7 lands (a write the
    //     shell completes 300 cycles after it is posted), then a get of the
    //     same line arrives. The host read must wait for the store ---
    e0 = errors;
    begin
        int i_s;
        clear();
        lcmp_dly = 300;
        i_s = wr1_post.size();
        rx_inline(7, 64'h3600, 64'h0123_4567_89AB_CDEF);
        rx_get(7, 64'h3600, gword(64, {8'd2, 40'h5_0000}));
        quiesce();
        repeat (400) @(posedge aclk);
        `CHECK(rd_t.size() == 1 && wr1_post.size() > i_s && wr1_cmp[i_s] >= 0 && rd_t[0] >= wr1_cmp[i_s],
               $sformatf("T46: the read was issued at cycle %0d; the store's write, posted at %0d, completed at %0d",
                         (rd_t.size() != 0) ? rd_t[0] : -1, (wr1_post.size() > i_s) ? wr1_post[i_s] : -1,
                         (wr1_post.size() > i_s) ? wr1_cmp[i_s] : -1))
        lcmp_dly = LCMP_DEF;
        clear();
    end
    $display("%s T46 (C4) a get waits for the same requester's earlier store", (errors == e0) ? "ok  " : "FAIL");

    // --- T47 (C5): the device writes 4 lines, then an MSI message (a 4 B
    //     write): both land exactly, the MSI last ---
    e0 = errors;
    wexp.delete();
    clear();
    uwr_s(U3 + 64'h800, 4, '1, '1);
    uwr_s(U3 + 64'h900, 1, 64'hF, 64'hF);
    replay_net();
    landed_rx();
    chk_landed("T47 data, then an MSI message", U3, X7 + 48'h3000);
    `CHECK(wr_rx.size() != 0 && wr_rx[wr_rx.size() - 1].vaddr == X7 + 48'h3900,
           $sformatf("T47: the last write landed at %h, not the MSI's address",
                     (wr_rx.size() != 0) ? wr_rx[wr_rx.size() - 1].vaddr : 48'h0))
    clear();
    $display("%s T47 (C5) an MSI message (4 B) lands after the data", (errors == e0) ? "ok  " : "FAIL");

    // --- T48: masked writes of every shape land exactly, one write per run
    //     of bytes, through Loom (window 3) and on a local window (window 1),
    //     without and with backpressure: a single byte at every lane, every
    //     other byte (32 runs), all but one byte, the two end bytes, 8 B
    //     runs with gaps, 4 B in a line's first 8, 60 B, 16 random masks ---
    e0 = errors;
    for (int pass = 0; pass < 2; pass++) begin
        logic [63:0] masks [$];
        int nr;
        masks.delete();
        nr = 0;
        for (int l = 0; l < 64; l++) masks.push_back(64'd1 << l);
        masks.push_back(64'h5555_5555_5555_5555); masks.push_back(64'hAAAA_AAAA_AAAA_AAAA);
        masks.push_back(~(64'd1 << 17));          masks.push_back(64'h8000_0000_0000_0001);
        masks.push_back(64'h00FF_00FF_00FF_00FF); masks.push_back(64'hF0);
        masks.push_back(64'h0FFF_FFFF_FFFF_FFF0);
        for (int k = 0; k < 16; k++) masks.push_back({$urandom, $urandom});
        foreach (masks[k]) nr += nruns(masks[k]);
        bp = pass;
        clear(); wexp.delete();
        foreach (masks[k]) uwr_s(U3 + 64'h8000 + 64'h2000 * pass + 64*k, 1, masks[k], masks[k]);
        replay_net();
        landed_rx();
        chk_landed($sformatf("T48 window 3, bp %0d", pass), U3, X7 + 48'h3000);
        `CHECK(wr_rx.size() == nr, $sformatf("T48 window 3, bp %0d: %0d landing writes for %0d runs", pass, wr_rx.size(), nr))
        foreach (wr_rx[i]) `CHECK(wr_rx[i].last && h1_l[i] && h1_k[i] == hkeep(int'(wr_rx[i].len)),
                                  $sformatf("T48: landing write %0d: last %0d tlast %0d keep %h", i, wr_rx[i].last, h1_l[i], h1_k[i]))
        clear(); wexp.delete();
        foreach (masks[k]) uwr_s(U1 + 64'h4_0000 + 64'h2000 * pass + 64*k, 1, masks[k], masks[k]);
        quiesce();
        landed_local();
        chk_landed($sformatf("T48 window 1, bp %0d", pass), U1, B1);
        `CHECK(wr_ing.size() == nr, $sformatf("T48 window 1, bp %0d: %0d local writes for %0d runs", pass, wr_ing.size(), nr))
        clear();
    end
    bp = 0;
    $display("%s T48 masked writes of every shape land exactly, one write per run", (errors == e0) ? "ok  " : "FAIL");

    // --- T49: a masked write lands only inside its export (export 2, 1 MiB):
    //     its last byte lands; a byte one past its end, an empty mask and an
    //     export that is not there are dropped and counted; a packet behind
    //     them still lands ---
    e0 = errors;
    begin
        logic [63:0] d0, d1;
        logic [AXI_DATA_BITS-1:0] ln;
        clear();
        csr_rd(41, d0);
        ln = pat(64'h77);
        rx_masked(2, 64'hF_FFC0, 64'h8000_0000_0000_0000, ln);
        rx_masked(2, 64'h10_0000, 64'h1, ln);
        rx_masked(2, 64'h100, 64'h0, ln);
        rx_masked(9, 64'h0, 64'hFF, ln);
        rx_bulk(2, 64'h200, 128);
        quiesce();
        csr_rd(41, d1);
        `CHECK(d1 - d0 == 3, $sformatf("T49: %0d dropped, want 3", d1 - d0))
        `CHECK(wr_rx.size() == 2 && wr_rx[0].vaddr == X2 + 48'hF_FFFF && wr_rx[0].len == 1 &&
               wr_rx[1].vaddr == X2 + 48'h200 && wr_rx[1].len == 128,
               $sformatf("T49: %0d landing writes (want the last byte, then the packet)", wr_rx.size()))
        begin
            logic [AXI_DATA_BITS-1:0] b0;
            logic [AXI_DATA_BITS/8-1:0] k0;
            b0 = (h1_d.size() != 0) ? h1_d[0] : '0;
            k0 = (h1_k.size() != 0) ? h1_k[0] : '0;
            `CHECK(h1_d.size() == 3 && b0[7:0] === ln[511:504] && k0 === 64'h1,
                   $sformatf("T49: %0d beats; the last byte landed as %h keep %h", h1_d.size(), b0[7:0], k0))
        end
        clear();
    end
    $display("%s T49 a masked write lands only inside its export", (errors == e0) ? "ok  " : "FAIL");

    // --- T50: loads of every size at every lane read exactly their bytes at
    //     the far side and answer them on their lanes; a narrow INCR burst
    //     (8 x 1 B from 0x2601), an INCR burst whose first beat is partial
    //     (4 x 16 B from 0x2638: 56 B), a FIXED burst (4 beats of the same
    //     4 B: read once), a chain of 2 B loads over three lines (one get);
    //     a WRAP burst is not served (all ones, no get) ---
    e0 = errors;
    for (int sz = 0; sz <= 6; sz++)
        for (int lane = 0; lane < 64; lane += (1 << sz)) begin
            longint off;
            off = 64'h2000 + 64*sz + lane;
            uread(U3 + off, 0, sz, 1, lane);
            loop_gets("T50", 1);
            `CHECK(lg_rd.size() == 1 && lg_rd[0].vaddr == X7 + 48'h3000 + 48'(off) && lg_rd[0].len == (1 << sz),
                   $sformatf("T50: a %0d B load at +%0h: the far side read %0d B at +%0h", 1 << sz, off,
                             (lg_rd.size() != 0) ? int'(lg_rd[0].len) : -1, (lg_rd.size() != 0) ? lg_rd[0].vaddr - X7 - 48'h3000 : 0))
            exp_read("T50", off, 0, sz, 1, lane);
            `CHECK(r_d.size() == 0, "T50: extra R beats")
            clear();
        end
    begin
        longint off [4];
        int arl [4], asz [4], abu [4], want [4];
        off  = '{64'h2601, 64'h2638, 64'h2704, 64'h2800};
        arl  = '{7, 3, 3, 3};
        asz  = '{0, 4, 2, 4};
        abu  = '{1, 1, 0, 2};
        want = '{8, 56, 4, 0};
        for (int k = 0; k < 4; k++) begin
            uread(U3 + off[k], arl[k], asz[k], abu[k], k);
            loop_gets($sformatf("T50 burst %0d", k), (want[k] > 0) ? 1 : 0);
            if (want[k] > 0)
                `CHECK(lg_rd.size() == 1 && lg_rd[0].vaddr == X7 + 48'h3000 + 48'(off[k]) && lg_rd[0].len == want[k],
                       $sformatf("T50 burst %0d: the far side read %0d B at +%0h, want %0d at +%0h", k,
                                 (lg_rd.size() != 0) ? int'(lg_rd[0].len) : -1,
                                 (lg_rd.size() != 0) ? lg_rd[0].vaddr - X7 - 48'h3000 : 0, want[k], off[k]))
            exp_read($sformatf("T50 burst %0d", k), off[k], arl[k], asz[k], abu[k], k, want[k] == 0);
            `CHECK(r_d.size() == 0, "T50: extra R beats")
            clear();
        end
        for (int k = 0; k < 60; k++) uread(U3 + 64'h2902 + 2*k, 0, 1, 1, k);
        loop_gets("T50 chain", 1);
        chk_getb("T50 chain", 0, R3 + 48'h2902, 120);
        `CHECK(lg_rd.size() == 1 && lg_rd[0].len == 120, "T50 chain: the far side's read")
        for (int k = 0; k < 60; k++) exp_read($sformatf("T50 chain %0d", k), 64'h2902 + 2*k, 0, 1, 1, k);
        clear();
    end
    $display("%s T50 loads of every size at every lane, and bursts, read exactly their bytes", (errors == e0) ? "ok  " : "FAIL");

    // --- T51: the realigner. Window 8's far reference is half a page off
    //     (export 7 + 0x5800), so a read may cross the far host's page
    //     (0x6000) and the shell returns it as two DMA reads, each from lane
    //     0: 4 lines from 0x7C0 (crossing it), and 2 B loads chained across
    //     it from 0x7F2. Then the host-read mock splits every read every
    //     40 B (any boundary): loads of every size at odd lanes, a whole
    //     page, a chain of 4 B loads from 0x3A04 ---
    e0 = errors;
    program_win(8, 1, 5, 0, {8'd7, 40'h5800}, 64'h1000, U8);
    begin
        clear();
        uread(U8 + 64'h7C0, 3, 6, 1, 1);
        loop_gets("T51 across the far page", 1);
        `CHECK(lg_rd.size() == 1 && lg_rd[0].vaddr == X7 + 48'h5FC0 && lg_rd[0].len == 256, "T51: the far side's read across its page")
        exp_read("T51 across the far page", 64'h7C0, 3, 6, 1, 1, 0, X7 + 48'h5800);
        clear();
        for (int k = 0; k < 20; k++) uread(U8 + 64'h7F2 + 2*k, 0, 1, 1, k);
        loop_gets("T51 chain across the far page", 1);
        `CHECK(lg_rd.size() == 1 && lg_rd[0].vaddr == X7 + 48'h5FF2 && lg_rd[0].len == 40, "T51: the far side's chained read")
        for (int k = 0; k < 20; k++) exp_read($sformatf("T51 chain %0d", k), 64'h7F2 + 2*k, 0, 1, 1, k, 0, X7 + 48'h5800);
        clear();
        hfrag = 40;
        for (int sz = 0; sz <= 6; sz++)
            for (int lane = 1; lane < 64; lane += 21) begin
                longint off;
                int l;
                l   = lane & ~((1 << sz) - 1);
                off = 64'h3000 + 64*sz + l;
                uread(U3 + off, 0, sz, 1, sz);
                loop_gets("T51 split", 1);
                exp_read($sformatf("T51 split: %0d B at +%0h", 1 << sz, off), off, 0, sz, 1, sz);
                clear();
            end
        uread(U3 + 64'h4000, 63, 6, 1, 7);
        loop_gets("T51 split page", 1);
        `CHECK(lg_rd.size() == 1 && lg_rd[0].len == 4096, "T51: the page's read")
        exp_read("T51 split page", 64'h4000, 63, 6, 1, 7);
        clear();
        for (int k = 0; k < 50; k++) uread(U3 + 64'h3A04 + 4*k, 0, 2, 1, k);
        loop_gets("T51 split chain", 1);
        chk_getb("T51 split chain", 0, R3 + 48'h3A04, 200);
        for (int k = 0; k < 50; k++) exp_read($sformatf("T51 split chain %0d", k), 64'h3A04 + 4*k, 0, 2, 1, k);
        clear();
        hfrag = 4096;
    end
    $display("%s T51 the realigner: reads split by the shell land on their lanes", (errors == e0) ? "ok  " : "FAIL");

    // --- T52: 32 narrow loads in flight at once (4 B, each in its own line
    //     at its own lane): 32 gets, each read exactly, back to back through
    //     the realigner; all answered ---
    e0 = errors;
    begin
        clear();
        for (int k = 0; k < 32; k++) uread(U3 + 64'h6000 + 68*k, 0, 2, 1, k);
        loop_gets("T52", 32);
        `CHECK(lg_rd.size() == 32, $sformatf("T52: %0d far reads", lg_rd.size()))
        foreach (lg_rd[k])
            `CHECK(lg_rd[k].vaddr == X7 + 48'h9000 + 48'(68*k) && lg_rd[k].len == 4, $sformatf("T52: far read %0d", k))
        for (int k = 0; k < 32; k++) exp_read($sformatf("T52 load %0d", k), 64'h6000 + 68*k, 0, 2, 1, k);
        `CHECK(r_d.size() == 0, "T52: extra R beats")
        clear();
    end
    $display("%s T52 32 narrow loads in flight", (errors == e0) ? "ok  " : "FAIL");

    // --- T53 (C3 under load), at the device's switch: the device writes 32
    //     bursts of 4 lines into window 2, every other one with its W beats
    //     0-40 cycles before its AW, while 8 gets arrive at random times, the
    //     ack window at 4, acks and the send stream random. No answer may go
    //     out after a packet whose beats were all handed over before the
    //     answer's read data came in (times the bench saw) ---
    e0 = errors;
    begin
        int viol = 0, n_ans = 0, ji = 0;
        clear(); wt.delete(); rdl_t.delete();
        csr_wr(66, 64'd4);
        bp = 1;
        $assertoff(0, tb_loom_switch_top.sq_wr);
        fork
            for (int k = 0; k < 32; k++)
                if (k % 2) uwr_s(U2 + 64'h5_0000 + 256*k, 4, '1, '1, $urandom_range(40, 0));
                else       uwr(U2 + 64'h5_0000 + 256*k, 4);
            for (int k = 0; k < 8; k++) begin
                repeat ($urandom_range(150, 20)) @(posedge aclk);
                rx_get(7, 64'h2_0000 + 64'h1000 * k, gword(512, {8'd2, 40'(64'h6_0000 + 64'h1000 * k)}));
            end
        join
        quiesce();
        bp = 0;
        repeat (50) @(posedge aclk);
        $asserton(0, tb_loom_switch_top.sq_wr);
        // each answer (its job's data in at rdl_t[ji]) against every packet after it
        foreach (net_req[p]) if (net_req[p].rd && net_req[p].va != {8'hFF, 40'd0}) begin
            n_ans++;
            for (int q = p + 1; q < net_req.size(); q++) if (!net_req[q].rd) begin
                longint last_w = 0;
                for (int b = 0; b < net_req[q].beats; b++) begin
                    longint ua;
                    ua = U2 + longint'(net_req[q].va - B2) + 64*b;
                    if (wt.exists(ua) && wt[ua] > last_w) last_w = wt[ua];
                end
                if (ji < rdl_t.size() && last_w + 1 < rdl_t[ji]) viol++;
            end
            ji++;
        end
        `CHECK(n_ans == 8 && rdl_t.size() == 8 && viol == 0,
               $sformatf("T53: %0d answers (%0d reads); %0d packets taken before an answer's data went out after it", n_ans, rdl_t.size(), viol))
        csr_wr(66, 64'd16);
        clear();
    end
    $display("%s T53 (C3) under load: answers never pass writes taken before their data", (errors == e0) ? "ok  " : "FAIL");

    // --- T54 (C4 under load), at the far switch: 60 messages in a random
    //     order - bulk packets (1-3), 8 B stores, masked writes, gets - with
    //     the shell's completions late and jittered (in order), without and
    //     with backpressure. Each get's host read comes after the completion
    //     of the last write landed before it ---
    e0 = errors;
    for (int pass = 0; pass < 2; pass++) begin
        int nw, viol, gets;
        int gw [$];            // per get: the landing writes before it
        gw.delete();           // static in this block: one per pass
        clear();
        lcmp_dly = 40; lcmp_jit = 160;
        bp = pass;
        $assertoff(0, tb_loom_switch_top.sq_wr);
        nw = wr1_post.size(); viol = 0; gets = 0;
        for (int k = 0; k < 60; k++) begin
            int r;
            r = $urandom_range(3, 0);
            case (r)
                0: begin int n; n = $urandom_range(3, 1); rx_bulk(7, 64'h4_0000 + 64'h4000 * k, 4096 * n); nw += n; end
                1: begin rx_inline(7, 64'h8_0000 + 8 * k, 64'(k)); nw += 1; end
                2: begin
                    logic [63:0] m;
                    m = {$urandom, $urandom} | 64'h1;
                    rx_masked(7, 64'h9_0000 + 64 * k, m, pat(64'(k))); nw += nruns(m);
                end
                default: begin rx_get(7, 64'hA_0000 + 64 * k, gword(64, {8'd2, 40'(64'h7_0000 + 64 * k)})); gw.push_back(nw); gets++; end
            endcase
        end
        quiesce();
        repeat (500) @(posedge aclk);
        bp = 0;
        $asserton(0, tb_loom_switch_top.sq_wr);
        `CHECK(rd_t.size() == gets && wr1_post.size() == nw, $sformatf("T54 pass %0d: %0d reads for %0d gets, %0d writes for %0d",
                                                                         pass, rd_t.size(), gets, wr1_post.size(), nw))
        foreach (gw[k]) if (k < rd_t.size() && gw[k] > 0 && gw[k] <= wr1_post.size())
            if (wr1_cmp[gw[k] - 1] < 0 || rd_t[k] < wr1_cmp[gw[k] - 1]) viol++;
        `CHECK(viol == 0, $sformatf("T54 pass %0d: %0d of %0d gets read before the last earlier write completed", pass, viol, gets))
        lcmp_dly = LCMP_DEF; lcmp_jit = 0;
        clear();
    end
    $display("%s T54 (C4) under load: a get's read waits for every earlier write", (errors == e0) ? "ok  " : "FAIL");

    // --- T55 (C3): T44 with 0-3 data packets and a masked write before the
    //     answer: R comes after the last of their writes completes ---
    e0 = errors;
    for (int npk = 0; npk < 5; npk++) begin
        logic [AXI_DATA_BITS-1:0] gb [$], ab [$];
        logic [47:0] ava;
        int alen, i_d, k, nwr;
        gb.delete(); ab.delete();          // static in this block: one per iteration
        clear();
        uread(U3 + 64'h500 + 64 * npk, 0, 6, 1, 5);
        quiesce();
        k = 0;
        foreach (net_req[i]) begin
            if (net_req[i].va == {8'hFF, 40'd0} && n_d[k][7:0] == 8'd3) gb.push_back(n_d[k]);
            k += net_req[i].beats;
        end
        clear_net();
        rx_lock.get(); rx_packet(64, gb, {8'hFF, 40'd0}); rx_lock.put();
        quiesce();
        ava = net_req[0].va; alen = net_req[0].len;
        foreach (n_d[i]) ab.push_back(n_d[i]);
        clear_net();
        lcmp_dly = 300;
        i_d = wr1_post.size();
        if (npk < 4) begin rx_bulk(2, 64'h1_0000, 4096 * npk); nwr = npk; end
        else begin rx_masked(2, 64'h2_0000, 64'h0F0F, pat(64'h5)); nwr = 2; end
        rx_lock.get(); rx_packet(alen, ab, ava); rx_lock.put();
        quiesce();
        repeat (400) @(posedge aclk);
        `CHECK(r_t.size() == 1 && wr1_post.size() == i_d + nwr &&
               (nwr == 0 || (wr1_cmp[i_d + nwr - 1] >= 0 && r_t[0] >= wr1_cmp[i_d + nwr - 1])),
               $sformatf("T55 (%0d writes before): R at %0d, the last write completed at %0d", nwr,
                         (r_t.size() != 0) ? r_t[0] : -1, (nwr > 0 && wr1_post.size() >= i_d + nwr) ? wr1_cmp[i_d + nwr - 1] : -1))
        lcmp_dly = LCMP_DEF;
        clear();
    end
    $display("%s T55 (C3) R waits for every write landed before the answer", (errors == e0) ? "ok  " : "FAIL");

    // --- T56 (jigsaw/DESIGN.md U4): a PCIe core can hold a device's posted writes behind this switch's
    //     backpressure while the device's read completion reaches loom_rd on another path; the turn barrier covers
    //     only W beats the bus has handed over. 32 bursts of 4 KiB back up on the bus (issued back to back, as a
    //     bridge with writes in flight does; the ack window held), then a get comes. ORD_CTL 0: the answer goes out
    //     ahead of writes the bus presented before it (U4 reproduced); ORD_CTL quiet 32: behind all of them ---
    e0 = errors;
    begin
        logic [63:0] v;
        csr_rd(216, v); `CHECK(v == 64'd0, $sformatf("T56: ORD_CTL resets to %h", v))
    end
    for (int q = 0; q < 2; q++) begin
        int n_ing, at, nb;
        bit wdone;
        logic [63:0] b0, b1, w0, w1;
        n_ing = 0; at = -1; nb = 0; wdone = 0;
        clear();
        csr_wr(216, q ? 64'd32 : 64'd0);
        csr_rd(217, b0); csr_rd(218, w0);
        csr_wr(66, 64'd1);
        acks_on = 0;
        uwin_lock.get();
        fork
            begin   // AW: 32 bursts back to back
                for (int b = 0; b < 32; b++) begin
                    @(negedge aclk);
                    axi_udata.awaddr = UWIN_BASE + U2 + 64'h3_0000 + 64'h1000 * b; axi_udata.awlen = 8'd63;
                    axi_udata.awid = 6'(uwin_id++); axi_udata.awvalid = 1;
                    do @(posedge aclk); while (!axi_udata.awready);
                end
                @(negedge aclk); axi_udata.awvalid = 0;
            end
            begin   // W: every beat, no gaps
                @(negedge aclk);
                for (int j = 0; j < 32 * 64; j++) begin
                    axi_udata.wdata = pat(U2 + 64'h3_0000 + 64 * j); axi_udata.wstrb = '1;
                    axi_udata.wlast = (j % 64 == 63); axi_udata.wvalid = 1;
                    do @(posedge aclk); while (!axi_udata.wready);
                    @(negedge aclk);
                end
                axi_udata.wvalid = 0;
            end
            begin   // B: one per burst
                while (nb < 32) begin @(posedge aclk); if (axi_udata.bvalid) nb++; end
                wdone = 1;
            end
        join_none
        repeat (400) @(posedge aclk);
        rx_get(7, 64'h3000, gword(64, {8'd2, 40'h4_0000}));
        repeat (300) @(posedge aclk);
        acks_on = 1;
        wait (wdone);
        uwin_lock.put();
        quiesce();
        foreach (net_req[i]) begin
            if (net_req[i].rd && at < 0) at = n_ing;
            if (!net_req[i].rd) n_ing++;
        end
        csr_rd(217, b1); csr_rd(218, w1);
        if (q == 0) begin
            `CHECK(n_ing == 32 && at >= 0 && at < n_ing,
                   $sformatf("T56: ORD_CTL 0: the answer went out after %0d of %0d packets (U4 expected: ahead of some)", at, n_ing))
            `CHECK(b1 > b0, "T56: ORD_CTL 0: no turn counted as queued while the bus was busy (word 217)")
        end else begin
            `CHECK(n_ing == 32 && at == n_ing,
                   $sformatf("T56: quiet 32: the answer went out after %0d of %0d packets", at, n_ing))
            `CHECK(w1 > w0, "T56: quiet 32: no cycle counted as waiting for the quiet bus (word 218)")
        end
        csr_wr(66, 64'd16); csr_wr(216, 64'd0);
        clear();
    end
    $display("%s T56 (U4) ORD_CTL quiet: the answer waits for writes the bus presented but had not handed over", (errors == e0) ? "ok  " : "FAIL");

    // --- T57 (jigsaw/DESIGN.md U2, diagnosis): ORD_CTL [31:16] = 200 holds R 200 cycles after the data's
    //     write completed (T44's case) ---
    e0 = errors;
    begin
        logic [AXI_DATA_BITS-1:0] gb [$], ab [$];
        logic [47:0] ava;
        logic [63:0] d0, d1;
        int alen, i_d, k;
        gb.delete(); ab.delete();
        clear();
        csr_wr(216, 64'd200 << 16);
        csr_rd(219, d0);
        uread(U3 + 64'h900, 0, 6, 1, 5);
        quiesce();
        k = 0;
        foreach (net_req[i]) begin
            if (net_req[i].va == {8'hFF, 40'd0} && n_d[k][7:0] == 8'd3) gb.push_back(n_d[k]);
            k += net_req[i].beats;
        end
        clear_net();
        rx_lock.get(); rx_packet(64, gb, {8'hFF, 40'd0}); rx_lock.put();
        quiesce();
        ava = net_req[0].va; alen = net_req[0].len;
        foreach (n_d[i]) ab.push_back(n_d[i]);
        clear_net();
        lcmp_dly = 300;
        i_d = wr1_post.size();
        rx_bulk(2, 64'h8000, 4096);
        rx_lock.get(); rx_packet(alen, ab, ava); rx_lock.put();
        quiesce();
        repeat (600) @(posedge aclk);
        csr_rd(219, d1);
        `CHECK(r_t.size() == 1 && wr1_post.size() > i_d && wr1_cmp[i_d] >= 0 && r_t[0] >= wr1_cmp[i_d] + 200,
               $sformatf("T57: R at cycle %0d; the data's write completed at %0d (R must come 200 later)",
                         (r_t.size() != 0) ? r_t[0] : -1, (wr1_post.size() > i_d) ? wr1_cmp[i_d] : -1))
        `CHECK(d1 >= d0 + 200, $sformatf("T57: word 219 counted %0d cycles held", d1 - d0))
        lcmp_dly = LCMP_DEF;
        csr_wr(216, 64'd0);
        clear();
    end
    $display("%s T57 (U2) ORD_CTL delay: R is held the given cycles after the earlier writes completed", (errors == e0) ? "ok  " : "FAIL");

    // --- T58 (read-ahead performance, owner 2026-12-04): back-to-back 64 KiB copies by a copy engine (PTDMA:
    //     256 B reads, at most 32 in flight) through window 7, over the timed wire (one-way wire_dly cycles,
    //     12 GB/s each way), read-ahead as on hardware (16 pages at a stream's start, up to 32). A copy's time is
    //     its first AR to its last R beat; the next copy starts gap cycles after that, 256 KiB further on (a new
    //     stream: the copy's first read drops the last one's). Copy 0 of each run follows a drained ring (the
    //     isolated time). RD_CTL[10] = 1 keeps the old rule (a new stream waits until the dropped stream's blocks
    //     have all arrived); 0 is the new one (it starts once they are requested). Every byte is checked. The
    //     bound, under the new rule: a copy takes at most the isolated time plus the link time of the blocks the
    //     last copy still had out when it ended (WIRE_BPC bytes a cycle), less the gap, plus 64 cycles. The old
    //     rule breaks it: there a copy that starts before the last copy's blocks are all in waits a round trip
    //     more (hardware 12-04: back-to-back 64 KiB copies 22.4 us, 14.6 us with 30 us between them) ---
    e0 = errors;
    begin
        int gaps [7] = '{0, 500, 1000, 1500, 2000, 3000, 6000};
        logic [63:0] y0 [16], y1 [16];
        csr_wr(66, 64'd0);
        wire_on = 1;
        for (int m = 0; m < 2; m++) begin
            csr_wr(184, 64'd5 | (64'd16 << 24) | ((m == 0) ? RA_OLD : 64'h0));
            for (int g = 0; g < 7; g++) begin
                longint tc [4];
                int     nout [4];
                wire_drain();
                ra_settle();
                wire_drain();
                clear();
                for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
                for (int c = 0; c < 4; c++) begin
                    longint off, t0, done0, inflight;
                    int     issued;
                    off = 64'h4_0000 * c;
                    if (c > 0) repeat (gaps[g]) @(posedge aclk);
                    done0 = n_rlast; issued = 0; t0 = lc_cyc;
                    while (issued < 256) begin
                        inflight = longint'(issued) - (n_rlast - done0);
                        while (inflight >= 32) begin
                            @(posedge aclk);
                            inflight = longint'(issued) - (n_rlast - done0);
                        end
                        uread(U7 + off + 256 * issued, 3, 6, 1, issued % 64);
                        issued++;
                    end
                    while (n_rlast - done0 < 256) @(posedge aclk);
                    tc[c]   = lc_cyc - t0;
                    nout[c] = $countones(inst_dut.inst_loom_read.b_sent);
                    for (int k = 0; k < 256; k++)
                        exp_read($sformatf("T58 rule %0d gap %0d copy %0d read %0d", m, gaps[g], c, k),
                                 off + 256 * k, 3, 6, 1, k % 64, 0, X7);
                end
                for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
                $display("     T58 %s rule, gap %4d: copy cycles %4d %4d %4d %4d; blocks out at a copy's end %2d %2d %2d; blocks %0d for %0d pages read, from read-ahead %0d, starts %0d",
                         (m == 0) ? "old" : "new", gaps[g], tc[0], tc[1], tc[2], tc[3], nout[0], nout[1], nout[2],
                         y1[8] - y0[8], 4 * 16, y1[7] - y0[7], y1[9] - y0[9]);
                `CHECK(y1[2] == y0[2] && y1[5] == y0[5], $sformatf("T58: %0d reads failed, %0d stray completions",
                                                                   y1[2] - y0[2], y1[5] - y0[5]))
                if (m == 1)
                    for (int c = 1; c < 4; c++) begin
                        longint lt, bnd;
                        lt  = longint'(nout[c - 1]) * 4096 / WIRE_BPC;
                        bnd = tc[0] + 64 + ((lt > gaps[g]) ? lt - gaps[g] : 0);
                        `CHECK(tc[c] <= bnd, $sformatf("T58 new rule, gap %0d: copy %0d took %0d cycles, bound %0d (isolated %0d, %0d blocks out)",
                                                       gaps[g], c, tc[c], bnd, tc[0], nout[c - 1]))
                    end
                wire_drain();
                clear();
            end
        end
        wire_drain();
        wire_on = 0;
        csr_wr(66, 64'd16);
        csr_wr(184, 64'd5);
        ra_settle();
    end
    $display("%s T58 read-ahead performance: back-to-back copies within the bound under the new start rule", (errors == e0) ? "ok  " : "FAIL");

    // --- T59 (the new start rule): (a) T36 (a) without RD_CTL[10]: a stream on window 3 at 0x8000 (blocks for
    //     pages 8 and 9 out, unanswered), a read elsewhere drops it; two consecutive reads of window 7 at 0x2_8000
    //     (pages 0x28, 0x29: the same entries as 8, 9 under the old rule) start the next stream at once. Its blocks
    //     take the two ring entries after the old ones, and with the answers replayed last first (the new blocks
    //     land before the old) every read gets its own page's data ---
    e0 = errors;
    csr_wr(184, RA_FIRST | 64'd5);
    begin
        logic [63:0] y0 [16], y1 [16];
        int e8;
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U3 + 64'h8000, 3, 6, 1, 0);
        uread(U3 + 64'h8100, 3, 6, 1, 1);
        repeat (50) @(posedge aclk);
        uread(U3 + 64'hE000, 0, 6, 1, 2);
        repeat (700) @(posedge aclk);
        uread(U7 + 64'h2_8000, 3, 6, 1, 3);
        uread(U7 + 64'h2_8100, 3, 6, 1, 4);
        // on the wire: read 0's get, blocks 8 and 9, read 2's get, read 3's get, blocks 0x28 and 0x29
        loop_gets("T59 (a)", 1 + 2 + 1 + 1 + 2, 1);
        e8 = int'(lg_reqs[1][167:128] / 40'd8192) - 64;
        chk_get("T59 (a) block 8", 1, R3 + 48'h8000, 64, 64 + e8);
        chk_get("T59 (a) block 9", 2, R3 + 48'h9000, 64, 64 + (e8 + 1) % 32);
        chk_get("T59 (a) block 0x28", 5, R7 + 48'h2_8000, 64, 64 + (e8 + 2) % 32);
        chk_get("T59 (a) block 0x29", 6, R7 + 48'h2_9000, 64, 64 + (e8 + 3) % 32);
        exp_read("T59 (a) read 0", 64'h8000, 3, 6, 1, 0);
        exp_read("T59 (a) read 1", 64'h8100, 3, 6, 1, 1);
        exp_read("T59 (a) read 2", 64'hE000, 0, 6, 1, 2);
        exp_read("T59 (a) read 3", 64'h2_8000, 3, 6, 1, 3, 0, X7);
        exp_read("T59 (a) read 4", 64'h2_8100, 3, 6, 1, 4, 0, X7);
        `CHECK(r_d.size() == 0, $sformatf("T59 (a): %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 2 && y1[7] - y0[7] == 2 && y1[10] - y0[10] == 1 && y1[2] == y0[2],
               $sformatf("T59 (a): starts %0d read-ahead reads %0d drops by read %0d failed %0d",
                         y1[9] - y0[9], y1[7] - y0[7], y1[10] - y0[10], y1[2] - y0[2]))
        clear();
    end
    // (b) a ring nearly full of a dropped stream's blocks: a stream of window 7 at 0x1_0000 fetches 30 pages at
    //     once (RD_CTL[29:24] = 30; none answered), a read at 0x8_0000 drops it, and the next read starts the next
    //     stream: it may hold only the 2 entries left (pages 0x80, 0x81), and the first read of page 0x82 waits.
    //     Round 1 answers what is out (34 gets: no third block); once the old blocks are given back, the waiting
    //     read goes on and the stream fetches ahead from 0x82; every read gets its own page's data ---
    begin
        logic [63:0] y0 [16], y1 [16];
        int ea;
        csr_wr(184, RA_EARLY | 64'd5 | (64'd30 << 24));
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U7 + 64'h1_0000, 3, 6, 1, 0);
        uread(U7 + 64'h1_0100, 3, 6, 1, 1);
        repeat (300) @(posedge aclk);
        for (int k = 0; k < 32; k++) uread(U7 + 64'h8_0000 + 256 * k, 3, 6, 1, 2 + k);
        uread(U7 + 64'h8_2000, 3, 6, 1, 34);
        repeat (100) @(posedge aclk);
        `CHECK(inst_dut.inst_loom_read.in_l2 && inst_dut.inst_loom_read.a_hold && !axi_udata.arready,
               "T59 (b): the read of page 0x82 did not wait for an entry")
        loop_gets("T59 (b) round 1", 1 + 30 + 1 + 2);
        ea = int'(lg_reqs[1][167:128] / 40'd8192) - 64;
        chk_get("T59 (b) old block 0x10", 1, R7 + 48'h1_0000, 64, 64 + ea);
        chk_get("T59 (b) new block 0x80", 32, R7 + 48'h8_0000, 64, 64 + (ea + 30) % 32);
        chk_get("T59 (b) new block 0x81", 33, R7 + 48'h8_1000, 64, 64 + (ea + 31) % 32);
        do loop_gets("T59 (b) next", -1); while (last_gets != 0);
        exp_read("T59 (b) read 0", 64'h1_0000, 3, 6, 1, 0, 0, X7);
        exp_read("T59 (b) read 1", 64'h1_0100, 3, 6, 1, 1, 0, X7);
        for (int k = 0; k < 32; k++) exp_read($sformatf("T59 (b) read %0d", 2 + k), 64'h8_0000 + 256 * k, 3, 6, 1, 2 + k, 0, X7);
        exp_read("T59 (b) read 34", 64'h8_2000, 3, 6, 1, 34, 0, X7);
        `CHECK(r_d.size() == 0, $sformatf("T59 (b): %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 2 && y1[7] - y0[7] == 33 && y1[2] == y0[2] && y1[5] == y0[5],
               $sformatf("T59 (b): starts %0d read-ahead reads %0d failed %0d stray %0d",
                         y1[9] - y0[9], y1[7] - y0[7], y1[2] - y0[2], y1[5] - y0[5]))
        clear();
    end
    // (c) a full ring: the old stream fetches 32 pages at once and is dropped; the next consecutive reads (page
    //     0x80) start no stream (no entry left) and share one get. Once the old blocks are given back, the read
    //     entering page 0x81 starts the stream; every read gets its own page's data ---
    begin
        logic [63:0] y0 [16], y1 [16];
        csr_wr(184, RA_EARLY | 64'd5 | (64'd32 << 24));
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U7 + 64'h1_0000, 3, 6, 1, 0);
        uread(U7 + 64'h1_0100, 3, 6, 1, 1);
        repeat (300) @(posedge aclk);
        for (int k = 0; k < 16; k++) uread(U7 + 64'h8_0000 + 256 * k, 3, 6, 1, 2 + k);
        loop_gets("T59 (c) round 1", 1 + 32 + 1);
        chk_get("T59 (c) page 0x80", 33, R7 + 48'h8_0000, 64, -1);
        uread(U7 + 64'h8_1000, 3, 6, 1, 18);
        do loop_gets("T59 (c) next", -1); while (last_gets != 0);
        exp_read("T59 (c) read 0", 64'h1_0000, 3, 6, 1, 0, 0, X7);
        exp_read("T59 (c) read 1", 64'h1_0100, 3, 6, 1, 1, 0, X7);
        for (int k = 0; k < 16; k++) exp_read($sformatf("T59 (c) read %0d", 2 + k), 64'h8_0000 + 256 * k, 3, 6, 1, 2 + k, 0, X7);
        exp_read("T59 (c) read 18", 64'h8_1000, 3, 6, 1, 18, 0, X7);
        `CHECK(r_d.size() == 0, $sformatf("T59 (c): %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[9] - y0[9] == 2 && y1[7] - y0[7] == 2 && y1[2] == y0[2] && y1[5] == y0[5],
               $sformatf("T59 (c): starts %0d read-ahead reads %0d failed %0d stray %0d",
                         y1[9] - y0[9], y1[7] - y0[7], y1[2] - y0[2], y1[5] - y0[5]))
        clear();
    end
    // (d) T33 under the new rule: reads attached to pages not yet requested (the get port held) when a read drops the
    //     stream; consecutive reads of window 3 after it could start the next stream, but it starts only once those
    //     pages are requested (or the old stream's requests would be lost); every read gets its pages ---
    begin
        logic [63:0] y0 [16], y1 [16];
        csr_wr(184, RA_FIRST | 64'd5);
        ra_settle();
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
        uread(U7 + 64'h8_0000, 63, 6, 1, 0);
        wait (int'(inst_dut.inst_loom_read.ast) == 0 && !inst_dut.inst_loom_read.m_get_valid);
        repeat (5) @(posedge aclk);
        force inst_dut.inst_loom_ingress.pq_full = 1'b1;
        for (int k = 1; k < 5; k++) uread(U7 + 64'h8_0000 + 4096 * k, 63, 6, 1, k);
        repeat (20) @(posedge aclk);
        `CHECK(inst_dut.inst_loom_read.s_need - inst_dut.inst_loom_read.s_fetch >= 3 * 4096,
               $sformatf("T59 (d): pages wanted %h, requested up to %h", inst_dut.inst_loom_read.s_need,
                         inst_dut.inst_loom_read.s_fetch))
        uread(U3 + 64'h6000, 3, 6, 1, 5);
        uread(U3 + 64'h6100, 3, 6, 1, 6);
        repeat (20) @(posedge aclk);
        force inst_dut.inst_loom_ingress.pq_full = 1'b0;
        @(posedge aclk);
        release inst_dut.inst_loom_ingress.pq_full;
        for (int k = 7; k < 13; k++) uread(U3 + 64'h6000 + 256 * (k - 5), 3, 6, 1, k);
        do loop_gets("T59 (d)", -1); while (last_gets != 0);
        for (int k = 0; k < 5; k++)
            for (int i = 0; i < 64; i++) begin
                longint line = 64'h8_0000 + 4096 * k + 64 * i;
                `CHECK(r_d.size() != 0, $sformatf("T59 (d): read %0d beat %0d missing", k, i))
                if (r_d.size() == 0) break;
                `CHECK(r_d.pop_front() == hpat(X7 + 48'(line)) && r_id.pop_front() == k && r_l.pop_front() == (i == 63) &&
                       r_rs.pop_front() == 2'b00, $sformatf("T59 (d): read %0d beat %0d", k, i))
            end
        for (int k = 5; k < 13; k++) exp_read($sformatf("T59 (d) read %0d", k), 64'h6000 + 256 * (k - 5), 3, 6, 1, k);
        `CHECK(r_d.size() == 0, $sformatf("T59 (d): %0d extra R beats", r_d.size()))
        for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
        `CHECK(y1[2] == y0[2] && y1[5] == y0[5] && y1[8] - y0[8] >= 4,
               $sformatf("T59 (d): failed %0d stray %0d blocks %0d", y1[2] - y0[2], y1[5] - y0[5], y1[8] - y0[8]))
        clear();
    end
    // (e) answers out of order (two far sides): the old stream's block for page 9 (no read attached) is held back
    //     while the new stream (window 7 from 0x2_8000) moves past its first page: that page is given back only
    //     after the old entries (in ring order), and once page 9 lands the ring empties ---
    begin
        csr_wr(184, RA_FIRST | 64'd5);
        ra_settle();
        uread(U3 + 64'h8000, 3, 6, 1, 0);
        uread(U3 + 64'h8100, 3, 6, 1, 1);
        repeat (50) @(posedge aclk);
        uread(U3 + 64'hE000, 0, 6, 1, 2);
        repeat (700) @(posedge aclk);
        for (int k = 0; k < 18; k++) uread(U7 + 64'h2_8000 + 256 * k, 3, 6, 1, 3 + k);
        lg_hold = 2;
        loop_gets("T59 (e)", -1);
        chk_get("T59 (e) block 9 (held back)", 2, R3 + 48'h9000, 64, -1);
        repeat (100) @(posedge aclk);
        `CHECK(inst_dut.inst_loom_read.n_old == 1 && 64'(inst_dut.inst_loom_read.s_tail) == U7 + 64'h2_8000,
               $sformatf("T59 (e): with page 9 out, old entries %0d, the stream's oldest page %h (want 1, %h)",
                         inst_dut.inst_loom_read.n_old, inst_dut.inst_loom_read.s_tail, U7 + 64'h2_8000))
        rx_lock.get(); rx_packet(lg_hlen, lg_hb, lg_hva); rx_lock.put();
        quiesce();
        exp_read("T59 (e) read 0", 64'h8000, 3, 6, 1, 0);
        exp_read("T59 (e) read 1", 64'h8100, 3, 6, 1, 1);
        exp_read("T59 (e) read 2", 64'hE000, 0, 6, 1, 2);
        for (int k = 0; k < 18; k++) exp_read($sformatf("T59 (e) read %0d", 3 + k), 64'h2_8000 + 256 * k, 3, 6, 1, 3 + k, 0, X7);
        `CHECK(r_d.size() == 0, $sformatf("T59 (e): %0d extra R beats", r_d.size()))
        ra_settle();
        do loop_gets("T59 (e) rest", -1); while (last_gets != 0);
        `CHECK(inst_dut.inst_loom_read.b_sent == '0 && inst_dut.inst_loom_read.b_done == '0 && inst_dut.inst_loom_read.n_old == '0,
               $sformatf("T59 (e): blocks out %h, held %h, old entries %0d after the drop", inst_dut.inst_loom_read.b_sent,
                         inst_dut.inst_loom_read.b_done, inst_dut.inst_loom_read.n_old))
        clear();
        csr_wr(184, 64'd5);
        ra_settle();
        `CHECK(inst_dut.inst_loom_read.b_sent == '0 && inst_dut.inst_loom_read.n_old == '0,
               $sformatf("T59: blocks still out %h, old entries %0d", inst_dut.inst_loom_read.b_sent, inst_dut.inst_loom_read.n_old))
    end
    $display("%s T59 the new start rule: a stream starts while old blocks are out, in the entries after them", (errors == e0) ? "ok  " : "FAIL");

    // --- T60: a large uwin (BPSS_BAR_BITS, jigsaw DESIGN.md C6). The uwin has 2^UWIN_BITS bytes (UT); a window
    //     may lie anywhere in it and be as long as it, so a window's offsets, length and end need the uwin's width,
    //     not LEN_BITS (28: 256 MiB). FAR is an offset past 2^28 when the uwin has one (else a small one).
    //     (a) local window 9, [UT/2, 3UT/4): its first lines, its last lines, a line FAR in;
    //     (b) local window 11, [UT/2 - L11, UT/2), L11 > 2^28: its last line lands in 11, the next line in 9;
    //         a line just below window 10 lands nowhere;
    //     (c) rdma window 10, [UT/4, 3UT/8): bulk at its end and FAR in, a masked store FAR in;
    //     (d) rdma window 12, [3UT/4, UT), onto export 9 here (loopback): with read-ahead off, a read at its end
    //         and one FAR in, each one get from the right far reference; with read-ahead on, 8 consecutive reads
    //         from a page FAR in, every get inside the export and every byte right ---
    e0 = errors;
    begin
        longint UT   = 64'h1 << UWIN_BITS;
        longint L11  = (UWIN_BITS > 28) ? (64'h1 << 28) + 64'h10_0000 : 64'h10_1000;
        longint FAR  = (UWIN_BITS > 28) ? (64'h1 << 28) + 64'h2000 : 64'h8_2000;     // < L11, < UT/8
        longint U9   = UT / 2, U10 = UT / 4, U11 = UT / 2 - L11, U12 = 3 * (UT / 4);
        logic [47:0] B9  = 48'h7f30_0000_0000, B11 = 48'h7f40_0000_0000;
        logic [47:0] R10 = {8'd2, 40'h0}, R12 = {8'd9, 40'h0}, X9 = 48'h7e90_0000_0000;
        logic [AXI_DATA_BITS-1:0] h, p;
        req_t r;
        int n;
        program_win(9, 0, 3, 0, B9, UT / 4, U9);
        program_win(10, 1, 5, 9, R10, UT / 8, U10);
        program_win(11, 0, 3, 0, B11, L11, U11);
        program_win(12, 1, 5, 0, R12, UT / 4, U12);
        program_export(9, 9, X9, UT / 4);
        csr_wr(184, 64'h105);     // read-ahead off
        ra_settle();

        // (a)
        uwr(U9 + 64'h100, 2);
        uwr(U9 + UT / 4 - 256, 4);
        uwr(U9 + FAR, 3);
        quiesce();
        exp_local("T60 (a) window 9 start", B9 + 48'h100, U9 + 64'h100, 2);
        exp_local("T60 (a) window 9 end", B9 + 48'(UT / 4 - 256), U9 + UT / 4 - 256, 4);
        exp_local("T60 (a) window 9 FAR in", B9 + 48'(FAR), U9 + FAR, 3);
        `CHECK(wr_ing.size() == 0 && h0_d.size() == 0 && n_d.size() == 0, "T60 (a): extra traffic")
        clear();

        // (b)
        uwr(U9 - 64, 1);
        uwr(U9, 1);
        uwr(U11 + FAR, 1);
        quiesce();
        exp_local("T60 (b) window 11 last line", B11 + 48'(L11 - 64), U9 - 64, 1);
        exp_local("T60 (b) window 9 first line", B9, U9, 1);
        exp_local("T60 (b) window 11 FAR in", B11 + 48'(FAR), U11 + FAR, 1);
        uwr(U10 - 64, 1);
        quiesce();
        `CHECK(wr_ing.size() == 0 && h0_d.size() == 0 && n_d.size() == 0, "T60 (b): a line below window 10 went out")
        clear();

        // (c)
        uwr(U10 + UT / 8 - 512, 8);
        uwr(U10 + FAR, 4);
        quiesce();
        exp_rdma("T60 (c) window 10 end", R10 + 48'(UT / 8 - 512), U10 + UT / 8 - 512, 8);
        exp_rdma("T60 (c) window 10 FAR in", R10 + 48'(FAR), U10 + FAR, 4);
        clear();
        uwr(U10 + FAR + 64'h40, 1, word(3));
        quiesce();
        p = pat(U10 + FAR + 64'h40);
        `CHECK(wr_ing.size() == 1, $sformatf("T60 (c) masked store: %0d requests", wr_ing.size()))
        if (wr_ing.size() != 0) begin
            r = wr_ing.pop_front();
            `CHECK(r.opcode == RC_RDMA_WRITE_ONLY && r.len == 128 && r.vaddr == {8'hFF, 40'd0}, "T60 (c) masked store: request")
            h = n_d.pop_front();
            `CHECK(h[63:0] == {28'd0, 28'd64, 8'd4} && h[127:64] == 64'(R10 + 48'(FAR + 64'h40)) && h[191:128] == word(3),
                   $sformatf("T60 (c) masked store: header %h ref %h mask %h", h[63:0], h[127:64], h[191:128]))
            h = n_d.pop_front();
            `CHECK(h[64*3 +: 64] == p[64*3 +: 64], "T60 (c) masked store: line")
        end
        clear();

        // (d) read-ahead off: one get per read
        uread(U12 + UT / 4 - 256, 3, 6, 1, 1);
        loop_gets("T60 (d) end", 1);
        chk_get("T60 (d) end", 0, R12 + 48'(UT / 4 - 256), 4);
        exp_read("T60 (d) end", UT / 4 - 256, 3, 6, 1, 1, 0, X9);
        uread(U12 + FAR, 1, 6, 1, 2);
        loop_gets("T60 (d) FAR in", 1);
        chk_get("T60 (d) FAR in", 0, R12 + 48'(FAR), 2);
        exp_read("T60 (d) FAR in", FAR, 1, 6, 1, 2, 0, X9);
        `CHECK(r_d.size() == 0, $sformatf("T60 (d): %0d extra R beats", r_d.size()))
        clear();

        // (d) read-ahead on: 8 consecutive 256 B reads from the page FAR is in
        csr_wr(184, 64'd5);
        ra_settle();
        for (int k = 0; k < 8; k++) uread(U12 + (FAR & ~64'hFFF) + 256 * k, 3, 6, 1, k);
        n = 0;
        do begin
            loop_gets("T60 (d) read-ahead", -1);
            foreach (lg_reqs[i])
                `CHECK(lg_reqs[i][127:64] - 64'(R12 + 48'(FAR & ~64'hFFF)) < 64'h40_0000,
                       $sformatf("T60 (d) read-ahead: a get from %h, outside the 4 MiB from %h", lg_reqs[i][127:64],
                                 R12 + 48'(FAR & ~64'hFFF)))
            n++;
        end while (last_gets != 0 && n < 20);
        for (int k = 0; k < 8; k++)
            exp_read($sformatf("T60 (d) read-ahead read %0d", k), (FAR & ~64'hFFF) + 256 * k, 3, 6, 1, k, 0, X9);
        `CHECK(r_d.size() == 0, $sformatf("T60 (d) read-ahead: %0d extra R beats", r_d.size()))
        ra_settle();
        do loop_gets("T60 (d) rest", -1); while (last_gets != 0);
        `CHECK(inst_dut.inst_loom_read.b_sent == '0 && inst_dut.inst_loom_read.n_old == '0,
               $sformatf("T60: blocks still out %h, old entries %0d", inst_dut.inst_loom_read.b_sent, inst_dut.inst_loom_read.n_old))
        clear();
        for (int i = 9; i <= 12; i++) begin csr_wr(0, 64'(i)); csr_wr(1, 64'd0); csr_wr(5, 64'd1); end
    end
    $display("%s T60 a %0d-bit uwin: windows high in it and longer than 2^28 B, writes, a masked store, reads (UWIN_BITS %0d)",
             (errors == e0) ? "ok  " : "FAIL", UWIN_BITS, UWIN_BITS);

    // --- T61 (owner 2026-12-10, a GPU through Loom, jigsaw DESIGN.md 8): a GPU's 4 KiB reads of host memory reach
    //     the U280's window as 256 B reads (an AMD root complex splits peer-to-peer reads, DESIGN.md 3), at most 32
    //     open (the bridge, DESIGN.md 5), and a GPU keeps several 4 KiB requests open, so the 256 B pieces of Q
    //     requests may arrive interleaved. 64 KiB (16 requests of 4 KiB, 256 reads) through window 7 over the timed
    //     wire (T58): the pieces of Q = 1 (one stream), 2, 4 and 8 open requests, round-robin over the open ones,
    //     with read-ahead off and on (as on hardware). Every byte is checked and no read fails; read-ahead must not
    //     make any order slower than without it (2% + 64 cycles); the copy times, gets and read-ahead counts are
    //     reported (T32/T33 cover whole 4 KiB bursts, which a switch below the root complex would deliver) ---
    e0 = errors;
    begin
        int     qs [4] = '{1, 2, 4, 8};
        longint tc [2][4];
        logic [63:0] y0 [16], y1 [16];
        csr_wr(66, 64'd0);
        wire_on = 1;
        for (int ra = 0; ra < 2; ra++) begin
            csr_wr(184, 64'd5 | (64'd16 << 24) | ((ra == 0) ? 64'h100 : 64'h0));   // RD_CTL[8]: read-ahead off
            for (int qi = 0; qi < 4; qi++) begin
                longint ord [$];
                longint off, t0, done0, inflight, g0;
                int     issued, q;
                q   = qs[qi];
                off = 64'h1_0000 * (qi + 4 * ra);                // fresh bytes for every run
                ord.delete();
                for (int g = 0; g < 16 / q; g++)
                    for (int p = 0; p < 16; p++)
                        for (int r = 0; r < q; r++) ord.push_back(off + 4096 * (g * q + r) + 256 * p);
                wire_drain();
                ra_settle();
                wire_drain();
                clear();
                for (int i = 0; i < 16; i++) csr_rd(192 + i, y0[i]);
                done0 = n_rlast; issued = 0; g0 = n_get; t0 = lc_cyc;
                while (issued < 256) begin
                    inflight = longint'(issued) - (n_rlast - done0);
                    while (inflight >= 32) begin
                        @(posedge aclk);
                        inflight = longint'(issued) - (n_rlast - done0);
                    end
                    uread(U7 + ord[issued], 3, 6, 1, issued % 64);
                    issued++;
                end
                while (n_rlast - done0 < 256) @(posedge aclk);
                tc[ra][qi] = lc_cyc - t0;
                for (int k = 0; k < 256; k++)
                    exp_read($sformatf("T61 read-ahead %0d, %0d open, read %0d", ra, q, k), ord[k], 3, 6, 1, k % 64, 0, X7);
                for (int i = 0; i < 16; i++) csr_rd(192 + i, y1[i]);
                `CHECK(y1[2] == y0[2] && y1[5] == y0[5], $sformatf("T61 read-ahead %0d, %0d open: %0d reads failed, %0d stray completions",
                                                                   ra, q, y1[2] - y0[2], y1[5] - y0[5]))
                $display("     T61 read-ahead %s, %0d request(s) open: 64 KiB in %5d cycles = %5.2f GB/s; gets %3d, from read-ahead %3d, streams started %0d, dropped by a read %0d",
                         ra ? "on " : "off", q, tc[ra][qi], 16384.0 / real'(tc[ra][qi]), n_get - g0, y1[7] - y0[7], y1[9] - y0[9], y1[10] - y0[10]);
                wire_drain();
                clear();
            end
        end
        for (int qi = 0; qi < 4; qi++)
            `CHECK(tc[1][qi] <= tc[0][qi] + tc[0][qi] / 50 + 64,
                   $sformatf("T61: %0d request(s) open: read-ahead on %0d cycles, off %0d", qs[qi], tc[1][qi], tc[0][qi]))
        wire_drain();
        wire_on = 0;
        csr_wr(66, 64'd16);
        csr_wr(184, 64'd5);
        ra_settle();
    end
    $display("%s T61 a GPU's reads: 4 KiB requests as 256 B pieces, 1-8 open and interleaved, every byte right, read-ahead never slower",
             (errors == e0) ? "ok  " : "FAIL");

    // --- T62 (HACC 2026-12-17, wrong read bits of a U55C image): loom_bytes' loads as the PCIe bridge presents them - one
    //     load at byte o of a line is a read from o to the line's end - at every byte, from random lines of random data,
    //     one by one; the far side (loom_rd) answers each. Every byte must be right ---
    e0 = errors;
    hrnd = 1;
    for (int q = 0; q < 16; q++) begin
        bp = q[0];
        for (int o = 0; o < 64; o++) begin
            longint off;
            off = 64 * longint'($urandom_range(0, 1023)) + o;
            uread(U3 + off, 0, 6, 1, o);
            loop_gets("T62", 1);
            `CHECK(lg_rd.size() == 1 && lg_rd[0].len == 64 - o, $sformatf("T62: a load at byte %0d: the far side's read", o))
            exp_read($sformatf("T62 round %0d, byte %0d", q, o), off, 0, 6, 1, o);
            clear();
        end
    end
    bp = 0;
    hrnd = 0;
    $display("%s T62 loads at every byte of random lines, random data: 16 x 64 loads right", (errors == e0) ? "ok  " : "FAIL");

    // --- T63 (HACC 2026-12-18, the hang of RCCL's "send both ways", gpu/README.md 3.8): a landing that misses the
    //     shell's TLB waits for the driver, and the driver's fix (its writes to the card's TLB and MMU registers) is a
    //     PCIe write to the card: it arrives only after the GPU's writes into the window that are ahead of it on the
    //     link. Scripted: 16 packets come in for export 7 while the next landing misses (pf_on); the GPU then writes
    //     128 pieces of 256 B into rdma window 2, 512 B apart (as RCCL's stores leave the GPU: one packet each); the fix arrives once the card has taken every one of those W beats. Wanted:
    //     the card keeps taking the window's writes while the landing waits, so the fix arrives, nothing drains, every
    //     rdma packet goes out and every landing lands. If nothing moves for 20,000 cycles, the circular wait is
    //     reported and DRAIN_CTL set as on HACC, so the case ends the way the hang did ---
    e0 = errors;
    begin
        int     ks [8] = '{70, 72, 73, 30, 101, 67, 207, 91};
        string  kn [8] = '{"70 cycles an rdma packet waited on sq_wr", "72 cycles a local request waited on sq_wr",
                           "73 cycles an rdma request waited on sq_wr", "30 cycles loom_rx refused a beat",
                           "101 cycles W waited: ingress queue full", "67 rdma packets unacked now",
                           "207 cycles drained", "91 rdma packets sent"};
        logic [63:0] k0 [8], k1 [8];
        longint wb0, wb_last, t_last, t_rel;
        bit     gpu_done, circle, sink_held;
        int     n_held;
        gpu_done = 0; circle = 0; t_rel = -1; sink_held = 0; n_held = 0;
        program_win(2, 1, 5, 9, B2, 64'h10_0000, U2);
        program_export(7, 7, X7, 64'h40_0000);
        csr_wr(66, 64'd16);
        csr_wr(208, 64'd0);                                   // DRAIN_CTL: never (first the wait itself)
        quiesce();
        clear();
        foreach (ks[i]) csr_rd(ks[i], k0[i]);
        @(negedge aclk);
        pf_on = 1;
        fork rx_bulk(7, 64'h1_0000, 16 * 4096); join_none
        repeat (2000) @(posedge aclk);
        $display("     T63 the next landing missed: %0d landings in the shell, its sq_wr register held: %0d", pf_n, pf_sink);
        wb0 = n_wb;
        fork
            begin                                             // the GPU's writes into the window
                for (int k = 0; k < 128; k++) uwr(U2 + 64'h200 * k, 4);
                gpu_done = 1;
            end
            begin                                             // the driver's fix, behind them on the link
                wait (gpu_done);
                repeat (200) @(posedge aclk);
                n_held = pf_n; sink_held = pf_sink;
                t_rel = lc_cyc;
                pf_release();
            end
        join_none
        wb_last = n_wb; t_last = lc_cyc;
        while (!gpu_done && lc_cyc - t_last < 20000) begin
            @(posedge aclk);
            if (n_wb != wb_last) begin wb_last = n_wb; t_last = lc_cyc; end
        end
        if (!gpu_done) begin
            circle = 1;
            foreach (ks[i]) csr_rd(ks[i], k1[i]);
            $display("     T63 CIRCULAR WAIT: nothing moved for 20000 cycles. Landings in the shell %0d, its sq_wr register held: %0d;",
                     pf_n, pf_sink);
            $display("         the card took %0d of the GPU's %0d W beats; loom_rx presents a landing: %0d; ingress has a packet: %0d",
                     n_wb - wb0, 128 * 4, inst_dut.rx_wr_valid, inst_dut.ing_wr_valid);
            foreach (ks[i]) $display("         %-44s +%0d", kn[i], k1[i] - k0[i]);
            `CHECK(0, "T63: the card stopped taking the window's writes while a landing waited for the driver (circular wait)")
            csr_wr(208, 64'd10000);                           // as on HACC: the ingress drains
        end
        wait (gpu_done && t_rel >= 0);
        quiesce();
        foreach (ks[i]) csr_rd(ks[i], k1[i]);
        $display("     T63 end: the fix arrived at cycle %0d, %0d landings were in the shell then (its sq_wr register held: %0d); counters since the start of the case:",
                 t_rel, n_held, sink_held);
        `CHECK(!sink_held, "T63: the shell's sq_wr register held a landing while the fix was on its way")
        foreach (ks[i]) $display("         %-44s +%0d", kn[i], k1[i] - k0[i]);
        `CHECK(k1[6] == k0[6], $sformatf("T63: the ingress drained (%0d cycles): the GPU's packets were dropped", k1[6] - k0[6]))
        `CHECK(wr_ing.size() == 128, $sformatf("T63: %0d of 128 rdma packets went out", wr_ing.size()))
        if (wr_ing.size() == 128)
            for (int k = 0; k < 128; k++) exp_rdma($sformatf("T63 packet %0d", k), B2 + 48'(64'h200 * k), U2 + 64'h200 * k, 4);
        exp_bulk("T63 landings", X7, 64'h1_0000, 16 * 4096, 7);
        clear();
    end
    $display("%s T63 a landing waits for the driver (TLB miss) while the GPU writes into the window: the card keeps taking the writes",
             (errors == e0) ? "ok  " : "FAIL");

    if (errors == 0) $display("TB PASS (tb_loom_switch_top)");
    else             $display("TB FAIL (tb_loom_switch_top): %0d errors", errors);
    $finish;
end

initial begin
    #10ms;
    $display("TB FAIL (tb_loom_switch_top): timeout");
    $display("  ingress: ostate %0d pq_empty %0d pk_open %0d get v %0d bok %0d (acc %0d taken %0d snap %0d arm %0d) rdt v %0d bok %0d",
             inst_dut.inst_loom_ingress.ostate, inst_dut.inst_loom_ingress.pq_empty, inst_dut.inst_loom_ingress.pk_open,
             inst_dut.get_valid, inst_dut.inst_loom_ingress.g_bok, inst_dut.inst_loom_ingress.w_acc,
             inst_dut.inst_loom_ingress.w_tk, inst_dut.inst_loom_ingress.g_snap, inst_dut.inst_loom_ingress.g_arm,
             inst_dut.rdt_valid, inst_dut.inst_loom_ingress.r_bok);
    $display("  loom_rx: dstate %0d rel %0d..%0d h_post %0d h_done %0d; loom_rd st %0d; loom_read ast %0d busy %0d",
             inst_dut.inst_loom_rx.dstate, inst_dut.inst_loom_rx.rel_rp, inst_dut.inst_loom_rx.rel_wp,
             inst_dut.inst_loom_rx.h_post, inst_dut.inst_loom_rx.h_done, inst_dut.inst_loom_rd.st,
             inst_dut.inst_loom_read.ast, inst_dut.inst_loom_read.busy);
    $display("  rel head: job %0d tgt %0d slot %0d err %0d; rel_ok %0d job_ready %0d",
             inst_dut.inst_loom_rx.rel_head.job, inst_dut.inst_loom_rx.rel_head.tgt, inst_dut.inst_loom_rx.rel_head.slot,
             inst_dut.inst_loom_rx.rel_head.err, inst_dut.inst_loom_rx.rel_ok, inst_dut.job_ready);
    $display("  wire: on %0d wq %0d/%0d busy %0d net_req %0d n_d %0d n_get %0d n_rlast %0d; loom_read rp %0d wp %0d s_act %0d pf_v %0d o_v %0d",
             wire_on, wq0.size(), wq1.size(), w_busy, net_req.size(), n_d.size(), n_get, n_rlast,
             inst_dut.inst_loom_read.rp, inst_dut.inst_loom_read.wp, inst_dut.inst_loom_read.s_act,
             inst_dut.inst_loom_read.pf_v, inst_dut.inst_loom_read.o_v);
    if (net_req.size() != 0) $display("  net_req[0] rd %0d beats %0d len %0d va %h", net_req[0].rd, net_req[0].beats, net_req[0].len, net_req[0].va);
    $finish;
end

endmodule
