import lynxTypes::*;

/**
 * loom_ingress
 *
 * AXI4 write slave on the ingress window (uwin), Loom's one data path. A
 * producer - the V80 copy engine peer-to-peer over PCIe, or the host CPU
 * through a write-combining mapping - writes to an address, and the address
 * names the destination: the table's uwin ranges map it to a binding and an
 * offset in it. Loom turns the write stream into packets and stores:
 *
 *   packet, local: sq_wr {LOCAL_WRITE, LOCAL_STRM, dest HOST_DEST, pid,
 *          base+off, len} + the payload beats on the m_host stream
 *          (LOCAL_STRM is STRM_HOST on the U280; the V80 lands in its card
 *          memory with STRM_CARD)
 *   packet, rdma: one self-describing RDMA write: sq_wr {RC_RDMA_WRITE_ONLY,
 *          RAW, STRM_RDMA, dest NET_DEST, pid = QP owner, vaddr = base+off,
 *          len} + the payload beats, nothing else. For an rdma binding,
 *          base is a REMOTE REFERENCE, not a VA: {export index [47:40],
 *          offset [39:0]} into the far host's export table, so the RETH of
 *          every packet says where that packet lands. The far loom_rx needs
 *          no header, no message and no end-of-transfer: it lands each
 *          packet on its own, the moment the stack announces it.
 *   masked write, local: one sq_wr {LOCAL_WRITE} + one beat per run of
 *          consecutive bytes in the line's strobes (loom_mask_run), lowest
 *          first: vaddr = base+off + the run's first byte, len = its bytes,
 *          the bytes from lane 0, tkeep = len
 *   masked write, rdma: a 128 B message, RETH = {INLINE_EXP, 0}: a header
 *          beat {lane0 = op WRITE_MASKED, len 64; lane1 = base+off (the
 *          remote reference of the line); lane2 = the 64-bit byte mask}, then
 *          the line; loom_rx writes exactly the masked bytes
 *   get request (a read of an rdma window, from loom_read on s_get): one
 *          64 B message, RETH = {INLINE_EXP, 0}: {lane0 = op GET_REQ, len 8;
 *          lane1 = the far reference to read from (any byte); lane2 the
 *          request word {bytes [63:48], return reference [47:0]}}. The far
 *          loom_rx/loom_rd read exactly those bytes and write the lines
 *          they fall in back to the return reference (a read slot of THIS
 *          switch).
 *
 * PACKETS. Full beats (all 64 strobes) that continue the same binding at the
 * next offset are gathered into one packet, up to PMTU (64 beats) on either
 * route. A packet closes when it is full, when the next beat does not
 * continue it (another window or offset, or a store), or when no beat has
 * been presented for FLUSH_CYCLES and the packet could leave at once (the
 * output idle, nothing queued, room in the ack window) - write combining, as
 * a CPU's WC buffer does; it decides only how a tail is packed, never where
 * anything lands.
 * The request states the length, so a packet is stored before it is
 * forwarded; the data FIFO holds several, so the next one gathers while the
 * last one leaves.
 *
 * MASKED WRITES. A beat that is not full is one masked write: exactly the
 * bytes its strobes name, whatever their number and alignment (a 4 B
 * register write, an MSI message, the first and last line of an unaligned
 * DMA; jigsaw/DESIGN.md 3.1). It closes an open packet first, then
 * is queued with its line in the data FIFO, in one cycle. A beat with no
 * strobes is nothing. A CPU write-combining buffer that fills a whole line
 * hands over a full beat, which joins packets like bulk.
 *
 * ORDER (jigsaw/DESIGN.md 3.2). One queue - the switch's transmit
 * sequencer - for packets, masked writes, get requests and the get
 * responder's turns: they leave in the order the switch took them from
 * PCIe, across bindings, so a flag written after data stays behind it. A
 * get request (from loom_read) and a turn of loom_rd (the answer to a get,
 * its read data in) join the queue only once every W beat the bus handed
 * over before they were presented has been taken by the burst stage (W
 * before its AW included), in a cycle when the write path queues nothing,
 * and after the packet being gathered (closed first if no beat is
 * presented, else when it fills or is cut). So a read never passes a write
 * taken before it, and the answer to a read never passes the device's
 * writes taken before its data (PCIe: a read request and a completion do
 * not pass posted writes; writes may pass them, so later writes may still
 * go first). When the queue reaches a turn, rd_turn hands sq_wr and the
 * payload stream to loom_rd until it has sent that answer (rd_done).
 *
 * CONTRACT. Bursts are INCR bursts of full-width beats (awsize is not
 * looked at). The address is rounded down to 64 B and the strobes say which
 * bytes are written, so a write that starts inside a line - a CPU's 32 B
 * half-line flush at line+32, a lone 8 B store at its own address - is a
 * partial first beat, i.e. stores. Window starts and lengths are 64 B
 * multiples. A burst with no window, or whose lines end past the window's
 * length, is accepted, discarded and counted (cnt_drop). B is answered once
 * the burst's last beat is taken. W may come before its AW. The read
 * channels are loom_read's.
 *
 * LOOKUP. AW goes through three register stages (the table's two, then the
 * offset and bounds), each advancing whenever the next has room, and the
 * burst stage takes it with the previous burst's last beat: a burst's first
 * beat can be taken four cycles after its AW. The bus hands W beats to an
 * 8-beat buffer whenever it has room, before or after their AW, and the
 * burst stage takes them from its head, so a burst is looked up while the
 * beats ahead of it are taken. Bursts follow each other with no gap, one
 * beat a cycle (one burst a cycle for 1-beat bursts), as long as each AW
 * comes no more than three cycles after its burst's first beat; later, the
 * buffer fills and the bus waits.
 *
 * WINDOW. rdma packets and stores are posted only while win_ok (the ack
 * window); rdma_post pulses on each so the window can count them.
 *
 * DRAIN (2026-10-29). Without a way out, a RoCE stack that stops (it never
 * recovers from a lost packet: no acks, so win_ok stays low; or sq_wr / the
 * payload stream refused for good) holds the next rdma packet here, the data
 * FIFO and the W buffer fill and wready stays low, i.e. the producer's posted
 * PCIe writes to the uwin are never taken: the host's stores (or DMA writes)
 * stall and the host has been reset with them (3 ranks at window 32, 10-28).
 * So once the rdma route has been stuck for drain_cycles in a row, the
 * ingress drains: every rdma packet, store and get from then on is taken
 * from its queue and dropped (its payload beats consumed, nothing to sq_wr or
 * the stack), win_drain stays high until the next reset and cnt_drain counts
 * the dropped messages; local packets go on as before. A drained switch has
 * lost data and must be set up again. drain_cycles (CSR DRAIN_CTL, reset 10 ms
 * at 250 MHz; 0 = never drain) must be above any wait of a working stack
 * (window waits are round trips of microseconds; a far landing stalled on a
 * driver TLB miss took 5.7 ms) and below the host's PCIe completion timeout,
 * which a read queued behind the held writes would hit (amy, rose: 65-210 ms;
 * clara: the default 50 us - 50 ms). A
 * packet already being sent when the stack stops loses tvalid mid-packet
 * (the stack takes nothing more anyway). Not covered: a dropped get leaves
 * its read slot waiting in loom_read (CPU loads of the window would then
 * hit PCIe completion timeouts; loom_read needs its own timeout for that).
 */
module loom_ingress #(
    parameter integer UWIN_BITS    = 27,
    // cnt_dbg bits: 0/1 host/net output valid and not ready; 2 sending a
    // packet with the data FIFO empty; 3-7 a beat at the W buffer's head and
    // not taken, by reason: 3 no burst looked up yet, 4 the B slot busy, 5
    // data FIFO full, 6 queue full, 7 a partial beat closing the open
    // packet first (the bus waits only while the buffer is full); 8/9 a
    // burst dropped for no window / past the window's end; 10-12 bursts of
    // 1, 2-4, more than 4 beats; 13 a burst whose address is not 64 B-aligned
    parameter integer N_DBG        = 14,
    parameter integer HOST_DEST    = 0,
    parameter logic [STRM_BITS-1:0] LOCAL_STRM = STRM_HOST,
    parameter integer NET_DEST     = 0,
    parameter integer FLUSH_CYCLES = 16,
    parameter integer FIFO_BEATS   = 256
) (
    input  logic                        aclk,
    input  logic                        aresetn,

    AXI4.s                              axi_udata,

    // Table lookup by uwin address (loom_table ua_* port, two stages)
    output logic                        ua_ce1,
    output logic                        ua_ce2,
    output logic [UWIN_BITS-1:0]        ua_addr,
    input  logic                        ua_hit,
    input  logic                        ua_route,
    input  logic [PID_BITS-1:0]         ua_pid,
    input  logic [PID_BITS-1:0]         ua_dst_pid,
    input  logic [VADDR_BITS-1:0]       ua_base,
    input  logic [UWIN_BITS-1:0]        ua_ustart,
    input  logic [UWIN_BITS+1:0]        ua_end,
    input  logic [3:0]                  ua_idx,

    // Get requests (from loom_read): pid = the QP owner, ref = the far
    // reference to read, word = the request word
    input  logic                        s_get_valid,
    output logic                        s_get_ready,
    input  logic [PID_BITS-1:0]         s_get_pid,
    input  logic [VADDR_BITS-1:0]       s_get_ref,
    input  logic [63:0]                 s_get_word,

    // The get responder's turns (loom_rd): asked for with its read data in,
    // queued like a get; rd_turn is held from the queue's head until rd_done
    input  logic                        s_rdt_valid,
    output logic                        s_rdt_ready,
    output logic                        rd_turn,
    input  logic                        rd_done,
    input  logic                        rd_netwait,     // loom_rd has something for the stack that is not taken

    // sq_wr (shared with loom_rx in vfpga_top)
    output req_t                        wr_req,
    output logic                        wr_valid,
    input  logic                        wr_ready,

    // Ack window
    input  logic                        win_ok,
    output logic                        rdma_post,
    output logic                        win_drain,      // the rdma route drains (see DRAIN), until reset
    input  logic [31:0]                 drain_cycles,   // stuck this many cycles -> drain (0 = never)
    input  logic [15:0]                 rd_quiet,       // ORD_CTL: a turn also waits for this many quiet bus cycles (0 = off)
    output logic                        cnt_rd_busy,    // a turn queued while the bus still presented AW or W
    output logic                        cnt_rd_qwait,   // a cycle a turn waited only for the quiet bus

    // Local payload out (axis_host_send[HOST_DEST])
    output logic [AXI_DATA_BITS-1:0]    m_host_tdata,
    output logic [AXI_DATA_BITS/8-1:0]  m_host_tkeep,
    output logic                        m_host_tvalid,
    input  logic                        m_host_tready,
    output logic                        m_host_tlast,

    // RDMA message out (axis_rreq_send[NET_DEST])
    output logic [AXI_DATA_BITS-1:0]    m_net_tdata,
    output logic [AXI_DATA_BITS/8-1:0]  m_net_tkeep,
    output logic                        m_net_tvalid,
    input  logic                        m_net_tready,
    output logic                        m_net_tlast,

    // Counter pulses
    output logic                        cnt_burst,      // a burst accepted
    output logic                        cnt_drop,       // a burst discarded
    output logic                        cnt_pkt_local,  // a local packet sent (last beat)
    output logic                        cnt_pkt_rdma,   // an rdma packet sent (last beat)
    output logic                        cnt_store,      // a masked write sent
    output logic                        cnt_store_drop, // 0: no byte is dropped (was: a beat with a partial 8 B word)
    output logic                        cnt_flush,      // a packet closed by the idle timer
    output logic                        cnt_win_wait,   // an rdma request waited on the window
    output logic                        cnt_req_wait,   // an rdma request waited on wr_ready
    output logic                        cnt_rdma_full,  // a full (PMTU) rdma packet queued
    output logic                        cnt_rdma_flush, // a partial rdma packet closed by the idle timer
    output logic                        cnt_rdma_cut,   // a partial rdma packet closed by a non-continuing write
    output logic                        cnt_get,        // a get request sent
    output logic                        cnt_drain,      // an rdma packet, store or get dropped while draining
    output logic [N_DBG-1:0]            cnt_dbg         // debug pulses, listed at N_DBG
);

localparam [7:0] MSG_OP_GET_REQ      = 8'd3;   // keep in sync with loom_rx.sv / loom_rd.sv
localparam [7:0] MSG_OP_WRITE_MASKED = 8'd4;
localparam [7:0] INLINE_EXP          = 8'hFF;  // RETH export index of an inline message
localparam integer PKT_BEATS  = PMTU_BYTES / 64;
localparam integer BEAT_W     = $clog2(PKT_BEATS + 1);

// ---------------------------------------------------------------------------
// AW lookup: s1 takes the address (the table compares it), s2 has the table's
// pick, s3 the offset and the bounds. Each stage advances when the next has
// room; the burst stage takes s3 (aw_take).
// ---------------------------------------------------------------------------
logic                   aw_take;          // the burst stage takes s3

logic                   s1_v, s2_v, s3_v;
logic [UWIN_BITS-1:0]   s1_addr, s2_addr;
logic [UWIN_BITS:0]     s1_aend, s2_aend; // end of the burst's lines
logic [7:0]             s1_len, s2_len, s3_len;
logic [AXI_ID_BITS-1:0] s1_id, s2_id, s3_id;
logic                   s1_mis, s2_mis, s3_mis;
logic                   s3_hit, s3_ok, s3_route;
logic [3:0]             s3_idx;
logic [PID_BITS-1:0]    s3_pid, s3_dst_pid;
logic [VADDR_BITS-1:0]  s3_base;
logic [UWIN_BITS-1:0]   s3_off;            // offset in the window (a window may span the uwin)

wire s3_en = !s3_v || aw_take;
wire s2_en = !s2_v || s3_en;
wire s1_en = !s1_v || s2_en;

assign axi_udata.awready = s1_en;
wire aw_hs = axi_udata.awvalid && s1_en;
wire [UWIN_BITS-1:0] aw_line = {axi_udata.awaddr[UWIN_BITS-1:6], 6'b0};

assign ua_ce1  = s1_en;
assign ua_ce2  = s2_en;
assign ua_addr = aw_line;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        s1_v <= 1'b0;
        s2_v <= 1'b0;
        s3_v <= 1'b0;
    end else begin
        if (s1_en) s1_v <= aw_hs;
        if (s2_en) s2_v <= s1_v;
        if (s3_en) s3_v <= s2_v;
    end
end

always_ff @(posedge aclk) begin
    if (s1_en) begin
        s1_addr <= aw_line;
        s1_aend <= {1'b0, aw_line} + {{(UWIN_BITS-14){1'b0}}, axi_udata.awlen, 6'b0} + (UWIN_BITS+1)'(64);
        s1_len  <= axi_udata.awlen;
        s1_id   <= axi_udata.awid;
        s1_mis  <= axi_udata.awaddr[5:0] != 6'b0;
    end
    if (s2_en) begin
        s2_addr <= s1_addr;
        s2_aend <= s1_aend;
        s2_len  <= s1_len;
        s2_id   <= s1_id;
        s2_mis  <= s1_mis;
    end
    if (s3_en) begin
        s3_hit     <= ua_hit;
        s3_ok      <= ua_hit && ((UWIN_BITS+2)'(s2_aend) <= ua_end);
        s3_idx     <= ua_idx;
        s3_route   <= ua_route;
        s3_pid     <= ua_pid;
        s3_dst_pid <= ua_dst_pid;
        s3_base    <= ua_base;
        s3_off     <= s2_addr - ua_ustart;
        s3_len     <= s2_len;
        s3_id      <= s2_id;
        s3_mis     <= s2_mis;
    end
end

// ---------------------------------------------------------------------------
// W buffer: the bus hands a beat over whenever there is room, looked up or
// not, and the burst stage takes beats from the head, with its strobes and
// whether they are all set or none (worked out on the way in: the 64-input
// AND stays off the path into the data FIFO's write enable).
// ---------------------------------------------------------------------------
localparam integer WB_DEPTH = 8;

typedef struct packed {
    logic                       last;
    logic                       full;     // every strobe set
    logic                       none;     // no strobe set
    logic [AXI_DATA_BITS/8-1:0] strb;
    logic [AXI_DATA_BITS-1:0]   data;
} wbeat_t;

wbeat_t wb_mem [WB_DEPTH];
wbeat_t wb_in, wb;                        // the beat on the bus; the head
logic [$clog2(WB_DEPTH):0] wb_wp, wb_rp;
wire  wb_full = (wb_wp - wb_rp) == ($clog2(WB_DEPTH)+1)'(WB_DEPTH);
wire  w_v     = (wb_wp != wb_rp);         // a beat at the head
logic w_hs;                               // the burst stage takes it

always_comb begin
    wb_in.last = axi_udata.wlast;
    wb_in.data = axi_udata.wdata;
    wb_in.strb = axi_udata.wstrb;
    wb_in.full = &axi_udata.wstrb;
    wb_in.none = (axi_udata.wstrb == '0);
end

assign axi_udata.wready = !wb_full;
assign wb = wb_mem[wb_rp[$clog2(WB_DEPTH)-1:0]];

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        wb_wp <= '0;
        wb_rp <= '0;
    end else begin
        if (axi_udata.wvalid && !wb_full) begin
            wb_mem[wb_wp[$clog2(WB_DEPTH)-1:0]] <= wb_in;
            wb_wp <= wb_wp + 1'b1;
        end
        if (w_hs) wb_rp <= wb_rp + 1'b1;
    end
end

// ---------------------------------------------------------------------------
// Burst stage: the burst whose beats are being taken
// ---------------------------------------------------------------------------
logic                  b_act;             // a burst is loaded
logic                  b_ok;              // its beats are taken, not discarded
logic [3:0]            b_idx;
logic                  b_route;
logic [PID_BITS-1:0]   b_pid, b_dst_pid;
logic [VADDR_BITS-1:0] b_base;
logic [UWIN_BITS-1:0]  b_off;             // binding offset of the next beat
logic [AXI_ID_BITS-1:0] b_id;

// B: one response register
logic   bq_valid;
logic [AXI_ID_BITS-1:0] bq_id;

// Queue and data FIFO room
logic   pq_full;
logic   df_ready;
logic   pk_open;

wire w_in   = w_v && b_act;
wire b_room = !wb.last || !bq_valid || axi_udata.bready;

// The beat presented (the head): full (a packet's), partial (a masked
// write), or empty (nothing)
wire        w_full = wb.full;
wire        w_none = wb.none;
wire part       = w_in && b_ok && !w_full;
// A partial beat first closes an open packet (so it cannot pass it), then is
// queued with its line in the data FIFO (in the cycle it is taken: b_room);
// an empty one is taken at once
wire part_close = part && !w_none && pk_open;
wire part_push  = part && !w_none && !pk_open && !pq_full && df_ready && b_room;
wire part_take  = part && (w_none || part_push);

wire full_ok    = df_ready && !pq_full;

wire w_take  = b_act && b_room && (!b_ok || (w_full ? full_ok : part_take));
assign w_hs  = w_v && w_take;
wire w_end   = w_hs && wb.last;

assign aw_take = s3_v && (!b_act || w_end);

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        b_act <= 1'b0;
        b_ok  <= 1'b0;
    end else begin
        if (aw_take) begin
            b_act     <= 1'b1;
            b_ok      <= s3_ok;
            b_idx     <= s3_idx;
            b_route   <= s3_route;
            b_pid     <= s3_pid;
            b_dst_pid <= s3_dst_pid;
            b_base    <= s3_base;
            b_off     <= s3_off;
            b_id      <= s3_id;
        end else if (w_end) begin
            b_act <= 1'b0;
        end
        if (w_hs && !w_end) b_off <= b_off + UWIN_BITS'(64);
    end
end

assign cnt_burst      = aw_take && s3_ok;
assign cnt_drop       = aw_take && !s3_ok;
assign cnt_store_drop = 1'b0;

always_ff @(posedge aclk) begin
    if (!aresetn) bq_valid <= 1'b0;
    else if (w_end) begin
        bq_valid <= 1'b1;
        bq_id    <= b_id;
    end else if (axi_udata.bready) bq_valid <= 1'b0;
end
assign axi_udata.bvalid = bq_valid;
assign axi_udata.bid    = bq_id;
assign axi_udata.bresp  = 2'b00;

// ---------------------------------------------------------------------------
// Packet gathering
// ---------------------------------------------------------------------------
logic [3:0]            pk_idx;
logic                  pk_route;
logic [PID_BITS-1:0]   pk_pid, pk_dst_pid;
logic [VADDR_BITS-1:0] pk_va;             // base + offset of the first beat
logic [UWIN_BITS-1:0]  pk_next;           // binding offset the next beat must have
logic [BEAT_W-1:0]     pk_beats;
logic [$clog2(FLUSH_CYCLES+1)-1:0] idle;

wire good_beat = w_hs && b_ok && w_full;
wire df_push   = w_hs && b_ok && !w_none;    // a packet's beat or a masked write's line
wire cont      = pk_open && (pk_idx == b_idx) && (pk_next == b_off);
wire [BEAT_W-1:0] cap_cur = BEAT_W'(PKT_BEATS);
// The idle timer closes a partial packet only when it can leave at once:
// nothing queued or being sent ahead of it and, on the rdma route, room in
// the ack window. Closing it earlier gets nothing on the wire sooner, it
// only splits the run. Under backpressure that split fed itself: the
// producer, held by the window, resumed with pauses past the timer; each
// pause closed a short packet; short packets filled the packet-counted
// window with less data, which held the producer again. 16 MiB copies went
// out as ~11k packets instead of 4096, at ~4 GB/s instead of ~11.
logic send_idle;
wire flush     = pk_open && !w_in && send_idle && (idle >= FLUSH_CYCLES - 1);

// Queue entries: a packet (its beats are in the data FIFO), a masked write
// (store; data = the byte mask, its line in the data FIFO), a get request or
// a turn of loom_rd
typedef struct packed {
    logic                  rd;                // loom_rd's turn
    logic                  store;
    logic                  get;               // a get request (store set too; data = the request word)
    logic                  route;
    logic [PID_BITS-1:0]   pid;
    logic [PID_BITS-1:0]   dst_pid;
    logic [VADDR_BITS-1:0] va;
    logic [BEAT_W-1:0]     beats;
    logic [63:0]           data;
} pkt_t;

// At most one entry is queued per cycle: the open packet when a full beat
// does not continue it, when a beat fills it, when a partial beat arrives, or
// on the idle timer (only in cycles with no beat); or one masked write. In a cycle
// the write path queues nothing, a waiting get request (then a waiting turn)
// whose W beats are all taken closes the open packet (if no beat is
// presented) or, with none open, queues itself.
logic pq_push, g_close, g_push, r_close, r_push;
pkt_t pq_in;

// W beats handed over by the bus, and taken by the burst stage; a get's and
// a turn's: those handed over before it was presented
logic [31:0] w_acc, w_tk, g_snap, r_snap;
logic        g_arm, r_arm;
wire  [31:0] g_bar = g_arm ? g_snap : w_acc;
wire  [31:0] r_bar = r_arm ? r_snap : w_acc;
wire         g_bok = ($signed(w_tk - g_bar) >= 0);
wire         r_bok = ($signed(w_tk - r_bar) >= 0);

// ORD_CTL (jigsaw/DESIGN.md U4): writes the bus has not handed over yet are invisible to the barrier above.
// A PCIe core can hold a device's posted writes behind this switch's backpressure while the device's read completion
// (loom_rd's data) arrives on another path, so with rd_quiet != 0 a turn also waits until the bus has presented
// neither AW nor W for rd_quiet cycles in a row, or until QCAP beats arrived after the turn was presented.
localparam integer QCAP = 2048;
logic [15:0] q_run;
logic        r_quiet;
wire         bus_idle = !axi_udata.awvalid && !axi_udata.wvalid;
wire         r_qok    = (rd_quiet == 16'd0) || r_quiet;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        q_run   <= '0;
        r_quiet <= 1'b0;
    end else begin
        q_run <= bus_idle ? ((q_run == 16'hFFFF) ? q_run : q_run + 16'd1) : 16'd0;
        if (r_push) r_quiet <= 1'b0;
        else if (r_arm && ((q_run >= rd_quiet) || ($signed(w_acc - r_snap - 32'(QCAP)) >= 0))) r_quiet <= 1'b1;
    end
end

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        w_acc <= '0;
        w_tk  <= '0;
        g_arm <= 1'b0;
        r_arm <= 1'b0;
    end else begin
        w_acc <= w_acc + 32'(axi_udata.wvalid && axi_udata.wready);
        w_tk  <= w_tk + 32'(w_hs);
        if (s_get_valid && !g_arm) begin g_arm <= 1'b1; g_snap <= w_acc; end
        if (g_push) g_arm <= 1'b0;
        if (s_rdt_valid && !r_arm) begin r_arm <= 1'b1; r_snap <= w_acc; end
        if (r_push) r_arm <= 1'b0;
    end
end

always_comb begin
    pq_push = 1'b0;
    pq_in   = '{rd: 1'b0, store: 1'b0, get: 1'b0, route: pk_route, pid: pk_pid, dst_pid: pk_dst_pid,
                va: pk_va, beats: pk_beats, data: 64'd0};
    if (good_beat) begin
        if (pk_open && !cont) begin
            pq_push = 1'b1;                           // close the open one
        end else if (cont && (pk_beats + 1'b1 == cap_cur)) begin
            pq_push     = 1'b1;                       // this beat fills it
            pq_in.beats = pk_beats + 1'b1;
        end
    end else if (part_close) begin
        pq_push = !pq_full;
    end else if (part_push) begin
        pq_push = 1'b1;
        pq_in   = '{rd: 1'b0, store: 1'b1, get: 1'b0, route: b_route, pid: b_pid, dst_pid: b_dst_pid,
                    va: b_base + VADDR_BITS'(b_off), beats: BEAT_W'(1), data: wb.strb};
    end else if (flush) begin
        pq_push = 1'b1;
    end
    g_close = s_get_valid && g_bok && !pq_push && !pq_full && pk_open && !w_in;
    g_push  = s_get_valid && g_bok && !pq_push && !pq_full && !pk_open;
    if (g_close) pq_push = 1'b1;
    if (g_push) begin
        pq_push = 1'b1;
        pq_in   = '{rd: 1'b0, store: 1'b1, get: 1'b1, route: 1'b1, pid: s_get_pid, dst_pid: '0,
                    va: s_get_ref, beats: '0, data: s_get_word};
    end
    r_close = s_rdt_valid && r_bok && r_qok && !pq_push && !pq_full && pk_open && !w_in;
    r_push  = s_rdt_valid && r_bok && r_qok && !pq_push && !pq_full && !pk_open;
    if (r_close) pq_push = 1'b1;
    if (r_push) begin
        pq_push = 1'b1;
        pq_in   = '{rd: 1'b1, store: 1'b0, get: 1'b0, route: 1'b1, pid: '0, dst_pid: '0,
                    va: '0, beats: '0, data: 64'd0};
    end
end
assign s_get_ready = g_push;
assign s_rdt_ready = r_push;
assign cnt_rd_busy  = r_push && !bus_idle;
assign cnt_rd_qwait = s_rdt_valid && r_bok && !r_qok;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        pk_open <= 1'b0;
        idle    <= '0;
    end else begin
        if (w_in || !pk_open)              idle <= '0;
        else if (idle != FLUSH_CYCLES - 1) idle <= idle + 1'b1;
        if (good_beat) begin
            if (cont) begin
                pk_beats <= pk_beats + 1'b1;
                pk_next  <= pk_next + UWIN_BITS'(64);
                if (pk_beats + 1'b1 == cap_cur) pk_open <= 1'b0;
            end else begin
                pk_open    <= 1'b1;
                pk_idx     <= b_idx;
                pk_route   <= b_route;
                pk_pid     <= b_pid;
                pk_dst_pid <= b_dst_pid;
                pk_va      <= b_base + VADDR_BITS'(b_off);
                pk_next    <= b_off + UWIN_BITS'(64);
                pk_beats   <= BEAT_W'(1);
            end
        end else if ((part_close && !pq_full) || flush || g_close || r_close) begin
            pk_open <= 1'b0;
        end
    end
end

assign cnt_flush      = flush;
assign cnt_rdma_full  = pq_push && !pq_in.store && pq_in.route && (pq_in.beats == BEAT_W'(PKT_BEATS));
assign cnt_rdma_flush = flush && pk_route;
assign cnt_rdma_cut   = pq_push && !pq_in.store && pq_in.route && (pq_in.beats != BEAT_W'(PKT_BEATS)) && !flush;

// ---------------------------------------------------------------------------
// Queue: closed packets, masked writes and get requests waiting to be sent
// ---------------------------------------------------------------------------
localparam integer PQ_DEPTH = 8;

pkt_t pq_mem [PQ_DEPTH];
logic [$clog2(PQ_DEPTH):0] pq_wp, pq_rp;
wire  pq_empty = (pq_wp == pq_rp);
assign pq_full = (pq_wp - pq_rp) == ($clog2(PQ_DEPTH)+1)'(PQ_DEPTH);
logic pq_pop;
pkt_t pq_head;
assign pq_head = pq_mem[pq_rp[$clog2(PQ_DEPTH)-1:0]];

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        pq_wp <= '0;
        pq_rp <= '0;
    end else begin
        if (pq_push) begin
            pq_mem[pq_wp[$clog2(PQ_DEPTH)-1:0]] <= pq_in;
            pq_wp <= pq_wp + 1'b1;
        end
        if (pq_pop) pq_rp <= pq_rp + 1'b1;
    end
end

// ---------------------------------------------------------------------------
// Data FIFO: payload beats of open and closed packets and masked writes'
// lines, in arrival order
// ---------------------------------------------------------------------------
logic [AXI_DATA_BITS-1:0] df_tdata;
logic df_tvalid, df_tready;

xpm_fifo_axis #(
    .CLOCKING_MODE("common_clock"),
    .FIFO_MEMORY_TYPE("block"),
    .PACKET_FIFO("false"),
    .FIFO_DEPTH(FIFO_BEATS),
    .TDATA_WIDTH(AXI_DATA_BITS),
    .USE_ADV_FEATURES("0000")
) inst_data_fifo (
    .s_aresetn(aresetn), .s_aclk(aclk), .m_aclk(aclk),
    .s_axis_tvalid(df_push), .s_axis_tready(df_ready),
    .s_axis_tdata(wb.data), .s_axis_tstrb('0), .s_axis_tkeep('1),
    .s_axis_tlast(1'b0), .s_axis_tid('0), .s_axis_tdest('0), .s_axis_tuser('0),
    .m_axis_tvalid(df_tvalid), .m_axis_tready(df_tready),
    .m_axis_tdata(df_tdata), .m_axis_tstrb(), .m_axis_tkeep(),
    .m_axis_tlast(), .m_axis_tid(), .m_axis_tdest(), .m_axis_tuser(),
    .prog_full_axis(), .wr_data_count_axis(), .almost_full_axis(),
    .prog_empty_axis(), .rd_data_count_axis(), .almost_empty_axis(),
    .injectsbiterr_axis(1'b0), .injectdbiterr_axis(1'b0),
    .sbiterr_axis(), .dbiterr_axis()
);

// ---------------------------------------------------------------------------
// Send: request, then the rdma header (a get's whole message; a masked
// write's line follows), then the payload. A local masked write: a request
// and a beat per run (O_RCALC: the run into registers, O_RUN, O_RBEAT), its line popped with the last run.
// loom_rd's turn: O_RD until it is done (or the route drains).
// ---------------------------------------------------------------------------
typedef enum logic [2:0] { O_IDLE, O_REQ, O_HDR, O_DATA, O_RUN, O_RBEAT, O_RD, O_RCALC } ostate_t;
ostate_t ostate;
pkt_t    o;
logic [BEAT_W-1:0] o_left;
logic    drain;                       // see DRAIN; set below
logic [63:0] o_mask;                  // a local masked write: its bytes not yet written
logic    o_first;                     // ... none written yet
logic [5:0]  r_start, run_start;      // the run being written; the next run of o_mask
logic [6:0]  r_len, run_len;
logic [63:0] run_rest, r_rest;        // ... the bytes after it
logic        r_lastrun;               // ... and it is the last run (timing: the run search only feeds registers, O_RCALC)

loom_mask_run inst_run (.mask(o_mask), .start(run_start), .len(run_len), .rest(run_rest));

assign pq_pop = (ostate == O_IDLE) && !pq_empty;
assign send_idle = (ostate == O_IDLE) && pq_empty && (!pk_route || win_ok || drain);
wire   o_last = (o_left == BEAT_W'(1));
wire   o_rdy  = o.route ? m_net_tready : m_host_tready;
wire   o_drop = drain && o.route;     // this rdma message is dropped, not sent
wire   o_beat = (ostate == O_DATA) && df_tvalid && (o_rdy || o_drop);

always_ff @(posedge aclk) begin
    if (!aresetn) ostate <= O_IDLE;
    else case (ostate)
        O_IDLE: if (!pq_empty) begin
            o       <= pq_head;
            o_mask  <= pq_head.data;
            o_first <= 1'b1;
            ostate  <= pq_head.rd ? O_RD :
                       (pq_head.store && !pq_head.get && !pq_head.route) ? O_RCALC : O_REQ;
        end
        O_RD: if (rd_done || drain) ostate <= O_IDLE;
        O_REQ: if ((wr_valid && wr_ready) || o_drop) begin
            o_left <= o.beats;
            ostate <= o.store ? O_HDR : O_DATA;
        end
        O_HDR: if (m_net_tready || o_drop) ostate <= o.get ? O_IDLE : O_DATA;
        O_DATA: if (o_beat) begin
            o_left <= o_left - 1'b1;
            if (o_last) ostate <= O_IDLE;
        end
        O_RCALC: begin                // the next run of o_mask, into registers
            r_start   <= run_start;
            r_len     <= run_len;
            r_rest    <= run_rest;
            r_lastrun <= (run_rest == 64'd0);
            ostate    <= O_RUN;
        end
        O_RUN: if (wr_valid && wr_ready) ostate <= O_RBEAT;
        O_RBEAT: if (df_tvalid && m_host_tready) begin
            o_mask  <= r_rest;
            o_first <= 1'b0;
            ostate  <= r_lastrun ? O_IDLE : O_RCALC;
        end
        default: ostate <= O_IDLE;
    endcase
end

wire [LEN_BITS-1:0] o_bytes = LEN_BITS'(o.beats) << 6;

always_comb begin
    wr_req      = '0;
    wr_req.last = 1'b1;
    wr_req.pid  = o.pid;
    if (o.route) begin
        wr_req.opcode = RC_RDMA_WRITE_ONLY;
        wr_req.strm   = STRM_RDMA;
        wr_req.mode   = 1'b1;          // RDMA_MODE_RAW: one request, one packet
        wr_req.rdma   = 1'b1;
        wr_req.remote = 1'b1;
        wr_req.actv   = 1'b1;
        wr_req.dest   = NET_DEST;
        // the RETH: where this packet lands (a remote reference), or the
        // marker of a message for the far switch (a get, a masked write)
        wr_req.vaddr  = o.store ? {INLINE_EXP, 40'd0} : o.va;
        wr_req.len    = o.store ? (o.get ? LEN_BITS'(64) : LEN_BITS'(128)) : o_bytes;
    end else begin
        wr_req.opcode = LOCAL_WRITE;
        wr_req.strm   = LOCAL_STRM;
        wr_req.dest   = HOST_DEST;
        wr_req.vaddr  = (ostate == O_RUN) ? o.va + VADDR_BITS'(r_start) : o.va;
        wr_req.len    = (ostate == O_RUN) ? LEN_BITS'(r_len) : o_bytes;
    end
    wr_valid = ((ostate == O_REQ) && (!o.route || (win_ok && !drain))) || (ostate == O_RUN);
end
assign rdma_post    = wr_valid && wr_ready && o.route;
assign cnt_win_wait = (ostate == O_REQ) && o.route && !win_ok && !drain;
assign cnt_req_wait = wr_valid && !wr_ready && o.route;

// DRAIN: the rdma route has something to send and cannot, drain_cycles in a row
logic [31:0] stuck_cyc;
wire rdma_stuck = o.route && (((ostate == O_REQ) && !(wr_valid && wr_ready)) ||
                              ((ostate == O_HDR) && !m_net_tready) ||
                              ((ostate == O_DATA) && df_tvalid && !m_net_tready) ||
                              ((ostate == O_RD) && rd_netwait));
always_ff @(posedge aclk) begin
    if (!aresetn) begin
        stuck_cyc <= '0;
        drain     <= 1'b0;
    end else begin
        stuck_cyc <= (rdma_stuck && !drain) ? stuck_cyc + 1'b1 : '0;
        if (drain_cycles != 32'd0 && stuck_cyc >= drain_cycles) drain <= 1'b1;
    end
end
assign win_drain = drain;
assign rd_turn   = (ostate == O_RD) && !drain;
assign cnt_drain = o_drop && (((ostate == O_DATA) && o_beat && o_last) || ((ostate == O_HDR) && o.get));

// The header of a message for the far switch: lane 0 {zero, len, op}; a
// masked write: len 64, lane 1 the line's remote reference, lane 2 the byte
// mask; a get: len 8, lane 1 the reference to read, lane 2 the request word
wire [63:0] hdr_q0 = {28'd0, o.get ? 28'd8 : 28'd64, o.get ? MSG_OP_GET_REQ : MSG_OP_WRITE_MASKED};
wire [63:0] hdr_q1 = {{(64-VADDR_BITS){1'b0}}, o.va};
wire [63:0] hdr_q2 = o.data;

assign df_tready = ((ostate == O_DATA) && (o_rdy || o_drop)) ||
                   ((ostate == O_RBEAT) && m_host_tready && r_lastrun);

always_comb begin
    m_host_tdata  = (ostate == O_RBEAT) ? (df_tdata >> {r_start, 3'b000}) : df_tdata;
    m_host_tkeep  = (ostate == O_RBEAT) ? ((r_len >= 7'd64) ? '1 : ~({(AXI_DATA_BITS/8){1'b1}} << r_len)) : '1;
    m_host_tlast  = (ostate == O_RBEAT) || o_last;
    m_host_tvalid = ((ostate == O_RBEAT) && df_tvalid) || ((ostate == O_DATA) && !o.route && df_tvalid);

    m_net_tdata   = (ostate == O_HDR) ? {{(AXI_DATA_BITS-192){1'b0}}, hdr_q2, hdr_q1, hdr_q0} : df_tdata;
    m_net_tkeep   = '1;
    m_net_tlast   = ((ostate == O_HDR) && o.get) || ((ostate == O_DATA) && o_last);
    m_net_tvalid  = !drain && ((ostate == O_HDR) || ((ostate == O_DATA) && o.route && df_tvalid));
end

assign cnt_pkt_local = o_beat && o_last && !o.route;
assign cnt_pkt_rdma  = o_beat && o_last &&  o.route && !o.store && !drain;
assign cnt_store     = ((ostate == O_HDR) && o.store && !o.get && m_net_tready && !drain) ||
                       ((ostate == O_RUN) && wr_ready && o_first);
assign cnt_get       = (ostate == O_HDR) && o.get && m_net_tready && !drain;

// ---------------------------------------------------------------------------
// Debug pulses (bit meanings at N_DBG)
// ---------------------------------------------------------------------------
wire w_wait = w_v && !w_take;
wire w_taking = w_wait && b_act && b_room && b_ok;

assign cnt_dbg[0]  = m_host_tvalid && !m_host_tready;
assign cnt_dbg[1]  = m_net_tvalid && !m_net_tready;
assign cnt_dbg[2]  = (ostate == O_DATA) && !df_tvalid;
assign cnt_dbg[3]  = w_wait && !b_act;
assign cnt_dbg[4]  = w_wait && b_act && !b_room;
assign cnt_dbg[5]  = w_taking && !df_ready && !pq_full;
assign cnt_dbg[6]  = w_taking && pq_full;
assign cnt_dbg[7]  = w_taking && !w_full && !pq_full && df_ready;
assign cnt_dbg[8]  = aw_take && !s3_hit;
assign cnt_dbg[9]  = aw_take && s3_hit && !s3_ok;
assign cnt_dbg[10] = aw_take && (s3_len == 8'd0);
assign cnt_dbg[11] = aw_take && (s3_len != 8'd0) && (s3_len < 8'd4);
assign cnt_dbg[12] = aw_take && (s3_len >= 8'd4);
assign cnt_dbg[13] = aw_take && s3_mis;

endmodule
