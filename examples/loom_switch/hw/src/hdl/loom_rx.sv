import lynxTypes::*;

/**
 * loom_rx (loom_switch)
 *
 * Receive side. Every incoming packet is self-describing: an RDMA
 * WRITE_ONLY whose RETH is a reference into THIS host's export table,
 * {export index [47:40], offset [39:0]} (loom_exports). There is no message
 * and no header to parse, so nothing waits for the end of a transfer:
 *
 *   bulk packet:  land its payload at export.base + offset under export.pid,
 *                 if offset + len <= export.len - else drop it, counted
 *   masked write: index INLINE_EXP, 128 B: a header beat {lane0 op
 *                 WRITE_MASKED, len 64; lane1 the line's reference; lane2
 *                 the 64-bit byte mask}, then the line - write exactly the
 *                 masked bytes: one write per run of consecutive bytes
 *                 (loom_mask_run), lowest first, each with last = 1 and
 *                 tlast, its bytes from lane 0. Dropped (counted) if no
 *                 export holds the masked bytes or the mask is empty.
 *   get request:  index INLINE_EXP, one 64 B beat {lane0 op GET_REQ, len 8;
 *                 lane1 the reference to read here (any byte); lane2 the
 *                 request word {bytes [63:48], the requester's return
 *                 reference [47:0]}} - a job for loom_rd (m_job), which
 *                 reads exactly those bytes and writes back the lines they
 *                 fall in. A request with no export, out of bounds, no
 *                 bytes, a return reference not 64 B-aligned, more lines
 *                 than one packet (a switch's read, RRET_EXP), or partial
 *                 lines into memory (any other return) is still a job,
 *                 marked err: loom_rd answers it with the error completion
 *                 only. The beat waits while the job queue is full.
 *   read answer:  a packet whose index is RRET_EXP answers one of THIS
 *                 switch's gets (loom_read): its RETH is {RRET_EXP, region *
 *                 8 KiB + offset}, and its lines go to the region's buffer
 *                 (m_land) instead of host memory. A get is one packet (at
 *                 most 4 KiB), so its last beat completes the get (m_cmp:
 *                 the region, no error). A get the far side rejected is
 *                 answered by a masked write to RRET_EXP (m_cmp with the
 *                 error).
 *
 * The stack announces every packet on rq_wr (its RETH address and payload
 * length) before the packet's beats arrive (axis_mux_user_rq passes a
 * request on as its data starts). rq_ready stays high - holding it backs up
 * the shell's request path, which once wedged a two-host run - so the
 * announcements queue here (RQ_DEPTH; they run ahead of the beats by what
 * the ingress FIFO in front of this module holds).
 *
 * A generator takes the announcements in order, looks each up, and POSTS ITS
 * WRITE AHEAD of its data, keeping up to RX_WR_OUTSTANDING packets posted
 * ahead of the one streaming: the shell always has the next descriptor,
 * which is what lets the host write path run at the wire's rate. The data
 * side follows the same order: it streams each posted packet's beats,
 * drains a dropped one's, and lands a masked write (whose target is in its
 * header, so the generator waits for it - writes leave in stream order).
 *
 * ORDER (jigsaw/DESIGN.md 3.3). A read's answer (its completion to
 * loom_read) and a get request (its job for loom_rd) are released only once
 * every write landed before them is complete: the shell reports a write
 * complete (cq_wr, local, dest 1) only if it asked for it (last = 1), in
 * order. A bulk write goes with last = 0 - no completion writeback (a
 * writeback per packet costs the host write path ~28 cycles a packet), no
 * tlast; the shell ends it by byte count (axis_mux_host_sink counts beats;
 * mmu_arbiter sets last on the DMA request itself) - when the next
 * announcement, seen as it is posted, is another bulk write; otherwise
 * (a read's answer, a get, a masked write, a drop, or nothing yet) it goes
 * with last = 1 and tlast. So the write before every answer and get asks
 * for its completion, and an answer or a get waits (rel_*) until the
 * completions have caught up with the writes asking for one before it. A
 * masked write's runs keep last = 1 and tlast, the form of the 8 B store
 * proven on hardware.
 *
 * LIMIT (DESIGN.md 38). loom_rx keeps at most land_max (CSR 76 RX_CTL) of its
 * landing writes in the shell, posted and not yet complete, and presents no
 * write while it has that many. The shell takes sq_wr into ONE register
 * before it splits local writes from rdma requests (user_req_mux), and holds
 * 4 landings in its queue behind it (local_credits_host_wr); a landing that
 * misses the shell's TLB waits there for the driver, whose fix is a PCIe write
 * to the card. Without the limit the next landings fill the queue and then the
 * register, the ingress cannot post, stops taking the producer's writes, and
 * the driver's fix waits behind them: nothing moves until the ingress drains
 * (HACC 2026-12-18, RCCL both ways). Known complete = every write up to the
 * last one that asked for a completion and got it; so that a full limit always
 * holds one that asked, every ceil(land_max / 2)-th landing asks (last = 1).
 * land_max = 0: no limit and no extra completions (before 2026-12-18).
 *
 * Beats nothing announced are swallowed and counted (cnt_rx_orphan): the
 * head of a packet the stack streamed and then dropped must not land.
 */
module loom_rx #(
    parameter integer RX_WR_OUTSTANDING = 8,
    parameter integer RQ_DEPTH          = 8192,
    parameter integer N_SLOTS           = 64        // loom_read's answer regions (slots, then read-ahead blocks)
) (
    input  logic                        aclk,
    input  logic                        aresetn,

    // Incoming write requests (rq_wr): one per packet
    input  req_t                        rq_req,
    input  logic                        rq_valid,
    output logic                        rq_ready,

    // Export table (loom_exports): a = the generator's lookup, b = an inline store's
    output logic [7:0]                  xa_idx,
    input  logic                        xa_hit,
    input  logic [PID_BITS-1:0]         xa_pid,
    input  logic [VADDR_BITS-1:0]       xa_base,
    input  logic [39:0]                 xa_len,
    output logic [7:0]                  xb_idx,
    input  logic                        xb_hit,
    input  logic [PID_BITS-1:0]         xb_pid,
    input  logic [VADDR_BITS-1:0]       xb_base,
    input  logic [39:0]                 xb_len,

    // Write requests out (to sq_wr via the top-level arbiter)
    output req_t                        wr_req,
    output logic                        wr_valid,
    input  logic                        wr_ready,

    // Payload in (the ingress FIFO in front of axis_rrsp_recv)
    input  logic [AXI_DATA_BITS-1:0]    s_tdata,
    input  logic [AXI_DATA_BITS/8-1:0]  s_tkeep,
    input  logic                        s_tvalid,
    output logic                        s_tready,
    /* verilator lint_off UNUSED */
    input  logic                        s_tlast,
    /* verilator lint_on UNUSED */

    // Get jobs (to loom_rd): read len bytes at va under pid, write the lines
    // they fall in back to ret (the first byte on lane `lane`, its offset in
    // its line as the requester names it), then cval after them; err =
    // answer with the error completion only
    output logic                        m_job_valid,
    input  logic                        m_job_ready,
    output logic [PID_BITS-1:0]         m_job_pid,
    output logic [VADDR_BITS-1:0]       m_job_va,
    output logic [22:0]                 m_job_len,
    output logic [5:0]                  m_job_lane,
    output logic [47:0]                 m_job_ret,
    output logic [63:0]                 m_job_cval,
    output logic                        m_job_err,

    // The shell's completions of this module's writes (cq_wr, local, dest 1)
    input  logic                        s_hcmp,
    input  logic [3:0]                  land_max,       // LIMIT: landings in the shell, posted and not complete (0 = no limit)
    input  logic [15:0]                 rel_delay,      // ORD_CTL: a released entry waits this many cycles more (0 = off)
    output logic                        cnt_rel_dwait,  // a cycle an entry waited only for rel_delay

    // Read answers (to loom_read): lines into the slot buffer, completions
    output logic                        m_land_valid,
    output logic [$clog2(N_SLOTS)+5:0]  m_land_line,
    output logic [AXI_DATA_BITS-1:0]    m_land_data,
    output logic                        m_cmp_valid,
    output logic [$clog2(N_SLOTS)-1:0]  m_cmp_slot,
    output logic                        m_cmp_err,

    // Payload out (axis_host_send[1])
    output logic [AXI_DATA_BITS-1:0]    m_tdata,
    output logic [AXI_DATA_BITS/8-1:0]  m_tkeep,
    output logic                        m_tvalid,
    input  logic                        m_tready,
    output logic                        m_tlast,

    output logic                        busy,

    // Counter pulses (to loom_ctrl)
    output logic                        cnt_rx_fwd,      // a packet's (or store's) write finished
    output logic                        cnt_rx_drop,     // a packet dropped: no export, out of bounds, bad inline
    output logic                        cnt_rx_orphan,   // a beat nothing announced, swallowed
    output logic                        cnt_rx_move,     // streaming: both ready
    output logic                        cnt_rx_starve,   // streaming: no beat
    output logic                        cnt_rx_stall,    // streaming: host write not ready
    output logic                        cnt_rx_bp,       // a beat offered and refused, any state
    output logic                        cnt_rx_req,      // an rq_wr taken
    output logic                        cnt_rx_pkt,      // a bulk packet's write posted
    output logic                        cnt_rx_store,    // an inline store's write posted
    output logic                        cnt_rx_post_wait,// a write presented, sq_wr not ready
    output logic                        cnt_rx_at_limit, // an announced packet held by RX_WR_OUTSTANDING or the LIMIT
    output logic                        cnt_rx_pkt_wait, // a beat waited for its packet's write to be posted
    output logic                        cnt_rx_rq_ovfl,  // an rq_wr arrived with the queue full (must be 0)
    output logic                        cnt_rx_ord_wait  // an answer or get waited for earlier writes' completions
);

localparam [7:0] MSG_OP_GET_REQ      = 8'd3;   // keep in sync with loom_ingress.sv / loom_rd.sv
localparam [7:0] MSG_OP_WRITE_MASKED = 8'd4;
localparam [7:0] INLINE_EXP          = 8'hFF;
localparam [7:0] RRET_EXP            = 8'hFE;  // keep in sync with loom_read.sv
localparam integer SLOT_W = $clog2(N_SLOTS);
localparam integer LINE_W = SLOT_W + 6;

localparam integer PLEN_W = 15;             // a packet's payload length (<= PMTU)
localparam integer BTS_W  = 8;              // a packet's beats
localparam integer OQ_W   = $clog2(RX_WR_OUTSTANDING + 1);

typedef enum logic [1:0] { K_WRITE, K_DROP, K_INLINE, K_RRET } kind_t;

function automatic logic [BTS_W-1:0] beats_of(input logic [PLEN_W-1:0] len);
    logic [PLEN_W:0] padded;
    padded   = {1'b0, len} + (PLEN_W+1)'(63);
    beats_of = BTS_W'(padded[PLEN_W:6]);
endfunction

// ---------------------------------------------------------------------------
// Announcements: {payload length, RETH address} per packet, in order
// ---------------------------------------------------------------------------
logic              e_full, e_empty, e_wbusy, e_rbusy, e_pop;
logic [63:0]       e_dout;
wire               e_valid = !e_empty && !e_rbusy;
wire [VADDR_BITS-1:0] e_addr = e_dout[VADDR_BITS-1:0];
wire [PLEN_W-1:0]  e_len   = e_dout[VADDR_BITS +: PLEN_W];
wire               e_push  = rq_valid && !e_full && !e_wbusy;

assign rq_ready = 1'b1;

xpm_fifo_sync #(
    .FIFO_MEMORY_TYPE("block"),
    .FIFO_WRITE_DEPTH(RQ_DEPTH),
    .WRITE_DATA_WIDTH(64),
    .READ_DATA_WIDTH(64),
    .READ_MODE("fwft"),
    .FIFO_READ_LATENCY(0),
    .USE_ADV_FEATURES("0000"),
    .ECC_MODE("no_ecc"),
    .DOUT_RESET_VALUE("0"),
    .FULL_RESET_VALUE(0),
    .PROG_FULL_THRESH(10),
    .PROG_EMPTY_THRESH(10),
    .RD_DATA_COUNT_WIDTH(1),
    .WR_DATA_COUNT_WIDTH(1),
    .WAKEUP_TIME(0),
    .SIM_ASSERT_CHK(0)
) inst_rq_fifo (
    .sleep(1'b0), .rst(!aresetn), .wr_clk(aclk),
    .wr_en(e_push),
    .din({{(64-VADDR_BITS-PLEN_W){1'b0}}, PLEN_W'(rq_req.len), rq_req.vaddr}),
    .full(e_full), .overflow(), .wr_rst_busy(e_wbusy),
    .rd_en(e_pop), .dout(e_dout), .empty(e_empty), .underflow(), .rd_rst_busy(e_rbusy),
    .prog_full(), .wr_data_count(), .prog_empty(), .rd_data_count(),
    .almost_full(), .almost_empty(), .data_valid(), .wr_ack(),
    .injectsbiterr(1'b0), .injectdbiterr(1'b0), .sbiterr(), .dbiterr()
);

// Announced and not yet looked up. The FIFO's output lags a push by a few
// cycles; this count does not, so a beat that follows its rq_wr closely
// waits for it instead of being taken for an orphan.
logic [$clog2(RQ_DEPTH):0] e_cnt;
always_ff @(posedge aclk) begin
    if (!aresetn) e_cnt <= '0;
    else          e_cnt <= e_cnt + ($clog2(RQ_DEPTH)+1)'(e_push) - ($clog2(RQ_DEPTH)+1)'(e_pop);
end

// ---------------------------------------------------------------------------
// Generator: one registered lookup stage (L), then the post
// ---------------------------------------------------------------------------
logic                  l_valid;
kind_t                 l_kind;
logic [PID_BITS-1:0]   l_pid;
logic [VADDR_BITS-1:0] l_va;
logic [PLEN_W-1:0]     l_len;
logic [LINE_W-1:0]     l_line;       // a read answer's first line in the slot buffer
logic                  g_block;      // a message for this switch is between L and its end
logic                  l_dec;        // L's write: whether it asks for a completion is decided (l_lastq)
logic                  l_lastq;

// Writes asking for a completion posted (h_post), completions in (h_done)
logic [31:0]           h_post, h_done;

// Posted-ahead packets, for the data side: {completions to wait for, last,
// line, kind, beats}
logic [34+LINE_W+BTS_W:0] oq_mem [RX_WR_OUTSTANDING];   // {tgt 32, last, line, kind 2, beats}
logic [OQ_W-1:0]       oq_cnt;
logic [$clog2(RX_WR_OUTSTANDING)-1:0] oq_wp, oq_rp;
wire                   oq_empty = (oq_cnt == '0);
wire                   oq_full  = (oq_cnt == OQ_W'(RX_WR_OUTSTANDING));

// The next announcement, looked up
wire [39:0]  e_off   = e_addr[39:0];
assign xa_idx = e_addr[47:40];
wire [40:0]  e_end   = {1'b0, e_off} + 41'(e_len);
wire e_inline = (xa_idx == INLINE_EXP) && ((e_len == PLEN_W'(64)) || (e_len == PLEN_W'(128)));
wire e_ok     = xa_hit && (e_len != '0) && (e_len[5:0] == 6'b0) && (e_end <= {1'b0, xa_len});
// A read answer: whole lines inside the first 4 KiB of a slot's 8 KiB
wire e_rret   = (xa_idx == RRET_EXP);
wire [15:0] e_rend = {4'd0, e_off[11:0]} + 16'(e_len);
wire e_rret_ok = (e_len != '0) && (e_len[5:0] == 6'b0) && (e_off[5:0] == 6'b0) && !e_off[12] &&
                 (e_off[39:13+SLOT_W] == '0) && (e_rend <= 16'd4096);

// A bulk write asks for its completion unless the next announcement, when
// the write is first presented to sq_wr, is another bulk write (decided
// then, and held: while the posted-ahead queue is full, a write waits and
// the next announcement has usually arrived by the time it is presented)
wire e_write = e_valid && !e_inline && !e_rret && e_ok;

// LIMIT: landing writes posted (p_cnt) and known complete (c_cnt: the count
// up to the last write that asked for a completion and got it; aq_mem holds
// p_cnt after each asking write, by its number h_post)
localparam integer AQ = 16;                 // land_max <= 15 asking writes out
logic [15:0] p_cnt, c_cnt;
logic [15:0] aq_mem [AQ];
logic [3:0]  since_ask;                    // landings posted since the last one that asked
wire  [15:0] in_shell  = p_cnt - c_cnt;
wire         lim_on    = (land_max != 4'd0);
wire         l_room    = !lim_on || (in_shell < 16'(land_max));
wire  [4:0]  ask_every = ({1'b0, land_max} + 5'd1) >> 1;    // ceil(land_max / 2)
wire         l_force   = lim_on && (({1'b0, since_ask} + 5'd1) >= ask_every);
wire l_last  = l_dec ? l_lastq : (!e_write || l_force);

// L posts (a write) or passes (a drop, an inline) when the oq has room; a
// write also needs room under the LIMIT
wire l_post  = l_valid && (l_kind == K_WRITE) && !oq_full && l_room;
wire l_pass  = l_valid && (l_kind != K_WRITE) && !oq_full;
wire l_done  = (l_post && wr_ready) || l_pass;
wire l_load  = e_valid && !g_block && (!l_valid || l_done) &&
               !(l_pass && (l_kind == K_INLINE));          // nothing after a message until it is done
assign e_pop = l_load;

// ---------------------------------------------------------------------------
// Data side
// ---------------------------------------------------------------------------
typedef enum logic [3:0] { D_IDLE, D_WRITE, D_DROP, D_INL_HDR, D_MRUN, D_MBEAT, D_MDROP, D_RRET, D_MCALC } dstate_t;
dstate_t dstate;
logic [BTS_W-1:0]      d_left;
logic [LINE_W-1:0]     d_line;
// a masked write being written: its target, its bytes not yet written
logic [PID_BITS-1:0]   x_pid;
logic [VADDR_BITS-1:0] x_va;
logic [63:0]           x_mask;
logic                  x_first;
logic [5:0]            r_start, run_start;
logic [6:0]            r_len, run_len;
logic [63:0]           run_rest, r_rest;   // the bytes after the run
logic                  r_last;             // the run is the last (timing: the run search only feeds registers, D_MCALC)

loom_mask_run inst_run (.mask(x_mask), .start(run_start), .len(run_len), .rest(run_rest));

wire oq_take = (dstate == D_IDLE) && !oq_empty;
wire [BTS_W-1:0] oq_beats = oq_mem[oq_rp][BTS_W-1:0];
wire [1:0]       oq_kind  = oq_mem[oq_rp][BTS_W +: 2];
wire [LINE_W-1:0] oq_line = oq_mem[oq_rp][BTS_W+2 +: LINE_W];
wire             oq_last  = oq_mem[oq_rp][BTS_W+2+LINE_W];
wire [31:0]      oq_tgt   = oq_mem[oq_rp][BTS_W+3+LINE_W +: 32];
logic            d_last;       // the write streaming asked for a completion: tlast on its last beat
logic [31:0]     d_tgt;        // the completions an answer or a get waits for

// ---------------------------------------------------------------------------
// Release queue: read completions (for loom_read) and get jobs (for
// loom_rd), in arrival order, each released once h_done has reached its
// target (DESIGN 3.3)
// ---------------------------------------------------------------------------
localparam integer REL_DEPTH = 8;
typedef struct packed {
    logic                  job;         // a get's job; else a read's completion
    logic [SLOT_W-1:0]     slot;        // completion: the region
    logic                  err;
    logic [PID_BITS-1:0]   pid;         // job
    logic [VADDR_BITS-1:0] va;
    logic [22:0]           len;
    logic [5:0]            lane;
    logic [47:0]           ret;
    logic [63:0]           cval;
    logic [31:0]           tgt;
} rel_t;
rel_t rel_mem [REL_DEPTH];
logic [$clog2(REL_DEPTH):0] rel_wp, rel_rp;
wire  rel_full  = (rel_wp - rel_rp) == ($clog2(REL_DEPTH)+1)'(REL_DEPTH);
wire  rel_empty = (rel_wp == rel_rp);
rel_t rel_head;
assign rel_head = rel_mem[rel_rp[$clog2(REL_DEPTH)-1:0]];
wire  rel_elig  = !rel_empty && ($signed(h_done - rel_head.tgt) >= 0);
// ORD_CTL (jigsaw/DESIGN.md U2): if the shell reports a host write complete before its packets are out, an
// answer could still pass it; rel_delay holds the head entry that many cycles after it became eligible (diagnosis)
logic [15:0] rel_age;
wire  rel_ok    = rel_elig && (rel_age >= rel_delay);
assign cnt_rel_dwait = rel_elig && (rel_age < rel_delay);
logic rel_push;
rel_t rel_in;

// A message's header, on the stream
wire [7:0]       i_op  = s_tdata[7:0];
wire [27:0]      i_len = s_tdata[35:8];
wire [VADDR_BITS-1:0] i_ref = s_tdata[64 +: VADDR_BITS];
assign xb_idx = i_ref[47:40];
wire i_here = (dstate == D_INL_HDR) && s_tvalid;

// A masked write: lane1 = the line's reference, lane2 the byte mask; its
// bytes must lie in the export (up to the last masked one)
wire        m_is   = (s_tdata[63:36] == '0) && (i_op == MSG_OP_WRITE_MASKED) && (i_len == 28'd64) &&
                     (d_left == BTS_W'(2));
wire [63:0] i_mask = s_tdata[128 +: 64];
logic [5:0] i_hi;                                 // the last masked byte
always_comb begin
    i_hi = 6'd0;
    for (int i = 0; i < 64; i++) if (i_mask[i]) i_hi = 6'(i);
end
wire [40:0] m_end  = {1'b0, i_ref[39:0]} + 41'(i_hi) + 41'd1;
// to RRET_EXP: a rejected get's completion (loom_rd), for the region named
wire        rr_is  = m_is && (i_ref[47:40] == RRET_EXP);
wire        rr_ok  = rr_is && (i_ref[39:13+SLOT_W] == '0);
wire        m_ok   = m_is && !rr_is && (i_mask != 64'd0) && xb_hit && (m_end <= {1'b0, xb_len});

// A get request: lane1 = i_ref, the source here; lane2 the request word.
// The answer is the lines the bytes fall in: one packet for a switch's read
// (RRET_EXP), whole lines for any other return
wire        g_is    = (s_tdata[63:36] == '0) && (i_op == MSG_OP_GET_REQ) && (i_len == 28'd8);
wire [63:0] g_word  = s_tdata[128 +: 64];
wire [15:0] g_bytes = g_word[63:48];
wire        g_rret  = (g_word[47:40] == RRET_EXP);
wire [40:0] g_end   = {1'b0, i_ref[39:0]} + 41'(g_bytes);
wire [16:0] g_span  = 17'(i_ref[5:0]) + 17'(g_bytes);
wire g_ok   = xb_hit && (g_bytes != 16'd0) && (g_word[5:0] == 6'b0) && (g_end <= {1'b0, xb_len}) &&
              (g_rret ? (g_span <= 17'd4096) : ((i_ref[5:0] == 6'b0) && (g_bytes[5:0] == 6'b0)));

// A get's completion: the last beat of its answer packet, or the rejection;
// a get request's job. Each goes through the release queue.
wire   rret_end    = (dstate == D_RRET) && s_tvalid && (d_left == BTS_W'(1)) && !rel_full;
always_comb begin
    rel_in      = '0;
    rel_in.tgt  = d_tgt;
    rel_push    = 1'b0;
    if (rret_end) begin
        rel_push    = 1'b1;
        rel_in.slot = d_line[LINE_W-1:6];
    end else if (i_here && !rel_full && (g_is || rr_ok)) begin
        rel_push    = 1'b1;
        rel_in.job  = g_is;
        rel_in.slot = i_ref[13 +: SLOT_W];
        rel_in.err  = g_is ? !g_ok : 1'b1;
        rel_in.pid  = xb_pid;
        rel_in.va   = xb_base + VADDR_BITS'(i_ref[39:0]);
        rel_in.len  = 23'(g_bytes);
        rel_in.lane = i_ref[5:0];
        rel_in.ret  = g_word[47:0];
        rel_in.cval = g_word;
    end
end

assign m_job_valid = rel_ok && rel_head.job;
assign m_job_pid   = rel_head.pid;
assign m_job_va    = rel_head.va;
assign m_job_len   = rel_head.len;
assign m_job_lane  = rel_head.lane;
assign m_job_ret   = rel_head.ret;
assign m_job_cval  = rel_head.cval;
assign m_job_err   = rel_head.err;
assign m_cmp_valid = rel_ok && !rel_head.job;
assign m_cmp_slot  = rel_head.slot;
assign m_cmp_err   = rel_head.err;
wire   rel_pop     = (m_cmp_valid) || (m_job_valid && m_job_ready);

// A read answer's lines, to the slot buffer
assign m_land_valid = (dstate == D_RRET) && s_tvalid && ((d_left != BTS_W'(1)) || !rel_full);
assign m_land_line  = d_line;
assign m_land_data  = s_tdata;

// The write: the generator's, or (while it waits) a masked write's run
wire run_post = (dstate == D_MRUN) && s_tvalid && l_room;
assign wr_valid = l_post || run_post;
always_comb begin
    wr_req        = '0;
    wr_req.opcode = LOCAL_WRITE;
    wr_req.strm   = STRM_HOST;
    wr_req.dest   = 1;            // this module's own host stream (axis_host_send[1])
    if (run_post) begin
        wr_req.pid   = x_pid;
        wr_req.vaddr = x_va + VADDR_BITS'(r_start);
        wr_req.len   = LEN_BITS'(r_len);
        wr_req.last  = 1'b1;
    end else begin
        wr_req.pid   = l_pid;
        wr_req.vaddr = l_va;
        wr_req.len   = LEN_BITS'(l_len);
        wr_req.last  = l_last;
    end
end

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        l_valid <= 1'b0;
        l_dec   <= 1'b0;
        g_block <= 1'b0;
        h_post  <= '0;
        h_done  <= '0;
        p_cnt   <= '0;
        c_cnt   <= '0;
        since_ask <= '0;
        rel_wp  <= '0;
        rel_rp  <= '0;
        rel_age <= '0;
        oq_cnt  <= '0; oq_wp <= '0; oq_rp <= '0;
        dstate  <= D_IDLE;
        d_left  <= '0;
    end else begin
        // L
        if (l_load) begin
            l_valid <= 1'b1;
            l_kind  <= e_inline ? K_INLINE : e_rret ? (e_rret_ok ? K_RRET : K_DROP) :
                                                      (e_ok ? K_WRITE : K_DROP);
            l_line  <= {e_off[13 +: SLOT_W], e_off[11:6]};
            l_pid   <= xa_pid;
            l_va    <= xa_base + VADDR_BITS'(e_off);
            l_len   <= e_len;
            l_dec   <= 1'b0;
        end else if (l_done) begin
            l_valid <= 1'b0;
        end
        if (l_post && !l_dec && !l_load) begin
            l_dec   <= 1'b1;
            l_lastq <= l_last;
        end
        h_post <= h_post + 32'((l_post && wr_ready && l_last) || (run_post && wr_ready));
        h_done <= h_done + 32'(s_hcmp);
        // LIMIT bookkeeping (completions come in the order of the writes that asked)
        if ((l_post || run_post) && wr_ready) begin
            p_cnt     <= p_cnt + 16'd1;
            since_ask <= ((l_post && l_last) || run_post) ? 4'd0 : ((since_ask == 4'hF) ? since_ask : since_ask + 4'd1);
            if ((l_post && l_last) || run_post) aq_mem[h_post[$clog2(AQ)-1:0]] <= p_cnt + 16'd1;
        end
        if (s_hcmp) c_cnt <= aq_mem[h_done[$clog2(AQ)-1:0]];
        if (rel_push) begin
            rel_mem[rel_wp[$clog2(REL_DEPTH)-1:0]] <= rel_in;
            rel_wp <= rel_wp + 1'b1;
        end
        if (rel_pop) rel_rp <= rel_rp + 1'b1;
        rel_age <= (!rel_elig || rel_pop) ? 16'd0 : ((rel_age == 16'hFFFF) ? rel_age : rel_age + 16'd1);
        if (l_pass && (l_kind == K_INLINE)) g_block <= 1'b1;

        // posted-ahead queue
        if (l_done) begin
            // an answer or a get waits for every completion asked for so far
            oq_mem[oq_wp] <= {h_post + 32'(l_post && l_last), l_post && l_last, l_line, l_kind, beats_of(l_len)};
            oq_wp <= (oq_wp == RX_WR_OUTSTANDING - 1) ? '0 : oq_wp + 1'b1;
        end
        if (oq_take) oq_rp <= (oq_rp == RX_WR_OUTSTANDING - 1) ? '0 : oq_rp + 1'b1;
        oq_cnt <= oq_cnt + OQ_W'(l_done) - OQ_W'(oq_take);

        // data side
        case (dstate)
            D_IDLE: if (oq_take) begin
                d_left <= oq_beats;
                d_line <= oq_line;
                d_last <= oq_last;
                d_tgt  <= oq_tgt;
                case (kind_t'(oq_kind))
                    K_WRITE:  dstate <= D_WRITE;
                    K_DROP:   dstate <= D_DROP;
                    K_RRET:   dstate <= D_RRET;
                    default:  dstate <= D_INL_HDR;
                endcase
            end
            D_WRITE: if (s_tvalid && m_tready) begin
                d_left <= d_left - 1'b1;
                if (d_left == BTS_W'(1)) dstate <= D_IDLE;
            end
            D_DROP: if (s_tvalid) begin
                d_left <= d_left - 1'b1;
                if (d_left == BTS_W'(1)) dstate <= D_IDLE;
            end
            D_RRET: if (s_tvalid && ((d_left != BTS_W'(1)) || !rel_full)) begin
                d_left <= d_left - 1'b1;
                d_line <= d_line + 1'b1;
                if (d_left == BTS_W'(1)) dstate <= D_IDLE;
            end
            // a message's header: a get request goes to loom_rd; a masked
            // write is written run by run from its line (or its line is
            // dropped); a masked write to RRET_EXP is a read's completion,
            // for loom_read
            D_INL_HDR: if (i_here) begin
                x_pid   <= xb_pid;
                x_va    <= xb_base + VADDR_BITS'(i_ref[39:0]);
                x_mask  <= i_mask;
                x_first <= 1'b1;
                if (g_is) begin
                    if (!rel_full) begin dstate <= D_IDLE; g_block <= 1'b0; end
                end else if (rr_is && rel_full) begin
                    // wait for room for the completion
                end else if (m_ok)                  dstate <= D_MCALC;
                else if (d_left == BTS_W'(2))       dstate <= D_MDROP;
                else begin dstate <= D_IDLE; g_block <= 1'b0; end
            end
            D_MCALC: begin            // the next run of x_mask, into registers
                r_start <= run_start;
                r_len   <= run_len;
                r_rest  <= run_rest;
                r_last  <= (run_rest == 64'd0);
                dstate  <= D_MRUN;
            end
            D_MRUN: if (run_post && wr_ready) begin
                x_first <= 1'b0;
                dstate  <= D_MBEAT;
            end
            D_MBEAT: if (m_tready) begin
                x_mask <= r_rest;
                if (r_last) begin dstate <= D_IDLE; g_block <= 1'b0; end
                else dstate <= D_MCALC;
            end
            D_MDROP: if (s_tvalid) begin
                dstate  <= D_IDLE;
                g_block <= 1'b0;
            end
            default: dstate <= D_IDLE;
        endcase
    end
end

// Nothing announced, posted or streaming: a beat now is an orphan
wire nothing = (dstate == D_IDLE) && oq_empty && !l_valid && (e_cnt == '0);

always_comb begin
    s_tready = ((dstate == D_WRITE) && m_tready) ||
               (dstate == D_DROP) || (dstate == D_MDROP) ||
               ((dstate == D_RRET) && ((d_left != BTS_W'(1)) || !rel_full)) ||
               ((dstate == D_INL_HDR) && !((g_is || rr_is) && rel_full)) ||
               ((dstate == D_MBEAT) && m_tready && r_last) ||
               nothing;

    if (dstate == D_MBEAT) begin
        // a run of the masked write: its bytes from lane 0 (the line stays
        // on the input until its last run)
        m_tdata  = s_tdata >> {r_start, 3'b000};
        m_tkeep  = (r_len >= 7'd64) ? '1 : ~({(AXI_DATA_BITS/8){1'b1}} << r_len);
        m_tlast  = 1'b1;
        m_tvalid = 1'b1;
    end else begin
        m_tdata  = s_tdata;
        m_tkeep  = s_tkeep;
        m_tlast  = d_last && (d_left == BTS_W'(1));   // a write without a completion ends by byte count
        m_tvalid = (dstate == D_WRITE) && s_tvalid;
    end
end

assign busy = !nothing || !rel_empty;

wire w_end = (dstate == D_WRITE) && s_tvalid && m_tready && (d_left == BTS_W'(1));
assign cnt_rx_fwd       = w_end || ((dstate == D_MBEAT) && m_tready && r_last);
assign cnt_rx_drop      = (l_pass && (l_kind == K_DROP)) || (i_here && !g_is && !m_ok && !rr_is) ||
                          (i_here && rr_is && !rr_ok);
assign cnt_rx_orphan    = nothing && s_tvalid;
assign cnt_rx_move      = (dstate == D_WRITE) &&  s_tvalid &&  m_tready;
assign cnt_rx_starve    = (dstate == D_WRITE) && !s_tvalid;
assign cnt_rx_stall     = (dstate == D_WRITE) &&  s_tvalid && !m_tready;
assign cnt_rx_bp        = s_tvalid && !s_tready;
assign cnt_rx_req       = e_push;
assign cnt_rx_pkt       = l_post && wr_ready;
assign cnt_rx_store     = run_post && wr_ready && x_first;
assign cnt_rx_post_wait = wr_valid && !wr_ready;
assign cnt_rx_at_limit  = (l_valid && (oq_full || ((l_kind == K_WRITE) && !l_room))) ||
                          ((dstate == D_MRUN) && s_tvalid && !l_room);     // RX_WR_OUTSTANDING or the LIMIT
assign cnt_rx_pkt_wait  = (dstate == D_IDLE) && oq_empty && s_tvalid && !nothing;
assign cnt_rx_rq_ovfl   = rq_valid && (e_full || e_wbusy);
assign cnt_rx_ord_wait  = !rel_empty && !rel_ok;

endmodule
