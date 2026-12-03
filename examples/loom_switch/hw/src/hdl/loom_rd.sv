import lynxTypes::*;

/**
 * loom_rd (loom_switch)
 *
 * Get responder: answers the get requests loom_rx hands over (one job per
 * request, in arrival order). A get is two writes on the wire, so nothing
 * here needs the RoCE stack's READ: the requester stored a request word into
 * a get window, loom_rx validated it against this host's exports, and this
 * module
 *
 *   1. reads exactly len bytes at va under pid from local memory (sq_rd,
 *      host stream RD_DEST), up to RD_AHEAD jobs ahead of the one being
 *      sent. The shell returns them packed from lane 0 (each DMA read's
 *      last beat partial, tkeep); the realigner puts every byte on its
 *      lane, the first on `lane` (its offset in its line as the requester
 *      names it), so the job becomes the lines its bytes fall in, in the
 *      requester's frame (alen bytes: lane + len, rounded up to 64; the
 *      lanes outside the bytes read are zero);
 *   2. writes the lines back as self-describing RDMA writes, PMTU each,
 *      RETH = the requester's return reference + offset, exactly as the
 *      ingress sends a copy (the requester's loom_rx lands them);
 *   3. then the request word to return reference + alen, as a masked write
 *      of 8 B: the requester's completion. A get answering a switch's read
 *      (return export RRET_EXP, loom_read) is one packet of at most 4 KiB,
 *      whose end the requester takes as the completion: it gets no
 *      completion. An err job (a request loom_rx rejected) gets only the
 *      completion, with all ones instead of the word (a valid request word
 *      is never all ones: its return export would be 0xFF).
 *
 * ORDER (examples/jigsaw/DESIGN.md 3.2). An answer is sent in the switch's
 * one transmit order: once the job's first packet is buffered (its read data
 * in), loom_rd asks loom_ingress for a turn (m_rdt), which is queued behind
 * every write the switch took before; it sends only while the turn is its
 * (s_turn), and gives it back (m_done) after the job's last packet or
 * completion. So an answer never passes the device's writes taken before
 * its data. A packet is posted only when all its beats are buffered here
 * (BUF_BEATS), so a response never holds the payload stream waiting on a
 * host read. Packets and the completion are posted under the ack window
 * (win_ok) on the QP owned by qp_pid, through the same sq_wr and payload
 * stream as the ingress.
 *
 * A get into memory (any return but RRET_EXP) is whole lines (loom_rx
 * checks), so its answer is exactly its bytes.
 */
module loom_rd #(
    parameter integer NET_DEST  = 0,
    parameter integer RD_DEST   = 1,
    parameter integer JOB_DEPTH = 512,
    parameter integer RD_AHEAD  = 4,
    parameter integer BUF_BEATS = 128
) (
    input  logic                        aclk,
    input  logic                        aresetn,

    // Jobs (from loom_rx)
    input  logic                        s_job_valid,
    output logic                        s_job_ready,
    input  logic [PID_BITS-1:0]         s_job_pid,
    input  logic [VADDR_BITS-1:0]       s_job_va,
    input  logic [22:0]                 s_job_len,
    input  logic [5:0]                  s_job_lane,
    input  logic [47:0]                 s_job_ret,
    input  logic [63:0]                 s_job_cval,
    input  logic                        s_job_err,

    // The QP owner the responses go out on (CSR RD_CTL)
    input  logic [PID_BITS-1:0]         qp_pid,

    // Host reads (sq_rd) and their data (axis_host_recv[RD_DEST])
    output req_t                        rd_req,
    output logic                        rd_valid,
    input  logic                        rd_ready,
    input  logic [AXI_DATA_BITS-1:0]    s_tdata,
    input  logic [AXI_DATA_BITS/8-1:0]  s_tkeep,
    input  logic                        s_tvalid,
    output logic                        s_tready,

    // Turns in the switch's transmit order (loom_ingress)
    output logic                        m_rdt_valid,
    input  logic                        m_rdt_ready,
    input  logic                        s_turn,
    output logic                        m_done,
    output logic                        netwait,     // something for the stack, not taken

    // sq_wr (through the top-level arbiter) and the ack window
    output req_t                        wr_req,
    output logic                        wr_valid,
    input  logic                        wr_ready,
    input  logic                        win_ok,
    output logic                        rdma_post,

    // Payload out (axis_rreq_send[NET_DEST], through the top-level order mux)
    output logic [AXI_DATA_BITS-1:0]    m_tdata,
    output logic [AXI_DATA_BITS/8-1:0]  m_tkeep,
    output logic                        m_tvalid,
    input  logic                        m_tready,
    output logic                        m_tlast,

    output logic                        busy,

    // Counter pulses
    output logic                        cnt_job,     // a job taken (a read issued, or an err job)
    output logic                        cnt_err,     // an error completion sent
    output logic                        cnt_pkt,     // a response packet posted
    output logic                        cnt_cmp,     // a completion sent (err ones included; none for read answers)
    output logic                        cnt_wait,    // a request waited on the window or sq_wr
    output logic                        cnt_starve   // a packet waited for its read data
);

localparam [7:0] MSG_OP_WRITE_MASKED = 8'd4;   // keep in sync with loom_ingress.sv / loom_rx.sv
localparam [7:0] INLINE_EXP          = 8'hFF;
localparam [7:0] RRET_EXP            = 8'hFE;   // keep in sync with loom_read.sv / loom_rx.sv
localparam integer PKT_BEATS = PMTU_BYTES / 64;
localparam integer JW        = PID_BITS + VADDR_BITS + 23 + 6 + 48 + 64 + 1;
localparam integer CW        = $clog2(BUF_BEATS + 1);

typedef struct packed {
    logic [PID_BITS-1:0]   pid;
    logic [VADDR_BITS-1:0] va;
    logic [22:0]           len;
    logic [5:0]            lane;              // the first byte's lane (its offset in its line, as the requester names it)
    logic [47:0]           ret;
    logic [63:0]           cval;
    logic                  err;
} job_t;

// ---------------------------------------------------------------------------
// Job queue
// ---------------------------------------------------------------------------
logic jq_full, jq_empty, jq_wbusy, jq_rbusy, jq_pop;
job_t jq_out, jq_in;

assign jq_in = '{pid: s_job_pid, va: s_job_va, len: s_job_len, lane: s_job_lane, ret: s_job_ret,
                 cval: s_job_cval, err: s_job_err};
assign s_job_ready = !jq_full && !jq_wbusy;

xpm_fifo_sync #(
    .FIFO_MEMORY_TYPE("block"),
    .FIFO_WRITE_DEPTH(JOB_DEPTH),
    .WRITE_DATA_WIDTH(JW),
    .READ_DATA_WIDTH(JW),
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
) inst_job_fifo (
    .sleep(1'b0), .rst(!aresetn), .wr_clk(aclk),
    .wr_en(s_job_valid && s_job_ready), .din(jq_in),
    .full(jq_full), .overflow(), .wr_rst_busy(jq_wbusy),
    .rd_en(jq_pop), .dout(jq_out), .empty(jq_empty), .underflow(), .rd_rst_busy(jq_rbusy),
    .prog_full(), .wr_data_count(), .prog_empty(), .rd_data_count(),
    .almost_full(), .almost_empty(), .data_valid(), .wr_ack(),
    .injectsbiterr(1'b0), .injectdbiterr(1'b0), .sbiterr(), .dbiterr()
);

// ---------------------------------------------------------------------------
// Stage A: take a job, issue its read (an err job has none), queue it for
// the sender - up to RD_AHEAD jobs ahead
// ---------------------------------------------------------------------------
job_t aq_mem [RD_AHEAD];
logic [$clog2(RD_AHEAD):0] aq_wp, aq_rp;
wire  aq_full  = (aq_wp - aq_rp) == ($clog2(RD_AHEAD)+1)'(RD_AHEAD);
wire  aq_empty = (aq_wp == aq_rp);
job_t aq_head;
assign aq_head = aq_mem[aq_rp[$clog2(RD_AHEAD)-1:0]];

wire  j_avail = !jq_empty && !jq_rbusy && !aq_full;
assign rd_valid = j_avail && !jq_out.err;
assign jq_pop   = j_avail && (jq_out.err || rd_ready);

always_comb begin
    rd_req        = '0;
    rd_req.opcode = LOCAL_READ;
    rd_req.strm   = STRM_HOST;
    rd_req.dest   = RD_DEST;
    rd_req.pid    = jq_out.pid;
    rd_req.vaddr  = jq_out.va;
    rd_req.len    = LEN_BITS'(jq_out.len);
    rd_req.last   = 1'b1;
end

logic aq_pop;
always_ff @(posedge aclk) begin
    if (!aresetn) begin
        aq_wp <= '0;
        aq_rp <= '0;
    end else begin
        if (jq_pop) begin
            aq_mem[aq_wp[$clog2(RD_AHEAD)-1:0]] <= jq_out;
            aq_wp <= aq_wp + 1'b1;
        end
        if (aq_pop) aq_rp <= aq_rp + 1'b1;
    end
end

// ---------------------------------------------------------------------------
// Realigner: each read's bytes, packed from lane 0 as the shell delivers them
// (n = the beat's tkeep, a run from lane 0), onto their lanes: the job's
// first byte goes to its lane; a line goes out each time one is full,
// and the last, partial one when the job's bytes are all in. The reads
// issued, in order (rlq_*): their first lane and bytes.
// ---------------------------------------------------------------------------
logic [5:0]  rlq_s   [RD_AHEAD];
logic [22:0] rlq_len [RD_AHEAD];
logic [$clog2(RD_AHEAD):0] rlq_wp, rlq_rp;
wire  rlq_empty = (rlq_wp == rlq_rp);

logic        rl_act, rl_flush;         // a read's bytes coming; its last line to go out
logic [22:0] rl_left;                  // its bytes still to come
logic [6:0]  rl_f;                     // bytes in rl_c (lanes 0..rl_f-1)
logic [AXI_DATA_BITS-1:0] rl_c;        // the line being filled
logic        bf_s_ready;

logic [6:0]  in_k;                     // bytes in the beat (tkeep)
always_comb begin
    in_k = 7'd64;
    for (int i = 63; i >= 0; i--) if (!s_tkeep[i]) in_k = 7'(i);
end
wire [6:0]  in_n   = (23'(in_k) > rl_left) ? 7'(rl_left) : in_k;
wire [AXI_DATA_BITS-1:0]   in_d = s_tdata & ((in_n >= 7'd64) ? '1 : ~({AXI_DATA_BITS{1'b1}} << {in_n, 3'b000}));
wire [2*AXI_DATA_BITS-1:0] rl_w = {{AXI_DATA_BITS{1'b0}}, in_d} << {rl_f[5:0], 3'b000};
wire [AXI_DATA_BITS-1:0]   rl_a = rl_c | rl_w[AXI_DATA_BITS-1:0];
wire [7:0]  rl_tot = 8'(rl_f) + 8'(in_n);
wire        rl_full = (rl_tot >= 8'd64);
wire [7:0]  rl_f2  = rl_full ? rl_tot - 8'd64 : rl_tot;

assign s_tready = rl_act && !rl_flush && bf_s_ready;
wire   rl_hs    = s_tvalid && s_tready;
wire   rl_out_v = rl_flush || (rl_hs && rl_full);
wire [AXI_DATA_BITS-1:0] rl_out_d = rl_flush ? rl_c : rl_a;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        rlq_wp   <= '0;
        rlq_rp   <= '0;
        rl_act   <= 1'b0;
        rl_flush <= 1'b0;
    end else begin
        if (jq_pop && !jq_out.err) begin
            rlq_s  [rlq_wp[$clog2(RD_AHEAD)-1:0]] <= jq_out.lane;
            rlq_len[rlq_wp[$clog2(RD_AHEAD)-1:0]] <= jq_out.len;
            rlq_wp <= rlq_wp + 1'b1;
        end
        if (!rl_act && !rlq_empty) begin
            rl_act  <= 1'b1;
            rl_left <= rlq_len[rlq_rp[$clog2(RD_AHEAD)-1:0]];
            rl_f    <= 7'(rlq_s[rlq_rp[$clog2(RD_AHEAD)-1:0]]);
            rl_c    <= '0;
            rlq_rp  <= rlq_rp + 1'b1;
        end else if (rl_flush) begin
            if (bf_s_ready) begin
                rl_flush <= 1'b0;
                rl_act   <= 1'b0;
            end
        end else if (rl_hs) begin
            rl_left <= rl_left - 23'(in_n);
            rl_c    <= rl_full ? rl_w[2*AXI_DATA_BITS-1:AXI_DATA_BITS] : rl_a;
            rl_f    <= 7'(rl_f2);
            if (rl_left == 23'(in_n)) begin
                if (rl_f2 != 8'd0) rl_flush <= 1'b1;
                else               rl_act   <= 1'b0;
            end
        end
    end
end

// ---------------------------------------------------------------------------
// Read data buffer: the jobs' lines, in order, across jobs
// ---------------------------------------------------------------------------
logic [AXI_DATA_BITS-1:0] bf_tdata;
logic bf_tvalid, bf_tready;
logic [CW-1:0] bf_cnt;

xpm_fifo_axis #(
    .CLOCKING_MODE("common_clock"),
    .FIFO_MEMORY_TYPE("block"),
    .PACKET_FIFO("false"),
    .FIFO_DEPTH(BUF_BEATS),
    .TDATA_WIDTH(AXI_DATA_BITS),
    .USE_ADV_FEATURES("0000")
) inst_buf (
    .s_aresetn(aresetn), .s_aclk(aclk), .m_aclk(aclk),
    .s_axis_tvalid(rl_out_v), .s_axis_tready(bf_s_ready),
    .s_axis_tdata(rl_out_d), .s_axis_tstrb('0), .s_axis_tkeep('1),
    .s_axis_tlast(1'b0), .s_axis_tid('0), .s_axis_tdest('0), .s_axis_tuser('0),
    .m_axis_tvalid(bf_tvalid), .m_axis_tready(bf_tready),
    .m_axis_tdata(bf_tdata), .m_axis_tstrb(), .m_axis_tkeep(),
    .m_axis_tlast(), .m_axis_tid(), .m_axis_tdest(), .m_axis_tuser(),
    .prog_full_axis(), .wr_data_count_axis(), .almost_full_axis(),
    .prog_empty_axis(), .rd_data_count_axis(), .almost_empty_axis(),
    .injectsbiterr_axis(1'b0), .injectdbiterr_axis(1'b0),
    .sbiterr_axis(), .dbiterr_axis()
);

wire bf_push = rl_out_v && bf_s_ready;
wire bf_pop  = bf_tvalid && bf_tready;
always_ff @(posedge aclk) begin
    if (!aresetn) bf_cnt <= '0;
    else          bf_cnt <= bf_cnt + CW'(bf_push) - CW'(bf_pop);
end

// ---------------------------------------------------------------------------
// Stage B: the head job's packets (its lines), then its completion (a masked
// write: header, then the line holding the word)
// ---------------------------------------------------------------------------
typedef enum logic [3:0] { S_IDLE, S_TURN, S_GO, S_WAIT, S_REQ, S_DATA, S_CREQ, S_CHDR, S_CDATA } sstate_t;
sstate_t st;
job_t    cur;
logic [22:0] off;              // bytes sent of cur
logic [6:0]  d_left;           // beats left in the packet being sent

wire [23:0] c_span = 24'(cur.lane) + 24'(cur.len) + 24'd63;
wire [22:0] alen   = {c_span[22:6], 6'b0};    // the lines cur's bytes fall in
wire [22:0] left   = alen - off;
wire [12:0] plen   = (left > 23'(PMTU_BYTES)) ? 13'(PMTU_BYTES) : 13'(left);
wire [6:0]  pbeats = 7'(plen >> 6);

assign aq_pop = (st == S_IDLE) && !aq_empty;

always_ff @(posedge aclk) begin
    if (!aresetn) st <= S_IDLE;
    else case (st)
        S_IDLE: if (!aq_empty) begin
            cur <= aq_head;
            off <= '0;
            st  <= S_TURN;
        end
        // a turn, once the first packet (or, for an err job, nothing) is
        // buffered; then wait for it
        S_TURN: if (m_rdt_valid && m_rdt_ready) st <= S_GO;
        S_GO:   if (s_turn) st <= cur.err ? S_CREQ : S_REQ;
        S_WAIT: if (bf_cnt >= CW'(pbeats)) st <= S_REQ;
        S_REQ: if (wr_valid && wr_ready) begin
            d_left <= pbeats;
            st     <= S_DATA;
        end
        S_DATA: if (bf_pop) begin
            d_left <= d_left - 1'b1;
            if (d_left == 7'd1) begin
                off <= off + 23'(plen);
                st  <= (left != 23'(plen)) ? S_WAIT : (cur.ret[47:40] == RRET_EXP) ? S_IDLE : S_CREQ;
            end
        end
        S_CREQ: if (wr_valid && wr_ready) st <= S_CHDR;
        S_CHDR: if (m_tready) st <= S_CDATA;
        S_CDATA: if (m_tready) st <= S_IDLE;
        default: st <= S_IDLE;
    endcase
end

always_comb begin
    wr_req        = '0;
    wr_req.opcode = RC_RDMA_WRITE_ONLY;
    wr_req.strm   = STRM_RDMA;
    wr_req.mode   = 1'b1;              // RDMA_MODE_RAW: one request, one packet
    wr_req.rdma   = 1'b1;
    wr_req.remote = 1'b1;
    wr_req.actv   = 1'b1;
    wr_req.dest   = NET_DEST;
    wr_req.pid    = qp_pid;
    wr_req.last   = 1'b1;
    if (st == S_CREQ) begin
        wr_req.vaddr = {INLINE_EXP, 40'd0};
        wr_req.len   = LEN_BITS'(128);
    end else begin
        wr_req.vaddr = VADDR_BITS'(cur.ret) + VADDR_BITS'(off);
        wr_req.len   = LEN_BITS'(plen);
    end
end
assign wr_valid  = ((st == S_REQ) || (st == S_CREQ)) && win_ok && s_turn;
assign m_rdt_valid = (st == S_TURN) && (cur.err || (bf_cnt >= CW'(pbeats)));
assign m_done      = ((st == S_DATA) && bf_pop && (d_left == 7'd1) && (left == 23'(plen)) &&
                      (cur.ret[47:40] == RRET_EXP)) ||
                     ((st == S_CDATA) && m_tready);
assign netwait     = (((st == S_REQ) || (st == S_CREQ)) && !(wr_valid && wr_ready)) ||
                     ((st == S_DATA) && bf_tvalid && !m_tready) ||
                     (((st == S_CHDR) || (st == S_CDATA)) && !m_tready);
assign rdma_post = wr_valid && wr_ready;

// Completion: a masked write of 8 B {header: lane0 op WRITE_MASKED, len 64;
// lane1 return reference + alen; lane2 mask 0xFF} {line: lane 0 the request
// word, or all ones for an err job}
wire [63:0] c_q0 = {28'd0, 28'd64, MSG_OP_WRITE_MASKED};
wire [63:0] c_q1 = {16'd0, cur.ret + 48'(alen)};
wire [63:0] c_q2 = 64'hFF;
wire [63:0] c_d  = cur.err ? 64'hFFFF_FFFF_FFFF_FFFF : cur.cval;

assign bf_tready = (st == S_DATA) && m_tready;

always_comb begin
    m_tdata  = (st == S_CHDR)  ? {{(AXI_DATA_BITS-192){1'b0}}, c_q2, c_q1, c_q0} :
               (st == S_CDATA) ? {{(AXI_DATA_BITS-64){1'b0}}, c_d} : bf_tdata;
    m_tkeep  = '1;
    m_tlast  = (st == S_CDATA) || ((st == S_DATA) && (d_left == 7'd1));
    m_tvalid = (st == S_CHDR) || (st == S_CDATA) || ((st == S_DATA) && bf_tvalid);
end

assign busy = !jq_empty || !aq_empty || (st != S_IDLE) || (bf_cnt != '0) || rl_act || !rlq_empty;

assign cnt_job    = jq_pop;
assign cnt_err    = (st == S_CDATA) && m_tready && cur.err;
assign cnt_pkt    = (st == S_REQ) && rdma_post;
assign cnt_cmp    = (st == S_CDATA) && m_tready;
assign cnt_wait   = ((st == S_REQ) || (st == S_CREQ)) && !(wr_valid && wr_ready);
assign cnt_starve = (st == S_WAIT) && (bf_cnt < CW'(pbeats));

endmodule
