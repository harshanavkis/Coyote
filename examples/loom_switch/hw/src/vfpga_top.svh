/**
 * Loom switch vFPGA top
 *
 * One data path: everything that writes into a window - the V80 copy
 * engine peer-to-peer, the host CPU through its write-combining mapping -
 * arrives on axi_udata, and loom_ingress turns it into local writes or
 * self-describing RDMA packets by binding (loom_table): each rdma packet's
 * RETH names {far export index, offset}. loom_rx lands every incoming
 * packet on its own, inside this host's exports (loom_exports). loom_ctrl
 * is the CSR page (window and export programming, ack window, counters).
 *
 * Streams: the ingress sends on axis_host_send[0] and axis_rreq_send[0];
 * loom_rx lands on axis_host_send[1] (wr_req.dest 1) - a separate queue,
 * credits and FIFO in the shell for each. They share sq_wr, loom_rx first,
 * as in examples/loom (see its vfpga_top.svh for why, and for the arbiter's
 * known defect 2, which carries over); loom_rx keeps at most RX_CTL (CSR 76)
 * landings in the shell, so one that waits for the driver (a TLB miss) never
 * holds sq_wr from the ingress (loom_rx LIMIT, DESIGN.md 38). The rdma route is one transmit order
 * (jigsaw/DESIGN.md 3.2): the ingress's queue, in which loom_rd's
 * answers take turns (rd_turn).
 *
 * Reads: whatever reads the uwin (a CPU load, a copy engine's DMA read)
 * reads what the window is bound to. loom_read takes axi_udata's AR and R:
 * a read of an rdma window becomes a get request, sent by loom_ingress in
 * its queue order; the far loom_rx makes it a job for loom_rd, which reads
 * on sq_rd / axis_host_recv[1] and writes the lines back as one rdma packet
 * (a rejected get: an error store); this side's loom_rx hands those to
 * loom_read's region buffer, and loom_read answers R. Reads that continue
 * each other are fetched ahead in pages (loom_read's read-ahead). loom_rd shares sq_wr (after
 * loom_rx, in its turns in the ingress's queue), the ack window and
 * axis_rreq_send[0] with the ingress; the payload stream follows the order
 * the two's requests were taken.
 */

// ---------------------------------------------------------------------------
// ctrl -> table
// ---------------------------------------------------------------------------
// The uwin is the upper half of the bypass BAR (cr_ctrl.tcl, BPSS_BAR_BITS; one region): its offsets are the
// address's low UWIN_BITS bits (28-bit BAR: 27 bits, 128 MiB). A window is any range of it, so a window's
// offsets have UWIN_BITS bits, its length UWIN_BITS + 1 (a window may be the whole uwin), its end
// (ustart + len) UWIN_BITS + 2. Transfer lengths stay LEN_BITS (packets are at most 4 KiB).
localparam integer UWIN_BITS = AXI_BPSS_BAR_BITS - 1;
logic                   tbl_commit;
logic [3:0]             tbl_idx;
logic                   tbl_valid, tbl_route;
logic [PID_BITS-1:0]    tbl_pid, tbl_dst_pid;
logic [VADDR_BITS-1:0]  tbl_base;
logic [UWIN_BITS:0]     tbl_len;
logic [UWIN_BITS-1:0]   tbl_ustart;

/* verilator lint_off UNUSED */
logic [VADDR_BITS-1:0]  rdma_staging_va;     // CSR 16, unused: each packet's RETH is its own reference
/* verilator lint_on UNUSED */
logic [3:0]             rx_land_max;         // CSR 76 RX_CTL: landings loom_rx keeps in the shell (loom_rx LIMIT)
logic [7:0]             tx_window;
logic [PID_BITS-1:0]    rd_qp_pid;
logic                   rd_ra_off, rd_ra_early, rd_ra_drain;
logic [5:0]             rd_ra_dmax, rd_ra_d0;

// table -> ingress
logic [UWIN_BITS-1:0]   ua_addr;
logic                   ua_hit, ua_route;
logic [3:0]             ua_idx;
logic [PID_BITS-1:0]    ua_pid, ua_dst_pid;
logic [VADDR_BITS-1:0]  ua_base;
logic [UWIN_BITS-1:0]   ua_ustart;
logic [UWIN_BITS+1:0]   ua_end;
logic                   ua_ce1, ua_ce2;

// table -> loom_read
logic [UWIN_BITS-1:0]   ub_addr;
logic                   ub_ce1, ub_ce2, ub_hit, ub_route;
logic [PID_BITS-1:0]    ub_pid;
logic [VADDR_BITS-1:0]  ub_base;
logic [UWIN_BITS-1:0]   ub_ustart;
logic [UWIN_BITS+1:0]   ub_end;

// loom_read <-> loom_ingress (get requests) and loom_rx (answers)
localparam integer N_RD_SLOTS = 64;                     // reads in flight
localparam integer N_RD_BLK   = 32;                     // read-ahead blocks (4 KiB each)
localparam integer N_RD_REG   = N_RD_SLOTS + N_RD_BLK;  // answer regions: slots, then blocks
logic                   get_valid, get_ready;
logic [PID_BITS-1:0]    get_pid;
logic [VADDR_BITS-1:0]  get_ref;
logic [63:0]            get_word;
logic                   land_valid, rcmp_valid, rcmp_err;
logic [$clog2(N_RD_REG)+5:0]   land_line;
logic [AXI_DATA_BITS-1:0]      land_data;
logic [$clog2(N_RD_REG)-1:0]   rcmp_slot;
logic cnt_rdw_read, cnt_rdw_done, cnt_rdw_fail, cnt_rdw_far_err, cnt_rdw_slot_wait, cnt_rdw_stray;
logic cnt_ra_read, cnt_ra_block, cnt_ra_start;
logic cnt_ra_drop_read, cnt_ra_drop_store, cnt_ra_drop_pkt, cnt_ra_drop_write;
/* verilator lint_off UNUSED */
logic rdw_busy;
/* verilator lint_on UNUSED */

// ---------------------------------------------------------------------------
// Ack window: rdma packets and stores posted by the ingress and loom_rd and
// not yet acknowledged. cq_wr with remote set is one ack per packet
// (req_t.last is what gates it; every rdma request has last = 1). loom_rx's
// landings complete on cq_wr too, with remote clear.
// ---------------------------------------------------------------------------
wire         ack_valid = cq_wr.valid && cq_wr.data.remote;
logic        ing_post, rd_post;
wire         rdma_post = ing_post || rd_post;      // one sq_wr: never both
logic [15:0] tx_inflight;
wire         win_ok = (tx_window == 8'd0) || (tx_inflight < {8'd0, tx_window});

always_ff @(posedge aclk) begin
    if (!aresetn) tx_inflight <= 16'd0;
    else if (rdma_post && !ack_valid) tx_inflight <= tx_inflight + 16'd1;
    else if (ack_valid && !rdma_post && (tx_inflight != 16'd0)) tx_inflight <= tx_inflight - 16'd1;
end

// ---------------------------------------------------------------------------
// Producers' shell-side signals
// ---------------------------------------------------------------------------
req_t ing_wr_req, rx_wr_req;
logic ing_wr_valid, rx_wr_valid;

logic [AXI_DATA_BITS-1:0]   ing_host_tdata, ing_net_tdata, rx_tdata;
logic [AXI_DATA_BITS/8-1:0] ing_host_tkeep, ing_net_tkeep, rx_tkeep;
logic ing_host_tvalid, ing_host_tlast, ing_net_tvalid, ing_net_tlast, rx_tvalid, rx_tlast;
logic ing_net_tready, rd_tready;   // axis_rreq_send[0].tready, to whichever's turn it is

logic cnt_ing_burst, cnt_ing_drop, cnt_ing_pkt_local, cnt_ing_pkt_rdma;
logic cnt_ing_store, cnt_ing_store_drop, cnt_ing_flush, cnt_ing_win_wait, cnt_ing_req_wait;
logic [13:0] cnt_ing_dbg;
logic cnt_rx_fwd, cnt_rx_drop, cnt_rx_orphan, rx_cnt_move, rx_cnt_starve, rx_cnt_stall;
logic rx_cnt_bp, rx_cnt_req, rx_cnt_fifo_full;
logic rx_cnt_pkt, rx_cnt_store, rx_cnt_post_wait, rx_cnt_at_limit, rx_cnt_pkt_wait, rx_cnt_rq_ovfl, rx_cnt_ord_wait;
logic cnt_ing_rdma_full, cnt_ing_rdma_flush, cnt_ing_rdma_cut, cnt_ing_get;
logic cnt_ing_drain, ing_win_drain;   // DRAIN (loom_ingress): rdma messages dropped, draining
logic [31:0] drain_cycles;            // its threshold (loom_ctrl DRAIN_CTL)
logic [15:0] ord_quiet, ord_delay;    // loom_ctrl ORD_CTL (jigsaw U4 / U2 diagnosis)
logic        cnt_ord_busy, cnt_ord_qwait, cnt_ord_dwait;

// loom_rd: its requests, its payload, and loom_rx's jobs for it
req_t rd_wr_req;
logic rd_wr_valid;
logic [AXI_DATA_BITS-1:0]   rd_tdata;
logic [AXI_DATA_BITS/8-1:0] rd_tkeep;
logic rd_tvalid, rd_tlast;
logic                  job_valid, job_ready, job_err;
logic [PID_BITS-1:0]   job_pid;
logic [VADDR_BITS-1:0] job_va;
logic [22:0]           job_len;
logic [5:0]            job_lane;
logic [47:0]           job_ret;
logic [63:0]           job_cval;
logic cnt_rd_job, cnt_rd_err, cnt_rd_pkt, cnt_rd_cmp, cnt_rd_wait, cnt_rd_starve;
logic rdt_valid, rdt_ready, rd_turn, rd_done, rd_netwait;   // loom_rd's turns in the ingress's queue
/* verilator lint_off UNUSED */
logic rd_busy;
/* verilator lint_on UNUSED */

// ctrl -> exports, and loom_rx's two lookups
logic                   exp_commit, exp_valid;
logic [7:0]             exp_idx;
logic [PID_BITS-1:0]    exp_pid;
logic [VADDR_BITS-1:0]  exp_base;
logic [39:0]            exp_len;
logic [7:0]             xa_idx, xb_idx;
logic                   xa_hit, xb_hit;
logic [PID_BITS-1:0]    xa_pid, xb_pid;
logic [VADDR_BITS-1:0]  xa_base, xb_base;
logic [39:0]            xa_len, xb_len;
logic cnt_wr_wait_local, cnt_wr_wait_rdma, cnt_wr_blk_ing, cnt_wr_blk_rx;

// Stamps (stamp_rec, CSR words 224-240; points in loom_ctrl's map)
localparam integer N_ST = 9, ST_DEPTH = 4096;
logic                        st_arm;
logic [3:0]                  st_pt;
logic [$clog2(ST_DEPTH)-1:0] st_idx;
logic [31:0]                 st_data, st_now;
logic [N_ST-1:0][31:0]       st_cnt;
/* verilator lint_off UNUSED */
logic rx_busy;
/* verilator lint_on UNUSED */

// Registered host streams, as examples/loom
AXI4SR axis_wr (.*);
axisr_reg inst_reg_wr    (.aclk(aclk), .aresetn(aresetn),
                          .s_axis(axis_wr), .m_axis(axis_host_send[0]));
AXI4SR axis_wr_rx (.*);
axisr_reg inst_reg_wr_rx (.aclk(aclk), .aresetn(aresetn),
                          .s_axis(axis_wr_rx), .m_axis(axis_host_send[1]));

// sq_wr: loom_rx's request when it has one; else the ingress's, or loom_rd's
// in its turn (the ingress's queue decides whose: never both)
logic rx_takes_wr, sel_rd;
assign rx_takes_wr = rx_wr_valid;
assign sel_rd      = rd_turn;

// ---------------------------------------------------------------------------
// Modules
// ---------------------------------------------------------------------------
loom_ctrl #(.N_Y(16), .UWIN_BITS(UWIN_BITS)) inst_loom_ctrl (
    .aclk(aclk), .aresetn(aresetn), .axi_ctrl(axi_ctrl),
    .tbl_commit(tbl_commit), .tbl_idx(tbl_idx), .tbl_valid(tbl_valid),
    .tbl_route(tbl_route), .tbl_pid(tbl_pid), .tbl_dst_pid(tbl_dst_pid),
    .tbl_base(tbl_base), .tbl_len(tbl_len), .tbl_ustart(tbl_ustart),
    .rdma_staging_va(rdma_staging_va), .tx_window(tx_window), .rx_land_max(rx_land_max),
    .rd_qp_pid(rd_qp_pid), .rd_ra_off(rd_ra_off), .rd_ra_early(rd_ra_early), .rd_ra_drain(rd_ra_drain), .rd_ra_dmax(rd_ra_dmax), .rd_ra_d0(rd_ra_d0), .drain_cycles(drain_cycles),
    .ord_quiet(ord_quiet), .ord_delay(ord_delay),
    .cnt_ord_busy(cnt_ord_busy), .cnt_ord_qwait(cnt_ord_qwait), .cnt_ord_dwait(cnt_ord_dwait),
    .exp_commit(exp_commit), .exp_idx(exp_idx), .exp_valid(exp_valid), .exp_pid(exp_pid),
    .exp_base(exp_base), .exp_len(exp_len),
    .tx_inflight(tx_inflight), .cnt_tx_ack(ack_valid),
    .cnt_tx_winfull(cnt_ing_win_wait), .cnt_tx_reqwait(cnt_ing_req_wait),
    .cnt_wr_wait_local(cnt_wr_wait_local), .cnt_wr_wait_rdma(cnt_wr_wait_rdma),
    .cnt_wr_blk_ing(cnt_wr_blk_ing), .cnt_wr_blk_rx(cnt_wr_blk_rx),
    .cnt_rx_fwd(cnt_rx_fwd), .cnt_rx_drop(cnt_rx_drop), .cnt_rx_orphan(cnt_rx_orphan),
    .cnt_rx_move(rx_cnt_move), .cnt_rx_starve(rx_cnt_starve), .cnt_rx_stall(rx_cnt_stall),
    .cnt_rx_bp(rx_cnt_bp), .cnt_rx_req(rx_cnt_req), .cnt_rx_fifo_full(rx_cnt_fifo_full),
    .cnt_hout_move(dbg_host_out[0]), .cnt_hout_bp(dbg_host_out[1]), .cnt_hreq_bp(dbg_host_out[2]),
    .cnt_ing_burst(cnt_ing_burst), .cnt_ing_drop(cnt_ing_drop),
    .cnt_ing_pkt_local(cnt_ing_pkt_local), .cnt_ing_pkt_rdma(cnt_ing_pkt_rdma),
    .cnt_ing_store(cnt_ing_store), .cnt_ing_store_drop(cnt_ing_store_drop),
    .cnt_ing_flush(cnt_ing_flush), .cnt_ing_dbg(cnt_ing_dbg),
    // words 112+ (and their longest runs at 144+), in loom_ctrl's list
    .cnt_x({cnt_rd_starve, cnt_rd_wait, cnt_rd_cmp, cnt_rd_pkt, cnt_rd_err, cnt_rd_job,
            cnt_ing_drain, cnt_ing_get,
            dbg_host_out[14:10], dbg_host_out[16:15], dbg_host_out[9:3],
            cnt_ing_rdma_cut, cnt_ing_rdma_flush, cnt_ing_rdma_full,
            rx_cnt_rq_ovfl, rx_cnt_pkt_wait, rx_cnt_at_limit, rx_cnt_post_wait,
            cnt_rx_drop, rx_cnt_store, rx_cnt_pkt}),
    // words 192+
    .cnt_y({ing_win_drain, rx_cnt_ord_wait, cnt_ra_drop_write, cnt_ra_drop_pkt, cnt_ra_drop_store, cnt_ra_drop_read,
            cnt_ra_start, cnt_ra_block, cnt_ra_read,
            land_valid, cnt_rdw_stray, cnt_rdw_slot_wait, cnt_rdw_far_err, cnt_rdw_fail,
            cnt_rdw_done, cnt_rdw_read}),
    .st_arm(st_arm), .st_pt(st_pt), .st_idx(st_idx), .st_data(st_data), .st_cnt(st_cnt), .st_now(st_now)
);

loom_exports inst_loom_exports (
    .aclk(aclk), .aresetn(aresetn),
    .commit(exp_commit), .prog_idx(exp_idx), .prog_valid(exp_valid), .prog_pid(exp_pid),
    .prog_base(exp_base), .prog_len(exp_len),
    .a_idx(xa_idx), .a_hit(xa_hit), .a_pid(xa_pid), .a_base(xa_base), .a_len(xa_len),
    .b_idx(xb_idx), .b_hit(xb_hit), .b_pid(xb_pid), .b_base(xb_base), .b_len(xb_len)
);

loom_table #(.UWIN_BITS(UWIN_BITS)) inst_loom_table (
    .aclk(aclk), .aresetn(aresetn),
    .commit(tbl_commit), .prog_idx(tbl_idx), .prog_valid(tbl_valid),
    .prog_route(tbl_route), .prog_pid(tbl_pid), .prog_dst_pid(tbl_dst_pid),
    .prog_base(tbl_base), .prog_len(tbl_len), .prog_ustart(tbl_ustart),
    // no aperture: the index lookup is unused
    .lu_idx(4'd0), .lu_valid(), .lu_route(), .lu_pid(), .lu_dst_pid(), .lu_base(), .lu_len(),
    .ua_ce1(ua_ce1), .ua_ce2(ua_ce2),
    .ua_addr(ua_addr), .ua_hit(ua_hit), .ua_idx(ua_idx), .ua_route(ua_route),
    .ua_pid(ua_pid), .ua_dst_pid(ua_dst_pid), .ua_base(ua_base),
    .ua_ustart(ua_ustart), .ua_end(ua_end),
    .ub_ce1(ub_ce1), .ub_ce2(ub_ce2), .ub_addr(ub_addr), .ub_hit(ub_hit), .ub_route(ub_route),
    .ub_pid(ub_pid), .ub_base(ub_base), .ub_ustart(ub_ustart), .ub_end(ub_end)
);

loom_ingress #(.HOST_DEST(0), .NET_DEST(0), .UWIN_BITS(UWIN_BITS)) inst_loom_ingress (
    .aclk(aclk), .aresetn(aresetn), .axi_udata(axi_udata),
    .ua_ce1(ua_ce1), .ua_ce2(ua_ce2),
    .ua_addr(ua_addr), .ua_hit(ua_hit), .ua_route(ua_route), .ua_pid(ua_pid),
    .ua_dst_pid(ua_dst_pid), .ua_base(ua_base), .ua_ustart(ua_ustart),
    .ua_end(ua_end), .ua_idx(ua_idx),
    .s_get_valid(get_valid), .s_get_ready(get_ready), .s_get_pid(get_pid),
    .s_get_ref(get_ref), .s_get_word(get_word),
    .s_rdt_valid(rdt_valid), .s_rdt_ready(rdt_ready), .rd_turn(rd_turn), .rd_done(rd_done),
    .rd_netwait(rd_netwait),
    .wr_req(ing_wr_req), .wr_valid(ing_wr_valid),
    .wr_ready(sq_wr.ready && !rx_takes_wr && !sel_rd),
    .win_ok(win_ok), .rdma_post(ing_post), .win_drain(ing_win_drain), .drain_cycles(drain_cycles),
    .rd_quiet(ord_quiet), .cnt_rd_busy(cnt_ord_busy), .cnt_rd_qwait(cnt_ord_qwait),
    .m_host_tdata(ing_host_tdata), .m_host_tkeep(ing_host_tkeep),
    .m_host_tvalid(ing_host_tvalid), .m_host_tready(axis_wr.tready),
    .m_host_tlast(ing_host_tlast),
    .m_net_tdata(ing_net_tdata), .m_net_tkeep(ing_net_tkeep),
    .m_net_tvalid(ing_net_tvalid), .m_net_tready(ing_net_tready),
    .m_net_tlast(ing_net_tlast),
    .cnt_burst(cnt_ing_burst), .cnt_drop(cnt_ing_drop),
    .cnt_pkt_local(cnt_ing_pkt_local), .cnt_pkt_rdma(cnt_ing_pkt_rdma),
    .cnt_store(cnt_ing_store), .cnt_store_drop(cnt_ing_store_drop),
    .cnt_flush(cnt_ing_flush),
    .cnt_win_wait(cnt_ing_win_wait), .cnt_req_wait(cnt_ing_req_wait),
    .cnt_rdma_full(cnt_ing_rdma_full), .cnt_rdma_flush(cnt_ing_rdma_flush),
    .cnt_rdma_cut(cnt_ing_rdma_cut),
    .cnt_get(cnt_ing_get), .cnt_drain(cnt_ing_drain),
    .cnt_dbg(cnt_ing_dbg)
);

// ---------------------------------------------------------------------------
// Ingress FIFO in front of loom_rx: decouples the host write path from the
// RoCE receive path. 4096 beats (64 packets, URAM; init_ip.tcl) so the
// sender's ack window fits while the host write path is slower than the
// wire: with 512 beats (8 packets) under a 16-packet window, a slow landing
// (the V80's window) made the stack lose packets -> go-back-N retransmits.
// ---------------------------------------------------------------------------
logic [511:0] rxf_tdata;
logic [63:0]  rxf_tkeep;
logic         rxf_tvalid, rxf_tready, rxf_tlast;

axis_data_fifo_rx4096 inst_rx_ingress_fifo (
    .s_axis_aclk(aclk), .s_axis_aresetn(aresetn),
    .s_axis_tdata(axis_rrsp_recv[0].tdata),
    .s_axis_tkeep(axis_rrsp_recv[0].tkeep),
    .s_axis_tvalid(axis_rrsp_recv[0].tvalid),
    .s_axis_tready(axis_rrsp_recv[0].tready),
    .s_axis_tlast(axis_rrsp_recv[0].tlast),
    .m_axis_tdata(rxf_tdata),
    .m_axis_tkeep(rxf_tkeep),
    .m_axis_tvalid(rxf_tvalid),
    .m_axis_tready(rxf_tready),
    .m_axis_tlast(rxf_tlast)
);
assign rx_cnt_fifo_full = axis_rrsp_recv[0].tvalid && !axis_rrsp_recv[0].tready;

loom_rx #(.N_SLOTS(N_RD_REG)) inst_loom_rx (
    .aclk(aclk), .aresetn(aresetn),
    .rq_req(rq_wr.data), .rq_valid(rq_wr.valid), .rq_ready(rq_wr.ready),
    .xa_idx(xa_idx), .xa_hit(xa_hit), .xa_pid(xa_pid), .xa_base(xa_base), .xa_len(xa_len),
    .xb_idx(xb_idx), .xb_hit(xb_hit), .xb_pid(xb_pid), .xb_base(xb_base), .xb_len(xb_len),
    .wr_req(rx_wr_req), .wr_valid(rx_wr_valid),
    .wr_ready(sq_wr.ready),
    .m_job_valid(job_valid), .m_job_ready(job_ready), .m_job_pid(job_pid), .m_job_va(job_va),
    .m_job_len(job_len), .m_job_lane(job_lane), .m_job_ret(job_ret), .m_job_cval(job_cval), .m_job_err(job_err),
    .s_hcmp(cq_wr.valid && !cq_wr.data.remote && (cq_wr.data.dest == 1)), .land_max(rx_land_max),
    .rel_delay(ord_delay), .cnt_rel_dwait(cnt_ord_dwait),
    .m_land_valid(land_valid), .m_land_line(land_line), .m_land_data(land_data),
    .m_cmp_valid(rcmp_valid), .m_cmp_slot(rcmp_slot), .m_cmp_err(rcmp_err),
    .s_tdata(rxf_tdata), .s_tkeep(rxf_tkeep),
    .s_tvalid(rxf_tvalid), .s_tready(rxf_tready),
    .s_tlast(rxf_tlast),
    .m_tdata(rx_tdata), .m_tkeep(rx_tkeep), .m_tvalid(rx_tvalid),
    .m_tready(axis_wr_rx.tready), .m_tlast(rx_tlast),
    .busy(rx_busy),
    .cnt_rx_move(rx_cnt_move), .cnt_rx_starve(rx_cnt_starve),
    .cnt_rx_stall(rx_cnt_stall), .cnt_rx_bp(rx_cnt_bp), .cnt_rx_req(rx_cnt_req),
    .cnt_rx_fwd(cnt_rx_fwd), .cnt_rx_drop(cnt_rx_drop),
    .cnt_rx_orphan(cnt_rx_orphan),
    .cnt_rx_pkt(rx_cnt_pkt), .cnt_rx_store(rx_cnt_store), .cnt_rx_post_wait(rx_cnt_post_wait),
    .cnt_rx_at_limit(rx_cnt_at_limit), .cnt_rx_pkt_wait(rx_cnt_pkt_wait),
    .cnt_rx_rq_ovfl(rx_cnt_rq_ovfl), .cnt_rx_ord_wait(rx_cnt_ord_wait)
);

// 32 host reads ahead: a peer copy engine's get arrives as 256 B reads, up
// to 32 in flight (the shell's read acceptance), one job each
loom_rd #(.NET_DEST(0), .RD_DEST(1), .RD_AHEAD(32), .BUF_BEATS(512)) inst_loom_rd (
    .aclk(aclk), .aresetn(aresetn),
    .s_job_valid(job_valid), .s_job_ready(job_ready), .s_job_pid(job_pid), .s_job_va(job_va),
    .s_job_len(job_len), .s_job_lane(job_lane), .s_job_ret(job_ret), .s_job_cval(job_cval), .s_job_err(job_err),
    .qp_pid(rd_qp_pid),
    .m_rdt_valid(rdt_valid), .m_rdt_ready(rdt_ready), .s_turn(rd_turn), .m_done(rd_done), .netwait(rd_netwait),
    .rd_req(sq_rd.data), .rd_valid(sq_rd.valid), .rd_ready(sq_rd.ready),
    .s_tdata(axis_host_recv[1].tdata), .s_tkeep(axis_host_recv[1].tkeep), .s_tvalid(axis_host_recv[1].tvalid),
    .s_tready(axis_host_recv[1].tready),
    .wr_req(rd_wr_req), .wr_valid(rd_wr_valid),
    .wr_ready(sq_wr.ready && !rx_takes_wr && sel_rd),
    .win_ok(win_ok), .rdma_post(rd_post),
    .m_tdata(rd_tdata), .m_tkeep(rd_tkeep), .m_tvalid(rd_tvalid), .m_tready(rd_tready),
    .m_tlast(rd_tlast),
    .busy(rd_busy),
    .cnt_job(cnt_rd_job), .cnt_err(cnt_rd_err), .cnt_pkt(cnt_rd_pkt), .cnt_cmp(cnt_rd_cmp),
    .cnt_wait(cnt_rd_wait), .cnt_starve(cnt_rd_starve)
);

// Reads on the uwin (read-ahead: dropped by any landing here or write into
// the uwin, DESIGN.md 17)
loom_read #(.N_SLOTS(N_RD_SLOTS), .N_BLK(N_RD_BLK), .UWIN_BITS(UWIN_BITS)) inst_loom_read (
    .aclk(aclk), .aresetn(aresetn),
    .s_araddr(axi_udata.araddr[UWIN_BITS-1:0]), .s_arlen(axi_udata.arlen), .s_arsize(axi_udata.arsize),
    .s_arburst(axi_udata.arburst), .s_arid(axi_udata.arid),
    .s_arvalid(axi_udata.arvalid), .s_arready(axi_udata.arready),
    .s_rdata(axi_udata.rdata), .s_rresp(axi_udata.rresp), .s_rlast(axi_udata.rlast),
    .s_rid(axi_udata.rid), .s_rvalid(axi_udata.rvalid), .s_rready(axi_udata.rready),
    .ub_ce1(ub_ce1), .ub_ce2(ub_ce2), .ub_addr(ub_addr), .ub_hit(ub_hit), .ub_route(ub_route),
    .ub_pid(ub_pid), .ub_base(ub_base), .ub_ustart(ub_ustart), .ub_end(ub_end),
    .m_get_valid(get_valid), .m_get_ready(get_ready), .m_get_pid(get_pid),
    .m_get_ref(get_ref), .m_get_word(get_word),
    .s_land_valid(land_valid), .s_land_line(land_line), .s_land_data(land_data),
    .s_cmp_valid(rcmp_valid), .s_cmp_slot(rcmp_slot), .s_cmp_err(rcmp_err),
    .ra_off(rd_ra_off), .ra_early(rd_ra_early), .ra_dmax(rd_ra_dmax), .ra_d0(rd_ra_d0), .ra_drain(rd_ra_drain),
    .s_drop_store(rx_cnt_store), .s_drop_pkt(rx_cnt_pkt),
    .s_drop_write(axi_udata.awvalid && axi_udata.awready),
    .busy(rdw_busy),
    .cnt_read(cnt_rdw_read), .cnt_done(cnt_rdw_done), .cnt_fail(cnt_rdw_fail),
    .cnt_far_err(cnt_rdw_far_err), .cnt_slot_wait(cnt_rdw_slot_wait), .cnt_stray(cnt_rdw_stray),
    .cnt_ra_read(cnt_ra_read), .cnt_ra_block(cnt_ra_block), .cnt_ra_start(cnt_ra_start),
    .cnt_ra_drop_read(cnt_ra_drop_read), .cnt_ra_drop_store(cnt_ra_drop_store),
    .cnt_ra_drop_pkt(cnt_ra_drop_pkt), .cnt_ra_drop_write(cnt_ra_drop_write)
);

// ---------------------------------------------------------------------------
// Shared sq_wr, and the streams
// ---------------------------------------------------------------------------
always_comb begin
    sq_wr.data  = rx_takes_wr ? rx_wr_req : (sel_rd ? rd_wr_req : ing_wr_req);
    sq_wr.valid = rx_wr_valid || ing_wr_valid || rd_wr_valid;
end

// RDMA payload order: the stack pairs payload with requests in the order it
// took them, so axis_rreq_send[0] carries the ingress's and loom_rd's
// packets in the order their requests were taken (each sends one packet's
// beats, tlast on the last, after its request and before its next one)
logic       no_mem [4];
logic [2:0] no_wp, no_rp;
wire        no_empty = (no_wp == no_rp);
wire        no_rd    = no_mem[no_rp[1:0]];
wire        net_take = sq_wr.valid && sq_wr.ready && !rx_takes_wr && (sel_rd || (sq_wr.data.strm == STRM_RDMA));
wire        net_done = axis_rreq_send[0].tvalid && axis_rreq_send[0].tready && axis_rreq_send[0].tlast;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        no_wp <= '0;
        no_rp <= '0;
    end else begin
        if (net_take) begin
            no_mem[no_wp[1:0]] <= sel_rd;
            no_wp <= no_wp + 1'b1;
        end
        if (net_done) no_rp <= no_rp + 1'b1;
    end
end

assign ing_net_tready = axis_rreq_send[0].tready && !no_empty && !no_rd;
assign rd_tready      = axis_rreq_send[0].tready && !no_empty &&  no_rd;

wire wr_stalled = sq_wr.valid && !sq_wr.ready;
assign cnt_wr_wait_local = wr_stalled && is_strm_local(sq_wr.data.strm);
assign cnt_wr_wait_rdma  = wr_stalled && !is_strm_local(sq_wr.data.strm);
assign cnt_wr_blk_ing    = ing_wr_valid && rx_takes_wr && !sq_wr.ready;
assign cnt_wr_blk_rx     = rx_wr_valid && !rx_takes_wr;

always_comb begin
    axis_wr.tdata  = ing_host_tdata;
    axis_wr.tkeep  = ing_host_tkeep;
    axis_wr.tlast  = ing_host_tlast;
    axis_wr.tvalid = ing_host_tvalid;
    axis_wr.tid    = '0;
end

always_comb begin
    axis_wr_rx.tdata  = rx_tdata;
    axis_wr_rx.tkeep  = rx_tkeep;
    axis_wr_rx.tlast  = rx_tlast;
    axis_wr_rx.tvalid = rx_tvalid;
    axis_wr_rx.tid    = '0;
end

always_comb begin
    axis_rreq_send[0].tdata  = no_rd ? rd_tdata : ing_net_tdata;
    axis_rreq_send[0].tkeep  = no_rd ? rd_tkeep : ing_net_tkeep;
    axis_rreq_send[0].tlast  = no_rd ? rd_tlast : ing_net_tlast;
    axis_rreq_send[0].tvalid = !no_empty && (no_rd ? rd_tvalid : ing_net_tvalid);
    axis_rreq_send[0].tid    = '0;
end

// ---------------------------------------------------------------------------
// Stamps: one event per point and packet (the first beat of a burst or
// packet), for the per-stage latency breakdown
// ---------------------------------------------------------------------------
logic st_w_mid, st_tx_mid, st_rx_mid;
wire  st_w    = axi_udata.wvalid && axi_udata.wready;
wire  st_tx   = axis_rreq_send[0].tvalid && axis_rreq_send[0].tready;
wire  st_rx   = axis_rrsp_recv[0].tvalid && axis_rrsp_recv[0].tready;
wire  st_h    = axis_host_send[1].tvalid && axis_host_send[1].tready;
wire  st_land = sq_wr.valid && sq_wr.ready && rx_takes_wr;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        st_w_mid <= 1'b0; st_tx_mid <= 1'b0; st_rx_mid <= 1'b0;
    end else begin
        if (st_w)  st_w_mid  <= !axi_udata.wlast;
        if (st_tx) st_tx_mid <= !axis_rreq_send[0].tlast;
        if (st_rx) st_rx_mid <= !axis_rrsp_recv[0].tlast;
    end
end

// The landing stream carries no tlast: its beats are paired with the landing
// writes in post order (a write's beats = len / 64, rounded up; loom_rx
// posts a write before its data and keeps at most 8 posted)
localparam integer ST_HQ = 16;
logic [LEN_BITS-1:0]     st_hq [ST_HQ];
logic [$clog2(ST_HQ):0]  st_hq_wp, st_hq_rp;
logic [LEN_BITS-1:0]     st_h_seen;
wire  [LEN_BITS-1:0]     st_h_beats = st_hq[st_hq_rp[$clog2(ST_HQ)-1:0]];

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        st_hq_wp <= '0; st_hq_rp <= '0; st_h_seen <= '0;
    end else begin
        if (st_land) begin
            st_hq[st_hq_wp[$clog2(ST_HQ)-1:0]] <= (sq_wr.data.len + 63) >> 6;
            st_hq_wp <= st_hq_wp + 1'b1;
        end
        if (st_h) begin
            if (st_h_seen + 1'b1 == st_h_beats) begin
                st_h_seen <= '0;
                st_hq_rp  <= st_hq_rp + 1'b1;
            end else st_h_seen <= st_h_seen + 1'b1;
        end
    end
end

stamp_rec #(.N_PTS(N_ST), .DEPTH(ST_DEPTH)) inst_stamp_rec (
    .aclk(aclk), .aresetn(aresetn),
    .ev({cq_wr.valid && !cq_wr.data.remote && (cq_wr.data.dest == 1),   // 8 landing write completed
         st_h && (st_h_seen == '0),                                     // 7 first landing beat out
         st_land,                                                       // 6 landing write posted
         st_rx && !st_rx_mid,                                           // 5 first beat from the stack
         rq_wr.valid && rq_wr.ready,                                    // 4 rq_wr taken
         ack_valid,                                                     // 3 remote ack
         st_tx && !st_tx_mid,                                           // 2 first beat to the stack
         ing_post,                                                      // 1 rdma request posted
         st_w && !st_w_mid}),                                           // 0 first W beat of a burst
    .arm(st_arm), .sel_pt(st_pt), .sel_idx(st_idx), .sel_data(st_data), .cnt(st_cnt), .now(st_now)
);

// ---------------------------------------------------------------------------
// Tie-offs: no RoCE READs (gets are writes both ways); the host reads'
// completions are not needed (loom_rd counts the data)
// ---------------------------------------------------------------------------
always_comb notify.tie_off_m();
always_comb cq_rd.ready = 1'b1;
always_comb cq_wr.ready = 1'b1;
always_comb rq_rd.ready = 1'b1;

always_comb axis_host_recv[0].tie_off_s();
always_comb axis_rreq_recv[0].tie_off_s();
always_comb axis_rrsp_send[0].tie_off_m();
