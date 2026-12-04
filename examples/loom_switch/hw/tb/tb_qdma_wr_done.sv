// tb_qdma_wr_done (2026-12-04, C3): Coyote's static qdma_wr_wrapper with DONE_ON_WRITE = 1 (done = the QDMA wrote
// the packet: axis_c2h_dmawr_cmp, one pulse per packet, no queue ID), against a scripted QDMA model. The model takes
// every command and data beat; when a packet's last beat is in, it schedules the packet's status (axis_c2h_status,
// last = 1, maybe drop) and its dmawr_cmp pulse by the scenario's rule. Checks: every channel gets one done per
// packet that was written, in order, never before that packet's pulse and status; none for a dropped packet; never
// more than N_OPEN packets open (the 65th command waits until a pulse frees a place).
//   S1 status, pulse 3 cycles later     S2 status and pulse in one cycle     S3 pulse, status 2 cycles later
//   S4 16 statuses first, then 16 pulses back to back       S5 8 pulses first, then 8 statuses back to back
//   S6 drops (packets 2 and 5) between written ones         S7 70 packets, pulses held: only 64 issued, then all done
`timescale 1ns / 1ps
import lynxTypes::*;

module tb_qdma_wr_done;
    localparam int N_CHAN = 3, NQ = 8, N_OPEN = 64, MAXP = 512;
    logic aclk = 0, aresetn = 0;
    always #2 aclk = ~aclk;

    dmaIntf s_dma_wr [N_CHAN] (.aclk(aclk));
    AXI4S dyn_in [N_CHAN] (.aclk(aclk), .aresetn(aresetn));
    qdmaC2HIntf c2h_cmd ();
    qdmaC2HSts c2h_sts ();
    qdmaC2HS c2h_data ();
    logic dmawr_cmp = 0;
    initial begin c2h_sts.valid = 1'b0; c2h_sts.last = 1'b0; c2h_sts.drop = 1'b0; c2h_sts.error = 1'b0; c2h_sts.cmp = 1'b0; c2h_sts.qid = '0; end

    qdma_wr_wrapper #(.N_CHAN(N_CHAN), .N_QUEUES_PER_CHAN(NQ), .DONE_ON_WRITE(1), .N_OPEN(N_OPEN)) dut (
        .aclk(aclk), .aresetn(aresetn), .s_dma_wr(s_dma_wr), .m_qdma_c2h_cmd(c2h_cmd), .s_qdma_c2h_sts(c2h_sts),
        .c2h_dmawr_cmp(dmawr_cmp), .qdma_in(c2h_data), .dyn_in(dyn_in),
        .pfch_tag_valid(1'b0), .pfch_tag_qid(12'h0), .pfch_tag(7'h0));

    // ---------------------------------------------------------------- packets
    int p_ch [MAXP], p_len [MAXP], p_qid [MAXP];
    longint t_last [MAXP], t_sts [MAXP], t_cmp [MAXP], t_done [MAXP];
    bit p_drop [MAXP];
    int np = 0, n_fail = 0;
    longint cyc = 0;
    always @(posedge aclk) cyc <= cyc + 1;

    int cq [N_CHAN][$];     // to issue
    int dq [N_CHAN][$];     // issued, data to send
    int dn [N_CHAN][$];     // waiting for done (written packets only, in issue order)
    int issue_q [$];        // issued, in QDMA order (the model pairs data with them)

    task automatic fail(string s); n_fail++; $display("FAIL %s", s); endtask

    function automatic int add(int ch, int len, bit drop);
        int id = np++;
        p_ch[id] = ch; p_len[id] = len; p_drop[id] = drop; p_qid[id] = -1;
        t_last[id] = -1; t_sts[id] = -1; t_cmp[id] = -1; t_done[id] = -1;
        cq[ch].push_back(id);
        return id;
    endfunction

    for (genvar ch = 0; ch < N_CHAN; ch++) begin : g_ch
        int bt = 0;
        initial begin s_dma_wr[ch].valid = 1'b0; dyn_in[ch].tvalid = 1'b0; dyn_in[ch].tlast = 1'b0; end
        always @(posedge aclk) if (aresetn) begin
            if (s_dma_wr[ch].valid && s_dma_wr[ch].ready) begin
                automatic int id = cq[ch].pop_front();
                dq[ch].push_back(id); if (!p_drop[id]) dn[ch].push_back(id);
            end
            if (cq[ch].size() > 0) begin
                s_dma_wr[ch].valid <= 1'b1; s_dma_wr[ch].req <= '0;
                s_dma_wr[ch].req.paddr <= 64'h1000 * cq[ch][0]; s_dma_wr[ch].req.len <= p_len[cq[ch][0]];
                s_dma_wr[ch].req.last <= 1'b1;
            end else s_dma_wr[ch].valid <= 1'b0;
            if (dyn_in[ch].tvalid && dyn_in[ch].tready) begin
                if ((bt + 1) * 64 >= p_len[dq[ch][0]]) begin void'(dq[ch].pop_front()); bt = 0; end else bt++;
            end
            if (dq[ch].size() > 0) begin
                dyn_in[ch].tvalid <= 1'b1; dyn_in[ch].tdata <= {16{dq[ch][0]}};
                dyn_in[ch].tkeep <= '1; dyn_in[ch].tlast <= ((bt + 1) * 64 >= p_len[dq[ch][0]]);
            end else dyn_in[ch].tvalid <= 1'b0;
            if (s_dma_wr[ch].rsp.done) begin
                if (dn[ch].size() == 0) fail($sformatf("done on ch %0d with no written packet open", ch));
                else begin
                    automatic int id = dn[ch].pop_front();
                    t_done[id] = cyc;
                    if (t_cmp[id] < 0 || t_sts[id] < 0) fail($sformatf("packet %0d (ch %0d) done at %0d before its pulse (%0d) or status (%0d)", id, ch, cyc, t_cmp[id], t_sts[id]));
                end
            end
        end
    end

    // ---------------------------------------------------------------- QDMA model
    int scen = 0, base_k = 0;
    longint scen_t0 = 0, rel_t = -1;     // S7: pulses held until rel_t
    int n_issued = 0, max_open = 0;
    longint ev_sts [longint], ev_cmp [longint];      // cycle -> packet id
    assign c2h_cmd.ready = 1'b1;
    assign c2h_data.tready = 1'b1;

    int acc_order [$];              // packets in the order the model accepted them (their last beat came in)
    int n_acc_scen = 0;
    task automatic sched(int id);   // called when the packet's last beat is in; k = its place in the QDMA's order
        longint s, c; int k = n_acc_scen++;
        acc_order.push_back(id);
        case (scen)
            1: begin s = cyc + 1; c = s + 3; end
            2: begin s = cyc + 1; c = s; end
            3: begin c = cyc + 1; s = c + 2; end
            4: begin s = cyc + 1; c = scen_t0 + 2000 + k; end
            5: begin c = cyc + 1; s = scen_t0 + 2000 + k; end
            6: begin s = cyc + 1; c = s + 5; end
            default: begin s = cyc + 1; c = -1; end      // 7: pulses later
        endcase
        if (ev_sts.exists(s) || (c >= 0 && ev_cmp.exists(c))) fail($sformatf("TB schedule clash for packet %0d", id));
        ev_sts[s] = id;
        if (!p_drop[id] && c >= 0) ev_cmp[c] = id;
    endtask

    always @(posedge aclk) if (aresetn) begin
        if (c2h_cmd.valid && c2h_cmd.ready) begin
            automatic int ch = (c2h_cmd.req.qid - QDMA_WR_QUEUE_START_IDX) / NQ;
            automatic int id = dq[ch][dq[ch].size() - 1];     // the command just issued on that channel
            issue_q.push_back(id); p_qid[id] = c2h_cmd.req.qid; n_issued++;
        end
        if (c2h_data.tvalid && c2h_data.tready && c2h_data.tlast) begin
            automatic int id = issue_q.pop_front();
            if (c2h_data.payload.len != p_len[id]) fail($sformatf("packet %0d len %0d on the data, %0d issued", id, c2h_data.payload.len, p_len[id]));
            t_last[id] = cyc; sched(id);
        end
        if (int'(dut.n_open) > max_open) max_open = dut.n_open;
        if (int'(dut.n_open) > N_OPEN) fail($sformatf("%0d packets open (limit %0d)", dut.n_open, N_OPEN));
    end
    // status and pulse outputs of the model (registered, one each per cycle at most)
    always @(posedge aclk) begin
        c2h_sts.valid <= 1'b0; dmawr_cmp <= 1'b0;
        if (aresetn) begin
            if (ev_sts.exists(cyc + 1)) begin
                automatic int id = ev_sts[cyc + 1];
                c2h_sts.valid <= 1'b1; c2h_sts.qid <= 12'(p_qid[id]); c2h_sts.last <= 1'b1;
                c2h_sts.drop <= p_drop[id]; c2h_sts.error <= 1'b0; c2h_sts.cmp <= 1'b0;
                t_sts[id] = cyc + 1; ev_sts.delete(cyc + 1);
            end
            if (ev_cmp.exists(cyc + 1)) begin
                automatic int id = ev_cmp[cyc + 1];
                dmawr_cmp <= 1'b1; t_cmp[id] = cyc + 1; ev_cmp.delete(cyc + 1);
            end
        end
    end

    // ---------------------------------------------------------------- scenarios
    task automatic wait_done(int from, int to, int max_cyc, string tag);
        bit all; longint t0 = cyc;
        do begin
            @(posedge aclk); all = 1;
            for (int i = from; i < to; i++) if (!p_drop[i] && t_done[i] < 0) all = 0;
        end while (!all && cyc - t0 < max_cyc);
        repeat (20) @(posedge aclk);
        for (int i = from; i < to; i++) begin
            if (!p_drop[i] && t_done[i] < 0) fail($sformatf("%s: packet %0d (ch %0d) never done", tag, i, p_ch[i]));
            if (p_drop[i] && t_done[i] >= 0) fail($sformatf("%s: dropped packet %0d got a done", tag, i));
        end
    endtask

    task automatic run(int s, int n, string tag);
        int i0 = np; int lens [5] = '{64, 256, 4096, 192, 8};
        scen = s; base_k = np; scen_t0 = cyc; n_acc_scen = 0;
        for (int i = 0; i < n; i++) begin
            automatic int ch = (i % 3 == 2) ? 2 : i % 2;
            void'(add(ch, (ch == 2) ? 8 : lens[i % 5], (s == 6) && (i == 2 || i == 5)));
        end
        wait_done(i0, np, 20000, tag);
        $display("ok %s: %0d packets, %0d done", tag, n, n - ((s == 6) ? 2 : 0));
    endtask

    initial begin
        repeat (10) @(posedge aclk); aresetn = 1; repeat (10) @(posedge aclk);
        run(1, 12, "S1 status then pulse");
        run(2, 12, "S2 status and pulse in one cycle");
        run(3, 12, "S3 pulse then status");
        run(4, 16, "S4 statuses first, then pulses");
        run(5, 8, "S5 pulses first, then statuses");
        run(6, 9, "S6 drops between written packets");
        acc_order.delete();
        begin : s7
            int i0 = np, n0;
            scen = 7; base_k = np; scen_t0 = cyc; n_acc_scen = 0;
            for (int i = 0; i < 70; i++) void'(add(i % 2, 64, 0));
            n0 = n_issued;
            repeat (3000) @(posedge aclk);
            if (n_issued - n0 != N_OPEN) fail($sformatf("S7: %0d packets issued while none was written (limit %0d)", n_issued - n0, N_OPEN));
            // now the model writes them, one pulse every 2 cycles
            for (int j = 0; j < 70; j++) begin
                wait (acc_order.size() > j);
                wait (t_sts[acc_order[j]] >= 0);
                @(posedge aclk); ev_cmp[cyc + 2] = acc_order[j];
                @(posedge aclk);
            end
            wait_done(i0, np, 20000, "S7");
            $display("ok S7 limit: %0d issued before any write (limit %0d), all 70 done, max open %0d", N_OPEN, N_OPEN, max_open);
        end
        if (n_fail == 0) $display("TB PASS (tb_qdma_wr_done)"); else $display("TB FAIL (tb_qdma_wr_done) %0d", n_fail);
        $finish;
    end
endmodule
