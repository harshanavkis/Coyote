import lynxTypes::*;

/**
 * loom_table (loom_switch)
 *
 * Window table: one entry per window (1..N_WIN-1; index 0 unused), shared by the
 * two ways a producer names a window:
 *   - the AXI-Lite aperture: window = addr[15:12], 4 KB each (lu_* port)
 *   - the ingress window (uwin): a range [ustart, ustart + len) of the uwin,
 *     placed by the control daemon, so a binding can be as large as the
 *     uwin itself (ua_* port)
 *   route = 0 (local): write via sq_wr {LOCAL_WRITE, STRM_HOST, pid, base+off}
 *   route = 1 (rdma):  a Loom message on the QP owned by pid; dst_pid = the
 *                      exporter's ctid on the far host, carried in the
 *                      message header. A read of the window is a get from
 *                      the far reference base + offset (loom_read)
 * base is always the exporter's own VA; len is the segment bounds.
 * Programmed only through the CSR page (loom_ctrl). Overlapping uwin ranges
 * are the daemon's to avoid; the lowest index wins.
 *
 * The uwin lookup is two register stages, each advanced by its enable
 * (ua_ce1 takes ua_addr, ua_ce2 takes stage 1): stage 1 compares ua_addr
 * with every window's range (its end, ustart + len, is kept from commit),
 * stage 2 picks the lowest hit and its entry. A commit while a lookup is in
 * flight may give that lookup the old entry. The ub_* port is the same
 * lookup for reads (loom_read), so writes and reads never wait on each
 * other.
 */
module loom_table #(
    parameter integer UWIN_BITS = 27,
    parameter integer N_WIN     = 16
) (
    input  logic                    aclk,
    input  logic                    aresetn,

    // Program port (from loom_ctrl)
    input  logic                    commit,
    input  logic [$clog2(N_WIN)-1:0] prog_idx,
    input  logic                    prog_valid,
    input  logic                    prog_route,
    input  logic [PID_BITS-1:0]     prog_pid,
    input  logic [PID_BITS-1:0]     prog_dst_pid,
    input  logic [VADDR_BITS-1:0]   prog_base,
    input  logic [UWIN_BITS:0]      prog_len,       // a window may be the whole uwin
    input  logic [UWIN_BITS-1:0]    prog_ustart,

    // Aperture lookup by index (combinational)
    input  logic [$clog2(N_WIN)-1:0] lu_idx,
    output logic                    lu_valid,
    output logic                    lu_route,
    output logic [PID_BITS-1:0]     lu_pid,
    output logic [PID_BITS-1:0]     lu_dst_pid,
    output logic [VADDR_BITS-1:0]   lu_base,
    output logic [UWIN_BITS:0]      lu_len,

    // Ingress lookup by uwin address (two stages): the window whose range
    // holds ua_addr, its start and its end
    input  logic                    ua_ce1,
    input  logic                    ua_ce2,
    input  logic [UWIN_BITS-1:0]    ua_addr,
    output logic                    ua_hit,
    output logic [$clog2(N_WIN)-1:0] ua_idx,
    output logic                    ua_route,
    output logic [PID_BITS-1:0]     ua_pid,
    output logic [PID_BITS-1:0]     ua_dst_pid,
    output logic [VADDR_BITS-1:0]   ua_base,
    output logic [UWIN_BITS-1:0]    ua_ustart,
    output logic [UWIN_BITS+1:0]    ua_end,       // ustart + len (no wrap: UWIN_BITS + 2 bits)

    // Read lookup by uwin address (two stages, as ua_*)
    input  logic                    ub_ce1,
    input  logic                    ub_ce2,
    input  logic [UWIN_BITS-1:0]    ub_addr,
    output logic                    ub_hit,
    output logic                    ub_route,
    output logic [PID_BITS-1:0]     ub_pid,
    output logic [VADDR_BITS-1:0]   ub_base,
    output logic [UWIN_BITS-1:0]    ub_ustart,
    output logic [UWIN_BITS+1:0]    ub_end
);

localparam integer IW       = $clog2(N_WIN);
localparam integer END_BITS = UWIN_BITS + 2;

logic                  e_valid [N_WIN];
logic                  e_route [N_WIN];
logic [PID_BITS-1:0]   e_pid   [N_WIN];
logic [PID_BITS-1:0]   e_dpid  [N_WIN];
logic [VADDR_BITS-1:0] e_base  [N_WIN];
logic [UWIN_BITS:0]    e_len   [N_WIN];
logic [UWIN_BITS-1:0]  e_ustart[N_WIN];
logic [END_BITS-1:0]   e_end   [N_WIN];

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        for (int i = 0; i < N_WIN; i++) e_valid[i] <= 1'b0;
    end else if (commit) begin
        e_valid[prog_idx]  <= prog_valid;
        e_route[prog_idx]  <= prog_route;
        e_pid[prog_idx]    <= prog_pid;
        e_dpid[prog_idx]   <= prog_dst_pid;
        e_base[prog_idx]   <= prog_base;
        e_len[prog_idx]    <= prog_len;
        e_ustart[prog_idx] <= prog_ustart;
        e_end[prog_idx]    <= END_BITS'(prog_ustart) + END_BITS'(prog_len);
    end
end

assign lu_valid   = e_valid[lu_idx];
assign lu_route   = e_route[lu_idx];
assign lu_pid     = e_pid[lu_idx];
assign lu_dst_pid = e_dpid[lu_idx];
assign lu_base    = e_base[lu_idx];
assign lu_len     = e_len[lu_idx];

// Stage 1: one range compare per window
logic [N_WIN-1:0] s1_hit;
always_ff @(posedge aclk) if (ua_ce1)
    for (int i = 0; i < N_WIN; i++)
        s1_hit[i] <= (i != 0) && e_valid[i] && (ua_addr >= e_ustart[i]) &&
                     (END_BITS'(ua_addr) < e_end[i]);

// Stage 2: the lowest hit and its entry
logic [IW-1:0] s1_idx;
always_comb begin
    s1_idx = '0;
    for (int i = N_WIN-1; i >= 1; i--) if (s1_hit[i]) s1_idx = IW'(i);
end

always_ff @(posedge aclk) if (ua_ce2) begin
    ua_hit     <= |s1_hit;
    ua_idx     <= s1_idx;
    ua_route   <= e_route[s1_idx];
    ua_pid     <= e_pid[s1_idx];
    ua_dst_pid <= e_dpid[s1_idx];
    ua_base    <= e_base[s1_idx];
    ua_ustart  <= e_ustart[s1_idx];
    ua_end     <= e_end[s1_idx];
end

// The read lookup: the same two stages on ub_addr
logic [N_WIN-1:0] t1_hit;
always_ff @(posedge aclk) if (ub_ce1)
    for (int i = 0; i < N_WIN; i++)
        t1_hit[i] <= (i != 0) && e_valid[i] && (ub_addr >= e_ustart[i]) &&
                     (END_BITS'(ub_addr) < e_end[i]);

logic [IW-1:0] t1_idx;
always_comb begin
    t1_idx = '0;
    for (int i = N_WIN-1; i >= 1; i--) if (t1_hit[i]) t1_idx = IW'(i);
end

always_ff @(posedge aclk) if (ub_ce2) begin
    ub_hit    <= |t1_hit;
    ub_route  <= e_route[t1_idx];
    ub_pid    <= e_pid[t1_idx];
    ub_base   <= e_base[t1_idx];
    ub_ustart <= e_ustart[t1_idx];
    ub_end    <= e_end[t1_idx];
end

endmodule
