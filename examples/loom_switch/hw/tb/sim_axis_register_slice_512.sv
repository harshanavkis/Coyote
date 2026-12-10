`timescale 1ns / 1ps

/**
 * Simulation stand-in for the Xilinx AXI4-Stream register slice that axis_reg (hw/hdl/common/regs/axis_reg.sv) wraps,
 * without tid (examples/loom/hw/tb/sim_axisr_register_slice_512.sv is the tid variant): a one-deep skid buffer, full
 * throughput, one cycle of latency, s_axis_tready registered. For tb_shell_cred_wr.
 */
module axis_register_slice_512 (
    input  logic         aclk,
    input  logic         aresetn,
    input  logic         s_axis_tvalid,
    output logic         s_axis_tready,
    input  logic [511:0] s_axis_tdata,
    input  logic [63:0]  s_axis_tkeep,
    input  logic         s_axis_tlast,
    output logic         m_axis_tvalid,
    input  logic         m_axis_tready,
    output logic [511:0] m_axis_tdata,
    output logic [63:0]  m_axis_tkeep,
    output logic         m_axis_tlast
);

typedef struct packed { logic [511:0] tdata; logic [63:0] tkeep; logic tlast; } beat_t;
beat_t main_q, skid_q, in_b;
logic  main_v, skid_v;

assign in_b          = '{tdata: s_axis_tdata, tkeep: s_axis_tkeep, tlast: s_axis_tlast};
assign s_axis_tready = !skid_v;
assign m_axis_tvalid = main_v;
assign m_axis_tdata  = main_q.tdata;
assign m_axis_tkeep  = main_q.tkeep;
assign m_axis_tlast  = main_q.tlast;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        main_v <= 1'b0;
        skid_v <= 1'b0;
    end else begin
        if (!main_v || m_axis_tready) begin
            if (skid_v) begin
                main_q <= skid_q; main_v <= 1'b1; skid_v <= 1'b0;
            end else begin
                main_q <= in_b; main_v <= s_axis_tvalid && s_axis_tready;
            end
        end else if (s_axis_tvalid && s_axis_tready) begin
            skid_q <= in_b; skid_v <= 1'b1;
        end
    end
end

endmodule
