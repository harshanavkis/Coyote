`timescale 1ns / 1ps
import lynxTypes::*;

/**
 * Simulation stand-in for the shell's meta_reg (hw/hdl/common/regs/meta_reg.sv), which wraps a Xilinx AXI4-Stream
 * register slice IP per width (not available to xsim): a one-deep skid buffer with the same interface, full
 * throughput, one cycle of latency and a registered s_meta.ready, as the IP. For tb_shell_cred_wr.
 */
module meta_reg #(
    parameter DATA_BITS = 32
) (
    input  logic    aclk,
    input  logic    aresetn,
    metaIntf.s      s_meta,
    metaIntf.m      m_meta
);

logic [DATA_BITS-1:0] main_q, skid_q;
logic                 main_v, skid_v;

assign s_meta.ready = !skid_v;
assign m_meta.valid = main_v;
assign m_meta.data  = main_q;

always_ff @(posedge aclk) begin
    if (!aresetn) begin
        main_v <= 1'b0;
        skid_v <= 1'b0;
    end else begin
        if (!main_v || m_meta.ready) begin
            // the output is free (or leaving): refill from the skid, else from the input
            if (skid_v) begin
                main_q <= skid_q; main_v <= 1'b1; skid_v <= 1'b0;
            end else begin
                main_q <= s_meta.data; main_v <= s_meta.valid && s_meta.ready;
            end
        end else if (s_meta.valid && s_meta.ready) begin
            skid_q <= s_meta.data; skid_v <= 1'b1;
        end
    end
end

endmodule
