// Behavioural stand-in for Coyote's qdma_ecc IP (the C2H control word's ECC) in the block testbenches: the TBs
// model the QDMA and do not check the ECC.
module qdma_ecc (input logic [56:0] ecc_data_in, output logic [56:0] ecc_data_out, output logic [6:0] ecc_chkbits_out);
    assign ecc_data_out = ecc_data_in;
    assign ecc_chkbits_out = '0;
endmodule
