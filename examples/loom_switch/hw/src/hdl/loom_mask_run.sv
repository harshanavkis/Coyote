/**
 * loom_mask_run (loom_switch)
 *
 * The first run of a line's byte mask: a masked write (part of a line) is
 * written to the host as one write per run of consecutive bytes, lowest
 * address first. start = the run's first byte, len = its bytes (1-64), rest
 * = the mask without it. mask = 0: len 0, rest 0.
 *
 * Shallow: a byte starts a run if its lower neighbour is clear and ends one
 * if its upper neighbour is clear. Runs alternate, so the first run goes from
 * the lowest start flag to the lowest end flag. The lowest set bit of a word
 * and the bits below it come from one subtraction (x ^ (x - 1)); no shifter.
 */
module loom_mask_run (
    input  logic [63:0] mask,
    output logic [5:0]  start,
    output logic [6:0]  len,
    output logic [63:0] rest
);

logic [63:0] s_fl, e_fl;      // run starts, run ends
logic [63:0] s_low, e_low;    // the lowest start, the lowest end and every bit below it
logic [63:0] s_one, e_one;    // the lowest start, the lowest end (one-hot)
logic [5:0]  e_idx;

always_comb begin
    s_fl  = mask & ~{mask[62:0], 1'b0};
    e_fl  = mask & ~{1'b0, mask[63:1]};
    s_low = s_fl ^ (s_fl - 64'd1);
    e_low = e_fl ^ (e_fl - 64'd1);
    s_one = s_fl & s_low;
    e_one = e_fl & e_low;
    start = 6'd0;
    e_idx = 6'd0;
    for (int i = 0; i < 64; i++) begin
        if (s_one[i]) start = start | 6'(i);
        if (e_one[i]) e_idx = e_idx | 6'(i);
    end
    len   = (mask == 64'd0) ? 7'd0 : (7'(e_idx) - 7'(start) + 7'd1);
    rest  = mask & ~e_low;
end

endmodule
