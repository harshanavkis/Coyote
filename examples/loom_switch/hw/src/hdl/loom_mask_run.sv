/**
 * loom_mask_run (loom_switch)
 *
 * The first run of a line's byte mask: a masked write (part of a line) is
 * written to the host as one write per run of consecutive bytes, lowest
 * address first. start = the run's first byte, len = its bytes (1-64), rest
 * = the mask without it. mask = 0: len 0, rest 0.
 */
module loom_mask_run (
    input  logic [63:0] mask,
    output logic [5:0]  start,
    output logic [6:0]  len,
    output logic [63:0] rest
);

logic [63:0] up;      // the mask from start on

always_comb begin
    start = 6'd0;
    for (int i = 63; i >= 0; i--) if (mask[i]) start = 6'(i);
    up  = mask >> start;
    len = 7'd64;
    for (int i = 63; i >= 0; i--) if (!up[i]) len = 7'(i);
    rest = (len == 7'd64) ? 64'd0 : (mask & ~((~(64'hFFFF_FFFF_FFFF_FFFF << len)) << start));
end

endmodule
