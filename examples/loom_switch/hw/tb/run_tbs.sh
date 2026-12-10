#!/usr/bin/env bash
# Block-level testbench runner (XSIM), as examples/loom/hw/tb/run_tbs.sh.
# Vivado tools live behind xilinx-shell; the script re-execs itself inside it.
set -u
cd "$(dirname "$0")"

if ! command -v xvlog >/dev/null 2>&1; then
    exec xilinx-shell "$(pwd)/$(basename "$0")" "$@"
fi

COYOTE_ROOT=../../../..
LOOM_TB=$COYOTE_ROOT/examples/loom/hw/tb
LYNX_PKG=../build_sim/sim/lynx_pkg.sv
USER_LOGIC=../build_sim/sim/user_logic_c0_0.sv

if [ ! -f "$LYNX_PKG" ]; then
    echo "ERROR: $LYNX_PKG not found."
    echo "Generate it once with:"
    echo "  cd ../ && mkdir -p build_sim && cd build_sim"
    echo "  xilinx-shell -c \"nix-shell -p cmake --run 'cmake .. -DFDEV_NAME=u280'\""
    echo "  mkdir -p sim && nix-shell -p 'python3.withPackages(ps: [ps.jinja2])' --run 'python3 write_hdl.py 3 0 0'"
    exit 1
fi

TBS="${TBS:-tb_stamp_rec tb_loom_ingress tb_loom_switch_top tb_qdma_wr_done tb_shell_cred_wr}"
# BAR_BITS=<n>: the bypass BAR's width (BPSS_BAR_BITS; the uwin its upper half), default the package's (28):
# runs in work_b<n> with a copy of the package that has AXI_BPSS_BAR_BITS = n
BAR_BITS=${BAR_BITS:-28}
WORK=work
if [ "$BAR_BITS" != 28 ]; then
    WORK=work_b$BAR_BITS; mkdir -p $WORK
    sed -E "s/AXI_BPSS_BAR_BITS = [0-9]+/AXI_BPSS_BAR_BITS = $BAR_BITS/" $LYNX_PKG > $WORK/lynx_pkg.sv
    grep -q "AXI_BPSS_BAR_BITS = $BAR_BITS;" $WORK/lynx_pkg.sv || { echo "ERROR: no AXI_BPSS_BAR_BITS in $LYNX_PKG"; exit 1; }
    LYNX_PKG=$WORK/lynx_pkg.sv
fi
# The shell primitives vfpga_top uses have behavioural stand-ins in
# examples/loom's tb directory (the register slice and the rx FIFO IPs)
SRCS="$LYNX_PKG $COYOTE_ROOT/hw/hdl/pkg/axi_intf.sv $COYOTE_ROOT/hw/hdl/pkg/lynx_intf.sv \
      ../src/hdl/stamp_rec.sv ../src/hdl/loom_mask_run.sv ../src/hdl/loom_table.sv ../src/hdl/loom_ingress.sv ../src/hdl/loom_ctrl.sv ../src/hdl/loom_rx.sv ../src/hdl/loom_rd.sv ../src/hdl/loom_read.sv ../src/hdl/loom_exports.sv \
      $LOOM_TB/sim_axisr_register_slice_512.sv $LOOM_TB/sim_axis_data_fifo_512.sv sim_axis_data_fifo_rx4096.sv \
      $COYOTE_ROOT/hw/hdl/common/regs/axisr_reg.sv $USER_LOGIC \
      $COYOTE_ROOT/hw/hdl/static/qdma_wr_wrapper.sv sim_qdma_ecc.sv"
# tb_shell_cred_wr: the shell's host write path (user_wrapper's local_credits_host_wr) as built for the U280, the
# register-slice IPs (meta_reg, axis_reg) as behavioural stand-ins here
C_HDL=$COYOTE_ROOT/hw/hdl
SRCS="$SRCS $C_HDL/common/queues/fifo.sv $C_HDL/common/queues/queue_meta.sv $C_HDL/common/queues/queue_stream.sv \
      sim_meta_reg.sv sim_axis_register_slice_512.sv $C_HDL/common/regs/axis_reg.sv \
      $C_HDL/user/req/req_parser.sv $C_HDL/user/credits/req_credits_wr.sv $C_HDL/user/dest/dest_req_mux.sv \
      $C_HDL/user/dest/dest_req_arb.sv $C_HDL/user/axis_mux/axis_mux_user_wr.sv $C_HDL/user/credits/local_credits_host_wr.sv"

mkdir -p $WORK && cd $WORK

# The data FIFO is an XPM primitive: xelab links it from the precompiled xpm
# library, which needs glbl.
GLBL=/share/xilinx/Vivado/2023.2/data/verilog/src/glbl.v

echo "== xvlog =="
xvlog $GLBL > xvlog_glbl.log 2>&1 || { tail -5 xvlog_glbl.log; echo "COMPILE FAILED (glbl)"; exit 1; }
xvlog -sv $(for f in $SRCS; do echo ../$f; done) -i ../../src -i ../$COYOTE_ROOT/hw/hdl/pkg \
    ../tb_stamp_rec.sv ../tb_loom_ingress.sv ../tb_loom_switch_top.sv ../tb_qdma_wr_done.sv ../tb_shell_cred_wr.sv \
    > xvlog.log 2>&1 || { tail -30 xvlog.log; echo "COMPILE FAILED"; exit 1; }

fail=0
for tb in $TBS; do
    echo "== $tb =="
    xelab -debug typical -L xpm "$tb" glbl -s "${tb}_sim" > "xelab_${tb}.log" 2>&1 \
        || { tail -30 "xelab_${tb}.log"; echo "ELAB FAILED: $tb"; fail=1; continue; }
    xsim -R "${tb}_sim" > "xsim_${tb}.log" 2>&1
    if grep -q "TB PASS ($tb)" "xsim_${tb}.log"; then
        grep -E '^(ok|FAIL) ' "xsim_${tb}.log"
        echo "PASS: $tb"
    else
        grep -E "FAIL|Error" "xsim_${tb}.log" | head -30
        echo "FAIL: $tb (see hw/tb/work/xsim_${tb}.log)"
        fail=1
    fi
done

exit $fail
