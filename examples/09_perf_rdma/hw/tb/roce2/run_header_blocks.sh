#!/usr/bin/env bash
# read_request_trimmer + ack_gap_enforcer alone (tb_header_blocks.sv). DIR = the folder of the two files (default: the design's;
# rtl_anybeat = before 2026-12-16, must fail).
set -u
cd "$(dirname "$0")"; command -v xvlog >/dev/null 2>&1 || exec xilinx-shell "$(pwd)/$(basename "$0")" "$@"
H=$(cd ../../../../.. && pwd)/hw/hdl; DIR=$(realpath ${DIR:-$H/network/rdma}); P=$(realpath ../../build_oct30_rdma_f6m/example_09_perf_rdma_shell/hdl/lynx_pkg.sv)
mkdir -p ${WORK:-work_hb} && cd ${WORK:-work_hb}
xvlog -sv -d SYNTHESIS $P $H/pkg/axi_intf.sv $H/pkg/lynx_intf.sv $DIR/read_request_trimmer.sv $DIR/ack_gap_enforcer.sv ../tb_header_blocks.sv -i $H/pkg -i $H > xvlog.log 2>&1 || { grep ERROR xvlog.log | head; exit 1; }
G=""; for kv in "$@"; do G="$G -generic_top $kv"; done
xelab -timescale 1ns/1ps $G tb_header_blocks -s hb > xelab.log 2>&1 || { grep ERROR xelab.log | head; exit 1; }
xsim hb -R 2>&1 | grep -E '^HB|rror'
