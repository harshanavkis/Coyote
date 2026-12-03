#!/usr/bin/env bash
# 2026-12-03: the transaction layer's message shapes (examples/jigsaw/DESIGN.md 3.1) through the real RoCE stack, in the
# m33 configuration (run_m33_20261030.sh: hls_fix F1-F6, icrc_fast, rdma_flow w32, memshift0, MEM_BITS 33). Each round is
# one WR per QP then one "flag" WR per QP: j1 4 KiB packets + 128 B masked writes; j2 192 B answers (3 lines) + 64 B get
# requests; j3 63-line answers + 128 B masked writes on 4 QPs with 5 drops (retransmission); j4 64 B + 128 B back to back.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/hls_fix/rocev2_prj/solution1/syn/verilog PKG=$T/rtl_memshift0/lynx_pkg.sv bash ./run_roce_tb.sh MEM_BITS=33 "$@" > run_$n.out 2>&1; }
E="VERBOSE=0 TIMEOUT=900000 STALL_CYC=20000"
run j1 NQ=2 NWR=64 WR_BYTES=4096 FLAG_BYTES=128 $E &
sleep 30; run j2 NQ=2 NWR=128 WR_BYTES=192 FLAG_BYTES=64 $E &
sleep 30; run j3 NQ=4 NWR=64 WR_BYTES=4032 FLAG_BYTES=128 DROP_FIRST=40 DROP_EVERY=150 MAX_DROPS=5 $E &
sleep 30; run j4 NQ=1 NWR=256 WR_BYTES=64 FLAG_BYTES=128 $E &
wait
for n in j1 j2 j3 j4; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'check:|counters [AB]|DATA WRONG|TB FAIL' work_$n/xsim.log | tail -6
done
echo MASKED_DONE
