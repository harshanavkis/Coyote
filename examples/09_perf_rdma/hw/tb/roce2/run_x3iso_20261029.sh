#!/usr/bin/env bash
# 2026-10-29: x3 (run_endbatch_20261029.sh) hung: a packet dropped at B's full input FIFO (30% landing stalls), A
# retransmitted 32, A's retransmitter stuck (rt_state 6) -> A's receive chain full; B landed retransmitted packets with
# the payload of the packet 16 later (the HLS retransmitter's 4-bit slot offset; window 32 in the shell only). Same run,
# one change each: y1 window 16 (pkg/lynx_pkg_w16.sv), y2 window 32 with the 6-bit HLS (hls_offs6, 2026-10-26).
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/rtl_w32/icrc.sv FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NQ=8 DELAY=750 SEED=3 LANDSTALL_PCT=30 NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=400000 STALL_CYC=20000"
PKG=$T/pkg/lynx_pkg_w16.sv run y1 $C &
sleep 60; HLSV=$T/hls_offs6/rocev2_prj/solution1/syn/verilog run y2 $C &
wait
for n in y1 y2; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'counters [AB]|check:|retrans [AB]' work_$n/xsim.log | tail -5
    grep -a -c 'DATA WRONG' work_$n/xsim.log
done
echo ISO_DONE
