#!/usr/bin/env bash
# 2026-10-29: does the old icrc.sv (perf_rdma-w32) corrupt ICRCs on RDMA traffic both ways with several QPs? Hardware: the
# failing points lose ~27 RoCE packets before the HLS transport (ROCE RX - IBV RX) on one card. Two RoCE nodes, the w32
# image's RTL (BUILD build_oct27_rdma_w32, rtl_w32 rdma_flow), 1 MiB WRs both ways, no flag WRs; per node: packets back to
# back behind a 40/44/56 B tail at icrc's input, and the receivers' CRC drops. O = old icrc, F = fixed (icrc_fast.sv).
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1 ic=$2; shift 2; WORK=work_$n BUILD=$B ICRC=$ic FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="WR_BYTES=1048576 FLAG_BYTES=0 VERBOSE=0 DELAY=500 TIMEOUT=900000"
run O2 $T/rtl_w32/icrc.sv NQ=2 NWR=2 $C &
sleep 60; run O8 $T/rtl_w32/icrc.sv NQ=8 NWR=1 $C &
sleep 60; run F8 $T/icrc_fast.sv NQ=8 NWR=1 $C &
wait
for n in O2 O8 F8; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -A30 -E 'TB (PASS|FAIL|DONE)' work_$n/xsim.log | grep -E 'icrc in|counters|check:|RATE'
done
echo B2B_DONE
