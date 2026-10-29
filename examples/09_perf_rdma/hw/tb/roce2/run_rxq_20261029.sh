#!/usr/bin/env bash
# 2026-10-29 (owner: "what if we just increased the fifo size?"): x3 (hung: a packet dropped at B's full 512-beat input
# FIFO, then the retransmitter hang) with the receivers' input FIFO at the card's real rx_crossing size (2048 beats) and
# larger (4096, 8192). Window 32, 4-bit HLS (the w32 image), 8 QPs, 30% landing stalls, B's stream ends first.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/rtl_w32/icrc.sv FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NQ=8 DELAY=750 SEED=3 LANDSTALL_PCT=30 NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=400000 STALL_CYC=20000"
run q2k RXQ=2048 $C &
sleep 60; run q4k RXQ=4096 $C &
sleep 60; run q8k RXQ=8192 $C &
wait
for n in q2k q4k q8k; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'counters [AB]|check:|STALL B' work_$n/xsim.log | tail -4
done
echo RXQ_DONE
