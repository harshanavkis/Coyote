#!/usr/bin/env bash
# 2026-10-29: end-of-stream batch. Hardware (perf_rdma-w32, amy<->rose, 8/16 QPs both ways): 3 of 16 points froze, each
# when the slower side's stream ended while the other still sent (one such moment per point: ~1 in 5); the frozen card's
# receive transport stopped with packets queued in front (ROCE RX - IBV RX = 27). endO/endF (one moment, ideal host) passed.
# Here: B sends half of A (NWR_B 1, NWR 2), 256 KiB WRs, old icrc (the w32 image), random landing / MAC back-pressure,
# a hardware-like round trip (DELAY 750), 8 and 16 QPs, a seed each.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/rtl_w32/icrc.sv FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=600000 STALL_CYC=20000"
run x1 NQ=8  DELAY=750 SEED=1 $C &
sleep 45; run x2 NQ=8  DELAY=750 SEED=2 LANDSTALL_PCT=10 $C &
sleep 45; run x3 NQ=8  DELAY=750 SEED=3 LANDSTALL_PCT=30 $C &
sleep 45; run x4 NQ=8  DELAY=750 SEED=4 TXSTALL_PCT=5 $C &
sleep 45; run x5 NQ=16 DELAY=750 SEED=5 LANDSTALL_PCT=10 $C &
sleep 45; run x6 NQ=16 DELAY=750 SEED=6 LANDSTALL_PCT=10 TXSTALL_PCT=5 $C &
sleep 45; run x7 NQ=16 DELAY=750 SEED=7 $C &
sleep 45; run x8 NQ=8  DELAY=500 SEED=8 LANDSTALL_PCT=20 TXSTALL_PCT=3 $C &
wait
for n in x1 x2 x3 x4 x5 x6 x7 x8; do
    echo "== $n ($(grep -oE 'NQ=[0-9]+|SEED=[0-9]+|[A-Z]+STALL_PCT=[0-9]+|DELAY=[0-9]+' run_$n.out 2>/dev/null | head -0)): $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'counters [AB]|check:' work_$n/xsim.log | tail -3
    grep -a -E '^FIFO (full|data)|DEADLOCK|deadlock' work_$n/xsim.log | head -20
done
echo XBATCH_DONE
