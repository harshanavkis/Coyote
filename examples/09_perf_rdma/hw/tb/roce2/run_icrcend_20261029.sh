#!/usr/bin/env bash
# 2026-10-29: the hardware failures (perf_rdma-w32, amy<->rose, 8/16 QPs both ways) all hit when one side's data ended
# while the other still sent (rose's stream ended at 86 ms, amy at ~96%): then rose transmits ACKs only, right behind its
# last data packets. Here node B sends half as much as A (NWR_B 1 vs NWR 2), 8 QPs x 1 MiB: B's stream ends while A sends.
# O = the w32 image's icrc.sv, F = icrc_fast.sv; per node: packets back to back behind 40/44/56 B tails, CRC drops.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1 ic=$2; shift 2; WORK=work_$n BUILD=$B ICRC=$ic FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NQ=8 NWR=2 NWR_B=1 WR_BYTES=1048576 FLAG_BYTES=0 VERBOSE=0 DELAY=500 TIMEOUT=1200000"
run endO $T/rtl_w32/icrc.sv $C &
sleep 90; run endF $T/icrc_fast.sv $C &
wait
for n in endO endF; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'icrc in|counters [AB]|check:' work_$n/xsim.log | tail -5
done
echo END_DONE
