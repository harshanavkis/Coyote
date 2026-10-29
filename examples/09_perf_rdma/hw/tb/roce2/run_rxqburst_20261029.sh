#!/usr/bin/env bash
# 2026-10-29: input FIFO size vs host write stalls of microseconds. Window 32 (the w32 image's RTL), 8 QPs, both ways,
# B's stream ends first; each node's host refuses landing writes for LANDBURST cycles every 40,000 (160 us), the two
# nodes half a period apart. Stalls of 2,500 / 5,000 cycles (10 / 20 us at 250 MHz), receive FIFO 2048 (the card's
# rx_crossing) / 4096 / 8192 beats.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/rtl_w32/icrc.sv FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NQ=8 DELAY=750 SEED=3 LANDPERIOD=40000 NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=500000 STALL_CYC=20000"
run b10q2k LANDBURST=2500 RXQ=2048 $C &
sleep 40; run b10q4k LANDBURST=2500 RXQ=4096 $C &
sleep 40; run b20q2k LANDBURST=5000 RXQ=2048 $C &
sleep 40; run b20q4k LANDBURST=5000 RXQ=4096 $C &
sleep 40; run b20q8k LANDBURST=5000 RXQ=8192 $C &
wait
for n in b10q2k b10q4k b20q2k b20q4k b20q8k; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'counters [AB]|check:' work_$n/xsim.log | tail -3
done
echo BURST_DONE
