#!/usr/bin/env bash
# 2026-10-29: input FIFO size vs a host write stall longer than a window takes to fill (25,000 cycles = 100 us every
# 320 us; the senders stop once their windows are full, so the FIFO's peak = what is in flight toward the card). B's
# stream ends first; window 32 (the w32 image) at 2048 / 4096 / 8192 / 65536 beats, 16 QPs at 8192; window 16 at 2048.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/rtl_w32/icrc.sv FLOW=$T/rtl_w32/rdma_flow.sv bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="DELAY=750 SEED=3 LANDBURST=25000 LANDPERIOD=80000 NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=900000 STALL_CYC=60000"
run L2k  NQ=8 RXQ=2048 $C &
sleep 40; run L4k  NQ=8 RXQ=4096 $C &
sleep 40; run L8k  NQ=8 RXQ=8192 $C &
sleep 40; run L64k NQ=8 RXQ=65536 $C &
sleep 40; run L16q8k NQ=16 RXQ=8192 $C &
sleep 40; PKG=$T/pkg/lynx_pkg_w16.sv run L2kw16 NQ=8 RXQ=2048 $C &
wait
for n in L2k L4k L8k L64k L16q8k L2kw16; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'input FIFO peak|counters [AB]|check:' work_$n/xsim.log | tail -4
done
echo LONG_DONE
