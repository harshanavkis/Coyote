#!/usr/bin/env bash
# 2026-10-29 ~21:20: hls_fix with F1-F5 (F5: cumulative ACKs: an ACK releases every packet up to its PSN, one record and
# one upstream ACK each; the next-entry read in its own state UPDATE_2; HLS: retransmitter II 1, 4.60 ns est.).
# The rxq8k build's RTL otherwise (window 32, no card cap, icrc_fast). s1 one forced drop (1 QP), s2 five forced drops
# (2 QPs), s3 natural overflow incl. lost ACKs (input FIFO 2048, 100 us landing stalls, 8 QPs), s4 = x3 (input FIFO 512,
# 30% random landing stalls, 8 QPs), s5 lossless 8 QPs (rate + data check).
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/hls_fix/rocev2_prj/solution1/syn/verilog bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
E="FLAG_BYTES=0 VERBOSE=0"
run s1 NQ=1 NWR=2 WR_BYTES=1048576 DROP_FIRST=40 MAX_DROPS=1 TIMEOUT=500000 STALL_CYC=20000 $E &
sleep 40; run s2 NQ=2 NWR=2 WR_BYTES=1048576 DROP_FIRST=40 DROP_EVERY=300 MAX_DROPS=5 TIMEOUT=900000 STALL_CYC=20000 $E &
sleep 40; run s3 NQ=8 RXQ=2048 DELAY=750 SEED=3 LANDBURST=25000 LANDPERIOD=80000 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=1200000 STALL_CYC=60000 $E &
sleep 40; run s4 NQ=8 RXQ=512 DELAY=750 SEED=3 LANDSTALL_PCT=30 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=1200000 STALL_CYC=20000 $E &
sleep 40; run s5 NQ=8 RXQ=8192 DELAY=750 SEED=1 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=600000 STALL_CYC=20000 $E &
wait
for n in s1 s2 s3 s4 s5; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'check:|counters [AB]|retrans [AB]|RATE [AB]' work_$n/xsim.log | tail -7
done
echo RFIX2_DONE
