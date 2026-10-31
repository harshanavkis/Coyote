#!/usr/bin/env bash
# 2026-10-29: the HLS retransmission fixes (hls_fix/: F1 RETRANS_1 tail without the NAKed PSN -> MAIN; F2 UPDATE_0/1
# invalid entry -> release + MAIN + an invalid rx record; F3 rx_exh_fsm waits for no record for a NAK and reports no ACK
# for it; F4 a duplicate ACK (PSN before the head) releases nothing) vs the unfixed 6-bit core (hls_offs6). The rxq8k
# build's RTL otherwise (window 32, no card cap, icrc_fast). R1 one forced drop (1 QP), R2 five forced drops (2 QPs),
# R3 natural overflow drops (input FIFO 2048, 100 us landing stalls, 8 QPs, B's stream ends first).
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1 h=$2; shift 2; WORK=work_$n BUILD=$B ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/$h/rocev2_prj/solution1/syn/verilog bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
R1="NQ=1 NWR=2 WR_BYTES=1048576 FLAG_BYTES=0 VERBOSE=0 DROP_FIRST=40 MAX_DROPS=1 TIMEOUT=500000 STALL_CYC=20000"
R2="NQ=2 NWR=2 WR_BYTES=1048576 FLAG_BYTES=0 VERBOSE=0 DROP_FIRST=40 DROP_EVERY=300 MAX_DROPS=5 TIMEOUT=900000 STALL_CYC=20000"
R3="NQ=8 RXQ=2048 DELAY=750 SEED=3 LANDBURST=25000 LANDPERIOD=80000 NWR=2 NWR_B=1 WR_BYTES=262144 FLAG_BYTES=0 VERBOSE=0 TIMEOUT=900000 STALL_CYC=60000"
run r1u hls_offs6 $R1 &
sleep 40; run r1f hls_fix $R1 &
sleep 40; run r2u hls_offs6 $R2 &
sleep 40; run r2f hls_fix $R2 &
sleep 40; run r3f hls_fix $R3 &
wait
for n in r1u r1f r2u r2f r3f; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'check:|counters [AB]|retrans [AB]' work_$n/xsim.log | tail -5
done
echo RFIX_DONE
