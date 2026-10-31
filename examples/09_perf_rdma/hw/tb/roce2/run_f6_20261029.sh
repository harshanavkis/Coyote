#!/usr/bin/env bash
# 2026-10-29 ~22:15: hls_fix with F1-F6 (F6: RETRANS_1/2 read the next entry only with room in retrans2event; with it full
# and an insert waiting, the insert is done (INSERT_0/1) and the state returns: s6b deadlocked RETRANS_2 <-> TX insert).
# HLS: retransmitter II 1, 4.597 ns est, core Fmax est 206.39 MHz (= F5). Same cases as run_retransfix2 + run_loomstyle,
# plus Loom-style with 4 and 8 QPs and up to 10 drops. s5 lossless: cycle must equal the unfixed core's (89,248).
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
run() { local n=$1; shift; WORK=work_$n BUILD=$B ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/hls_fix/rocev2_prj/solution1/syn/verilog bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
E="FLAG_BYTES=0 VERBOSE=0"
L="NWR=256 WR_BYTES=4096 DROP_FIRST=40 DROP_EVERY=150 TIMEOUT=900000 STALL_CYC=20000 $E"
run f6b NQ=2 MAX_DROPS=5 $L &
sleep 30; run f6a NQ=1 MAX_DROPS=5 $L &
sleep 30; run f6c NQ=4 MAX_DROPS=10 $L &
sleep 30; run f6d NQ=8 MAX_DROPS=10 $L &
sleep 30; run f1 NQ=1 NWR=2 WR_BYTES=1048576 DROP_FIRST=40 MAX_DROPS=1 TIMEOUT=500000 STALL_CYC=20000 $E &
sleep 30; run f2 NQ=2 NWR=2 WR_BYTES=1048576 DROP_FIRST=40 DROP_EVERY=300 MAX_DROPS=5 TIMEOUT=900000 STALL_CYC=20000 $E &
sleep 30; run f3 NQ=8 RXQ=2048 DELAY=750 SEED=3 LANDBURST=25000 LANDPERIOD=80000 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=1200000 STALL_CYC=60000 $E &
sleep 30; run f4 NQ=8 RXQ=512 DELAY=750 SEED=3 LANDSTALL_PCT=30 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=1200000 STALL_CYC=20000 $E &
sleep 30; run f5 NQ=8 RXQ=8192 DELAY=750 SEED=1 NWR=2 NWR_B=1 WR_BYTES=262144 TIMEOUT=600000 STALL_CYC=20000 $E &
wait
for n in f6a f6b f6c f6d f1 f2 f3 f4 f5; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log 2>/dev/null || tail -n 1 run_$n.out)"
    grep -a -E 'check:|counters [AB]|RATE [AB]' work_$n/xsim.log | tail -5
done
echo F6_DONE
