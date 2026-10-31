#!/usr/bin/env bash
# 2026-10-29: the rxq8k build's RoCE changes together at TWO ranks: window 32, no card cap (rtl_w32 rdma_flow = rxq8k's),
# 6-bit retransmitter slots (hls_offs6), icrc_fast (= rxq8k's icrc.sv), input FIFO 8192; 8 QPs both ways, B's stream ends
# first, 100 us landing stalls every 320 us.
cd "$(dirname "$0")"; T=$(pwd)
B=$(cd ../.. && pwd)/build_oct27_rdma_w32
WORK=work_combo2 BUILD=$B ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/hls_offs6/rocev2_prj/solution1/syn/verilog \
    bash ./run_roce_tb.sh NQ=8 RXQ=8192 DELAY=750 SEED=3 LANDBURST=25000 LANDPERIOD=80000 NWR=2 NWR_B=1 WR_BYTES=262144 \
    FLAG_BYTES=0 VERBOSE=0 TIMEOUT=900000 STALL_CYC=60000 > run_combo2.out 2>&1
echo "== combo2: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_combo2/xsim.log || tail -n 1 run_combo2.out)"
grep -a -E 'input FIFO peak|counters [AB]|check:' work_combo2/xsim.log | tail -4
echo COMBO2_DONE
