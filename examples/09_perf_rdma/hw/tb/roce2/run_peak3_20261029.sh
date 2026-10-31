#!/usr/bin/env bash
# 2026-10-29: the receive-FIFO peak at THREE ranks (two senders per card), as the rxq8k build: window 32 per QP, no card
# cap (rtl_w32 rdma_flow), 6-bit retransmitter slots (hls_offs6), icrc_fast. rdma_colln a2a 1 MiB pattern (349,568 B per
# peer per step, flag in data, per-step waits), 6 steps; each node's host stalls its landing writes 25,000 cycles (100 us)
# every 80,000, the nodes a third of a period apart; switch buffer 65,536 beats (the N8550 never dropped). Node input
# FIFO 65,536 (the demand), 8,192 (the rxq8k build), 2,048 (the cards today).
cd "$(dirname "$0")"; T=$(pwd)
run() { local n=$1; shift; WORK=work3_$n ICRC=$T/icrc_fast.sv FLOW=$T/rtl_w32/rdma_flow.sv HLSV=$T/hls_offs6/rocev2_prj/solution1/syn/verilog bash ./run_roce3_tb.sh "$@" > run3_$n.out 2>&1; }
C="NWR=6 WR_BYTES=349568 SWQ=65536 LANDBURST=25000 LANDPERIOD=80000 STALL_CYC=60000 TIMEOUT=1500000 VERBOSE=0"
run p65k RXQ=65536 $C &
sleep 60; run p8k RXQ=8192 $C &
sleep 60; run p2k RXQ=2048 $C &
wait
for n in p65k p8k p2k; do
    echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+[^|]*\|[^|]*\|[^|]*\|[^|]*\|[^|]*' work3_$n/xsim.log 2>/dev/null || tail -n 1 run3_$n.out)"
    grep -a -m1 'input FIFO peak' work3_$n/xsim.log
done
echo PEAK3_DONE
