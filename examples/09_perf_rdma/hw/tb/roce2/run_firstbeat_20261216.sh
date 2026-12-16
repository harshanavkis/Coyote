#!/usr/bin/env bash
# 2026-12-16: payload that looks like a read request's / an ACK's header (MAGIC_LINE), with the old blocks (o, rtl_anybeat) and with
# the design's, which look at a packet's first beat only (n). 1 control; 2 the GPU's case: 256 B packets, the bytes in the middle;
# 3 in the packet's last line (its last beat); 4 one 4 KiB packet of 16; 5 an ACK's opcode (the gap enforcer, receive path);
# 6 as 2 with random transmit back-pressure.
cd "$(dirname "$0")"; T=$(pwd); export BUILD=$(cd ../.. && pwd)/build_oct30_rdma_f6m
run() { local n=$1; shift; WORK=work_fb_$n bash ./run_roce_tb.sh MEM_BITS=33 VERBOSE=0 TIMEOUT=200000 STALL_CYC=20000 NQ=1 "$@" > run_fb_$n.out 2>&1; }
S="WR_BYTES=256 FLAG_BYTES=128 NWR=32"
for v in o n; do
    unset TRIM GAPE; [ $v = o ] && export TRIM=$T/rtl_anybeat/read_request_trimmer.sv GAPE=$T/rtl_anybeat/ack_gap_enforcer.sv
    run 1$v $S & sleep 20
    run 2$v $S MAGIC_LINE=2 & sleep 20
    run 3$v $S MAGIC_LINE=3 & sleep 20
    run 4$v WR_BYTES=4096 FLAG_BYTES=128 NWR=16 MAGIC_LINE=10 & sleep 20
    run 5$v $S MAGIC_LINE=2 MAGIC_OP=17 & sleep 20
    run 6$v $S MAGIC_LINE=2 TXSTALL_PCT=30 &
    wait
done
for n in 1o 1n 2o 2n 3o 3n 4o 4n 5o 5n 6o 6n; do
    echo "== $n: $(grep -a -m1 -oE 'TB (PASS|FAIL|DONE)[^|]*\| cycle [0-9]+ \| A: [^|]*\| B: [^|]*' work_fb_$n/xsim.log 2>/dev/null || tail -n 1 run_fb_$n.out)"
    grep -a -E 'check:|counters [AB]' work_fb_$n/xsim.log | tail -3 | cut -c1-200; grep -a 'DATA WRONG' work_fb_$n/xsim.log | head -2 | cut -c1-200
done
echo FIRSTBEAT_DONE
