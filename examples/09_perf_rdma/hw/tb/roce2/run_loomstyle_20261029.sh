#!/usr/bin/env bash
# 2026-10-29: F1-F5 core with Loom-style traffic (each packet its own 4 KiB WRITE_ONLY, as loom_ingress sends) and forced
# drops, both ways: s6a 1 QP, s6b 2 QPs; 256 WRs per QP, drops from the 40th data packet every 150th, at most 5.
cd /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2
run() { local n=$1; shift; WORK=work_$n BUILD=/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct27_rdma_w32 ICRC=/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/icrc_fast.sv FLOW=/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/rtl_w32/rdma_flow.sv HLSV=/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/rocev2_prj/solution1/syn/verilog bash ./run_roce_tb.sh "$@" > run_$n.out 2>&1; }
C="NWR=256 WR_BYTES=4096 FLAG_BYTES=0 VERBOSE=0 DROP_FIRST=40 DROP_EVERY=150 MAX_DROPS=5 TIMEOUT=900000 STALL_CYC=20000"
run s6a NQ=1 $C &
sleep 30; run s6b NQ=2 $C &
wait
for n in s6a s6b; do echo "== $n: $(grep -a -m1 -oE 'TB [A-Z]+[^|]*\| cycle [0-9]+.*drops A->B [0-9]+ B->A [0-9]+' work_$n/xsim.log || tail -n 1 run_$n.out)"; grep -a -E 'check:|counters [AB]' work_$n/xsim.log | tail -3; done
echo LOOMSTYLE_DONE
