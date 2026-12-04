#!/usr/bin/env bash
# Jigsaw on Loom, step 1: does PTDMA accept its queue registers as aligned 8 B pairs? (no Loom, one host)
# ptq_bench (host DRAM -> host DRAM, one PTDMA engine under examples/loom_switch/ptdma/ptdma_q.ko) with pair8=0 and pair8=1,
# interleaved, ROUNDS rounds. PASS: every pair8=1 run ends like the pair8=0 runs (copies verified, 0 "head ahead of
# data", 0 flags ahead of their data) and dmesg shows no PTDMA / IOMMU errors.
#   run_pair8_local.sh [host=rose] [bdf=0000:e8:00.2]
set -u
H=${1:-rose}; B=${2:-0000:e8:00.2}
C=/scratch/harshanavkis/loom-proj/Coyote; J=$C/examples/loom_switch/ptdma
PQ=/home/harshanavkis/loom-experiments/ptdma_q          # ptq_claim.sh (binds/unbinds; unloads ptdma_q when idle)
BENV=/home/harshanavkis/loom-experiments/bench_env.sh
NUMA="/nix/store/4sjg21zq04394ci22lj67vgpw7ykw9bg-numactl-2.0.18/bin/numactl -C 32,33 -m 1"
DEV=/dev/ptq_$(echo $B | tr ':.' '__'); ROUNDS=${ROUNDS:-2}
SIZES=${SIZES:-64,4096,65536,1048576}; ITERS=${ITERS:-1000}
OUT=/home/harshanavkis/loom-experiments/jigsaw/$(date -u +%Y%m%d_%H%M)_pair8_local_$H; mkdir -p $OUT
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
r() { timeout ${T:-120} ssh -o ConnectTimeout=15 -n $H.dos.cit.tum.de "$1"; }

source $C/scripts/fpga/hosthog_loom.sh
hog_claim 30 $H || { echo "PAIR8 FAILED: hosthog"; exit 1; }
cleanup() { r "$PQ/ptq_claim.sh release $B" ; r "lsmod | grep -q '^ptdma_q ' && sudo rmmod ptdma_q"; r "$BENV off" > /dev/null; hog_release; }
trap cleanup EXIT

r "mkdir -p $J" && rsync -a $J/ptdma_q.ko $J/ptq_bench $H.dos.cit.tum.de:$J/ || { echo "PAIR8 FAILED: rsync"; exit 1; }
md5sum $J/ptdma_q.ko $J/ptq_bench | tee $OUT/binaries.md5
[ "$(r "md5sum $J/ptdma_q.ko $J/ptq_bench" | cut -c1-32 | tr '\n' ' ')" = "$(cut -c1-32 $OUT/binaries.md5 | tr '\n' ' ')" ] \
    || { echo "PAIR8 FAILED: binaries on $H differ"; exit 1; }
[ "$(modinfo -F vermagic $J/ptdma_q.ko | cut -d' ' -f1)" = "$(r 'uname -r')" ] || { echo "PAIR8 FAILED: vermagic"; exit 1; }
r "lsmod | grep -q '^ptdma_q '" && { echo "PAIR8 FAILED: a ptdma_q is loaded on $H (stuck run?)"; exit 1; }
r "$BENV on > /dev/null; $BENV show" | tee $OUT/bench_env.txt
r "sudo dmesg -T | tail -1" > $OUT/dmesg_mark.txt

for round in $(seq $ROUNDS); do
    for p in 0 1; do
        echo "== $(date -u +%T) round $round pair8=$p"
        r "sudo insmod $J/ptdma_q.ko uwin_bdf=0000:e1:00.0 pair8=$p" || { echo "PAIR8 FAILED: insmod"; exit 1; }
        r "$PQ/ptq_claim.sh claim $B" || { echo "PAIR8 FAILED: claim"; exit 1; }
        T=900 r "$NUMA $J/ptq_bench --dev $DEV --sizes $SIZES --iters $ITERS" > $OUT/bench_r${round}_p$p.log 2>&1
        echo "bench rc=$?"; cat $OUT/bench_r${round}_p$p.log
        r "$PQ/ptq_claim.sh release $B"
        r "lsmod | grep -q '^ptdma_q ' && sudo rmmod ptdma_q"
    done
done
r "sudo dmesg | grep -iE 'ptdma_q|ptdma|AMD-Vi|IO_PAGE_FAULT|DMAR' | tail -30" | tee $OUT/dmesg.txt
echo "PAIR8 DONE $OUT"
