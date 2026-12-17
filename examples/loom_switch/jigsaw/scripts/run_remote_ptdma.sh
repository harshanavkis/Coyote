#!/usr/bin/env bash
# Jigsaw on Loom, bare metal: PTDMA on rose (0000:e8:00.2) driven from amy only through Loom windows (remote_ptdma).
# Hosts: amy (driver) and rose (device) only. vfio-pci FLRs the function on open/close and an FLR breaks PTDMA's
# DMA (11-17), so the function's resets are disabled (reset_method = '') before binding, restored after. Cards: the standard image (IMG=, loom-switch-w38hdr1g) on both U280s, V80s untouched (setup V80 'none').
# Runs (one card setup):  r0 regs (gate: register reads/writes through Loom)
#                         r1 rose read-ahead ON:  lat, order, bw
#                         r2 rose read-ahead OFF: lat, bw
#                         r3 rose read-ahead ON:  wr (device -> host, only writes cross Loom), rd (host -> device, reads)
#                         r4 rose read-ahead OFF: rd
# After each run: RoCE nstats on both hosts; at the end dmesg (IOMMU faults, vfio, coyote) and PTDMA back to ptdma.
#   run_remote_ptdma.sh            (env: IMG, MB, ITERS, SIZES, BW_ITERS, PARTS="r0 r1 r2", RING=remote|local)
#                                  AMY_EXTRA=--w32: the driver writes registers as 4 B stores (needs masked writes)
#                                  RO_OFF="rose" (or "amy rose"): clear relaxed ordering on that U280 after setup
#                                  part rw: rose read-ahead on, wr only (device -> host writes)
#                                  part ro: rose read-ahead on, order only (copy ORDER_SIZE + flag; flag checked, no register read)
#                                  NOSETUP=1: the cards are already up with $IMG (test_image.sh)
#                                  DEV_EXTRA="--ord-quiet 64" / AMY_EXTRA="--ord-delay 200": ORD_CTL (jigsaw U4 / U2)
set -u
C=/scratch/harshanavkis/loom-proj/Coyote; J=$C/examples/loom_switch/jigsaw; SW=$J/sw/build
IMG=${IMG:-/home/harshanavkis/coyote-bitstreams/loom-switch-w38hdr1g/hw/bitstreams/cyt_top.bit}   # the standard image (md5 a0a11524, 821c5010, 1 GiB pages; w38arb1g until 2026-12-17, w38 until 2026-12-11, c3 until 2026-12-09, f6m until 2026-12-05)
ROSE_IP=131.159.102.21; BDF=${BDF:-0000:e9:00.2};   # e8:00.2 on rose: DMA broken since vfio-pci FLRed it (11-17)
 PORT=${PORT:-22300}; MB=${MB:-32}
ITERS=${ITERS:-1000}; SIZES=${SIZES:-64,256,4096,65536,1048576}; BW_ITERS=${BW_ITERS:-20}; PARTS=${PARTS:-"r0 r1 r2"}
RING=${RING:-remote}   # local = diagnostic: descriptor ring in rose's memory (2 MiB), written by amy through Loom
BENV=/home/harshanavkis/loom-experiments/bench_env.sh
NUMA="/nix/store/4sjg21zq04394ci22lj67vgpw7ykw9bg-numactl-2.0.18/bin/numactl -C 32,33 -m 1"
OUT=/home/harshanavkis/loom-experiments/jigsaw/$(date -u +%Y%m%d_%H%M%S)_remote_ptdma_ring${RING:-remote}; mkdir -p $OUT
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
on() { timeout ${T:-120} ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; }

source $C/scripts/fpga/hosthog_loom.sh
hog_claim 120 amy rose || { echo "REMOTE PTDMA FAILED: hosthog"; exit 1; }
release_ptdma() {   # rose: PTDMA back to the stock driver
    on rose "D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/driver_override > /dev/null; \
             [ -e \$D/driver ] && [ \"\$(basename \$(readlink \$D/driver))\" = vfio-pci ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; \
             echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; echo default | sudo tee \$D/reset_method > /dev/null; echo \"rose $BDF -> \$(basename \$(readlink \$D/driver))\""
}
cleanup() {
    for h in amy rose; do on $h "sudo pkill -x remote_ptdma" > /dev/null 2>&1; done
    release_ptdma
    for h in amy rose; do on $h "$BENV off" > /dev/null; done
    hog_release
}
trap cleanup EXIT

echo "== $(date -u +%T) binaries, image"
for h in amy rose; do
    on $h "mkdir -p $SW/coyote" && rsync -a $SW/remote_ptdma $h.dos.cit.tum.de:$SW/ \
        && rsync -a $SW/coyote/libcoyote.so $h.dos.cit.tum.de:$SW/coyote/ || { echo "REMOTE PTDMA FAILED: rsync $h"; exit 1; }
done
md5sum $SW/remote_ptdma $SW/coyote/libcoyote.so $IMG | tee $OUT/binaries.md5
for h in amy rose; do
    [ "$(on $h "md5sum $SW/remote_ptdma $SW/coyote/libcoyote.so" | cut -c1-32 | tr '\n' ' ')" = \
      "$(sed -n '1,2p' $OUT/binaries.md5 | cut -c1-32 | tr '\n' ' ')" ] || { echo "REMOTE PTDMA FAILED: binaries on $h differ"; exit 1; }
done
(cd $C && git log -1 --format='HEAD %h %s' && git diff --stat 60c35ae3 HEAD -- hw examples/loom_switch/hw cmake) | tee $OUT/provenance.txt

if [ "${NOSETUP:-0}" = 1 ]; then   # the caller (test_image.sh) has set the cards up with $IMG
    echo "== $(date -u +%T) cards: set up by the caller with $IMG"
else
    echo "== $(date -u +%T) cards: $IMG on amy + rose (V80s untouched)"
    for try in 1 2; do
        $C/scripts/fpga/setup_loom_hosts.sh $IMG none amy rose > $OUT/setup.try$try.log 2>&1
        [ "$(grep -c '^SETUP OK' $OUT/setup.try$try.log)" = 2 ] && break
    done
    grep -E '^SETUP|FAILED' $OUT/setup.try$try.log
    [ "$(grep -c '^SETUP OK' $OUT/setup.try$try.log)" = 2 ] || { echo "REMOTE PTDMA FAILED: setup"; exit 1; }
fi

for h in amy rose; do on $h "$BENV on > /dev/null; $BENV show" > $OUT/bench_env_$h.txt; done
for h in ${RO_OFF:-}; do   # relaxed ordering off on this host's U280 (Loom's driver enables it at probe)
    on $h "sudo setpci -s e1:00.0 CAP_EXP+8.w=0000:0010; echo \"$h U280 DevCtl: \$(sudo lspci -vvv -s e1:00.0 | grep -o 'RlxdOrd[+-]' | head -1)\"" | tee -a $OUT/relaxed_ordering.txt
done
echo "== $(date -u +%T) rose: PTDMA $BDF -> vfio-pci"
on rose "sudo modprobe vfio-pci; D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/reset_method > /dev/null; echo \"reset_method: [\$(cat \$D/reset_method)]\" >&2; echo vfio-pci | sudo tee \$D/driver_override > /dev/null; \
         [ -e \$D/driver ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; \
         basename \$(readlink \$D/driver)" | tee $OUT/rose_vfio.txt
grep -qx vfio-pci $OUT/rose_vfio.txt || { echo "REMOTE PTDMA FAILED: vfio-pci bind"; exit 1; }
for h in amy rose; do on $h "sudo dmesg | tail -1" > $OUT/dmesg_mark_$h.txt; done

nst() {   # nst <tag>: RoCE counters on both hosts; 1 if any loss / retransmission
    local h out bad=0
    for h in amy rose; do
        out=$(on $h "sudo cat /sys/kernel/loom_sysfs_0/cyt_attr_nstats" | sed 's/\x1b\[[0-9;]*m//g' | grep -E '^(ROCE (RX|TX)|PSN|Retrans|STRM)' | tr '\n' ' ')
        echo "nstats $1 $h: $out" >> $OUT/nstats.log
        echo "$out" | grep -qE 'PSN drop cnt: *0 .*Retrans cnt: *0' || bad=1
    done
    return $bad
}
run() {   # run <tag> <rose read-ahead on|off> <amy args...>
    local tag=$1 ra=$2; shift 2
    echo "== $(date -u +%T) $tag: rose read-ahead $ra, amy $*"
    T=1000 on rose "cd $SW && sudo timeout 950 $NUMA ./remote_ptdma --dev --pci $BDF --mb $MB --port $PORT --ra $ra --ring $RING ${DEV_EXTRA:-}" > $OUT/$tag.rose.log 2>&1 & local rp=$!
    sleep 5
    T=1000 on amy "cd $SW && sudo timeout 900 $NUMA ./remote_ptdma --drv $ROSE_IP --mb $MB --port $PORT $* ${AMY_EXTRA:-}" > $OUT/$tag.amy.log 2>&1
    local arc=$?; wait $rp; local rrc=$?
    PORT=$((PORT + 2))
    echo "-- amy (rc $arc):"; cat $OUT/$tag.amy.log; echo "-- rose (rc $rrc):"; cat $OUT/$tag.rose.log
    nst $tag || echo "  ($tag: RoCE loss counters non-zero, see nstats.log)"
    grep -q 'REMOTE PTDMA PASS' $OUT/$tag.amy.log
}

ok=1
for p in $PARTS; do
    case $p in
    r0) run r0_regs on --phases regs || { ok=0; break; } ;;
    r1) run r1_ra_on on --phases lat,order,bw --sizes $SIZES --iters $ITERS --bw-iters $BW_ITERS || ok=0 ;;
    r2) run r2_ra_off off --phases lat,bw --sizes $SIZES --iters $ITERS --bw-iters $BW_ITERS || ok=0 ;;
    r3) run r3_dir_ra_on on --phases wr,rd --sizes $SIZES --iters $ITERS --bw-iters $BW_ITERS || ok=0 ;;
    r4) run r4_dir_ra_off off --phases rd --sizes $SIZES --iters $ITERS --bw-iters $BW_ITERS || ok=0 ;;
    rw) run rw_ra_on on --phases wr --sizes $SIZES --iters $ITERS --bw-iters $BW_ITERS || ok=0 ;;
    ro) run ro_ra_on on --phases order --order-size ${ORDER_SIZE:-1048576} --iters $ITERS || ok=0 ;;
    esac
done

for h in amy rose; do
    echo "-- dmesg $h since the start:"
    on $h "sudo dmesg | sed -n '/$(sed 's/[][\/.*^$]/\\&/g' $OUT/dmesg_mark_$h.txt)/,\$p' | tail -n +2 | grep -iE 'AMD-Vi|IO_PAGE_FAULT|vfio|ptdma|coyote|loom|error|fail' | tail -25" | tee $OUT/dmesg_$h.txt
done
[ $ok = 1 ] && echo "REMOTE PTDMA RUN DONE: all parts passed ($OUT)" || echo "REMOTE PTDMA RUN DONE: a part FAILED ($OUT)"
