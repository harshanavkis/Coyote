#!/usr/bin/env bash
# Jigsaw on Loom, diagnostic on rose alone: PTDMA under VFIO, registers written locally, three copies
# (DRAM -> DRAM, DRAM -> uwin peer-to-peer write, uwin -> DRAM peer-to-peer read; remote_ptdma --selftest).
# The uwin has no window programmed: a peer-to-peer write is dropped and counted by loom_ingress, a read answered
# with all ones and counted by loom_read - the counters say whether PTDMA's accesses reached the U280.
#   run_selftest.sh [host=rose] [bdf=0000:e9:00.2]
# vfio-pci FLRs the function on open/close; after an FLR PTDMA's DMA fails (AXI slave error, Q_STATUS 0x413) until
# (presumably) a reboot. So the function's resets are disabled (reset_method = '') before binding, restored after.
# MODE=irq: remote_ptdma --irq instead (PTDMA's MSI-X entry pointed at our own address; one IOVA, ITERS copies per size).
set -u
MODE=${MODE:-selftest}
H=${1:-rose}; BDF=${2:-0000:e9:00.2}   # e8:00.2 on rose: DMA broken since vfio-pci FLRed it (11-17)
C=/scratch/harshanavkis/loom-proj/Coyote; SW=$C/examples/loom_switch/jigsaw/sw/build
IMG=${IMG:-/home/harshanavkis/coyote-bitstreams/loom-switch-w38hdr1g/hw/bitstreams/cyt_top.bit}   # the standard image (md5 a0a11524, 821c5010, 1 GiB pages; w38arb1g until 2026-12-17, w38 until 2026-12-11, c3 until 2026-12-09, f6m until 2026-12-05)
OUT=/home/harshanavkis/loom-experiments/jigsaw/$(date -u +%Y%m%d_%H%M%S)_${MODE}_$H; mkdir -p $OUT
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
on() { timeout ${T:-120} ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; }
source $C/scripts/fpga/hosthog_loom.sh
hog_claim 20 $H || { echo "SELFTEST FAILED: hosthog"; exit 1; }
release_ptdma() {
    on $H "D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/driver_override > /dev/null; \
           [ -e \$D/driver ] && [ \"\$(basename \$(readlink \$D/driver))\" = vfio-pci ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; \
           echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; echo default | sudo tee \$D/reset_method > /dev/null; echo \"$H $BDF -> \$(basename \$(readlink \$D/driver))\""
}
trap 'on $H "sudo pkill -x remote_ptdma" > /dev/null 2>&1; release_ptdma; hog_release' EXIT

on $H "mkdir -p $SW/coyote" && rsync -a $SW/remote_ptdma $H.dos.cit.tum.de:$SW/ && rsync -a $SW/coyote/libcoyote.so $H.dos.cit.tum.de:$SW/coyote/ \
    || { echo "SELFTEST FAILED: rsync"; exit 1; }
if ! on $H "lsmod | grep -q '^loom_coyote' && ls /dev/loom_fpga_0_v0 > /dev/null 2>&1"; then
    echo "== $(date -u +%T) no Loom driver on $H: setup $IMG"
    $C/scripts/fpga/setup_loom_hosts.sh $IMG none $H > $OUT/setup.log 2>&1
    grep -E '^SETUP|FAILED' $OUT/setup.log; grep -q '^SETUP OK' $OUT/setup.log || { echo "SELFTEST FAILED: setup"; exit 1; }
fi
on $H "lspci -s e1:00.0; lsmod | grep '^loom_coyote'"
on $H "sudo modprobe vfio-pci; D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/reset_method > /dev/null; echo \"reset_method: [\$(cat \$D/reset_method)]\" >&2; echo vfio-pci | sudo tee \$D/driver_override > /dev/null; \
       [ -e \$D/driver ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; \
       basename \$(readlink \$D/driver)" | tee $OUT/vfio.txt
grep -qx vfio-pci $OUT/vfio.txt || { echo "SELFTEST FAILED: vfio-pci bind"; exit 1; }
MARK=$(on $H "sudo dmesg | tail -1 | cut -d']' -f1 | tr -d '[ '")
echo "== $(date -u +%T) $MODE"
if [ $MODE = irq ]; then
    for IOVA in ${IOVAS:-0x40000000}; do T=400 on $H "cd $SW && sudo timeout 360 ./remote_ptdma --irq --pci $BDF --iova $IOVA --iters ${ITERS:-1000}"; done
else
    for IOVA in ${IOVAS:-0x40000000 0x200000000}; do T=200 on $H "cd $SW && sudo timeout 180 ./remote_ptdma --selftest --pci $BDF --iova $IOVA"; done
fi
echo "-- dmesg $H since the $MODE (IOMMU / vfio / PCIe errors):"
on $H "sudo dmesg | awk -v m=$MARK '{t=\$0; sub(/^\\[ */,\"\",t); sub(/\\].*/,\"\",t); if (t+0 > m+0) print}' | grep -iE 'AMD-Vi|IO_PAGE|iommu|vfio|AER|e8:00.2|e1:00.0|error' | grep -v 'Modules linked' | tail -20"
echo "${MODE^^} DONE $OUT"
