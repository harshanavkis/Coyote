#!/usr/bin/env bash
# The guest for Jigsaw on Loom: the hosts' own kernel (6.18.63, stock) and an initramfs with a static busybox, the
# modules virt-dma, ptdma and dmatest, and an init that runs one test and powers off. ptdma is the PATCHED one
# (mk_ptdma_fix.sh, built if missing): the stock driver's completion race fails copies at random (C7, DESIGN.md 7);
# owner 2026-12-16: always the patched one.
#   mk_initrd.sh [out_dir]          -> out_dir/initrd.cpio.gz (default examples/loom_switch/jigsaw/vm/out)
#   env PTDMA_KO=<ptdma.ko>|stock   another ptdma module / the kernel's stock one (only to show the race)
# The test is chosen on the kernel command line, jig=<mode>:
#   lspci    list the guest's PCI devices
#   regs     the PTDMA function's queue registers, read through its BAR2 (devmem)
#   dmatest  ptdma driver + stock dmatest (interrupt-driven completions): DT_ITERS copies, DT_SIZE buffer
set -euo pipefail
HERE=$(realpath "$(dirname "$0")"); OUT=${1:-$HERE/out}
PTDMA_KO=${PTDMA_KO:-$HERE/out/ptdma_fix/ptdma.ko}
[ "$PTDMA_KO" = "$HERE/out/ptdma_fix/ptdma.ko" ] && [ ! -f "$PTDMA_KO" ] && "$HERE/mk_ptdma_fix.sh"
MODS=/nix/store/a0bh0c3y9i92hcjrc7c6k8vh6wcf52vm-linux-6.18.63-modules/lib/modules/6.18.63/kernel/drivers/dma
BB=$(nix build --no-link --print-out-paths nixpkgs#pkgsStatic.busybox)/bin/busybox
R=$(mktemp -d)
trap 'rm -rf $R' EXIT
mkdir -p $R/{bin,dev,proc,sys,lib/modules} $OUT
cp $BB $R/bin/busybox
for a in sh mount cat echo ls sleep dmesg grep sed awk insmod poweroff devmem printf seq head tail cut tr md5sum od; do ln -s busybox $R/bin/$a; done
for m in virt-dma.ko.xz amd/ptdma/ptdma.ko.xz dmatest.ko.xz; do xz -dc $MODS/$m > $R/lib/modules/$(basename $m .xz); done
[ "$PTDMA_KO" = stock ] || cp -f "$PTDMA_KO" $R/lib/modules/ptdma.ko
cat > $R/init <<'EOF'
#!/bin/sh
mount -t proc proc /proc; mount -t sysfs sys /sys; mount -t devtmpfs dev /dev
arg() { sed -n "s/.*\b$1=\([^ ]*\).*/\1/p" /proc/cmdline; }
mode=$(arg jig); iters=$(arg dt_iters); size=$(arg dt_size); threads=$(arg dt_threads)
echo "guest: kernel $(cat /proc/sys/kernel/osrelease), mode ${mode:-none}"
pt=
for d in /sys/bus/pci/devices/*; do
    v=$(cat $d/vendor); i=$(cat $d/device)
    echo "guest: pci $(basename $d) $v:$i class $(cat $d/class)"
    [ "$v:$i" = "0x1022:0x1498" ] && pt=$d
done
case $mode in
regs)
    [ -n "$pt" ] || { echo "guest: no PTDMA function"; poweroff -f; }
    b2=$(sed -n 3p $pt/resource | cut -d' ' -f1)
    echo "guest: PTDMA $(basename $pt) BAR2 at $b2"
    for o in 0x1000 0x1004 0x1008 0x100c 0x1010 0x1100 0x1104; do
        echo "guest: BAR2+$o = $(devmem $(printf 0x%x $((b2 + o))) 32)"
    done
    # PTDMA's vendor-specific capabilities (0x48, 8 B; extended 0x100, 16 B): read through loom_vfu, which forwards
    # them to the device on rose (vm_proto.hpp vendor_range)
    echo "guest: config 0x48: $(od -A n -t x1 -j 72 -N 8 $pt/config | tr -s ' ')"
    echo "guest: config 0x100: $(od -A n -t x1 -j 256 -N 16 $pt/config | tr -s ' ')" ;;
dmatest)
    echo "guest: ptdma.ko md5 $(md5sum /lib/modules/ptdma.ko | cut -c1-8)"
    insmod /lib/modules/virt-dma.ko && insmod /lib/modules/ptdma.ko || { echo "guest: insmod failed"; poweroff -f; }
    sleep 1
    ls /sys/class/dma/
    grep -i 'System RAM' /proc/iomem | sed 's/^/guest: ram /'
    insmod /lib/modules/dmatest.ko timeout=5000 iterations=${iters:-1000} test_buf_size=${size:-16384} \
        threads_per_chan=${threads:-1} max_channels=1
    echo dma0chan0 > /sys/module/dmatest/parameters/channel
    echo 1 > /sys/module/dmatest/parameters/run
    n=0
    while [ "$(cat /sys/module/dmatest/parameters/run)" = Y ] && [ $n -lt 600 ]; do sleep 1; n=$((n + 1)); done
    dmesg | grep -E 'dmatest|ptdma|pt_|DMAR|IOMMU|error' | tail -20
    grep . /proc/interrupts | grep -i -E 'pt|CPU' | head -5 ;;
esac
echo "guest: done"
poweroff -f
EOF
chmod +x $R/init
(cd $R && find . | cpio -o -H newc --quiet | gzip -9) > $OUT/initrd.cpio.gz
echo "$OUT/initrd.cpio.gz $(du -h $OUT/initrd.cpio.gz | cut -f1) ptdma.ko $(md5sum < $R/lib/modules/ptdma.ko | cut -c1-8)$([ "$PTDMA_KO" = stock ] && echo " STOCK")"
