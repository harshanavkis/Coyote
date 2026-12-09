#!/usr/bin/env bash
# The guest's ptdma.ko with ptdma-status-lock.patch (C7, DESIGN.md section 7): Linux 6.18.63's ptdma, where
# pt_check_status_trans() reads and acknowledges the queue's interrupt status and takes the command it belongs to
# under a lock. Unpatched, the IRQ handler and pt_tx_status() (dmatest calls it after every copy) can both handle one
# completion; the second completes the command the first has just started, before PTDMA has run it.
#   mk_ptdma_fix.sh [out_dir]       -> out_dir/ptdma.ko (default examples/loom_switch/jigsaw/vm/out/ptdma_fix)
# Then: PTDMA_KO=<out_dir>/ptdma.ko mk_initrd.sh <initrd dir>, and VMD=<initrd dir> run_vm.sh dmatest.
set -euo pipefail
HERE=$(realpath "$(dirname "$0")")
OUT=${1:-$HERE/out/ptdma_fix}
KVER=6.18.63
KD=/nix/store/6srzgnkpcrih429lmllyjnyjwmvvncad-linux-6.18.63-dev/lib/modules/6.18.63/build
SRC_DRV=/nix/store/l81wl9h21hgpmsqg8ypa6ia0jmw47zf5-linux-6.18.63.tar.xz.drv   # the kernel's source tarball
KGCC='export PATH=/nix/store/1pin5ppvqb4k98yms7xw7xpwb88gilwh-gcc-wrapper-15.3.0/bin:/nix/store/7npg499d1xbb604shcwfzvx7gv3s1mcp-binutils-wrapper-2.46/bin:$PATH'
TAR=$(nix-store -r $SRC_DRV | tail -1)
rm -rf "$OUT/src" && mkdir -p "$OUT/src"
tar -xJf "$TAR" -C "$OUT/src" --strip-components=1 linux-$KVER/drivers/dma/dmaengine.h linux-$KVER/drivers/dma/virt-dma.h linux-$KVER/drivers/dma/amd/ptdma \
    linux-$KVER/drivers/dma/amd/ae4dma/ae4dma.h
(cd "$OUT/src" && patch -p1 < "$HERE/ptdma-status-lock.patch")
M=$OUT/src/drivers/dma/amd/ptdma
nix-shell "$HERE/../../../../shell.nix" --run "$KGCC; make -C $KD M=$M CONFIG_AMD_PTDMA=m modules" > "$OUT/make.log" 2>&1 \
    || { tail -20 "$OUT/make.log"; echo "PTDMA_FIX FAILED"; exit 1; }
cp -f "$M/ptdma.ko" "$OUT/ptdma.ko"
[ "$(modinfo -F vermagic "$OUT/ptdma.ko" | cut -d' ' -f1)" = "$KVER" ] || { echo "PTDMA_FIX FAILED: vermagic"; exit 1; }
echo "$OUT/ptdma.ko $(md5sum < "$OUT/ptdma.ko" | cut -c1-8) (patch $(md5sum < "$HERE/ptdma-status-lock.patch" | cut -c1-8))"
