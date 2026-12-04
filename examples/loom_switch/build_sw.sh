#!/usr/bin/env bash
# Build all the Loom software the experiments use, for the hosts' kernel, on clara. Up-to-date parts are skipped
# (make; libvfio-user and the driver only when missing). Run from anywhere:
#
#   examples/loom_switch/build_sw.sh [--clean] [--driver]
#
#   1 Loom's tools (sw: uwin_probe, get_bench, uwin_pingpong, loom_bytes, ...)           -> sw/build
#   2 libvfio-user, outside the repo (LIBVFIO_DIR; cloned from github.com/nutanix/libvfio-user if missing)
#   3 Jigsaw on Loom (jigsaw/sw: remote_ptdma, loom_vfu)                                 -> jigsaw/sw/build
#   4 PTDMA modules for the hosts' kernel (ptdma: ptdma_q with pair8, ptdma_bw) and ptq_bench; the regression's copy
#     ~/loom-experiments/ptdma_q/ptdma_q.ko.k<KVER> (regress.sh steps P, R, C)
#   5 the VM guest's initramfs (jigsaw/vm/mk_initrd.sh)                                  -> jigsaw/vm/out
#   6 Loom's kernel driver for the hosts' kernel (driver/k<KVER>/loom_coyote{,_qdma}.ko), if missing or --driver
#
# --clean starts the CMake builds (1, 3) from scratch. Ends with "BUILD_SW DONE" or "BUILD FAILED <part>".
set -uo pipefail
C=$(realpath "$(dirname "$0")/../..")
L=$C/examples/loom_switch
KVER=${KVER:-6.18.63}
KD=${KD:-/nix/store/6srzgnkpcrih429lmllyjnyjwmvvncad-linux-6.18.63-dev/lib/modules/6.18.63/build}
KGCC='export PATH=/nix/store/1pin5ppvqb4k98yms7xw7xpwb88gilwh-gcc-wrapper-15.3.0/bin:/nix/store/7npg499d1xbb604shcwfzvx7gv3s1mcp-binutils-wrapper-2.46/bin:$PATH'
LIBVFIO_DIR=${LIBVFIO_DIR:-/scratch/harshanavkis/loom-proj/libvfio-user}
PQ=/home/harshanavkis/loom-experiments/ptdma_q
CLEAN=0; DRIVER=0
for a in "$@"; do case $a in --clean) CLEAN=1 ;; --driver) DRIVER=1 ;; *) sed -n '2,16p' "$0"; exit 2 ;; esac; done

fail() { echo "BUILD FAILED $1"; [ -n "${2:-}" ] && tail -20 "$2"; exit 1; }
cmake_build() {   # cmake_build <dir> [targets]
    local d=$1; shift
    [ $CLEAN = 1 ] && rm -rf "$d/build"
    mkdir -p "$d/build"
    (cd "$d/build" && nix-shell "$C/shell.nix" --run "cmake .. > cmake.log 2>&1 && make -j16 $* > make.log 2>&1") \
        || fail "$d" "$d/build/make.log"
    echo "   ok: $d/build"
}

echo "== $(date -u +%T) 1 Loom tools"
cmake_build "$L/sw"

echo "== $(date -u +%T) 2 libvfio-user"
if [ ! -f "$LIBVFIO_DIR/install/lib/libvfio-user.a" ]; then
    [ -d "$LIBVFIO_DIR" ] || git clone -q https://github.com/nutanix/libvfio-user.git "$LIBVFIO_DIR" || fail libvfio-user
    (cd "$LIBVFIO_DIR" && nix-shell -p meson ninja pkg-config json_c cmocka gcc --run \
        "meson setup build -Ddefault_library=static -Dbuildtype=release -Dprefix=\$PWD/install > build.log 2>&1 && ninja -C build install >> build.log 2>&1") \
        || fail libvfio-user "$LIBVFIO_DIR/build.log"
fi
echo "   ok: $LIBVFIO_DIR/install"

echo "== $(date -u +%T) 3 Jigsaw on Loom"
cmake_build "$L/jigsaw/sw" remote_ptdma loom_vfu

echo "== $(date -u +%T) 4 PTDMA modules for $KVER"
(cd "$L/ptdma" && nix-shell "$C/shell.nix" --run "$KGCC; make KDIR=$KD > make.log 2>&1 && g++ -O2 -std=c++17 -pthread -o ptq_bench ptq_bench.cpp >> make.log 2>&1") \
    || fail ptdma "$L/ptdma/make.log"
[ "$(modinfo -F vermagic "$L/ptdma/ptdma_q.ko" | cut -d' ' -f1)" = "$KVER" ] || fail "ptdma (vermagic is not $KVER)"
mkdir -p "$PQ" && cp -f "$L/ptdma/ptdma_q.ko" "$PQ/ptdma_q.ko.k$KVER"
echo "   ok: $L/ptdma/{ptdma_q,ptdma_bw}.ko, ptq_bench; $PQ/ptdma_q.ko.k$KVER"

echo "== $(date -u +%T) 5 guest initramfs"
(cd "$L/jigsaw/vm" && nix-shell -p xz cpio gzip --run ./mk_initrd.sh > mk_initrd.log 2>&1) || fail initrd "$L/jigsaw/vm/mk_initrd.log"
echo "   ok: $(tail -1 "$L/jigsaw/vm/mk_initrd.log")"

echo "== $(date -u +%T) 6 Loom driver for $KVER"
DK=$C/driver/k$KVER
if [ $DRIVER = 1 ] || [ ! -f "$DK/loom_coyote.ko" ] || [ ! -f "$DK/loom_coyote_qdma.ko" ]; then
    (cd "$C/driver" && nix-shell ../shell.nix --run "$KGCC; make BUILD_DIR=\$PWD/k$KVER KERNELDIR=$KD > k$KVER.make.log 2>&1 && make DMA=qdma BUILD_DIR=\$PWD/kq KERNELDIR=$KD >> k$KVER.make.log 2>&1" \
        && cp kq/loom_coyote.ko "k$KVER/loom_coyote_qdma.ko" && rm -rf kq) || fail driver "$C/driver/k$KVER.make.log"
fi
echo "   ok: $DK/loom_coyote.ko, loom_coyote_qdma.ko"
echo "BUILD_SW DONE"
