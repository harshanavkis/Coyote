#!/usr/bin/env bash
# Start a Loom build in tmux with the standard arguments (build_bitstream.sh
# underneath: provenance in BUILD_INFO.txt, tmux session bit_<build_name>).
#
#   scripts/fpga/build_loom.sh switch <build_name> [cmake args...]   # U280, examples/loom_switch
#   scripts/fpga/build_loom.sh ce     <build_name> [cmake args...]   # V80,  examples/loom_ce
#   scripts/fpga/build_loom.sh rdma   <build_name> [cmake args...]   # U280, examples/09_perf_rdma (the RDMA baseline)
#   scripts/fpga/build_loom.sh switch55 <build_name> [cmake args...] # U55C, examples/loom_switch (HACC)
#   scripts/fpga/build_loom.sh rdma55 <build_name> [cmake args...]   # U55C, examples/09_perf_rdma (the RDMA baseline on HACC, for GPUs)
#
# Extra cmake args come after the standard ones, so they override them.
# Then: scripts/fpga/wait_build.sh <switch|switch55|ce|rdma> <build_name> [stage_name]
set -euo pipefail
REPO=$(realpath "$(dirname "$0")/../..")
[ $# -ge 2 ] || { sed -n '2,9p' "$0"; exit 2; }
WHAT=$1 NAME=$2; shift 2

case $WHAT in
    # Both U280 images link into the QDMA static of loom-switch-w38 (since
    # 2026-12-09, 9eea0e10: BAR4 256 GiB, so a shell is built with the same
    # BPSS_BAR_BITS 38, the uwin 128 GiB; before it loom-switch-c3 f2f8eb28 at
    # 28 bits since 2026-12-05, loom-switch-qdma64 since 2026-10-15;
    # examples/loom_switch/hw/static is the older XDMA static). A static
    # build: -DBUILD_STATIC=1 -DBUILD_SHELL=0 (keeps BPSS_BAR_BITS 38)
    switch) DEV=u280; HW=examples/loom_switch/hw
            STD=(-DACK_GAP_CYCLES=16 -DBUILD_SHELL=1 -DBUILD_STATIC=0
                 -DSTATIC_PATH=/home/harshanavkis/coyote-bitstreams/loom-switch-w38/static -DSTATIC_DMA=qdma
                 -DBPSS_BAR_BITS=38) ;;
    # The U55C (HACC): the same switch and QDMA static as the U280 (same package, PCIe block PCIE4C_X1Y1, quad and
    # pins), 1 GiB huge pages. Its static: build once with -DBUILD_STATIC=1 -DBUILD_SHELL=0 (wait_build.sh stages
    # checkpoints/static_routed_locked.dcp to <stage>/static), then shell-only builds link into it (STATIC_PATH).
    switch55) DEV=u55c; HW=examples/loom_switch/hw
            STD=(-DACK_GAP_CYCLES=16 -DBUILD_SHELL=1 -DBUILD_STATIC=0
                 -DSTATIC_PATH=/home/harshanavkis/coyote-bitstreams/loom-u55c-w38arb1g/static -DSTATIC_DMA=qdma
                 -DBPSS_BAR_BITS=38 -DTLBL_BITS=30) ;;
    rdma)   DEV=u280; HW=examples/09_perf_rdma/hw
            STD=(-DACK_GAP_CYCLES=16 -DBUILD_SHELL=1 -DBUILD_STATIC=0
                 -DSTATIC_PATH=/home/harshanavkis/coyote-bitstreams/loom-switch-w38/static -DSTATIC_DMA=qdma
                 -DBPSS_BAR_BITS=38) ;;
    # The RDMA baseline on the U55C: the settings of switch55, so both images fit the same cards and driver. A FULL build (static + shell,
    # ~9 h), as every working U55C image: linking this shell into the saved U55C static fails in placement (dec18_u55c_rdma, 2026-12-18:
    # Place 30-99, locked LUT pins on inst_static/inst_cnvrt_static/.../decouple[2])
    rdma55) DEV=u55c; HW=examples/09_perf_rdma/hw
            STD=(-DACK_GAP_CYCLES=16 -DSTATIC_PATH=/home/harshanavkis/coyote-bitstreams/loom-u55c-w38arb1g/static -DSTATIC_DMA=qdma
                 -DBPSS_BAR_BITS=38 -DTLBL_BITS=30 -DBUILD_STATIC=1 -DBUILD_SHELL=0) ;;
    ce)     DEV=v80;  HW=examples/loom_ce/hw
            STD=(-DBUILD_SHELL=1 -DBUILD_STATIC=0
                 -DSTATIC_PATH=/home/harshanavkis/coyote-bitstreams/loom-ce-static_ot16/static -DBUILD_OPT=1) ;;
    *) echo "first argument: switch, switch55, ce, rdma or rdma55" >&2; exit 2 ;;
esac

[ -z "$(git -C "$REPO" status --short --untracked-files=no)" ] \
    || echo "WARNING: uncommitted changes; the image will not match HEAD (BUILD_INFO lists them)" >&2
exec "$REPO/scripts/fpga/build_bitstream.sh" "$DEV" "$REPO/$HW" "$NAME" "${STD[@]}" "$@"
