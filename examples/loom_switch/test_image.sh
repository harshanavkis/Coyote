#!/usr/bin/env bash
# Test a Loom image on amy and rose end to end and write one summary. Run it in tmux on clara (full ~30 min,
# QUICK=1 ~10 min):
#
#   examples/loom_switch/test_image.sh <image.bit> [baseline metrics.tsv]
#
#   env: QUICK=1    a smoke test: fewer iterations, regression steps 3 and B only
#        ORD_AB=1   ORD_CTL A/B on the 1 MiB polled case: off / rose quiet 64 / amy delay 500 / both (DESIGN.md 27);
#                   ORD_SETS="q:d ..." other settings (rose quiet cycles : amy release delay cycles), ORD_N copies
#                   per setting and for the polled/flag runs (default 3000)
#        DEV_EXTRA, AMY_EXTRA  passed to every PTDMA and VM run (e.g. DEV_EXTRA="--ord-quiet 64")
#        SKIP="vm irq ..."     steps to leave out (regress ra ptdma order irq vm)
#
# The software is built first (build_sw.sh), the cards are set up once, and the run holds one hosthog claim.
#   regress  the U280 regression (regress.sh, steps 3BWGLPRCS), compared with the baseline
#   ra       read-ahead start rule A/B: PTDMA window reads (regress step R, 100 copies a size, back to back) with
#            the new rule and with RD_CTL[10] (--ra-drain, the old rule; images before 2026-12-04 ignore the bit)
#   ptdma    PTDMA on rose driven from amy: register writes as 8 B pairs (r0-r4) and as 4 B stores (r0 r1 r3)
#   order    1 MiB device -> host: completion by polling the head register (rw), by a device-written flag (ro)
#            (every PTDMA run: a head or flag seen before its data is an ORDER FAIL line, jigsaw/DESIGN.md C3)
#   irq      rose alone: PTDMA's MSI-X entry pointed at our own address (jigsaw run_selftest.sh MODE=irq)
#   vm       unmodified QEMU + stock guest kernel, ptdma patched (its race, jigsaw/DESIGN.md C7): register reads, dmatest with 16 KiB and 1 MiB buffers (MSI-X), and a
#            4 GiB guest with 8 dmatest threads (RAM above 4 GiB; copies in flight, jigsaw/DESIGN.md C7)
# Writes ~/loom-experiments/test_image/<time>_<image's directory>/summary.txt (a few lines per step; the runs' own
# directories are named in it) and run.log.
set -u
C=$(realpath "$(dirname "$0")/../..")
L=$C/examples/loom_switch; J=$L/jigsaw/scripts
IMG=${1:?usage: test_image.sh <image.bit> [baseline metrics.tsv]}; BASE=${2:-}
[ -f "$IMG" ] || { echo "no image $IMG"; exit 1; }
NAME=$(basename "$(dirname "$(dirname "$(dirname "$IMG")")")")      # ~/coyote-bitstreams/<name>/hw/bitstreams/x.bit
OUT=/home/harshanavkis/loom-experiments/test_image/$(date -u +%Y%m%d_%H%M)_$NAME; mkdir -p $OUT
S=$OUT/summary.txt; : > $S
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
QUICK=${QUICK:-0}
skip() { [[ " ${SKIP:-} " == *" $1 "* ]]; }
sum()  { echo "$*" | tee -a $S; }
dir_of() { grep -oE '/home/harshanavkis/loom-experiments/[^ )]+' "$1" | tail -1; }   # a run's directory, from its log
setup() {
    local try
    for try in 1 2; do
        $C/scripts/fpga/setup_loom_hosts.sh $IMG none amy rose > $OUT/setup.log 2>&1
        [ "$(grep -c '^SETUP OK' $OUT/setup.log)" = 2 ] && return 0
    done
    return 1
}

source $C/scripts/fpga/hosthog_loom.sh
hog_claim ${HOG_MIN:-120} amy rose || { echo "TEST FAILED: hosthog"; exit 1; }
sum "image $IMG md5 $(md5sum $IMG | cut -c1-8); $(cd $C && git log -1 --format='HEAD %h %s' | cut -c1-100)"
[ -n "$BASE" ] && sum "baseline $BASE"
[ $QUICK = 1 ] && sum "QUICK smoke test"
[ -n "${DEV_EXTRA:-}${AMY_EXTRA:-}" ] && sum "extra: rose [${DEV_EXTRA:-}] amy [${AMY_EXTRA:-}]"

echo "== $(date -u +%T) software"
$L/build_sw.sh > $OUT/build_sw.log 2>&1 && sum "build_sw  ok" || { sum "build_sw  FAILED ($OUT/build_sw.log)"; exit 1; }
echo "== $(date -u +%T) cards"
setup && sum "setup     ok: $(grep '^SETUP OK' $OUT/setup.log | sed -E 's/^SETUP OK ([a-z]+): U280 [0-9a-f]+ (.*) \(.*/\1 \2/' | tr '\n' ';')" \
      || { sum "setup     FAILED ($OUT/setup.log)"; exit 1; }

if ! skip regress; then
    echo "== $(date -u +%T) regress"
    st=3BWGLPRCS; [ $QUICK = 1 ] && st=3BW
    (cd $C && env STEPS=$st ${BASE:+COMPARE=$BASE} examples/loom_switch/regress.sh $OUT/regress) > $OUT/regress.log 2>&1
    r=$(grep -m1 -oE 'REGRESS DONE|ABORT: [^(]*' $OUT/regress.log)
    sum "regress   $([ "$r" = "REGRESS DONE" ] && echo PASS || echo "FAIL: $r") $(grep -oE '[0-9]+ metric\(s\) to CHECK' $OUT/regress.log)"
    grep -E '^-- ' $OUT/regress.log | sed -E 's/^-- /  /; s/ +/ /g' | cut -c1-200 | tee -a $S
    grep -E ' CHECK' $OUT/regress.log | grep -v 'to CHECK' | sed -E 's/ +/ /g; s/^/  CHECK /' | tee -a $S
    [ "$r" = "REGRESS DONE" ] || { setup && sum "  (cards set up again after the abort)"; }
fi

if ! skip ra; then
    for rule in new old; do
        echo "== $(date -u +%T) ra $rule"
        (cd $C && env STEPS=R DMA_REPS=100 GB_EXTRA="$([ $rule = old ] && echo --ra-drain)" \
             examples/loom_switch/regress.sh $OUT/ra_$rule) > $OUT/ra_$rule.log 2>&1
        r=$(grep -m1 -oE 'REGRESS DONE|ABORT: [^(]*' $OUT/ra_$rule.log)
        sum "ra_$rule    $([ "$r" = "REGRESS DONE" ] && echo PASS || echo "FAIL: $r") ($(grep -m1 -oE '(new|old \(RD_CTL\[10\]\)) start rule' $OUT/ra_$rule/ptdma_read.client.log))"
        sed -nE 's/^ +(ok|FAIL) +(16384|65536) B: median +([0-9.]+) us, +([0-9.]+) GB\/s.*; us (min .*)/  \2 B: median \3 us \4 GB\/s, \5/p' \
            $OUT/ra_$rule/ptdma_read.client.log | tee -a $S
        [ "$r" = "REGRESS DONE" ] || { setup && sum "  (cards set up again after the abort)"; }
    done
fi

NPT=0
pt() {   # pt <label> <env assignments...>: one run_remote_ptdma.sh, a few summary lines
    local label=$1 d f bad; shift
    echo "== $(date -u +%T) ptdma $label"
    # each run its own ports: a run's control socket may still hold the port when the next starts seconds later
    env NOSETUP=1 IMG=$IMG PORT=$((23000 + 20 * NPT)) "$@" $J/run_remote_ptdma.sh > $OUT/ptdma_$label.log 2>&1
    NPT=$((NPT + 1))
    d=$(dir_of $OUT/ptdma_$label.log)
    sum "$label  $(grep -m1 -oE 'all parts passed|a part FAILED|REMOTE PTDMA FAILED: .*' $OUT/ptdma_$label.log)  ($d)"
    for f in $d/r*.amy.log; do
        [ -f "$f" ] || continue
        grep -hE 'regs (PASS|FAIL)|read back x|size  1048576|flags ahead|TIMEOUT|ORD_CTL' $f \
            | sed -E "s/ +/ /g; s/^ ?/  $(basename $f .amy.log): /" | cut -c1-280 | tee -a $S
        grep -hE 'turns with|quiet-wait|release delay' $f ${f%.amy.log}.rose.log 2>/dev/null | sed -E 's/ +/ /g; s/^/    ORD counter: /' | tee -a $S
        # PCIe ordering (C3): the head register or a flag must never be seen before the data it reports
        bad=$(grep -hoE 'head ahead of data [1-9][0-9]*|[1-9][0-9]* flags ahead of their data' $f | tr '\n' ';')
        [ -n "$bad" ] && sum "  ORDER FAIL $(basename $f .amy.log): $bad"
    done
}
if ! skip ptdma; then
    if [ $QUICK = 1 ]; then
        pt ptdma_pairs PARTS="r0 r1" SIZES=4096,1048576 ITERS=100 BW_ITERS=5 DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="${AMY_EXTRA:-}"
        pt ptdma_w32 PARTS="r0" DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="--w32 ${AMY_EXTRA:-}"
    else
        pt ptdma_pairs PARTS="r0 r1 r2 r3 r4" DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="${AMY_EXTRA:-}"
        pt ptdma_w32 PARTS="r0 r1 r3" DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="--w32 ${AMY_EXTRA:-}"
    fi
fi
if ! skip order; then
    n=${ORD_N:-3000}; [ $QUICK = 1 ] && n=300
    pt order_polled PARTS=rw SIZES=1048576 ITERS=$n BW_ITERS=10 DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="${AMY_EXTRA:-}"
    pt order_flag PARTS=ro ORDER_SIZE=1048576 ITERS=$n DEV_EXTRA="${DEV_EXTRA:-}" AMY_EXTRA="${AMY_EXTRA:-}"
    if [ "${ORD_AB:-0}" = 1 ]; then
        for qd in ${ORD_SETS:-64:0 0:500 64:500}; do
            q=${qd%:*}; d=${qd#*:}
            pt ordab_q${q}_d${d} PARTS=rw SIZES=1048576 ITERS=$n BW_ITERS=10 \
               DEV_EXTRA="$([ $q != 0 ] && echo --ord-quiet $q)" AMY_EXTRA="$([ $d != 0 ] && echo --ord-delay $d)"
        done
    fi
fi

if ! skip irq; then
    echo "== $(date -u +%T) irq"
    env MODE=irq IMG=$IMG ITERS=$([ $QUICK = 1 ] && echo 100 || echo 1000) $J/run_selftest.sh rose 0000:e9:00.2 > $OUT/irq.log 2>&1
    sum "irq       $(grep -m1 -oE 'IRQ CHECK (PASS|FAIL)' $OUT/irq.log || echo 'no verdict')  ($(dir_of $OUT/irq.log))"
    grep -hE '^irq [0-9]' $OUT/irq.log | sed -E 's/ +/ /g; s/\| /|/g; s/^/  /' | cut -c1-210 | tee -a $S
fi

NVM=0
vm() {   # vm <label> <mode> <env...>
    local label=$1 mode=$2; shift 2
    echo "== $(date -u +%T) vm $label"
    # each run its own port, as pt(): the last run's agent may still hold its port (12-04: dmatest1m could not bind)
    env IMG=$IMG DEV_EXTRA="${DEV_EXTRA:-}" PORT=$((24000 + 20 * NVM)) "$@" $J/run_vm.sh $mode > $OUT/vm_$label.log 2>&1
    NVM=$((NVM + 1))
    sum "vm_$label  $(grep -m1 -oE 'dmatest: dma0chan0-copy0: summary .*|guest: done' $OUT/vm_$label.log | sed -E 's/ +/ /g' | cut -c1-120)  ($(dir_of $OUT/vm_$label.log))"
    # every dmatest thread's summary (each line appears twice, console and dmesg): copies and failures added up
    local d; d=$(dir_of $OUT/vm_$label.log)
    if [ "$mode" = dmatest ] && [ -f "$d/guest.log" ]; then
        grep -hoE 'copy[0-9]+: summary [0-9]+ tests, [0-9]+ failures' $d/guest.log | sort -u | awk '{n++; t+=$3; f+=$5}
            END {printf "  dmatest %d thread(s), %d copies, %d failed%s\n", n, t, f, (f || !n) ? " FAIL" : ""}' | tee -a $S
        grep -hE 'guest: ram ' $d/guest.log | sed -E 's/^/  /' | tee -a $S
        grep -hE 'checked against the layout' $OUT/vm_$label.log | sed -E 's/^/  /; s/MISMATCH/MISMATCH/' | tee -a $S
        grep -qE '[1-9][0-9]* MISMATCH' $OUT/vm_$label.log && sum "  LAYOUT FAIL"
    fi
    grep -hE 'guest: pci .*0x1022|guest: BAR2\+0x1008|interrupts forwarded|host interrupts|VM FAILED' $OUT/vm_$label.log \
        | sed -E 's/ +/ /g; s/^/  /; s/vfu: config reads.*\| interrupts/interrupts/' | cut -c1-180 | sort -u | tee -a $S
}
if ! skip vm; then
    vm regs regs
    vm dmatest16k dmatest DT_SIZE=16384 DT_ITERS=$([ $QUICK = 1 ] && echo 100 || echo 1000)
    vm dmatest1m dmatest DT_SIZE=1048576 DT_ITERS=$([ $QUICK = 1 ] && echo 100 || echo 1000)
    # a 4 GiB guest (2 GiB of its RAM from guest physical 4 GiB, rose's window 3), 8 threads: copies in flight (C7)
    vm dmatest4g_t8 dmatest RAM_MB=4096 DT_THREADS=8 DT_SIZE=1048576 DT_ITERS=$([ $QUICK = 1 ] && echo 100 || echo 1000)
fi

sum "TEST DONE $(date -u +%T): $(grep -cE ' FAIL|FAILED|TIMEOUT|a part FAILED' $S) failure line(s); summary $S"
