#!/usr/bin/env bash
# Every Loom experiment on amy and rose, for checking a hardware change: run
# it after every new image. From clara:
#
#   examples/loom_switch/regress.sh OUTDIR [--setup <u280.bit> <v80.pdi>]
#
#   --setup  first bring both hosts' cards up with these images
#            (scripts/fpga/setup_loom_hosts.sh); without it the cards must
#            already be up (U280 loom_switch image, V80 loom_ce image)
#
# The whole run holds an exclusive hosthog claim on amy and rose
# (scripts/fpga/hosthog_loom.sh; HOG_MIN, default 30) unless the calling script
# holds one; it stops at once if someone else holds a claim.
#
# The software is rebuilt on clara and copied to both hosts first, so the
# tools match this checkout. 16 MiB copies unless noted, every byte checked;
# put rates are timed on the landing host from the first data to the fence:
#   1. puts, V80 HBM -> network -> peer V80 HBM (ce_remote --land-v80), each
#      direction, 16 MiB x 8 and 64 MiB x 4; the rate is the copy engine's
#      (a V80 landing cannot be timed on the landing host: reads through the
#      V80's window wait for its writes)
#   2. puts, V80 HBM -> network -> peer host (ce_remote --bidir): both ways
#      at once, then one way each direction
#   3. CPU puts through the window (uwin_probe), each host
#   4. gets: copy engine without the network (ce_get --local), each host;
#      rose's copy engine reading amy over the network (ce_get, window 128)
#      with reads per get; CPU gets (get_bench)
#   5. local puts (ce_local, 7 copies: one slow copy in three is common) on each host: V80 self-loop, V80 -> host,
#      V80 -> U280 -> host, V80 -> U280 -> V80 HBM (ce_local triggered the
#      driver's page-pinning oops on 2026-10-05/06)
#   6. put sizes: rose's V80 -> amy's host memory, 4 KiB .. 64 MiB copies,
#      each measurement a burst of back-to-back copies moving 64 MiB (host
#      memory, so the landing host can time it; bursts of 1 MiB copies used
#      to stall, fixed in the driver, de45b0c6). Each copy is started by the
#      host after polling BUSY, so small sizes move with the BUSY reads a
#      copy (also recorded): 16 KiB swung 4.2-4.7 GB/s on one image
#   7. program puts (ce_remote --prog: the copy engine runs the burst as a
#      loaded program, no host between copies): rose's V80 -> amy's host
#      memory and -> amy's V80 HBM, landed (host: amy's CPU polls the first
#      data and the fence; V80: ce_remote --no-stamp --trace 2, the V80
#      window's W-beat counter read live through the window, first to last
#      beat) and the sending engine's rate, 4 KiB .. 64 MiB copies, one
#      program run each (at most 1024 copies: between runs the host restarts
#      the program, ~15 us). Until 2026-10-15 the V80 landing was timed by
#      the V80's engine polling its HBM (progput_v80_*_landed): that polling
#      slows the landing to ~10.9 GB/s (A/B 2026-10-15), so the metric is now
#      progput_v80_*_wbeat; the RDMA baseline uses the same counter
#      (land_server --trace)
# Without the V80s (v80.pdi = none, owner 2026-10-22: the V80s are not used any more) the default steps are the U280's
# host-memory paths instead (STEPS=3BWGLPRCS):
#   3. CPU puts through the window (uwin_probe), each host
#   B. exact bytes (loom_bytes): CPU stores of 1-8 B at every offset from amy into rose's memory land exactly; loads
#      at the end of an export that ends 4 B into a line (U5, reported: the U280's bridge reads to the line's end)
#   W. a window anywhere in the uwin (loom_bigwin; jigsaw DESIGN.md C6): window 1 at the top of amy's uwin (the upper
#      half of the bypass BAR: 128 MiB on the 256 MB BAR, 128 GiB on BPSS_BAR_BITS 38), then at offset 0: loads,
#      stores and a 16 MiB bulk write (across 2^28 when the window is larger) into rose's memory, GB/s top vs low
#   H. a 64 GiB window (an H200's BAR2 resized to 64 GiB, jigsaw DESIGN.md 11): W with rose exporting 64 GiB of huge
#      pages and amy mapping its window through its own fd at MMAP_UWIN_AT + offset, as loom_vfu and QEMU map a VM
#      device's BAR (loom_bigwin --len 64G / --raw; H_LEN=<n>G another size); points on both sides of every power of two from 2^28
#   G. CPU gets (get_bench), rose reads amy
#   L. CPU-store latency host -> host (uwin_pingpong 0 / 64 / 4096 B, 4100 rounds, one-way p50)
#   P. PTDMA puts host -> network -> peer host, acked (ce_remote --engine ptdma --ptq-user --ack; 4 KiB, 1 MiB, 16 MiB)
#   R. PTDMA window reads: rose's engine reads amy's host memory through Loom (get_bench --ptq --ptq-user; 4 KiB
#      latency, 64 KiB and 16 MiB rates, the flag in the data; reads answered from read-ahead; the 64 KiB spread;
#      DMA_REPS=N copies per size above 4 KiB, GB_EXTRA=<more get_bench client flags>)
#   C. collectives at two ranks over PTDMA (ce_coll --engine ptdma --ptq-user --acked): --verify points + timed points
#   S. stamps (stamp_rec, CSR 224-240, images from Coyote c9112aca on): every point once per round of a uwin_pingpong
# Logs in OUTDIR, one per step; the summary goes to stdout. STEPS=15 (for
# example) runs only those steps. Every result also goes to OUTDIR/metrics.tsv
# (name, value, tolerance in %: the median of the warm copies), and at the end
# it is compared with the newest other metrics.tsv next to OUTDIR (or
# COMPARE=<file>): a change beyond the tolerance is marked CHECK.
set -u
OUT=${1:?usage: regress.sh OUTDIR [--setup <u280.bit> <v80.pdi|none>]}; shift
if [ "${3:-}" = none ] || [ -n "${NOV80:-}" ]; then STEPS=${STEPS:-3BWGLPRCS}; else STEPS=${STEPS:-1234567}; fi
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
source "$REPO/scripts/fpga/hosthog_loom.sh"
hog_claim ${HOG_MIN:-30} amy rose || { echo "ABORT: no exclusive claim on amy and rose (hosthog)"; exit 1; }
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
METRICS=$OUT/metrics.tsv; : > "$METRICS"

NUMA="/nix/store/4sjg21zq04394ci22lj67vgpw7ykw9bg-numactl-2.0.18/bin/numactl -N 1 -m 1"
CE=$REPO/examples/loom_ce/sw/build
SW=$REPO/examples/loom_switch/sw/build
A=amy.dos.cit.tum.de; R=rose.dos.cit.tum.de
declare -A IP=([amy]=131.159.102.20 [rose]=131.159.102.21)
PORT=19700
nextport() { PORT=$((PORT + 2)); }   # in this shell: a $(...) subshell would lose the count
on() { ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; }
ns() { on $1 "sudo cat /sys/kernel/loom_sysfs_0/cyt_attr_nstats" | grep -E "^(ROCE TX pkgs|PSN drop cnt|Retrans cnt):" | tr -s ' ' | tr '\n' ' '; }
step() { echo; echo "=== $* ($(date -u +%H:%M:%S))"; }
# A run that hits its timeout leaves the cards stuck (a copy engine waiting on
# a dead peer, an ack window that never reopens): stop, the cards need setup
hung() { echo; echo "ABORT: $1 failed or hit its timeout; the cards need setup_loom_hosts.sh before more runs (logs $OUT)"; finish; exit 3; }
# The health check and the comparison: at the end, and after an abort
PQ=/home/harshanavkis/loom-experiments/ptdma_q; PTQ_BDF=0000:e8:00.2; PTQ_DEV=/dev/ptq_0000_e8_00_2; PTQ=0
ptq() { for h in amy rose; do on $h "$PQ/ptq_claim.sh $1 $PTQ_BDF" | sed "s/^/   $h: /"; done; }
U="--engine ptdma --ptq $PTQ_DEV --ptq-user"
finish() {
    [ $PTQ = 1 ] && { step "PTDMA engines back to the stock driver"; ptq release; PTQ=0; }
    step "health after"
    for h in amy rose; do
        errs=$(on $h "sudo journalctl -k --since @$T0 --no-pager | grep -ciE '\\bBUG\\b|Oops|\\bAER\\b'")
        faults=$(on $h "sudo journalctl -k --since @$T0 --no-pager | grep -c 'IO_PAGE_FAULT'")
        echo "$h: $(on $h "uptime | sed 's/.*up/up/'") kernel BUG/Oops/AER since the start: $errs, IOMMU faults: $faults | $(ns $h)"
        metric kernel_errors_$h "$errs" 0
    done

    PREV=${COMPARE:-$(ls -t "$(dirname "$OUT")"/*/metrics.tsv 2>/dev/null | grep -v "^$OUT/metrics.tsv$" | head -1)}
    if [ -n "$PREV" ] && [ -f "$PREV" ]; then
        step "compared with $PREV"
        awk -F'\t' 'NR == FNR { p[$1] = $2; next }
            {
                name = $1; cur = $2; tol = $3; prev = (name in p) ? p[name] : "NA"; mark = ""; ch = ""
                if (cur == "NA") mark = "CHECK (no result)"
                else if (prev == "NA") mark = "(new)"
                else if (prev + 0 == 0) { if (cur + 0 != 0) mark = "CHECK" }
                else {
                    ch = sprintf("%+.1f%%", (cur - prev) / prev * 100)
                    if ((cur - prev) / prev * 100 > tol || (cur - prev) / prev * 100 < -tol) mark = "CHECK"
                }
                n += (mark ~ /^CHECK/)
                printf "%-36s %10s %10s %8s  %s\n", name, prev, cur, ch, mark
            }
            END { printf "%d metric(s) to CHECK\n", n }' "$PREV" "$METRICS"
    else
        step "no earlier metrics.tsv next to $OUT to compare with"
    fi
}

# metric <name> <value> [tolerance %, default 5]
metric() { printf '%s\t%s\t%s\n' "$1" "${2:-NA}" "${3:-5}" >> "$METRICS"; }
# the median of the numbers on stdin, one per line
median() { grep -E '^[0-9.]+$' | sort -g | awk '{a[NR] = $1} END { if (NR) print (NR % 2 ? a[(NR + 1) / 2] : (a[NR / 2] + a[NR / 2 + 1]) / 2); else print "NA" }'; }
warm() { tail -n +2; }               # every copy but the first (cold)
words() { tr ' ' '\n' | grep .; }
# CE cycles (4 ns) per copy -> GB/s, from a ce_remote client log
ce_rate() { grep -E '^(ok|FAIL) +copy' "$1" | sed -nE 's/.*CE ([0-9]+) cycles.*/\1/p' | awk -v s=$2 '{printf "%.2f ", s / ($1 * 4e-9) / 1e9}'; }
# server-side rate (first data -> fence) per copy, from a ce_remote server log
landed() { grep -E '^(ok|FAIL) +copy' "$1" | sed -nE 's/.*after the first data \(([0-9.]+) GB\/s\).*/\1/p' | tr '\n' ' '; }
# a V80 landing clocked by the V80 window's W-beat counter (ce_remote --no-stamp --trace 2, --prog client)
v80wbeat() { sed -nE 's/^ +trace: .*V80 W beats \+[0-9]+, first [0-9.]+ us, last [0-9.]+ us \(([0-9.]+) GB\/s\).*/\1/p' "$1" | tr '\n' ' '; }

echo "regress.sh: $(git -C "$REPO" log --oneline -1), $(date -u +%F)"

if [ "${1:-}" = --setup ]; then
    step "setup: $2 / $3"
    for try in 1 2; do   # once more after a failure (rose's V80 JTAG hangs now and then)
        "$REPO/scripts/fpga/setup_loom_hosts.sh" "$2" "$3" amy rose > "$OUT/setup.log" 2>&1 && break
        grep -E '^SETUP|could not|still running' "$OUT/setup.log"
        [ $try = 2 ] && { echo "SETUP FAILED, see $OUT/setup.log"; exit 1; }
        cp "$OUT/setup.log" "$OUT/setup.try1.log"; echo "setup failed, trying once more"
    done
    grep -E '^SETUP' "$OUT/setup.log"
fi

step "software: rebuild on clara, copy to amy and rose"
for d in $CE $SW; do
    (cd $d && nix-shell $REPO/shell.nix --run "cmake .. > /dev/null 2>&1 && make -j16 2>&1 | grep -E 'error|Built target' | tail -1") || { echo "build failed in $d"; exit 1; }
    for h in $A $R; do rsync -a $d/ $h:$d/ || { echo "rsync to $h failed"; exit 1; }; done
done

step "health"
T0=$(date +%s)
for h in amy rose; do
    echo "$h: $(on $h 'uptime | sed "s/.*up/up/"; echo "U280 IP $(sudo cat /sys/kernel/loom_sysfs_0/cyt_attr_ip | grep -oE "[0-9a-f]{8}" | head -1),"; echo "V80 driver nodes $(ls -d /sys/kernel/loom_versal_sysfs_* 2>/dev/null | wc -l)"' | tr '\n' ' ') | $(ns $h)"
    up=$(on $h "cut -d. -f1 /proc/uptime")
    [ "${up:-0}" -lt 900 ] && echo "WARNING: $h booted $((up / 60)) min ago: CPU-side numbers (uwin_probe, CPU gets) have been off in the first ~15 min after a boot"
done

[[ $STEPS == *1* ]] && {
step "1. puts, V80 HBM -> network -> peer V80 HBM (ce_remote --land-v80)"
for pair in "amy rose" "rose amy"; do
    S=${pair%% *}; C=${pair##* }   # server (lands), client (sends)
    for sz in "16777216 8" "67108864 4"; do
        size=${sz% *}; reps=${sz#* }; nextport; p=$PORT; L=$OUT/hbm_${C}_to_${S}_$size
        on $S "cd $CE && sudo stdbuf -oL timeout 300 $NUMA ./ce_remote --server --land-v80 --size $size --port $p" > $L.server.log 2>&1 & sp=$!
        sleep 4
        on $C "cd $CE && sudo stdbuf -oL timeout 280 $NUMA ./ce_remote --client ${IP[$S]} --reps $reps --port $p" > $L.client.log 2>&1 || hung "$L.client"
        wait $sp || hung "$L.server"
        echo "-- $C -> $S V80 HBM, $((size >> 20)) MiB x $reps: CE $(ce_rate $L.client.log $size)$(grep -qE '^FAIL' $L.server.log || echo '(all byte-exact)')"
        metric hbm_${C}_to_${S}_$((size >> 20))M_ce "$(ce_rate $L.client.log $size | words | warm | median)"
        grep -hE '^FAIL' $L.*.log | head -3
    done
done
}

[[ $STEPS == *2* ]] && {
step "2. puts, V80 HBM -> network -> peer host (ce_remote --bidir)"
for mode in "both::" "rose_to_amy:--no-send:" "amy_to_rose::--no-send"; do
    name=${mode%%:*}; rest=${mode#*:}; SX=${rest%%:*}; CX=${rest#*:}; nextport; p=$PORT; L=$OUT/pair_$name
    on amy "cd $CE && sudo stdbuf -oL timeout 120 $NUMA ./ce_remote --bidir-server --size 16777216 --reps 8 --port $p $SX" > $L.server.log 2>&1 & sp=$!
    sleep 3
    on rose "cd $CE && sudo stdbuf -oL timeout 120 $NUMA ./ce_remote --bidir-client ${IP[amy]} --size 16777216 --reps 8 --port $p $CX" > $L.client.log 2>&1 || hung "$L.client"
    wait $sp || hung "$L.server"
    into_rose=$(grep -E '^ok +copy' $L.client.log | sed -nE 's/.*in [0-9]+ B landed [0-9.]+ us after its first data \(([0-9.]+) GB\/s\).*/\1/p' | tr '\n' ' ')
    into_amy=$(grep -E '^ok +copy' $L.server.log | sed -nE 's/.*in [0-9]+ B landed [0-9.]+ us after its first data \(([0-9.]+) GB\/s\).*/\1/p' | tr '\n' ' ')
    echo "-- $name: into rose ${into_rose:-none} | into amy ${into_amy:-none}"
    [ -n "$into_rose" ] && metric pair_${name}_into_rose "$(echo $into_rose | words | warm | median)"
    [ -n "$into_amy" ]  && metric pair_${name}_into_amy "$(echo $into_amy | words | warm | median)"
    grep -hE '^FAIL' $L.*.log | head -3
done
}

[[ $STEPS == *3* ]] && {
step "3. CPU puts through the window (uwin_probe 1 MiB)"
for h in amy rose; do
    on $h "cd $SW && sudo stdbuf -oL timeout 120 $NUMA ./uwin_probe 1048576 256" > $OUT/uwin_probe_$h.log 2>&1
    echo "-- $h: $(grep -E 'bulk|PASS|FAIL' $OUT/uwin_probe_$h.log | tr '\n' ' ' | cut -c1-200)"
    metric uwin_probe_$h "$(sed -nE 's/.*bulk.*\(([0-9.]+) GB\/s\).*/\1/p' $OUT/uwin_probe_$h.log | head -1)" 40
done
}

[[ $STEPS == *4* ]] && {
step "4. gets"
for h in amy rose; do
    on $h "cd $CE && sudo stdbuf -oL timeout 240 $NUMA ./ce_get --local --reps 1" > $OUT/ceget_local_$h.log 2>&1
    echo "-- $h ce_get --local: $(grep -E '^(ok|FAIL) +get' $OUT/ceget_local_$h.log | sed -nE 's/.*get +([0-9]+) bytes:.*\( *([0-9.]+) GB\/s\).*/\1:\2/p' | tail -3 | tr '\n' ' ')$(grep -oE 'CE GET (PASS|FAIL)' $OUT/ceget_local_$h.log)"
    metric ceget_local_${h}_16M "$(sed -nE 's/.*get +16777216 bytes:.*\( *([0-9.]+) GB\/s\).*/\1/p' $OUT/ceget_local_$h.log | median)"
done
nextport; p=$PORT; a0=$(ns amy); r0=$(ns rose)
on amy "cd $SW && sudo stdbuf -oL timeout 400 $NUMA ./get_bench --server --port $p --window 128" > $OUT/ceget_net_server.log 2>&1 & sp=$!
sleep 4
on rose "cd $CE && sudo stdbuf -oL timeout 380 $NUMA ./ce_get --client ${IP[amy]} --port $p --window 128 --reps 3" > $OUT/ceget_net_client.log 2>&1
wait $sp
reads=$(grep -E '^(ok|FAIL) +get' $OUT/ceget_net_client.log | sed -nE 's/.*U280 ([0-9]+) reads.*/\1/p' | awk '{s += $1} END {print s + 0}')
reqs=$(grep -oE 'requests [0-9]+' $OUT/ceget_net_server.log | awk '{print $2}')
rpg=$(awk -v a=$reads -v b=${reqs:-0} 'BEGIN { if (b) printf "%.1f", a / b; else print "NA" }')
echo "-- rose's copy engine reads amy (window 128): $(grep -E '^(ok|FAIL) +get' $OUT/ceget_net_client.log | awk 'NR % 3 == 0' | sed -nE 's/^(ok|FAIL) +get +([0-9]+) bytes:.*\( *([0-9.]+) GB\/s\).*/\1 \2:\3/p' | tr '\n' ' ')$(grep -oE 'CE GET (PASS|FAIL)' $OUT/ceget_net_client.log)"
echo "   reads $reads, gets answered ${reqs:-?}, reads per get $rpg; $(grep -oE 'cycles waiting for data [0-9]+' $OUT/ceget_net_server.log)"
metric ceget_net_16M "$(sed -nE 's/.*get +16777216 bytes:.*\( *([0-9.]+) GB\/s\).*/\1/p' $OUT/ceget_net_client.log | median)"
metric ceget_net_reads_per_get "$rpg" 50   # flips between ~16 and ~11 (V80 read gaps vs the 32-cycle timer), same rate
nextport; p=$PORT
on amy "cd $SW && sudo stdbuf -oL timeout 600 $NUMA ./get_bench --server --port $p --window 128" > $OUT/cpuget_server.log 2>&1 & sp=$!
sleep 4
on rose "cd $SW && sudo stdbuf -oL timeout 580 $NUMA ./get_bench --client ${IP[amy]} --port $p --window 128" > $OUT/cpuget_client.log 2>&1
wait $sp
echo "-- CPU gets (rose reads amy): $(grep -E '8 B load' $OUT/cpuget_client.log | sed -E 's/ +/ /g'); $(grep -E '16384 B:' $OUT/cpuget_client.log | sed -E 's/ +/ /g' | cut -c1-70)"
grep -E 'threads:' $OUT/cpuget_client.log | sed -E 's/ +/ /g; s/^/   /'
echo "   $(grep -oE 'GET BENCH (PASS|FAIL)' $OUT/cpuget_client.log)"
echo "-- RoCE counters during gets: amy $a0 -> $(ns amy) | rose $r0 -> $(ns rose)"
metric cpuget_load8_us "$(sed -nE 's/.*8 B load: median +([0-9.]+) us.*/\1/p' $OUT/cpuget_client.log)" 5
metric cpuget_16K_reads_per_transfer "$(sed -nE 's/.*16384 B:.* ([0-9.]+) reads per transfer.*/\1/p' $OUT/cpuget_client.log)" 20
metric cpuget_16K "$(sed -nE 's/.*16384 B:.*, +([0-9.]+) GB\/s.*/\1/p' $OUT/cpuget_client.log)" 40
metric cpuget_4threads "$(sed -nE 's/.* 4 threads:.*, +([0-9.]+) GB\/s.*/\1/p' $OUT/cpuget_client.log)" 40
}

[[ $STEPS == *5* ]] && {
step "5. local puts (ce_local, 16 MiB x 7)"
for h in amy rose; do
    for m in --self --host "" --land-v80; do
        L=$OUT/ce_local_${h}${m:-_u280host}.log
        on $h "cd $CE && sudo stdbuf -oL timeout 240 $NUMA ./ce_local $m 16777216 7" > $L 2>&1
        rates=$(sed -nE 's/^(ok|FAIL).*fence (seen )?after [0-9.]+ us \(([0-9.]+) GB\/s\).*/\3/p' $L | tr '\n' ' ')
        echo "-- $h ce_local ${m:-(V80 -> U280 -> host)}: $rates$(grep -oE '\b(PASS|FAIL)\b' $L | tail -1)"
        metric ce_local_${h}${m:-_u280host} "$(echo $rates | words | warm | median)"
    done
done
}

[[ $STEPS == *6* ]] && {
step "6. put sizes: rose's V80 -> amy's host memory, bursts of 64 MiB (landed | issued by the copy engine)"
for size in 4096 16384 65536 262144 1048576 4194304 16777216 67108864; do
    burst=$((67108864 / size)); nextport; p=$PORT; L=$OUT/putsize_$size
    on amy "cd $CE && sudo stdbuf -oL timeout 300 $NUMA ./ce_remote --server --size $size --port $p" > $L.server.log 2>&1 & sp=$!
    sleep 4
    on rose "cd $CE && sudo stdbuf -oL timeout 280 $NUMA ./ce_remote --client ${IP[amy]} --reps 3 --burst $burst --port $p" > $L.client.log 2>&1 || hung "$L.client"
    wait $sp || hung "$L.server"
    issued=$(grep -E '^(ok|FAIL) +copy' $L.client.log | sed -nE 's/.*after the first start \(([0-9.]+) GB\/s\).*/\1/p' | tr '\n' ' ')
    busy=$(grep -E '^(ok|FAIL) +copy' $L.client.log | sed -nE 's/.* ([0-9.]+) BUSY reads a copy.*/\1/p' | tr '\n' ' ')
    echo "-- $size B x $burst: landed $(landed $L.server.log)| issued $issued| BUSY reads a copy $busy"
    metric putsize_${size}_landed "$(landed $L.server.log | words | median)"
    metric putsize_${size}_issued "$(echo $issued | words | median)"
    # the host polls BUSY (~1.5 us a read) before each next copy, so a copy's
    # time comes in whole reads: where a copy takes about two (16 KiB), a
    # few ns either way move the rate ~7% with no change on the card
    metric putsize_${size}_busy_reads "$(echo $busy | words | median)" 3
    grep -hE '^FAIL' $L.*.log | head -3
done
}

[[ $STEPS == *7* ]] && {
step "7. program puts (ce_remote --prog): rose's V80 -> amy's host memory | amy's V80 HBM, one program run (<= 1024 copies, <= 64 MiB)"
for dst in host v80; do
    for size in 4096 16384 65536 262144 1048576 4194304 16777216 67108864; do
        burst=$((67108864 / size)); [ $burst -gt 1024 ] && burst=1024; nextport; p=$PORT; L=$OUT/progput_${dst}_$size
        lv=""; [ $dst = v80 ] && lv="--land-v80 --no-stamp --trace 2"
        on amy "cd $CE && sudo stdbuf -oL timeout 300 $NUMA ./ce_remote --server $lv --size $size --port $p" > $L.server.log 2>&1 & sp=$!
        sleep 4
        on rose "cd $CE && sudo stdbuf -oL timeout 280 $NUMA ./ce_remote --client ${IP[amy]} --reps 3 --burst $burst --prog --port $p" > $L.client.log 2>&1 || hung "$L.client"
        wait $sp || hung "$L.server"
        eng=$(sed -nE 's/^ +program: .*\(([0-9.]+) GB\/s\)/\1/p' $L.client.log | tr '\n' ' ')
        if [ $dst = host ]; then land=$(landed $L.server.log); else land=$(v80wbeat $L.server.log); fi
        echo "-- -> $dst, $size B x $burst: landed $land| engine $eng$(grep -qE '^FAIL' $L.*.log || echo '(all byte-exact)')"
        metric progput_${dst}_${size}_engine "$(echo $eng | words | median)"
        metric progput_${dst}_${size}_$([ $dst = v80 ] && echo wbeat || echo landed) "$(echo $land | words | warm | median)"
        grep -hE '^FAIL' $L.*.log | head -3
    done
done
}

[[ $STEPS == *B* ]] && {
step "B. exact bytes (loom_bytes, amy's stores and loads -> rose's memory)"
nextport; p=$PORT
on rose "cd $SW && sudo stdbuf -oL timeout 300 ./loom_bytes --mem --port $p" > $OUT/bytes_mem.log 2>&1 & sp=$!
sleep 3
on amy "cd $SW && sudo stdbuf -oL timeout 290 ./loom_bytes --probe ${IP[rose]} --port $p" > $OUT/bytes_probe.log 2>&1
wait $sp
echo "-- $(grep -hE '^U1 STORES|^U5 LOADS' $OUT/bytes_probe.log | tr '\n' ' ')$(grep -hoE 'LOOM BYTES (PASS|FAIL)' $OUT/bytes_probe.log)"
metric bytes_stores_exact "$(sed -nE 's/^U1 STORES [A-Z]+ \(([0-9]+) of 256.*/\1/p' $OUT/bytes_probe.log)" 0
metric bytes_end_loads_exact "$(sed -nE 's/^U5 LOADS .*\(([0-9]+) of 3.*/\1/p' $OUT/bytes_probe.log)" 0
grep -q 'LOOM BYTES PASS' $OUT/bytes_probe.log || hung "loom_bytes"
}

[[ $STEPS == *W* ]] && {
step "W. a window anywhere in the uwin (loom_bigwin, amy's window at the top of its uwin and at 0 -> rose's memory)"
nextport; p=$PORT
on rose "cd $SW && sudo stdbuf -oL timeout 300 $NUMA ./loom_bigwin --mem --port $p" > $OUT/bigwin_mem.log 2>&1 & sp=$!
sleep 3
on amy "cd $SW && sudo stdbuf -oL timeout 290 $NUMA ./loom_bigwin --probe ${IP[rose]} --port $p" > $OUT/bigwin_probe.log 2>&1
wait $sp
echo "-- $(grep -hE '^bigwin:' $OUT/bigwin_probe.log) $(grep -hoE 'LOOM BIGWIN (PASS|FAIL)' $OUT/bigwin_probe.log)"
grep -hE '^(top|low) \(uwin' $OUT/bigwin_probe.log | sed -E 's/^/   /' | cut -c1-200
metric bigwin_uwin_mib "$(sed -nE 's/^bigwin: uwin ([0-9]+) MiB.*/\1/p' $OUT/bigwin_probe.log)" 0
metric bigwin_bulk_top_gbs "$(sed -nE 's/^bigwin: .*bulk ([0-9.]+) GB\/s \(top\).*/\1/p' $OUT/bigwin_probe.log)" 15
grep -q 'LOOM BIGWIN PASS' $OUT/bigwin_probe.log || hung "loom_bigwin"
}

[[ $STEPS == *H* ]] && {
step "H. a ${H_LEN:-64G} window (loom_bigwin --len ${H_LEN:-64G} --raw: rose's export, amy's window mapped as loom_vfu maps a VM device's BAR)"
nextport; p=$PORT
on rose "cd $SW && sudo stdbuf -oL timeout 600 $NUMA ./loom_bigwin --mem --len ${H_LEN:-64G} --port $p" > $OUT/bigwin64_mem.log 2>&1 & sp=$!
sleep 3
on amy "cd $SW && sudo stdbuf -oL timeout 590 $NUMA ./loom_bigwin --probe ${IP[rose]} --port $p --raw" > $OUT/bigwin64_probe.log 2>&1
wait $sp
echo "-- $(grep -hE '^bigwin:' $OUT/bigwin64_probe.log) $(grep -hoE 'LOOM BIGWIN (PASS|FAIL)' $OUT/bigwin64_probe.log)"
grep -hE '^(top|low)( \(uwin|: window mapped)' $OUT/bigwin64_probe.log | sed -E 's/^/   /' | cut -c1-200
grep -hE '^mem: ' $OUT/bigwin64_mem.log | sed -E 's/^/   rose /' | cut -c1-200
metric bigwin64_window_mib "$(sed -nE 's/^bigwin: uwin [0-9]+ MiB, window ([0-9]+) MiB.*/\1/p' $OUT/bigwin64_probe.log)" 0
metric bigwin64_bulk_top_gbs "$(sed -nE 's/^bigwin: .*bulk ([0-9.]+) GB\/s \(top\).*/\1/p' $OUT/bigwin64_probe.log)" 15
grep -q 'LOOM BIGWIN PASS' $OUT/bigwin64_probe.log || hung "loom_bigwin ${H_LEN:-64G}"
}

[[ $STEPS == *G* ]] && {
step "G. CPU gets (get_bench, rose reads amy)"
nextport; p=$PORT
on amy "cd $SW && sudo stdbuf -oL timeout 600 $NUMA ./get_bench --server --port $p --window 128" > $OUT/cpuget_server.log 2>&1 & sp=$!
sleep 4
on rose "cd $SW && sudo stdbuf -oL timeout 580 $NUMA ./get_bench --client ${IP[amy]} --port $p --window 128" > $OUT/cpuget_client.log 2>&1
wait $sp
echo "-- CPU gets (rose reads amy): $(grep -E '8 B load' $OUT/cpuget_client.log | sed -E 's/ +/ /g'); $(grep -E '16384 B:' $OUT/cpuget_client.log | sed -E 's/ +/ /g' | cut -c1-70)"
echo "   $(grep -oE 'GET BENCH (PASS|FAIL)' $OUT/cpuget_client.log)"
metric cpuget_load8_us "$(sed -nE 's/.*8 B load: median +([0-9.]+) us.*/\1/p' $OUT/cpuget_client.log)" 5
metric cpuget_16K "$(sed -nE 's/.*16384 B:.*, +([0-9.]+) GB\/s.*/\1/p' $OUT/cpuget_client.log)" 40
grep -q 'GET BENCH PASS' $OUT/cpuget_client.log || hung "get_bench"
}

[[ $STEPS == *L* ]] && {
step "L. CPU-store latency, host -> host (uwin_pingpong, 4100 rounds, one-way p50)"
for sz in 0 64 4096; do
    nextport; p=$PORT; L=$OUT/pingpong_$sz
    on amy "cd $SW && sudo stdbuf -oL timeout 300 $NUMA ./uwin_pingpong --server --port $p --size $sz --rounds 4100" > $L.server.log 2>&1 & sp=$!
    sleep 4
    on rose "cd $SW && sudo stdbuf -oL timeout 290 $NUMA ./uwin_pingpong --client ${IP[amy]} --port $p --size $sz --rounds 4100" > $L.client.log 2>&1
    wait $sp
    p50=$(sed -nE 's/^one-way .* p50 ([0-9]+) .*/\1/p' $L.client.log)
    echo "-- $sz B: one-way p50 ${p50:-NA} ns $(grep -hoE 'UWIN PINGPONG (PASS|FAIL)' $L.server.log $L.client.log | tr '\n' ' ')"
    metric pingpong_${sz}_p50_ns "$p50" 5
    grep -q 'UWIN PINGPONG PASS' $L.client.log || hung "uwin_pingpong $sz"
done
}

[[ $STEPS == *P* || $STEPS == *R* || $STEPS == *C* ]] && { step "PTDMA engines to ptdma_q ($PTQ_BDF)"; ptq claim; PTQ=1; }

[[ $STEPS == *P* ]] && {
step "P. PTDMA puts, host -> network -> peer host, acked (ce_remote --engine ptdma --ptq-user --ack)"
for sz in 4096 1048576 16777216; do
    burst=$((67108864 / sz)); [ $burst -gt 1024 ] && burst=1024
    nextport; p=$PORT; L=$OUT/ptdma_put_$sz
    on amy "cd $CE && sudo stdbuf -oL timeout 300 $NUMA ./ce_remote --server --size $sz --port $p --ack" > $L.server.log 2>&1 & sp=$!
    sleep 4
    on rose "cd $CE && sudo stdbuf -oL timeout 290 $NUMA ./ce_remote --client ${IP[amy]} --reps 11 --burst $burst --ack $U --port $p" > $L.client.log 2>&1
    wait $sp
    land=$(landed $L.server.log)
    echo "-- $sz B x $burst: landed $land| $(grep -hoE 'G4 (PASS|FAIL)' $L.server.log $L.client.log | tr '\n' ' ')"
    metric ptdma_put_${sz}_landed "$(echo $land | words | warm | median)"
    grep -q 'G4 PASS' $L.client.log || hung "PTDMA put $sz"
done
}

[[ $STEPS == *R* ]] && {
step "R. PTDMA window reads (get_bench --ptq, rose's engine reads amy's host memory through Loom)"
nextport; p=$PORT; L=$OUT/ptdma_read
on amy "cd $SW && sudo stdbuf -oL timeout 600 $NUMA ./get_bench --server --port $p" > $L.server.log 2>&1 & sp=$!
sleep 4
on rose "cd $SW && sudo stdbuf -oL timeout 580 $NUMA ./get_bench --client ${IP[amy]} --port $p --bulk-max 4096 --ptq $PTQ_DEV --ptq-user ${DMA_REPS:+--dma-reps $DMA_REPS} ${GB_EXTRA:-}" > $L.client.log 2>&1
wait $sp
rd() { sed -nE "s/^ +(ok|FAIL) +$1 B: median +([0-9.]+) us, +([0-9.]+) GB\/s \(head register.*/\2 \3/p" $L.client.log; }   # the dma lines only
echo "-- PTDMA reads: 4 KiB $(rd 4096 | cut -d' ' -f1) us, 64 KiB $(rd 65536 | cut -d' ' -f2) GB/s, 16 MiB $(rd 16777216 | cut -d' ' -f2) GB/s; $(grep -E '^client: reader' $L.client.log | grep -oE 'read-ahead reads [0-9]+, blocks [0-9]+, streams [0-9]+')"
echo "   64 KiB flag times:$(sed -nE 's/^ +(ok|FAIL) +65536 B: median.*; us (min .*)/ \2/p' $L.client.log) | $(grep -oE 'GET BENCH (PASS|FAIL)' $L.client.log)"
metric ptdma_read_4096_us "$(rd 4096 | cut -d' ' -f1)" 10
metric ptdma_read_65536 "$(rd 65536 | cut -d' ' -f2)" 10
metric ptdma_read_16777216 "$(rd 16777216 | cut -d' ' -f2)" 5
grep -q 'GET BENCH PASS' $L.client.log || hung "get_bench --ptq"
}

[[ $STEPS == *C* ]] && {
step "C. collectives, 2 ranks over PTDMA (ce_coll --engine ptdma --ptq-user --acked)"
for cs in "ag 65536 --verify" "a2a 65536 --verify" "bc 65536 --verify" "ar_ring 1048576 --verify" "ag 1048576" "ar_ring 65536"; do
    set -- $cs; c=$1; sz=$2; x=${3:-}
    nextport; p=$PORT; L=$OUT/coll_${c}_$sz${x:+_verify}
    on amy "cd $CE && sudo stdbuf -oL timeout 300 $NUMA ./ce_coll --server $U --acked $x --coll $c --size $sz --runs 6 --port $p" > $L.r0.log 2>&1 & sp=$!
    sleep 4
    on rose "cd $CE && sudo stdbuf -oL timeout 290 $NUMA ./ce_coll --client ${IP[amy]} $U --acked $x --coll $c --size $sz --runs 6 --port $p" > $L.r1.log 2>&1
    wait $sp
    t=$(sed -nE 's/.*median \[min max\]\): ([0-9.]+).*/\1/p' $L.r1.log | head -1)
    echo "-- $c $sz${x:+ verify}: ${t:+$t us, }$(grep -hE 'verify:|result words wrong' $L.r0.log $L.r1.log | tr '\n' ' ')$(grep -hoE 'COLL (PASS|FAIL)' $L.r0.log $L.r1.log | tr '\n' ' ')"
    [ -z "$x" ] && metric coll_${c}_${sz}_us "$t" 10
    grep -q 'COLL PASS' $L.r0.log && grep -q 'COLL PASS' $L.r1.log || hung "ce_coll $c $sz"
done
}

[[ $STEPS == *S* ]] && {
step "S. stamps: every point once per round (uwin_pingpong 0 B, 1100 rounds)"
if on amy "cd $SW && sudo ./stamps arm" > $OUT/stamps_arm.log 2>&1 && on rose "cd $SW && sudo ./stamps arm" >> $OUT/stamps_arm.log 2>&1; then
    nextport; p=$PORT
    on amy "cd $SW && sudo stdbuf -oL timeout 120 $NUMA ./uwin_pingpong --server --port $p --size 0 --rounds 1100" > $OUT/stamps_pp_server.log 2>&1 & sp=$!
    sleep 4
    on rose "cd $SW && sudo stdbuf -oL timeout 110 $NUMA ./uwin_pingpong --client ${IP[amy]} --port $p --size 0 --rounds 1100" > $OUT/stamps_pp_client.log 2>&1
    wait $sp
    for h in amy rose; do
        on $h "cd $SW && sudo ./stamps counts" > $OUT/stamps_counts_$h.log 2>&1
        echo "-- $h: $(head -9 $OUT/stamps_counts_$h.log | awk '{printf "%s=%s ", $2, $3}')"
        bad=$(head -9 $OUT/stamps_counts_$h.log | awk '$1 ~ /^[0124567]$/ && $3 != 1100' | wc -l)
        metric stamps_points_off_$h "$bad" 0
    done
else
    echo "-- no stamps on this image ($(tail -1 $OUT/stamps_arm.log))"
fi
}

finish
echo; echo "REGRESS DONE (logs $OUT)"
