#!/usr/bin/env bash
# Bring Loom hosts' cards up from any state (after a reboot, or whatever the
# last user left): the U280 programmed and its driver loaded with the host's
# identity, then the V80 programmed and its driver loaded, at x16.
#
#   scripts/fpga/setup_loom_hosts.sh <u280.bit> <v80.pdi> <host>...   (on clara)
#
#   u280.bit, v80.pdi  images on the shared home (every host must see them),
#                      e.g. ~/coyote-bitstreams/loom-switch-coalesce-clean/hw/bitstreams/cyt_top.bit
#                      and ~/coyote-bitstreams/loom-ce-uwinra/cyt_top.pdi
#   host               amy, rose or clara (clara has no V80)
#   v80.pdi = -        the V80s are programmed already (e.g. after a JTAG + warm-reboot recovery, or
#                      when a V80's JTAG cable is gone): only reload their driver
#   v80.pdi = none     (2026-10-20, owner: the V80s are no longer used) leave the V80s alone: no programming, no driver
#                      (its driver stays unloaded), no V80 checks; the host is set up as clara is (U280 only)
#
# Exclusive use: amy/rose are claimed with hosthog for the setup (scripts/fpga/hosthog_loom.sh; HOG_MIN, default
# 20) unless the calling script already holds the claim; it stops if someone else holds one.
#
# Drivers: driver/build{,_qdma,_versal} are built against the build tree's kernel. A host on another kernel
# (e.g. after an OS update on one host only) loads driver/k<its uname -r>/{loom_coyote,loom_coyote_qdma,
# loom_coyote_versal}.ko instead (Loom's names since 2026-10-22, distinct from stock Coyote's coyote_driver): build them with KERNELDIR=<that kernel's lib/modules/<ver>/build> and copy
# them there (they must be rebuilt whenever the driver changes).
#
# Runs every host at once, each in a tmux session `loom_setup` ON that host
# (an interrupted ssh cannot leave a half-done or second programming run
# behind), and waits for them. The checkouts on amy and rose are older than
# clara's, so this script, its helpers and this checkout's drivers are copied
# to the shared home first (~/.cache/loom-setup/<time>/, logs <host>.log).
#
# On each host, in this order (each step avoids a way it failed before):
#   1. stop this user's hw_server: one left by Vivado 2023.2 (U280) makes
#      2025.1 (V80) refuse to connect
#   2. unload our own drivers (loom_coyote, loom_coyote_versal unless V80 none); another user's stock
#      coyote_driver* is never unloaded (2026-10-22: the names differ, nothing collides)
#   3. U280: its root port kept awake, off the bus, JTAG program, link retrain,
#      rescan (if it does not come back: the root port woken and taken out of
#      reset, rescan again), insmod with the host's IP and MAC, check the
#      identity and the link
#   4. V80: off the bus (its root port), JTAG program, rescan, insmod; it
#      often trains x8 the first time, so up to 3 tries for x16
#   5. host configuration: max payload and read request checked to be 512 B
#      on every hop (card and root port; 2026-10-28: no longer written, 512 B
#      is the read request's reset value and what the BIOS sets); the rest
#      that can change a result logged: IOMMU domain of each card, the
#      kernel's IOMMU and huge page options, huge pages, BAR addresses
# A U280 that does not come back after the second rescan needs a warm reboot
# (the programmed image survives it); the script says so and stops.
set -uo pipefail

declare -A U280_IP=([clara]=0a000002 [amy]=0a000001 [rose]=0a000003)
declare -A U280_MAC=([clara]=000A350E24F2 [amy]=000A350E24D6 [rose]=000A350E24E6)
declare -A V80_BDF=([amy]=0000:81:00.0 [rose]=0000:c1:00.0)
U280_BDF=0000:e1:00.0
U280_PORT=0000:e0:03.1   # its root port (clara, amy, rose)

# ---------------------------------------------------------------------------
# On one host: setup_loom_hosts.sh --here <stage dir> <u280.bit> <v80.pdi>
# ---------------------------------------------------------------------------
if [ "${1:-}" = --here ]; then
    STAGE=$2; BIT=$3; PDI=$4
    H=$(hostname)
    [ "$PDI" = none ] && unset "V80_BDF[$H]"   # U280 only (2026-10-20)
    source "$STAGE/vivado_env.sh"
    fail() { echo "SETUP FAILED $H: $*"; exit 1; }
    KREL=$(uname -r)
    ko() {   # ko <file>: the staged driver built for this host's kernel: the build tree's, else k<uname -r>/<file>
        local f=$STAGE/$1
        [ "$(modinfo -F vermagic $f 2>/dev/null | cut -d' ' -f1)" = "$KREL" ] && { echo $f; return 0; }
        f=$STAGE/k$KREL/$1
        [ "$(modinfo -F vermagic $f 2>/dev/null | cut -d' ' -f1)" = "$KREL" ] && { echo $f; return 0; }
        echo "SETUP FAILED $H: no $1 built for kernel $KREL staged (build it against that kernel into driver/k$KREL/)"
        return 1
    }
    link() { echo "$(cat $1/current_link_speed 2>/dev/null) x$(cat $1/current_link_width 2>/dev/null)"; }
    u280_here() {   # a Xilinx device at U280_BDF under U280_PORT (after a host reset the BIOS may give e1 to another switch)
        local d=/sys/bus/pci/devices/$U280_BDF
        [ -e $d ] && [ "$(cat $d/vendor)" = 0x10ee ] && [ "$(basename "$(dirname "$(readlink -f $d)")")" = $U280_PORT ]
    }
    port_awake() {   # the root port never runtime-suspended (with the card off the bus it has no child to keep it up)
        local p=/sys/bus/pci/devices/$U280_PORT
        echo on | sudo tee $p/power/control >/dev/null
        echo 0 | sudo tee $p/d3cold_allowed >/dev/null
    }
    port_revive() {   # 2026-10-28 (owner): awake, bridge control back to its normal 0012 (out of secondary bus reset), rescan
        port_awake
        echo "   U280 root port: $(cat /sys/bus/pci/devices/$U280_PORT/power/runtime_status), bridge control $(sudo setpci -s $U280_PORT BRIDGE_CONTROL) -> 0012"
        sudo setpci -s $U280_PORT BRIDGE_CONTROL=0012
        sleep 2
        echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null
        sleep 2
        u280_here
    }
    jtag() {   # <image> <part pattern> <device>
        local out
        # a hung JTAG programming (rose's V80, 2026-10-06/07) fails after
        # 3 min; a good one takes about 1
        out=$(timeout 180 xilinx-shell -c "$(vivado_env "$(vivado_version_for $3)") cd $STAGE && vivado -mode batch -nolog -nojournal -notrace -source $STAGE/program_loom.tcl -tclargs $1 '$2'" 2>&1)
        echo "$out" | grep -E 'SELECTED|PROGRAMMED|ERROR' | sed 's/^/   /'
        echo "$out" | grep -q '^PROGRAMMED:'
    }
    [ -n "${U280_IP[$H]:-}" ] || fail "unknown host"
    [ -f "$BIT" ] || fail "no U280 image $BIT"
    [ -z "${V80_BDF[$H]:-}" ] || [ "$PDI" = - ] || [ -f "$PDI" ] || fail "no V80 image $PDI"
    PDI_ID=$([ "$PDI" = - ] && echo "as programmed" || { [ "$PDI" = none ] && echo "not used"; } || echo "$PDI ($(md5sum < $PDI | cut -c1-8))")
    echo "== $H $(date -u +%H:%M:%S): U280 $BIT ($(md5sum < $BIT | cut -c1-8))${V80_BDF[$H]:+, V80 $PDI_ID}"

    # 1, 2
    pkill -u "$(id -u)" -x hw_server && sleep 1
    # V80 'none' (owner 2026-10-22: the V80s are not ours to touch): its driver is left as it is, whoever loaded it
    for m in loom_coyote $([ "$PDI" = none ] || echo loom_coyote_versal); do
        if lsmod | grep "^$m " >/dev/null; then
            sudo rmmod $m || fail "cannot unload $m (in use? $(sudo fuser /dev/loom_fpga* 2>&1 | tr -s ' '))"
            echo "   unloaded $m"
        fi
    done

    # 3. U280
    D=/sys/bus/pci/devices/$U280_BDF
    # never remove what is not the U280: off the bus after a host reset, $U280_BDF can be another device
    [ ! -e $D ] || u280_here || fail "$U280_BDF is $(cat $D/vendor):$(cat $D/device), not the U280: it is off the bus (recover_u280.sh $H)"
    port_awake
    for f in /sys/bus/pci/devices/${U280_BDF%.*}.*; do [ -e $f ] && echo 1 | sudo tee $f/remove >/dev/null; done
    echo "   U280: programming over JTAG"
    jtag "$BIT" 'xcu280*' u280 || fail "U280 programming failed"
    sleep 15
    [ -e $D ] && echo 1 | sudo tee $D/remove >/dev/null
    echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null
    sleep 2
    u280_here || { echo "   U280: not back after the rescan"; port_revive; } \
        || fail "the U280 did not come back at $U280_BDF: warm-reboot $H (the image stays programmed) and run this again"
    # another driver bound to the U280 after the rescan (a udev auto-load of a stock coyote_driver, or our pre-2026-10-22
    # coyote_driver): unbind the card from it, never unload that module
    if [ -e $D/driver ] && [ "$(basename "$(readlink -f $D/driver)")" != loom_coyote ]; then
        echo "   U280: unbinding it from $(basename "$(readlink -f $D/driver)")"
        echo $U280_BDF | sudo tee $D/driver/unbind >/dev/null
    fi
    # 2026-12-15: after a host boot with an image of a small BAR4 on the card, the BIOS leaves its port too small a window for
    # this image's BAR4 ("can't assign; no space"); the driver then reads garbage and dies in a BUG_ON, insmod hung for good
    read -r _ B4E _ < <(sed -n 5p $D/resource)
    [ $((B4E)) -gt 0 ] || fail "the U280's BAR4 got no address (its port's window is too small since the last boot): warm-reboot $H (the image stays programmed) and run this again"
    # the soft-QDMA static (STATIC_DMA=qdma) is device 913f and needs the driver built with DMA=qdma
    KOF=loom_coyote.ko
    [ "$(cat $D/device)" = 0x913f ] && KOF=loom_coyote_qdma.ko   # QDMA image: make TARGET_PLATFORM=ultrascale_plus DMA=qdma
    KO=$(ko $KOF) || { echo "$KO"; exit 1; }
    sudo insmod $KO ip_addr=0x${U280_IP[$H]} mac_addr=${U280_MAC[$H]} || fail "U280 driver insmod failed (dmesg)"
    IP=""
    for i in $(seq 1 20); do
        IP=$(sudo cat /sys/kernel/loom_sysfs_0/cyt_attr_ip 2>/dev/null | grep -oE '[0-9a-f]{8}' | head -1)
        [ -n "$IP" ] && break; sleep 1
    done
    echo "   U280: $(cat $D/device) driver $(basename "$(readlink -f $D/driver)") ($(basename $KO)), IP ${IP:-none}, link $(link $D)"
    # NO_U280_IDENTITY=1: an image without the network stack (e.g. example 07, perf_fpga) has no identity
    [ "$IP" = "${U280_IP[$H]}" ] || [ -n "${NO_U280_IDENTITY:-}" ] || fail "U280 identity ${IP:-none}, want ${U280_IP[$H]}"
    [ "$(cat $D/current_link_width)" = 16 ] || fail "U280 link $(link $D), want x16"
    pkill -u "$(id -u)" -x hw_server && sleep 1
    # The shell's huge page (examples/loom_switch/DESIGN.md 32): a 1 GiB-page image (TLBL_BITS 30) maps only 1 GiB
    # huge pages (the driver refuses others), so the host gets a pool of them (HUGE1G_PAGES, default 192 = 192 GiB,
    # from free memory; the 2 MiB pool stays) and a hugetlbfs of them at /dev/hugepages1G
    HP=$(sudo cat /sys/kernel/loom_sysfs_0/cyt_attr_cnfg 2>/dev/null | sed -n 's/^tlb hugepage page size: *\([0-9]*\).*/\1/p')
    if [ "$HP" = 1073741824 ]; then
        P1G=/sys/kernel/mm/hugepages/hugepages-1048576kB/nr_hugepages
        want=${HUGE1G_PAGES:-192}
        [ "$(cat $P1G)" -ge "$want" ] || echo "$want" | sudo tee $P1G > /dev/null
        sudo mkdir -p /dev/hugepages1G
        mount | grep -q ' /dev/hugepages1G type hugetlbfs' || sudo mount -t hugetlbfs -o pagesize=1G none /dev/hugepages1G
        echo "   huge pages: the shell's are 1 GiB: $(cat $P1G) x 1 GiB (want $want), hugetlbfs at /dev/hugepages1G: $(mount | grep -c ' /dev/hugepages1G type hugetlbfs')"
        { [ "$(cat $P1G)" -ge "$want" ] && mount | grep -q ' /dev/hugepages1G type hugetlbfs'; } \
            || fail "1 GiB huge pages: $(cat $P1G) of $want, or no hugetlbfs at /dev/hugepages1G"
    else
        echo "   huge pages: the shell's are ${HP:-?} B"
    fi

    # 4. V80
    if [ -n "${V80_BDF[$H]:-}" ] && [ "$PDI" = - ]; then   # programmed already: the driver only
        V=/sys/bus/pci/devices/${V80_BDF[$H]}
        sudo rmmod loom_coyote_versal 2>/dev/null
        echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null
        [ -e $V ] && grep -qE '0x(b0|b1|b2|b3)3f' $V/device || fail "no Coyote V80 at ${V80_BDF[$H]} ($(cat $V/device 2>/dev/null))"
        VKO=$(ko loom_coyote_versal.ko) || { echo "$VKO"; exit 1; }; sudo insmod $VKO || fail "V80 driver insmod failed (dmesg)"
        for i in $(seq 1 30); do ls -d /sys/kernel/loom_versal_sysfs_* >/dev/null 2>&1 && break; sleep 1; done
        echo "   V80 (as programmed): driver $(basename "$(readlink -f $V/driver)"), link $(link $V)"
        ls -d /sys/kernel/loom_versal_sysfs_* >/dev/null 2>&1 || fail "V80 driver up but no loom_versal_sysfs node (dmesg)"
    elif [ -n "${V80_BDF[$H]:-}" ]; then
        V=/sys/bus/pci/devices/${V80_BDF[$H]}
        for try in 1 2 3; do
            sudo rmmod loom_coyote_versal 2>/dev/null
            if [ -e $V ]; then
                # its root port when the card is alone under it: only
                # re-enumerating the port re-sizes the bridge windows for
                # the Coyote image's BARs
                P=$(basename "$(dirname "$(readlink -f $V)")")
                [ "$(ls -d /sys/bus/pci/devices/$P/0000:??:??.? 2>/dev/null | wc -l)" -eq 1 ] || P=${V80_BDF[$H]}
                echo 1 | sudo tee /sys/bus/pci/devices/$P/remove >/dev/null
            fi
            echo "   V80 (try $try): programming over JTAG"
            jtag "$PDI" 'xcv80*' v80 || fail "V80 programming failed"
            sleep 5
            for i in $(seq 1 30); do
                echo 1 | sudo tee /sys/bus/pci/rescan >/dev/null
                [ -e $V ] && grep -qE '0x(b0|b1|b2|b3)3f' $V/device && break
                sleep 2
            done
            [ -e $V ] || fail "the V80 did not come back at ${V80_BDF[$H]}"
            sudo rmmod loom_coyote_versal 2>/dev/null
            VKO=$(ko loom_coyote_versal.ko) || { echo "$VKO"; exit 1; }; sudo insmod $VKO || fail "V80 driver insmod failed (dmesg)"
            for i in $(seq 1 30); do ls -d /sys/kernel/loom_versal_sysfs_* >/dev/null 2>&1 && break; sleep 1; done
            echo "   V80: driver $(basename "$(readlink -f $V/driver)"), link $(link $V)"
            [ "$(cat $V/current_link_width)" = 16 ] && break
            [ $try = 3 ] && fail "V80 link $(link $V) after 3 tries, want x16"
        done
        ls -d /sys/kernel/loom_versal_sysfs_* >/dev/null 2>&1 || fail "V80 driver up but no loom_versal_sysfs node (dmesg)"
        pkill -u "$(id -u)" -x hw_server
    fi
    # 5. host configuration
    cfg_ok=1
    for d in $U280_BDF ${V80_BDF[$H]:-}; do
        port=$(basename "$(dirname "$(readlink -f /sys/bus/pci/devices/$d)")")
        for x in $port $d; do
            pl=$(sudo lspci -s $x -vv | grep -oE 'MaxPayload [0-9]+ bytes, MaxReadReq [0-9]+' | head -1)   # DevCtl's (DevCap has no MaxReadReq)
            echo "   $x: $pl"
            [[ $pl == "MaxPayload 512 bytes, MaxReadReq 512" ]] || { cfg_ok=0; echo "   $x: want MaxPayload 512 bytes, MaxReadReq 512"; }
        done
        g=$(basename "$(readlink -f /sys/bus/pci/devices/$d/iommu_group)")
        echo "   $d: IOMMU group $g $(cat /sys/kernel/iommu_groups/$g/type), BARs $(sudo lspci -s $d -v | grep -oE 'Memory at [0-9a-f]+ [^[]*\[size=[0-9A-Z]+\]' | sed -E 's/Memory at ([0-9a-f]+) .*size=([0-9A-Z]+)\]/\1(\2)/' | tr '\n' ' ')"
    done
    echo "   kernel: $(tr ' ' '\n' < /proc/cmdline | grep -E 'iommu|huge' | tr '\n' ' ')| huge pages $(grep -E 'HugePages_Total' /proc/meminfo | tr -s ' ' | cut -d' ' -f2) x 2 MiB"
    [ $cfg_ok = 1 ] || fail "PCIe payload / read request not 512 B on every hop (above)"
    echo "SETUP OK $H: U280 ${U280_IP[$H]} $(link $D)${V80_BDF[$H]:+, V80 $(link $V)} ($(date -u +%H:%M:%S))"
    exit 0
fi

# ---------------------------------------------------------------------------
# On clara: stage, start every host, wait
# ---------------------------------------------------------------------------
[ $# -ge 3 ] || { sed -n '2,13p' "$0" >&2; exit 1; }
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
BIT=$(readlink -f "$1"); PDI=$([ "$2" = - ] || [ "$2" = none ] && echo "$2" || readlink -f "$2"); shift 2
for f in "$BIT" $([ "$PDI" = - ] || [ "$PDI" = none ] || echo "$PDI"); do
    case $f in "$HOME"/*) ;; *) echo "$f is not on the shared home; the hosts cannot see it" >&2; exit 1 ;; esac
    [ -f "$f" ] || { echo "no file $f" >&2; exit 1; }
done
for h in "$@"; do [ -n "${U280_IP[$h]:-}" ] || { echo "unknown host $h" >&2; exit 1; }; done
source "$HERE/hosthog_loom.sh"
hog_claim ${HOG_MIN:-20} $(printf '%s\n' "$@" | grep -vx clara) || { echo "SETUP FAILED: no exclusive claim on the hosts (hosthog)"; exit 1; }

# stage folders older than a day go (2026-10-28: 1,235 of them, 30 GB on the shared home)
find "$HOME/.cache/loom-setup" -mindepth 1 -maxdepth 1 -type d -name '20[0-9][0-9][0-9][0-9][0-9][0-9]-[0-9][0-9][0-9][0-9][0-9][0-9]' -mtime +1 -exec rm -rf {} + 2>/dev/null
STAGE=$HOME/.cache/loom-setup/$(date -u +%Y%m%d-%H%M%S)
mkdir -p "$STAGE"
cp "$0" "$HERE/vivado_env.sh" "$REPO/examples/loom/hw/program_loom.tcl" \
   "$REPO/driver/build/loom_coyote.ko" "$REPO/driver/build_versal/loom_coyote_versal.ko" "$STAGE/" || exit 1
[ -f "$REPO/driver/build_qdma/loom_coyote.ko" ] && cp "$REPO/driver/build_qdma/loom_coyote.ko" "$STAGE/loom_coyote_qdma.ko"
for d in "$REPO"/driver/k*/; do [ -d "$d" ] && cp -r "$d" "$STAGE/"; done   # drivers for hosts on other kernels
echo "commit $(git -C "$REPO" rev-parse --short HEAD), drivers $(cd $STAGE && md5sum *.ko k*/*.ko 2>/dev/null | cut -c1-8 | tr '\n' ' ')" > "$STAGE/INFO.txt"
echo "staged in $STAGE ($(cat $STAGE/INFO.txt))"

run_on() {   # <host> <command>
    if [ "$1" = "$(hostname)" ]; then bash -c "$2"; else ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; fi
}
for h in "$@"; do
    if run_on $h "tmux has-session -t loom_setup 2>/dev/null"; then
        echo "$h: a loom_setup session is still running there (tmux attach -t loom_setup); not starting another" >&2
        exit 1
    fi
    run_on $h "tmux new-session -d -s loom_setup 'NO_U280_IDENTITY=${NO_U280_IDENTITY:-} bash $STAGE/$(basename $0) --here $STAGE $BIT $PDI > $STAGE/$h.log 2>&1'" \
        || { echo "$h: could not start (ssh?)" >&2; exit 1; }
    echo "$h: started (log $STAGE/$h.log)"
done

rc=0
for h in "$@"; do
    for _ in $(seq 1 180); do grep -qE '^SETUP (OK|FAILED)' $STAGE/$h.log 2>/dev/null && break; sleep 10; done
    cat $STAGE/$h.log
    grep -q '^SETUP OK' $STAGE/$h.log || rc=1
done
exit $rc
