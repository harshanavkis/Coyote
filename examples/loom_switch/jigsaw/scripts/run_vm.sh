#!/usr/bin/env bash
# Jigsaw on Loom, VM: an unmodified QEMU (10.2, vfio-user-pci) on amy gets PTDMA on rose (0000:e9:00.2) through Loom;
# the guest runs the hosts' own kernel (6.18.63) and its modules, ptdma patched (examples/loom_switch/jigsaw/vm/mk_initrd.sh).
#   rose: remote_ptdma --dev --vm   (vfio-pci, IOVA = guest physical -> uwin, BAR2 export, MSI-X entries -> amy)
#   amy:  loom_vfu                   (vfio-user server: config space, BAR2 = Loom window, guest RAM export, irqfds)
#         qemu-system-x86_64 -device vfio-user-pci,socket=...
#   run_vm.sh [mode]     mode = lspci | regs | dmatest (the guest's test, see mk_initrd.sh); default regs
#                        GPU guest (vm/mk_gpu_guest.sh, README): mode = check | hello | offline | serve | all (its jig=)
#   env: IMG (card image), SETUP=1 (set the cards up even if Loom's driver is loaded), RAM_MB (guest RAM; above 2048 the
#        rest sits at guest physical 4 GiB up, vm_proto.hpp), DT_ITERS, DT_SIZE, DT_THREADS, DEV_EXTRA (rose agent, e.g. --ord-quiet 64),
#        VMD (the guest initramfs's dir, default jigsaw/vm/out = patched ptdma)
#        GPU guest: GSRC (the image's master copy on clara: root.img, initrd.cpio.gz, root.img.md5; default
#        /scratch/harshanavkis/hvub-gpu-guest, copied once from the host that built it, README), GIMG (its copy on amy,
#        default /scratch/harshanavkis/hvub-gpu-guest, as amy's /tmp is cleaned at boot; copied from GSRC and md5-checked
#        when amy has none or its md5s differ from GSRC's, ~27 GB sparse),
#        RAM_MB (default 49152), CPUS (16), JIG_MEM (vLLM gpu_memory_utilization), VMT (QEMU's time
#        limit in s, 3600), HOLE64 (the 64-bit PCI hole, 256G); run_gpu_guest.sh's machine (host-phys-bits) except
#        the hole: not 1T, as on an AMD host QEMU then moves the RAM above 4 GiB to 1 TiB (past the HyperTransport
#        hole at 1012 GiB), where Loom's layout has none (vm_proto.hpp; run 20261210_112752_vm_check); 256 GiB
#        holds every BAR amy's 128 GiB uwin can carry
# Root (2026-12-15, for hosts without general sudo, e.g. ETH's HACC): every program runs as the user. sudo only for tee to
# the device's driver_override, reset_method and driver/unbind and to drivers_probe, modprobe vfio-pci, dmesg, and setpci
# (NO_SETPCI=1 leaves that out; needed only for a device whose 10-bit tags are on). The user needs rw on
# /dev/vfio/<group> and /dev/kvm (group kvm) and free huge pages of the shell's size on amy.
set -u
MODE=${1:-regs}; NO_SETPCI=${NO_SETPCI:-0}
case $MODE in check|hello|offline|serve|all) GPU=1 ;; *) GPU=0 ;; esac
C=/scratch/harshanavkis/loom-proj/Coyote; J=$C/examples/loom_switch/jigsaw; SW=$J/sw/build; VMD=$(realpath ${VMD:-$J/vm/out})
IMG=${IMG:-/home/harshanavkis/coyote-bitstreams/loom-switch-w38hdr1g/hw/bitstreams/cyt_top.bit}   # the standard image (md5 a0a11524, 821c5010, 1 GiB pages; w38arb1g until 2026-12-17, w38 until 2026-12-11, c3 until 2026-12-09, f6m until 2026-12-05)
ROSE_IP=131.159.102.21; BDF=${BDF:-0000:e9:00.2}; PORT=${PORT:-22400}
GIMG=${GIMG:-/scratch/harshanavkis/hvub-gpu-guest}; GSRC=${GSRC:-/scratch/harshanavkis/hvub-gpu-guest}
if [ $GPU = 1 ]; then RAM_MB=${RAM_MB:-49152}; CPUS=${CPUS:-16}; VMT=${VMT:-3600}; else RAM_MB=${RAM_MB:-120}; CPUS=${CPUS:-2}; VMT=${VMT:-900}; fi
KERNEL=/nix/store/9a4c50ars2xirjdncnk198za96zf0wbh-linux-6.18.63/bzImage
JSONC=/nix/store/nj21c2s3hvxnbdz9855vfbd4q9dhz8ld-json-c-0.18/lib/libjson-c.so.5
OUT=/home/harshanavkis/loom-experiments/jigsaw/$(date -u +%Y%m%d_%H%M%S)_vm_$MODE; mkdir -p $OUT
exec > >(tee $OUT/run.log) 2>&1
for s in $(ls -t /run/user/$(id -u)/vscode-ssh-auth-sock-* $HOME/.ssh/agent/s.* 2>/dev/null); do
    SSH_AUTH_SOCK=$s timeout 5 ssh-add -l >/dev/null 2>&1 && { export SSH_AUTH_SOCK=$s; break; }; done
on() { timeout ${T:-120} ssh -o ConnectTimeout=15 -n "$1.dos.cit.tum.de" "$2"; }
source $C/scripts/fpga/hosthog_loom.sh
hog_claim 60 amy rose || { echo "VM FAILED: hosthog"; exit 1; }
release_ptdma() {
    local rs=""; [ -s $OUT/devctl2.txt ] && rs="sudo setpci -s $BDF CAP_EXP+28.w=$(cat $OUT/devctl2.txt);"
    on rose "D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/driver_override > /dev/null; \
             [ -e \$D/driver ] && [ \"\$(basename \$(readlink \$D/driver))\" = vfio-pci ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; \
             $rs \
             echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; echo default | sudo tee \$D/reset_method > /dev/null; echo \"rose $BDF -> \$(basename \$(readlink \$D/driver)), DevCtl2 \$([ $NO_SETPCI = 1 ] && echo untouched || sudo setpci -s $BDF CAP_EXP+28.w)\""
}
cleanup() {
    on amy "pkill -u \$(id -u) -f 'qemu-system-x86_64 -name loomvm'; pkill -u \$(id -u) -x loom_vfu" > /dev/null 2>&1
    on rose "pkill -u \$(id -u) -x remote_ptdma" > /dev/null 2>&1
    release_ptdma
    hog_release
}
trap cleanup EXIT

echo "== $(date -u +%T) binaries, guest image"
mkdir -p $SW/vmlib && cp -f $JSONC $SW/vmlib/
for h in amy rose; do
    on $h "mkdir -p $SW/coyote $SW/vmlib $VMD" && rsync -a $SW/remote_ptdma $SW/loom_vfu $h.dos.cit.tum.de:$SW/ \
        && rsync -a $SW/coyote/libcoyote.so $h.dos.cit.tum.de:$SW/coyote/ && rsync -a $SW/vmlib/ $h.dos.cit.tum.de:$SW/vmlib/ \
        && rsync -a $VMD/initrd.cpio.gz $h.dos.cit.tum.de:$VMD/ || { echo "VM FAILED: rsync $h"; exit 1; }
done
md5sum $SW/remote_ptdma $SW/loom_vfu $SW/coyote/libcoyote.so $VMD/initrd.cpio.gz $IMG | tee $OUT/binaries.md5
(cd $C && git log -1 --format='HEAD %h %s') | tee $OUT/provenance.txt
on amy "ls $KERNEL > /dev/null && [ -w /dev/kvm ] && echo amy: kernel + /dev/kvm ok" || { echo "VM FAILED: amy kernel or /dev/kvm"; exit 1; }
if [ $GPU = 1 ]; then   # the image's md5s were taken when it was copied (root.img.md5); a 47 GB md5 per run is too slow
    [ -s $GSRC/root.img.md5 ] || { echo "VM FAILED: no GPU guest master copy at clara:$GSRC (README, GPU guest)"; exit 1; }
    if ! on amy "cat $GIMG/root.img.md5 2>/dev/null" | cmp -s - $GSRC/root.img.md5; then
        case $GIMG in /scratch/?*/?*|/tmp/?*) ;; *) echo "VM FAILED: GIMG $GIMG not under /scratch/<user>/ or /tmp/"; exit 1 ;; esac
        echo "== $(date -u +%T) GPU guest image: clara:$GSRC -> amy:$GIMG (amy has none or another; sparse, ~27 GB)"
        P=$GIMG.part
        on amy "rm -rf $P && mkdir -p $P" \
            && tar -C $GSRC -cSf - root.img initrd.cpio.gz | timeout 3600 ssh -o ConnectTimeout=15 amy.dos.cit.tum.de "tar -C $P -xSf -" \
            && T=900 on amy "cd $P && md5sum root.img initrd.cpio.gz > root.img.md5" \
            && on amy "cat $P/root.img.md5" | cmp -s - $GSRC/root.img.md5 \
            && on amy "rm -rf $GIMG && mv $P $GIMG" || { echo "VM FAILED: GPU guest image copy to amy:$GIMG"; exit 1; }
    fi
    on amy "ls -ls $GIMG/root.img $GIMG/initrd.cpio.gz && cat $GIMG/root.img.md5" | tee $OUT/gpu_guest.txt
    grep -q initrd.cpio.gz $OUT/gpu_guest.txt || { echo "VM FAILED: no GPU guest image in amy:$GIMG (README, GPU guest)"; exit 1; }
fi

if [ "${SETUP:-0}" = 1 ] || ! on amy "lsmod | grep -q '^loom_coyote'" || ! on rose "lsmod | grep -q '^loom_coyote'"; then
    echo "== $(date -u +%T) cards: $IMG on amy + rose"
    $C/scripts/fpga/setup_loom_hosts.sh $IMG none amy rose > $OUT/setup.log 2>&1
    grep -E '^SETUP|FAILED' $OUT/setup.log
    [ "$(grep -c '^SETUP OK' $OUT/setup.log)" = 2 ] || { echo "VM FAILED: setup"; exit 1; }
else   # the cards are up already: binaries.md5's IMG is only the default, so record what the last setup loaded
    L=$(ls -td $HOME/.cache/loom-setup/*/ 2>/dev/null | head -1)
    echo "cards: up already; last setup (${L:-none}): $(grep -h '^== \(amy\|rose\) .*: U280 ' ${L:-/dev/null}*.log 2>/dev/null | sed 's/^== //' | tr '\n' ';')" | tee -a $OUT/provenance.txt
fi
# The shell's huge page (DESIGN.md 32: 2 MiB, or 1 GiB on a 1 GiB-page image): the guest's RAM is a memfd of
# that page size (loom_vfu; the driver refuses others), in whole pages (RAM_MB rounded up)
HP=$(on amy "cat /sys/kernel/loom_sysfs_0/cyt_attr_cnfg" | sed -n 's/^tlb hugepage page size: *\([0-9]*\).*/\1/p')
case "$HP" in 1073741824) PMB=1024 ;; *) PMB=2 ;; esac
RAM_MB=$(( (RAM_MB + PMB - 1) / PMB * PMB ))
HFREE=$(on amy "cat /sys/kernel/mm/hugepages/hugepages-$((PMB * 1024))kB/free_hugepages")
[ "${HFREE:-0}" -ge $((RAM_MB / PMB + 1)) ] || { echo "VM FAILED: amy has ${HFREE:-0} free huge pages of $PMB MiB, the guest needs $((RAM_MB / PMB)) + 1"; exit 1; }
echo "amy: the shell's huge page ${HP:-?} B: guest RAM $RAM_MB MiB in a memfd of it" | tee -a $OUT/provenance.txt
echo "== $(date -u +%T) rose: PTDMA $BDF -> vfio-pci"
# 10-bit tags off (DevCtl2 bit 12): the U280 cannot complete them (DESIGN.md 8); restored by release_ptdma
[ $NO_SETPCI = 1 ] || on rose "sudo setpci -s $BDF CAP_EXP+28.w 2>/dev/null" > $OUT/devctl2.txt
[ -s $OUT/devctl2.txt ] && on rose "sudo setpci -s $BDF CAP_EXP+28.w=0000:1000; echo rose $BDF DevCtl2 $(cat $OUT/devctl2.txt) -> \$(sudo setpci -s $BDF CAP_EXP+28.w)"
on rose "sudo modprobe vfio-pci; D=/sys/bus/pci/devices/$BDF; echo | sudo tee \$D/reset_method > /dev/null; echo vfio-pci | sudo tee \$D/driver_override > /dev/null; \
         [ -e \$D/driver ] && echo $BDF | sudo tee \$D/driver/unbind > /dev/null; echo $BDF | sudo tee /sys/bus/pci/drivers_probe > /dev/null; \
         basename \$(readlink \$D/driver)" | tee $OUT/rose_vfio.txt
grep -qx vfio-pci $OUT/rose_vfio.txt || { echo "VM FAILED: vfio-pci bind"; exit 1; }
for h in amy rose; do on $h "sudo dmesg | tail -1" > $OUT/dmesg_mark_$h.txt; done

echo "== $(date -u +%T) rose agent, amy server, QEMU (guest mode $MODE)"
# the programs run as the user: a root run before (regress.sh, run_remote_ptdma.sh) leaves Coyote's lock file owned by root
# (cThread's named mutex: "Permission denied"). Ours only, and only while no program holds the card
for h in amy rose; do
    on $h "f=\$(find /dev/shm -maxdepth 1 -name 'sem.mutex_loom_fpga_*' ! -user \$(id -un)); [ -z \"\$f\" ] || sudo fuser -s /dev/loom_fpga_0_v0 || { sudo rm -f \$f; echo \"$h: removed \$f (another user's)\"; }"
done
AT=$((VMT + 300))   # the agents outlive QEMU
T=$((AT + 100)) on rose "cd $SW && timeout $AT ./remote_ptdma --dev --vm --pci $BDF --port $PORT --ra on ${DEV_EXTRA:-}" > $OUT/rose.log 2>&1 & RP=$!
sleep 3
T=$((AT + 100)) on amy "cd $SW && LD_LIBRARY_PATH=$SW/vmlib timeout $AT ./loom_vfu --rose $ROSE_IP --port $PORT --sock /tmp/loom_vfu.sock --ram-mb $RAM_MB" > $OUT/amy_vfu.log 2>&1 & AP=$!
for i in $(seq 1 300); do   # until loom_vfu listens, fails, or either side has exited (a port still held: bind fails)
    grep -q 'vfu: listening' $OUT/amy_vfu.log && break; grep -q FAIL $OUT/amy_vfu.log && break
    { kill -0 $AP && kill -0 $RP; } 2> /dev/null || break; sleep 1; done
grep -q 'vfu: listening' $OUT/amy_vfu.log || { echo "VM FAILED: loom_vfu"; cat $OUT/amy_vfu.log $OUT/rose.log; exit 1; }
RAMF=$(sed -n 's/^vfu: guest RAM file //p' $OUT/amy_vfu.log)   # loom_vfu's memfd, /proc/<pid>/fd/<n>
if [ $GPU = 1 ]; then   # the GPU guest: run_gpu_guest.sh's machine, the guest's RAM and device through Loom as above
    CPU="host,host-phys-bits=on"; EXTRA="-global q35-pcihost.pci-hole64-size=${HOLE64:-256G} -drive file=$GIMG/root.img,if=virtio,format=raw,snapshot=on"
    INITRD=$GIMG/initrd.cpio.gz; APPEND="console=ttyS0 panic=-1 jig=$MODE${JIG_MEM:+ jig_mem=$JIG_MEM}"
else
    CPU=host; EXTRA=""; INITRD=$VMD/initrd.cpio.gz
    APPEND="console=ttyS0 panic=-1 jig=$MODE dt_iters=${DT_ITERS:-1000} dt_size=${DT_SIZE:-16384} dt_threads=${DT_THREADS:-1}"
fi
cat > $OUT/qemu.sh <<EOF
exec timeout $VMT qemu-system-x86_64 -name loomvm -nodefaults -display none -no-reboot \\
  -machine q35,accel=kvm,memory-backend=mem,max-ram-below-4g=2G -cpu $CPU -smp $CPUS -m ${RAM_MB}M \\
  -object memory-backend-file,id=mem,size=${RAM_MB}M,mem-path=$RAMF,share=on \\
  -device '{"driver":"vfio-user-pci","rombar":0,"socket":{"type":"unix","path":"/tmp/loom_vfu.sock"}}' \\
  -kernel $KERNEL -initrd $INITRD $EXTRA -serial stdio \\
  -append "$APPEND"
EOF
T=$((VMT + 100)) on amy "bash $OUT/qemu.sh" > $OUT/guest.log 2>&1; QRC=$?
wait $AP; wait $RP
echo "-- guest (QEMU rc $QRC):"; grep -v '^\s*$' $OUT/guest.log | grep -E 'guest:|dmatest|ptdma|pt_|error|Error|BUG|vfio|Kernel panic|NVRM|Xid' | head -80
echo "-- amy loom_vfu:"; cat $OUT/amy_vfu.log
grep -qE '[1-9][0-9]* MISMATCH' $OUT/amy_vfu.log && echo "VM FAILED: the guest's RAM is not where Loom's layout puts it (amy_vfu.log)"
echo "-- rose agent:"; cat $OUT/rose.log
for h in amy rose; do
    echo "-- dmesg $h since the start:"
    on $h "sudo dmesg | sed -n '/$(sed 's/[][\/.*^$]/\\&/g' $OUT/dmesg_mark_$h.txt)/,\$p' | tail -n +2 | grep -iE 'AMD-Vi|IO_PAGE_FAULT|vfio|ptdma|coyote|loom|kvm|error|fail' | tail -20" | tee $OUT/dmesg_$h.txt
done
echo "VM RUN DONE ($OUT)"
