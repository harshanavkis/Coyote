#!/usr/bin/env bash
# Hand a GPU on THIS host to vfio-pci for run_gpu_guest.sh (GPU_BDF), optionally with a resized BAR, and give it back:
#   gpu_vfio.sh bind    <bdf> [bar:size_bits]   e.g. bind 0000:15:00.0 2:16 = BAR2 64 GiB (2^16 MiB; the H200's BAR2
#                                               is 2:18 = 256 GiB as the BIOS places it; sizes: resourceN_resize)
#   gpu_vfio.sh restore <bdf> [bar:size_bits]   off vfio-pci, the BAR back (e.g. 2:18), on its own driver again
# bind refuses while a process has the GPU open (nvidia: nvidia-smi --query-compute-apps); stopping other users' jobs
# is not done here (ask them: pausing a job's queue and killing its process can take the whole queue down).
set -u
CMD=${1:-}; B=${2:-}; RS=${3:-}
D=/sys/bus/pci/devices/$B
[ -n "$CMD" ] && [ -e "$D" ] || { sed -n '2,8p' "$0"; exit 2; }
drv() { basename "$(readlink $D/driver 2>/dev/null)" 2>/dev/null; }
barsz() { local r; r=$(sed -n "$(( $1 + 1 ))p" $D/resource); echo $(( ($(echo $r | cut -d' ' -f2) - $(echo $r | cut -d' ' -f1) + 1) >> 20 )); }
show() { echo "$B: driver [$(drv)], override [$(cat $D/driver_override)], BAR sizes MiB: $(for b in 0 1 2 3 4 5; do printf '%s ' $(barsz $b); done)"; }
unbind() { [ -z "$(drv)" ] || sudo timeout 60 sh -c "echo $B > $D/driver/unbind" || { echo "GPU_VFIO FAILED: unbind from $(drv)"; exit 1; }; }
resize() {   # resize <bar:size_bits>: with no driver bound
    [ -n "$1" ] || return 0
    local b=${1%%:*} s=${1##*:}
    echo $s | sudo tee $D/resource${b}_resize > /dev/null || { echo "GPU_VFIO FAILED: resize BAR$b to 2^$s MiB"; exit 1; }
    echo "BAR$b now $(barsz $b) MiB"
}
show
case $CMD in
bind)
    [ "$(drv)" = nvidia ] && [ -n "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader -i $B 2>/dev/null)" ] && {
        echo "GPU_VFIO FAILED: processes use the GPU:"; nvidia-smi --query-compute-apps=pid,process_name --format=csv,noheader -i $B; exit 1; }
    unbind; resize "$RS"
    sudo modprobe vfio-pci
    echo vfio-pci | sudo tee $D/driver_override > /dev/null
    echo $B | sudo tee /sys/bus/pci/drivers_probe > /dev/null
    [ "$(drv)" = vfio-pci ] || { echo "GPU_VFIO FAILED: not on vfio-pci"; exit 1; } ;;
restore)
    pgrep -af "qemu-system.*vfio-pci,host=$B" > /dev/null && { echo "GPU_VFIO FAILED: a VM still has $B"; exit 1; }
    [ "$(drv)" = vfio-pci ] && unbind
    echo | sudo tee $D/driver_override > /dev/null
    resize "$RS"
    echo $B | sudo tee /sys/bus/pci/drivers_probe > /dev/null; sleep 2
    [ "$(drv)" = nvidia ] && nvidia-smi --query-gpu=name,pci.bus_id,memory.total --format=csv,noheader -i $B ;;
*) sed -n '2,8p' "$0"; exit 2 ;;
esac
show
echo "GPU_VFIO $CMD DONE"
