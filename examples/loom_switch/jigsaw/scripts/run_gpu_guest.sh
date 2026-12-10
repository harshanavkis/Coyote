#!/usr/bin/env bash
# The GPU guest (vm/mk_gpu_guest.sh) under QEMU on THIS host, the machine run_vm.sh gives the Loom guest (q35,
# max-ram-below-4g=2G, shared guest RAM, the hosts' 6.18.63 kernel), here with a local GPU passed through or none:
#   run_gpu_guest.sh [mode]   mode = check | hello | offline | serve | all (the guest's jig=, gpu_guest/init)
#   env: GPU_BDF (a GPU bound to vfio-pci to pass through; empty: no GPU), IMG_DIR (root.img + initrd.cpio.gz,
#        default /tmp/hvub-gpu-guest), RAM_GB (32), CPUS (16), JIG_MEM (vLLM gpu_memory_utilization), TRACE=1 (QEMU
#        logs the guest's config-space writes to the GPU: vfio_pci_write_config), TRACE=2 (and its reads)
# The root disk is opened with snapshot=on: the image never changes. Output: the guest's serial console on stdout.
set -u
MODE=${1:-check}; IMG_DIR=${IMG_DIR:-/tmp/hvub-gpu-guest}; RAM_GB=${RAM_GB:-32}; CPUS=${CPUS:-16}
KERNEL=/nix/store/9a4c50ars2xirjdncnk198za96zf0wbh-linux-6.18.63/bzImage
DEV=(); [ -n "${GPU_BDF:-}" ] && DEV=(-device "vfio-pci,host=${GPU_BDF}")
TR=(); [ "${TRACE:-0}" -ge 1 ] && TR=(-trace "vfio_pci_write_config"); [ "${TRACE:-0}" -ge 2 ] && TR+=(-trace "vfio_pci_read_config")
exec timeout 3600 qemu-system-x86_64 -name jiggpu -nodefaults -display none -no-reboot \
  -machine q35,accel=kvm,memory-backend=mem,max-ram-below-4g=2G -cpu host,host-phys-bits=on -smp $CPUS -m ${RAM_GB}G \
  -object memory-backend-memfd,id=mem,size=${RAM_GB}G,share=on \
  -global q35-pcihost.pci-hole64-size=1T \
  -kernel $KERNEL -initrd $IMG_DIR/initrd.cpio.gz \
  -drive file=$IMG_DIR/root.img,if=virtio,format=raw,snapshot=on \
  "${DEV[@]}" "${TR[@]}" -serial stdio \
  -append "console=ttyS0 panic=-1 jig=$MODE${JIG_MEM:+ jig_mem=$JIG_MEM}"
