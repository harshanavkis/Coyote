#!/usr/bin/env bash
# The GPU guest for Jigsaw on Loom: one image that runs unchanged with the GPU passed through (vfio-pci, e.g. steve's
# H200) and remote through Loom (vfio-user-pci, amy): the hosts' kernel (6.18.63, the same bzImage as run_vm.sh), an
# initramfs that mounts the root disk, and a root disk = the official vllm/vllm-openai image's file system + NVIDIA's
# driver 595.71.05 (userspace from NVIDIA's installer, GSP firmware, the open kernel modules built for 6.18.63) +
# the tests in gpu_guest/ + Hugging Face models. Runs ON a host with docker, that image and those modules (steve):
#   mk_gpu_guest.sh [out_dir=/tmp/hvub-gpu-guest] [hf_cache=/tmp/hvub-hf]
#   -> out_dir/root.img (ext4, boot it with snapshot=on), out_dir/initrd.cpio.gz, out_dir/build.log
# Boot (see the README, GPU guest): -kernel <6.18.63 bzImage> -initrd initrd.cpio.gz -drive file=root.img,if=virtio,
# format=raw,snapshot=on -append "console=ttyS0 panic=-1 jig=check|hello|offline|serve|all [jig_mem=F] [jig_model=M]"
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${1:-/tmp/hvub-gpu-guest}; HF=${2:-/tmp/hvub-hf}
KVER=6.18.63; NVVER=595.71.05
VLLM_IMG=vllm/vllm-openai:v0.30.0; CUDA_IMG=nvidia/cuda:12.8.0-cudnn-devel-ubuntu24.04
NV_RUN_DRV=/nix/store/v3ivpxsms67l91d9idazacr42wfv79ah-NVIDIA-Linux-x86_64-595.71.05.run.drv
NV_FW=/nix/store/4s1p1r6fzwwfv7fhj58i8ybhs34x4583-nvidia-x11-595.71.05-firmware/lib/firmware/nvidia/$NVVER
mkdir -p $OUT; exec > >(tee $OUT/build.log) 2>&1
W=$OUT/work; sudo rm -rf $W; mkdir -p $W/nv $W/root $W/ird/{bin,mods,dev,proc,sys,newroot}
nixbin() {   # nixbin <package> <binary>: the binary in whichever of the package's outputs has it
    for p in $(nix build --no-link --print-out-paths "nixpkgs#$1"); do [ -x $p/bin/$2 ] && { echo $p/bin/$2; return; }; done
    echo "MK_GPU_GUEST FAILED: no $2 in nixpkgs#$1" >&2; exit 1
}
[ "$(uname -r)" = $KVER ] || { echo "MK_GPU_GUEST FAILED: build on a host running $KVER (its modules go into the guest)"; exit 1; }
unxz_to() { python3 -c "import lzma, shutil, sys; shutil.copyfileobj(lzma.open(sys.argv[1]), open(sys.argv[2], 'wb'))" "$1" "$2"; }
BB=$(nixbin pkgsStatic.busybox busybox); MKFS=$(nixbin e2fsprogs mkfs.ext4); CPIO=$(nixbin cpio cpio)

echo "== $(date -u +%T) NVIDIA $NVVER userspace (NVIDIA's installer, extracted)"
RUN=$(nix-store -r $NV_RUN_DRV | tail -1)
sh $RUN --extract-only --target $W/nv/x > /dev/null
echo "== $(date -u +%T) root file system: $VLLM_IMG"
cid=$(docker create $VLLM_IMG); docker export $cid | sudo tar -x -C $W/root --numeric-owner
for i in 1 2 3 4 5 6; do docker rm $cid > /dev/null 2>&1 && break; sleep 10; done   # zfs: the dataset stays busy a while
R=$W/root; L=$R/usr/lib/x86_64-linux-gnu
for f in libcuda libnvidia-ml libnvidia-ptxjitcompiler libnvidia-nvvm libnvidia-gpucomp libcudadebugger; do
    sudo install -m 755 $W/nv/x/$f.so.$NVVER $L/
done
sudo ln -sf libcuda.so.1 $L/libcuda.so
sudo install -m 755 $W/nv/x/nvidia-smi $R/usr/bin/nvidia-smi
sudo mkdir -p $R/lib/firmware/nvidia/$NVVER && sudo cp $NV_FW/*.bin $R/lib/firmware/nvidia/$NVVER/
sudo mkdir -p $R/lib/modules/$KVER/extra
for m in nvidia nvidia_uvm ecc; do
    f=$(modinfo -n $m); n=$(basename $f .xz); unxz_to $f $W/$n; sudo install -m 644 $W/$n $R/lib/modules/$KVER/extra/$n
    echo "   module $n: $(modinfo -F vermagic $W/$n | cut -d' ' -f1)"
done
sudo chroot $R /sbin/ldconfig
echo "   libcuda: $(sudo chroot $R /sbin/ldconfig -p | grep -m1 'libcuda.so.1 ')"
echo "== $(date -u +%T) tests (gpu_guest/), the image's ENV, busybox, models ($HF)"
docker run --rm -v $HERE/gpu_guest:/src:ro -v $W:/w $CUDA_IMG nvcc -O2 -arch=sm_90 /src/hello.cu -o /w/hello.bin > $W/nvcc.log 2>&1
sudo mkdir -p $R/jig
sudo install -m 755 $HERE/gpu_guest/init $HERE/gpu_guest/serve.sh $W/hello.bin $BB $R/jig/
sudo install -m 644 $HERE/gpu_guest/offline.py $R/jig/
docker image inspect $VLLM_IMG --format '{{range .Config.Env}}{{println .}}{{end}}' | grep -v '^$' |
    sed "s/'/'\\\\''/g; s/=/='/; s/\$/'/" | sudo tee $R/jig/env > /dev/null
sudo mkdir -p $R/root/.cache && sudo cp -a $HF $R/root/.cache/huggingface
echo "   models: $(ls $HF/hub | grep models-- | tr '\n' ' ')"
echo "== $(date -u +%T) root.img"
SZ=$(( ($(sudo du -sb $R | cut -f1) >> 30) + 12 ))G
rm -f $OUT/root.img; truncate -s $SZ $OUT/root.img
sudo $MKFS -q -F -L jigroot -E root_owner=0:0 -d $R $OUT/root.img
echo "   root.img $SZ (sparse: $(du -h $OUT/root.img | cut -f1))"
echo "== $(date -u +%T) initrd: busybox, virtio and ext4 modules, mount /dev/vda, switch_root /jig/init"
cp $BB $W/ird/bin/busybox
for a in sh mount umount insmod sleep mkdir echo cat switch_root poweroff seq; do ln -s busybox $W/ird/bin/$a; done
order=""
add() {   # add <module>: its dependencies first, then it (built-in modules are skipped)
    local f; f=$(modinfo -n $1 2>/dev/null) || return 0
    case $f in *.ko*) ;; *) return 0 ;; esac
    case " $order " in *" $1 "*) return 0 ;; esac
    for d in $(modinfo -F depends $1 | tr ',' ' '); do add $d; done
    unxz_to $f $W/ird/mods/$1.ko; order="$order $1"
}
for m in virtio_pci virtio_blk ext4; do add $m; done
echo "$order" > $W/ird/mods.order
cat > $W/ird/init <<'EOF'
#!/bin/sh
mount -t proc proc /proc; mount -t sysfs sys /sys; mount -t devtmpfs dev /dev
for m in $(cat /mods.order); do insmod /mods/$m.ko; done
for i in $(seq 1 100); do [ -b /dev/vda ] && break; sleep 0.1; done
mount -t ext4 /dev/vda /newroot || { echo "initrd: no root disk /dev/vda"; poweroff -f; }
umount /dev /sys /proc
exec switch_root /newroot /jig/init
EOF
chmod +x $W/ird/init
(cd $W/ird && find . | $CPIO -o -H newc --quiet | gzip -9) > $OUT/initrd.cpio.gz
echo "   initrd modules:$order"
sudo rm -rf $W
echo "MK_GPU_GUEST DONE $(date -u +%T): $OUT/root.img, $OUT/initrd.cpio.gz"
