# Jigsaw on Loom

Can Loom's windows replace Jigsaw's in-guest software layer? The device stays on a remote host; its driver reaches it
only with loads and stores into a Loom window, and the device's DMA reaches the driver's memory through the remote
host's Loom window. No software runs on either host between setup and teardown.

First step, bare metal (no VM): an AMD PTDMA engine on rose (`0000:e9:00.2`), driven from amy.

| | amy (driver) | rose (device) |
|---|---|---|
| Device | - | PTDMA, bound to vfio-pci; BAR2 (512 KiB, queue registers at 0x1000) |
| Loom export | E = 32 MiB buffer: ring, flag, src, dst | R = PTDMA's BAR2 (exported by Loom's driver, `cThread::exportPciBar`, imported into the switch's MMU) |
| Loom window | 1 -> R: the register window (read-ahead off) | 1 = uwin [0, 32 MiB) -> E |
| IOMMU | - | VFIO type1: IOVA 0x1_0000_0000 + o -> rose's uwin + o |

The bare-metal driver writes registers as aligned 8 B pairs by default, as `ptdma/ptdma_q.ko pair8=1` does, or as
4 B stores (`--w32`, as the stock driver does): images before exord (2026-12-03) dropped 8 B words with partial
byte enables, every image since lands each byte exactly (`../DESIGN.md` 25). rose's agent writes PTDMA's global
registers once through vfio-pci.

The BAR export is Loom's driver's (`IOCTL_EXPORT_DMABUF`, region `EXPORT_REGION_PCI_BAR`, only for a device bound to
vfio-pci): the hosts' kernel (6.18.63) has no `VFIO_DEVICE_FEATURE_DMA_BUF`.

vfio-pci FLRs a function on open and close, and an FLR breaks PTDMA's DMA until the host is power cycled (rose's
e8:00.2, 2026-11-17 to 12-01): the scripts clear the function's `reset_method` before binding vfio-pci and restore it
after.

## Files

This folder is the remote-device use case of the Loom switch (`examples/loom_switch`): the switch's RTL, tools,
PTDMA modules (`../ptdma`, `ptdma_q` with `pair8`), regression and exact-bytes probe (`../sw/src/loom_bytes.cpp`,
regress.sh step B) live one level up.

- `sw/src/remote_ptdma.cpp` - both sides: `--dev` (rose) and `--drv <rose ip>` (amy), phases
  `regs,lat,order,bw,wr,rd`; `--selftest` (rose alone, no window); `--irq` (rose alone: PTDMA's MSI-X entry
  pointed at our own address, see Interrupts).
- `sw/src/loom_vfu.cpp` - VM, amy: the vfio-user server for an unmodified QEMU (`vfio-user-pci`); `vm_proto.hpp` -
  what it and `remote_ptdma --dev --vm` (rose) exchange at setup, and the address plan.
- `vm/mk_initrd.sh` - the guest: the hosts' kernel (6.18.63) with an initramfs of busybox, the stock `virt-dma` and
  `dmatest` modules and the patched `ptdma` (next item; always, owner 2026-12-16); `jig=lspci|regs|dmatest` on the
  command line picks the test. `PTDMA_KO=<ko>|stock` puts another `ptdma.ko` or the stock one in its place.
- `vm/ptdma-status-lock.patch`, `vm/mk_ptdma_fix.sh` - the stock ptdma driver's completion race (C7, DESIGN.md
  section 7) fixed, built for 6.18.63 (`vm/out/ptdma_fix/ptdma.ko`).
- `scripts/run_vm.sh [lspci|regs|dmatest]` - rose agent, amy server, QEMU on amy, the guest's test; results in
  `~/loom-experiments/jigsaw/<time>_vm_<mode>/`.
- `scripts/run_pair8_local.sh [host] [bdf]` - step 1: PTDMA with 8 B pair writes, locally (pair8 0 vs 1).
- `scripts/run_selftest.sh [host] [bdf]` - rose alone: PTDMA under VFIO, DRAM -> DRAM, DRAM -> uwin, uwin -> DRAM;
  `MODE=irq` runs `--irq` instead. Results in `~/loom-experiments/jigsaw/<time>_<selftest|irq>_<host>/`.
- `scripts/run_remote_ptdma.sh` - the experiment: cards (the standard image, or IMG=), vfio bind, parts r0 (regs) / r1 (rose
  read-ahead on: lat, order, bw) / r2 (read-ahead off: lat, bw) / r3 (read-ahead on: wr, rd) / r4 (read-ahead off:
  rd), nstats, dmesg. Results in `~/loom-experiments/jigsaw/<time>_remote_ptdma_ring<remote|local>/`.

## Running (from clara; experiments run on amy and rose only)

Everything for an image, with one summary (`../test_image.sh`, see `../PLAN.md` Running):

```
examples/loom_switch/build_sw.sh
examples/loom_switch/test_image.sh ~/coyote-bitstreams/<image>/hw/bitstreams/cyt_top.bit [baseline metrics.tsv]
```

Single experiments:

```
examples/loom_switch/jigsaw/scripts/run_pair8_local.sh rose 0000:e9:00.2
examples/loom_switch/jigsaw/scripts/run_selftest.sh rose 0000:e9:00.2
MODE=irq examples/loom_switch/jigsaw/scripts/run_selftest.sh rose 0000:e9:00.2
PARTS="r0 r1 r2 r3 r4" examples/loom_switch/jigsaw/scripts/run_remote_ptdma.sh
AMY_EXTRA=--w32 PARTS="r0 r1 r3" examples/loom_switch/jigsaw/scripts/run_remote_ptdma.sh   # registers as 4 B stores
examples/loom_switch/jigsaw/scripts/run_vm.sh regs | dmatest
DT_THREADS=8 DT_SIZE=1048576 examples/loom_switch/jigsaw/scripts/run_vm.sh dmatest   # several copies in flight
# the stock ptdma driver, only to show its race (C7): its own guest
(cd examples/loom_switch/jigsaw/vm && nix-shell -p xz cpio gzip --run "PTDMA_KO=stock ./mk_initrd.sh \$PWD/out/stock")
VMD=examples/loom_switch/jigsaw/vm/out/stock DT_THREADS=8 DT_SIZE=1048576 examples/loom_switch/jigsaw/scripts/run_vm.sh dmatest
```

The cards need Loom's driver for the hosts' kernel (`driver/k$(uname -r)/`, see `scripts/fpga/setup_loom_hosts.sh`).
If a card held an image with another BAR layout when the host booted, the driver's first probe can fail (QDMA
context command busy, 2026-12-03): warm-reboot the host with the f6m image on the card, then set up again.

## Interrupts

vfio-pci ignores config writes to the MSI-X capability and drops region writes into the MSI-X table, but lets the
table's BAR be mmapped (`VFIO_REGION_INFO_CAP_MSIX_MAPPABLE`). `--irq` enables MSI-X through `VFIO_DEVICE_SET_IRQS`
(an eventfd), then rewrites entry 0 through the mapping of BAR5 (PTDMA: one vector, table at 0): 0 the kernel's
entry (the eventfd counts), 1 entry -> a word in rose's memory (the word appears after the copy's data, no host
interrupt), 2 entry -> rose's uwin (the write reaches the switch), 3 entry -> the word, a waiter thread (spin or
MONITORX/MWAITX) signals an eventfd that is the KVM irqfd of a one-vCPU guest (real mode, x2APIC, 41 B of code) and
the guest's handler takes the interrupt, 4 the kernel's entry back. Measured 2026-12-03 (`20261203_1710_irq_rose`):
all pass. An MSI-X write (4 B) reaches amy through Loom only on images with masked writes (exord and later,
`../DESIGN.md` 25); the VM below uses that path.

## VM

An unmodified QEMU 10.2 on amy (`-device vfio-user-pci`) talks vfio-user to `loom_vfu`, which uses libvfio-user
(built outside the repo, see `sw/CMakeLists.txt`). Neither `loom_vfu` nor rose's agent is on the data path:

- config space: rose's snapshot of the device's (BAR addresses, INTx pin and interrupt enables cleared); QEMU places
  the BARs and emulates the MSI-X table, as for vfio-pci
- BARs: rose exports every memory BAR vfio can map (exports 1..n, in BAR order; the MSI-X table's BAR too) and amy
  gives each one of its windows 1..n, largest first at uwin offsets aligned to their size (`vm_proto.hpp`
  `bar_layout`); QEMU maps window k (an fd of Loom's driver at `MMAP_UWIN_AT` + its offset) as the guest's BAR and
  emulates the MSI-X table on top of its BAR, so the guest's accesses go through Loom without an exit. PTDMA: BAR2
  through window 1, BAR5 (the MSI-X table) through window 2. The BARs must fit amy's uwin (128 GiB on w38):
  `loom_vfu` refuses more and names the BAR to resize on rose first (sysfs `resourceN_resize`, not scripted)
- config space: rose's snapshot, kept in `loom_vfu`, except accesses inside a vendor-specific capability (an NVIDIA
  GPU's mailbox, DESIGN.md 11): forwarded to rose's agent, which does them on the device through vfio
- PCIe: `run_vm.sh` clears the device's 10-bit tag requester enable (DevCtl2 bit 12) before binding vfio-pci, as
  the U280 cannot complete 10-bit tags (DESIGN.md 8), and restores it after
- DMA: the guest's RAM is a hugetlbfs file `loom_vfu` creates and exports as q35 lays it out (`max-ram-below-4g=2G`:
  export 1 = guest physical [0, 2 GiB), export 3 = the rest, from guest physical 4 GiB); QEMU maps the same file
  (`memory-backend-file,share=on`); rose maps IOVA = guest physical address onto its windows 1 and 3 (any guest that
  fits its uwin: 128 GiB on w38; `RAM_MB=4096 run_vm.sh dmatest`). DESIGN.md section 7
- interrupts: the MSI-X entries point at amy's interrupt line (export 2); `loom_vfu` waits on it with MONITORX/MWAITX
  and writes the vector's eventfd, which QEMU gives it as the KVM irqfd

2026-12-03, image f6m (`20261203_173856_vm_regs`): the guest sees PTDMA (1022:1498) and reads its queue registers
through Loom with the values rose reads locally. The guest's stock driver writes its registers 4 B at a time and
MSI-X messages are 4 B, so `dmatest` needs masked writes: since exord it passes with 16 KiB and 1 MiB buffers (1,000
tests each, 0 failures); on c3 also with the driver's completion reads ordered behind the data (DESIGN.md 6).
Throughput varies by about 20% between runs: compare several runs, never single ones.

## GPU guest (2026-12-10)

One guest image for a GPU passed through (vfio-pci, e.g. steve's H200) and for a GPU on rose through Loom
(vfio-user-pci, amy): the hosts' kernel (6.18.63, the bzImage `run_vm.sh` boots), an initramfs that mounts the root
disk, and a root disk = the official `vllm/vllm-openai:v0.30.0` image's file system + NVIDIA's driver 595.71.05
(userspace from NVIDIA's installer, GSP firmware, the open kernel modules built for 6.18.63) + `vm/gpu_guest/` (the
init and the tests: CUDA probe, vLLM offline, a vLLM server with chat, streaming, JSON output and a benchmark) +
the Qwen2.5 0.5B and 7B models. The guest picks its test from `jig=` and powers off.

```
# build on a host with docker, that image and the 6.18.63 NVIDIA modules (steve); the sources via the shared home
cp -r examples/loom_switch/jigsaw/vm/{mk_gpu_guest.sh,gpu_guest} examples/loom_switch/jigsaw/scripts/run_gpu_guest.sh ~/loom-experiments/gpu-guest-src/
ssh steve.dos.cit.tum.de bash ~/loom-experiments/gpu-guest-src/mk_gpu_guest.sh /tmp/hvub-gpu-guest /tmp/hvub-hf
# run on that host: no GPU (check), or a GPU bound to vfio-pci (GPU_BDF), TRACE=1 logs the guest's config writes
ssh steve.dos.cit.tum.de RAM_GB=16 bash ~/loom-experiments/gpu-guest-src/run_gpu_guest.sh check
# with the GPU passed through: nobody may use it (bind refuses otherwise); 2:16 = BAR2 64 GiB (fits amy's uwin)
cp examples/loom_switch/jigsaw/scripts/gpu_vfio.sh ~/loom-experiments/gpu-guest-src/
ssh steve.dos.cit.tum.de bash ~/loom-experiments/gpu-guest-src/gpu_vfio.sh bind 0000:15:00.0 2:16
ssh steve.dos.cit.tum.de sudo GPU_BDF=0000:15:00.0 RAM_GB=48 bash ~/loom-experiments/gpu-guest-src/run_gpu_guest.sh all
ssh steve.dos.cit.tum.de bash ~/loom-experiments/gpu-guest-src/gpu_vfio.sh restore 0000:15:00.0 2:18
# through Loom: copy the new image once to its master copy on clara (sparse, ~27 GB; md5s for run_vm.sh); run_vm.sh's
# GPU modes copy it on to amy's /scratch/harshanavkis/hvub-gpu-guest when amy has none or another (amy's /tmp is
# cleaned at boot)
ssh -n steve.dos.cit.tum.de "tar -C /tmp -cSf - hvub-gpu-guest" | tar -C /scratch/harshanavkis -xSf - && (cd /scratch/harshanavkis/hvub-gpu-guest && md5sum root.img initrd.cpio.gz > root.img.md5)
LOOM_HOG="off (no hosthog for dev runs)" examples/loom_switch/jigsaw/scripts/run_vm.sh check   # hello | offline | serve | all; BDF = the device on rose
```
`vm/gpu_guest/tools/`: the config mailbox and BAR0 mirror tests of DESIGN.md 11 (run as root on the GPU's host).

2026-12-10 on steve: without a GPU it boots (initramfs -> root disk -> `/jig/init`) and imports torch 2.13.0+cu130 and
vLLM 0.30.0; with the H200 passed through (`GPU_BDF=0000:15:00.0`, QEMU as root for `/dev/vfio`) every test passes,
with BAR2 at 256 GiB and at 64 GiB (DESIGN.md 11). On amy through Loom, PTDMA standing in for the GPU: a 48 GiB guest
boots and imports both, its RAM where Loom's layout puts it (DESIGN.md 12).

## Build (on clara)

`examples/loom_switch/build_sw.sh` builds all of it for the hosts' kernel (6.18.63, its gcc 15.3): Loom's tools, the
programs here (`sw/build`; libvfio-user outside the repo), the PTDMA modules, the guest initramfs (`vm/out`) and, if
missing, Loom's driver (`driver/k6.18.63/`).
