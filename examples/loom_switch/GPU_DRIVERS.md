# GPU drivers and Loom's read ordering (2026-12-04, results updated 2026-12-05)

## Question

PCIe requires that the answer to a read of a device (a register, or the device's own memory through a BAR) does not
overtake that device's earlier DMA writes into host memory. Loom met this rule on hardware only from image
loom-switch-c3 (2026-12-05) on (see below). Do GPU drivers depend on it?

## What was measured

Image `loom-switch-exord` (exact bytes and one transmit order, DESIGN.md 25-26), PTDMA on rose driven
from amy through Loom, 1 MiB device-to-host copies:

- Completion learned by **reading a device register** (PTDMA's head register, polled through Loom): in 1-10 of every
  1,000 copies the register said "done" before all the data had landed. The data always arrived shortly after; none
  was lost or wrong. Relaxed ordering on or off at either U280 makes no difference.
- Completion learned from **memory the device writes**: a flag PTDMA writes after each copy was never early (0 of
  3,000); a guest's stock `ptdma` driver, woken by MSI-X through Loom, passed `dmatest` with 1 MiB buffers (1,000
  tests, 0 failures). Writes, MSI-X included, stay in order end to end.

So only one pattern was exposed: a read answered by the device, taken as proof that the device's earlier DMA writes
to host memory have landed.

The cause was amy's card (jigsaw/DESIGN.md U2): its shell reported a host write complete when the QDMA had accepted
it, so the switch let the register's answer go before the data was written. `ORD_CTL` (DESIGN.md 27) showed this,
and the image loom-switch-c3 fixes it (DESIGN.md 29): the polled head register was ahead of the data in 0 of 30,000
copies of 1 MiB (28 of 30,000 on the image before). From c3 on, Loom provides the ordering that every path in the
table below relies on; the last column records which paths depended on the fix.

## Method

The paths by which each driver learns that GPU work, an interrupt or a firmware command is done, read in source:

- amdgpu and nouveau: Linux 6.11 (`drivers/gpu/drm/amd`, `drivers/gpu/drm/nouveau`)
- NVIDIA open GPU kernel modules, release 620.85.02 (github.com/NVIDIA/open-gpu-kernel-modules), `kernel-open/nvidia-uvm`
  and `src/nvidia`

Nothing here has run on a GPU through Loom.

## The usual case

The GPU writes a fence or semaphore value into host memory after its work, a posted write behind the work's data.
The driver either polls that word or sleeps until an interrupt and then reads it. On amdgpu the interrupt itself also
goes through memory: the GPU writes an entry into an interrupt ring in host memory and the ring's write pointer to a
write-back word, then sends the MSI. Both arrive in order over Loom today.

## Findings

| Driver | Path | How the driver learns | Exposed before c3? |
|---|---|---|---|
| amdgpu | job fences | `amdgpu_fence_read`: a write-back word in host memory | no |
| amdgpu | interrupt ring | `ih_v6_0_get_wptr`: the write pointer's write-back word in host memory | no |
| amdgpu | interrupt ring overflow | same function: reads the register `IH_RB_WPTR`, then ring entries in host memory | **yes** (rare path) |
| amdgpu | PSP (security processor) commands | `psp_cmd_submit_buf`: polls a fence word the PSP writes after the response (VRAM or host memory) | no |
| amdgpu | SMU (power management) tables | `smu_cmn_update_table`: response register, then the table copied from a buffer in VRAM on discrete GPUs (metrics tables are `AMDGPU_GEM_DOMAIN_VRAM`), i.e. read from the GPU's own memory | no (it would be if the table were in host memory) |
| NVIDIA | work tracking (UVM) | semaphores in a host-memory pool (`UVM_APERTURE_SYS`); with Confidential Computing the CPU reads encrypted copies in host memory | no |
| NVIDIA | page-fault buffer (UVM) | PUT read from a register, but each entry is checked by its valid bit before use ("entries can be written out of order") | no, by design |
| NVIDIA | GSP firmware messages | queues and their pointers in host memory (`message_queue_cpu.c`, `ADDR_SYSMEM`) | no |
| NVIDIA | sysmembar flush | the other direction: CPU writes into the GPU, then a register read; needs reads not to pass the same CPU's writes (C4), which DESIGN.md 26 covers (0 stale reads of 10,000 on hardware) | no |
| nouveau | job fences | fence buffer in VRAM whenever the GPU has VRAM (`nv84_fence_create`: "Use VRAM if there is any"), read through BAR1 (`nv84_fence_read`, `nouveau_bo_rd32`) | **yes** |

## Conclusions

- amdgpu and NVIDIA's driver learn about finished work, interrupts and firmware commands mostly from memory the GPU
  writes, which arrives in order over Loom. Their normal paths should already be correct (from source, not measured).
- The read-ordering fix (c3) was needed for nouveau's VRAM fences, amdgpu's interrupt-ring overflow path, drivers that
  poll status registers for DMA completion (as the PTDMA tests do), and for the "unmodified driver" claim: PCIe
  guarantees the rule and any driver may rely on it. With c3 these paths should be correct too (PTDMA's polled head
  measured; the GPU paths from source, not measured).

## Limits

- A targeted reading of completion paths, not an audit. In amdgpu, SDMA and other IP blocks were not reviewed.
- NVIDIA's resource manager polls registers in many places that were not reviewed. On Turing and newer GPUs most of it
  runs in the GSP firmware on the GPU, which is not in the source. Its own register accesses stay inside the GPU and
  do not cross Loom; what crosses is its interface to the host, the message queues above.
- No GPU has been tested through Loom.
