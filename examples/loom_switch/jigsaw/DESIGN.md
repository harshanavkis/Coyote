# Jigsaw on Loom: design

Goal: a PCIe device on one host (rose) is driven from another host (amy, later a VM on amy) through Loom windows,
with the same driver that drives the device locally. First device: an AMD PTDMA engine. End goal: a GPU with its
vendor driver. Measurements below are from the bare-metal prototype (README.md), runs of 2026-11-17 and 2026-12-03
in `~/loom-experiments/jigsaw/`.

## 1. The problem: a remote device needs PCIe semantics, Loom implements push-memory semantics

Loom moves data with stores into a window: a producer pushes into a peer's memory, and the consumer reads its own
memory. This model fits collectives and bulk transfers. A driver that reaches a device through Loom expects
something else: the transaction semantics of PCIe. The prototype shows six places where the two models differ.

**C1. Access size.** PCIe carries writes of single bytes to whole lines, with byte enables, and drivers write 32-bit
registers. Loom forwards whole 64 B lines and aligned 8 B words, and drops an 8 B word that is only partly written
(`loom_ingress`, `cnt_store_drop`). The prototype works only because its driver writes registers as aligned 8 B
pairs. The device's own small writes (MSI messages, 4 B status words, the first and last bytes of an unaligned DMA)
are lost.

**C2. Read side effects.** PCIe performs a read of a non-prefetchable BAR exactly once and at its exact size,
because a register may change state when it is read. Loom rounds every read up to whole 64 B lines and reads ahead
in pages. Both read bytes that nobody asked for, which is harmless for memory and wrong for registers. (Merging
consecutive reads into one request is harmless: every byte is still read once.) Read-ahead also assumes that nobody
writes the window, so any write cancels it: a device that reads and writes at the same time reads at 1.04 GB/s, a
device that only reads at 9.05 GB/s (1 MiB copies, measured).

**C3. Ordering.** PCIe forbids a read completion to pass the device's earlier posted writes. Drivers rely on this
rule when they read a completion register and then use the data. Loom keeps writes in order, but lets the answer to
a read overtake writes. In 1 MiB device-to-host copies the driver read the completion register before the data had
landed in 7, 14 and 2 of 1,000 copies (three runs, measured). A completion flag written by the device after its data
never overtook the data (0 of 1,000), because writes stay in order.

**C4. Read-after-write.** PCIe forbids a read to pass an earlier write of the same requester. Loom can send a read
ahead of a write that it has accepted but not yet forwarded, at both switches (`loom_switch/DESIGN.md` section 6).
The prototype saw no stale value in 10,000 write-then-read pairs, but nothing guarantees it.

**C5. Interrupts.** An MSI or MSI-X interrupt is a 4 B posted write, ordered behind the device's data. Loom drops it
(C1) and has no path that turns it into an interrupt on the driver's host.

**C6. Address space.** A device's BARs and the memory it may write into must fit Loom's window space, 128 MiB per
host today. The VRAM aperture of a GPU alone is 256 MiB or more.

Each difference is a rule of PCIe that push-memory semantics leave out. Fixing them one module at a time produces a
set of special cases. The design below adds the missing rules once, as a transaction layer. Section 6 gives each
difference's status on hardware.

## 2. Constraints from the RoCE stack

- **Whole 64 B beats on the wire.** Coyote's RoCE stack was never exercised with payloads below 64 B
  (`examples/loom/HW-DESIGN.md`, gate G5: `lenToKeep` is 6 bits wide, `append_payload` carries a TODO on alignment).
  Loom therefore sends small writes inside 64 B messages, never as short RDMA writes.
- **The ICRC history.** `icrc.sv` dropped the packet after any packet whose length was a multiple of 64 B, which a
  single 8 B write produced (fixed 2026-10-25), and stalled its input after partial last beats (fixed 2026-10-28).
  The fixed `icrc.sv` was checked against the reference for every 4-byte-multiple packet length from 20 B to 4,200 B,
  with and without gaps. Every new message shape must lie in that range and must be added to the two-node RoCE
  testbench.
- **No recovery from loss.** A lost packet still wedges the stack (the HLS receive path waits for a record that is
  never written after a NAK). The design must not depend on retransmission.

## 3. Design: a transaction layer with PCIe's rules

Scope: every window. The rules only add what PCIe requires, so traffic of whole lines (bulk push, the collectives
path) keeps today's packets, read-ahead and performance; only partial lines, read sizes and ordering points change.
Interrupts need nothing of their own (rule 5).

1. **Exact bytes, one rule for every window.**
   - Writes: the bytes written, and only those, in order. Consecutive full lines are gathered into packets of up to
     4 KiB, as today. The gatherer already stops at anything that does not continue the packet, so a register
     write, an MSI message or the partial first and last line of an unaligned DMA is never merged. Nothing needs a
     separate rule for registers.
   - Reads: a get fetches exactly the bytes asked for, not whole lines. Consecutive reads may still share one get.

   On the wire both keep today's two shapes, told apart by the export index in the RETH, as today: a real export
   index is a packet of whole lines to land there; a reserved index is a message for the switch. A write that
   covers only part of a line becomes a message whose header beat carries the target reference and a 64-bit byte
   mask, followed by the line (two beats). This generalizes today's 8 B inline store. The get request carries a
   byte range instead of a number of lines, and its answer carries the requested bytes in whole beats.
2. **One order per direction.** Each switch has one transmit sequencer. It numbers every outgoing transaction in the
   order in which the switch received it from PCIe: a write's address, a read's request, the device's read data.
   One queue pair per pair of switches keeps this order on the wire. The sequencer replaces the alternating arbiter
   on `sq_wr` and the exceptions to the queue order in `loom_ingress`.
3. **One executor per switch, with PCIe's ordering rules.** The receiving switch performs transactions in sequence
   order. Posted writes are issued at once and pipelined. A read request and the answer to a read are released only
   after every earlier posted write has been performed, that is, after the shell has reported the host write
   complete. A bulk write asks for no completion only when the next packet is already announced and is another bulk
   write; otherwise it asks for one. So the write before every read request or answer reports when it is complete,
   and the executor waits for that report; no extra write is needed. This one rule covers C3 and C4 at both
   switches. An interrupt is a posted write (rule 5) and is not held.
4. **Read-ahead is set per switch, by the switch's role.** Fetching pages before anyone reads them is the only thing a
   register BAR forbids that rule 1 still allows. The switch has one bit for it (`RD_CTL[8]`), and the roles decide
   it. The driver's switch runs with read-ahead off: there the CPU reads registers and small structures. The device's
   switch runs with it on: there the reads are the device's DMA reads of the driver's memory, large and sequential.
   A GPU fits the same split: its bulk transfers are DMA by its copy engines, and VRAM to host memory is a push. The
   exception is a CPU reading VRAM through a BAR, which is rare and slow even locally. Open: read-ahead is safe only
   if a reader learns of new data through Loom (a doorbell or flag landing at the device's switch drops its
   prefetched pages). A device that polls host memory for entries the CPU writes, without a doorbell, could read a
   stale prefetched page (inference, untested).
5. **Interrupts are posted writes; software turns them into interrupts.** An MSI-X message is a 4 B write to the
   address in the device's MSI-X table. Setup points each real entry at an interrupt word in the driver's memory,
   reached through the device host's window, so the switches see the message as one more device write: a masked
   write (rule 1) in the device's order (rules 2 and 3) that lands after the data. Nothing in the switch is specific
   to interrupts. On the driver's host a thread waits on the words and signals each vector's eventfd, which for a VM
   is a KVM irqfd; QEMU keeps the guest's own MSI-X table and routes, as it does for vfio-pci. On the device's host,
   vfio-pci ignores config writes to the MSI-X capability and drops region writes into the table, but lets the
   table's BAR be mmapped: setup enables MSI-X through `VFIO_DEVICE_SET_IRQS`, then rewrites the entries. Checked on
   PTDMA (rose, 2026-12-03, `remote_ptdma --irq`; the word in rose's memory, because the old image drops 4 B writes):
   1,000 of 1,000 messages per size reached the word after the data, the host's own interrupt never fired, the
   message woke a thread waiting in MONITORX/MWAITX, and word to a one-vCPU KVM guest's handler took 6.0 us (p50,
   including the test guest's exit to the host). If the thread's latency or its core matter, the driver's switch
   could raise a host interrupt itself (Coyote's notify path); not built.

## 4. Questions U1-U5 (asked 2026-12-03, answered on hardware 2026-12-04)

Each question as asked, then its answer. Switch-side records: `loom_switch/DESIGN.md` sections 25-29.

- **U1, byte-granular host DMA.** The shell passes byte lengths: `qdma_wr_wrapper` derives the empty-byte count of
  the last beat from `tkeep`, and `qdma_rd_wrapper` derives `tkeep` from it. Lengths below 8 B and addresses that are
  not 8 B-aligned had not been tried.
  **Answer: they work.** With masked writes (image exord and later), every CPU store of 1, 2, 4 and 8 B at every
  offset lands exactly on the far host (regress.sh step B, 256 of 256 exact).
- **U2, meaning of "done".** The shell reports a host write or read complete when the QDMA's status output
  (`c2h_sts`, `h2c_sts`) is valid. The executor (3.3) relies on it meaning that the write's PCIe packets are out.
  **Answer: it did not mean that, and this was the cause of C3.** PG302 (v3.0, Table 48) defines `axis_c2h_status`
  per packet as accepted (not dropped); the data can still be inside the QDMA's C2H engine. The U280 static now
  reports a host write done on `axis_c2h_dmawr_cmp` (Table 49: the packet's last write request has completed)
  (`loom_switch/DESIGN.md` 29, image loom-switch-c3).
- **U3, relaxed ordering.** Loom's driver enables relaxed ordering on the U280 (`pci_qdma.c`, `pci_xdma.c`); the QDMA
  configuration sets no packet attributes. If the QDMA marks writes or completions as relaxed, the root complex may
  reorder them.
  **Answer: not a cause of C3.** With relaxed ordering on or off at either U280 the head register overtook the data
  equally often (exord); C3 was closed without changing it.
- **U4, order inside the U280.** The device's writes enter the U280 through the AXI bridge, its read data through the
  H2C engine. Whether the IP keeps them in PCIe order was unknown.
  **Answer: no reordering seen at the device's U280.** Holding rose's answer until its bus had been quiet for 64 or
  1,024 cycles (`ORD_CTL`) did not help (13 and 12 of 30,000 copies early, 28 without); holding amy's answer after
  its earlier writes completed did. With the U2 fix and `ORD_CTL` 0, 0 of 30,000. Measured, not guaranteed by PG302.
- **U5, the size of a load.** The switch learns a read's bytes from the AXI read the bridge presents: araddr, arsize
  and arlen.
  **Answer: a hardware limit.** A CPU load of 1-4 B reaches the switch as a read to the end of its line (measured);
  the bridge's read user bits carry no byte enables (PG302). So a read that enters through the bridge is known only
  from its first byte to the end of its last beat, and the get fetches exactly that (3.1). A narrow load therefore
  still reads the rest of its line. This matters only for a register with read side effects that shares a 64 B line
  with the register read.

## 5. Verification

- **Simulation:** `loom_switch/hw/tb` (`tb_loom_switch_top`: one switch, the far side by loopback; `tb_loom_ingress`)
  for the rules: the problems reproduced first (T40-T47 failed on the build before), then every message shape and byte
  mask, exact reads, a device write burst followed by a read (the answer must not overtake the burst), a write followed
  by a read of the same register, both under load (T48-T55). The two-node RoCE testbench (`09_perf_rdma/hw/tb/roce2`)
  for the new message shapes through the stack.
- **Hardware (amy and rose):** r0 to r4 unchanged; `ptdma_q` with plain 4 B register writes (`pair8=0`) driven
  remotely; status ahead of data 0 in ten runs of 1,000 copies of 1 MiB; unaligned PTDMA copies; `remote_ptdma --irq`
  with the MSI-X entry pointed through rose's window (the message lands in amy's interrupt word after the data); the
  full `regress.sh` regression for the new bitstream. All of it runs as one script, `../test_image.sh`; a register or
  flag seen before its data makes it report ORDER FAIL.

## 6. Status (2026-12-05, image loom-switch-c3)

Measured on amy and rose (`~/loom-experiments/test_image/20261205_0231_loom-switch-c3`) unless stated otherwise.

| | Status | Evidence |
|---|---|---|
| C1 access size | closed | masked writes (`loom_switch/DESIGN.md` 25): every store of 1-8 B at every offset lands exactly; the stock driver's 4 B register writes work (`remote_ptdma --w32`, VM `dmatest`) |
| C2 read side effects | closed for the switch, a limit remains | reads carry byte ranges (25); read-ahead is off at the driver's switch (rule 4); a narrow CPU load still reads to the end of its line (U5) |
| C3 ordering | closed | the write before an answer completes only once the QDMA has written it (U2, `loom_switch/DESIGN.md` 29): polled head ahead of data 0 of 30,000 copies of 1 MiB (28 of 30,000 on the image before) |
| C4 read-after-write | closed | rule 3 at both switches (26): 0 of 10,000 write-then-read pairs saw the old value |
| C5 interrupts | closed | MSI-X through Loom as a masked write (rule 5): a VM's stock `ptdma` driver passes `dmatest` with 16 KiB and 1 MiB buffers, 1,000 tests each, 0 failures |
| C6 address space | closed | image loom-switch-w38: 128 GiB of window per host (the upper half of a 256 GiB BAR4, `loom_switch/DESIGN.md` 30); VMs of 4 GiB and 16 GiB run with RAM above 4 GiB (section 7) |
| C7 completion before data, copies in flight | open, in the stock driver, not Loom | section 7: the stock `ptdma` driver completes a copy twice, natively on rose too; `vm/ptdma-status-lock.patch` removes one race (0 of 328,000 copies of 1 MiB in the VM, 0 of 280,000 natively) but not all: natively with 16 KiB copies it still failed and crashed rose |

## 7. Large guests (2026-12-09, image loom-switch-w38)

Address plan (`sw/src/vm_proto.hpp`): QEMU runs q35 with `max-ram-below-4g=2G`, so a guest of R bytes has its RAM at
guest physical [0, min(R, 2 GiB)) and, above that, from 4 GiB; the hugetlbfs file holds both parts back to back.
amy exports the two parts separately (exports 1 and 3); rose maps IOVA = guest physical address = uwin offset for
the two parts and for the interrupt window, which sits in the gap at 0xF000_0000 (windows 1, 3 and 2). rose's agent
refuses a guest whose span does not fit its uwin (128 GiB on w38). `loom_vfu` checks every RAM region QEMU registers
for DMA against this layout: a cookie written through its own mapping of the file at the planned offset must read
back through QEMU's mapping of the region.

Measured (`scripts/run_vm.sh dmatest`, RAM_MB, DT_THREADS; 1 MiB buffers, 1,000 copies per thread):

| Guest | Threads | Layout check | Copies failed |
|---|---|---|---|
| 120 MiB | 1 | ok | 0 of 1,000 |
| 4 GiB (2 GiB low, 2 GiB from 4 GiB) | 8 | 14 regions ok | 3 of 8,000 |
| 16 GiB (14 GiB from 4 GiB) | 16 | 14 regions ok | 1 of 16,000 |
| 120 MiB | 8 | ok | 8 of 88,000 (11 runs, relaxed ordering on); 1 of 88,000 (11 runs, off at both U280s) |
| 120 MiB, stock vs patched `ptdma` | 8 | ok | stock 3 of 86,000 and one guest panic (11 runs); patched 0 of 88,000 (11 runs, interleaved) and 0 of 240,000 (30 runs) |

Guests over 1 GiB exceed the reach of Coyote's huge-page TLB (2^9 entries of 2 MiB): amy's driver handles TLB page
faults during these runs. They are not the cause of the failures (a 120 MiB guest, which fits the TLB, fails too).

**C7, open: races in the stock ptdma driver, not Loom.** Every failure was a copy that dmatest saw complete
before all its data had landed ("not copied", or "was copied" when the previous copy's data landed late), and only
with several dmatest threads. The same dmatest natively on rose, without Loom (rose's stock `ptdma` on e9:00.2, 8
threads, 1 MiB, 1,000 copies each; `~/loom-experiments/jigsaw/20261209_223147_c7_native_rose`), failed 8 of 8,000
copies in its first run, each copy missing entirely, with IOMMU page faults on the copies' already unmapped buffers;
rose went down in the second run. Cause (Linux 6.18.63 `drivers/dma/amd/ptdma`, the same in mainline): the driver
gives PTDMA one descriptor at a time, and `pt_check_status_trans()` completes the command in `pt->tdata.cmd` when it
finds the queue's interrupt status set, then starts the next one. The IRQ handler and `pt_tx_status()` both call it
without a lock, and dmatest calls `pt_tx_status()` after every copy. When two callers read the status before either
acknowledges it, the second completes the command the first has just started: its callback runs before PTDMA has
copied anything, and the descriptor is later completed twice (one stock guest: `list_del corruption` in
`pt_cmd_callback` from the IRQ handler, kernel panic). `vm/ptdma-status-lock.patch` reads and acknowledges the status
and takes its command under a lock (`vm/mk_ptdma_fix.sh`). The guest carries the patched driver by default since 2026-12-16 (owner): that
day the stock one failed 1 of 8,000 copies in the regression of a good image, the patched one 0 of 80,000 after it
(`PTDMA_KO=stock vm/mk_initrd.sh <dir>`, `VMD=<dir> run_vm.sh` for the stock one).

Natively on rose (`~/loom-experiments/jigsaw/c7_native.sh`, `PTDMA_KO`; crash logs from rose's ERST pstore in
`~/loom-experiments/jigsaw/c7_pstore`): the stock driver's crash (2026-12-09 22:32) was the same `list_del corruption`
in `pt_cmd_callback` from the IRQ handler. The patched driver passed 8 threads x 1,000 copies of 1 MiB (25 runs,
200,000 copies) and 16 threads (5 runs, 80,000 copies) with 0 failures and no IOMMU faults, but with 8 threads x
10,000 copies of 16 KiB one copy failed ("was copied") at its 6,560th test and the same `list_del` panic followed
(23:41:52, rose rebooted). So the patch removes one race but another path still completes a descriptor twice; short
copies expose it. Not found yet; never run the driver natively with several threads until it is (it crashes rose).

## 8. Wishlist (later)

- **10-bit tags on the V80 (owner 2026-12-10).** A PCIe read carries a tag that its completions echo; 10-bit tags let a
  device keep up to 768 reads in flight instead of 256. An H200 NVL (steve, 2026-12-09) has its 10-bit tag
  requester enabled, because its root port completes 10-bit tags. Through Loom its reads of host memory would target
  the U280's window, and the U280 cannot complete 10-bit tags: its PCIe hard block (Vivado `pcie4_uscale_plus` v1.3
  under QDMA 5.0) offers 8-bit ("extended") tags only. So a GPU on rose runs with 10-bit tags off, which still keeps
  256 reads of 4 KiB (1 MiB) in flight, more than a Gen3 x16 link needs. Wish: a Versal switch card (V80) that
  completes 10-bit tags (PCIe 4.0 requires 10-bit tag completer support from functions at 16 GT/s and above; not yet
  checked on the V80's PCIe configuration), for links that 8-bit tags cannot fill.
  Measured on steve (2026-12-10, `~/loom-experiments/gpu-vllm/20261210_071854_tag10`, `tag10_steve.sh`): with the
  H200's 10-bit tags off (DevCtl2 bit 12) the stock stack behaves the same (CUDA tests, vLLM offline, a vLLM server's
  chat, streaming and JSON output, a 100-request benchmark: all pass, 0 Xid) and as fast (pinned host-to-GPU copies
  55.1 vs 55.5 GB/s, benchmark 1,959 vs 1,997 output tokens/s, single runs); the driver leaves the bit off.
  When it matters: at Loom's ~7.5 us read round trip, 200 Gb/s needs 46 reads of 4 KiB in flight but 732 of 256 B,
  and AMD root complexes split peer-to-peer reads into 256 B pieces (`../DESIGN.md` 3, 4, 17). So past ~70 Gb/s of
  reads through an AMD host, 8-bit tags (256 x 256 B) are the limit; today the U280 bridge's 32 open reads (~1 GB/s)
  limit first.

## 9. A GPU's reads through Loom (simulation, 2026-12-10)

A GPU reads host memory with requests of up to 4 KiB (H200: MaxReadReq 4096). Behind a U280 on amy or rose they do
not arrive as 4 KiB: AMD root complexes split peer-to-peer reads into 256 B pieces (`../DESIGN.md` 3), at most 32
open at the U280's bridge (`../DESIGN.md` 5). Whole 4 KiB bursts, which a PCIe switch below the root complex would
deliver, are covered by T32 and T33 (`hw/tb/tb_loom_switch_top.sv`). A GPU keeps several requests open, so the pieces
of different requests may arrive interleaved. T61 copies 64 KiB as 16 requests (256 pieces) through window 7 over
T58's timed wire, the pieces of 1, 2, 4 or 8 open requests round-robin:

| Pieces | Read-ahead off | Read-ahead on |
|---|---|---|
| one request at a time (one stream) | 1.02 GB/s (20 gets) | 4.88 GB/s (240 of 256 reads from read-ahead) |
| 2, 4 or 8 requests interleaved | 1.19-1.20 GB/s (256 gets) | 1.19-1.20 GB/s (no stream starts) |

Every byte is right in every case. Read-ahead follows one stream and a get is shared only by consecutive reads, so
interleaved pieces get neither: a GPU's host-to-GPU copies through Loom would run at ~4.9 GB/s if rose's root complex
delivers each request's pieces in order and ~1.2 GB/s if it interleaves them. Which one it does is measured with the
GPU in rose (RD counters 199 reads from read-ahead, 201 streams started, 202 dropped by a read). Interleaving costs
speed only, never bytes (each read that does not continue the last gets its own get). Owner 2026-12-10: no read-ahead
for several streams; if a GPU needs faster reads, a PCIe switch below the GPU and the U280 delivers whole 4 KiB
requests (32 open x 4 KiB / 7.5 us = ~17 GB/s, past the U280's link, without read-ahead). Mutation check: reads joining any open get of the
window (MA) fail T61's bytes; reads starting streams without continuing the last read (MB) fail its rule that
read-ahead is never slower than without it (0.89-1.06 GB/s, up to 350 gets).

## 10. Devices with several BARs (2026-12-10)

A GPU has several memory BARs (H200 NVL: BAR0 16 MiB of registers, BAR2 up to 256 GiB of memory, BAR4 32 MiB) and its
MSI-X table inside one of them. rose now exports every memory BAR vfio can map and amy maps each through its own window
(README, VM; `vm_proto.hpp` `bar_layout`); `run_vm.sh` turns the device's 10-bit tags off (section 8). PTDMA runs this
way, BAR2 through window 1 and BAR5 (its MSI-X table) through window 2 (`~/loom-experiments/jigsaw/20261210_0835*`,
`_0836*`, `_0837*`): `regs` reads the queue registers and, through window 2, the table entry rose wrote; `dmatest`
passes with the stock guest (1 thread, 1,000 copies of 1 MiB) and the patched one (8 threads, 8,000 copies; a 4 GiB
guest the same), every interrupt forwarded and no BAR access through the socket: QEMU emulates the MSI-X table on top
of its exported BAR, and the guest never overwrites rose's entries. Not done: the guest's config writes stay in
`loom_vfu` (none reaches the device), a BAR larger than amy's uwin is refused (resizing it on rose is not scripted).

## 11. The GPU guest on an H200, passed through (steve, 2026-12-10)

The GPU guest (README, GPU guest) ran on steve with the H200 passed through (vfio-pci, the machine `run_vm.sh` gives
the Loom guest): the CUDA probe passes (pinned copies 55.5 / 57.2 GB/s, as on the host), vLLM offline 12,925
tokens/s, a vLLM server answers chat, streaming and JSON requests, its benchmark 100 of 100 at 1,945 output
tokens/s (1,997 on the host), 0 Xid. With BAR2 resized to 64 GiB on the host (sysfs `resource2_resize` 16) the same
(1,928 tokens/s; BAR1 64 GiB): the H200's BARs then fit amy's 128 GiB uwin.

Config space: on the host, CUDA and vLLM make no config write at all (kprobes on `pci_bus_write_config_*`, 0 writes,
12 reads of link registers). In the guest the driver writes Command, MSI-X control, Device Control, the cache line /
latency word and the ROM BAR at load and at each of 13 re-initializations (persistence off), values the device
already holds, and uses a vendor-specific mailbox (capability at 0x9c): enable 0xac, data 0xa4, command 0xa0 (bit
31 busy, polled), result 0xa8. It reads the GPU's UUID that way at load. The mailbox answers through real config
space (`vm/gpu_guest/tools/cfg_mailbox_test.py`: the same UUID) but not through BAR0's config mirror
(GH100: BAR0 + 0x92000; reads match config space, mailbox writes have no effect). So `loom_vfu` must forward config
accesses to 0x9c-0xaf, writes and reads, to rose's agent (vfio's config region); every other config access can stay
in `loom_vfu`. Done since: `loom_vfu` forwards every access that lies inside a vendor-specific capability (ID 0x09 or
extended 0x000b, `vm_proto.hpp` `vendor_range`; the H200: 0x9c-0xaf and 0x2a4-0x2b7) over the setup connection, rose's
agent does it through vfio's config region and refuses any other offset. PTDMA (0x48-0x4f, 0x100-0x10f): the guest
reads rose's bytes, 15 reads forwarded and counted at both ends, `dmatest` unchanged (2026-12-10 10:53); writes go the
same way but only the GPU will issue them.

## 12. The GPU guest through Loom, PTDMA standing in (amy, 2026-12-10)

`run_vm.sh check | hello | offline | serve | all` boots the GPU guest (README, GPU guest) on amy with rose's device
through Loom: run_gpu_guest.sh's machine (host-phys-bits), 48 GiB of RAM and 16 CPUs by default, the root disk from
amy's `/scratch/harshanavkis/hvub-gpu-guest` (until 2026-12-11 `/tmp/hvub-gpu-guest`, which amy's reboot emptied;
copied from the master copy on clara's `/scratch/harshanavkis/hvub-gpu-guest` when missing, md5 checked). With PTDMA as the device
(`~/loom-experiments/jigsaw/20261210_113350_vm_check`) the guest boots from its root disk, finds no NVIDIA GPU,
imports torch 2.13.0+cu130 and vLLM 0.30.0 and powers off, 40 s in all; loom_vfu checks 14 RAM regions against the
layout, rose serves 10 forwarded config reads. A 48 GiB guest with the PTDMA initramfs passes `dmatest` (1,000
copies of 1 MiB, 0 failed, 1,000 interrupts forwarded, no IOMMU faults; `20261210_114027_vm_dmatest`).

The first run used run_gpu_guest.sh's 1 TiB 64-bit PCI hole, and the guest's RAM above 2 GiB sat at guest physical
1 TiB instead of 4 GiB (`20261210_112752_vm_check`): on an AMD host QEMU 10.2 moves it past the HyperTransport hole
(1012 GiB to 1 TiB) when RAM plus the 64-bit hole would reach that hole. rose maps no IOVA there, so a device's DMA
into that RAM would have faulted; loom_vfu had reported the region as "not RAM". Now `run_vm.sh` gives the GPU guest
a 256 GiB hole (`HOLE64`; every BAR amy's 128 GiB uwin can carry fits), and loom_vfu recognizes guest RAM by the
file behind a region (`/proc/self/maps`): RAM at an address the layout does not plan, or RAM above 2 GiB never seen
at 4 GiB, counts as a MISMATCH and fails the run (`HOLE64=1T`: 2 MISMATCH, `20261210_113259_vm_check`).
