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
set of special cases. The design below adds the missing rules once, as a transaction layer.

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
path) keeps today's packets, read-ahead and performance; only partial lines, read sizes, ordering points and
interrupts change.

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
   order. Posted writes are issued at once and pipelined. A read request, the answer to a read and an interrupt are
   released only after every earlier posted write has been performed, that is, after the shell has reported the host
   write complete. A bulk write asks for no completion only when the next packet is already announced and is another
   bulk write; otherwise it asks for one. So the write before every read request, answer or interrupt reports when it
   is complete, and the executor waits for that report; no extra write is needed. This one rule covers C3 and C4 at
   both switches.
4. **Read-ahead is the one per-window switch.** Fetching pages before anyone reads them is the only thing a register
   BAR forbids that rule 1 still allows. It is enabled per window (today one bit for the whole switch, `RD_CTL[8]`)
   and set from the BAR's prefetchable bit in the device's configuration space when the binding is set up: on for
   memory and prefetchable BARs, off for register BARs.
5. **Interrupts are posted writes.** An MSI-X message is a masked write in the same order as the device's data, so
   it arrives after the data. The driver host's switch turns it into an eventfd signal (irqfd for a VM).

## 4. Open questions (2026-12-03)

- **U1, byte-granular host DMA.** The shell passes byte lengths: `qdma_wr_wrapper` derives the empty-byte count of
  the last beat from `tkeep`, and `qdma_rd_wrapper` derives `tkeep` from it. On hardware, 8 B writes to 8 B-aligned
  addresses work (every inline store). Lengths below 8 B and addresses that are not 8 B-aligned have not been tried,
  and the QDMA's behaviour for them is not documented in our code. To be tested on hardware.
- **U2, meaning of "done".** The shell reports a host write or read complete when the QDMA's status output
  (`c2h_sts`, `h2c_sts`) is valid. Whether that means the write's PCIe packets have been issued is not stated in our
  code; PG302's status table must be read. The executor (3.3) relies on it.
- **U3, relaxed ordering.** Loom's driver enables relaxed ordering on the U280 (`pci_qdma.c`, `pci_xdma.c`). The
  QDMA configuration (`hw/bd/ultrascale_plus/cr_pci_qdma.tcl`) sets no packet attributes, so the IP default applies.
  If the QDMA marks writes or completions as relaxed, the root complex may reorder them. Option: do not enable relaxed
  ordering for Loom.
- **U4, order inside the U280.** The device's writes enter the U280 through the AXI bridge, its read data through the
  H2C engine. Whether the IP keeps them in PCIe order is unknown. The sequencer (3.2) is only as good as that order.
  To be measured on hardware.
- **U5, the size of a load.** The switch learns a read's bytes from the AXI read the bridge presents: araddr, arsize and
  arlen. If the bridge presents a 4 B load as a full-width read (arsize 6), the switch reads to the end of the line, and
  exact reads (3.1) need the bridge's byte enables some other way. To be tested on hardware.

## 5. Verification

- **Simulation:** `loom_switch/hw/tb` (`tb_loom_switch_top`: one switch, the far side by loopback; `tb_loom_ingress`)
  for the rules: the problems reproduced first (T40-T47 failed on the build before), then every message shape and byte
  mask, exact reads, a device write burst followed by a read (the answer must not overtake the burst), a write followed
  by a read of the same register, both under load (T48-T55). The two-node RoCE testbench (`09_perf_rdma/hw/tb/roce2`)
  for the new message shapes through the stack.
- **Hardware (amy and rose):** r0 to r4 unchanged; `ptdma_q` with plain 4 B register writes (`pair8=0`) driven
  remotely; status ahead of data 0 in ten runs of 1,000 copies of 1 MiB; unaligned PTDMA copies; the full
  `regress.sh` regression for the new bitstream.
