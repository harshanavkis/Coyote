# Loom switch: design decisions

Why the switch and the copy engine are built the way they are: each
decision with its reason, the evidence behind it, and what was rejected.
How things work end to end is in WORKFLOW.md; how to run them, and the
results, in PLAN.md (Running).

## 1. Gets are reads of the window

An endpoint only loads and stores; the switch does the rest. A get is an
endpoint READ of an rdma window: the switch looks the address up, sends a get
request to the far switch, and answers the read with the data that comes
back (`loom_read`, WORKFLOW 6.5).

- Rejected: the endpoint stores a request word {length, return reference}
  into a get window and polls a completion word (5f710592). It reached
  11.65 GB/s for one 4 MiB get, but it puts protocol work on the endpoint.
- Gets read memory when they are issued and the switch keeps no copies, as
  over PCIe: nothing can be stale.

## 2. The copy engine reads too (DIR)

`loom_ce` CSR 6 (DIR) = 1 turns a copy around: it reads the window imported
into the V80's address space (host stream, peer-to-peer reads) and writes
HBM (card stream). A get waits until every write it issued has completed
before it writes the fence or drops BUSY, so BUSY, COPIES and the fence mean
the data is in HBM. The shell sends one write completion per request (only
for its last chunk), so the count cannot run negative. The put programs
write DIR = 0 before every copy: the register outlives a run. (ccf9ecfe)

## 3. What PCIe does to peer-to-peer traffic

Measured on amy and rose (AMD hosts, cards on socket 1):

- Every hop of the V80 -> U280 path (both root ports, the V80, the U280)
  is set to 512 B max payload and 512 B max read request; the AMD root ports
  cannot go higher.
- Yet peer-to-peer writes AND reads arrive in 256 B pieces (4-beat bursts),
  at the V80's window and at the U280's. Something below the PCIe settings
  splits them, most likely the root complex's peer-to-peer forwarding
  (inferred). Raising MPS or MRRS cannot change it.
- The V80's max read request decides only below 256 B: at 128 B the reads
  arrive as 128 B; at 512 B or 4096 B they arrive as 256 B.
- Peer-to-peer writes stopped at ~10.9 GB/s into the V80 and ~10.6 GB/s into
  the U280, DMA to host memory at ~12.5 GB/s. Neither is the root complex:
  - V80: its shell's interconnect allowed 16 writes in flight (section 13);
    with 32 the V80 takes what its sender gives (12.35-12.56 GB/s).
  - U280: a 256 B piece every 6 cycles at 250 MHz from every sender. In
    simulation (the static's XDMA with AMD's root-port model) XDMA's bypass
    master holds the request interface one idle cycle per write on top of
    the 5 cycles a 256 B request occupies (16 B descriptor + 256 B); 6.0
    cycles, as on hardware. Not fixed: the window path has to leave XDMA's
    bypass (e.g. QDMA's bridge master).
  Until the U280 is fixed, Loom V80 -> V80 runs at the U280's receive rate
  (10.7 GB/s sustained).

## 4. Writes become 4 KiB packets, reads cannot

A write is posted: the switch acknowledges it locally, so the V80 keeps
sending and `loom_ingress` gathers 16 consecutive 256 B writes into one
4 KiB packet (a 16 MiB copy: 65,537 bursts -> 4,096 rdma packets).

A read cannot be acknowledged until its data is there. Read bandwidth is
reads open x read size / round trip, and every 256 B read of a remote window
waits a network round trip (~6.6 us).

## 5. Reads in flight: 8 -> 32 (Phase 1)

Three places let only a few reads be open at once:

| Where | Was | Now | Change |
|---|---|---|---|
| XDMA bypass master (static region) | 8 | 32 (its max) | `cr_pci.tcl`: `c_m_axi_num_write`, which sets `C_M_AXI_NUM_READ` |
| shell crossbar into the window | 8 | 32 (its max) | `cr_ctrl.tcl`: `axi_main` and `axim_udata` `NUM_READ_OUTSTANDING` |
| far `loom_rd`, host reads ahead | 4 jobs, 8 KiB | 32 jobs, 32 KiB | `vfpga_top.svh` |

Evidence for the 8: copy-engine gets over the network ran at 0.31 GB/s =
8 x 256 B / ~6.6 us (1 MiB in 3,396 us = 512 rounds of 8 reads). Locally
(no network, reads answered on the card) 5.88 GB/s, ~43 ns per read. One
CPU thread reading the window kept ~8 lines in flight, more threads added
nothing.

- Safe: more reads open, each still fetched when issued.
- Measured (2026-10-06, PLAN Running): network copy-engine gets 0.45 GB/s
  (0.31 at 8), not the ~1.2 GB/s 32 in flight allow: the far responder
  now waits on its host reads, one 256 B DMA read per get (~563 ns each).
  Local gets 6.09 GB/s (5.88 at 8): ~42 ns per read either way, not bound
  by reads in flight. CPU gets do not scale past 2-4 threads (same far-side
  cost). Latency unchanged (7.3 us), puts unchanged.
- The XDMA's own declaration of its bypass port stays 8 (its block-design
  script only updates it in another mode); the generated core has
  `C_M_AXI_NUM_READ` = 32. That the parameter governs the bypass master is
  inferred (its signals are `m_axib_*`, the bridge master's) and the HDL is
  encrypted: the local get test after the build is the proof.
- The shell's 512-deep packet-mode input FIFO (32 KiB of read data in
  flight) is left as is: 32 x 256 B = 8 KiB does not reach it.
- Needs a U280 static rebuild (`BUILD_STATIC=1`), the first in this repo.
  It missed timing by 0.427 ns in the XDMA's 512b completion interface (two
  flip-flops placed far apart); re-placing it with those transceiver-clock
  crossings over-constrained (`scripts/fpga/close_static_timing.sh`) met it
  (xclk +0.076 ns). That static, locked, is
  `hw/static/static_routed_locked_u280.dcp` (md5 7ac672e9), this example's
  default `STATIC_PATH`: shell builds link against it (the coalescer image
  on it meets timing, WNS +0.001).
- Tests: `tb/shell_ctrl_uwin` counts the reads that reach the window while
  none is answered (8 before, 32 after); `tb/static_pci` builds the static
  block design and checks the XDMA's parameter. (a9898fd1)

32 is the most the XDMA allows: its master bridge (our bypass path)
"can support up to 32 active PCIe MemRd request TLPs with pending
completions" and its AXI master up to 32 outstanding reads (PG194 v3.0,
Master Bridge; `c_m_axi_num_write` choices 2..32); the shell crossbar also
tops out at 32. More reads in flight would need our own PCIe completer in
place of the XDMA's bridge in the static region.
Checked again 2026-12-04: the QDMA's bridge master (our IP since section 14)
offers c_m_axi_num_read 2..32 only (the generated IP's choice list); the
open-source alternative for UltraScale+ (verilog-pcie, as in Corundum:
pcie_us_axi_master_rd) passes one command register between its AR side and
its completion side, so ~2 reads in flight. Our own completer on the hard
block's CQ/CC interfaces would mean replacing the QDMA, which also carries
the host DMA. Filling 12.2 GB/s over a 6.3-7.3 us get round trip with 256 B
reads takes ~300-350 in flight.

Even at 32, gets stay ~10x below puts. Reaching RDMA's 12.2 GB/s across a
6.6 us round trip needs ~80 KB in flight: ~315 reads of 256 B (the V80's
size), ~1,260 CPU lines. The XDMA allows 32; even without that limit the V80
can keep at most 256 requests open (8-bit PCIe tags; larger tag spaces need
Gen4 at both ends and the U280 is Gen3), ~9.9 GB/s. Only a shorter round
trip helps, in proportion (inferred).

## 6. A get of bytes the same host just put waits for the put's completion

Neither switch orders a read behind an earlier write to the same bytes, so
the rule is: before reading back through a window what this host just put
there, wait for that put's completion (as WORKFLOW 6.5 states). Two places
rely on it:

- Here: `loom_ingress` keeps a get behind writes whose beats it has taken,
  not behind a write whose address was accepted but whose beats are still
  in its lookup stages, in its W buffer (section 12) or behind the
  previous burst, so the get can leave first.
- At the far switch: `loom_rx` lands the put with a host write and `loom_rd`
  serves the get with a host read on another DMA engine, which can pass the
  unfinished write.

Push-based use never reads back its own puts (consumers read what was pushed
into their memory; a producer polling a far ack or credit only sees an older
value), and no benchmark does. Read-your-writes in hardware would need both
places to hold reads behind earlier writes; not built.

## 7. Reads that continue each other share one get (read coalescer)

`loom_read` gathers reads into the open get: a read of the same window and
page that starts at the byte where the last one ended joins it. The get is
sent when a read that does not continue it arrives (failed reads included),
when it reaches the end of its page, or after `CO_WAIT` (32) cycles with no
read joining.

- Why: Phase 1's network gets (0.45 GB/s) are bound by the far responder's
  host read per get (one 256 B DMA read, ~563 ns; section 5). A page of the
  V80's 256 B reads is now one get and one 4 KiB host read: 16x fewer get
  requests, completions and far-side host reads (64x for CPU lines).
- Safe: a get only gathers reads that have arrived; nothing is fetched
  before it is asked for. It cannot raise bandwidth past the 32 reads in
  flight: ~32 x 256 B per round trip, ~1.2 GB/s (inferred).
- At most one page (4 KiB): `loom_rx` lands an answer only in the first
  4 KiB of a slot's 8 KiB return region. Larger gets would need that region
  changed; not done unless measurements ask for it.
- The answer lands in the get's first read's slot buffer and every read of
  the get takes its lines from there; done and error are per get, so a
  rejected get answers all its reads with all ones. That buffer is kept
  until the get's last read is answered: a slot is taken only if it is not
  the buffer of a read still waiting.
- `CO_WAIT` = 32 cycles (128 ns): the V80's reads arrive ~42 ns (~10.5
  cycles) apart (`ce_get --local`), so a get is not cut by ordinary jitter;
  a cut only costs one more get. A lone read (a CPU load) leaves 128 ns
  later, ~2% of the 7.3 us get latency.
- Tests: `tb_loom_switch_top` T17-T23 (a page of reads, reads that must not
  join, the timer, a page boundary, CPU loads inside lines, a rejected
  shared get, the buffer kept); 19 mutations of the new logic all caught.
  Out of context at 250 MHz: +0.95 ns, 1,422 LUTs (+240), 8 URAM (same).
- Measured (2026-10-06, PLAN Running): network copy-engine gets 0.98 GB/s
  (0.45), 16.0 reads per get, the far responder's wait for host data down
  from 129 to 14 ms of a run; a CPU load 7.39 us (7.28); puts unchanged.
- Next limit (inferred): reads now wait for free slots, which they never
  did before. With 32 reads in flight and 16-read gets, at most ~47 slots
  could be taken, so more than 32 256 B reads reach the window at once:
  likely the XDMA's 32 counts PCIe requests and splits the V80's 512 B
  requests into two 256 B reads (up to 64). Then the 64 slots, with a
  get's buffer held until its last read, bound gets now.

## 8. Bulk data is moved by puts

Puts run at the platform's peer-to-peer limit; gets are for small,
latency-bound reads (7.3 us) and moderate bulk reads (up to ~1.2 GB/s with
32 in flight, section 5). Collectives already push; KV-cache transfer can be
pushed by the prefill side.

## 9. Ingress gathering of out-of-order CPU lines (deferred)

CPU write-combining buffers drain lines out of address order, so CPU puts
make ~1.5-line packets (~1 GB/s). Copy engines write in order and already
make 4 KiB packets; gathering would matter only for bulk data made of many
threads' stores. Deferred; stated as a limitation.

## 10. The copy engine runs programs (V80, for the evaluation)

`loom_ce` stays the emulated accelerator, but it no longer needs the host
for every copy: a program of up to 2,048 64 B entries in card memory is
loaded once into on-chip RAM (8 URAM) and run with one CSR write, as often
as wanted (`RUN_BASE` shifts every signal value and wait target, so a
program reruns without a reload). Ops: COPY, SIGNAL, WAIT, REDUCE (int32
lanes), STAMP. The single-copy CSR mode is kept, so every existing tool runs
unchanged; it runs straight from the CSRs (no fetch, no read-ahead).

- Why: a host-started copy costs a CSR round trip each (a 4 KiB put took
  3.4 us of which 0.4 us is data: puts reached 1.22 GB/s at 4 KiB), so small
  puts, a dispatch of many tokens and any multi-step collective were
  host-driven. The paper's endpoint issues its own stores; a program is
  that: the kernel's routing output in device memory, executed in order.
  WAIT gives the kernel's spin on a peer's signal, so ring algorithms run
  on the device; REDUCE is the accelerator's own compute (Loom moves data,
  it does not reduce), which makes ReduceScatter/AllReduce possible; STAMP
  gives latency on one clock (the V80's) with no host in the loop.
- Single copies cycle for cycle as before: the first image ran a START as
  a two-entry program (COPY, SIGNAL), ~7 cycles more a copy (CE cycles 459
  -> 466) and BUSY ~7 cycles later. Its 16 KiB host-started puts measured
  4.18-4.30 GB/s against 4.53 for the old image, so a START now reads its
  own source and writes the fence right after the data, the old state
  sequence. With that, a back-to-back A/B (2026-10-07) gives the same 4.60-
  4.68 GB/s and 2.1 BUSY reads a copy on both images. The metric itself
  swings 4.2-4.7 GB/s on one image: the host polls BUSY (~1.47 us a CSR
  read, the same on both images) before each next copy, so a copy's time
  comes in whole reads, and 16 KiB sits where a copy takes about two
  (12 KiB: 2.00 reads, 16 KiB: 3.00 reads host -> local memory). regress.sh
  now records BUSY reads a copy next to each put size.
- Read-ahead: card-memory sources are requested up to 8 entries ahead,
  the card stream returns them in request order. 32 x 1 KiB at 100 cycles
  of read latency: 744 cycles for 512 beats (TB P9), ~4 cycles per entry.
- Barriers (the issuer stops until the executor is past the entry): WAIT
  (later reads may need what it waits for), a write into card memory (later
  reads may read it; the executor finishes such an entry only once its
  writes completed), a host-stream read (it would queue behind read-ahead
  requests whose data is only taken after it). A card SIGNAL waits for all
  earlier writes' completions; a host-stream SIGNAL is posted behind the data
  (loom_ingress keeps the order).
- Landing order, not enforced: a WAIT polls its flag on the copy engine's
  card channel, while the peer's data and flag land through the window
  (`uwin_hbm`, one AXI ID, in order) on another HBM port. Bursts to other
  HBM channels could in principle still be in flight when the flag is
  visible. A hold in `uwin_hbm` (a single-beat write waits for every earlier
  write's B) was written and tested, then rolled back (owner, 2026-10-07):
  a flag ahead of its data has never been seen in practice (every landing
  checked byte-exact after its fence). If a WAIT ever reads stale data, this
  is the first suspect.
- REDUCE reads a and b on the one card stream, alternating 4 KiB chunks
  (a's chunk held in LUTRAM), so it outputs at most half the card read
  rate (~8 GB/s), below the link. A second card channel would lift it;
  not needed for the collectives' rates.
- Rejected: repeating one descriptor (`--burst` already does, the host
  round trip per copy stays); a descriptor ring the host keeps feeding (the
  host stays in the loop); fetching entries from HBM one by one (an HBM read
  per entry, ~0.5 us); in-network reduction (not Loom's claim).
- Tests: `tb_loom_ce` P1-P9 (card memory modelled, writes visible only at
  completion), T1-T8 unchanged; mutations of the barriers caught (P4, P8).
  Out of context
  (V80, 250 MHz): +0.92 ns (the REDUCE chunk arithmetic registered: -0.83
  before), 2,997 LUTs, 8 URAM.
- Software: `sw/src/ce_prog.hpp` (entries, load, run); `ce_prog` tests it on
  one V80 (REDUCE, WAIT, ABORT, rates program vs host-started).

## 11. Peers' reads of the V80's window: 8 -> 64 in flight (shell)

The fair RDMA baseline moves V80-resident data: the U280's RDMA engine
reads its payload peer-to-peer from the V80's window. It ran 3.7 GB/s at
every write size (2026-10-07), against 11.9 from host memory.

- Peer-to-peer reads reach the V80 as 256 B pieces whatever the requester's
  max read request (section 3), so their bandwidth is pieces in flight x
  256 B / round trip. Test (runtime max read request on the sending U280,
  1 MiB writes): from V80 HBM 512 B 3.73, 256 B 3.72, 128 B 2.34 GB/s; from
  host memory (control) 11.9, 8.0, 4.0. A bandwidth limit would not fall
  with smaller reads; a fixed count with a fixed round trip would halve
  (37% here, the round trip ~20% shorter for smaller pieces): a count.
- The count, along the window's read path (resolved IP parameters of the
  built images): the static's NoC entry from the PCIe block 64, its NoC exit
  and both SmartConnects 32 (its `axi_main` port declaration of 8 is not
  what the SmartConnect uses); the shell's interconnect 8 (from
  `cr_ctrl.tcl`'s `axi_main` and `axim_udata` declarations); `uwin_hbm`'s
  read queue 16. The shell's 8 bound it.
- Now: the shell's declarations 64, `uwin_hbm` N_RD 64 (TB T8: 64 taken,
  the 65th held). The static (not rebuilt) caps the path at 32; raising it
  needs a static build (`cr_pci.tcl`, and its NoC read_bw for the window,
  1000 MB/s, writes 12800). With 32 x 256 B in flight the round trip
  allows ~7.4 GB/s at 1.1 us, line rate at <= 0.7 us (unmeasured).
- The requester's max read request goes to 4 KiB for the baseline (runtime
  setpci): the U280 has ~32 requests in flight (from host memory: 31 per us
  of round trip), so larger requests put more 256 B pieces in flight.

## 12. W beats are taken ahead of their burst's lookup (W buffer)

`loom_ingress` takes W beats from the bus into an 8-beat buffer whether or
not their burst has been looked up, and its burst stage takes them from the
buffer's head. Before, a beat was taken only once its burst was loaded.

- Why: bulk writes reach the ingress as 256 B bursts (4 beats, section 3),
  and the ingress counter "W wait: no aw" (a beat presented, no burst looked
  up yet) was ~2.0 cycles per burst in every bulk run: PTDMA 64 MiB x 5
  2,622,210 cycles for 1,310,725 bursts, chunk sweep 5,358,220 / 2,621,450,
  the V80 engine 1.85. 4 + 2 cycles per 256 B at 250 MHz is 10.67 GB/s,
  Loom's put ceiling (V80 engine 10.4-10.9, PTDMA 10.0-10.5) against 12.2
  for RDMA on the same link; the output-side waits were small and packets
  full 4 KiB.
- Cause: an AW reaches the burst stage four cycles after its handshake
  (three lookup stages, then the load), and wready needed the burst loaded.
  The shell's interconnect hands AW over about two cycles before the
  burst's first beat (its S00 data FIFO is in packet mode, so it passes a
  burst on once it holds all of its data; inferred), so every burst waited
  about two cycles for its own lookup. The header's "bursts follow each
  other with no gap" held only for AWs running ahead of their data, as the
  TB's master sent them.
- Hardware (2026-10-12, image loom-switch-wbuf, 36a57a37; full regress
  passes): the rate did NOT change. ce_local V80 -> U280 -> host 10.64
  GB/s and -> V80 HBM 10.62 (both before and after), the V80 engine's
  remote puts 10.71, PTDMA into the window 10.45-10.52 (4 MiB chunks) and
  10.03-10.13 (1 MiB) as before. The ~2 cycles a burst were real but did not
  set the pace: the upstream delivers a 256 B burst about every 6 cycles
  anyway, so 4 + 2 = 6 matched the ceiling by coincidence. Writes into the
  U280 stop at ~10.5-10.7 GB/s for both senders upstream of loom_ingress
  (the U280's PCIe receive path, the shell's interconnect or the root
  complex's peer-to-peer forwarding; not split yet); the V80 writing its own
  window stops at 10.93 (section 3).
- TB (`tb_loom_ingress` rate tests, 64 back-to-back 4-beat bursts, cycles
  per burst, before -> after): AW with the first beat 8 -> 4, 1 beat ahead
  7 -> 4, 2 ahead 6 -> 4 (the hardware's case), 4 ahead 4 -> 4; AW only
  1 / 2 / 4 cycles after the previous burst's last beat was taken 8 / 9 /
  11 -> 4. With W up to three cycles ahead of its AW the buffer keeps one
  beat a cycle; further ahead it fills and the bus waits (12 cycles: 6.67).
- Order and B, as a producer sees them, unchanged: taken now means taken by
  the burst stage from the head, B is answered there, and a get still goes
  behind every write whose beats were taken before it, so behind every
  write answered before it. Beats in the buffer whose burst is still in the
  lookup are not taken; a get may pass them, as it could pass beats held on
  the bus before (section 6). A lone burst's beats are taken by the burst
  stage in the same cycles as before, or one cycle later if its AW led by
  four cycles or more, and B comes as many cycles after AW as before; in a
  stream both come earlier (no gaps).
- Debug counters 98-102 now count cycles the head beat waits; the bus waits
  only while the buffer is full. T24's "W ->" latencies read 3 cycles more
  (W is taken on arrival); from AW they are unchanged.
- The strobes are kept as two bits per 8 B word (529 bits a beat, not 577),
  which also takes the 64-bit strobe AND off the path into the data FIFO's
  write enable (before: the critical path).
- Rejected: a fast path for an AW that continues the previous burst (same
  binding, next offset) past the table: address and bounds comparators,
  still a cycle late when AW comes with its data, and nothing for bursts
  that do not continue. Answering B when the last beat enters the buffer:
  needs a queue of AW IDs and the get order over the buffer, for no gain
  (B is not what limits the rate). Fewer lookup stages: still a gap per
  burst unless the lookup took zero cycles.
- Tests: the suite runs with the free master, AW with its first W beat, and
  AW two cycles after the previous last beat (W ahead of AW), each with and
  without backpressure; new runs: a discarded burst inside a run, get
  requests in a stream (each checked behind every write answered and every
  beat taken before it arrived; packets cut only where a get left), the
  rates. 8 mutations of the new logic all caught (overflow past a full
  buffer, popping untaken beats, the bus's wlast or wdata for the head's,
  the B slot on the bus's wlast, the strobe decode, a buffer two short,
  a get not waiting for the open packet). Out of context at 250 MHz
  (loom_table + loom_ingress, every port registered, placed and routed):
  +0.50 ns (+0.61 before; post-synthesis +1.00, +1.46 before), 1,074 LUTs
  (+324, of them 314 LUTRAM for the buffer), 710 FFs (+15), 9 RAMB36 and
  0 URAM (same). The critical path is now the buffer's read pointer through
  the head's take into the lookup stages' enables (8 levels).

## 13. Peers' writes into the V80's window: 16 -> 32 in flight (shell)

The V80 shell's SmartConnect (`axi_main` -> `axim_udata_0`,
hw/bd/versal/cr_ctrl.tcl) is declared with 32 writes in flight on both
ports (was 16, 6aad1a7a). The static is unchanged (loom-ce-static_ot16; its
own SmartConnect already allows 32).

- Why: every write into the V80's window stopped at 10.9-11.0 GB/s (V80
  self-loop 10.93, RDMA U280 -> V80 11.02, Loom -> V80 HBM 10.6). The window
  counters (uwin_hbm) showed 9.6 writes in flight on average, at most 16,
  AW->B 56 cycles; at `axi_main` AW waited 83% and W 46% of the cycles.
- Cause (simulated, ic_rate_sim v80_path: uwin_ra, the generated
  SmartConnect, the 3 + 3 register slices before uwin_hbm, B 49 cycles after
  the last beat = the measured AW->B 56): the SmartConnect issues at most 16
  writes and each holds its slot ~94 cycles (56 to HBM and back, 12 in the
  slices, ~25 inside the SmartConnect); 16 x 256 B / 94 cycles = 10.9 GB/s.
  The model gives the hardware's rate, writes in flight, AW->B and both
  `axi_main` stalls on the uwin_ra images with W_LAG 0 and 3 alike (with W
  leading its AW by up to 2 bursts, as the static sends it), so W_LAG (W
  three cycles behind AW, 0dedea02) could not help: W/AW timing was never
  the limit. 6aad1a7a's sizing (16 cover ~11 GB/s at 236 ns a write) used too
  short a round trip. Without the slices the model ran at 12.6 GB/s.
- Simulated with 32 (and 64): 4.0 cycles a burst (16 GB/s at the window),
  also with the static limited to 24 or 32 writes in flight.
- Hardware (2026-10-13, image loom-ce-sc32, 01ff1973, WNS +0.013; full
  regression passes): V80 self-loop 10.93 -> 12.35 (amy) / 12.56 (rose)
  GB/s, the same as the engine writing host memory (12.37 / 12.57): the
  sender now sets the rate. Window: 12.3 writes in flight on average (26 at
  most), AW->B 62; `axi_main` stalls 0%, waits for the static 25%. That is
  5.08 cycles per 256 B write through the V80's own QDMA bridge master.
  Program puts landing in V80 HBM +6-14%; paths through the U280 unchanged
  (section 3).
- Rejected: uwin_hbm answering B at a write's last beat (simulated also 16
  GB/s, even with only 16 writes in flight to HBM): it changes ordering at
  the window (reads would have to wait for earlier writes' HBM B) for
  nothing a declaration change does not give. 32 in the static as well
  (9aad9e58): failed static timing at -1.75 ns and is not needed.

## 14. The U280 static on the soft QDMA (STATIC_DMA=qdma)

The U280 static can be built with the soft QDMA 5.0 in place of XDMA 4.1
(`-DBUILD_STATIC=1 -DSTATIC_DMA=qdma`; hw/bd/ultrascale_plus/cr_pci_qdma.tcl,
hw/templates/ultrascale_plus/static_top_qdma_tmplt.txt). Same PCIe block,
quad and link (PCIE4C_X1Y1, Gen3 x16, 512 bit at 250 MHz), same BAR order
(BAR0 AXI-Lite -> static config, BAR2 DMA, BAR4 256 MB AXI bridge master ->
`axi_main`, 32 writes and 32 reads in flight), same static -> shell ports, so
shells link against it unchanged. Device ID 913F; the driver for it is built
with `make TARGET_PLATFORM=ultrascale_plus DMA=qdma` (driver/build_qdma,
pci_qdma.c) and setup_loom_hosts.sh loads it when the card shows 913F.

- Why: writes into the U280's window stopped at 10.66 GB/s from every sender
  (6.0 cycles per 256 B write). Simulated (xdma_sim: the static's exact XDMA
  4.1 with AMD's root-port model, an always-ready sink on the bypass master):
  XDMA's bypass intake takes 5 CQ beats per 256 B TLP and holds its tready low
  one more cycle per TLP = 6.000 cycles; the hard block, link, shell and
  ingress are not it.
- Evidence for the QDMA (hardware, 2026-10-13, amy's U280 with the QDMA
  example design, the bridge master on an always-ready sink with counters,
  qdma_hw/): PTDMA host -> BAR4 at 12.25 GB/s (8 channels; XDMA image, same
  runs: 10.61), every write a 256 B burst, 5.19 cycles per burst while busy
  (81% 5 cycles, 19% 6, the same for 1 and 8 sender channels) = 12.33 GB/s;
  XDMA 6.00. The V80's CPM5 QDMA bridge took 5.08 (section 13).
- Data path as on the V80: AXI-ST H2C/C2H queues with descriptor bypass
  through qdma_rd_wrapper / qdma_wr_wrapper / qdma_reg_slice /
  qdma_interrupt_wrapper; the PR channel is an ordinary H2C stream channel
  (queue 3) to the ICAP, so there is no MM engine and no PMC path. The driver
  skips the CPM5-only host profile, MM PR queue and H2C MM engine on
  UltraScale+.
- Not simulated: AMD's soft-QDMA example design hangs at t=0 in xsim 2023.2
  (unmodified, too), so the static is checked by its block design
  (tb/static_pci/run.sh qdma), synthesis and hardware.
- Prefetch cache 64 deep (7cb6023d): every C2H queue the static writes with
  needs its own prefetch tag (simple bypass); qdma_wr_wrapper uses
  N_OUTSTANDING (8) queues per host channel, 3 channels = 24 tags. The IP's
  default 16-entry cache grants 15 (measured), so the first QDMA image never
  completed a C2H write. The driver now enables 32 C2H queues and refuses to
  load if a tag is not granted for its own queue.
- Checked before the static was rebuilt (2026-10-14, qdma_hw/rev2: the
  static's QDMA configuration and its unchanged wrappers behind a shell
  stand-in, measured on amy): all 32 tags granted, C2H on all 24 queues with
  the granted tag, C2H/H2C 64 B / 4 KiB / 100 B byte-exact, C2H 4 KiB 14.8
  GB/s, H2C 14.2, both at once 13.0 + 13.0, bridge 12.23. C2H costs ~7.4
  cycles per descriptor: 64 B writes 34 M/s (2.2 GB/s), 256 B 7.3 GB/s.
- The driver maps only the part of BAR4 below the user data window into the
  kernel (f8f43110, as pci_xdma.c): an uncached kernel mapping over the window
  made PAT downgrade the CPU's write-combining window mapping, and CPU stores
  reached the window as 8 B writes (CPU puts 0.08 GB/s, gets 0.004).
- Result (loom-switch-qdma64, standard U280 image since 2026-10-15; full
  regression regress/20261015_loom-switch-qdma64-kmap against the XDMA image,
  measured): V80 HBM -> peer V80 HBM 10.7 -> 12.26 GB/s, V80 -> peer host one
  way 10.9-11.2 -> 12.4-12.8, V80 -> U280 -> host 10.64 -> 12.30, program puts
  +8..25%, both directions at once unchanged (~10.8-11.0). Timing: WNS -0.464
  ns, worst paths inside the QDMA IP's PCIe interface (xclk -> PCIe core);
  no errors in either regression.

## 15. Peers' reads of the V80's window may come out of order (uwin_ra WINDOW)

The RDMA baseline pulling from V80 memory (U280 perf_rdma on the QDMA static,
`landing_client --contig 1 --read-ahead 2`) reached line rate from 256 KiB but
not below: V80 -> V80 7.1 / 8.5 / 9.7 / 11.5 GB/s at 4 / 8 / 16 / 64 KiB
(best of 10, Loom 12.2 at every size).

- Cause (measured, e1/20261015_2037_ra_modes and _2043_ra_pace): uwin_ra's
  stream (and uwin_hbm's) ends on any read that does not continue the
  previous one, and the U280's reads reach the V80 out of order 0.24 / 0.29 /
  0.32-0.43 / 0.50-0.56 times per write. Each break costs ~1.2 us (the
  passed-through reads wait behind the fills in flight; a fill is out ~1.6 us):
  time per write = size / 12.25 GB/s + breaks x 1.2 us fits the measured
  rates within ~8% at every size (computed). With one 4 KiB read command in
  flight at a time (writes paced >= 1.5 us apart) the breaks vanish (0.001
  per write); with 16 or 64 KiB writes (4 or 16 commands back to back) they
  stay: the requester's concurrent 4 KiB commands interleave, within a write
  or across writes. A 4 KiB max read request on the U280 (runtime setpci)
  cuts the breaks 2.5-4x but caps 64 KiB at 10.5 (e1/20261015_2057_ra_mrrs).
- WINDOW streams (counter-page line 57; 56 = STRICT, the reset default): a
  window read of the stream's ID whose lines lie between s_req - RA_LAG (192
  lines, not below the stream's start) and s_req + RA_AHEAD (256) belongs to
  the stream in any order (s_req: the furthest end of its reads). The ring is
  read per read (gq: first line, end, floor; a walker in AR order) instead of
  as a FIFO; fills land at most RA_RING lines beyond the floor of the oldest
  read not yet read out (its first line, or the s_lag it was taken against),
  so a lagging read's lines are never overwritten (TB mutation without it:
  wrong data in T19) and RA_AHEAD + RA_LAG + RA_BURST <= RA_RING keeps the
  fills a read waits for always allowed.
- Counters 77-87 (uwin_ra words 13-23): WINDOW selected; out-of-order stream
  reads; by distance from s_req (8 bins); taken. They show the real pattern
  in either mode.
- TB (tb_uwin_ra T15-T20, model): a NIC's pattern (half the 4 KiB boundaries
  interleaved, reads up to 20 late) stays one stream in WINDOW; at the V80's
  latencies with a quarter of the boundaries interleaved STRICT runs 7.8
  GB/s, WINDOW 14.7 (the 8-in-flight model's ceiling; STRICT sequential 14.7,
  was 15.7 before the walker: ~2 cycles more a hit).
- Rejected: STRICT with a longer idle or a larger ring (the break is the
  order, not the depth); several strict streams (a single stream reordered
  is not several sequential ones); fewer reads in flight on the U280 (one
  command at a time = 2.7 GB/s at 4 KiB, measured).
- Prediction (computed): 4-64 KiB from a V80 source at ~12.2 GB/s best, if the
  real offsets fit the window (the counters say).
- Result (loom-ce-rawin, 0fe84ab0, WNS +0.042; full regression
  regress/20261015_loom-ce-rawin passes, Loom paths unchanged; measured
  e1/20261015_2354_rawin, U280_RDMA, best / median of 10, byte-exact):
  V80 -> V80 WINDOW 12.21/12.20, 12.23/12.23, 12.23/12.05, 12.25/12.25 GB/s
  at 4/8/16/64 KiB (STRICT on the same image 6.22/4.79, 8.86/7.95,
  9.35/9.28, 11.28/11.22), 12.25-12.32 from 256 KiB (STRICT 12.10-12.26);
  V80 -> host the same (WINDOW 12.21-12.25 best at every size). The real
  pattern (counters, 10 x 64 MiB in 4 KiB writes): 154,379 out-of-order
  reads (0.94 a write), all within 4 KiB of s_req (87,704 at -16..-1
  lines, 62,008 at 1..16, 4,049 at -64..-17, 618 at 17..64), all taken;
  2,621,365 of 2,621,412 stream reads hits, axi_main read 36 ns, 1 break
  in 10 runs (STRICT ~3,500 a run). The pull from V80 memory now runs at
  line rate at every size, as Loom's push (12.16-12.22).

## 16. Per-packet stamps in both U280 images; rdma_flow's window per QP

The 8 B breakdown of 2026-10-22 (e2/20261022_1443_breakdown) split one-way
times by subtraction of host-side measurements (READ - WRITE = the network,
an even split of Loom's store write + landing): the U280 only counted events
and waits, nothing timed a packet. RoCE BALBOA's breakdown (arXiv version,
Fig 5) times each block first byte in -> first byte out; the same idea at the
vFPGA's edges:

- stamp_rec (examples/loom_switch/hw/src/hdl, the same file in
  examples/09_perf_rdma/hw/src/hdl): 9 points, each a ring of 4,096 32-bit
  cycle counts (since the last arm, aclk 250 MHz) = the point's last 4,096
  events; counts since the arm; CSR words 224-240 in both images (loom_ctrl
  here, stamp_csr in perf_rdma). The same points in both: 0 the packet's
  data enters (Loom: first W beat of a uwin burst; perf_rdma: first beat back
  from the shell's host read), 1 Loom's rdma request posted (perf_rdma: the
  post is in the shell, never fires), 2 first beat to the stack, 3 remote
  ack, 4 rq_wr, 5 first beat from the stack, 6 landing write posted, 7 first
  landing beat out, 8 landing write completed (cq_wr, local). Landing beats
  carry no tlast in Loom: they are paired with the landing writes in post
  order (len / 64 beats each).
- vFPGA only, no shell change for stamps: the stacks, CMAC and wire are one
  segment, measured from a ping-pong without a common clock as
  ((A_rx - A_tx) - (B_tx - B_rx)) / 2; PCIe + CPU stay one residual.
- TB: tb_stamp_rec (rings wrap, re-arm, events in the same cycle), T25 in
  tb_loom_switch_top (every stamp difference = the cycles the TB saw, 5
  landings in a row), tb_perf_rdma_stamp. OOC: 36 BRAM tiles, 138 LUT, WNS
  +2.0 ns at 250 MHz (post-synthesis).
- rdma_flow (shell, hw/hdl/network/rdma): its pointer RAM reads one cycle
  late, and *_LUP_WAIT drove the address to 0, so every QP's lookup used QP
  entry 0's head / tail / issued (and its offs). TB (xsim, 20 WRITEs, no
  ACKs): QP 1 alone passed 20 (no window at all while QP 0 is idle), 25 after
  one ACK; QP 0 16. Fix: hold the looked-up address through *_LUP_WAIT
  (16 / 17 / 16). QP 0 reads the same entry as before, so every 2-rank result
  stands; ranks with several QPs per card (3 ranks, 2 per host) need it.
  RoCE BALBOA's rdma_flow.sv is the same file (its multi-QP figure used
  32 KiB READs, 8 packets, under the 16-packet window).

## 17. Reads: read-ahead, one packet per get, the slot count (2026-10-25)

Measured first (read_probe + stamps, e2/20261025_2254_rdprobe and
_2300_rdlocal; amy's PTDMA reads rose's host memory through window 1, the
stamp image): a PTDMA window read of 64 B took 9.34 us = submit -> get out
1.55 + the get's round trip 6.33 (rose's host read 1.21, wires and stacks
5.05) + completion -> engine done 1.45. Large reads ran at 1.0 GB/s: at most
3 gets out at once (~2.7 KiB each) x 7.3 us = ~8 KiB = 32 reads x 256 B, the
U280 bridge's reads in flight (sections 5, 14). With the switch answering
at once (a local window: all ones), the same engine reads the window at
12.3-12.7 GB/s (1-16 MiB), RDMA READ's rate: the engine and PCIe are not the
limit, the round trip in front of every 32 reads is.

- Read-ahead (loom_read, revived from the 2026-10-05 version that was set
  aside as too complex, ~/loom-experiments/readahead-archive): byte-
  consecutive INCR reads of one rdma window form a stream where, a whole
  page of them already, they enter the next page; the window is fetched
  ahead in pages (blocks, a 32-page ring next to the 64 read slots in the
  answer buffer) and the reads are answered from the blocks. The
  prefetcher starts 4 pages ahead and doubles that each time the reads
  enter a new page (a short transfer fetches little past its end; a long
  one keeps up to 32 pages, ~22 needed at 12 GB/s x 7.3 us).
  Staleness: the stream is dropped by any read that does not continue it
  (the same bytes again included: a polling reader always gets a fresh
  get), any packet or store landing on this host, and any write into the
  uwin; fetches after a drop are fresh, reads attached before it are
  answered from their blocks (issued before the reader could know). A new
  stream waits for the old blocks to drain (until 2026-12-04; section 28:
  now only until they are requested) and, after a landing or a uwin
  write, 512 quiet cycles. CPU loads (lines twice, out of order) rarely form
  streams.
  The first build (loom-switch-reads, 2026-10-26; measured
  e2/20261026_0830_rdprobe_ra, _0836_reads, _0843_rdprobe_tune) started a
  stream on the second consecutive read, 2 pages ahead, and a drop by a
  read also started the quiet time. Two costs: a PTDMA read of 256 B-1 KiB
  waited for a whole page (and the next) behind its own first get, 0.7-1.0
  us slower than without read-ahead (a read of a page or less is all in
  one burst of the engine's 32 reads: read-ahead cannot help it, the
  coalescer fetches it exactly); and every transfer's first read drops the
  last transfer's stream, so the engine's whole first burst passed in the
  quiet time and read-ahead began a round trip late (16 KiB equally slow
  2-16 pages ahead; stamps: 3 gets in the first 2 us, the rest after the
  first answers). RD_CTL bit 9 restores the first start rule.
  Still open: after a long stream up to 32 pages fetched ahead are in
  flight, and the stream of a transfer started right after it waits for
  them (a new stream reusing their ring entries would need a generation per
  block).
  RD_CTL bit 8 turns read-ahead off (A/B on one image); [21:16] / [29:24]
  lower the most pages ahead / the pages ahead at a stream's start; counters
  199-205.
- One packet per get: a get answering a read (return export RRET_EXP) is at
  most 4 KiB, one PMTU, so loom_rx completes it at the packet's last beat and
  loom_rd sends no completion store (a rejected get still gets the all-ones
  store; gets back into an export keep theirs). Why: the 16-packet ack window
  is card-wide and an ack returns 4.7-5.2 us after its packet (stamps), so
  two packets per 4 KiB get would cap any read-ahead at 8 x 4 KiB / 5.2 us =
  ~6.3 GB/s; one packet allows ~12.6 GB/s. It also halves the packets of
  CPU-load gets (1 KiB of loads: 16 gets x 2 packets > 16 waited ~5 us for
  acks) and removes the 64 B completion packets.
- The slot count: `(SLOT_W+2)'(wp - rp)` is evaluated in the cast's width
  (8 bits), so once the 7-bit wp wrapped and rp had not, 128 + the reads out
  counted as used and AR stopped until every older read was answered: a
  pipeline drain every 128 reads (the slot waits counted even at 1 KiB, 5
  reads; ~16% of a 1 MiB read). Fixed with a 7-bit intermediate (xsim showed
  the one-line cast fix computes the same wrong value).
- Software: get_bench times a PTDMA read to the last 8 B of the destination
  (the flag in the data, as RDMA READ is polled), 0.5-0.6 us before the
  engine's head register; read_probe (one size, card time line, --local,
  --ra-off).
- Tests: tb_loom_switch_top T11-T25 with read-ahead off (as before; the
  loopback now answers each get with one packet); T26-T36 with the first
  build's start (RD_CTL bit 9, 2 pages ahead): a stream to the window's
  end; drops by a store, a packet, a write, a repeated read; rejected
  blocks and a partial page; the ring wrapping with 256 B reads and a
  reader ahead of it with 4 KiB reads; pages wanted after a drop; the
  ramp's bounds from RD_CTL; no stream while a dropped one's blocks are out
  (a late old block would answer a new page's reads with stale data: the
  mutation without that rule fails T36 on data); bit 8 dropping a running
  stream. T37 the default start (one page, 2 KiB across a page, 4 KiB
  reached mid-page: no stream before the next page), T38 no quiet time
  after a drop by a read, T34 16 reads in flight across the pointers' wrap.
  Mutations: 21 of 21 caught (the slot count, the packet-end completion,
  each drop, the room check, the attached-read count, the ramp and its
  bound, ring idle, pages wanted after a drop, the same bytes again, bit 8;
  the start rule without its page, its run, the run's reset, the first
  rule; the quiet time after a read; the start depth). T25's ack check
  compared with the packet's first beat, which the mock may ack in the same
  cycle; it now compares with the post.
- Rejected: more reads in flight at the bridge (a static rebuild; even 256
  x 256 B per 7.3 us is ~9 GB/s, computed); bigger PTDMA reads (P2P reads
  arrive in 256 B pieces whatever MRRS, section 3); a larger card-wide ack
  window (32 costs the collectives, 10-25 lwin).

## 18. rdma_flow's window per QP: 16 -> 64 packets (shell + HLS, 2026-10-26)

- Why: Loom answers every get with its own WRITE request, so rdma_flow's 16
  outstanding requests per QP bound a reader at 16 x 4 KiB per ack round trip.
  With the round trip measured under two-way load (~6.1 us, e2/
  20261026_0843_rdprobe_tune) that is 10.7 GB/s (computed), and read build 3
  measures 10.7 GB/s at 16 MiB (e2/20261026_1855_reads); a 64 KiB transfer
  takes 48 gets (read_probe counters), three windows. RDMA's own results are
  not window-bound: its 4 KiB+ WRITEs reach line rate (5.2 us round trip ->
  12.5 GB/s allowed), READ responses bypass rdma_flow, and 256 B READs are
  post-bound (0.24 GB/s, half of what 16 would allow).
- Change: RDMA_N_WR_OUTSTANDING 64 (hw/templates/common/lynx_pkg_tmplt.txt).
  The slot index travels in OFFS_BITS = 6 everywhere in the RTL and in the
  HLS memCmd / txMeta, but the HLS retransmitter kept it in 4 bits
  (retransAddrLen, retransEntry, its meta table, retransEvent): with more than
  16 slots a retransmission would resend slot n mod 16, and the receiver would
  accept it (the ICRC covers what is sent). Widened to 6 bits (hw/services/
  network, ib_transport_protocol.hpp, retransmitter.hpp). rdma_flow's pointer
  RAM (16 bits) holds the 13 it needs; the retransmitter's table has 2,000
  entries.
- TB (examples/09_perf_rdma/hw/tb/roce2, run_window_lossless.sh): every
  landed byte checked against its address; lossless traffic as on the testbed
  (no 64 B-multiple packets, the icrc.sv bug). Window 16 vs 64: 1 QP over a
  2,000-cycle link 34,306 -> 9,916 cycles (16 -> 64 outstanding); 2 QPs x 64 KiB
  both ways 8,400 -> 7,092; 4 QPs x 4 KiB both ways 15,760 -> 13,450; all PASS,
  0 wrong bytes, 0 drops. A corrupted landed byte fails the check (control).
- Not testable yet: a retransmission. After any loss the stack freezes at
  every window (HLS D1/D2, 2026-10-25), so the 6-bit slot cannot be shown
  working under loss until D1/D2 are fixed. Also open (code reading,
  unconfirmed): rdma_mux_retrans shifts the buffer address left by
  RDMA_MEM_SHIFT (27), which puts the slot at bit 39+, while the U280's HBM
  port takes ARADDR[32:0]: every slot may alias.

## 19. rdma_flow's window per QP: 16 -> 32 packets, shell only (2026-10-27)

- Why: both directions at once lose rate on the testbed (RDMA amy<->rose, per direction: 1 QP 10.55 GB/s, 2-4 QPs
  9.3-9.6, one way 12.2 at any QP count; bidir/20261027_1738_qpcurve). In tb/roce2 (run_rate_tests.sh, 2 us per link)
  the window is the limit: the next command waits on a full window in 90-93% of the cycles. One way, 16 x 4 KiB just
  covers the round trip (5.4 us); both ways every data packet's ACK waits behind the peer's data and ACKs return in
  bursts, the round trip grows to 7.7 us and the rate falls to 64 KiB / 7.7 us (TB 8.45 GB/s; hardware's 10.55 GB/s
  implies 6.2 us). rdma_flow blocks at the head of line across QPs, so more QPs do not add window.
- Change: RDMA_N_WR_OUTSTANDING 32 (hw/templates/common/lynx_pkg_tmplt.txt). The HLS retransmitter keeps its 4-bit
  slot (section 18 widened it to 6 bits; the window-64 Loom image then failed timing in rocev2): first transmissions
  carry the slot in OFFS_BITS = 6 through the RTL and the HLS command path; only a retransmission would read slot
  n mod 16, and the stack does not recover from a loss anyway (HLS D1/D2) - every point checks nstats for 0 retransmissions.
- TB (run_w32_oldhls.sh, the build's HLS, current icrc, 16 B flags): both ways 1 QP 12.12, 2 QPs 12.12, 4 QPs x 64 KiB
  12.07-12.11 GB/s = the TB link with one ACK per packet; every landed byte checked, 0 drops.
- Constraint: icrc.sv corrupts the packet right behind one with a full last word (a WRITE of 8, 72, ... B in one packet).
  With window 16 the sender's output has a gap there; with a larger window packets follow back to back: one way with
  8 B flags stalls the receiver at window 32 and 64, not at 16 (run_icrc_window.sh; = the 2026-10-27 perf_rdma-w64
  failures). The fix (branch roce-fixes) is not in this build: every tool runs with the flag in the data.
- Expected on hardware: about 12.0 GB/s per direction both ways (one 86 B ACK per 4,178 B packet on the wire). Loom has
  its own TX/ack window CSR (16) in series, raised in software.

## 20. rdma_flow: a card-wide cap of 32 packets (2026-10-28)

- Why: with window 32 per QP (section 19) the RDMA image wedged at three ranks on every transfer from 1-4 MiB (all-gather
  4 / 16 MiB, all-to-all 16 MiB, reduce-scatter 1-16 MiB; e5_ptdma/20261028_0454_coll3: three tries each, no collective
  completed), while two ranks passed every point. At three ranks each card receives from two senders at once; with a
  per-QP window each of them can have a whole window (128 KiB) in flight toward it, which the testbed's switch port has to
  queue without flow control; a lost packet then freezes the stack (HLS D1/D2). Window 16 (64 KiB) had always fit.
- Change: rdma_flow also counts the packets outstanding over all QPs and issues no request beyond
  RDMA_N_CARD_OUTSTANDING = 32 (hw/templates/common/lynx_pkg_tmplt.txt). One QP keeps its full 32; two active QPs share them
  (~16 each), so a receiver again sees about one window of 16 per sender. Loom's TX window CSR is already card-wide.
- TB (tb/roce2 run_card_20261028.sh, pkg/lynx_pkg_w32c.sv): both ways 1 / 2 / 4 QPs 12.12 / 12.12 / 12.08 GB/s, at most 32
  outstanding over all QPs (45 before with 4 QPs), every landed byte checked.
- Outcome (2026-10-28/29): the cap did not help and the incast reason above is wrong. perf_rdma-w32c still froze at three
  ranks (a2a 1 MiB, a card's input refused for good, STRM down); the N8550's port counters over a frozen point showed no
  packet dropped in the switch (e5_ptdma/20261028_2018_pairssw); and two hosts with 2 QPs both ways at window 32 froze the
  same way (bidir/20261028_0259_qpcurve), so the trigger is inside the card with several QPs at window 32, not a second
  sender. Window 16 never froze. Three ranks stay at window 16.

## 21. icrc: no input stall for 44 B and 56 B last words (2026-10-28)

- Why: both ways Loom stayed at 10.7 GB/s per direction at every Loom window (16 / 32 / 64 / none; e5_ptdma/20261028_0754_lwin)
  while one way ran at the line: every stage on both cards ran at one 4 KiB packet per 95 cycles. icrc.sv holds its input
  while the CRC of a partial last word runs through its 4-byte CRC32 pipeline (13-16 cycles), except for a 40 B last word
  (its CRC320 stage). Each Loom packet is a self-describing WRITE_ONLY (RETH): 4,152 B into icrc, a 56 B last word, 81
  cycles; the ACK the card sends for each received packet is 44 B, 14 cycles: 95 cycles per packet both ways, above the
  line's ~84. RDMA's MIDDLE / LAST packets (4,136 B) end in exactly 40 B: 65 + 14 = 79 cycles, under the line - the ACKs are
  the same for both systems (the stack ACKs every WRITE packet).
- Change: single-cycle CRC352 (44 B) and CRC448 (56 B) stages next to CRC320 (equations: reflected CRC32, data LSB first, as
  the file's CRC512 / CRC320), and those keeps no longer stall the input. With no stall, a packet's first word can follow
  a last word in the next cycle, so stage 1 now decides "first word, apply the mask" from the input side (in_first =
  the last accepted beat had tlast) instead of stage_crc_follow_up_word, which stage 2 updates in that same cycle (the
  old file already had this hazard behind a 40 B last word; the HLS core leaves a gap there). Includes the 64 B-packet fix
  of branch roce-fixes (a full last word holds the input one cycle).
- TB (examples/09_perf_rdma/hw/tb/roce2: gen_icrc_fast.py, icrc_eq_tb.sv, icrc_rate_tb.sv, run_fast_20261028.sh): output
  identical to the roce-fixes icrc for every 4 B-multiple length 20-4,200 B, with gaps and back to back (a corrupted CRC448
  term is caught); input cycles WRITE_ONLY + ACK 66 (was 95); two RoCE nodes, window 32: 4 KiB WRITE_ONLY both ways 12.12
  GB/s (was 10.79) = multi-packet WRs, one way 12.31, 2 QPs with 8 B flags 12.08, 0 CRC drops, every landed byte checked.

## 22. loom_ingress drains when the rdma route stops (2026-10-29)

- Why: the RoCE stack never recovers from a lost packet (HLS D1/D2). When it stops, no acks come, win_ok stays low and the
  ingress holds the next rdma packet; the data FIFO and the W buffer fill and wready stays low, so the producer's posted
  PCIe writes to the uwin are never taken. The host's stores (or PTDMA's writes) stall, and the hosts were reset with them
  (three ranks at window 32: amy, rose and clara at once, 2026-10-28 20:47; the earlier "large first transfer" resets fit
  the same chain). No kernel, MCE, AER or BERT record: firmware-first. RDMA's freezes only time out (the card reads the
  host; the CPU posts paced commands), which matches: no RDMA freeze ever reset a host.
- Change: once the rdma route has had something to send and could not (window shut, sq_wr refused, or the payload stream
  refused) for drain_cycles in a row, the ingress drains until reset: every rdma packet, store and get is taken from its
  queue and dropped (payload beats consumed, nothing to sq_wr or the stack), so the bus keeps taking writes. win_drain is
  CSR word 207 (cycles draining; nonzero = data was dropped, set up again), the dropped messages word 137. Local packets
  are unaffected. A packet being sent when the stack stops loses tvalid mid-packet.
- Threshold: CSR word 208 DRAIN_CTL (RW), reset 2,500,000 cycles = 10 ms at 250 MHz, 0 = never drain. Above any wait of a
  working stack (window waits are round trips of microseconds; the longest legitimate stall seen was a 5.7 ms driver TLB
  miss at the far landing) and below the host's PCIe completion timeout, which a host read queued behind the held writes
  would hit: amy / rose root ports 65-210 ms, clara's default range 50 us - 50 ms (lspci DevCtl2, 2026-10-29). A register,
  not a parameter, so it can be tuned without a build.
  Not covered: a dropped get leaves its loom_read slot waiting (CPU loads of the window would hit completion timeouts).
- Rejected: leaving the drain when win_ok returns (the stack does not recover; data already dropped); a fixed 50 ms
  (first draft: may be later than clara's completion timeout); much shorter (would drop data behind a slow far landing).
- TB (hw/tb/tb_loom_ingress.sv drain_test, drain_cycles 20,000): window shut for good, 1,024 beats to an rdma window: the bus
  waits 20,862 cycles, then every burst is answered, 16 packets dropped and counted, no request or beat to the stack;
  local packets land afterwards; tb_stamp_rec, tb_loom_ingress and tb_loom_switch_top PASS.

## 23. RoCE receive FIFO 8,192 beats; retransmitter slots 6 bits; no card-wide cap (2026-10-29)

- Why: at window 32 the stack froze at three ranks (and, more rarely, between two hosts with 8-16 QPs both ways): a card's
  receive transport stopped, its input refused (STRM down). The N8550 dropped nothing over a frozen point. Two-node RTL
  bench (examples/09_perf_rdma/hw/tb/roce2, the w32 image's RTL): when a card's host stalls its landing writes for more
  than ~15 us, a window-32 sender piles up to ~2,300 beats in the card's receive FIFO (rx_crossing, 2,048 beats; the CMAC
  cannot be paused, so a full FIFO loses beats), one packet is lost, the sender retransmits and its HLS retransmitter
  hangs (rt_state 6; the receive chain backs up: the hardware's "packets queued before the transport" and STRM down). At
  window 16 the peak was 631 beats, which is why window 16 never froze. Peak per sender is set by the window, not by the
  QPs (8 and 16 QPs: 2,282) or the stall length (10-100 us). Also: the retransmitter's 4-bit slot offset wraps at 16, so
  at window 32 a retransmitted packet carried the payload of the packet 16 later.
- Change: rx_crossing (axis_data_fifo_512_cc_rx, scripts/ip_inst/network_infrastructure.tcl) 2,048 -> 8,192 beats (two
  senders at three ranks, ~4,600 estimated); HLS retransmitter offs 4 -> 6 bits (hw/services/network branch offs6, the
  window-64 patch of section 18); rdma_flow's card-wide cap of section 20 removed (32 per QP again, up to 64 per card at
  three ranks).
- TB (run_rxqburst_20261029.sh, run_rxqlong_20261029.sh, run_x3iso_20261029.sh): 20 us stalls 2,048 beats FAIL (23 drops,
  freeze), 4,096 / 8,192 PASS; 100 us stalls 2,048 FAIL, 4,096 / 8,192 / 65,536 PASS (peak 2,282); window 16 at 2,048 PASS
  (peak 631); window 32 with the 6-bit HLS: no wrong payloads (the hang after a loss remains: HLS D1/D2).
- Not fixed: any other lost packet still freezes the stack (HLS D1/D2); the drain guard (22) keeps that from resetting hosts.
  Fixed in 24.

## 24. Retransmissions recover: HLS retransmitter F1-F6, retransmission buffer address (2026-10-30)

- Why: after any lost packet the stack froze (23, HLS D1/D2). Two-node bench with forced drops: the retransmitter stayed in
  RETRANS_1 when the tail lacked the NAKed PSN and in UPDATE_1 on an invalid entry; rx_exh_fsm waited for a record a NAK
  never gets; a duplicate ACK released a head entry; one ACK released one entry although ACKs are cumulative (lost ACKs
  left entries and WRs open); with Loom-style traffic (every 4 KiB packet its own WRITE_ONLY, 2 QPs) the retransmitter in
  RETRANS_2 blocked on a full retrans2event while TX waited for it to take an insert (deadlock). Once retransmissions ran
  on hardware (loom-switch-f6), retransmitted packets landed another packet's payload: rdma_mux_retrans addresses the
  buffer as (vfid|pid|slot<<12) << RDMA_MEM_SHIFT (27), the slot at bit 39+, but the U280 HBM port takes ARADDR[32:0], so
  every slot aliased to one address (the driver never sets rdma_offs).
- Change: hw/services/network retransmitter.hpp, ib_transport_protocol.cpp: F1 RETRANS_1 tail without the NAKed PSN ->
  MAIN; F2 invalid entry in UPDATE_0/1 -> release the lock, invalid record; F3 no record consumed for a NAK; F4 a duplicate
  ACK (PSN before the head) releases nothing; F5 an ACK releases every entry up to its PSN, one record and one upstream ACK
  each (UPDATE_2, ACK_MORE); F6 RETRANS_1/2 read the next entry only with room in retrans2event and take a waiting insert
  when it is full. HLS: retransmitter II 1, 4.60 ns est. (4.14 before). RDMA_MEM_SHIFT 27 -> 0
  (hw/templates/common/lynx_pkg_tmplt.txt): (vfid|pid|slot) x 4 KiB, <= 32 MiB on the buffer's own channel (axi_mem[0]).
- TB (tb/roce2 run_retransfix*_20261029.sh, run_loomstyle_20261029.sh, run_f6_20261029.sh, run_m33_20261030.sh, MEM_BITS 33
  = the HBM port): the unfixed core freezes at the first forced drop; F1-F6: 1-10 forced drops, 1-8 QPs, overflow with
  lost ACKs all complete, 0 wrong landings, the lossless run cycle-identical to the unfixed core. MEM_BITS 33 with shift
  27: 9,537 wrong landings; with 0: none.
- Hardware (loom-switch-f6m, perf_rdma-f6m; ~/loom-experiments e5_ptdma/20261030_2324_incast2): two E810s sent 60 Gb/s
  each to amy's FPGA port beside rose's U280 traffic, the switch dropped 607,541 frames toward amy; Loom ce_remote --bidir
  16 MiB x 11 and RDMA rdma_mqp 8 QPs both ways completed, 0 wrong words, 57-174 k retransmissions per card, no freeze or
  drain. Without loss: RDMA 8/16 QPs both ways at window 32 16/16 (bidir/20261030_1348_qpw32; perf_rdma-w32 froze 3/16);
  Loom first-after-setup ag 16 MiB at window 32 and unpaced bidir 16 MiB 29/29, no host reset (e5_ptdma/*_lreset3).
- Open: go-back-N collapses under heavy loss (0.04-0.10 GB/s with 120 Gb/s offered into 100); fresh packets interleave
  with retransmitted ones and draw extra NAKs (efficiency). loom-switch-f6m post-route WNS -1.76 ns in the ctrl clock (the
  meta table's per-entry written flags from config_rtl -reset all); perf_rdma-f6m -0.46 (static region only).

## 25. Exact bytes: masked writes, byte-exact gets (2026-12-03)

- Why: a driver reaching a device through Loom needs PCIe's access sizes (jigsaw/DESIGN.md, C1, C2, C5). A beat
  that was not full became 8 B stores and every partly written 8 B word was dropped: a 4 B register write, an MSI
  message and the first and last bytes of an unaligned DMA were lost. A read fetched the whole lines its bytes fall in,
  which reads registers nobody asked for. Reproduced in simulation first: tb_loom_switch_top T40-T42, T47 failed.
- Change (one rule for every window; whole lines keep today's packets):
  - loom_ingress: a partial beat is one masked write, queued with its line in the data FIFO in one cycle. rdma route: a
    128 B message {INLINE_EXP}: header {op WRITE_MASKED 4, len 64; the line's reference; the 64-bit byte mask}, then the
    line. Local route: one write per run of consecutive bytes (loom_mask_run), lowest first, the run's bytes from lane 0,
    tkeep its length, last 1. The 8 B inline store (op 2) is gone; CSR 93 is 0. The W buffer keeps the strobes and their
    all/none flags (computed on the way in, off the data FIFO's write-enable path).
  - loom_rx: lands a masked write as one write per run (last 1, tlast), drops it if its last masked byte is past the
    export or the mask is empty; a masked write to RRET_EXP is a rejected get's completion. Get requests carry bytes, not
    lines (word [63:48]); a get for a switch's read (RRET_EXP) may start at any byte if its lines fit one packet; a get
    into memory must be whole lines. The job carries the first byte's lane as the requester names it.
  - loom_rd: reads exactly the bytes; a realigner puts the shell's packed bytes (tkeep, any DMA split) on their lanes, so
    the answer is the lines they fall in, in the requester's frame (lanes outside the bytes zero). The completion is a
    masked write of 8 B after those lines.
  - loom_read: a read's bytes are from araddr to the end of its last beat (FIXED: one beat's, read once); a get asks for
    exactly the bytes of the reads it holds; WRAP bursts are not served (all ones).
- TB: tb_loom_switch_top T40-T42, T47 pass; T48 (every mask shape, one write per run, both routes, backpressure), T49
  (export bounds), T50 (every load size at every lane; narrow, partial-first, FIXED, WRAP bursts; a chain), T51 (the
  realigner with reads split at the far host's page and every 40 B), T52 (32 narrow loads in flight). tb_loom_ingress
  models masked writes (all 94 runs pass, backpressure found a double queue push, fixed). T43-T46 (ordering, C3/C4) still
  fail: the sequencer and executor are the next step.
- RoCE (examples/09_perf_rdma tb/roce2 run_masked_20261203.sh, the m33 configuration of 24): the new shapes through the
  real stack, each round a WR per QP then a "flag" WR per QP: 4 KiB packets + 128 B masked writes (2 QPs, 64 rounds),
  192 B answers + 64 B get requests (2 QPs, 128 rounds), 4,032 B answers + 128 B (4 QPs, 5 forced drops each way, 184
  retransmissions), 64 B + 128 B back to back (256 rounds): all landed, 0 wrong landings, no stall.
- Open: timing of the realigner (a 1,024-bit byte shifter in loom_rd) and loom_mask_run's run search, to be checked in a
  build; on hardware, QDMA reads and writes shorter than 8 B and at unaligned addresses (jigsaw DESIGN.md U1) and the shape
  in which the bridge presents a CPU load (does arsize carry the load's size?).

## 26. One transmit order, completion-ordered release (2026-12-03)

- Why: PCIe forbids a read's answer and a read request to pass earlier posted writes (jigsaw/DESIGN.md C3, C4;
  measured: the driver saw a completion register before the data in 7, 14 and 2 of 1,000 copies). Reproduced in
  simulation: T43 (loom_rd's answer went out after 1 of 3 packets the device wrote before; sq_wr alternated), T44 (R
  reached the CPU while the data's landing write was still in the shell: last = 0, no completion), T45 (a get passed
  a store whose W came before its AW), T46 (the far host read 8 cycles after the store was posted, completed at +300).
- Change:
  - loom_ingress is the switch's one transmit order (jigsaw 3.2). A get request and a turn of loom_rd are queued only
    once every W beat the bus handed over before them has been taken by the burst stage (32-bit counts of beats handed
    over and taken; a W ahead of its AW included). loom_rd asks for a turn when a job's first packet is buffered; at the
    queue's head the ingress holds rd_turn until loom_rd has sent the job (m_done); sq_wr's alternation is gone
    (sel_rd = rd_turn). A drain ends a turn; rdma_stuck counts loom_rd stuck in its turn.
  - loom_rx releases a read's completion and a get's job through a release queue (8 entries), each once the shell's
    completions (cq_wr, local, dest 1, counted) have reached the writes asking for one before it (jigsaw 3.3). A bulk
    write asks for its completion (last = 1, tlast) unless the next announcement, when the write is first presented
    to sq_wr, is another bulk write; while the posted-ahead queue is full a write waits, so under load the next is
    usually known and the write goes without. No extra write. CSR 206: cycles an answer or a get waited.
- Cost in simulation at zero load (T24): a get +1 cycle to the far host read, +2 from its data to the answer, +1 from
  the answer to R; writes unchanged.
- TB: T43-T46 pass; T53 (the device's switch: 32 bursts, every other with W up to 40 cycles before AW, 8 gets at random
  times, window 4, random acks and backpressure: no answer after a packet whose beats were all handed over before the
  answer's data, by the bench's own times), T54 (the far switch: 60 random messages - bulk, stores, masked writes, gets
  - with late, jittered completions, without and with backpressure: every get's read after the last earlier write's
  completion), T55 (T44 with 0-3 packets and a masked write before the answer). The tests catch the mutations: no
  completion barrier fails T44, T46, T54, T55; no W-beat barrier fails T45, T53. tb_loom_ingress unchanged (94 runs).
- Open: on hardware, the cost of last = 1 (a completion writeback, ~28 cycles a packet) when packets do not queue up
  (to measure: wr 1 MiB x 16, r3); U2 (a completion means the write's TLPs are out) and in-order completions on the
  landing stream; U4.

## 27. Hardware results of 25-26, ORD_CTL, the masked-write run in registers (2026-12-04)

- Image loom-switch-exord (25 + 26, md5 26b72b23, post-route WNS -2.913 ns; worst path loom_ingress o_mask -> the
  local masked-write run search -> the data FIFO's read enable, 20 logic levels; the CMAC's txoutclk went from -0.055
  to -1.164 ns). On amy and rose: every CPU store of 1, 2, 4 and 8 B at every offset lands exactly (f6m: only aligned
  8 B); a guest's stock ptdma driver passes dmatest with MSI-X through Loom (jigsaw/README.md). Two open points:
  - U5 answered no: a CPU load of 1-4 B reaches the switch as a read to the end of its line (loads of the last bytes of
    an export that ends 4 B into a line come back all ones). The bridge's read user bits carry no byte enables (PG302).
  - C3 is not closed on hardware: in 1 MiB device-to-host copies the head register still overtook the data in 1-10 of
    1,000 copies, with relaxed ordering on or off at either U280. Suspected (U4): rose's ingress back-pressures the
    bridge for long stretches (W wait: fifo ~15 M cycles per run), so the device's posted writes wait inside the PCIe
    core while the read completion reaches loom_rd through the H2C engine; the turn barrier (26) counts only beats the
    bus handed over. Or (U2) amy's shell reports a host write complete before its packets are out.
- ORD_CTL (word 216, reset 0; counters 217-219) tells the two apart on hardware: [15:0] a loom_rd turn also waits until
  the bus has presented neither AW nor W for that many cycles in a row (or 2,048 beats came after the turn was
  presented) - the device's switch; [31:16] loom_rx holds an answer or get that many cycles after its earlier writes
  completed - the driver's switch. TB: T56 reproduces U4 (32 bursts backed up on the bus; ORD_CTL 0: the answer goes
  out ahead of some of them; quiet 32: behind all), T57 the delay. remote_ptdma --ord-quiet / --ord-delay set it.
- Timing: loom_mask_run without a shifter (run starts and ends as flags; the first run's bits from x ^ (x - 1);
  1,406,242 masks equal to the old module), and the run computed one state ahead into registers (loom_ingress
  O_RCALC, loom_rx D_MCALC: one cycle per run of a masked write), so the run search feeds only registers.
- Which GPU driver paths depend on the read ordering that is still open (amdgpu, nouveau, NVIDIA's open kernel
  modules): GPU_DRIVERS.md.

## 28. Read-ahead: a new stream does not wait for the last one's blocks (2026-12-04)

- Hardware (exord, get_bench --dma-reps 100, ~/loom-experiments/ra64k): PTDMA copies of 64 KiB through a window are
  bimodal, 14.6 us or 22.4 us (16 KiB: 10.6 or 17.6 us); the difference is one get round trip. Back to back, under
  10% are fast; with 30 us between copies (--dma-gap 30) all are (64 KiB 14.67 us). The old image f6m measured
  22.28 us on 2026-11-11; the 4.43 GB/s baseline of 2026-10-30 was the fast mode.
- Cause: a stream fetches up to 32 pages ahead (16 at its start, doubling), so a 64 KiB copy ends with ~30 blocks out.
  The next copy's first read drops the stream, and a new stream started only once every old block had arrived (17).
  When they had not by the time the next copy's reads entered its second page, read-ahead began a page later, and that
  page waited a round trip. Capping the ramp at 16 pages made 64 KiB fast but 16 MiB copies 23% slower.
- Change (loom_read): a new stream starts once every block the dropped stream's attached reads need has been
  requested. The dropped stream's blocks stay in the ring as old entries (n_old) right before the new stream's: the
  new stream maps page p to ring entry p mod 32 + s_off, its first page to the entry after the last held one; the old
  entries are given back in ring order as their answers land and their attached reads are answered, and the new
  stream's own pages only after them (answers from two far sides can arrive out of order); every room check counts
  both (span_left = 32 - n_old pages, one comparison each). Blocks a new stream asks for while the ring is full wait
  for an entry; a read that would need one waits (a_hold), as before. RD_CTL[10] restores the old rule exactly (page p
  in entry p mod 32); get_bench --ra-drain sets it, test_image.sh step ra measures both.
- Simulation (tb_loom_switch_top): the network as a timed wire (each rdma packet back into loom_rx after a fixed
  800-cycle one-way delay, 48 B a cycle each way, in arrival order; the far side by the host-read mock). T58: a copy
  engine (256 B reads, 32 in flight) makes 4 copies of 64 KiB, 256 KiB apart, with a gap after each, 7 gaps, both
  rules, every byte checked. An isolated copy takes 3,359 cycles (13.4 us; hardware 14.6). Old rule: 5,080-6,346 for
  gaps up to 2,000 cycles (hardware 22.4 us), one of three fast at 3,000, all fast at 6,000. New rule: 4,538-4,618 at
  gap 0, 4,038 at 500, 3,538 at 1,000, within 20 cycles of isolated from 1,500. Bound (checked, new rule): a copy takes
  at most the isolated time plus the link time of the blocks the last copy still had out when it ended, less the gap
  (+64 cycles): B x 4,096 B / 48 B per cycle - gap, B = 30 here, 2,560 cycles. Reason: the new copy's requests leave
  when they would alone, and its answers can only queue behind the old blocks on the in-order return link. The
  measured cost is about half the bound (the old blocks are partly in before the new answers are due); the old rule
  exceeds the bound at every gap below 6,000 cycles. Prediction for hardware: the bench's gap between copies (~10 us,
  where the old rule is occasionally fast) is above 1,500 cycles (6 us), so back-to-back 64 KiB copies should take the
  isolated time (~14.6 us, ~4.4 GB/s; 16 KiB ~10.6 us).
- Hardware (image loom-switch-ra, 933cb4be, md5 a74b4478, WNS -1.298 ns; test_image.sh step ra, 100 copies back to
  back, test_image/20261204_2157_loom-switch-ra): 64 KiB median 14.64 us with the new rule, 21.57 us with RD_CTL[10];
  16 KiB 10.66 and 17.38 us, as predicted. The regression against the ord image: PTDMA reads of 64 KiB 3.03 -> 4.53
  GB/s, nothing worse. Same on c3 (29): 14.63 / 21.58 us and 10.74 / 17.45 us.
- T59 (new rule): (a) T36 (a): the next stream starts while the old blocks are out, in the two entries after them,
  answers replayed last first; (b) 30 old blocks out: the new stream gets the 2 free entries, a read of its third page
  waits until old entries are given back; (c) a full ring: no start until it empties; (d) T33 (pages wanted by
  attached reads not yet requested): no start until they are requested; (e) an old block's answer held back (a second
  far side): the new stream's first page is given back only after it, and the ring ends empty. T26-T38 run with
  RD_CTL[10]. Mutations, each caught: entries p mod 32 under the new rule (hang), start without the room check
  (hang), attach or prefetch without the old entries (wrong data; hang), old entry given back with reads attached
  (reads never answered), the stream's pages given back before the old entries (T59 e: an entry never returns), old entries
  not counted at a start (wrong data), start before the wanted pages are requested (T59 d: wrong data).
- Open: interleaved streams that each read a page or more at a time now restart without waiting, so their unused
  blocks cost link time; the ring's 32 entries bound it, and RD_CTL[10] turns it off.


## 29. A host write is done when the QDMA has written it, not when it accepted it (C3, 2026-12-04)
- Symptom (ord image, test_image 20261204_1307): a 1 MiB PTDMA copy into amy's memory, the driver polling PTDMA's head
  register through Loom, saw the head say done before the data had landed in 28 of 30,000 copies (always the last
  words, late by p50 1.15 us, max 8.49 us; never lost). A device-written flag (0 of 30,000) and MSI-X (dmatest) never.
- Cause, by ORD_CTL (section 27): rose's quiet-bus wait (64 or 1024 cycles) did not help (13, 12 of 30,000); amy's
  release delay did (500 cycles: 2, late 0.32 us; 5000: 0). So amy: loom_rx releases the register read's answer once
  the shell reported the earlier last=1 data writes done, and Coyote's U280 QDMA static reported done on
  axis_c2h_status, which PG302 (v3.0, Table 48) defines per descriptor as "accepted" (not dropped). The data could
  still be inside the QDMA's C2H engine while the answer left through the bridge (CC), so the answer overtook it.
  PCIe ordering (a completion does not pass a posted write) only holds once both are in the PCIe core.
- Change (static region, needs a static build): cr_pci_qdma.tcl exports axis_c2h_dmawr_cmp (Table 49: the last write
  request of a packet got its write completion, one pulse per packet, no queue ID; a plain pin, its bus interface
  needs SOFT_NIC); static_top wires it; qdma_wr_wrapper DONE_ON_WRITE = 1 gives done on it. The k-th pulse is the k-th
  accepted packet (the wrapper feeds the C2H engine one packet at a time): a FIFO of the accepted packets' channels
  and a count of unpaired pulses pair them, in either order; a dropped packet gets neither; at most N_OPEN = 64
  packets are open (no command is issued beyond that). The Versal template ties the pulse to 0 (DONE_ON_WRITE 0).
- Test: hw/tb tb_qdma_wr_done (scripted QDMA model: status then pulse, both in one cycle, pulse then status, 16
  statuses then 16 pulses, 8 pulses then 8 statuses, drops, the 64 limit) PASS; mutations caught: done straight on
  the pulse, no N_OPEN gate, dropped packets pushed, pairing without the pulse count, drops not released.
- Not simulated with the QDMA IP: Vivado 2023.2's QDMA example (stock too) hangs at t=0 in xsim; the 2025.1 example
  (QDMA 5.1 on the VU37P, the U280's die) runs but grows memory by ~1 GB per minute once the queues are set up and
  was stopped at 40 GB (qdma_sim/ex_c3_25, c3_src/: Coyote's wrapper on the IP with the driver's queue setup).
- Every Coyote host write now completes a little later (the write completion instead of the acceptance); check host
  write bandwidth in the regression. Hardware check: test_image.sh ORD_AB=1 ORD_N=30000 (polled head: expect 0).
- Hardware (image loom-switch-c3: f2f8eb28 static and shell, md5 d9c55ee7, WNS -1.152 ns; test_image/
  20261205_0231_loom-switch-c3): the polled head was ahead of the data in 0 of 30,000 copies with ORD_CTL 0 (ord image:
  28), and 0 with every ORD_CTL setting; a device-written flag 0 of 30,000. Host write bandwidth unchanged (landing of
  1 MiB x 64: 12.0-12.4 GB/s); the regression against loom-switch-ra flags one metric, 4 KiB ping-pong 6.7% faster.
  PTDMA, irq and the VM (stock driver, dmatest 16 KiB and 1 MiB) pass. c3 is the standard U280 image since
  2026-12-05 (`~/loom-experiments/images.sh`; its static is build_loom.sh's STATIC_PATH, 63ce9966); test_image.sh
  now reports a head or flag seen before its data as ORDER FAIL.

## 30. A large uwin: the uwin is the upper half of the bypass BAR, BPSS_BAR_BITS (C6, 2026-12-05)
- Why: a window is a range of the uwin, and the uwin was 128 MiB per host (jigsaw/DESIGN.md C6). A GPU's VRAM
  aperture alone is 256 MiB or more (amy's side), and a VM's guest RAM, which the device reaches through rose's uwin,
  was limited to 126 MiB (jigsaw/sw/src/vm_proto.hpp).
- What set 128 MiB: the static (QDMA BAR4 256 MB, axi_main's segment 256M, axi_main addresses cut to
  AXI_BPSS_BAR_BITS = 28 bits in static_top); the shell (cr_ctrl.tcl: the uwin segment at 0x0800_0000, 128 MB); the
  switch (UWIN_BITS 27; TBL_USTART 27 bits; window lengths and window offsets in LEN_BITS, Coyote's 28-bit transfer
  length, so a window over 256 MiB would have lost its offsets' upper bits); the driver (VFPGA_UWIN_OFFS/TOTAL
  128 MB; the BAR length clipped to INT_MAX).
- The hosts' limit: amy and rose give the U280's root bus (0000:e0) 512 GiB of 64-bit MMIO (/proc/iomem: amy
  0x481_3020_0000-0x501_301f_ffff). A BAR is aligned to its size, so 256 GiB (at 0x4c0_0000_0000) is the largest
  BAR4 that fits; 512 GiB does not. The QDMA offers BAR sizes of 4-512 KB, MB or GB (no 1 or 2 GB).
- Change, one parameter: CMake BPSS_BAR_BITS (default 28 = the old layout; 28, 29, 32-39; other than 28 only for
  the U280 QDMA static). It sets lynx_pkg's AXI_BPSS_BAR_BITS, the QDMA's BAR4 and axi_main's range
  (cr_pci_qdma.tcl), and the uwin in the shell: the BAR's upper half, [2^(b-1), 2^b), split between regions
  (cr_ctrl.tcl). A shell must be built with its static's value. The switch takes UWIN_BITS = AXI_BPSS_BAR_BITS - 1
  (vfpga_top): window offsets have UWIN_BITS bits, lengths UWIN_BITS + 1 (a window may be the whole uwin), ends
  UWIN_BITS + 2 (loom_table, loom_ingress, loom_read, loom_ctrl TBL_USTART and TBL_LEN); transfer lengths stay
  LEN_BITS. The driver takes the uwin as the upper half of the bypass BAR from its real length (the old layout
  results), maps only the first 128 MB (the shell's registers, VFPGA_SHELL_KMAP) into the kernel, and maps the uwin
  from an offset on request (mmap MMAP_UWIN_AT + page offset; cThread::mapUwinAt), so a window high in a 128 GiB
  uwin is mapped without page tables for everything below it. Tools: loom_switch::uwin_bytes() (sysfs);
  loom_bigwin and regress.sh step W.
- Simulation: hw/tb/shell_ctrl_uwin (run.sh <regions> <bits>; the generated shell_ctrl block design): 28, 33 and 38
  bits pass, and 38 with two regions; above 28 bits, 0x0800_0000 and the page below the new uwin get DECERR.
  hw/tb run_tbs.sh (BAR_BITS=n runs with a copy of the package): all four TBs pass at 28 and 38 bits; new
  tb_loom_switch_top T60: local windows high in the uwin and longer than 2^28 B (first, last and 2^28 + x lines, a
  window ending where the next starts), a line below a window going nowhere, rdma bulk and a masked store 2^28 + x
  into a window, reads at a window's end and 2^28 + x in (one get each, the far reference checked) and 8 reads with
  read-ahead on from there. Mutations at 38 bits, each caught by T60: window offset in loom_ingress (s3_off) or
  loom_read (a_off) back to LEN_BITS, the table's end at LEN_BITS + 1, TBL_USTART at 27 bits, TBL_LEN at LEN_BITS;
  loom_table's e_len at LEN_BITS is not (it feeds only the unused aperture output lu_len). The QDMA itself cannot be
  simulated (29); its configuration validates (Vivado 2023.2 block design, 0 errors) with BAR4 256 GB, 8 GB, 256 MB.
- Builds: static + shell with BPSS_BAR_BITS 38 (BAR4 256 GiB, uwin 128 GiB) and, in case a host's BIOS cannot place
  that, 33 (8 GiB, uwin 4 GiB). On the hosts the root port's window was sized at boot for 256 MB, so the first setup
  with a larger BAR4 may need one warm reboot with the image on the card.
- Hardware (image loom-switch-w38: Coyote 9eea0e10, static + shell, md5 aeea6e1f, post-route WNS -0.909 ns; w33 built
  too, md5 02782f82, WNS -1.237, unused). The first setup left BAR4 unassigned on both hosts (the root ports' windows
  were sized at boot for 256 MB); after one warm reboot each, with the image on the card, both BIOSes placed BAR4,
  256 GiB, at 0x4c0_0000_0000, and later setups keep it. The driver reports the uwin: 128 GiB at BAR offset
  0x20_0000_0000. test_image.sh (test_image/20261209_2112_loom-switch-w38, against c3 20261205_0858): 0 failure lines.
  Step W: window 1 (512 MiB) at the uwin's top, 0x1f_e000_0000, and at 0: loads at 7 points, among them both sides of
  2^28, stores and a 16 MiB bulk write across 2^28 all exact. Every other step unchanged from c3 (PTDMA window reads
  64 KiB 14.62 us, 16 MiB 11.86 GB/s; PTDMA, ordering, irq, VM dmatest 16 KiB and 1 MiB). Two programs had the old
  offset BAR4 + 0x0800_0000 built in (a hole on w38): ptdma_q (get_bench --ptq timed out on the first run) and
  uwin_ptdma; both now take the BAR's upper half (abf3a508).
- Open: the jigsaw VM (vm_proto.hpp maps 128 MiB of rose's uwin, guest RAM at most 126 MiB, and QEMU places guest RAM
  above its low-memory split at a file offset other than the guest physical address); Coyote's TLB capacity for large
  exports (huge-page TLB 2^9 sets, 2 ways).

## 31. A 64 GiB window: the shell drops write requests behind a stalled data path (step H, 2026-12-10)
- Why: an H200's BAR2, resized to 64 GiB (jigsaw/DESIGN.md 11), is one window of half of amy's 128 GiB uwin; the
  largest window tested before was 512 MiB (step W). regress.sh step H (not in the default STEPS): loom_bigwin with
  rose exporting 64 GiB of huge pages (`--len 64G`) and amy mapping the window through its own fd at MMAP_UWIN_AT +
  offset as loom_vfu does (`--raw`), points on both sides of every power of two from 2^28 to 2^35.
- Run (`~/loom-experiments/jigsaw/20261210_114318_bigwin64`, image w38): rose's export 64 GiB in 4.8 s, amy's mapping
  of the 64 GiB window 0.37 s. Window at the uwin's top: loads at all 27 points right, all 64 B line stores landed;
  of the 4 B stores the first 12 landed, the 13th (window offset 2^31 + 0x44) and every write after it did not (the
  16 MiB bulk too), and at offset 0 every load returned all ones. amy then went down (hard reset, no pstore record,
  its journal ends at the probe's start; its U280 came back off the bus). rose: 0 PSN drops, 0 retransmissions.
- Cause: rose's counters, read in the wedged state before its re-setup (`rose_csrs_*_wedged.txt`): loom_rx had
  landed 362,759 writes (36 = 112 + 113, each request taken by sq_wr before its beat), the MMU had taken 362,745
  (124 = 122 = 135); in a healthy step W the two move together (498,679 each, `20261210_123327_stepw_counters`). So
  14 masked writes left Loom but never reached the MMU, and nothing waited at the MMU's input (123's longest run
  9,066 cycles) or in the credit stage (129, 130: 0). The shell's dest_req_arb (user_wrapper, local_credits_host_wr
  with EN_CRED_LOCAL) passes a request on only while the data mux's queue of beat counts (N_OUTSTANDING_REGION, 32)
  has room, but gave the credit stage ready regardless: with 32 writes waiting behind a stalled host data path the
  next one was taken and dropped, and its beat stayed in the dest FIFO to go out as a later request's data. On rose
  the 64 GiB export (far past the huge-page TLB's reach) page-faulted on nearly every point; during a fault the MMU
  keeps taking requests but their data waits, so after 19 line writes and 12 stores the queue was full. The pages
  in one TLB set (offsets 0, 2^30, 2^31) were a coincidence. amy's reset is not explained (its stores stalled once
  rose stopped acknowledging; amy crashed without a record).
- Simulation: hw/tb `tb_shell_cred_wr` (local_credits_host_wr from the shell's RTL, stand-ins for the register-slice
  IPs, loom_rx's traffic, an MMU that takes requests while m_axis is held). Unchanged RTL: step H's 45 writes with
  the data side held, 33 reach the MMU; 60 on both dests, 33 and later requests carry earlier writes' beats; 2,000
  random writes with random stalls, 519. Fix (`hw/hdl/user/dest/dest_req_arb.sv`: ready only when the beat count is
  queued too): all four cases pass (45, 45, 60, 2,000 requests and every beat right). Mutation: valid not gated by
  the queue (a request without its beat count) -> 39,942 requests for 45, caught. dest_req_card_arb has the mirror
  image (it would drop the beat count) but nothing instantiates it.
- Hardware (image loom-switch-w38arb: Coyote 8eddad02, shell only on the w38 static, md5 bea33f86, post-route WNS
  -1.157 ns, WHS 0): test_image (`test_image/20261210_2049_loom-switch-w38arb`, against w38 20261209_2112): 0 failure
  lines; regress PASS, one metric to CHECK (pingpong 4096 B p50 6.5% faster); PTDMA, order, irq and VM steps pass
  (the 4 GiB guest with 8 threads 8,000 copies, 0 failed). Step H at 4 GiB (`20261210_205812_steph_4G`) and at
  64 GiB (`20261210_205845_steph_64G`, the run that lost 14 writes): LOOM BIGWIN PASS, every load, store and the bulk
  right at both window positions; rose: loom_rx forwarded 483,671 writes and the MMU took 483,671 (none lost)
  through 42 page faults; both hosts up, no kernel errors. Step H stays out of the default STEPS for its run time
  (64 GiB of huge pages on rose); `H_LEN` sets its size.

## 32. 1 GiB huge pages: the MMU's TLB covers the whole uwin (2026-12-10)
- Why: Coyote's huge-page TLB holds 1,024 entries (TLBL_S 9: 2^9 sets, TLBL_A 2 ways). With 2 MiB pages it covers
  2 GiB, and the driver preloads only a mapping's first 256 huge pages (MAX_N_MAP_HUGE_PAGES, 512 MiB). The GPU's
  exports are far larger: the H200's BAR2 at 64 GiB on rose, the guest's RAM at 48 GiB on amy (the GPU's DMA). Past
  the reach every new 2 MiB page faults; on rose in step H 26 faults took 209 us on average from the interrupt to
  handled (125-603 us), and that vFPGA's writes (or reads) waited meanwhile (section 31). Pages 1 GiB apart share a
  set, so three busy ones evict each other.
- Change: the shell built with TLBL_BITS 30 (Coyote's CMake option; build dec10_arb1g, image loom-switch-w38arb1g,
  the w38 static unchanged: the page size lives in the shell's MMU and its config register, shell_slave). 1,024 x
  1 GiB = 1 TiB, more than the 128 GiB uwin: any export that fits a window stays mapped, preloaded up to 256 GiB per
  mapping. The driver reads the page size from the shell (sysfs cyt_attr_cnfg "tlb hugepage page size").
- Every huge-page buffer the switch maps must have the shell's page size: the driver maps hugetlb memory one large-TLB
  entry per large page, with the physical address of its first 4 KiB page, so 2 MiB pages under a 1 GiB-page shell
  would be mapped as 1 GiB physically contiguous (wrong translations, no error). The driver now refuses a hugetlb
  mapping whose page size is not the shell's (driver/src/vfpga/vfpga_gup.c, owner OK 2026-12-10). getMem(HPF) takes
  the shell's size already; loom_vfu and ce_colln put their files on the hugetlbfs of that size
  (loom_switch::huge_dir: /dev/hugepages for 2 MiB, /dev/hugepages1G for 1 GiB), in whole pages, and loom_vfu checks
  the file system's page; run_vm.sh rounds the guest's RAM up to whole pages (120 MiB -> 1 GiB); BAR imports are
  reserved 1 GiB-aligned (reserve_va), so the driver can coalesce a BAR's pages into 1 GiB entries;
  setup_loom_hosts.sh gives the hosts of a 1 GiB-page image a pool (HUGE1G_PAGES, default 192 = 192 GiB, from free
  memory; the 2 MiB pool stays) and /dev/hugepages1G. Buffers mapped only through vfio (remote_ptdma's raw
  MAP_HUGETLB ones) are not the switch's and keep 2 MiB pages.
- Trade-off: BARs under 1 GiB (the H200's BAR0 16 MiB and BAR4 32 MiB; PTDMA's) take 4 KiB entries in the small TLB
  (4,096 entries, 16 MiB); only the pages in use need entries.
- Hardware (image loom-switch-w38arb1g: Coyote 8eddad02 with TLBL_BITS 30, shell only on the w38 static, md5
  10e22e59, post-route WNS -1.671 ns (w38arb -1.157), WHS 0). setup_loom_hosts.sh gave amy and rose 192 x 1 GiB pages
  and /dev/hugepages1G. test_image (`test_image/20261210_2303_loom-switch-w38arb1g`, against w38arb 20261210_2049):
  0 failure lines; regress PASS, no metric to CHECK; PTDMA, order, irq and VM steps pass (the VMs' RAM in
  /dev/hugepages1G; the 4 GiB guest with 8 threads 8,000 copies, 0 failed); no tool's mapping refused (dmesg).
  Step H at 64 GiB (`jigsaw/20261210_231554_steph_64G`): LOOM BIGWIN PASS, every load, store and the bulk right at
  both window positions; rose: loom_rx forwarded 466,729 writes and the MMU took 466,729; 0 page faults (42 with
  2 MiB pages, `20261210_205845_steph_64G`); cycles a write waited at the MMU's input (word 123) 339 (57,840). Word
  126 counts every MMU interrupt: its 2 here (44 with 2 MiB pages) are the invalidations of the unmap at the end.
  GPU guest of 48 GiB through Loom with PTDMA (jigsaw/DESIGN.md 12): `jigsaw/20261211_065115_vm_check` 14 RAM
  regions ok, 0 MISMATCH, torch and vLLM import; dmatest (1,000 copies of 1 MiB) three times
  (`20261211_065208`, `_065311`, `_065340_vm_dmatest`): 0 failed each, 597, 590 and 634 MB/s (one run with 2 MiB
  pages on w38: 676 MB/s, `20261210_114027_vm_dmatest`; the 1 GiB guest's 1 MiB dmatest in test_image ran 894 MB/s
  here and 595 on w38arb, so single runs vary more than these differ). 0 page faults on amy and rose in all of it.
- loom-switch-w38arb1g is the standard U280 image since 2026-12-11 (owner; `~/loom-experiments/images.sh`, the
  default IMG of the jigsaw scripts and of scripts/fpga/test_build.sh; w38 before).

## 33. Payload taken for a packet header: the lost beat in long GPU streams (2026-12-16)

- Seen: an MI210 streaming 64 MiB rounds through the window to another server lost one 64 B beat in the second round. From
  then on the receiver's data was one beat out of step with its headers and every masked write was dropped, until its
  card was programmed again; no retransmission, no PSN drop, every packet acknowledged.
- Cause: `hw/hdl/network/rdma/read_request_trimmer.sv` (the sender's transmit path, before the ICRC) cuts the padding beat
  off the read requests the HLS core sends. It knew a read request by bytes 0-1 = 45 02 and byte 28 = 0c of ANY beat. A
  payload beat with those bytes (one in 2^24 of random data) ended its packet there and the rest was dropped. The receiver
  checks no ICRC (`DISABLE_CRC_CHECK`) and takes the length from the header, so it acknowledged the short packet. In a
  packet's last beat the match dropped the next packet instead: a retransmission, or a connection that hangs when the
  resent packet is dropped again.
- Fix: the test looks at a packet's first beat only, and the block's state moves only with a beat that is taken (before, a
  read request that met a stall was lost; Loom sends none). `ack_gap_enforcer.sv` (receive path) had the same test for ACKs
  (byte 28 = 11) and held payload back for GAP cycles; same fix.
- Simulation: `examples/09_perf_rdma/hw/tb/roce2`: `run_firstbeat_20261216.sh` (two nodes, the bytes planted in the payload)
  and `run_header_blocks.sh` (the two blocks alone, random packets and stalls); both fail with the old blocks
  (`rtl_anybeat/`). `run_masked_20261203.sh` gives the same cycles as before the fix.
- On amy -> rose without a GPU: `sw/src/loom_scatter.cpp` (`--mode dma` = the GPU's scattered 256 B; `--magic only` = only
  rounds whose data holds the bytes: fails in its first round on loom-switch-w38arb1g, `~/loom-experiments/lost_beat`).
- Hardware (image loom-switch-w38hdr1g: Coyote 821c5010, TLBL_BITS 30, shell only on the w38 static, md5 a0a11524,
  post-route WNS -1.177 ns, WHS 0): loom_scatter 1,000 rounds of 64 MiB, 400 of them with the bytes in every round, DMA
  engines and CPU stores: 0 wrong words, 0 retransmissions. test_image against w38arb1g: regress, ra, ptdma, order and
  irq pass; the VM steps pass with the patched guest driver (80,000 + 10,000 copies, 0 failed; the stock one failed 1 of
  8,000, jigsaw/DESIGN.md C7). 4 KiB CPU-store ping-pong p50: 13.9-18.4 us on the old and on the new image (A B A, 4 runs
  each), 10.5 us earlier that night and 9.3 us on 2026-12-10: the hosts, cause not looked for.
- loom-switch-w38hdr1g is the standard U280 image since 2026-12-17 (owner; `~/loom-experiments/images.sh`, the default
  IMG of the jigsaw scripts and of scripts/fpga/test_build.sh; w38arb1g before).

## 34. A GPU's copy engine writes the window, started by the GPU (2026-12-17)

**Problem.** A GPU kernel's own stores reach the window as scattered 256 B bursts. The ingress merges only bursts that continue
each other, so each becomes a packet of 258 B on average, and the ack window (counted in packets, rdma_flow stops at 32) then
limits a 64 MiB stream to 0.87 GB/s.

**Decision.** For bulk data the kernel does not store the data itself. It writes copy commands into a queue of its own and rings
the queue's doorbell; the GPU's copy engine (SDMA) reads GPU memory and writes the window in order, and the ingress merges that
into 4 KiB packets. No change to the switch, the driver or ROCm. Code: `gpu/gpu_sdma.cpp` (modes `local`, `net`, `pair`, `many`, `xchg`).
- The queue comes from KFD's ioctls: `CREATE_QUEUE` (SDMA), and the process's doorbell page allocated and mapped for the GPU
  (`ALLOC_MEMORY_OF_GPU` with the doorbell flag). ROCm 6.3.3 offers no interface for it; AMD's libraries do the same from ROCm
  7 on (rocSHMEM `src/sdma`, whose packets and order of steps this follows). The window is mapped for the GPU as before.
- A transfer = COPY_LINEAR packets, then a FENCE packet that writes the 4 B flag through a second window; then the write
  pointer and the doorbell, a system-scope fence before each.
- The command ring is in coherent host memory. It must be written with plain stores and one fence: with volatile stores the GPU
  waits for every 4 B (a packet took about 5 us, 4 KiB copies 0.86 GB/s instead of 8.48).

**Results** (HACC, MI210, U55C, HACC's switch; every word checked, 0 wrong; runs `~/loom-experiments/hacc/20261217_122727_reads_sdma`
and `20261217_124048_sdma_pair`). 64 MiB streams from data already in GPU memory, time until the echo is back:

| Target | GPU stores | GPU-started copy engine, 1 MiB copies | 4 KiB copies | CPU-started copy engine |
|---|---|---|---|---|
| another server's host memory, ack window 32 | 0.87 GB/s | 12.00 GB/s | 8.48 GB/s | 12.02 GB/s |
| the same, ack window 16 | 0.44 GB/s | 6.51 GB/s | 5.32 GB/s | - |
| another GPU's memory over the network, ack window 16 or 32 | - | 12.1 GB/s | 5.1-7.1 GB/s | 12.16 GB/s |

The GPU-memory stream runs 16 times over 4 MiB. Both GPUs and both cards sit in one server there; the data goes out to the switch
and back. Single transfers of 1 MiB into the other GPU: 106 us until the echo is back, against 735 us one way with stores.
Small messages to the other server's host memory, round trip with a CPU echo, p50: up to 4 KiB about 20 us against 17-18 us with
stores; 16 KiB 21 against 28 us, 64 KiB 29 against 92 us. So stores up to about 4 KiB, the copy engine above.

**Reads** (`gpu_sdma read` / `readgpu`, the same day: the GPU reads through the window into its own memory). Stores both ways are checked
before the first read: a read on a dead link can take the host down. Copy engine started by the GPU, p50, 0 wrong words:

| Read from | Ack windows | 64 KiB | 1 MiB | 64 MiB |
|---|---|---|---|---|
| another server's host memory (round trip 13.6 us) | 16 | 38 us | 5.6 GB/s | 6.5 GB/s |
| the same | 32 on both sides | 38 us | 7.9 GB/s | 10.3 GB/s |
| host memory behind the other card of the same server (round trip 8.3 us) | 16 | 27 us | 9.6 GB/s | 11.9 GB/s |
| the other GPU's memory behind that card (9.1 us) | 16 | 29 us | 8.4 GB/s | 10.0 GB/s |

All of them cross HACC's switch. Without read-ahead 0.63 GB/s (1.06 behind the other card); the GPU's own loads 0.3-0.4 (0.75-0.85).
PTDMA on amy reads rose at 11.86 GB/s (16 MiB) and 4.5 GB/s (64 KiB): the same at large sizes, faster at small ones.

What limits a GPU's reads (`gpu_sdma diag`, `readlim`; runs `20261217_130156_read_limits`, `20261217_143214_new_image`):
- Not the sockets and not the engine. Both MI210s sit on socket 0, both U55Cs on socket 1; still the GPU reads a window the card answers
  itself at 12.7 GB/s (its PCIe link), with 1, 2 or 4 copy queues, and host memory of either socket at 21-28 GB/s.
- One 8 B load to the other server: 2.4 us GPU and its own card, 10.1 us network, 1.1 us the far host's memory (a load the near card
  answers, one the far card refuses, a real one). Busy cores on the far server change nothing.
- **The reader's own ack window.** Every get request is a packet in it: 16 requests x 4 KiB per ~10 us = 6.5 GB/s, and the requests waited
  for the window 95 % of the time. 24 gives 9.2 GB/s, 32 and more 10.3. Both sides need 32 on long round trips (TX_CTL; 16 after reset).
- Then the pages read ahead: rate = pages x 4 KiB / round trip (16 pages 5.5 GB/s, 32 pages 10.3). More than 32 needs a deeper ring
  (N_BLK), a hardware change.
- One stream only: two or four copy queues reading different places at once drop to 1.3 GB/s, because each breaks the other's read-ahead.

**Many GPU threads, one queue** (`gpu_sdma many` / `manygpu`; runs `20261217_150901_default_image`, `20261217_163000_pair_repeats`). Each
thread sends messages of its own: it takes ring space with an atomic add and writes its COPY_LINEAR there; the packets are handed to the
engine in ring order. GPU 0 to / from the other server's host memory, ack windows 32, median of 5 runs, 0 wrong words:

| Message | 64 threads, each rings for its message | 64 threads, one rings for the work-group | 1024 threads, one ring per group of 64 |
|---|---|---|---|
| write 256 B | 0.04 M/s | 6.5 M/s = 1.7 GB/s | 7.6 M/s = 1.9 GB/s |
| write 4 KiB | 0.04 M/s = 0.18 GB/s | 2.5 M/s = 10.4 GB/s | 2.5 M/s = 10.2 GB/s |
| write 64 KiB | 2.9 GB/s | 11.9 GB/s | 11.9 GB/s |
| read 4 KiB | 0.18 GB/s | 8.7 GB/s | 5.0 GB/s |
| read 64 KiB | 2.3 GB/s | 10.2 GB/s | 9.6 GB/s |

- One doorbell per work-group. Doorbells must be rung in ring order, so threads that each ring for themselves take turns (3.5 us a turn
  with one thread, more with more threads waiting). Such threads must also sit in work-groups of one: lanes of a wave run in lockstep, and
  the one whose turn it is would wait for the others for ever.
- No NOP between copies: the engine then finishes each copy before it starts the next (4 KiB writes 2.2 GB/s instead of 10.4, 64 KiB
  reads 1.7 instead of 10.2). Packets stay 28 B; NOPs only at the ring's end.
- Into / from the other GPU's memory (3 runs): 4 KiB writes 10.0 GB/s and reads 8.3 with 64 threads, 64 KiB 11.4 and 9.8.
- 4 KiB reads from several work-groups at once are slower (5-6 GB/s): their places are far apart, which disturbs the read-ahead.

**Both ways at once** (`gpu_sdma xchg`, run `20261217_154216_both_ways`, 3 times): GPU 0 and GPU 1 write into each other's memory over the
network at the same time, each with its own card. 64 MiB: 10.35 GB/s in each direction (one way 12.2); 4 MiB 9.8, 1 MiB 8.6 (11.8), 64 KiB
3.8 (4.9). 0 wrong words, 0 retransmissions. What takes the last 15 % was not looked for.

**Repeats** (5 runs to the other server, 3 x 2 between the GPUs, image w38hdr1g2 on every card): the rates above hold within 1 %, but for 4 KiB
copies by one GPU thread: 7.1 GB/s, not 8.48 (that was the program's first version; one thread needs a good part of that time to write the
16,384 commands, and more arithmetic per command came in later, not checked as the cause). With ack window 16, 4.7 instead of 5.32.

**Not done.** More than one queue for writes; a full-ring check (the test keeps a round below the ring's size); the CPU-rings fallback
(`gpu+cpubell`) was not needed and has not run.

## 35. Registers directly across two dies: wrong read bits of a U55C image (2026-12-17)

- Seen: the U55C image loom-u55c-w38hdr1g (md5 10f64fe0, incremental placement) answered reads of host memory with a 1 turned into
  a 0 in line bits 54, 55, 57, 310, 311, 313, about half the time.
- Cause: three registers of the PCIe block's read data (`rc_intfc_mod/core_rc_tdata_reg_*_user_clk_reg[150|151|153]`, 500 -> 250 MHz)
  sat in LAGUNA RX sites, fed straight from LAGUNA TX sites of the other die. On the card they always gave 0. Vivado's timing
  accepts the paths; why the data never arrives is not known.
- The same code placed without such registers, loom-u55c-w38hdr1g2 (md5 4680ce59, build dec17_u55c_opt2), reads right. It is the U55C image to use.
- The build stops on it now: `scripts/impl/check_die_crossings.tcl`, called by `pnr_shell.tcl` for the U55C after placement and
  again after routing. A direct crossing into the PCIe block is an error; one elsewhere is only listed (the working image
  of 2026-12-11 has one in the shell's control registers). Tried on both builds: it stops the first and passes the second.
- A routed design that fails is saved as `shell_routed_die_crossings.dcp`, so that the next `make bitgen` does not write its bitstream.

## 36. All-reduce of two GPUs, run by the GPUs (2026-12-17)

`gpu/gpu_allreduce.cpp`: each GPU has a vector of floats, both end with the sums. One kernel a side does all of it with the copy queue of
section 34; the CPU only starts the kernel. GPU r owns half r of the vector:
1. it sends the other half of its numbers to the other GPU's scratch memory;
2. it adds what arrives in its own scratch to its own half;
3. it sends its own half, now sums, into the other GPU's vector.

The halves are cut into chunks (256 KiB) that overlap: a chunk is added and sent back as soon as it is there. Behind each chunk the copy
engine writes a flag, into the same GPU memory as the data, so the flag cannot arrive first. Pieces up to 4 KiB go out as the GPU's own
stores. The card's TLB reaches 16 MiB of GPU memory (4 KiB pages), so vectors over 8 MiB stay in plain memory and pass through 16 slots of
256 KiB a step; chunk k + 16 leaves only when slot k is empty on both sides.

Results (two MI210s and two U55Cs in one HACC server, data through HACC's switch; image w38hdr1g2, ack windows 32; median of 3 runs on both
sides, best chunk size; run `20261217_155501_allreduce`; "CPU" = the same copy engine rung by the CPU, a kernel launched per addition):

| Vector | GPU runs it | CPU runs it |
|---|---|---|
| 8 B | 17.9 us | 33.4 us |
| 4 KiB | 20.0 us | 35.5 us |
| 64 KiB | 39 us | 45 us |
| 256 KiB | 55 us | 67 us |
| 1 MiB | 127 us, 8.3 GB/s | 138 us, 7.6 GB/s |
| 8 MiB | 848 us, 9.9 GB/s | 856 us, 9.8 GB/s |
| 64 MiB, 256 MiB | 10.1 GB/s | not measured |

GB/s = vector size / time. A GPU sends and receives one vector's worth of data per all-reduce, so the limit is the rate of both ways at once,
10.35 GB/s (section 34). Every sum is checked by the kernel in every round, with new numbers each round.

What it took:
- **Done means both directions.** A side may give its vector back only when the other's sums are there and its own last copies have been read
  out of it: one more flag, to itself, behind each of them. Without it 4 of 8 runs had wrong sums (4-8 MiB), with it 0 of 8 (and 0 in all others).
- **Few cache write-backs.** A system-scope fence writes the GPU's L2 back, ~1.2 us, one after the other when several waves ask. One lane does it where
  data leaves the GPU; waiting loops use relaxed loads. 8 B: 38 -> 18 us.
- **Wide loads, several work-groups per chunk.** The memory the card writes is fine-grained, a load takes ~1 us whatever its width: 64 B per lane and
  16 work-groups per 256 KiB (170 -> 8 us a chunk).
- Plain (coarse-grained) memory as the target was right too in the runs tried; fine-grained is kept as the memory meant for it.

Not done: more than two GPUs, GPUs in two servers (HACC has one GPU server with U55Cs), a comparison with RCCL.

Since 2026-12-18 the device parts (flags, the shared copy queue, the barrier, the addition) are in `gpu/gpu_allreduce.hpp`, moved unchanged
(same GPU instructions); `gpu/rccl/loom_ddp.cpp` (part of libloom_rccl.so) uses them to sum PyTorch DDP's gradient buckets over Loom (gpu/README.md 3.11).

## 37. RCCL that only knows local memory (2026-12-17; RUN 2026-12-18: works with one line changed in RCCL)

Question: is memory access enough for a communication library? RCCL has two ways to another GPU: stores into its memory (same server) and a
network path with a CPU thread (other server). Over Loom it should need only the first one, for every GPU.

- RCCL 2.21.5 (ROCm 6.3.3) reaches a peer GPU's memory in one place: the owner calls `hipIpcGetMemHandle`, the peer `hipIpcOpenMemHandle`. `gpu/rccl/libloom_rccl.so`
  (LD_PRELOAD) answers both: the buffer becomes a Loom export, the pointer the peer gets is a Loom window to it. RCCL's library is not changed.
- RCCL pushes data, flags and credits (`NCCL_P2P_READ_ENABLE=0`); its GPU code then never reads through the window (checked in its source).
- Flags. (Corrected 2026-12-18, see the results below: on MI210, __GFX9__, RCCL does NOT write back the L2 before a flag.) RCCL's kernels write back the GPU's L2 before a flag, not after it. A peer GPU's memory is mapped uncached, so for RCCL the flag leaves at once.
  Linux 6.8 maps a foreign dma-buf, as Loom's window is, cached and non-coherent, and has no flag for it: the flag would stay in the L2 (seen on
  2026-12-16: up to 2 s). The add-on therefore keeps writing the L2 back from outside (`Flusher` in `gpu/gpu_queue.hpp`: empty HSA barrier packets with a
  system-scope release, or one flushing wave). `gpu/gpu_flags` tests exactly that, without RCCL and without the network.
- Sizes: the card's TLB holds 16 MiB of GPU memory in 4 KiB pages, there are 16 windows and 16 exports. One channel with `NCCL_BUFFSIZE` 1 MiB needs 2 buffers a connection.
- LL128 is switched off (`NCCL_PROTO=^LL128`): it relies on 64 B stores arriving whole, not checked for the window.
- Test: `gpu/rccl/rccl_check`: send/receive, all-reduce, all-gather, reduce-scatter, broadcast, reduce, all-to-all, 4 B to 64 MiB, new numbers every round, every value checked
  by the GPU; the window must have carried at least the bytes the operations had to send, and RCCL's log must show no other path. Two GPUs in one server; for two
  servers RCCL also needs the same `NCCL_HOSTID` on both and its handles' way checked (not looked at).
- PyTorch (prepared, NOT RUN on a GPU yet): `gpu/rccl/torch_check.py`, a small training (10.9 M weights, DistributedDataParallel) with unchanged PyTorch 2.7.1 for ROCm 6.3.
  The wheel brings its own RCCL (2.21.5, from ROCm 6.3.0) and its own HIP; that RCCL binds `hipIpc*` and `hipFree` to the add-on (checked with the loader, no GPU). The add-on asks for
  `libamdhip64.so.6` and `libhsa-runtime64.so.1`, the wheel's files lack the number: give it links to the wheel's files under these names and the wheel's `torch/lib` in
  `LD_LIBRARY_PATH`, not the system's ROCm, or the process holds two HIPs.
  With two ranks a gradient is a + b, which has the same bits in every order, so a run over Loom must equal a run without it bit for bit. Each run records per step the loss and
  checksums of the summed gradients and of the weights; `both` makes the reference on one GPU without RCCL. On the CPU (gloo) two ranks and `both` are identical; one flipped
  gradient bit shows in the gradients' checksum, not in the weights' (rounded away).
- RESULTS on two MI210 with a U55C each, both in one server (2026-12-18):
  - Unchanged RCCL 2.21.5: right up to 16 KiB (LL protocol: 8 B of data and its flag in one 16 B store), wrong from 256 KiB (Simple: data, then one flag): the receiver
    reads the old contents of its buffer slot. Cause: for gfx9 RCCL fences before the flag with `__threadfence()` (inside the GPU) instead of `__threadfence_system()`, as peer
    memory is normally not cached. Loom's window is cached (Linux 6.8 maps the foreign dma-buf so), data and flag both wait in L2, and any write-back takes them out in any order.
    Not the cause (tested): the HDP, PCIe relaxed ordering of the cards (driver option `relaxed_ordering=0`) and of the GPUs (`strict_order=<GPU slots>`).
  - ONE LINE in RCCL (`gpu/rccl/rccl_gfx9_fence.patch`, `src/device/prims_simple.h` postPeer: `__threadfence_system()` on gfx9 too): every operation and size right (12 operations,
    4 B to 64 MiB, 84 of 84 cases per GPU, 7.7 GB through the window). RCCL still uses only its same-server path (P2P/IPC).
  - SPEED: the add-on's barrier packets (one after another, 156,000/s) kept the GPU's command processor busy, every hop took ~575 us. A pause between them (`LOOM_FLUSH_GAP`,
    gpu_queue.hpp Flusher): 50 us gives send 4 B 44 us, all-reduce 4 B-1 KiB 76-100 us (RCCL over the server's network card: 108 / 44 us); 64 MiB send 32.5 ms (2.1 GB/s).
    A flushing kernel (`LOOM_RCCL_FLUSH=kernel`) hangs RCCL.
  - PyTorch 2.7.1 (`torch_check.py`, the fenced RCCL by LD_PRELOAD before its own): 8 of 8 runs of 200 steps BIT-IDENTICAL to the reference without RCCL; 77-80 ms a step with a
    pause of 50 us, 71-72 ms with 100 us (network card 37-40 ms).
  - OPEN: "send both ways" and all-to-all (both GPUs on RCCL's send/receive connections at once, both directions) hang now and then (packet limit 16 or 32 alike); afterwards
    neither card takes PCIe writes any more (ingress counters stand still, nothing waits, every packet acknowledged) until it is programmed again. Ring collectives never hung.
    CAUSE AND FIX: 38 (a landing that misses the card's TLB, and the driver's fix behind the GPU's writes).


## 38. The two-way hang: TLB misses on landings, fixed by card-side export addresses (2026-12-18)

- Symptom (37, HACC 12-18): RCCL's "send both ways" and all-to-all hang now and then; one card's ingress drains (DRAIN, 22) and drops everything until it is
  programmed again. Ring collectives and one-way sends never hung.
- Not the RDMA stack: on the drained card no rdma request was out (CSR 67 = 0, acks = rdma packets + masked writes). The request that blocked sq_wr was a
  landing (72 = 30, 73 = 0).
- Trigger, measured (hacc 20261218_1420_tlb): the shell's 4 KiB TLB has 1024 sets of 4 ways, set = VA bits 21..12; a dma-buf import is 4 KiB entries. RCCL
  makes six 2 MiB exports (1-4 for its rings, 5-6 at the first send/receive). A side with more than four of them in one half of the sets (same VA bit 21)
  has 8 page faults more in every run (CSR 126: 15 against 7, all 12 sides of 6 runs), and its landing data waits for the MMU (125: +100-270 k cycles
  against +1 k). Such a miss normally takes ~0.1 ms.
- The circle, measured: the landing that missed waits in the MMU for the driver. The shell takes sq_wr into ONE register before it splits local writes
  from rdma requests (user_req_mux) and holds 4 landings in its queue behind it (local_credits_host_wr, QDEPTH 4); loom_rx posts up to 8 ahead, so the
  next landing waits in the register, and loom_rx goes first anyway: the ingress cannot post, its queue fills (101), wready stays low, and the GPU's
  writes into the window fill the card's PCIe receive side. The driver's fix (it reads the fault registers, writes the TLB entries and restarts the MMU)
  is MMIO to the card and waits behind those writes. With the drain at 100 ms (25,000,000 cycles) the MMU's longest miss was 25,011,339 cycles (CSR 166)
  and landing data waited 25,011,346 (157): the miss was resolved 45 us after the drain freed the link. One-way sends do not hang (the side that misses
  barely writes into its window), rings do not (four exports fit).
- Tried in the hardware and REVERTED (e40e74f3, reverted 9987762a): loom_rx kept at most RX_CTL landings in the shell, so a landing at the MMU
  never reached the shell's sq_wr register (simulation T63 reproduced the circle and passed with it). On HACC (image dec18_u55c_rxlim_q, 12-18
  night) sq_wr stayed free (CSR 72 = 0) but the hang went on: all-to-all and once ring all-reduce drained, the side with six exports in one half
  had 130-356 page faults, landing data waited for the MMU until the drain (CSR 157 = 2.5 M = DRAIN_CTL) and the ingress waited on the ACK WINDOW
  (69): with landings stopped the stack's receive path stalls, the acks behind the far side's data are not processed, the window stays full, the
  ingress stops taking the GPU's writes, the driver's fix waits behind them. Any path from a waiting landing to the ingress closes the circle.
- FIX (Coyote be2a9361, software: gpu/rccl/loom_rccl.cpp, the add-on): the card never misses. Each RCCL export is imported at a CARD-SIDE address
  in one reserved, 1 GiB-aligned block, 2 MiB slots back to back (8 slots, not reused within a process; past 8, or a buffer that does not start
  its dma-buf, the GPU's address as before): 16 MiB back to back fill every TLB set exactly 4 times. The landing address is the export's base +
  offset, so only the name the card's TLB knows the buffer by changes; RCCL, ROCm, the GPU and Coyote drivers and the image are unchanged. The DDP
  hook (loom_ddp.cpp) counts the card-side addresses when it picks its half.
- Result (hacc 20261218_2350_cslot, image with the limit present but OFF, RX_CTL 0 = loom_rx as before e40e74f3): 16 of 16 "send both ways" /
  all-to-all up to 64 MiB, every run 7 page faults (the baseline of a fitting layout), no drain, also on sides whose GPU addresses had six in one
  half; the whole RCCL check 4/4 (and 4/4 with RX_CTL 4); PyTorch over Loom 4/4 bit-identical; DDP hook 4/4 (40-41 ms a step); MoE 2/2. The add-on
  rebuilt from HEAD is bit-identical to the tested one (md5 bf61c4b3). The old image itself (4680ce59) with the add-on: not run, the server went
  down at 00:11 right after the old image's byte test (no AER/MCE/panic in syslog; rebooted 00:14 without card a1, its root port a0:03.1 gone;
  recovered per recover_u280.sh case 3: JTAG revert, then hdev reboot --yes; hdev reboot needs TERM set, --cold did not power-cycle).
- Not covered: exports registered by other programs with the GPU's addresses can still overflow the TLB; the general place is Loom's export
  path. A translation that cannot miss (one base per 2 MiB of an export) is feasible: RCCL's 2 MiB GPU buffers are one physically contiguous,
  2 MiB-aligned run each (11 of 12 seen, driver print 6d0a53cf, hacc 20261218_1505_contig).
