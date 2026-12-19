# GPUs on Loom: what was run, with which code, and what came out

State of 2026-12-18. All GPU work so far ran on AMD MI210 GPUs at ETH's HACC cluster, from 2026-12-16 to 2026-12-18. Details and
reasoning are in [`../DESIGN.md`](../DESIGN.md) sections 33-37; this page is the overview: every experiment, its code, its result, and
every change that was needed to make it run.

**In one paragraph.** A GPU can use Loom's window like the memory of a GPU in the same server: its own stores, its copy engine, its loads
all work, every word checked. The copy engine moves 10-12 GB/s through Loom, the GPU's own stores less than 1 GB/s. On top of that, RCCL
(AMD's NCCL) runs over Loom while it believes both GPUs are in one server, with **one line changed** in RCCL, and an unchanged PyTorch
training on two GPUs over Loom gives **bit-identical** results to the same training without RCCL. RCCL's two-way send/receive
(`send both ways`, `all-to-all`) hung now and then: fixed 12-18 in the add-on (card-side export addresses, 3.8).

## 1. The setup

- **Hardware.** One HACC server with two MI210 GPUs and two Alveo U55C cards, each card on the 100 G switch. Every "GPU to GPU" result
  below therefore has **both GPUs and both cards in one server**: GPU 0 - card A - switch - card B - GPU 1. The data really crosses the
  network, but there is no second server. A few experiments used a second HACC server with one U55C ("another server").
- **Loom image.** U55C: `loom-u55c-w38hdr1g2` (with the lost-beat fix of DESIGN.md 33; the image before it read host memory wrong,
  DESIGN.md 35). Ack window (`TX_CTL`, packets in flight) 32 on both cards unless said otherwise.
- **Software.** ROCm 6.3.3 as installed on HACC (not changed), Linux 6.8. PyTorch 2.7.1 for ROCm 6.3 in a Python environment of its own.
- **Run scripts.** They name HACC's servers and addresses and so are not in this repository; they live in the private
  `loom-experiments` repository under `hacc/` (`hacc/gpu/gpu_pair_run.sh` sets up both cards and runs any of the experiments below,
  `hacc/gpu/build.sh` builds this folder on HACC's build server, `hacc/torch/` installs and checks PyTorch). Their run folders
  (`hacc/2026121x_*`) hold every log mentioned here.

## 2. How a GPU reaches Loom (the basics every program here uses)

- **The window as GPU memory.** The card's driver exports Loom's window (the "uwin", a part of the card's BAR) as a dma-buf. The program
  hands that dma-buf to the GPU driver with KFD's own ioctls (`AMDKFD_IOC_IMPORT_DMABUF`, `MAP_MEMORY_TO_GPU`), and the GPU can then
  store to and load from it like memory. ROCm's own interface (`hsa_amd_interop_map_buffer`) refuses a foreign dma-buf, so the programs
  call KFD directly (`window_for_gpu` in `gpu_queue.hpp`). No change to ROCm or to the GPU driver.
- **GPU memory as a target.** The other way round, a GPU buffer is exported with `hsa_amd_portable_export_dmabuf` and imported into the
  card's address translation (`cThread::importDmabuf`), so the card can write into GPU memory.
- **The window is cached in the GPU.** Linux 6.8 maps a foreign dma-buf into the GPU *cached* (in its L2). A store to the window can stay
  in the L2 for up to 2 seconds until something writes the L2 back. Every program here therefore issues a system-scope release
  (`__builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "")`) after its data and again after its flag. This one fact caused the RCCL problems below.
- **Two ways to send.** (a) The GPU's own stores: they leave in scattered 256 B pieces, one network packet each; the ack window of 32
  packets then limits a stream to about 0.9 GB/s. (b) The GPU's copy engine (SDMA), started by the GPU itself through a queue the program
  creates with KFD ioctls: it writes in order, Loom merges that into 4 KiB packets, 10-12 GB/s. The code for (b) is `gpu_queue.hpp`.

## 3. The experiments

| # | Date | Question | Code (this folder) | Result |
|---|---|---|---|---|
| 1 | 12-16 | Does a GPU work with Loom's window at all (one card, no network)? | `gpu_loom.cpp` | yes, every direction |
| 2 | 12-16 | Can the GPU's own stores reach another server? | `gpu_net.cpp`, `gpu_net_peer.cpp` | yes, ~8-9 us one way |
| 3 | 12-16/17 | GPU to GPU over two cards and the switch | `gpu_pp.cpp`, `gpu_p2p_local.cpp` | yes, 8.4 us for 4 KiB; stream 0.87 GB/s |
| 4 | 12-16 | Why do long GPU streams lose data? | (Loom's network stack) | a bug in the transmit path, fixed (DESIGN.md 33) |
| 5 | 12-17 | Can the GPU start its copy engine itself? Reads? Many threads? Both ways? | `gpu_sdma.cpp`, `gpu_sdma_peer.cpp`, `gpu_queue.hpp` | 12.0 GB/s write, 10.3 read, 10.35 each way at once |
| 6 | 12-17 | An all-reduce of two GPUs, run by the GPUs | `gpu_allreduce.cpp` | 17.9 us (8 B), 10.1 GB/s (64 MiB) |
| 7 | 12-17/18 | Does a flag stored without a fence leave the GPU? | `gpu_flags.cpp` | no, up to 2 s; with a flusher 2.6-3.5 us |
| 8 | 12-18 | Does RCCL run over Loom while it believes both GPUs are in one server? | `rccl/loom_rccl.cpp`, `rccl/rccl_check.cpp` | yes, with one line changed in RCCL |
| 9 | 12-18 | Does a real PyTorch training run over it? | `rccl/torch_check.py` | yes, 8 of 8 runs bit-identical |
| 10 | 12-18 | Does two-way traffic of small GPU stores alone freeze the cards? | `gpu_sdma.cpp` mode `blast` | no |
| 12 | 12-18/19 | Baseline: GPU-initiated RDMA on the same cards (Coyote's own RDMA, the GPU posts the commands), and MoE dispatch/combine on both | `gpu_rdma.cpp`, `gpu_moe.cpp`, `moe.hpp` | Loom faster for small messages (6-8 vs 12 us, 7.1 vs 1.5 GB/s at 4 KiB), equal for large ones and for packed MoE |
| 11 | 12-18 | Does PyTorch get faster if its gradients are summed with the copy engine (experiment 6's method) instead of RCCL? | `rccl/loom_ddp.cpp`, `rccl/torch_check.py` | yes: 71 -> 40 ms a step (36 with a longer flusher pause), as fast as the network card; bit-identical |

### 3.1 `gpu_loom`: a GPU and one card, no network (12-16)

Modes `cpu2gpu` (CPU stores into the window, they land in GPU memory), `gpu2host` (a GPU kernel stores into the window, it lands in host
memory), `gpu2gpu` (a kernel on GPU 0 stores, it lands in GPU 1's memory), `register` (which ways of giving the GPU the window work: only
KFD's dma-buf import). All words right. Time from "go" to the flag, p50, without Loom / with Loom: 0 B 3.96 / 5.49 us, 4 KiB 5.20 / 5.91 us,
64 KiB 24.1 / 27.9 us, 1 MiB 336 / 431 us (one work-group). CPU stores into GPU memory 0.42 GB/s.

### 3.2 `gpu_net`: the GPU's own stores to another server (12-16)

The MI210 stores data and a flag into the window, card A sends them over the switch to another server's host memory, that server's CPU
(`gpu_net_peer`) echoes the flag, the GPU times it. One way, p50: 0 B 7.76 us, 64-256 B 8.7 us, 4 KiB 9.04 us, 16 KiB 23.4 us, 64 KiB 84.4 us
(a CPU's 64 B store on the same path: 6.6-6.8 us). All data right.

### 3.3 `gpu_pp`: GPU 0 to GPU 1 over both cards (12-16, 12-17)

Both sides are kernels; data lands in the other GPU's memory, flags in host memory. Needs one card driver per card (section 4.1).
7 runs passed: 0 B 5.8 us, 4 KiB 8.4 us, 64 KiB 64-77 us; 1 MiB 1,259 us (0.83 GB/s) with ack window 16, 738 us (1.42 GB/s) with 32.
A stream of stores: 0.44 GB/s (window 16), 0.87 (32), 0.89 (64): 256 B a packet times the window over a ~9.4 us round trip.
For comparison `gpu_p2p_local`, the two GPUs directly (xGMI bridge, no Loom): 78 GB/s, 0 B 1.6 us, 1 MiB 175 us.

### 3.4 The lost beat (12-16, DESIGN.md 33)

64 MiB GPU streams lost one 64 B beat in their second round, and from then on every line held the next line's data. Cause: a block in the
network stack's transmit path (`read_request_trimmer.sv`, inherited) took any beat with certain bytes for a read-request header. Fixed in
the hardware (looks at a packet's first beat only), proven in simulation and on hardware; all images since have the fix.

### 3.5 `gpu_sdma`: the copy engine, started by the GPU (12-17, DESIGN.md 34)

The kernel writes copy commands into an SDMA queue of its own and rings its doorbell. Modes: `local`, `net` (to another server), `pair`
(into the other GPU's memory), `read`, `readgpu`, `readlim`, `diag` (reads and what limits them), `many` / `manygpu` (many GPU threads
share one queue), `xchg` (both GPUs at once), `blast` (3.10). 0 wrong words in all of them.

- Writes, 64 MiB: another server's host memory 12.0 GB/s (the CPU starting the same engine: 12.02), the other GPU's memory 12.1 GB/s.
  1 MiB into the other GPU: 106 us until the echo, against 735 us one way with stores.
- Reads, 64 MiB: from another server 10.3 GB/s (both ack windows 32), host memory behind the other card 11.9, the other GPU's memory 10.0.
  Limits found: the reader's ack window (every read request is a packet) and the 32 pages Loom reads ahead.
- Many threads: 4 KiB messages of 64 threads with one doorbell per work-group: 10.4 GB/s (2.5 M messages/s).
- Both ways at once (`xchg`): 10.35 GB/s in each direction (one way 12.2), 0 resent packets.

### 3.6 `gpu_allreduce`: an all-reduce run by the GPUs (12-17, DESIGN.md 36)

One kernel per GPU does the whole all-reduce with the copy engine (send half, add, send the sums back); the CPU only starts it. Every sum
checked every round. 8 B 17.9 us (33.4 us if the CPU drives it), 1 MiB 127 us, 8 MiB 9.9 GB/s, 64-256 MiB 10.1 GB/s (the limit is both ways
at once, 10.35). A bug found only by repeating: a side may finish only when its own last copies are out too; without that 4 of 8 runs
were wrong, with it 0 of 8. No comparison with RCCL.

### 3.7 `gpu_flags`: does a flag get out without a fence? (12-17, run 12-18)

A kernel stores a flag into the window without a fence after it, as RCCL does. Alone it takes up to 2 s (p50 1.6 s) to appear: it waits in
the L2. With a "flusher" from outside the kernel it appears in 3.5 us (a CPU thread sending empty HSA barrier packets with a system-scope
release) or 2.6 us (a flushing kernel on a stream of its own). This flusher is part of the RCCL add-on (`Flusher` in `gpu_queue.hpp`).

### 3.8 RCCL over Loom (12-18, DESIGN.md 37)

**Idea.** RCCL reaches a GPU in the same server through shared memory: one process exports a buffer (`hipIpcGetMemHandle`), the other
opens it (`hipIpcOpenMemHandle`), and RCCL's kernels then store data and flags into it. `rccl/loom_rccl.cpp` builds `libloom_rccl.so`,
which is loaded before RCCL (`LD_PRELOAD`) and answers exactly these calls: the buffer becomes a Loom export, the "opened" pointer is Loom's
window to it. RCCL is told both GPUs are in one server and only ever uses its same-server path (`P2P/IPC` in its log, `nNodes 1`).

**Test.** `rccl/rccl_check.cpp`: two processes, one per GPU; 12 operations (send each way, send both ways, all-reduce int and float,
all-gather, reduce-scatter, broadcast and reduce from each side, all-to-all), sizes 4 B to 64 MiB, 12 rounds each with new numbers,
every value checked on the GPU, and the cards' counters must show at least as much traffic as the operations had to send.

**What happened, in order:**
1. Unchanged RCCL: everything right up to 16 KiB, wrong values from 256 KiB on. RCCL uses two protocols: up to ~16 KiB each 8 B of data
   travel with their own flag in one 16 B store (always right); above, a block of data is followed by one flag. The checker showed the
   wrong values were the old contents of the receiver's buffer slot: the flag had arrived before the data.
2. Not the cause (each tested): the GPU's HDP buffer (flushed every 1 us), PCIe relaxed ordering of the cards and of the GPUs (switched off
   with the driver options of section 4.1).
3. Cause: on MI210 (`__GFX9__`) RCCL fences only inside the GPU (`__threadfence()`) before its flag, because a normal peer GPU's memory is
   not cached. Loom's window is cached (section 2), so data and flag both wait in the L2 and the flusher writes them out in any order.
   **Fix: one line in RCCL** (`rccl/rccl_gfx9_fence.patch`: `__threadfence_system()` there, as RCCL already does on every other GPU).
4. Speed: every hop between the GPUs took ~575 us. The flusher sent 156,000 barrier packets a second and kept the GPU's command processor
   busy. A pause between them (`LOOM_FLUSH_GAP`) fixed it.

**Results with the fence and a 50 us pause:** 84 of 84 cases right on both GPUs (7.7 GB through Loom, no packet lost); then 8 of 8 repeats
right, each with the 10 other operations at every size (70 of 70 cases). Times, p50:

| | Over Loom | RCCL over the server's network card (InfiniBand path) |
|---|---|---|
| send 4 B / 1 KiB | 44 / 39 us | 108 / 45 us |
| all-reduce 4 B to 1 KiB | 76-100 us | 44 us |
| send 64 MiB | 32.5 ms (2.1 GB/s) | 8.6 ms |
| all-reduce 64 MiB | 48 ms | 8.8 ms |

RCCL as installed on HACC fails between the two GPUs even without Loom (its own `hipIpcGetMemHandle` returns "invalid argument"), so the
reference is RCCL over the network card. The speed over Loom is limited by the GPU's own 256 B stores (section 2); RCCL never uses the
copy engine for this path.

**The two-way send/receive hang (cause found and fixed 12-18, DESIGN.md 38).** `send both ways` and `all-to-all` (both
GPUs on RCCL's send/receive connections, in both directions at once) hung now and then (at 16 KiB, 256 KiB); after 10 ms Loom's ingress drained
(DRAIN_CTL = CSR 208, `loom_ingress.sv` DRAIN) and dropped everything until the card was programmed again. Ring collectives never hung. Measured on
HACC (run `hacc/20261218_1420_tlb`):
- The card's TLB for 4 KiB pages has 1024 sets of 4 entries (set = address bits 21..12). RCCL exports six 2 MiB buffers per GPU (1-4 for its rings,
  5-6 at the first send/receive). On a side with more than four of them in one half of the sets, landings (the card's writes into its GPU) miss the
  TLB: 15 page faults a run instead of 7, and the driver resolves each in ~0.1 ms. It looked like the side "set up as RDMA server": that was the
  address layout.
- While a landing waits for the driver it holds the card's one write request interface (`sq_wr`), so the ingress stops taking the GPU's writes into
  the window, and the driver's fix (MMIO to the card) waits behind those writes on PCIe. With the drain threshold at 100 ms the miss lasted exactly
  100 ms + 45 us: it was resolved only once the drain dropped the GPU's writes.
- Fix (Coyote be2a9361, in the add-on only): each RCCL export gets a card-side address from one reserved block, 2 MiB slots back to back,
  so no TLB set needs more than its 4 entries and landings never miss. On HACC 12-18 (run `hacc/20261218_2350_cslot`): 16 of 16 both-way
  runs, the whole RCCL check 8/8, PyTorch 4/4 bit-identical, the DDP hook 4/4, MoE 2/2, 7 page faults a run (none from the layout). A
  hardware change tried first (a limit of landings in loom_rx) kept `sq_wr` free but the hang went on through the ack window; it is reverted.

### 3.9 PyTorch over Loom (12-18)

`rccl/torch_check.py`: a small transformer (10.9 M weights, 43.6 MB of gradients a step) learns to predict the next byte of PyTorch's own
source files, DistributedDataParallel on two GPUs. With two GPUs a gradient is a + b, which has the same bits in any order, so a run over
Loom must equal a run without RCCL bit for bit. Each run records per step: loss, a checksum of the summed gradients, a checksum of the
weights. The reference `both` runs on one GPU without RCCL and adds the two halves itself.

- Unchanged PyTorch 2.7.1; its RCCL is replaced by the fenced one through `LD_PRELOAD` (section 4.4).
- Over the network card: identical to the reference (so the GPUs' arithmetic repeats exactly).
- Over Loom: **8 of 8 runs of 200 steps identical** in every step, plus one run of 1,000 steps (loss 5.81 to 0.83). 8.7 GB of gradients
  through Loom per run, nothing lost. A step takes 68-80 ms depending on the flusher pause (20 us: 92-95 ms, 50: 77-80, 100: 71-72, 200:
  69-70, 500: 68), over the network card 37-40 ms, one GPU doing both halves 55 ms.
- The checker catches a single flipped bit: in a CPU test it showed in the gradient checksum (not in the weights, where it was rounded away).

### 3.10 `gpu_sdma blast`: two-way small stores without RCCL (12-18)

Both GPUs store into each other's memory at once with 16 B stores of all threads, like RCCL's data, for 20 s, no flags. 3 runs: 0.81-0.90 GB/s
each way, the link alive after each. So two-way small stores alone do not freeze the cards; the hang of 3.8 needs something of RCCL's (it was: more
exports than the card's TLB holds in one half of its sets, 3.8).

### 3.11 PyTorch's gradient sums by the copy engine: a DDP communication hook (12-18)

**Why.** Over Loom a PyTorch step takes 68-80 ms, over the network card 37-40 (3.9). The difference is the all-reduce of the 43.6 MB of
gradients: RCCL's same-server path sends with the GPU's own 256 B stores (~2 GB/s through Loom), while `gpu_allreduce` (3.6) reaches
10.1 GB/s with the copy engine. The question: does a step drop towards ~35 ms when the gradients take `gpu_allreduce`'s way, with the
records still bit-identical to the reference?

**How.** PyTorch's DistributedDataParallel (DDP) sums gradients in buckets (a few MB each) and lets a program replace that sum with a
"communication hook". `torch_check.py` with `TORCH_HOOK=loom` registers one: it halves each bucket (as DDP's own hook does) and hands it to
`loom_ddp_sum` in the RCCL add-on (`rccl/loom_ddp.cpp`, part of `libloom_rccl.so`). The function runs `gpu_allreduce`'s any-size kernel
(`k_big`) on the bucket, on a stream of its own, so the backward pass can go on meanwhile. The flags, the copy queue, the barrier and the addition come from
`gpu_allreduce.hpp`: these parts were moved out of `gpu_allreduce.cpp` unchanged, and the rebuilt `gpu_allreduce` has the same GPU
instructions as before. What is new in the kernel: buckets of any length (rank 0 sums the first half, rounded to 16 floats, rank 1 the
rest; the last chunk may be short), and the checks below.

**Everything through Loom.** RCCL (the fenced one, over Loom as in 3.9) does the rest: the first broadcast of the weights, DDP's 16 KiB
buffer broadcast each step. The hook uses the add-on's own Loom connection, window and export slots; nothing goes over the network card.
The card's TLB (1024 sets x 4 ways, key = address bits 21..12) holds RCCL's buffers and the hook's region together. The region is 2 MiB
(8 slots of 112 KiB for numbers, 8 for sums, the flags), one entry in each set of one half of the table. The add-on counts the entries
RCCL's buffers need per set and places the region in the half where a way is free. A set needing more than its 4 ways is what freezes
the cards in the two-way hang (3.8).

**Every sum checked.** The kernel computes a checksum of every number that crosses Loom on both GPUs: each number's bits times an odd
weight of its place in the bucket. At the end of each bucket, each GPU copies its checksums into the other GPU's region (copy engine,
through Loom) and compares: numbers sent = numbers the other added, sums sent = sums the other received. The addition itself is local and
gives the same bits as `a + b` in any order. After every step `torch_check.py` asks whether any bucket differed and stops at the first.
On top of that, the training's records must stay identical to "both", as in 3.9.

**Placement, as run.** The card sees the region at an address the add-on chooses (reserved, never used by the CPU or the GPU), in the free half
of the table; the GPU's own address of the region does not matter. A first version took the GPU's address and asked the GPU for 2 MiB blocks
until one fell into the free half: on HACC all 32 tries fell into the same half, and the run stopped before sending anything (hook_2).
In 6 of the 8 runs after it, RCCL's four buffers had all landed in one half (4 of 4 ways), so the placement is needed.

**Results** (12-18, HACC's GPU server, image `loom-u55c-w38hdr1g2`, run `hacc/20261218_1440_hook`; 200 steps, p50 of each rank):

| Gradient sums by | ms a step | Runs | Records vs "both" |
|---|---|---|---|
| RCCL over Loom (the GPU's own stores), flusher pause 100 us | 71.2-71.8 | 2 | identical |
| **the hook over Loom (copy engine)**, RCCL over Loom for the rest, pause 100 us | **39.4-41.3** | 9 | identical, every sum checked |
| the hook, pause 500 us | 35.8-38.0 | 2 | identical, every sum checked |
| RCCL over the server's network card (speed reference) | 36.3-41.1 | 3 | identical |
| one GPU computing both halves, no RCCL | 55.0 | 1 | (the reference) |

- The hook passed 9 of 9 runs with the region in the free half, plus one run of 1,000 steps (loss 5.81 to 0.83), each bit-identical to "both"
  in every step. All 598 sums of each run were checked by both GPUs, 0 wrong. 8.7 GB through Loom per run, 0 packets dropped or resent.
- A gradient bucket's sum: 2.8 MB in 0.39 ms (7.0 GB/s), 12.4 MB in 1.33 ms (9.4 GB/s), 28.4 MB in 3.3 ms (8.5 GB/s); `gpu_allreduce` on the same
  link before: 10.0 GB/s at 8-256 MiB.
- Packets: the same 8.7 GB take 2.3 million packets with the copy engine and 36.5 million with RCCL's stores (~3.7 KiB against ~240 B a packet).
- The flusher (the add-on's thread that pushes RCCL's flags out of the GPU's cache, 3.8) still runs with the hook, for RCCL's small
  broadcasts; a pause of 500 us instead of 100 saved ~3-4 ms a step in 2 runs. Not repeated further (booking given back early).
- Checked before without a GPU: the add-on with the hook binds to PyTorch's own HIP (`hacc/torch/check_binding.sh`); the hook's Python
  part gives records identical to "both" on the CPU (`TORCH_HOOK=fake`, `hacc/torch/cpu_test.sh`).

**Run** (`gpu_pair_run.sh`): `HOOK=8` (or `torch_hook_all 8` in a `.cmds` file) = `gpu_allreduce` once, "both", RCCL over the network card,
RCCL over Loom, the hook 8 times; `HOOK_GAP=<us>` sets the flusher pause of the hook runs.

### 3.12 The baseline: GPU-initiated RDMA on the same cards (12-18, run 12-19)

**Why.** To show what Loom's memory interface gains, the comparison must keep everything else equal and let the GPU start the transfers itself
in both cases (a CPU in the path would make RDMA look worse for the wrong reason). AMD's library for GPU-driven networking (rocSHMEM GDA) does
not run on HACC: it builds with ROCm 6.3.3 after one change, but the GPU cannot map the ConnectX's doorbell page there
(`hacc/20261218_1545_gda`). The baseline is therefore Coyote's own RDMA (`examples/09_perf_rdma`) on the same U55Cs, the same RoCE stack and
the same switch as Loom: only the interface differs.

| | Loom | GPU-initiated RDMA (`gpu_rdma`) |
|---|---|---|
| How the GPU sends | its stores, or its copy engine, into the window | one 32 B command per message into the card's command page |
| The sender's data | anywhere in GPU memory | in memory the card translates (registered), else a copy first |
| Arrival | a flag behind the data | a flag behind the data (a second RDMA WRITE; one queue pair delivers in order) |

**How.** A Coyote command is what `cThread::postCmd` writes: source ctrl, source address, destination ctrl, destination address, one 32 B write into
the vFPGA's 256-bit config page. The driver now exports that page as a dma-buf (`EXPORT_REGION_CNFG_AVX`, Coyote 6ead7d9f) and KFD maps it for the
GPU (`dmabuf_for_gpu`). The GPU writes the 32 B and writes its L2 back (the page is mapped cached, as Loom's window), so the command leaves as one
write; before every 8th command it reads the FIFO count as the CPU does. Each side's 8 MiB of fine-grained GPU memory is imported into its card
and given to `initRDMA`, which exchanges the addresses. Modes: `probe` (the CPU posts one write with `cThread::invoke`, the other GPU checks it;
then that GPU posts one itself), `lat` (ping-pong 8 B to 64 KiB, one way = round trip / 2, as `gpu_pp` and `gpu_sdma pair` for Loom), `stream`
(64 MiB in messages of 4 KiB to 1 MiB from one GPU thread, until the echo; the target is checked word by word).

**Image.** A full U55C build of `09_perf_rdma` (`scripts/fpga/build_loom.sh rdma55`; a shell-only build into the saved static failed in
placement, the full build in static placement as the Loom image's did on 12-17, so it was finished with that build's recipe:
`opt_design -directive ExploreWithRemap`, placer `Explore`). Image `u55c-perf-rdma`, md5 00e026db, WNS -0.339 ns, no direct die crossings.
Run: `gpu_pair_run.sh` with `STAGE=<its folder> DRV=<hacc-two-rdma> BYTES=0 WINS= RDMA=n`.

**MoE benchmark** (`moe.hpp`, Loom: `gpu_moe`, RDMA: `gpu_rdma moe`). Synthetic: the data movement of an MoE layer with experts on two GPUs, not a
model. T tokens of 8 KiB a GPU (hidden 4096 in bf16) in ordinary GPU memory, about half routed to the other GPU by a fixed hash; dispatch, an "expert"
that changes every word (an XOR, not an FFN), combine; both GPUs at once, every returned word checked. Variants: Loom copy (one copy command a token, straight
from the activations), Loom pack and RDMA pack (the tokens gathered into one buffer first, then large writes; for RDMA that buffer is registered), RDMA direct
(the activations registered, one RDMA write a token).

**Results** (12-19, HACC's GPU server; runs `hacc/20261219_0945_rdma`, `_0950_rdma2`, `_1000_loom`, `_1015_loom2`, `_1025_rdma3`; p50, all values right):

| One way | Loom, GPU stores (`gpu_pp`) | Loom, copy engine (`gpu_sdma pair`, CPU echo) | GPU-posted RDMA (`gpu_rdma lat`) | `perf_rdma`, CPU, host memory |
|---|---|---|---|---|
| 0-64 B | 5.8 us | 6.5 us | 12.2 us | 5.2 us |
| 4 KiB | 8.2 us | 7.4 us | 12.2 us | 5.8 us |
| 64 KiB | 64 us | 10.7 us | 15.8 us | 10.7 us |

| 64 MiB stream, message size | Loom copy engine | GPU-posted RDMA | `perf_rdma` (CPU) write |
|---|---|---|---|
| 4 KiB | 7.1 GB/s | 1.4-1.55 GB/s | 7.7 GB/s |
| 64 KiB | 11.6 GB/s | 10.5 GB/s | 11.3 GB/s |
| 1 MiB | 12.1 GB/s | 10.5 GB/s | 11.7 GB/s |

| MoE dispatch + combine | Loom copy | Loom pack | RDMA pack | RDMA direct |
|---|---|---|---|---|
| 32 tokens a GPU | 71-81 us | 65-75 us | 61-69 us | 84-101 us |
| 128 | 202-229 us | 159-181 us | 151-172 us | 278-333 us |
| 512 | 640-656 us | 471-485 us | 479-507 us | 930-1073 us |

- A command posted by the GPU costs ~2.6 us (the CPU posts one in 0.5 us): the 32 B command must leave the GPU's L2 by itself, because Linux 6.8 maps the
  command page cached, as Loom's window. Releasing the data once a batch instead of per command (`GPU_RDMA_BATCH=1`) gained only 0.2-0.3 us.
- Loom's copy engine needs ~1.5 us a copy command. Gathering the tokens first costs only 7-14 us at 512 tokens on the GPU, so packing wins for both;
  packed, Loom and GPU-posted RDMA are equal in this MoE.
- Open: RDMA direct 512 had 2 wrong tokens in 1 of 21,600 rounds (not reproduced). Loom froze once (`_1000_loom`, the first `gpu_moe` run of a hold):
  card a1 drained after a ~64 ms MMU miss; every `gpu_moe` run causes 2 page faults, and one under full two-way load can start the circular wait of
  the two-way hang (DESIGN.md 38). Exports at card-side addresses (as `libloom_rccl`) or a translation that cannot miss would remove it. Done 12-19 for `gpu_moe` (3.13).

### 3.13 Why Loom is slower than GPU-initiated RDMA in packed MoE at 32 / 128 tokens (12-19)

**Question.** Packed MoE (3.12) at 32 and 128 tokens a GPU: Loom 65-75 / 159-181 us, RDMA 61-69 / 151-172 us; at 128 the gap is in dispatch
(Loom 83-86, RDMA 77-80 us). Where does Loom's dispatch time go?

**First, the freeze.** `gpu_moe` imported its receive region into the card at the GPU's own address and froze the cards once in 16 runs (an MMU miss
under two-way load, the mechanism of the two-way hang, 3.8). It now imports it at a card-side address from one reserved block, 2 MiB slots back to
back, as `libloom_rccl` does (be2a9361). 6,208 KiB -> 4 slots. Every `gpu_moe` run since: 0 wrong words, 0 drains (CSR 207), still 2 page faults a run
(CSR 126, the first touch of the region, not the layout).

**How.** Kernel timestamps on both GPUs, in `gpu_moe` and the same points in `gpu_rdma moe` (`wall_clock64`, 25 MHz, each GPU its own clock):
kernel start, both ready (end of the ready handshake), gather done, commands written / released / doorbell rung (Loom) or data commands / flag posted
(RDMA), and at the receiver the first word, the last word of rows 1/4, 1/2, 3/4 and the last word of the other GPU's rows (one lane of work-group 1
watches words the host zeroed before the round), then the flag. Every time is counted from that GPU's own "both ready". One GPU always leaves the
handshake one flag latency earlier than the other; the mean of the two GPUs cancels that head start (`hacc/gpu/phases.py`). The watch costs nothing
measurable (`MOE_MARKS=0` runs give the same dispatch). Runs `hacc/20261219_1105_phases` (Loom), `_1115_phases_rdma`, `_1125_chunks` (Loom),
`_1140_quarters_rdma`; 0 wrong words in all.

**Result, packed, mean of both GPUs (us from both ready):**

| | Loom 32 | RDMA 32 | Loom 128 | RDMA 128 | Loom 512 | RDMA 512 |
|---|---|---|---|---|---|---|
| gather done | 6.6 | 6.7 | 8.2 | 9.1 | 12.6 | 14.8 |
| first word at the receiver | 18.4 | 16.2 | 20.4 | 18.4 | 26.7 | 24.0 |
| last word at the receiver | 34.2 | 30.4 | 83.9 | 78.2 | 237.6 | 242.7 |
| flag at the receiver | 35.1 | 31.1 | 84.7 | 78.7 | 238.2 | 243.4 |

At 128 tokens Loom is 5.7 us later with the last word: **~2 us before the first byte** and **~3.7 us in the stream**.

1. **Before the first byte.** Loom: gather, then one lane writes the copy commands (~2.4 us for 3 copies and the flag), writes the L2 back for the
   copy engine (~1.1 us) and rings the doorbell (~1.5 us): ~5 us; the copy engine's first byte reaches the other GPU ~7 us after the doorbell.
   RDMA starts sending after its first 32 B command (~2.6 us after the gather; the card begins while the GPU posts the rest).
2. **The stream.** Arrival rate per quarter of the rows: Loom 9.2-9.6 GB/s each way as long as both directions run, at every size (it does not start
   slowly); 13-14.5 GB/s in the last quarter at 512 tokens, once the other direction is done. RDMA 9.5-10.1 GB/s each way throughout, no speed-up
   when alone. So Loom is ~6 % slower with traffic both ways and ~40 % faster one way. At 32 / 128 tokens both directions overlap almost entirely
   (Loom loses); at 512 the one-way tail is long enough for Loom to win.
3. **Not the cause:** the flag behind the data (0.6-1.0 us after the last word in both); the packet limit TX_CTL 16 / 32 / 64 (no change,
   `MOE_TXWIN`); the copy piece 64 KiB / 256 KiB / 1 MiB (no change, `MOE_PIECE`); packet count (557 k a run in both); MMU misses (2 a run).
4. **Where the two-way rate goes (counters, not proven):** in 2000 rounds at 128 tokens `loom_rx` refused 4.7-6.3 M beats offered to it
   (CSR 30, rx_bp; ~25-35 % of the beats it took), while outgoing packets waited on `sq_wr` only ~5 k times (CSR 70) and local requests never (72).
   The card's writes into its own GPU (landings) are held back under two-way load. In Loom, landings and outgoing packets share the card's one write
   request interface (`sq_wr`); in perf_rdma outgoing data goes through the read side. Whether that sharing or the GPU's PCIe accepting writes is
   the limit needs a hardware counter (no RTL changes today).

**Which side limits the two-way rate (same booking, runs `hacc/20261219_1157_hostrx2`, `_1210_pushside`).** `MOE_HOSTRX=1` puts the receive
region in the server's memory (1 GiB pages, imported for the GPU with `hipHostRegister`) instead of GPU memory: the card's landings then do not go into
the GPU. Packed, mean of both GPUs, 2 runs each:

| receive region | last word 128 | flag 128 | flag 512 | CSR 30 (rx_bp) a run |
|---|---|---|---|---|
| GPU memory (as before) | 84.2 | 85.2 | 240.0 | ~7 M |
| host memory | 69.8 | 72.2 | 206.1 | ~3.6 k |
| RDMA, GPU memory | 77.9 | 78.5 | 243.2 | - |

Host-memory receive streams 11.2-11.7 GB/s each way with both directions busy. (The quarter marks are not usable there: the watching lane reads host memory,
~2 us a load. The flag also comes 2.4 us after the last word, for the same reason.) With one GPU on host memory and the other on GPU memory (`host0only`,
`host1only`), the direction into host memory finishes at 65-70 us. The direction into GPU memory stays at 86-89 us, and only that card's `loom_rx` is
held back (+7 M on CSR 30). So **Loom loses rate when its card writes into a GPU whose own copy engine is writing out at the same time**. It is not
the card's shared write interface: the same card, sending the same packets, is not held back when its landings go to host memory. No change from:
a coarse-grained receive region (`MOE_COARSE=1`), the copy queue on KFD's other SDMA engines (`LOOM_SDMA_QTYPE=3`; it gets another doorbell slot),
or the settings above. Relaxed ordering is on (driver default). Topology: each GPU and each card sits under its own root complex
(pci0000:00, :20, :80, :a0), so every GPU-to-card transfer crosses the CPU's I/O die (P2P through the root complexes, no PCIe switch). GPU-posted RDMA
puts the same landings into the same GPU memory, but its outgoing data leaves the GPU as read completions (the card reads), not as the GPU's writes.
It holds 9.5-10.1 GB/s.

**Repeat and best variant (run `hacc/20261219_1232_repeat`, 2 runs each, flag at the receiver, mean of both GPUs):** GPU memory 35.2 / 85.5 / 240.2 us
(32 / 128 / 512 tokens), host memory 33.2 / 72.0 / 205.9, host memory + 4 chunks (`MOE_HOSTRX=1 MOE_CHUNKS=4`) 35.6 / 70.2 / 197.0; RDMA 31.1 / 78.5 / 243.4.
With host memory the flag is seen ~2.4 us late (the GPU reads it over PCIe), so at 32 tokens the comparison is not exact.

**Software change tried: gather and send in chunks** (`MOE_CHUNKS=n`, pack): work-groups 1.. gather, each counts its finished chunk in a
per-chunk counter; work-group 0's lead lane only submits each chunk as soon as all groups have counted it, the flag goes with the last. (Two
first versions were wrong, 9 % wrong words: one counter for all chunks lets a fast group's chunk c+1 count for a slow group's chunk c.) Dispatch,
mean of both GPUs, 2 runs:

| chunks | 32 | 128 | 512 |
|---|---|---|---|
| 1 (as before) | 36.0 | 85.2 | 239.1 |
| 2 | 33.8 | 84.7 | 238.6 |
| 4 | 35.4 | 81.7 | 237.9 |
| 8 | 49.6 | 84.3 | 235.3 |

4 chunks bring Loom's first byte before RDMA's (17.1 vs 18.4 us at 128) and gain ~3.5 us at 128, but the stream rate stays, so RDMA is still
~3 us ahead at 128. Chunks with a barrier over the whole grid (first try) were worse at 32: every barrier waited for the lead's ~4 us submit.

**Proposal (updated after the host-memory test).** The gap at 32 / 128 tokens is the P2P write path into a GPU that is itself writing out, through
the CPU's I/O die. Loom's design (a card that only receives pushes) is not the limit: with landings into host memory Loom beats RDMA by 6 us at
128 and 37 us at 512. Next, with data: (1) the same test on a machine with the GPU and the card behind one PCIe switch (the topology Loom is meant
for; P2P then stays out of the I/O die); (2) on HACC, the GPU's and the root ports' PCIe counters, or an AMD uProf / `rocprof` PCIe trace, during
two-way MoE: whose write credits run out; (3) MaxPayload / MaxReadReq of the GPUs, cards and root ports (needs root; not read today).
Earlier software proposal: (a) 4 chunks as above (~3.5 us at 128); (b) write the copy commands for the pack buffer before the gather (its addresses are
known; only release + doorbell after it: ~2.4 us more); (c) send the tokens without a gather once a copy command is cheaper than ~1.5 us (copy
variant: 3.12). Together they would close the start-up gap, not the stream gap. The ~6 % two-way rate needs the landing path: a counter that says
why `loom_rx` waits (sq_wr taken by an outgoing packet vs PCIe not ready), then possibly a second write interface for landings (RTL, owner decides).

## 4. Changes made to run these

### 4.1 Coyote driver (`driver/`)

| Change | Commit | Why |
|---|---|---|
| Export Loom's window (uwin) as a dma-buf; map whole buffers; uwin = upper half of the bypass BAR | 34fa2a9e, de45b0c6, 9eea0e10 (Sept.-Dec.) | the GPU imports the window as a dma-buf (section 2) |
| Import a dma-buf (here: GPU memory) into the card's address translation, all pages at once | (existing, `vfpga_gup.c`, `tlb_map_gup_all`) | the card writes into GPU memory |
| **One driver per card** in a host with two: build `INST=b` gives `loom_coyoteb.ko`, module option `slot=` picks the card | fe32fe82 | the driver's buffer tables were indexed by vFPGA and ctid only; two cards under one driver crashed the server (Oops in `tlb_put_user_pages_ctid`) |
| Module option `relaxed_ordering` (default 1 = as before; 0 clears PCIe relaxed ordering of the card) | 074e0a96 | test of 3.8; did not matter, default kept |
| Module option `strict_order=<slots>` (clears relaxed ordering of other devices, e.g. the GPUs, while loaded; sets it back on unload) | 074e0a96 | test of 3.8; did not matter |
| Export the vFPGA's 256-bit config page as a dma-buf (`EXPORT_REGION_CNFG_AVX`) | 6ead7d9f (12-18) | the baseline of 3.12: a GPU posts Coyote commands (RDMA requests) itself, one 32 B write each; the page was only mapped for the CPU (`MMAP_CNFG_AVX`). HACC modules with it: `hacc-two-rdma` |
| Print how an imported dma-buf lies in bus addresses (runs of consecutive pages) | 6d0a53cf (12-18, two-way hang work) | to see whether an export could be translated by one base address: each of RCCL's 2 MiB MI210 buffers is one run, 2 MiB-aligned (the idea of a translation that cannot miss, DESIGN.md 38) |

### 4.2 Loom hardware

The lost-beat fix (3.4, Coyote 0c2938ae / 821c5010) and a fresh U55C build (`loom-u55c-w38hdr1g2`) whose host reads are right (DESIGN.md 35).
Nothing else was changed in the hardware for the GPUs: a landing limit in loom_rx (e40e74f3) was tried for the two-way hang and reverted (9987762a,
DESIGN.md 38), so the RTL of master is that of the image in use (`loom-u55c-w38hdr1g2`, Coyote 785583aa). For the baseline of 3.12 a second image was
built from Coyote's unchanged `examples/09_perf_rdma` (`u55c-perf-rdma`, 4.6).

### 4.3 RCCL

RCCL 2.21.5 (branch `rocm-6.3.3`) with **one line** changed: `rccl/rccl_gfx9_fence.patch` (`src/device/prims_simple.h`, `postPeer`).
Built for gfx90a only (`cmake -DGPU_TARGETS=gfx90a`, ~12 min on HACC's build server, most of it one link step). With this RCCL every RCCL run above passes;
without it everything above 16 KiB is wrong. No other change to RCCL, ROCm or PyTorch.

### 4.4 The add-on and its settings (`rccl/loom_rccl.cpp` -> `libloom_rccl.so`)

| Setting | Meaning |
|---|---|
| `LOOM_RCCL_PEER=server` / `<ip>` | which process sets up the RDMA connection (one `server`, the other its address) |
| `LOOM_DEV` | the card (`loom_fpga`, `loom_fpgab` with two drivers) |
| `LOOM_RCCL_PORT` | TCP port of the add-on's own connection set-up |
| `LOOM_RCCL_FLUSH=barrier` (default) / `kernel` / `none` | how flags are pushed out of the L2 (`kernel` hangs RCCL) |
| `LOOM_FLUSH_GAP=<us>` | pause between flushes; 50 for small messages, 100-500 for training (0 = the old, slow flood) |
| `LOOM_RCCL_HDP=<us>` | also flush the GPU's HDP every so often (test only; no effect) |
| `LOOM_RCCL_TXWIN=<n>` | packet limit of the card (default 32) |
| `LOOM_RCCL_DRAIN=<cycles>` | Loom's drain threshold (CSR 208; 250,000,000 = 1 s) |

**Changes in the add-on beyond answering RCCL's calls:**

| Change | Commit | Why |
|---|---|---|
| Card-side export addresses: each of RCCL's exports is imported into the card at an address from one reserved block, 2 MiB slots back to back (not at the GPU's own address) | be2a9361 (12-18, two-way hang work) | **the fix of the two-way hang** (3.8, DESIGN.md 38): the card's TLB has 1024 sets of 4 ways, keyed by address bits 21..12; RCCL's six 2 MiB buffers often had the same bit 21, a set then needed 5-6 ways, a landing missed, and the driver's fix waited behind the GPU's writes: the cards froze. Slots back to back never put more than 4 in a set |
| The DDP hook inside the add-on (`loom_ddp.cpp`, included by `loom_rccl.cpp`), sharing its connection, window and export slots | e88f3512 | a PyTorch run goes through Loom only (no network card, no TCP for the checks); a second connection on the same card would collide on the staging register |
| The hook's 2 MiB region placed by its card-side address in the TLB half RCCL's buffers leave free; counted with RCCL's card-side addresses | 49d43921, be2a9361 | the same TLB limit: the GPU's own 2 MiB blocks all fell into one half on HACC |

**The DDP hook** (`rccl/loom_ddp.cpp`, inside `libloom_rccl.so`, 3.11) needs no settings of its own: `TORCH_HOOK=loom` in
`torch_check.py` with the add-on loaded as for RCCL over Loom. It takes the add-on's connection after DDP's first broadcast.

RCCL itself needs: `NCCL_P2P_READ_ENABLE=0` (RCCL only writes into the other GPU, no reads through the window), `NCCL_SHM_DISABLE=1`,
`NCCL_PROTO=^LL128`, one channel and `NCCL_BUFFSIZE=1048576` (the card's address translation reaches 16 MiB of GPU memory; RCCL's shared
buffers are 2 MiB each), `HSA_FORCE_FINE_GRAIN_PCIE=1`. `rccl_check` adds `RCCL_SHOW=1` (say what wrong numbers are), `RCCL_SKIP`
(leave out operations by name, `|`-separated; quote it in a shell) and `RCCL_ONLY` (only the operations whose name contains it).

**With PyTorch** the wheel brings its own RCCL and HIP. Load `LD_PRELOAD=libloom_rccl.so:librccl.so.1` (the fenced RCCL first, PyTorch's
calls then go to it), and give the add-on PyTorch's own HIP under the names it asks for: links `libamdhip64.so.6`, `libhsa-runtime64.so.1`,
`librocm_smi64.so.7`, `librocprofiler-register.so.0` to the files in `torch/lib`, first in `LD_LIBRARY_PATH`. With the system's ROCm in the
path instead, the process holds two HIP runtimes (checked with the loader's `LD_DEBUG=bindings`).

### 4.5 Other code changed for this

`gpu_queue.hpp` (the GPU's own copy queue, the window as GPU memory, the flusher with `LOOM_FLUSH_GAP`; `dmabuf_for_gpu` maps any dma-buf, e.g. the
card's command page, for the GPU), `../sw/src/csrs.cpp` (read any of Loom's registers; `LOOM_DEV` picks the card; `WORD=VALUE` writes one first,
1867fdb1), `../sw/src/loom_bytes.cpp` and `uwin_pingpong.cpp` (take their card from `LOOM_DEV`).

| Code | Commit | Why |
|---|---|---|
| `gpu_allreduce.hpp`: the kernel parts of `gpu_allreduce.cpp` (flags, shared copy queue, barrier, addition), moved unchanged | 13aa4306 | the DDP hook uses the same method; the rebuilt `gpu_allreduce` has the same GPU instructions |
| `rccl/torch_check.py`: `TORCH_HOOK=loom|fake` | 13aa4306 .. e88f3512 | registers the DDP hook (3.11); `fake` tests its Python part on the CPU |
| `gpu_rdma.cpp` (probe, lat, stream, moe; `GPU_RDMA_BATCH`, `MOE_ONLY`, `MOE_T`, `MOE_REPS`) | 21d87d6a, 44621310, 0d8a9e41 | the GPU-initiated RDMA baseline of 3.12 on the same cards |
| `gpu_moe.cpp`, `moe.hpp` (copy and pack; wrong rows described) | 44621310, 0d8a9e41 | the MoE comparison of 3.12 |
| `gpu_moe.cpp`: `MOE_HOSTRX`, `MOE_COARSE`; `gpu_queue.hpp`: `LOOM_SDMA_QTYPE` (default unchanged) | (this commit) | 3.13: which side limits Loom's two-way rate |
| `gpu_moe.cpp`: receive region at a card-side address; dispatch timestamps (both sides); `MOE_ONLY`, `MOE_T`, `MOE_REPS`, `MOE_MARKS`, `MOE_TXWIN`, `MOE_PIECE`, `MOE_CHUNKS`; `gpu_rdma.cpp moe`: the same timestamps | (this commit) | 3.13: the freeze of 1 in 16 runs (TLB set over 4 ways), and where dispatch time goes |
| `../../09_perf_rdma/sw/src/{client,server}/main.cpp`: the card from `LOOM_DEV` | 0d8a9e41 | Coyote's own perf_rdma as the CPU baseline; both processes in one server, each with its own card (it always opened the first) |

### 4.6 Build scripts and images

| Change | Commit | Why |
|---|---|---|
| `scripts/fpga/build_loom.sh rdma55` (and `wait_build.sh`): `09_perf_rdma` on the U55C with the U55C Loom settings | 7c7fb51c, f24b0c04 | the baseline image of 3.12 must fit the same cards and driver. A **full** build (static + shell), as every working U55C image: linking the shell into the saved U55C static failed in placement (locked LUT pins in the static's converter) |
| The image `u55c-perf-rdma` (md5 00e026db) finished from the full build's linked checkpoint with `opt_design -directive ExploreWithRemap`, placer `Explore` (loom-experiments `lost_beat/resume_place.sh`) | build `dec18_u55c_rdma_opt2` | the full build failed in static placement (6 QDMA LUTs, no site), as the Loom image's had on 12-17; that build's recipe fixed it both times |
| perf_rdma's software built with `-march=znver2` (changed in a build copy only; Coyote's `sw/CMakeLists.txt` hard-codes `-march=native`) | (none) | built on HACC's build server with `-march=native`, it stopped with an illegal instruction on the GPU server (AVX-512) |

## 5. What works and what does not

| | State |
|---|---|
| GPU stores, loads and copy engine through Loom, every word checked | works |
| GPU to GPU over two cards and the switch | works (both GPUs in one server) |
| All-reduce run by the GPUs | works, 10.1 GB/s |
| RCCL over Loom, all collectives, sends one way | works with one line changed in RCCL; 8 of 8 repeats |
| PyTorch training over Loom | works, bit-identical (8 of 8 + 1,000 steps) |
| RCCL `send both ways`, `all-to-all` | works since 12-18 (card-side export addresses in the add-on; before, it hung when more than four exports shared one half of the card's TLB; 3.8, DESIGN.md 38) |
| RCCL speed | 2-5 times slower than over the network card: RCCL sends with the GPU's 256 B stores |
| PyTorch's gradient sums by the copy engine (DDP hook), everything over Loom | works: 9 of 9 runs + 1,000 steps bit-identical, 40 ms a step (36 with pause 500 us) against 71 with RCCL's stores and 36-41 over the network card (3.11) |
| RCCL as is between the two GPUs on HACC, without Loom | fails (`hipIpcGetMemHandle`), not looked into |
| Two servers with GPUs, more than two GPUs | not done (HACC has one GPU server with U55Cs) |

## 6. Build

On a machine with ROCm (HACC's build server for HACC): `make ROCM=/opt/rocm-6.3.3 MARCH=znver2 OUT=out` in this folder builds every
program, `libloom_rccl.so` (with the DDP hook) and `rccl_check`. `torch_check.py` needs no build (`TORCH_DEVICE=cpu` tests it without a GPU).
