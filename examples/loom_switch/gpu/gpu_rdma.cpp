// GPU-initiated RDMA on Coyote's own RDMA (examples/09_perf_rdma image on the same cards as Loom): the baseline for Loom's GPU experiments. A GPU
// kernel posts RDMA WRITEs itself: one 32 B write of a Coyote command (what cThread::invoke / postCmd write: source ctrl, source address, destination ctrl,
// destination address) into the vFPGA's 256-bit config page, which the driver exports as a dma-buf (EXPORT_REGION_CNFG_AVX) and KFD maps for the GPU.
// Same cards, RoCE stack and switch as Loom; what differs is the interface: a command per message, and the data must lie in memory the card knows.
//   gpu_rdma probe|lat|stream server|<peer ip> [port]      one process per GPU + card; the "server" side answers, the other starts and measures
//   probe   the CPU posts one write with cThread::invoke, the other GPU checks it; then that GPU posts one back itself (does a GPU-posted command work?)
//   lat     ping-pong of the GPUs, 8 B .. 64 KiB, data + flag each way (two commands): one way = round trip / 2, as gpu_pp / gpu_sdma pair for Loom
//   stream  messages of 4 KiB .. 1 MiB back to back from one GPU thread (64 MiB), a flag behind, the other GPU echoes it; then the target is checked
// env GPU=n, LOOM_DEV=<device prefix> (the card), BUF memory: 8 MiB of fine-grained GPU memory on each side, imported into the card (registered):
// send area [0, 3 MiB), receive area [4 MiB, 7 MiB), flag sources [7.5 MiB ..), my flag at 8 MiB - 4 KiB. Flags behind data: RoCE writes of one
// queue pair land in order. The command FIFO (32 deep) is watched as the CPU does: its count is read before every 8th command.
#include "gpu_queue.hpp"
#include <coyote/cOps.hpp>
constexpr uint64_t BUF = 8ULL << 20, SEND = 0, SPAN = 3ULL << 20, RECV = 4ULL << 20, FSRC = 7680ULL << 10, FDST = BUF - 4096, NFS = 256;
constexpr uint64_t LIM = uint64_t(2e6 * MHZ); constexpr uint32_t FIFO_MAX = coyote::CMD_FIFO_DEPTH - coyote::CMD_FIFO_THR;
struct Rd { uint64_t *cmd; uint64_t lva, rva, tl, tr, posted, waits, dead, bad, maxcnt; uint64_t *tick; };
__device__ __host__ static inline uint64_t pat(uint64_t i, uint64_t s) { return (0x524d4100000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); }
// one lane: an RDMA WRITE of len bytes from my buffer + loff to the other's + roff. SYS_RELEASE first: the data the card is about to read leaves the L2;
// after: the command leaves it (the page is mapped cached), as one 32 B write
__device__ static void post(Rd *a, uint64_t loff, uint64_t roff, uint64_t len) {
    if (a->posted % 8 == 0) {                                                       // as postCmd: wait while the FIFO holds more than DEPTH - THR
        const uint64_t s = wall_clock64(); for (;;) {
            __builtin_amdgcn_fence(__ATOMIC_ACQUIRE, ""); const uint32_t n = __atomic_load_n(reinterpret_cast<volatile uint32_t *>(a->cmd), __ATOMIC_RELAXED);
            if (n > a->maxcnt) a->maxcnt = n; if (n <= FIFO_MAX - 8) break; a->waits++; if (wall_clock64() - s > LIM) { a->dead = 1000; return; }
        }
    }
    SYS_RELEASE(); uint64_t *c = a->cmd;
    c[0] = a->tl | (len << 32); c[1] = a->lva + loff; c[2] = a->tr | (len << 32); c[3] = a->rva + roff;
    SYS_RELEASE(); a->posted++;
}
__device__ static bool wait_flag(Rd *a, uint64_t v, uint64_t why) {
    const uint64_t *f = reinterpret_cast<const uint64_t *>(a->lva + FDST); const uint64_t s = wall_clock64();
    while (__hip_atomic_load(f, __ATOMIC_ACQUIRE, __HIP_MEMORY_SCOPE_SYSTEM) != v) if (wall_clock64() - s > LIM) { a->dead = why; return false; }
    return true;
}
__device__ static void flag(Rd *a, uint64_t v) {                                    // 8 B from a slot of its own (the card reads it when it gets to the command)
    const uint64_t o = FSRC + 8 * (v % NFS); *reinterpret_cast<volatile uint64_t *>(a->lva + o) = v; post(a, o, FDST, 8);
}
__device__ static void marks(Rd *a, uint64_t off, uint64_t s, uint64_t k, bool put) {      // first and last word of a message carry the round's pattern
    uint64_t *d = reinterpret_cast<uint64_t *>(a->lva + off); const uint64_t n = s / 8;
    if (put) { d[0] = pat(0, k); if (n > 1) d[n - 1] = pat(n - 1, k); return; }
    a->bad += __atomic_load_n(&d[0], __ATOMIC_RELAXED) != pat(0, k); if (n > 1) a->bad += __atomic_load_n(&d[n - 1], __ATOMIC_RELAXED) != pat(n - 1, k);
}
// ping-pong, one thread a side; rank 0 starts and times each round
__global__ void k_lat(Rd *a, uint64_t s, uint64_t rounds, uint64_t base, int rank) {
    for (uint64_t k = 1; k <= rounds && !a->dead; k++) {
        const uint64_t v = base + k, t0 = wall_clock64();
        if (rank == 0) { marks(a, SEND, s, v, true); post(a, SEND, RECV, s); flag(a, v); if (!wait_flag(a, v, 1 + k)) break; marks(a, RECV, s, v, false); a->tick[k - 1] = wall_clock64() - t0; }
        else { if (!wait_flag(a, v, 1 + k)) break; marks(a, RECV, s, v, false); marks(a, SEND, s, v, true); post(a, SEND, RECV, s); flag(a, v); }
    }
}
// rank 0: total bytes in messages of s, then a flag; rank 1 echoes the flag. One round = until the echo
__global__ void k_stream(Rd *a, uint64_t s, uint64_t total, uint64_t rounds, uint64_t base, int rank) {
    for (uint64_t k = 1; k <= rounds && !a->dead; k++) {
        const uint64_t v = base + k, t0 = wall_clock64();
        if (rank == 0) { for (uint64_t o = 0; o < total && !a->dead; o += s) post(a, SEND + o % SPAN, RECV + o % SPAN, s); flag(a, v); if (!wait_flag(a, v, 1 + k)) break; a->tick[k - 1] = wall_clock64() - t0; }
        else { if (!wait_flag(a, v, 1 + k)) break; flag(a, v); }
    }
}
__global__ void k_probe(Rd *a, uint64_t v, uint64_t s, int post_it) {             // wait for v and check s bytes of pattern v; or post them
    if (post_it) { uint64_t *d = reinterpret_cast<uint64_t *>(a->lva + SEND); for (uint64_t i = 0; i < s / 8; i++) d[i] = pat(i, v); post(a, SEND, RECV, s); flag(a, v); return; }
    if (!wait_flag(a, v, 1)) return; const uint64_t *d = reinterpret_cast<const uint64_t *>(a->lva + RECV); for (uint64_t i = 0; i < s / 8; i++) a->bad += d[i] != pat(i, v);
}
__global__ void k_fill(uint64_t *d, uint64_t n, uint64_t s) { for (uint64_t i = blockIdx.x * 256 + threadIdx.x; i < n; i += gridDim.x * 256) d[i] = pat(i, s); }
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); if (argc < 3) { printf("usage: gpu_rdma probe|lat|stream server|<peer ip> [port]\n"); return 2; }
    const std::string mode = argv[1]; const bool srv = std::string(argv[2]) == "server"; const int rank = srv ? 1 : 0; const uint16_t port = argc > 3 ? uint16_t(atoi(argv[3])) : 18980;
    const int gpu = getenv("GPU") ? atoi(getenv("GPU")) : 0; const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga";
    setenv("HSA_FORCE_FINE_GRAIN_PCIE", "1", 1); const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1;
    coyote::cThread q(0, getpid(), 0, nullptr, dev);
    uint8_t *m = nullptr; int bfd = -1; uint64_t off = 0; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&m), BUF, hipDeviceMallocFinegrained)); HIP(hipMemset(m, 0, BUF)); HIP(hipDeviceSynchronize());
    if (hsa_amd_portable_export_dmabuf(m, BUF, &bfd, &off) != HSA_STATUS_SUCCESS || off) { printf("FAIL: GPU memory export (offset %lu)\n", (unsigned long) off); return 1; }
    q.importDmabuf(bfd, m);                                                          // registered: the card translates this GPU memory
    if (!q.initRDMA(BUF, port, srv ? nullptr : argv[2], m)) { printf("FAIL: initRDMA\n"); return 1; }
    const coyote::ibvQp *qp = q.getQpair(); const uint64_t ctid = uint64_t(q.getCtid()) & CTRL_PID_MASK, op = (uint64_t(coyote::CoyoteOper::REMOTE_RDMA_WRITE) - REMOTE_OFFS_OPS) & CTRL_OPCODE_MASK;
    Rd z{}; z.lva = reinterpret_cast<uint64_t>(qp->local.vaddr); z.rva = reinterpret_cast<uint64_t>(qp->remote.vaddr);
    z.tl = (op << CTRL_OPCODE_OFFS) | (ctid << CTRL_PID_OFFS) | ((coyote::STRM_HOST & CTRL_STRM_MASK) << CTRL_STRM_OFFS) | CTRL_LAST;                       // as invoke(): local = source
    z.tr = (op << CTRL_OPCODE_OFFS) | (ctid << CTRL_PID_OFFS) | ((coyote::STRM_RDMA & CTRL_STRM_MASK) << CTRL_STRM_OFFS) | CTRL_LAST | CTRL_START;         // remote = destination
    z.cmd = reinterpret_cast<uint64_t *>(dmabuf_for_gpu(q.exportDmabuf(EXPORT_REGION_CNFG_AVX, 0, PG), PG, "the card's command page")); if (!z.cmd || z.lva != reinterpret_cast<uint64_t>(m)) return 1;
    printf("rank %d, GPU %d, card %s, ctid %lu: my buffer %p, the other's %p\n", rank, gpu, dev.c_str(), (unsigned long) ctid, qp->local.vaddr, qp->remote.vaddr);
    Rd *a; HIP(hipMalloc(&a, sizeof(Rd))); uint64_t *tick; HIP(hipHostMalloc(&tick, 1 << 20, hipHostMallocCoherent)); z.tick = tick;
    const int fd = tcp(srv ? "" : argv[2], uint16_t(port + 1)); bool ok = fd >= 0; uint64_t base = 1000;
    auto meet = [&](bool mine) { char b = mine, c = 0; return wr_full(fd, &b, 1) && rd_full(fd, &c, 1) && b && c; };          // false if either side failed
    auto run = [&](auto launch, Rd &r) { r.dead = r.bad = r.waits = r.maxcnt = 0; HIP(hipMemcpy(a, &r, sizeof(Rd), hipMemcpyHostToDevice)); launch(); HIP(hipDeviceSynchronize()); HIP(hipMemcpy(&r, a, sizeof(Rd), hipMemcpyDeviceToHost)); return !r.dead && !r.bad; };
    auto p50 = [&](uint64_t n) { std::vector<double> v; for (uint64_t i = n / 10; i < n; i++) v.push_back(tick[i] / MHZ); std::sort(v.begin(), v.end()); return v.empty() ? 0. : v[v.size() / 2]; };
    if (mode == "probe" && ok) {
        // 1. the CPU of rank 0 posts with Coyote's own invoke (the known path), rank 1's GPU checks; 2. rank 1's GPU posts, rank 0's GPU checks
        for (int step = 1; step <= 2 && ok; step++) {
            const uint64_t v = base + step, s = 4096; const int poster = step == 1 ? 0 : 1; bool mine = true; ok = meet(true);
            if (rank == poster && step == 1) {
                std::vector<uint64_t> d(s / 8); for (uint64_t i = 0; i < s / 8; i++) d[i] = pat(i, v); HIP(hipMemcpy(m + SEND, d.data(), s, hipMemcpyHostToDevice)); HIP(hipMemcpy(m + FSRC, &v, 8, hipMemcpyHostToDevice)); HIP(hipDeviceSynchronize());
                coyote::rdmaSg g; g.local_offs = SEND; g.remote_offs = RECV; g.len = uint32_t(s); q.invoke(coyote::CoyoteOper::REMOTE_RDMA_WRITE, g);
                coyote::rdmaSg f; f.local_offs = FSRC; f.remote_offs = FDST; f.len = 8; q.invoke(coyote::CoyoteOper::REMOTE_RDMA_WRITE, f);
                printf("ok   probe %d: the CPU posted 4 KiB + flag with cThread::invoke\n", step);
            } else if (rank == poster) { Rd r = z; mine = run([&] { k_probe<<<1, 1>>>(a, v, s, 1); }, r); printf("%s probe %d: this GPU posted 4 KiB + flag itself (%lu commands; FIFO count read up to %lu)%s\n", mine ? "ok  " : "FAIL", step, (unsigned long) r.posted, (unsigned long) r.maxcnt, r.dead ? ", FIFO never drained" : ""); }
            else { Rd r = z; mine = run([&] { k_probe<<<1, 1>>>(a, v, s, 0); }, r); printf("%s probe %d: this GPU got 4 KiB from the other side (%s): %lu wrong words%s\n", mine ? "ok  " : "FAIL", step, step == 1 ? "CPU-posted" : "GPU-posted", (unsigned long) r.bad, r.dead ? ", NO FLAG in 2 s" : ""); }
            ok = meet(mine) && ok;
        }
    }
    if (mode == "lat" && ok) for (uint64_t s : {8ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL}) {
        const uint64_t R = 2000; if (!meet(ok)) { ok = false; break; } Rd r = z; memset(tick, 0, R * 8); const bool g = run([&] { k_lat<<<1, 1>>>(a, s, R, base, rank); }, r); base += R; ok &= g;
        if (rank == 0) { const double p = p50(R); printf("%s GPU-posted RDMA ping-pong %6lu B: one way p50 %7.2f us (round trip %.2f); wrong marks %lu; FIFO waits %lu%s\n", g ? "ok  " : "FAIL", (unsigned long) s, p / 2, p, (unsigned long) r.bad, (unsigned long) r.waits, r.dead ? ", STOPPED" : ""); }
        else if (!g) printf("FAIL answering %lu B: wrong marks %lu%s\n", (unsigned long) s, (unsigned long) r.bad, r.dead ? ", STOPPED" : "");
        if (!meet(ok)) { ok = false; break; }
    }
    if (mode == "stream" && ok) for (uint64_t s : {4096ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL}) {
        const uint64_t T = 64ULL << 20, R = 10; if (!meet(ok)) { ok = false; break; }
        if (rank == 0) { k_fill<<<256, 256>>>(reinterpret_cast<uint64_t *>(m + SEND), SPAN / 8, base); HIP(hipDeviceSynchronize()); }
        Rd r = z; memset(tick, 0, R * 8); bool g = run([&] { k_stream<<<1, 1>>>(a, s, T, R, base, rank); }, r);
        if (!meet(g)) { ok = false; break; }
        if (rank == 1) {                                                             // the receive area must hold the sender's pattern
            std::vector<uint64_t> d(SPAN / 8); HIP(hipMemcpy(d.data(), m + RECV, SPAN, hipMemcpyDeviceToHost)); uint64_t bad = 0; for (uint64_t i = 0; i < SPAN / 8; i++) bad += d[i] != pat(i, base);
            wr_full(fd, &bad, 8); if (bad) { printf("FAIL stream %lu B: %lu of %lu words wrong in the target\n", (unsigned long) s, (unsigned long) bad, (unsigned long) (SPAN / 8)); g = false; }
        } else { uint64_t bad = 0; rd_full(fd, &bad, 8); g &= !bad; double p = p50(R); std::vector<double> v; for (uint64_t i = 0; i < R; i++) v.push_back(tick[i] / MHZ); std::sort(v.begin(), v.end()); p = v[R / 2];
            printf("%s GPU-posted RDMA stream, messages of %7lu B, 64 MiB until the echo: p50 %8.1f us = %5.2f GB/s; %lu commands a round, FIFO waits %lu (count up to %lu); wrong words in the target %lu%s\n", g ? "ok  " : "FAIL", (unsigned long) s, p, p > 0 ? T / p / 1e3 : 0., (unsigned long) (T / s + 1), (unsigned long) r.waits, (unsigned long) r.maxcnt, (unsigned long) bad, r.dead ? ", STOPPED" : ""); }
        base += R; ok &= g;
    }
    printf("GPU RDMA %s %s (rank %d)\n", mode.c_str(), ok ? "PASS" : "FAIL", rank); fflush(stdout); return ok ? 0 : 1;
}
