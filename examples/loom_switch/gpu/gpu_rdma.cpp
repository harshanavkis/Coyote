// GPU-initiated RDMA on Coyote's own RDMA (examples/09_perf_rdma image on the same cards as Loom): the baseline for Loom's GPU experiments. A GPU
// kernel posts RDMA WRITEs itself: one 32 B write of a Coyote command (what cThread::invoke / postCmd write: source ctrl, source address, destination ctrl,
// destination address) into the vFPGA's 256-bit config page, which the driver exports as a dma-buf (EXPORT_REGION_CNFG_AVX) and KFD maps for the GPU.
// Same cards, RoCE stack and switch as Loom; what differs is the interface: a command per message, and the data must lie in memory the card knows.
//   gpu_rdma probe|lat|stream|moe server|<peer ip> [port]  one process per GPU + card; the "server" side answers, the other starts and measures
//   probe   the CPU posts one write with cThread::invoke, the other GPU checks it; then that GPU posts one back itself (does a GPU-posted command work?)
//   lat     ping-pong of the GPUs, 8 B .. 64 KiB, data + flag each way (two commands): one way = round trip / 2, as gpu_pp / gpu_sdma pair for Loom
//   stream  messages of 4 KiB .. 1 MiB back to back from one GPU thread (64 MiB), a flag behind, the other GPU echoes it; then the target is checked
//   moe     MoE dispatch and combine (moe.hpp; Loom: gpu_moe), two ways: "pack" = the tokens are copied into registered memory first, then sent in large writes
//           (DeepEP's way, for activations in ordinary memory); "direct" = the activations already lie in registered memory, one write a token (RDMA's best case)
// env GPU=n, LOOM_DEV=<device prefix> (the card), BUF memory: 14 MiB of fine-grained GPU memory on each side, imported into the card (registered):
// lat/stream: send area [0, 3 MiB), receive area [4 MiB, 7 MiB); moe: DIN, CIN, then send buffers or the activations; flag sources [13 MiB ..), flags
// in the last 4 KiB (slot 0, 1, 2). Flags behind data: RoCE writes of one queue pair land in order. The command FIFO (32 deep) is watched as the CPU
// does: its count is read before every 8th command.
#include "gpu_queue.hpp"
#include <coyote/cOps.hpp>
#include "moe.hpp"
constexpr uint64_t BUF = 14ULL << 20, SEND = 0, SPAN = 3ULL << 20, RECV = 4ULL << 20, FSRC = 13ULL << 20, FDST = BUF - 4096, NFS = 1024;
constexpr uint64_t M_DIN = 0, M_CIN = 3ULL << 20, M_SEND = 6ULL << 20, M_CSEND = 9ULL << 20, M_ACT = 6ULL << 20, M_EOUT = 10ULL << 20;   // moe (pack | direct)
constexpr uint64_t LIM = uint64_t(2e6 * MHZ); constexpr uint32_t FIFO_MAX = coyote::CMD_FIFO_DEPTH - coyote::CMD_FIFO_THR;
struct Rd { uint64_t *cmd; uint64_t lva, rva, tl, tr, posted, waits, dead, bad, maxcnt; uint64_t *tick; uint64_t batch; };   // batch (env GPU_RDMA_BATCH=1): see post
__device__ __host__ static inline uint64_t pat(uint64_t i, uint64_t s) { return (0x524d4100000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); }
// one lane: an RDMA WRITE of len bytes from my buffer + loff to the other's + roff. SYS_RELEASE first: the data the card is about to read leaves the L2;
// after: the command leaves it (the page is mapped cached), as one 32 B write. Each release costs ~1.2 us. With a->batch the caller releases the data once
// before a batch of commands (fresh = false), and each command pays only its own release (2026-12-19: 2.9 us a command otherwise, the CPU posts in 0.5)
__device__ static void post(Rd *a, uint64_t loff, uint64_t roff, uint64_t len, bool fresh = true) {
    if (a->posted % 8 == 0) {                                                       // as postCmd: wait while the FIFO holds more than DEPTH - THR
        const uint64_t s = wall_clock64(); for (;;) {
            __builtin_amdgcn_fence(__ATOMIC_ACQUIRE, ""); const uint32_t n = __atomic_load_n(reinterpret_cast<volatile uint32_t *>(a->cmd), __ATOMIC_RELAXED);
            if (n > a->maxcnt) a->maxcnt = n; if (n <= FIFO_MAX - 8) break; a->waits++; if (wall_clock64() - s > LIM) { a->dead = 1000; return; }
        }
    }
    if (fresh || !a->batch) SYS_RELEASE(); uint64_t *c = a->cmd;
    c[0] = a->tl | (len << 32); c[1] = a->lva + loff; c[2] = a->tr | (len << 32); c[3] = a->rva + roff;
    SYS_RELEASE(); a->posted++;
}
__device__ static bool wait_flag(Rd *a, uint64_t v, uint64_t why, uint64_t slot = 0) {
    const uint64_t *f = reinterpret_cast<const uint64_t *>(a->lva + FDST + 8 * slot); const uint64_t s = wall_clock64();
    while (__hip_atomic_load(f, __ATOMIC_ACQUIRE, __HIP_MEMORY_SCOPE_SYSTEM) != v) if (wall_clock64() - s > LIM) { a->dead = why; return false; }
    return true;
}
__device__ static void flag(Rd *a, uint64_t v, uint64_t slot = 0) {                 // 8 B from a source of its own (the card reads it when it gets to the command)
    const uint64_t o = FSRC + 8 * ((4 * v + slot) % NFS); *reinterpret_cast<volatile uint64_t *>(a->lva + o) = v; post(a, o, FDST + 8 * slot, 8);
}
__device__ static void flag_src(Rd *a, uint64_t v, uint64_t slot) { *reinterpret_cast<volatile uint64_t *>(a->lva + FSRC + 8 * ((4 * v + slot) % NFS)) = v; }
__device__ static void flag_post(Rd *a, uint64_t v, uint64_t slot) { post(a, FSRC + 8 * ((4 * v + slot) % NFS), FDST + 8 * slot, 8, false); }   // after flag_src and a release
__device__ static void post_big(Rd *a, uint64_t loff, uint64_t roff, uint64_t len) { if (a->batch) SYS_RELEASE(); for (uint64_t o = 0; o < len; o += 256 << 10) post(a, loff + o, roff + o, len - o < (256 << 10) ? len - o : 256 << 10, false); }
// MoE (moe.hpp), one round. Ordinary GPU memory: act (pack), eout (pack), out; registered (in BUF): DIN, CIN and SEND, CSEND (pack) or ACT, EOUT (direct)
struct Moe { uint64_t n, np; const uint32_t *idx; uint8_t *act, *eout, *out; uint64_t *tick; uint64_t v; MoeSync *sync; int direct, marks; };
// the time a word the host zeroed before the round becomes non-zero (the card wrote it), 0 after 2 s (as gpu_moe, 2026-12-19 dispatch phases)
__device__ static uint64_t seen(const uint8_t *p) { const uint32_t *w = reinterpret_cast<const uint32_t *>(p); const uint64_t s = wall_clock64();
    while (!__hip_atomic_load(w, __ATOMIC_RELAXED, __HIP_MEMORY_SCOPE_SYSTEM)) if (wall_clock64() - s > LIM) return 0; return wall_clock64(); }
__device__ static void see(MoeSync *s) { moe_sync(s); if (threadIdx.x == 0) __builtin_amdgcn_fence(__ATOMIC_ACQUIRE, ""); __syncthreads(); }
__global__ void k_moe(Rd *a, Moe m) {
    const bool lead = blockIdx.x == 0 && threadIdx.x == 0; uint64_t *const tk = m.tick; uint8_t *const L = reinterpret_cast<uint8_t *>(a->lva);
    moe_sync(m.sync);
    if (lead) { tk[8] = wall_clock64(); flag(a, m.v, 0); wait_flag(a, m.v, 1, 0); tk[0] = wall_clock64(); }                                    // both GPUs are in this round
    moe_sync(m.sync);
    if (!m.direct) { moe_rows(L + M_SEND, m.act, m.idx, nullptr, m.n, 0); moe_sync(m.sync); if (lead) { tk[5] = wall_clock64(); post_big(a, M_SEND, M_DIN, m.n * MOE_H); } }   // copy in, then send
    else if (lead) { if (a->batch) SYS_RELEASE(); for (uint64_t j = 0; j < m.n; j++) post(a, M_ACT + uint64_t(m.idx[j]) * MOE_H, M_DIN + j * MOE_H, MOE_H, false); }                  // a write a token
    if (lead) { tk[9] = wall_clock64(); flag(a, m.v, 1); tk[10] = wall_clock64(); wait_flag(a, m.v, 2, 1); tk[1] = wall_clock64(); }   // dispatch done (9: data commands posted, 10: flag posted)
    if (m.marks && m.np && blockIdx.x == 1 && threadIdx.x == 0) { tk[12] = seen(L + M_DIN); for (int q = 1; q < 4; q++) tk[13 + q] = seen(L + M_DIN + (m.np * q / 4) * MOE_H - 4); tk[13] = seen(L + M_DIN + m.np * MOE_H - 4); }      // + the last word of rows np/4, np/2, 3np/4   // the other GPU's first / last word here
    see(m.sync); moe_rows(m.direct ? L + M_EOUT : m.eout, L + M_DIN, nullptr, nullptr, m.np, 1); moe_sync(m.sync);       // the experts
    if (lead) tk[2] = wall_clock64();
    if (!m.direct) { moe_rows(L + M_CSEND, m.eout, nullptr, nullptr, m.np, 0); moe_sync(m.sync); if (lead) { tk[6] = wall_clock64(); post_big(a, M_CSEND, M_CIN, m.np * MOE_H); } }
    else if (lead) post_big(a, M_EOUT, M_CIN, m.np * MOE_H);
    if (lead) { flag(a, m.v, 2); wait_flag(a, m.v, 3, 2); }
    see(m.sync); moe_rows(m.out, L + M_CIN, nullptr, m.idx, m.n, 0); moe_sync(m.sync);                                  // rows to their tokens
    if (lead) { tk[3] = wall_clock64(); tk[4] = a->dead; }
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
        if (rank == 0) { marks(a, SEND, s, v, true); flag_src(a, v, 0); if (a->batch) SYS_RELEASE(); post(a, SEND, RECV, s, false); flag_post(a, v, 0); if (!wait_flag(a, v, 1 + k)) break; marks(a, RECV, s, v, false); a->tick[k - 1] = wall_clock64() - t0; }
        else { if (!wait_flag(a, v, 1 + k)) break; marks(a, RECV, s, v, false); marks(a, SEND, s, v, true); flag_src(a, v, 0); if (a->batch) SYS_RELEASE(); post(a, SEND, RECV, s, false); flag_post(a, v, 0); }
    }
}
// rank 0: total bytes in messages of s, then a flag; rank 1 echoes the flag. One round = until the echo
__global__ void k_stream(Rd *a, uint64_t s, uint64_t total, uint64_t rounds, uint64_t base, int rank) {
    for (uint64_t k = 1; k <= rounds && !a->dead; k++) {
        const uint64_t v = base + k, t0 = wall_clock64();
        if (rank == 0) { if (a->batch) SYS_RELEASE(); for (uint64_t o = 0; o < total && !a->dead; o += s) post(a, SEND + o % SPAN, RECV + o % SPAN, s, false); flag(a, v); if (!wait_flag(a, v, 1 + k)) break; a->tick[k - 1] = wall_clock64() - t0; }
        else { if (!wait_flag(a, v, 1 + k)) break; flag(a, v); }
    }
}
__global__ void k_probe(Rd *a, uint64_t v, uint64_t s, int post_it) {             // wait for v and check s bytes of pattern v; or post them
    if (post_it) { uint64_t *d = reinterpret_cast<uint64_t *>(a->lva + SEND); for (uint64_t i = 0; i < s / 8; i++) d[i] = pat(i, v); post(a, SEND, RECV, s); flag(a, v); return; }
    if (!wait_flag(a, v, 1)) return; const uint64_t *d = reinterpret_cast<const uint64_t *>(a->lva + RECV); for (uint64_t i = 0; i < s / 8; i++) a->bad += d[i] != pat(i, v);
}
__global__ void k_fill(uint64_t *d, uint64_t n, uint64_t s) { for (uint64_t i = blockIdx.x * 256 + threadIdx.x; i < n; i += gridDim.x * 256) d[i] = pat(i, s); }
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); if (argc < 3) { printf("usage: gpu_rdma probe|lat|stream|moe server|<peer ip> [port]\n"); return 2; }
    const std::string mode = argv[1]; const bool srv = std::string(argv[2]) == "server"; const int rank = srv ? 1 : 0; const uint16_t port = argc > 3 ? uint16_t(atoi(argv[3])) : 18980;
    const int gpu = getenv("GPU") ? atoi(getenv("GPU")) : 0; const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga";
    setenv("HSA_FORCE_FINE_GRAIN_PCIE", "1", 1); const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1;
    coyote::cThread q(0, getpid(), 0, nullptr, dev);
    uint8_t *m = nullptr; int bfd = -1; uint64_t off = 0; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&m), BUF, hipDeviceMallocFinegrained)); HIP(hipMemset(m, 0, BUF)); HIP(hipDeviceSynchronize());
    if (hsa_amd_portable_export_dmabuf(m, BUF, &bfd, &off) != HSA_STATUS_SUCCESS || off) { printf("FAIL: GPU memory export (offset %lu)\n", (unsigned long) off); return 1; }
    q.importDmabuf(bfd, m);                                                          // registered: the card translates this GPU memory
    if (!q.initRDMA(BUF, port, srv ? nullptr : argv[2], m)) { printf("FAIL: initRDMA\n"); return 1; }
    const coyote::ibvQp *qp = q.getQpair(); const uint64_t ctid = uint64_t(q.getCtid()) & CTRL_PID_MASK, op = (uint64_t(coyote::CoyoteOper::REMOTE_RDMA_WRITE) - REMOTE_OFFS_OPS) & CTRL_OPCODE_MASK;
    Rd z{}; z.batch = getenv("GPU_RDMA_BATCH") && atoi(getenv("GPU_RDMA_BATCH")) ? 1 : 0; z.lva = reinterpret_cast<uint64_t>(qp->local.vaddr); z.rva = reinterpret_cast<uint64_t>(qp->remote.vaddr);
    z.tl = (op << CTRL_OPCODE_OFFS) | (ctid << CTRL_PID_OFFS) | ((coyote::STRM_HOST & CTRL_STRM_MASK) << CTRL_STRM_OFFS) | CTRL_LAST;                       // as invoke(): local = source
    z.tr = (op << CTRL_OPCODE_OFFS) | (ctid << CTRL_PID_OFFS) | ((coyote::STRM_RDMA & CTRL_STRM_MASK) << CTRL_STRM_OFFS) | CTRL_LAST | CTRL_START;         // remote = destination
    z.cmd = reinterpret_cast<uint64_t *>(dmabuf_for_gpu(q.exportDmabuf(EXPORT_REGION_CNFG_AVX, 0, PG), PG, "the card's command page")); if (!z.cmd || z.lva != reinterpret_cast<uint64_t>(m)) return 1;
    printf("rank %d, GPU %d, card %s, ctid %lu: my buffer %p, the other's %p; data released %s\n", rank, gpu, dev.c_str(), (unsigned long) ctid, qp->local.vaddr, qp->remote.vaddr, z.batch ? "once a batch (GPU_RDMA_BATCH=1)" : "before every command");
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
    if (mode == "moe" && ok) {
        uint8_t *act, *eout, *out; uint32_t *idx; MoeSync *sy; HIP(hipMalloc(&act, MOE_TMAX * MOE_H)); HIP(hipMalloc(&eout, MOE_NMAX * MOE_H)); HIP(hipMalloc(&out, MOE_TMAX * MOE_H));
        HIP(hipMalloc(&idx, MOE_TMAX * 4)); HIP(hipMalloc(&sy, sizeof(MoeSync))); HIP(hipMemset(sy, 0, sizeof(MoeSync))); std::vector<uint32_t> hidx(MOE_TMAX), pidx(MOE_TMAX), host(MOE_TMAX * MOE_H / 4);
        const std::string only = getenv("MOE_ONLY") ? getenv("MOE_ONLY") : "", tsel = getenv("MOE_T") ? getenv("MOE_T") : ""; const uint64_t R = getenv("MOE_REPS") ? strtoull(getenv("MOE_REPS"), nullptr, 0) : 200;   // MOE_ONLY=pack|direct, MOE_T=<tokens>, MOE_REPS=<rounds>
        for (int direct : {0, 1}) for (uint64_t T : {32ULL, 128ULL, 512ULL}) {
            if ((!only.empty() && only != (direct ? "direct" : "pack")) || (!tsel.empty() && strtoull(tsel.c_str(), nullptr, 0) != T)) continue;
            const uint64_t n = moe_list(T, rank, hidx.data()), np = moe_list(T, 1 - rank, pidx.data()); if (n > MOE_NMAX || np > MOE_NMAX || !meet(ok)) { ok = false; break; }
            HIP(hipMemcpy(idx, hidx.data(), n * 4, hipMemcpyHostToDevice)); uint64_t bad = 0, dead = 0; std::vector<double> dis, com, exp, cin, cout_; std::vector<std::vector<double>> ph(8), qs(3); const int marks = getenv("MOE_MARKS") ? atoi(getenv("MOE_MARKS")) : 1; Rd r = z; HIP(hipMemcpy(a, &r, sizeof(Rd), hipMemcpyHostToDevice));
            uint8_t *const ac = direct ? m + M_ACT : act;
            for (uint64_t k = 0; k < R && !dead; k++) {
                k_moe_fill<<<256, 256>>>(reinterpret_cast<uint32_t *>(ac), T, rank, base); HIP(hipMemset(out, 0, T * MOE_H));
                if (marks && np) { HIP(hipMemset(m + M_DIN, 0, 4)); HIP(hipMemset(m + M_DIN + np * MOE_H - 4, 0, 4)); for (uint64_t q = 1; q < 4; q++) HIP(hipMemset(m + M_DIN + (np * q / 4) * MOE_H - 4, 0, 4)); } memset(tick, 0, 20 * 8); HIP(hipDeviceSynchronize());
                Moe mo{n, np, idx, ac, eout, out, tick, base, sy, direct, marks}; k_moe<<<64, 256>>>(a, mo); HIP(hipDeviceSynchronize());
                dead = tick[4]; HIP(hipMemcpy(host.data(), out, T * MOE_H, hipMemcpyDeviceToHost)); const uint64_t b = moe_check(host.data(), hidx.data(), n, rank, base); bad += b;
                if (b) { printf("     round %lu: %lu wrong words\n", (unsigned long) k, (unsigned long) b); moe_diag(host.data(), hidx.data(), n, rank, base, 4); } base++;
                if (k >= R / 10 && !dead) { dis.push_back((tick[1] - tick[0]) / MHZ); exp.push_back((tick[2] - tick[1]) / MHZ); com.push_back((tick[3] - tick[2]) / MHZ);
                    if (!direct) { cin.push_back((tick[5] - tick[0]) / MHZ); cout_.push_back((tick[6] - tick[2]) / MHZ); }
                    const uint64_t t0 = tick[0]; auto d = [&](uint64_t x) { return x ? (double(int64_t(x - t0))) / MHZ : -1.; };      // dispatch phases from my "both ready"
                    ph[0].push_back((t0 - tick[8]) / MHZ); ph[1].push_back(direct ? 0. : d(tick[5])); ph[2].push_back(d(tick[9])); ph[3].push_back(d(tick[10])); ph[5].push_back(d(tick[12])); ph[6].push_back(d(tick[13])); ph[7].push_back(d(tick[1])); for (int q = 1; q < 4; q++) qs[q - 1].push_back(d(tick[13 + q])); }
            }
            HIP(hipMemcpy(&r, a, sizeof(Rd), hipMemcpyDeviceToHost)); auto q50 = [](std::vector<double> x) { if (x.empty()) return 0.; std::sort(x.begin(), x.end()); return x[x.size() / 2]; }; const bool g = !bad && !dead; ok &= g;
            printf("%s RDMA MoE %-6s %3lu tokens a GPU (%3lu out, %3lu in, %lu KiB a token): dispatch p50 %7.1f us, combine %7.1f us, together %7.1f us (experts %.1f; copies into registered memory %.1f + %.1f us); %lu commands, FIFO waits %lu; wrong words %lu%s\n",
                   g ? "ok  " : "FAIL", direct ? "direct" : "pack", (unsigned long) T, (unsigned long) n, (unsigned long) np, (unsigned long) (MOE_H >> 10), q50(dis), q50(com), q50(dis) + q50(com), q50(exp), q50(cin), q50(cout_), (unsigned long) r.posted, (unsigned long) r.waits, (unsigned long) bad, dead ? ", STOPPED WAITING" : "");
            printf("     phases %s %3lu (p50 us from both ready; this GPU sends %lu rows, gets %lu): handshake %.1f | gather %.1f, data commands posted %.1f, flag posted %.1f | other's first word here %.1f, last word %.1f, flag %.1f\n",
                   direct ? "direct" : "pack", (unsigned long) T, (unsigned long) n, (unsigned long) np, q50(ph[0]), q50(ph[1]), q50(ph[2]), q50(ph[3]), q50(ph[5]), q50(ph[6]), q50(ph[7]));
            printf("     quarters %s %3lu: rows np/4 %.1f, np/2 %.1f, 3np/4 %.1f\n", direct ? "direct" : "pack", (unsigned long) T, q50(qs[0]), q50(qs[1]), q50(qs[2]));
            if (!meet(g)) { ok = false; break; }
        }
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
