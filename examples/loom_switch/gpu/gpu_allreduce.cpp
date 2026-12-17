// All-reduce (float, sum) of two GPUs over Loom, run by the GPUs: one kernel a side sends with its own copy queue, waits for the other GPU's data,
// adds and sends the sums back. No CPU between the start and the end of all rounds.
//   gpu_allreduce server|<peer ip> [port]      one process per GPU + card; env GPU=n, LOOM_DEV=<device prefix>
// A ring of two: rank r owns half r. 1. the other's half of my numbers -> its scratch; 2. add my scratch to my half; 3. my half (the sums) -> its vector.
// Cut in C chunks that overlap: chunk k is added and sent back as soon as it is there. Each chunk is a copy + a flag in one queue, so the flag lands last.
// Vectors over 8 MiB (BIG=0: leave them out) stay in plain GPU memory and pass through the region the card writes in 16 slots (k_big).
// env FLAG=gpu|host   where the flags land: the GPU's memory (default; the same way as the data, so never before it) or host memory
//     MEM=fine|coarse  the memory the card writes: fine-grained (default) or plain device memory, which the GPU may keep stale copies of in its L2
//     RUN=gpu|cpu      who runs it: the GPU (default), or the CPU the usual way (it rings the copy queue, waits for the flags and launches a kernel per addition; FLAG=host)
// Pieces up to 4 KiB go out as the GPU's own stores (SMALL=0: never), larger ones by the copy engine.
// A side is done when the other's sums are there AND its own last copies have been read out of the vector (a flag to itself behind them, LOC): the caller
// may write the vector again then. Without it (2026-12-17) the next round's numbers sometimes went out instead of the sums.
//     NOLOC=1          do not wait for it (shows the error; up to 8 MiB)      GOON=1  go on after a wrong sum
// Every round has new numbers; the kernel itself checks all sums after it, so data the GPU does not see in time counts as wrong.
#include "gpu_queue.hpp"
constexpr uint64_t VMAX = 8ULL << 20, SCR = VMAX, FLG = VMAX + VMAX / 2, REG = 14ULL << 20;       // the region: vector, scratch, flags (the card's TLB reaches 16 MiB of 4 KiB pages)
constexpr int CMAX = 64, TH = 256, LOC = 1 + 2 * CMAX;        // flag slots: 0 ready, 1.. numbers are there, 1 + CMAX.. sums are there, LOC.. my own copy is out
constexpr uint64_t LIM = uint64_t(2e6 * MHZ);                   // longest wait: 2 s
// SYS_RELEASE writes the GPU's L2 back (~1.2 us, and one after the other when several waves ask): only where data must leave the GPU, by one lane.
// DONE: this wave's stores have arrived (uncached memory: ring, doorbell; or the L2)
#define DONE() __builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "agent")
#define LOAD(p) __hip_atomic_load(p, __ATOMIC_ACQUIRE, __HIP_MEMORY_SCOPE_AGENT)
#define STORE(p, v) __hip_atomic_store(p, v, __ATOMIC_RELEASE, __HIP_MEMORY_SCOPE_AGENT)
#define ADD(p, v) __hip_atomic_fetch_add(p, v, __ATOMIC_ACQ_REL, __HIP_MEMORY_SCOPE_AGENT)
struct Ar {
    Sq q; uint64_t v, scr, flg, wv, wscr, wflg, half, chunk, c, rank, rounds, base, small, team, noloc; uint64_t *tick, *red;      // addresses: here, and the other GPU's through the window
    uint64_t res, com, arrive, phase, bad, dead, t0, cnt[CMAX];                                                          // in the GPU's memory
};
__device__ static inline float val(uint64_t i, uint64_t rank, uint64_t r) { return float((i * 7 + i / 1024 + rank * 331 + r * 13) % 4093); }   // small integers: their sum is exact
__device__ static bool wait_flag(Ar *a, uint64_t slot, uint32_t v) {              // one lane only
    const uint32_t *f = reinterpret_cast<const uint32_t *>(a->flg + 8 * slot); const uint64_t s = wall_clock64();
    for (uint64_t n = 1; __atomic_load_n(f, __ATOMIC_RELAXED) < v; n++) if (n % 64 == 0) {
        if (__atomic_load_n(f, __ATOMIC_ACQUIRE) >= v) break;
        if (wall_clock64() - s > LIM || LOAD(&a->dead)) { STORE(&a->dead, 1 + slot); return false; }
    }
    (void) __atomic_load_n(f, __ATOMIC_ACQUIRE); return true;
}
// one lane: n chunks from src to dst (the other GPU), each with its flag (and one to this side at slot own, if not 0); one doorbell
__device__ static void submit(Ar *a, uint64_t src, uint64_t dst, uint64_t len, uint64_t n, uint64_t slot, uint32_t v, uint64_t own = 0) {
    const uint64_t B = ((len ? 44 : 16) + (own ? 16 : 0)) * n; const uint64_t s = wall_clock64();
    for (bool done = false; !done;) {
        const uint64_t at = ADD(&a->res, B); uint64_t e = at; done = at % RING + B <= RING;
        if (done) for (uint64_t k = 0; k < n; k++) { if (len) e = put_copies(a->q, e, src + k * len, dst + k * len, len, len, ~0ULL); e = put_flag(a->q, e, a->wflg + 8 * (slot + k), v); if (own) e = put_flag(a->q, e, a->flg + 8 * (own + k), v); }
        else for (uint64_t k = 0; k < B; k += 4) const_cast<uint32_t *>(a->q.ring)[(at + k) % RING / 4] = 0;       // would wrap: NOPs, then another place
        SYS_RELEASE(); while (LOAD(&a->com) != at) if (wall_clock64() - s > LIM) { STORE(&a->dead, 999); return; }
        *a->q.wptr = at + B; DONE(); *a->q.db = at + B; DONE(); STORE(&a->com, at + B);
    }
}
__device__ static void all_groups(Ar *a) {                                        // a barrier over every work-group
    __syncthreads();
    if (threadIdx.x == 0) {
        const uint64_t p = LOAD(&a->phase), s = wall_clock64();
        if (ADD(&a->arrive, 1) + 1 == gridDim.x) { STORE(&a->arrive, 0); STORE(&a->phase, p + 1); }
        else while (LOAD(&a->phase) == p) if (wall_clock64() - s > 4 * LIM) { STORE(&a->dead, 998); break; }
    }
    __syncthreads();
}
// o += x, lanes of one work-group (or of several: t = lane, T = lanes); 64 B a lane at once: device memory answers a load in ~1 us whatever its width
struct F16 { float f[16]; };
__device__ static inline void add(float *o, const float *x, uint64_t w, uint64_t t, uint64_t T) {
    if (w % 16) { for (uint64_t i = t; i < w; i += T) o[i] += x[i]; return; }
    F16 *const O = reinterpret_cast<F16 *>(o); const F16 *const X = reinterpret_cast<const F16 *>(x);
    for (uint64_t i = t; i < w / 16; i += T) { const F16 b = X[i]; F16 c = O[i]; for (int j = 0; j < 16; j++) c.f[j] += b.f[j]; O[i] = c; }
}
// all lanes of one work-group: a small piece as stores into the window, then its flag
__device__ static void stores(Ar *a, const float *src, uint64_t dst, uint64_t w, uint64_t slot, uint32_t v) {
    float *const d = reinterpret_cast<float *>(dst); for (uint64_t i = threadIdx.x; i < w; i += TH) d[i] = src[i];
    DONE(); __syncthreads(); if (threadIdx.x == 0) { SYS_RELEASE(); *reinterpret_cast<volatile uint32_t *>(a->wflg + 8 * slot) = v; SYS_RELEASE(); }
}
__global__ void k_fillv(float *V, uint64_t N, uint64_t rank, uint32_t v) { for (uint64_t i = blockIdx.x * TH + threadIdx.x; i < N; i += gridDim.x * TH) V[i] = val(i, rank, v); }
__global__ void k_add(float *o, const float *x, uint64_t w) { add(o, x, w, blockIdx.x * TH + threadIdx.x, gridDim.x * TH); }
__global__ void k_check(const float *V, uint64_t N, uint32_t v, uint64_t *bad) { uint64_t b = 0; for (uint64_t i = blockIdx.x * TH + threadIdx.x; i < N; i += gridDim.x * TH) b += V[i] != val(i, 0, v) + val(i, 1, v); if (b) __atomic_fetch_add(bad, b, __ATOMIC_RELAXED); }
__global__ void k_allreduce(Ar *a) {
    __shared__ int stop; const uint64_t g = blockIdx.x, P = a->team, teams = gridDim.x / P, t = threadIdx.x, T = gridDim.x * TH, id = g * TH + t, n = a->half / 4, N = 2 * n, w = a->chunk / 4, me = a->rank; float *const V = reinterpret_cast<float *>(a->v), *const S = reinterpret_cast<float *>(a->scr);
    for (uint64_t r = 1; r <= a->rounds; r++) {
        const uint32_t v = uint32_t(a->base + r); all_groups(a); if (t == 0) stop = LOAD(&a->dead) != 0; __syncthreads(); if (stop) return;
        for (uint64_t i = id; i < N; i += T) V[i] = val(i, me, v); DONE(); all_groups(a);                  // submit / stores write the L2 back
        if (g == 0 && t == 0) { submit(a, 0, 0, 0, 1, 0, v); wait_flag(a, 0, v); a->t0 = wall_clock64(); if (!a->small) submit(a, a->v + (1 - me) * a->half, a->wscr, a->chunk, a->c, 1, v); }       // both ready, then 1.
        if (g == 0 && a->small) { __syncthreads(); stores(a, V + (1 - me) * n, a->wscr, w, 1, v); }
        for (uint64_t k = g / P; k < a->c; k += teams) {                          // a team of P work-groups adds one chunk; whoever is done last sends it back
            __syncthreads(); uint64_t b = 0; if (t == 0) { wait_flag(a, 1 + k, v); b = wall_clock64(); } __syncthreads();                        // the flag's acquire has emptied this CU's L1
            float *const o = V + me * n + k * w; add(o, S + k * w, w, g % P * TH + t, P * TH); DONE(); __syncthreads();                            // 2.
            if (t == 0) stop = ADD(&a->cnt[k], 1) + 1 == P; __syncthreads(); if (!stop) continue;
            if (t == 0) { STORE(&a->cnt[k], 0); if (k == 0) a->red[r - 1] = wall_clock64() - b; }
            if (a->small) stores(a, o, a->wv + me * a->half + k * a->chunk, w, 1 + CMAX + k, v);
            else if (t == 0) submit(a, a->v + me * a->half + k * a->chunk, a->wv + me * a->half + k * a->chunk, a->chunk, 1, 1 + CMAX + k, v, LOC + k);     // 3.
        }
        for (uint64_t k = g; k < a->c; k += gridDim.x) { if (t == 0) { wait_flag(a, 1 + CMAX + k, v); if (!a->small && !a->noloc) wait_flag(a, LOC + k, v); } __syncthreads(); }
        all_groups(a); if (g == 0 && t == 0) a->tick[r - 1] = LOAD(&a->dead) ? 0 : wall_clock64() - a->t0; __atomic_thread_fence(__ATOMIC_ACQUIRE); uint64_t b = 0;
        for (uint64_t i = id; i < N; i += T) b += V[i] != val(i, 0, v) + val(i, 1, v); if (b) __atomic_fetch_add(&a->bad, b, __ATOMIC_RELAXED);
    }
}
// Any size: the vector U is plain GPU memory, the card writes only 16 slots a step. Slot s carries chunks s, s + 16, ...: my half's chunk goes out, the other
// GPU's comes in, is added, the sum goes back, the other sum comes in and is copied to U. Only then the next chunk of this slot leaves, so a slot
// is never written before both sides have emptied it. a->v: the slots for sums, a->scr: for numbers to add; a->half of U at a->u
__global__ void k_big(Ar *a, float *U) {
    __shared__ int stop; const uint64_t g = blockIdx.x, P = a->team, s = g / P, t = threadIdx.x, T = gridDim.x * TH, id = g * TH + t, n = a->half / 4, N = 2 * n, w = a->chunk / 4, me = a->rank, L = (a->c + 15) / 16; const uint64_t lane = g % P * TH + t, lanes = P * TH;
    float *const in = reinterpret_cast<float *>(a->scr) + s * w, *const sum = reinterpret_cast<float *>(a->v) + s * w; const bool lead = g % P == 0 && t == 0;
    for (uint64_t r = 1; r <= a->rounds; r++) {
        const uint32_t v0 = uint32_t(a->base + (r - 1) * (L + 1) + 1), vr = uint32_t(a->base + r); all_groups(a); if (t == 0) stop = LOAD(&a->dead) != 0; __syncthreads(); if (stop) return;
        for (uint64_t i = id; i < N; i += T) U[i] = val(i, me, vr); DONE(); all_groups(a);
        if (g == 0 && t == 0) { submit(a, 0, 0, 0, 1, 0, v0); wait_flag(a, 0, v0); a->t0 = wall_clock64(); } all_groups(a);
        for (uint64_t k = s, j = 0; k < a->c; k += 16, j++) {
            const uint32_t v = v0 + uint32_t(j); const uint64_t own = me * a->half + k * a->chunk, other = (1 - me) * a->half + k * a->chunk, u = reinterpret_cast<uint64_t>(U);
            if (lead) submit(a, u + other, a->wscr + s * a->chunk, a->chunk, 1, 1 + s, v);                                                          // 1.
            __syncthreads(); if (t == 0) wait_flag(a, 1 + s, v); __syncthreads(); add(U + own / 4, in, w, lane, lanes); DONE(); __syncthreads();     // 2.
            if (t == 0) stop = ADD(&a->cnt[s], 1) + 1 == P; __syncthreads();
            if (stop && t == 0) { STORE(&a->cnt[s], 0); submit(a, u + own, a->wv + s * a->chunk, a->chunk, 1, 1 + CMAX + s, v, LOC + s); }          // 3.
            __syncthreads(); if (t == 0) { wait_flag(a, 1 + CMAX + s, v); wait_flag(a, LOC + s, v); } __syncthreads();
            { const F16 *const X = reinterpret_cast<const F16 *>(sum); F16 *const O = reinterpret_cast<F16 *>(U + other / 4); for (uint64_t i = lane; i < w / 16; i += lanes) { const F16 b = X[i]; O[i] = b; } } DONE(); __syncthreads();
            if (t == 0) { const uint64_t m = ADD(&a->cnt[CMAX / 2 + s], 1) + 1, z = wall_clock64(); while (LOAD(&a->cnt[CMAX / 2 + s]) < (m + P - 1) / P * P) if (wall_clock64() - z > LIM) { STORE(&a->dead, 997); break; } if (LOAD(&a->dead)) stop = 2; else stop = 0; }
            __syncthreads(); if (stop == 2) break;                                                                                                  // the whole team has emptied the slot
        }
        all_groups(a); if (g == 0 && t == 0) a->tick[r - 1] = LOAD(&a->dead) ? 0 : wall_clock64() - a->t0; uint64_t b = 0;
        for (uint64_t i = id; i < N; i += T) b += U[i] != val(i, 0, vr) + val(i, 1, vr); if (b) __atomic_fetch_add(&a->bad, b, __ATOMIC_RELAXED);
    }
}
// the CPU's side of the same thing: one round; the time in us, < 0 = a flag missing
static double cpu_round(Queue &o, const Ar &z, volatile uint64_t *flag, uint32_t v, double &red) {
    auto wait = [&](uint64_t slot) { const auto a = clk::now(); while (uint32_t(flag[slot]) < v) if (us(a, clk::now()) > 2e6) return false; return true; };
    auto ring = [&] { _mm_mfence(); *o.q.wptr = o.at; _mm_mfence(); *o.q.db = o.at; _mm_mfence(); }; float *const V = reinterpret_cast<float *>(z.v), *const S = reinterpret_cast<float *>(z.scr); const uint64_t w = z.chunk / 4; const int gr = int(std::min<uint64_t>(w / 16 / TH + 1, 256));
    k_fillv<<<256, TH>>>(V, z.half / 2, z.rank, v); HIP(hipDeviceSynchronize()); o.at = put_flag(o.q, o.at, z.wflg, v); ring(); if (!wait(0)) return -1;
    const auto a = clk::now(); for (uint64_t k = 0; k < z.c; k++) { o.at = put_copies(o.q, o.at, z.v + (1 - z.rank) * z.half + k * z.chunk, z.wscr + k * z.chunk, z.chunk, z.chunk, ~0ULL); o.at = put_flag(o.q, o.at, z.wflg + 8 * (1 + k), v); } ring();
    for (uint64_t k = 0; k < z.c; k++) {
        if (!wait(1 + k)) return -1; const auto b = clk::now(); k_add<<<gr, TH>>>(V + z.rank * z.half / 4 + k * w, S + k * w, w); HIP(hipDeviceSynchronize()); if (!k) red = us(b, clk::now());
        const uint64_t x = z.rank * z.half + k * z.chunk; o.at = put_flag(o.q, put_copies(o.q, o.at, z.v + x, z.wv + x, z.chunk, z.chunk, ~0ULL), z.wflg + 8 * (1 + CMAX + k), v); o.at = put_flag(o.q, o.at, z.flg + 8 * (LOC + k), v); ring();
    }
    for (uint64_t k = 0; k < z.c; k++) if (!wait(1 + CMAX + k) || !wait(LOC + k)) return -1; return us(a, clk::now());
}
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); using namespace loom_switch; if (argc < 2) { printf("usage: gpu_allreduce server|<peer ip> [port]\n"); return 2; }
    auto env = [](const char *n, const char *d) { const char *e = getenv(n); return std::string(e ? e : d); };
    const bool srv = std::string(argv[1]) == "server", cpu = env("RUN", "gpu") == "cpu", hostflag = cpu || env("FLAG", "gpu") == "host", small = env("SMALL", "1") == "1", fine = env("MEM", "fine") == "fine"; const uint16_t port = argc > 2 ? uint16_t(atoi(argv[2])) : 18970; const int gpu = atoi(env("GPU", "0").c_str()); const std::string dev = env("LOOM_DEV", "loom_fpga");
    setenv("HSA_FORCE_FINE_GRAIN_PCIE", "1", 1); const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1; Queue o; if (!queue_make(o)) return 1;
    coyote::cThread q(0, getpid(), 0, nullptr, dev), t(0, getpid(), 0, nullptr, dev); void *st = srv ? q.initRDMA(STAGING, port) : q.initRDMA(STAGING, port, argv[1]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    uint8_t *m = nullptr; uint64_t off = 0, *gflag; int bfd = -1; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&m), REG, fine ? hipDeviceMallocFinegrained : hipDeviceMallocDefault)); HIP(hipMemset(m, 0, REG)); HIP(hipDeviceSynchronize());
    if (hsa_amd_portable_export_dmabuf(m, REG, &bfd, &off) != HSA_STATUS_SUCCESS || off) { printf("FAIL: GPU memory as a target (offset %lu)\n", (unsigned long) off); return 1; }
    t.importDmabuf(bfd, m); uint64_t *e = host_page(t, &gflag); program_export(q, 1, t.getCtid(), m, REG); program_export(q, 2, t.getCtid(), e, PG);
    const int fd = tcp(srv ? "" : argv[1], uint16_t(port + 1)); NHello me{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), export_ref(2), 0}, h{};
    if (fd < 0 || !wr_full(fd, &me, sizeof(me)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va); const uint64_t win0 = csr_read(q, TX_CTL) & 0xff; csr_write(q, TX_CTL, 32);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), REG, 0, h.ctid); program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, DATA, h.ctid);
    const uint64_t w = window_for_gpu(q, DATA + (2 << 20)); bool ok = w != 0; int wrongs = 0; bool ok2 = true; auto meet = [&] { char b = ok2; return wr_full(fd, &b, 1) && rd_full(fd, &b, 1) && b; };      // false if either side saw a wrong sum or stopped
    Ar *a; HIP(hipMalloc(&a, sizeof(Ar))); uint64_t *tick, *red, base = 1000; HIP(hipHostMalloc(&tick, 1 << 16, hipHostMallocCoherent)); HIP(hipHostMalloc(&red, 1 << 16, hipHostMallocCoherent));
    printf("rank %d, GPU %d, card %s; the card writes %s GPU memory, flags in %s memory\n", srv, gpu, dev.c_str(), fine ? "fine-grained" : "coarse-grained", hostflag ? "host" : "GPU"); const uint64_t M = reinterpret_cast<uint64_t>(m);
    for (uint64_t sz : {8ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL, 4194304ULL, 8388608ULL}) for (uint64_t ch : {0ULL, 16384ULL, 65536ULL, 262144ULL}) {       // ch: chunk of a half, 0 = the half in one piece
        const uint64_t half = sz / 2, chunk = ch ? ch : half, c = half / chunk, R = 300; if (!ok || (ch && (half <= ch || c > CMAX))) continue; if (!meet()) { ok = false; break; }
        Ar z{}; z.q = o.q; z.v = M; z.scr = M + SCR; z.flg = hostflag ? reinterpret_cast<uint64_t>(gflag) : M + FLG; z.wv = w; z.wscr = w + SCR; z.wflg = hostflag ? w + DATA : w + FLG; z.half = half; z.chunk = chunk; z.c = c; z.rank = srv; z.rounds = R; z.base = base; z.noloc = env("NOLOC", "0") == "1"; z.team = std::min<uint64_t>(chunk / 16384 + 1, 32); z.small = small && !cpu && half <= 4096; z.tick = tick; z.red = red; z.res = z.com = o.at;
        memset(tick, 0, R * 8); HIP(hipMemcpy(a, &z, sizeof(z), hipMemcpyHostToDevice)); if (!cpu) { k_allreduce<<<int(z.team * std::min<uint64_t>(c, 16)), TH>>>(a); HIP(hipDeviceSynchronize()); HIP(hipMemcpy(&z, a, sizeof(z), hipMemcpyDeviceToHost)); o.at = z.com; }
        else { static uint64_t *bad = nullptr; if (!bad) HIP(hipHostMalloc(&bad, PG, hipHostMallocCoherent)); *bad = 0;
            for (uint64_t k = 1; k <= R && !z.dead; k++) { double rd = 0; const double x = cpu_round(o, z, e, uint32_t(base + k), rd); z.dead = x < 0; tick[k - 1] = uint64_t(std::max(x, 0.) * MHZ); red[k - 1] = uint64_t(rd * MHZ); k_check<<<256, TH>>>(reinterpret_cast<float *>(M), sz / 4, uint32_t(base + k), bad); HIP(hipDeviceSynchronize()); } z.bad = *bad; }
        base += R;
        std::vector<double> v, u; for (uint64_t i = R / 10; i < R; i++) { v.push_back(tick[i] / MHZ); u.push_back(red[i] / MHZ); } std::sort(v.begin(), v.end()); std::sort(u.begin(), u.end()); const double p = v[v.size() / 2]; const bool b = z.bad || z.dead; ok2 &= !b; if (getenv("GOON")) { static bool said = false; if (b && !said) { said = true; printf("     going on (GOON)\n"); } ok2 = !z.dead; wrongs += b; }
        printf("%s %s all-reduce %8lu B, %2lu chunk%s of %7lu B: p50 %8.1f us (p0 %.1f, p99 %.1f) = %5.2f GB/s; adding one chunk %.1f us; wrong sums %lu of %lu%s%s\n", b ? "FAIL" : "ok  ", cpu ? "cpu" : z.small ? "gpu (stores)" : "gpu", (unsigned long) sz, (unsigned long) c, c > 1 ? "s" : " ", (unsigned long) chunk, p, v[0], v[v.size() * 99 / 100], p > 0 ? sz / p / 1e3 : 0.,
               u[u.size() / 2], (unsigned long) z.bad, (unsigned long) (R * sz / 4), z.dead ? ", STOPPED WAITING at flag " : "", z.dead ? std::to_string(z.dead - 1).c_str() : "");
        if (!meet()) ok = false; ok &= ok2;
    }
    if (ok && !cpu && !hostflag && env("BIG", "1") == "1") {
        float *U; HIP(hipMalloc(&U, 256ULL << 20));
        for (uint64_t sz : {8ULL << 20, 16ULL << 20, 64ULL << 20, 256ULL << 20}) {
            const uint64_t half = sz / 2, chunk = 256 << 10, c = half / chunk, R = sz > (64ULL << 20) ? 20 : 50; if (!ok || !meet()) { ok = false; break; }
            Ar z{}; z.q = o.q; z.v = M; z.scr = M + SCR; z.flg = M + FLG; z.wv = w; z.wscr = w + SCR; z.wflg = w + FLG; z.half = half; z.chunk = chunk; z.c = c; z.rank = srv; z.rounds = R; z.base = base; z.tick = tick; z.red = red; z.team = 16; z.res = z.com = o.at; memset(tick, 0, R * 8);
            HIP(hipMemcpy(a, &z, sizeof(z), hipMemcpyHostToDevice)); k_big<<<256, TH>>>(a, U); HIP(hipDeviceSynchronize()); HIP(hipMemcpy(&z, a, sizeof(z), hipMemcpyDeviceToHost)); o.at = z.com; base += R * ((c + 15) / 16 + 1) + R;
            std::vector<double> v; for (uint64_t i = R / 10; i < R; i++) v.push_back(tick[i] / MHZ); std::sort(v.begin(), v.end()); const double p = v[v.size() / 2]; const bool b = z.bad || z.dead; ok &= !b; ok2 &= !b;
            printf("%s gpu (any size) all-reduce %9lu B, %3lu chunks of %lu B through 16 slots: p50 %8.1f us (p0 %.1f, p99 %.1f) = %5.2f GB/s; wrong sums %lu of %lu%s%s\n", b ? "FAIL" : "ok  ", (unsigned long) sz, (unsigned long) c, (unsigned long) chunk, p, v[0], v[v.size() * 99 / 100], p > 0 ? sz / p / 1e3 : 0.,
                   (unsigned long) z.bad, (unsigned long) (R * sz / 4), z.dead ? ", STOPPED WAITING at flag " : "", z.dead ? std::to_string(z.dead - 1).c_str() : ""); if (!meet()) ok = false;
        }
    }
    csr_write(q, TX_CTL, win0); for (int i : {1, 2}) { release_window(q, i); release_export(q, i); } ok &= !wrongs; queue_drop(o); printf("GPU ALLREDUCE %s (rank %d)\n", ok ? "PASS" : "FAIL", srv); fflush(stdout); return ok ? 0 : 1;
}
