// Part of libloom_rccl.so (included at the end of loom_rccl.cpp, not built alone): the gradient sums of PyTorch's DistributedDataParallel over Loom with gpu_allreduce's
// method (gpu_allreduce.hpp, DESIGN.md 36) instead of RCCL's all-reduce. torch_check.py (TORCH_HOOK=loom) registers a communication hook that hands every gradient bucket to
// loom_ddp_sum; RCCL runs over Loom for everything else. Everything goes through Loom: the hook uses the add-on's connection, window and export slots.
// One kernel a bucket, as k_big. A bucket of n floats: rank 0 owns the first n0 (n / 2 rounded up to 16 floats), rank 1 the rest.
//   1. the other rank's part of my numbers -> its scratch slot (copy engine, started by this GPU; the flag behind the data in the same queue)
//   2. add what arrived to my part        3. my part, now sums -> its sums slot, and a flag to myself behind it (my copy is out)
//   4. the other's sums -> my bucket; only then the slot takes the next chunk.
// The card writes a 2 MiB region of fine-grained GPU memory: 8 slots of 112 KiB for numbers, 8 for sums, the flags. The card's TLB has 1024 sets x 4 ways (key = VA bits
// 21..12, 4 KiB entries); RCCL's buffers are exports too, so the region is placed in the half of the sets (VA bit 21) where RCCL's exports leave a way free:
// the card sees the region at an address of the add-on's choice (reserved, never touched by the CPU or the GPU), not at the GPU's own. The GPU's allocations of
// 2 MiB came in one half only on HACC (12-18 hook_2: 32 of 32), so the GPU's address cannot be used for this.
// Every sum checked: each number that crosses Loom is counted on both sides with a checksum (its bits times an odd weight of its place in the bucket). At the end of each
// bucket the kernel copies its four checksums into the other GPU's region (copy engine, through Loom) and compares: numbers sent = numbers the other added, sums sent =
// sums the other received. The addition itself is local (mine + the other's: the same bits as a + b in any order).
//   loom_ddp_init()   loom_ddp_sum(bucket, floats, stream)   loom_ddp_check()   loom_ddp_stop()
namespace ddp {
constexpr uint64_t CH = 112 << 10, SL = 8, TEAM = 16, SCR = SL * CH, FLG = 2 * SL * CH, MINE = FLG + (8 << 10), THEIRS = FLG + (12 << 10), REG = 2ULL << 20, RMAX = 4096;
constexpr int CHK = LOC + CMAX;                                                     // flag slot: the other's checksums are here
struct Hk : Ar { uint64_t ck[4]; };                     // this call's checksums: 0 numbers sent, 1 numbers added (received), 2 sums sent, 3 sums received
struct Row { uint64_t n, n0, bad, dead, t_ready, t_end; };      // one call, in host memory; bad: bit i = my checksum i differs from the other's counterpart
__device__ static inline uint64_t ck(float x, uint64_t i) { return uint64_t(__float_as_uint(x)) * (2 * i + 1); }
__device__ static inline uint64_t wave_sum(uint64_t x) { for (int o = 32; o; o >>= 1) x += __shfl_xor(x, o); return x; }
// o += x (as add in gpu_allreduce.hpp), and the checksums of x and of the sums; i0 = place of o[0] in the bucket
__device__ static inline void add_ck(float *o, const float *x, uint64_t w, uint64_t t, uint64_t T, uint64_t i0, uint64_t &kx, uint64_t &ko) {
    const uint64_t w16 = w / 16; F16 *const O = reinterpret_cast<F16 *>(o); const F16 *const X = reinterpret_cast<const F16 *>(x);
    for (uint64_t i = t; i < w16; i += T) { const F16 b = X[i]; F16 c = O[i]; for (int j = 0; j < 16; j++) { c.f[j] += b.f[j]; kx += ck(b.f[j], i0 + 16 * i + j); ko += ck(c.f[j], i0 + 16 * i + j); } O[i] = c; }
    for (uint64_t i = 16 * w16 + t; i < w; i += T) { const float b = x[i], c = o[i] + b; o[i] = c; kx += ck(b, i0 + i); ko += ck(c, i0 + i); }
}
__device__ static inline void copy_ck(float *o, const float *x, uint64_t w, uint64_t t, uint64_t T, uint64_t i0, uint64_t &kx) {
    const uint64_t w16 = w / 16; F16 *const O = reinterpret_cast<F16 *>(o); const F16 *const X = reinterpret_cast<const F16 *>(x);
    for (uint64_t i = t; i < w16; i += T) { const F16 b = X[i]; for (int j = 0; j < 16; j++) kx += ck(b.f[j], i0 + 16 * i + j); O[i] = b; }
    for (uint64_t i = 16 * w16 + t; i < w; i += T) { const float b = x[i]; o[i] = b; kx += ck(b, i0 + i); }
}
// k_big of gpu_allreduce.cpp for one bucket U of nf floats, my part and the other's of any length; flag values v0 .. v0 + L - 1
__global__ void k_hook(Hk *a, float *U, uint64_t nf, uint64_t n0, uint32_t v0, Row *out) {
    __shared__ int stop; const uint64_t g = blockIdx.x, P = TEAM, s = g / P, t = threadIdx.x, me = a->rank, lane = g % P * TH + t, lanes = P * TH, w = CH / 4; const bool lead = g % P == 0 && t == 0;
    const uint64_t m0 = me ? n0 : 0, mn = me ? nf - n0 : n0, o0 = me ? 0 : n0, on = me ? n0 : nf - n0, c = ((mn > on ? mn : on) + w - 1) / w;      // my part, the other's: first place, length
    float *const in = reinterpret_cast<float *>(a->scr) + s * w, *const sum = reinterpret_cast<float *>(a->v) + s * w; uint64_t k[4] = {0, 0, 0, 0};
    all_groups(a); if (t == 0) stop = LOAD(&a->dead) != 0; __syncthreads();
    if (!stop) {
        if (g == 0 && t == 0) { submit(a, 0, 0, 0, 1, 0, v0); wait_flag(a, 0, v0); a->t0 = wall_clock64(); } all_groups(a);
        for (uint64_t kk = s, j = 0; kk < c; kk += SL, j++) {
            const uint32_t v = v0 + uint32_t(j); const uint64_t at = kk * w, mw = at < mn ? (mn - at < w ? mn - at : w) : 0, ow = at < on ? (on - at < w ? on - at : w) : 0;
            float *const mp = U + m0 + at, *const op = U + o0 + at;
            if (lead) submit(a, reinterpret_cast<uint64_t>(op), a->wscr + s * CH, 4 * ow, 1, 1 + s, v);                                                       // 1.
            for (uint64_t i = lane; i < ow; i += lanes) k[0] += ck(op[i], o0 + at + i);
            __syncthreads(); if (t == 0) wait_flag(a, 1 + s, v); __syncthreads(); add_ck(mp, in, mw, lane, lanes, m0 + at, k[1], k[2]); DONE(); __syncthreads();   // 2.
            if (t == 0) stop = ADD(&a->cnt[s], 1) + 1 == P; __syncthreads();
            if (stop && t == 0) { STORE(&a->cnt[s], 0); submit(a, reinterpret_cast<uint64_t>(mp), a->wv + s * CH, 4 * mw, 1, 1 + CMAX + s, v, LOC + s); }           // 3.
            __syncthreads(); if (t == 0) { wait_flag(a, 1 + CMAX + s, v); wait_flag(a, LOC + s, v); } __syncthreads();
            copy_ck(op, sum, ow, lane, lanes, o0 + at, k[3]); DONE(); __syncthreads();                                                                         // 4.
            if (t == 0) { const uint64_t m = ADD(&a->cnt[CMAX / 2 + s], 1) + 1, z = wall_clock64(); while (LOAD(&a->cnt[CMAX / 2 + s]) < (m + P - 1) / P * P) if (wall_clock64() - z > LIM) { STORE(&a->dead, 997); break; } if (LOAD(&a->dead)) stop = 2; else stop = 0; }
            __syncthreads(); if (stop == 2) break;                                                                                                                // the whole team has emptied the slot
        }
    }
    for (int i = 0; i < 4; i++) { const uint64_t x = wave_sum(k[i]); if ((t & 63) == 0 && x) __hip_atomic_fetch_add(&a->ck[i], x, __ATOMIC_RELAXED, __HIP_MEMORY_SCOPE_AGENT); }
    all_groups(a);
    if (g == 0 && t == 0) {                                                         // the checksums to the other GPU through Loom, behind them a flag; then compare with its
        uint64_t *const mine = reinterpret_cast<uint64_t *>(a->v + MINE); const uint64_t *const his = reinterpret_cast<const uint64_t *>(a->v + THEIRS); const uint64_t t1 = wall_clock64();
        for (int i = 0; i < 4; i++) { mine[i] = LOAD(&a->ck[i]); STORE(&a->ck[i], uint64_t(0)); }
        uint64_t bad = 0; if (!LOAD(&a->dead)) { submit(a, reinterpret_cast<uint64_t>(mine), a->wv + THEIRS, 32, 1, CHK, v0); wait_flag(a, CHK, v0); }
        if (!LOAD(&a->dead)) for (int i = 0; i < 4; i++) bad |= uint64_t(mine[i] != __atomic_load_n(his + (i ^ 1), __ATOMIC_RELAXED)) << i;      // 0 <-> 1, 2 <-> 3
        out->bad = bad; out->dead = LOAD(&a->dead); out->t_ready = a->t0; out->t_end = t1; SYS_RELEASE();
    }
}
struct State { Hk *a = nullptr; Row *rows = nullptr; uint64_t calls = 0, checked = 0, next = 1000, bad = 0; std::map<uint64_t, std::vector<double>> us; } S;
}
extern "C" {
// after RCCL has made its buffers (DDP's first broadcast): the region, its export and a window to the other rank's region, in the add-on's connection
int loom_ddp_init() {
    using namespace ddp; std::lock_guard<std::mutex> l(mu); if (!q || cfd < 0) { printf("LOOM-DDP FAIL: the add-on is not connected (RCCL over Loom must run first)\n"); return 0; }
    int used[1024] = {}; for (auto &[p, e] : exps) for (uint64_t va = reinterpret_cast<uint64_t>(p); va < reinterpret_cast<uint64_t>(p) + e.len; va += 4096) used[va >> 12 & 1023]++;
    int most[2] = {0, 0}; for (int i = 0; i < 1024; i++) most[i >> 9] = std::max(most[i >> 9], used[i]); const int h = most[1] < most[0];
    if (most[h] + 1 > 4) { printf("LOOM-DDP FAIL: RCCL's exports fill %d and %d ways of the card's TLB sets, no room for the region\n", most[0], most[1]); return 0; }
    uint8_t *m = nullptr; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&m), REG, hipDeviceMallocFinegrained));
    uint8_t *const cva = static_cast<uint8_t *>(reserve_va(2 * REG)) + uint64_t(h) * REG;                      // 1 GiB-aligned + 0 or 2 MiB: VA bit 21 = h
    HIP(hipMemset(m, 0, REG)); HIP(hipDeviceSynchronize()); int fd = -1; uint64_t off = 0; const int e = bit(exp_used), wi = bit(win_used);
    if (hsa_amd_portable_export_dmabuf(m, REG, &fd, &off) != HSA_STATUS_SUCCESS || off || e < 0 || wi < 0) { printf("LOOM-DDP FAIL: export (offset %lu, export %d, window %d)\n", (unsigned long) off, e, wi); return 0; }
    t->importDmabuf(fd, cva); program_export(*q, uint32_t(e), t->getCtid(), cva, REG); exported += REG; const uint64_t ref = export_ref(uint32_t(e)); uint64_t his = 0;
    if (!wr_full(cfd, &ref, 8) || !rd_full(cfd, &his, 8)) { printf("LOOM-DDP FAIL: the other rank did not answer\n"); return 0; }
    program_window(*q, uint32_t(wi), true, q->getCtid(), reinterpret_cast<void *>(his), REG, uint64_t(wi) * SLOT, peer_ctid); const uint64_t w = win + uint64_t(wi) * SLOT;
    Queue o; if (!queue_make(o)) return 0; const uint64_t M = reinterpret_cast<uint64_t>(m); const bool srv = !strcmp(getenv("LOOM_RCCL_PEER"), "server");
    Hk z{}; z.q = o.q; z.v = M; z.scr = M + SCR; z.flg = M + FLG; z.wv = w; z.wscr = w + SCR; z.wflg = w + FLG; z.rank = srv ? 0 : 1; z.res = z.com = o.at;
    HIP(hipMalloc(&S.a, sizeof(Hk))); HIP(hipMemcpy(S.a, &z, sizeof(z), hipMemcpyHostToDevice)); HIP(hipHostMalloc(&S.rows, RMAX * sizeof(Row), hipHostMallocCoherent)); memset(S.rows, 0, RMAX * sizeof(Row));
    printf("LOOM-DDP: rank %d, region %p, the card sees it at %p = export %d (TLB: RCCL's exports use up to %d of 4 ways in its sets, %d in the others), window %d; gradient sums by this GPU's copy engine\n", int(z.rank), static_cast<void *>(m), static_cast<void *>(cva), e, most[h], most[1 - h], wi);
    return 1;
}
// sum the n floats at p with the other rank's (both call it with the same n, in the same order); queued on stream st, returns at once
int loom_ddp_sum(void *p, uint64_t n, void *st) {
    using namespace ddp; if (!n) return 1; if (S.calls - S.checked >= RMAX) { printf("LOOM-DDP FAIL: %d sums without a check\n", int(RMAX)); return 0; }
    const uint64_t n0 = std::min<uint64_t>(n, (n / 2 + 15) / 16 * 16), w = CH / 4, c = (std::max(n0, n - n0) + w - 1) / w, L = (c + SL - 1) / SL;
    Row *r = S.rows + S.calls % RMAX; memset(r, 0, sizeof(*r)); r->n = n; r->n0 = n0;
    k_hook<<<int(SL * TEAM), TH, 0, static_cast<hipStream_t>(st)>>>(S.a, static_cast<float *>(p), n, n0, uint32_t(S.next), r); S.next += L + 1; S.calls++;
    return hipGetLastError() == hipSuccess;
}
// waits for the GPU; the number of wrong sums so far (0 = every sum's checksums equal on both ranks)
int64_t loom_ddp_check() {
    using namespace ddp; HIP(hipDeviceSynchronize());
    for (; S.checked < S.calls; S.checked++) { const Row &r = S.rows[S.checked % RMAX];
        if (r.bad || r.dead) { if (S.bad++ < 10) printf("LOOM-DDP FAIL: sum %lu (%lu floats): %s\n", (unsigned long) S.checked, (unsigned long) r.n, r.dead ? ("stopped waiting at flag " + std::to_string(r.dead - 1)).c_str() :
            ("checksums differ from the other rank's (bits " + std::to_string(r.bad) + ": 1 numbers sent, 2 added, 4 sums sent, 8 received)").c_str()); }
        else if (r.t_end > r.t_ready) S.us[r.n].push_back((r.t_end - r.t_ready) / MHZ); }
    return int64_t(S.bad);
}
void loom_ddp_stop() {
    using namespace ddp; uint64_t bytes = 0;
    for (auto &[n, v] : S.us) { std::sort(v.begin(), v.end()); const double p = v[v.size() / 2]; bytes += v.size() * n * 4;
        printf("LOOM-DDP: bucket of %8lu floats (%6.2f MB): %5zu sums, p50 %8.1f us = %5.2f GB/s (min %.1f, max %.1f)\n", (unsigned long) n, n * 4e-6, v.size(), p, n * 4 / p / 1e3, v.front(), v.back()); }
    printf("LOOM-DDP: %lu of %lu sums checked on the GPUs, %lu wrong, %.2f GB of gradients summed\n", (unsigned long) S.checked, (unsigned long) S.calls, (unsigned long) S.bad, bytes / 1e9);
}
}
