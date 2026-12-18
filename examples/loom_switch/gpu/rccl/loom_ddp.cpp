// libloom_ddp.so: the gradient sums of PyTorch's DistributedDataParallel over Loom, with gpu_allreduce's method (gpu_allreduce.hpp, DESIGN.md 36) instead of RCCL's
// all-reduce. torch_check.py (TORCH_HOOK=loom) loads it with ctypes and registers a communication hook that hands every gradient bucket to loom_ddp_sum.
// One process per GPU, two ranks. A bucket of n floats: rank 0 owns the first n0 (n / 2 rounded up to 16 floats), rank 1 the rest. One kernel a bucket, as k_big:
//   1. the other rank's part of my numbers -> its scratch slot (copy engine, started by this GPU; the flag behind the data in the same queue)
//   2. add what arrived to my part        3. my part, now sums -> its sums slot, and a flag to myself behind it (my copy is out)
//   4. the other's sums -> my bucket; only then the slot takes the next chunk.
// Chunks of 256 KiB in 16 slots on each side: the card writes only an 8 MiB region of fine-grained GPU memory, the bucket itself stays in PyTorch's memory.
// The kernel runs on the stream the caller gives (torch_check: a stream of its own, so the backward pass goes on meanwhile).
// Every sum checked: each number that crosses Loom is counted on both sides with a checksum (its bits times an odd weight of its place in the bucket):
// numbers sent = numbers the other rank added, sums sent = sums the other rank received. loom_ddp_check (once a step) compares them with the other rank's over TCP.
// The addition itself is local (mine + the other's: the same bits as a + b in any order).
//   loom_ddp_init(peer "server"|<ip of rank 0>, port, card)   loom_ddp_sum(bucket, floats, stream)   loom_ddp_check()   loom_ddp_counts(...)   loom_ddp_stop()
// RCCL is not involved; its exports would share the card's TLB with this region (see loom-twoway-hang), so torch_check keeps RCCL on the network card.
#include "../gpu_allreduce.hpp"
#include <map>
using namespace loom_switch;
namespace {
constexpr uint64_t CH = 256 << 10, SL = 16, TEAM = 16, SUMS = 0, SCR = SL * CH, FLG = 2 * SL * CH, REG = FLG + (64 << 10), WIN = 10ULL << 20;   // region: sums slots, scratch slots, flags
constexpr uint64_t RMAX = 4096;
struct Hk : Ar { uint64_t ck[4]; };                     // this call's checksums: 0 numbers sent, 1 numbers added (received), 2 sums sent, 3 sums received
struct Row { uint64_t n, n0, ck[4], dead, t_in, t_ready, t_end; };      // one call, in host memory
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
// k_big of gpu_allreduce.cpp for one bucket U of N floats, my part and the other's of any length; flag values v0 .. v0 + L - 1
__global__ void k_hook(Hk *a, float *U, uint64_t N, uint64_t n0, uint32_t v0, Row *out) {
    __shared__ int stop; const uint64_t g = blockIdx.x, P = TEAM, s = g / P, t = threadIdx.x, me = a->rank, lane = g % P * TH + t, lanes = P * TH, w = CH / 4; const bool lead = g % P == 0 && t == 0;
    const uint64_t m0 = me ? n0 : 0, mn = me ? N - n0 : n0, o0 = me ? 0 : n0, on = me ? n0 : N - n0, c = ((mn > on ? mn : on) + w - 1) / w;      // my part, the other's: first place, length
    float *const in = reinterpret_cast<float *>(a->scr) + s * w, *const sum = reinterpret_cast<float *>(a->v) + s * w; uint64_t k[4] = {0, 0, 0, 0};
    if (g == 0 && t == 0) out->t_in = wall_clock64();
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
    if (g == 0 && t == 0) { for (int i = 0; i < 4; i++) { out->ck[i] = LOAD(&a->ck[i]); STORE(&a->ck[i], uint64_t(0)); } out->dead = LOAD(&a->dead); out->t_ready = a->t0; out->t_end = wall_clock64(); SYS_RELEASE(); }
}
struct State {
    coyote::cThread *q = nullptr, *t = nullptr; Queue o; Hk *a = nullptr; Row *rows = nullptr; uint64_t calls = 0, checked = 0, next = 1000, bad = 0, b0 = 0, p0 = 0, d0 = 0; int fd = -1; uint8_t *m = nullptr; uint64_t win0 = 0;
    std::map<uint64_t, std::vector<double>> us;          // per bucket size: time of a sum (from both ranks ready to the end), us
} S;
struct Wire { uint64_t n, n0, ck[4], dead; };
}
extern "C" {
int loom_ddp_init(const char *peer, int port, const char *dev) {
    setvbuf(stdout, nullptr, _IOLBF, 0); const bool srv = !strcmp(peer, "server"); int gpu = 0; HIP(hipGetDevice(&gpu)); const hsa_agent_t ag = the_gpu(gpu);
    if (!kfd_open(ag) || !queue_make(S.o)) return 0; S.q = new coyote::cThread(0, getpid(), 0, nullptr, dev); S.t = new coyote::cThread(0, getpid(), 0, nullptr, dev);
    S.fd = tcp(srv ? "" : peer, uint16_t(port + 1)); char go = 1; if (S.fd < 0 || (srv ? !wr_full(S.fd, &go, 1) : !rd_full(S.fd, &go, 1))) { printf("LOOM-DDP FAIL: the other rank did not come\n"); return 0; }
    void *st = nullptr; for (int k = 0; !st; k++) {                                   // as libloom_rccl: initRDMA's client tries to connect once
        if (!srv) usleep(250000); try { st = srv ? S.q->initRDMA(STAGING, uint16_t(port)) : S.q->initRDMA(STAGING, uint16_t(port), peer); } catch (const std::exception &e) { if (srv || k == 40) { printf("LOOM-DDP FAIL: %s\n", e.what()); return 0; } } }
    uint64_t off = 0; int bfd = -1; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&S.m), REG, hipDeviceMallocFinegrained)); HIP(hipMemset(S.m, 0, REG)); HIP(hipDeviceSynchronize());
    if (hsa_amd_portable_export_dmabuf(S.m, REG, &bfd, &off) != HSA_STATUS_SUCCESS || off) { printf("LOOM-DDP FAIL: GPU memory as a target (offset %lu)\n", (unsigned long) off); return 0; }
    S.t->importDmabuf(bfd, S.m); program_export(*S.q, 1, S.t->getCtid(), S.m, REG);
    NHello me{NMAGIC, uint32_t(S.t->getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), 0, 0}, h{};
    if (!wr_full(S.fd, &me, sizeof(me)) || !rd_full(S.fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("LOOM-DDP FAIL: hello\n"); return 0; }
    csr_write(*S.q, RDMA_STAGING_VA, h.staging_va); S.win0 = csr_read(*S.q, TX_CTL) & 0xff; csr_write(*S.q, TX_CTL, 32);
    program_window(*S.q, 1, true, S.q->getCtid(), reinterpret_cast<void *>(h.data_ref), REG, 0, h.ctid); const uint64_t w = window_for_gpu(*S.q, WIN); if (!w) return 0;
    const uint64_t M = reinterpret_cast<uint64_t>(S.m); Hk z{}; z.q = S.o.q; z.v = M + SUMS; z.scr = M + SCR; z.flg = M + FLG; z.wv = w + SUMS; z.wscr = w + SCR; z.wflg = w + FLG; z.rank = srv; z.res = z.com = S.o.at;
    HIP(hipMalloc(&S.a, sizeof(Hk))); HIP(hipMemcpy(S.a, &z, sizeof(z), hipMemcpyHostToDevice)); HIP(hipHostMalloc(&S.rows, RMAX * sizeof(Row), hipHostMallocCoherent)); memset(S.rows, 0, RMAX * sizeof(Row));
    S.b0 = csr_read(*S.q, ING_BURSTS); S.p0 = csr_read(*S.q, ING_PKT_RDMA); S.d0 = csr_read(*S.q, RX_DROP);
    printf("LOOM-DDP: rank %d, GPU %d, card %s, connected; gradient sums by this GPU's copy engine through Loom\n", srv ? 0 : 1, gpu, dev); return 1;
}
// sum the n floats at p with the other rank's (both call it with the same n, in the same order); queued on stream st, returns at once
int loom_ddp_sum(void *p, uint64_t n, void *st) {
    if (!n) return 1; if (S.calls - S.checked >= RMAX) { printf("LOOM-DDP FAIL: %d sums without a check\n", int(RMAX)); return 0; }
    const uint64_t n0 = std::min<uint64_t>(n, (n / 2 + 15) / 16 * 16), w = CH / 4, c = (std::max(n0, n - n0) + w - 1) / w, L = (c + SL - 1) / SL;
    Row *r = S.rows + S.calls % RMAX; memset(r, 0, sizeof(*r)); r->n = n; r->n0 = n0;
    k_hook<<<int(SL * TEAM), TH, 0, static_cast<hipStream_t>(st)>>>(S.a, static_cast<float *>(p), n, n0, uint32_t(S.next), r); S.next += L + 1; S.calls++;
    return hipGetLastError() == hipSuccess;
}
// waits for the GPU, then compares this rank's checksums of every sum since the last check with the other rank's; returns the number of wrong sums so far (0 = all right)
int64_t loom_ddp_check() {
    HIP(hipDeviceSynchronize()); const uint64_t k = S.calls - S.checked; std::vector<Wire> mine(k), his; uint64_t hk = 0;
    for (uint64_t i = 0; i < k; i++) { const Row &r = S.rows[(S.checked + i) % RMAX]; mine[i] = {r.n, r.n0, {r.ck[0], r.ck[1], r.ck[2], r.ck[3]}, r.dead}; if (!r.dead && r.t_end > r.t_ready) S.us[r.n].push_back((r.t_end - r.t_ready) / MHZ); }
    if (!wr_full(S.fd, &k, 8) || !wr_full(S.fd, mine.data(), k * sizeof(Wire)) || !rd_full(S.fd, &hk, 8)) { printf("LOOM-DDP FAIL: the other rank is gone\n"); return -1; }
    his.resize(hk); if (!rd_full(S.fd, his.data(), hk * sizeof(Wire))) { printf("LOOM-DDP FAIL: the other rank is gone\n"); return -1; }
    if (hk != k) { printf("LOOM-DDP FAIL: %lu sums here, %lu on the other rank\n", (unsigned long) k, (unsigned long) hk); S.bad += std::max(k, hk); S.checked = S.calls; return int64_t(S.bad); }
    for (uint64_t i = 0; i < k; i++) {
        const Wire &a = mine[i], &b = his[i]; const char *why = a.n != b.n || a.n0 != b.n0 ? "different buckets" : a.dead || b.dead ? "stopped waiting" : a.ck[0] != b.ck[1] ? "numbers sent != numbers the other added" :
            a.ck[1] != b.ck[0] ? "numbers added != numbers the other sent" : a.ck[2] != b.ck[3] ? "sums sent != sums the other received" : a.ck[3] != b.ck[2] ? "sums received != sums the other sent" : nullptr;
        if (why && S.bad++ < 10) printf("LOOM-DDP FAIL: sum %lu (%lu floats): %s%s\n", (unsigned long) (S.checked + i), (unsigned long) a.n, why, a.dead || b.dead ? (" at flag " + std::to_string((a.dead ? a.dead : b.dead) - 1)).c_str() : "");
    }
    S.checked = S.calls; return int64_t(S.bad);
}
// as loom_rccl_counts: PCIe bursts this GPU sent into the window, packets sent to the other card, packets dropped here
int loom_ddp_counts(uint64_t *bursts, uint64_t *packets, uint64_t *drops) { if (!S.q) return 0; *bursts = csr_read(*S.q, ING_BURSTS) - S.b0; *packets = csr_read(*S.q, ING_PKT_RDMA) - S.p0; *drops = csr_read(*S.q, RX_DROP) - S.d0; return 1; }
void loom_ddp_stop() {
    if (!S.q) return; uint64_t all = 0, bytes = 0;
    for (auto &[n, v] : S.us) { std::sort(v.begin(), v.end()); const double p = v[v.size() / 2]; all += v.size(); bytes += v.size() * n * 4;
        printf("LOOM-DDP: bucket of %8lu floats (%6.2f MB): %5zu sums, p50 %8.1f us = %5.2f GB/s (min %.1f, max %.1f)\n", (unsigned long) n, n * 4e-6, v.size(), p, n * 4 / p / 1e3, v.front(), v.back()); }
    printf("LOOM-DDP: %lu of %lu sums checked, %lu wrong, %.2f GB of gradients summed\n", (unsigned long) S.checked, (unsigned long) S.calls, (unsigned long) S.bad, bytes / 1e9);
    csr_write(*S.q, TX_CTL, S.win0); release_window(*S.q, 1); release_export(*S.q, 1); queue_drop(S.o);
}
}
