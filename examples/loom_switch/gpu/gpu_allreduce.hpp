// The parts of gpu_allreduce's method that the DDP hook (rccl/loom_ddp.cpp) uses too, moved here unchanged from gpu_allreduce.cpp (2026-12-18):
// flags in GPU memory written by the copy engine behind the data, the shared copy queue, a barrier over all work-groups, the addition.
#pragma once
#include "gpu_queue.hpp"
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
