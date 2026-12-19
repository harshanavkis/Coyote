// MoE dispatch and combine of two GPUs (expert parallelism 2), shared by gpu_moe (Loom) and gpu_rdma moe (GPU-initiated RDMA, the baseline). (2026-12-18)
// Each GPU holds T tokens of MOE_H bytes (a row of activations) in an ordinary GPU buffer, as PyTorch would have them. A token goes to the other GPU's
// experts or stays (moe_remote: a hash, about half). Dispatch: the other GPU's rows land in my DIN, in the order of its send list; my "experts" turn every
// word x of DIN into moe_expert(x) in an ordinary buffer EOUT. Combine: EOUT's rows go back into the owner's CIN (its send order); the owner copies each row
// of CIN to its token's place in OUT. Both GPUs do both at once. Every word of a returned row is checked (moe_check), with new numbers every round.
// DIN and CIN are fixed receive buffers the card writes (registered / a Loom export) on both sides; what differs is the sending side.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
constexpr uint64_t MOE_H = 8192, MOE_TMAX = 512, MOE_NMAX = 384;        // row bytes (hidden 4096 in bf16); tokens a GPU; remote rows at most (of 512: ~256)
__host__ __device__ inline uint64_t moe_hash(uint64_t x) { x ^= x >> 33; x *= 0xff51afd7ed558ccdULL; x ^= x >> 33; x *= 0xc4ceb9fe1a85ec53ULL; x ^= x >> 33; return x; }
__host__ __device__ inline bool moe_remote(uint64_t t, uint64_t rank, uint64_t seed) { return moe_hash(t * 1315423911ULL + rank * 2654435761ULL + seed * 97ULL) & 1; }
__host__ __device__ inline uint32_t moe_val(uint64_t t, uint64_t rank, uint64_t w, uint64_t seed) { return uint32_t(moe_hash((t << 20) ^ (w << 2) ^ (rank << 50) ^ (seed * 0x9E3779B97F4A7C15ULL))); }
__host__ __device__ inline uint32_t moe_expert(uint32_t x) { return x ^ 0x5a5a5a5aU; }
// the send list: my tokens that go to the other GPU, in order; the routing is the same every round (seed 0), the numbers are new
inline uint64_t moe_list(uint64_t T, uint64_t rank, uint32_t *idx) { uint64_t n = 0; for (uint64_t t = 0; t < T; t++) if (moe_remote(t, rank, 0)) idx[n++] = uint32_t(t); return n; }
__global__ void k_moe_fill(uint32_t *act, uint64_t T, uint64_t rank, uint64_t seed) {
    const uint64_t W = MOE_H / 4; for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < T * W; i += uint64_t(gridDim.x) * blockDim.x) act[i] = moe_val(i / W, rank, i % W, seed);
}
// OUT's rows of my remote tokens must hold the expert's result of my numbers; the number of wrong words
inline uint64_t moe_check(const uint32_t *out, const uint32_t *idx, uint64_t n, uint64_t rank, uint64_t seed) {
    uint64_t bad = 0; const uint64_t W = MOE_H / 4;
    for (uint64_t j = 0; j < n; j++) for (uint64_t w = 0; w < W; w++) bad += out[idx[j] * W + w] != moe_expert(moe_val(idx[j], rank, w, seed));
    return bad;
}
// what the wrong rows hold (up to `show` of them): the previous round's result (an old row), zeros (never written), or another token's result of this round
inline void moe_diag(const uint32_t *out, const uint32_t *idx, uint64_t n, uint64_t rank, uint64_t seed, int show) {
    const uint64_t W = MOE_H / 4; int shown = 0; uint64_t rows = 0;
    for (uint64_t j = 0; j < n; j++) {
        const uint32_t *o = out + idx[j] * W; uint64_t bad = 0, old = 0, zero = 0; for (uint64_t w = 0; w < W; w++) { bad += o[w] != moe_expert(moe_val(idx[j], rank, w, seed)); old += o[w] == moe_expert(moe_val(idx[j], rank, w, seed - 1)); zero += o[w] == 0; }
        if (!bad) continue; rows++; if (shown >= show) continue; shown++; long other = -1;
        for (uint64_t k = 0; k < n && other < 0; k++) if (k != j && o[0] == moe_expert(moe_val(idx[k], rank, 0, seed))) other = long(k);
        printf("     wrong row %lu of %lu (token %u): %lu of %lu words wrong; %lu as last round, %lu zero%s\n", (unsigned long) j, (unsigned long) n, idx[j], (unsigned long) bad, (unsigned long) W, (unsigned long) old, (unsigned long) zero,
               other >= 0 ? (", its first word is row " + std::to_string(other) + "'s").c_str() : "");
    }
    printf("     %lu wrong rows\n", (unsigned long) rows);
}
// a barrier over all work-groups of the kernel (they must all be resident: the kernels use few)
struct MoeSync { uint64_t arrive, phase; };
__device__ inline void moe_sync(MoeSync *s) {
    __syncthreads();
    if (threadIdx.x == 0) {
        const uint64_t p = __hip_atomic_load(&s->phase, __ATOMIC_ACQUIRE, __HIP_MEMORY_SCOPE_AGENT);
        if (__hip_atomic_fetch_add(&s->arrive, 1, __ATOMIC_ACQ_REL, __HIP_MEMORY_SCOPE_AGENT) + 1 == gridDim.x) { __hip_atomic_store(&s->arrive, 0, __ATOMIC_RELAXED, __HIP_MEMORY_SCOPE_AGENT); __hip_atomic_store(&s->phase, p + 1, __ATOMIC_RELEASE, __HIP_MEMORY_SCOPE_AGENT); }
        else while (__hip_atomic_load(&s->phase, __ATOMIC_ACQUIRE, __HIP_MEMORY_SCOPE_AGENT) == p) __builtin_amdgcn_s_sleep(1);
    }
    __syncthreads();
}
// rows j < n: dst[di ? di[j] : j] = f(src[si ? si[j] : j]), all threads of the grid, 16 B a lane. f: 0 copy, 1 the expert
__device__ inline void moe_rows(uint8_t *dst, const uint8_t *src, const uint32_t *si, const uint32_t *di, uint64_t n, int f) {
    const uint64_t V = MOE_H / 16, T = uint64_t(gridDim.x) * blockDim.x;
    for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < n * V; i += T) {
        const uint64_t j = i / V, v = i % V; uint4 x = reinterpret_cast<const uint4 *>(src + (si ? si[j] : j) * MOE_H)[v];
        if (f) { x.x = moe_expert(x.x); x.y = moe_expert(x.y); x.z = moe_expert(x.z); x.w = moe_expert(x.w); }
        reinterpret_cast<uint4 *>(dst + (di ? di[j] : j) * MOE_H)[v] = x;
    }
}
