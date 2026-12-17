// GPU to GPU inside one server, without Loom: what the two MI210 do directly. For comparison with gpu_pp / gpu_net.
//   copy    hipMemcpyPeer GPU 0 -> GPU 1 (the copy engines)
//   stores  a kernel on GPU 0 stores into GPU 1's memory, 8 B per work-item as gpu_net's stream (4096 work-groups) and gpu_pp's messages (1 work-group)
//   pingpong  as gpu_pp: both sides kernels, data in the other GPU's memory, flags in host memory
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <vector>
#include <hip/hip_runtime.h>
using clk = std::chrono::steady_clock; static double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
#define HIP(x) do { hipError_t e_ = (x); if (e_ != hipSuccess) { printf("FAIL: %s: %s\n", #x, hipGetErrorString(e_)); exit(1); } } while (0)
#define SYS_RELEASE() __builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "")
#define PAT(i, s) ((0x4c4f4f4d00000000ULL + (s) * 0x1000000000ULL) ^ ((i) * 0x9E3779B97F4A7C15ULL))
__global__ void k_fill(volatile uint64_t *d, uint64_t words, uint64_t s) { const uint64_t n = uint64_t(blockDim.x) * gridDim.x; for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < words; i += n) d[i] = PAT(i, s); }
__global__ void k_pp(volatile uint64_t *d, volatile uint64_t *f, uint64_t *in, uint64_t *tick, uint64_t words, uint64_t rounds, int first) {
    for (uint64_t r = 1; r <= rounds; r++) { uint64_t a = 0, n = 0;
        __syncthreads(); if (threadIdx.x == 0) { a = wall_clock64(); if (!first) while (__atomic_load_n(in, __ATOMIC_ACQUIRE) != r && ++n < 40000000ULL) {} } __syncthreads();
        if (words) { for (uint64_t i = threadIdx.x; i < words; i += blockDim.x) d[i] = PAT(i, r); SYS_RELEASE(); } __syncthreads();
        if (threadIdx.x == 0) { *f = r; SYS_RELEASE(); if (first) while (__atomic_load_n(in, __ATOMIC_ACQUIRE) != r && ++n < 40000000ULL) {} tick[r - 1] = wall_clock64() - a; } __syncthreads(); } }
static uint64_t wrong(uint64_t *dev, uint64_t bytes, uint64_t s) { std::vector<uint64_t> b(bytes / 8); HIP(hipMemcpy(b.data(), dev, bytes, hipMemcpyDeviceToHost)); uint64_t n = 0; for (uint64_t i = 0; i < b.size(); i++) n += b[i] != PAT(i, s); return n; }
int main() {
    int can = 0; HIP(hipDeviceCanAccessPeer(&can, 0, 1)); uint32_t lt = 0, hops = 0; HIP(hipExtGetLinkTypeAndHopCount(0, 1, &lt, &hops)); printf("peer access %d, link type %u (2 = PCIe, 4 = Infinity Fabric), hops %u\n", can, lt, hops);
    const uint64_t L = 64ULL << 20; uint64_t *m[2], *fl[2], *tick; for (int g : {0, 1}) { HIP(hipSetDevice(g)); HIP(hipMalloc(&m[g], L)); HIP(hipDeviceEnablePeerAccess(1 - g, 0)); } HIP(hipHostMalloc(&tick, 1 << 20, hipHostMallocCoherent)); for (auto &f : fl) HIP(hipHostMalloc(&f, 4096, hipHostMallocCoherent));
    HIP(hipSetDevice(0)); k_fill<<<4096, 256>>>(m[0], L / 8, 3); HIP(hipDeviceSynchronize());
    for (uint64_t s : {65536ULL, 1048576ULL, 67108864ULL}) { std::vector<double> v; for (int k = 0; k < 60; k++) { const auto a = clk::now(); HIP(hipMemcpyPeer(m[1], 1, m[0], 0, s)); HIP(hipDeviceSynchronize()); v.push_back(us(a, clk::now())); } std::sort(v.begin(), v.end());
        printf("copy engine %8lu B: p50 %.1f us, %.2f GB/s; wrong words %lu\n", (unsigned long) s, v[30], s / v[30] / 1e3, (unsigned long) wrong(m[1], s, 3)); }
    { std::vector<double> v; for (int k = 0; k < 30; k++) { const auto a = clk::now(); k_fill<<<4096, 256>>>(m[1], L / 8, 10 + k); HIP(hipDeviceSynchronize()); v.push_back(us(a, clk::now())); } std::sort(v.begin(), v.end()); printf("kernel stores 64 MiB, 4096 work-groups: p50 %.1f us, %.2f GB/s incl. launch; wrong words %lu\n", v[15], L / v[15] / 1e3, (unsigned long) wrong(m[1], L, 39)); }
    const uint64_t R = 2100; for (uint64_t s : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL}) { *fl[0] = *fl[1] = 0; memset(tick, 0, 1 << 20);
        HIP(hipSetDevice(1)); k_pp<<<1, 256>>>(m[0], fl[0], fl[1], tick + 8192, s / 8, R, 0); HIP(hipSetDevice(0)); k_pp<<<1, 256>>>(m[1], fl[1], fl[0], tick, s / 8, R, 1); HIP(hipDeviceSynchronize()); HIP(hipSetDevice(1)); HIP(hipDeviceSynchronize());
        std::vector<double> v; for (uint64_t i = 100; i < R; i++) v.push_back(tick[i] / 25.0 / 2); std::sort(v.begin(), v.end()); printf("pingpong %8lu B one-way us: p50 %.2f p99 %.2f; wrong words %lu %lu\n", (unsigned long) s, v[v.size() / 2], v[v.size() * 99 / 100], s ? (unsigned long) wrong(m[1], s, R) : 0UL, s ? (unsigned long) wrong(m[0], s, R) : 0UL); }
    printf("P2P LOCAL DONE\n"); return 0; }
