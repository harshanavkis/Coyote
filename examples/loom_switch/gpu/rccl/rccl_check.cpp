// RCCL's operations between two GPUs (one process each), every value checked by the GPU. The same program with RCCL as it is and with libloom_rccl.so before it.
//   rccl_check <rank 0|1> <ip of rank 0> <port> [largest size, bytes]
// Each operation and size: ROUNDS rounds with new numbers. With Loom it also asks whether at least as much went through the window as the operations had to send.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <dlfcn.h>
#include <hip/hip_runtime.h>
#include <rccl/rccl.h>
#include "../gpu_net.hpp"
using clk = std::chrono::steady_clock; static double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
#define HIP(x) do { hipError_t e_ = (x); if (e_ != hipSuccess) { printf("FAIL: %s: %s\n", #x, hipGetErrorString(e_)); fflush(stdout); _exit(1); } } while (0)
#define CCL(x) do { ncclResult_t e_ = (x); if (e_ != ncclSuccess) { printf("FAIL: %s: %s (%s)\n", #x, ncclGetErrorString(e_), ncclGetLastError(nullptr)); fflush(stdout); _exit(1); } } while (0)
__host__ __device__ static inline uint32_t val(uint64_t i, uint32_t rank, uint32_t seed) { return uint32_t(i) * 2654435761u + uint32_t(i >> 20) + rank * 0x1234567u + seed * 0x9E3779B1u; }
__host__ __device__ static inline uint32_t small(uint64_t i, uint32_t rank, uint32_t seed) { return (uint32_t(i) * 7 + rank * 331 + seed * 13) % 4093; }      // as a float: sums are exact
// what: 0 = ints of one rank, 1 = int sum, 2 = floats of one rank, 3 = float sum. The numbers start at place `first` of the pattern
__device__ static inline uint32_t want(int what, uint64_t i, uint32_t rank, uint32_t seed) {
    if (what == 0) return val(i, rank, seed); if (what == 1) return val(i, 0, seed) + val(i, 1, seed);
    const float f = what == 2 ? float(small(i, rank, seed)) : float(small(i, 0, seed)) + float(small(i, 1, seed)); return __float_as_uint(f);
}
__global__ void k_fill(uint32_t *d, uint64_t n, uint64_t first, int what, uint32_t rank, uint32_t seed) { for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < n; i += uint64_t(gridDim.x) * blockDim.x) d[i] = want(what, first + i, rank, seed); }
__global__ void k_wrong(const uint32_t *d, uint64_t n, uint64_t first, int what, uint32_t rank, uint32_t seed, uint64_t *bad) { uint64_t b = 0; for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < n; i += uint64_t(gridDim.x) * blockDim.x) b += d[i] != want(what, first + i, rank, seed); if (b) __atomic_fetch_add(bad, b, __ATOMIC_RELAXED); }
static hipStream_t st; static uint64_t *bad; static uint32_t me, seed = 1; static uint32_t *in, *out;
static int groups(uint64_t n) { return int(std::min<uint64_t>(n / 256 + 1, 2048)); }
static void fill(uint32_t *d, uint64_t n, uint64_t first, int what, uint32_t rank) { if (n) k_fill<<<groups(n), 256, 0, st>>>(d, n, first, what, rank, seed); }
static void check(const uint32_t *d, uint64_t n, uint64_t first, int what, uint32_t rank) { if (n) k_wrong<<<groups(n), 256, 0, st>>>(d, n, first, what, rank, seed, bad); }
static void finish(const char *what) {                                            // a hang is an answer too: say which operation
    const auto a = clk::now(); for (hipError_t e; (e = hipStreamQuery(st)) != hipSuccess;) { if (e != hipErrorNotReady) HIP(e); if (us(a, clk::now()) > 20e6) { printf("FAIL %s: not finished after 20 s\nRCCL CHECK FAIL (rank %u, hang)\n", what, me); fflush(stdout); _exit(4); } }
}
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); if (argc < 4) { printf("usage: rccl_check <rank> <ip of rank 0> <port> [largest size]\n"); return 2; }
    me = uint32_t(atoi(argv[1])); const uint32_t other = 1 - me; const uint16_t port = uint16_t(atoi(argv[3])); const uint64_t MAXB = argc > 4 ? strtoull(argv[4], nullptr, 0) : 64ULL << 20; constexpr uint32_t ROUNDS = 12;
    HIP(hipSetDevice(int(me))); HIP(hipStreamCreate(&st)); HIP(hipHostMalloc(&bad, 4096, hipHostMallocCoherent)); HIP(hipMalloc(&in, 2 * MAXB)); HIP(hipMalloc(&out, 2 * MAXB)); *bad = 0;
    const int fd = tcp(me ? argv[2] : "", port); ncclUniqueId id; if (fd < 0) { printf("FAIL: no connection to the other rank\n"); return 1; } int v = 0; CCL(ncclGetVersion(&v));
    if (!me) { CCL(ncclGetUniqueId(&id)); if (!wr_full(fd, &id, sizeof(id))) return 1; } else if (!rd_full(fd, &id, sizeof(id))) return 1;
    ncclComm_t c; CCL(ncclCommInitRank(&c, 2, id, int(me))); printf("rank %u: RCCL %d, communicator ready\n", me, v);
    auto counts = reinterpret_cast<int (*)(uint64_t *, uint64_t *, uint64_t *)>(dlsym(RTLD_DEFAULT, "loom_rccl_counts")); auto stop = reinterpret_cast<void (*)()>(dlsym(RTLD_DEFAULT, "loom_rccl_stop"));
    struct Op { const char *name; int kind; }; bool ok = true; uint64_t must = 0, failed = 0, done = 0;                              // must: bytes this rank had to send to the other one
    for (Op o : {Op{"send 0 -> 1", 0}, Op{"send 1 -> 0", 1}, Op{"send both ways", 2}, Op{"all-reduce int sum", 3}, Op{"all-reduce float sum", 4}, Op{"all-gather", 5}, Op{"reduce-scatter", 6}, Op{"broadcast from 0", 7}, Op{"broadcast from 1", 8}, Op{"reduce to 0", 9}, Op{"reduce to 1", 10}, Op{"all-to-all", 11}})
        for (uint64_t B = 4; B <= MAXB; B *= 16) {
            const uint64_t n = B / 4; std::vector<double> t; *bad = 0; const bool two = o.kind == 5 || o.kind == 11, half = o.kind == 6;           // two: B bytes per rank in the result; half: B per rank in the input
            for (uint32_t r = 0; r < ROUNDS; r++, seed++) {
                const int w = o.kind == 4 ? 2 : 0; fill(in, n * (half || o.kind == 11 ? 2 : 1), 0, w, me); HIP(hipMemsetAsync(out, 0xEE, n * 4 * (two ? 2 : 1), st)); uint32_t *bc = in; if (o.kind == 7 || o.kind == 8) { bc = out; if (me == uint32_t(o.kind - 7)) fill(out, n, 0, 0, me); } finish("preparing");
                char b = 1; if (!wr_full(fd, &b, 1) || !rd_full(fd, &b, 1)) { printf("FAIL: the other rank is gone\n"); return 1; } const auto a = clk::now();
                switch (o.kind) {
                    case 0: case 1: if (me == uint32_t(o.kind)) { CCL(ncclSend(in, n, ncclInt, int(other), c, st)); must += B; } else CCL(ncclRecv(out, n, ncclInt, int(other), c, st)); break;
                    case 2: CCL(ncclGroupStart()); CCL(ncclSend(in, n, ncclInt, int(other), c, st)); CCL(ncclRecv(out, n, ncclInt, int(other), c, st)); CCL(ncclGroupEnd()); must += B; break;
                    case 3: CCL(ncclAllReduce(in, out, n, ncclInt, ncclSum, c, st)); must += B; break;           // two ranks: whatever the algorithm, the other one needs all my numbers or their sums
                    case 4: CCL(ncclAllReduce(in, out, n, ncclFloat, ncclSum, c, st)); must += B; break;
                    case 5: CCL(ncclAllGather(in, out, n, ncclInt, c, st)); must += B; break;
                    case 6: CCL(ncclReduceScatter(in, out, n, ncclInt, ncclSum, c, st)); must += B; break;
                    case 7: case 8: CCL(ncclBroadcast(out, out, n, ncclInt, o.kind - 7, c, st)); if (me == uint32_t(o.kind - 7)) must += B; break;
                    case 9: case 10: CCL(ncclReduce(in, out, n, ncclInt, ncclSum, o.kind - 9, c, st)); if (me != uint32_t(o.kind - 9)) must += B; break;
                    case 11: CCL(ncclAllToAll(in, out, n, ncclInt, c, st)); must += B; break;
                }
                finish(o.name); t.push_back(us(a, clk::now()));
                switch (o.kind) {
                    case 0: case 1: if (me != uint32_t(o.kind)) check(out, n, 0, 0, other); break;
                    case 2: check(out, n, 0, 0, other); break;
                    case 3: check(out, n, 0, 1, 0); break;
                    case 4: check(out, n, 0, 3, 0); break;
                    case 5: check(out, n, 0, 0, 0); check(out + n, n, 0, 0, 1); break;
                    case 6: check(out, n, me * n, 1, 0); break;
                    case 7: case 8: check(bc, n, 0, 0, uint32_t(o.kind - 7)); break;
                    case 9: case 10: if (me == uint32_t(o.kind - 9)) check(out, n, 0, 1, 0); break;
                    case 11: check(out, n, me * n, 0, 0); check(out + n, n, me * n, 0, 1); break;
                }
                finish("checking");
            }
            std::sort(t.begin(), t.end()); const bool g = !*bad; ok &= g; failed += !g; done++; printf("%s %-20s %9lu B: wrong values %lu in %u rounds; p50 %.1f us\n", g ? "ok  " : "FAIL", o.name, (unsigned long) B, (unsigned long) *bad, ROUNDS, t[t.size() / 2]);
        }
    uint64_t bu = 0, pk = 0, dr = 0;
    if (counts && counts(&bu, &pk, &dr)) {                                        // a burst of this GPU carries at most 256 B
        const bool g = bu * 256 >= must && !dr; ok &= g; printf("%s through Loom: %lu bursts and %lu packets sent, %lu dropped here; the operations had to send %lu bytes = at least %lu bursts\n", g ? "ok  " : "FAIL", (unsigned long) bu, (unsigned long) pk, (unsigned long) dr, (unsigned long) must, (unsigned long) (must / 256));
    } else printf("info not through Loom (RCCL as it is)\n");
    CCL(ncclCommDestroy(c)); if (stop) stop(); printf("RCCL CHECK %s (rank %u: %lu of %lu cases right)\n", ok ? "PASS" : "FAIL", me, (unsigned long) (done - failed), (unsigned long) done); fflush(stdout); _exit(!ok);
}
