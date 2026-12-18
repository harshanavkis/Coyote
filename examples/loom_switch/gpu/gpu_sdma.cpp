// GPU-initiated copy engine into Loom's window (MI210): a GPU kernel writes copy packets into an SDMA queue of its own and rings the queue's
// doorbell; the copy engine then reads GPU memory and writes the window in order (a GPU's own stores leave scattered, 256 B each).
//   gpu_sdma local                  0. the queue alone (GPU memory -> host memory, no Loom)   1. -> window -> this host's memory, no network
//   gpu_sdma net <peer ip> [port]   2. -> window -> network -> another server's memory (gpu_net_peer runs there): latency and 64 MiB streams
//   gpu_sdma pair <peer ip> [port]  3. as net, into another GPU's memory (gpu_sdma_peer): 4 MiB there, a 64 MiB stream goes over it 16 times
//   gpu_sdma read <peer ip> [port]  4. the other way: the GPU reads the peer's memory (gpu_net_peer) through the window into its own: copy engine started
//                                      by the GPU, and the GPU's own loads. Stores both ways are checked first (a read on a dead link can take the host down)
//   gpu_sdma readgpu <peer ip> [port]  as read, from the other GPU's memory (gpu_sdma_peer)
//   gpu_sdma readlim <peer ip> [port]  where a read's time goes (a load the near card answers itself, one the far card refuses = the network without its
//                                      host, a real one) and the rate against the pages read ahead and the answering side's ack window
//   gpu_sdma many <peer ip> [port]  many GPU threads share the one copy queue, each sends (then reads) messages of its own: rate against threads and size,
//                                      with a doorbell per message or one per work-group (gpu_net_peer runs on the other server)
//   gpu_sdma manygpu <peer ip> [port]  as many, into / from the other GPU's memory (gpu_sdma_peer), 4 MiB a round
//   gpu_sdma xchg server|<peer ip> [port]  two of these, each with a GPU and a card: both GPUs write into the other's memory at the same time, every round
//                                      as long as the slower direction; and one direction alone
//   gpu_sdma blast server|<peer ip> [port]  as xchg, but the GPUs' own 16 B stores (all threads, as RCCL's Simple), both at once, for BLAST_S s (20), no flags:
//                                      does the link survive two-way traffic of small pieces? (RCCL's both-way send/receive froze the cards on 2026-12-18)
//   gpu_sdma diag                   5. what limits reads, no network: round trip of one load and copy engine rate with 1, 2, 4 queues, from host memory of
//                                      each socket and from the card (a local window: the switch answers a read of it at once, with all ones)
// env GPU=n (which GPU sends), LOOM_DEV=<device prefix> (which card: the driver INST of a host with two)
// Who submits: cpu = the CPU writes the packets and rings; gpu = the GPU does both; gpu+cpubell = the GPU writes them, the CPU rings (used if
// doorbells written by the GPU do not arrive: AMD's ROCM-32598, some slots on MI300).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <cerrno>
#include <fcntl.h>
#include <immintrin.h>
#include <linux/kfd_ioctl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <hip/hip_runtime.h>
#include <hsa/hsa.h>
#include <hsa/hsa_ext_amd.h>
#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "gpu_queue.hpp"
__global__ void k_blast(uint4 *w, uint64_t n16, int passes, uint64_t p0) {      // every thread 16 B stores, then one system release per block (writes the L2 back)
    for (int p = 0; p < passes; p++) {
        for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < n16; i += uint64_t(gridDim.x) * blockDim.x) w[i] = make_uint4(uint32_t(i), uint32_t(p0 + p), 0x4c4f4f4du, uint32_t(i >> 32));
        __syncthreads(); if (threadIdx.x == 0) SYS_RELEASE(); __syncthreads();
    }
}
__global__ void k_fill(volatile uint64_t *d, uint64_t words, uint64_t s) {
    const uint64_t n = uint64_t(blockDim.x) * gridDim.x;
    for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < words; i += n)
        d[i] = (0x4c4f4f4d00000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL);
}
// One work-item: rounds times {the copies, the flag, the doorbell, wait for the echo}. tick = each round's time, 0 = no echo in 4 s
__global__ void k_send(Sq q, uint64_t at, uint64_t src, uint64_t dst, uint64_t size, uint64_t piece, uint64_t span, uint64_t flag, uint64_t base, uint64_t rounds, int bell, uint64_t *echo, uint64_t *tick, uint64_t *end) {
    for (uint64_t r = 1; r <= rounds; r++) {
        const uint64_t v = base + r, a = wall_clock64(); bool dead = false;
        at = put_flag(q, put_copies(q, at, src, dst, size, piece, span), flag, uint32_t(v)); SYS_RELEASE();
        *q.wptr = at; SYS_RELEASE(); if (bell) *q.db = at; else *q.req = at; SYS_RELEASE();
        while (__atomic_load_n(echo, __ATOMIC_ACQUIRE) < v) if (wall_clock64() - a > uint64_t(4e6 * MHZ)) { dead = true; break; }
        tick[r - 1] = dead ? 0 : wall_clock64() - a; *end = at; SYS_RELEASE(); if (dead) break;
    }
}

// the GPU's own loads: one 8 B load per work-item; and one load at a time, each from another line (latency)
__global__ void k_load(const volatile uint64_t *w, uint64_t *d, uint64_t words) {
    const uint64_t n = uint64_t(blockDim.x) * gridDim.x; for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < words; i += n) d[i] = w[i];
}
__global__ void k_load1(const volatile uint64_t *w, uint64_t *d, uint64_t *tick, uint64_t rounds, uint64_t words = DATA / 8) {
    for (uint64_t r = 0; r < rounds; r++) { const uint64_t a = wall_clock64(), i = ((r * 4097 % 1048576) * 8) % words; d[r] = w[i]; __sync_synchronize(); tick[r] = wall_clock64() - a; }
}

// nq work-items, each with a queue of its own and its part of the transfer, at the same time; tick = until the last flag
__global__ void k_multi(const Sq *q, uint64_t *at, uint64_t src, uint64_t dst, uint64_t size, uint64_t piece, uint64_t span, uint64_t *flags, uint64_t v, uint64_t *tick) {
    const uint64_t n = blockDim.x, t = threadIdx.x, part = span / n; const Sq k = q[t]; __syncthreads(); const uint64_t a = wall_clock64(); bool dead = false;
    const uint64_t e = put_flag(k, put_copies(k, at[t], src + t * part, dst + t * part, size / n, piece, part), reinterpret_cast<uint64_t>(flags + 8 * t), uint32_t(v)); SYS_RELEASE();
    *k.wptr = e; SYS_RELEASE(); *k.db = e; SYS_RELEASE(); at[t] = e;
    while (__atomic_load_n(flags + 8 * t, __ATOMIC_ACQUIRE) != v) if (wall_clock64() - a > uint64_t(4e6 * MHZ)) { dead = true; break; }
    if (dead) tick[1] = 1; __syncthreads(); if (t == 0) tick[0] = wall_clock64() - a;
}

// Many threads, one queue: thread t of n sends per messages of its own (message m: place m * n + t), pk bytes of ring each: 28 = COPY_LINEAR,
// 32 = with a NOP behind it (to see what a NOP costs).
// A thread takes ring space with an atomic add, writes its packet, and the packets are handed over in ring order: com = the ring index up to which the
// engine was told. group = 0: every message is handed over and rung alone (work-groups of ONE thread only: lanes of one wave run in lockstep, and the one
// whose turn it is would wait for the others); 1: a work-group's messages together, by its thread 0. The last thread to
// finish sends the flag and waits for the echo. The caller sees to it that a round neither wraps nor fills the ring
struct Many { uint64_t res, com, done, t0; };
__global__ void k_many(Sq q, Many *s, uint64_t src, uint64_t dst, uint64_t size, uint64_t per, int group, uint64_t pk, uint64_t flag, uint64_t v, uint64_t *echo, uint64_t *tick, uint64_t *end) {
    __shared__ unsigned long long at; const uint64_t n = uint64_t(blockDim.x) * gridDim.x, t = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x, B = group ? blockDim.x : 1, start = wall_clock64();
    __atomic_fetch_min(&s->t0, start, __ATOMIC_RELAXED); bool dead = false;
    auto ring = [&](uint64_t a, uint64_t e) {                                      // hand over [a, e): the work is inside the loop, else lanes of one wave that wait for each other hang
        for (bool go = true; go;) {
            if (__atomic_load_n(&s->com, __ATOMIC_ACQUIRE) == a) { *q.wptr = e; SYS_RELEASE(); *q.db = e; SYS_RELEASE(); __atomic_store_n(&s->com, e, __ATOMIC_RELEASE); go = false; }
            else if (wall_clock64() - start > uint64_t(4e6 * MHZ)) { dead = true; go = false; }
        }
    };
    for (uint64_t m = 0; m < per && !dead; m++) {
        uint64_t a;
        if (group) { __syncthreads(); if (threadIdx.x == 0) at = __atomic_fetch_add(&s->res, pk * B, __ATOMIC_RELAXED); __syncthreads(); a = at + pk * threadIdx.x; }
        else a = __atomic_fetch_add(&s->res, pk, __ATOMIC_RELAXED);
        const uint64_t o = (m * n + t) * size, x = src + o, y = dst + o; uint32_t *const r = const_cast<uint32_t *>(q.ring) + a % RING / 4;
        r[0] = 1; r[1] = uint32_t(size - 1); r[2] = 0; r[3] = uint32_t(x); r[4] = uint32_t(x >> 32); r[5] = uint32_t(y); r[6] = uint32_t(y >> 32); if (pk > 28) r[7] = 0; SYS_RELEASE();
        if (!group) ring(a, a + pk); else { __syncthreads(); if (threadIdx.x == 0) ring(at, at + pk * B); }
    }
    if (__atomic_add_fetch(&s->done, 1, __ATOMIC_ACQ_REL) != n) return;
    const uint64_t a = __atomic_load_n(&s->com, __ATOMIC_ACQUIRE); uint32_t *const r = const_cast<uint32_t *>(q.ring) + a % RING / 4; const uint64_t sent = wall_clock64();
    r[0] = 5; r[1] = uint32_t(flag); r[2] = uint32_t(flag >> 32); r[3] = uint32_t(v); SYS_RELEASE();
    *q.wptr = a + 16; SYS_RELEASE(); *q.db = a + 16; SYS_RELEASE(); *end = a + 16;
    while (__atomic_load_n(echo, __ATOMIC_ACQUIRE) != v) if (wall_clock64() - start > uint64_t(6e6 * MHZ)) { dead = true; break; }
    tick[0] = dead ? 0 : wall_clock64() - s->t0; tick[1] = sent - s->t0; SYS_RELEASE();
}

enum Who { CPU = 0, GPU = 1, GPU_CPUBELL = 2 }; static const char *NAME[] = {"cpu", "gpu", "gpu+cpubell"};
static uint64_t *tick, *endp, SPAN = DATA;        // SPAN: source and target repeat after this many bytes (pair: the target is 4 MiB)
// rounds of one transfer by `who`; seen: the echo (or the flag itself) as the CPU sees it, gseen as the GPU does. Returns the time in us, < 0 = no echo
static double send(Queue &o, Who who, uint64_t src, uint64_t dst, uint64_t size, uint64_t piece, uint64_t flag, uint64_t base, uint64_t rounds, volatile uint64_t *seen, uint64_t *gseen) {
    const uint64_t last = base + rounds; memset(tick, 0, rounds * 8); *o.q.req = 0; const auto a = clk::now();
    if (who == CPU) {
        for (uint64_t r = 1; r <= rounds; r++) {
            const auto b = clk::now(); o.at = put_flag(o.q, put_copies(o.q, o.at, src, dst, size, piece, SPAN), flag, uint32_t(base + r));
            _mm_mfence(); *o.q.wptr = o.at; _mm_mfence(); *o.q.db = o.at; _mm_mfence();
            while (*seen != base + r) if (us(b, clk::now()) > 4e6) return -1;
            tick[r - 1] = uint64_t(us(b, clk::now()) * MHZ);
        }
        return us(a, clk::now());
    }
    *endp = o.at; k_send<<<1, 1>>>(o.q, o.at, src, dst, size, piece, SPAN, flag, base, rounds, who == GPU, gseen, tick, endp);
    for (uint64_t rung = 0; hipStreamQuery(nullptr) != hipSuccess;) if (who == GPU_CPUBELL && *o.q.req != rung) { rung = *o.q.req; *o.q.db = rung; _mm_mfence(); }
    HIP(hipDeviceSynchronize()); o.at = *endp; return *seen == last && tick[rounds - 1] ? us(a, clk::now()) : -1;
}
// the median time (us) of reps transfers over nq queues at once, < 0 = a flag missing
static double multi(std::vector<Queue> &Q, int nq, uint64_t src, uint64_t dst, uint64_t size, uint64_t piece, uint64_t span, int reps) {
    static Sq *k; static uint64_t *at, *fl, v = 1; if (!k) { HIP(hipHostMalloc(&k, PG, hipHostMallocCoherent)); HIP(hipHostMalloc(&at, PG, hipHostMallocCoherent)); HIP(hipHostMalloc(&fl, PG, hipHostMallocCoherent)); memset(fl, 0, PG); }
    for (int i = 0; i < nq; i++) { k[i] = Q[size_t(i)].q; at[i] = Q[size_t(i)].at; } std::vector<double> t; bool dead = false;
    for (int r = 0; r < reps && !dead; r++) { tick[0] = tick[1] = 0; k_multi<<<1, nq>>>(k, at, src, dst, size, piece, span, fl, v++, tick); HIP(hipDeviceSynchronize()); dead = tick[1]; t.push_back(tick[0] / MHZ); }
    for (int i = 0; i < nq; i++) Q[size_t(i)].at = at[i]; std::sort(t.begin(), t.end()); return dead ? -1 : t[t.size() / 2];
}
// one round of n = groups x threads threads, per messages each; the time in us until the echo (or local flag), sub = until every message was handed over; < 0 = none
static double many(Queue &o, int groups, int threads, uint64_t src, uint64_t dst, uint64_t size, uint64_t per, int group, uint64_t pk, uint64_t flag, uint64_t v, uint64_t *gseen, double &sub) {
    static Many *s; if (!s) HIP(hipMalloc(&s, sizeof(Many))); 
    if (const uint64_t i = o.at % RING; i + uint64_t(groups) * uint64_t(threads) * per * pk + 16 > RING)          // the round would wrap: NOPs of up to 16 KiB to the ring's end
        for (uint64_t k = i / 4, n; k < RING / 4; k += n, o.at += 4 * n) { n = std::min<uint64_t>(RING / 4 - k, 4096); for (uint64_t j = 0; j < n; j++) o.q.ring[k + j] = 0; o.q.ring[k] = uint32_t(n - 1) << 16; }
    _mm_mfence();
    const Many z{o.at, o.at, 0, ~0ULL}; HIP(hipMemcpy(s, &z, sizeof(z), hipMemcpyHostToDevice)); tick[0] = tick[1] = 0; *endp = o.at;
    k_many<<<groups, threads>>>(o.q, s, src, dst, size, per, group, pk, flag, v, gseen, tick, endp); HIP(hipDeviceSynchronize()); o.at = *endp; sub = tick[1] / MHZ; return tick[0] ? tick[0] / MHZ : -1;
}
static uint64_t wrong(const uint64_t *d, uint64_t size, uint64_t s) { uint64_t b = 0; for (uint64_t i = 0; i < size / 8; i++) b += d[i] != npat(i, s); return b; }
static void fill(uint64_t *g, uint64_t size, uint64_t s) { k_fill<<<int(std::min<uint64_t>(size / 2048 + 1, 4096)), 256>>>(g, size / 8, s); HIP(hipDeviceSynchronize()); }

static std::string lat(uint64_t rounds) {
    std::vector<double> v; for (uint64_t i = std::min<uint64_t>(100, rounds / 2); i < rounds; i++) v.push_back(tick[i] / MHZ); std::sort(v.begin(), v.end()); char b[96];
    snprintf(b, sizeof(b), "p0 %.2f p50 %.2f p99 %.2f", v[0], v[v.size() / 2], v[v.size() * 99 / 100]); return b;
}

// 0. The queue without Loom. Also decides who may ring: a doorbell written by the GPU may not arrive; then the CPU rings the same index (must work)
static bool queue_test(Queue &o, uint64_t *g, Who &best) {
    const uint64_t N = 1 << 20; uint64_t *h; HIP(hipHostMalloc(&h, N + PG, hipHostMallocCoherent)); memset(h, 0, N + PG); uint64_t *f = h + N / 8, s = 1; best = CPU;
    auto one = [&](Who w) {
        fill(g, N, ++s); const double x = send(o, w, reinterpret_cast<uint64_t>(g), reinterpret_cast<uint64_t>(h), N, 65536, reinterpret_cast<uint64_t>(f), s - 1, 1, f, f); const uint64_t b = wrong(h, N, s);
        printf("%s queue alone, %-11s: 1 MiB GPU memory -> host memory %.1f us, wrong words %lu%s\n", x < 0 || b ? "FAIL" : "ok  ", NAME[w], x < 0 ? 0. : tick[0] / MHZ, (unsigned long) b, x < 0 ? ", NO FLAG" : ""); return x >= 0 && !b;
    };
    if (!one(CPU)) { queue_state(o); return false; }
    for (int k = 0; k < 4; k++) {
        if (one(GPU)) { best = GPU; break; }
        queue_state(o); *o.q.db = o.at; _mm_mfence(); usleep(200000); printf("     the CPU rings the same index: flag %s\n", *f == s ? "arrives, so the GPU's doorbell was lost" : "still missing"); queue_state(o);
        if (*f != s) return false;
        if (k < 3) { Queue n; if (!queue_make(n)) break; o = n; }                   // another queue = another doorbell slot; the old one stays until the end
    }
    if (best != GPU && one(GPU_CPUBELL)) best = GPU_CPUBELL;
    (void) hipHostFree(h); return true;
}

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); const std::string mode = argc > 1 ? argv[1] : ""; using namespace loom_switch;
    if (mode != "local" && mode != "diag" && !((mode == "net" || mode == "pair" || mode == "read" || mode == "readgpu" || mode == "readlim" || mode == "many" || mode == "manygpu" || mode == "xchg" || mode == "blast") && argc > 2)) { printf("usage: gpu_sdma local | diag | xchg|blast server|<peer ip> | net|pair|read|readgpu|readlim|many|manygpu <peer ip> [port]\n"); return 2; }
    const bool rgpu = mode == "readgpu", pair = mode == "pair" || rgpu || mode == "manygpu" || mode == "xchg" || mode == "blast", lim = mode == "readlim", read = mode == "read" || rgpu || lim, diag = mode == "diag", crowd = mode == "many" || mode == "manygpu", net = pair || read || crowd || mode == "net"; if (pair) SPAN = GPUB; const int gpu = getenv("GPU") ? atoi(getenv("GPU")) : 0; const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga"; const uint16_t port = argc > 3 ? uint16_t(atoi(argv[3])) : 18950;
    const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1;
    HIP(hipHostMalloc(&tick, 1 << 16, hipHostMallocCoherent)); HIP(hipHostMalloc(&endp, PG, hipHostMallocCoherent));
    uint64_t *g; HIP(hipMalloc(&g, DATA)); HIP(hipMemset(g, 0, DATA)); HIP(hipDeviceSynchronize()); const uint64_t src = reinterpret_cast<uint64_t>(g);
    Queue o; Who best; if (!queue_make(o) || !queue_test(o, g, best)) { printf("GPU SDMA FAIL (queue)\n"); return 1; }
    printf("submitting from now on: %s\n", NAME[best]); bool ok = best != CPU;
    coyote::cThread q(0, getpid(), 0, nullptr, dev), t(0, getpid(), 0, nullptr, dev); uint64_t *gseen; uint64_t base = 1000;
    auto cnt = [&] { return std::vector<uint64_t>{csr_read(q, ING_BURSTS), csr_read(q, net ? ING_PKT_RDMA : ING_PKT_LOCAL), csr_read(q, ING_STORES)}; };

    std::vector<Queue> Q{o}; if (diag || read) while (Q.size() < 4) { Queue n; if (!queue_make(n)) return 1; Q.push_back(n); }
    if (diag) {
        uint64_t *h = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, DATA})); std::vector<uint64_t> back(DATA / 8);
        program_window(q, 1, false, t.getCtid(), h, DATA, 0); const uint64_t w = window_for_gpu(q, DATA + (2 << 20)); if (!w) return 1;
        for (int where = 0; where < 3; where++) {
            uint64_t s = w; uint64_t *hm = nullptr;
            if (where < 2) {                                                      // host memory of socket 0 / 1
                hm = static_cast<uint64_t *>(mmap(nullptr, DATA, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0)); unsigned long mask = 1UL << where;
                if (hm == MAP_FAILED || syscall(SYS_mbind, hm, DATA, 2, &mask, 64UL, 0UL)) { printf("FAIL: mbind: %s\n", strerror(errno)); return 1; }
                for (uint64_t i = 0; i < DATA / 8; i++) hm[i] = npat(i, 1024); uint64_t *gp; HIP(hipHostRegister(hm, DATA, hipHostRegisterDefault)); HIP(hipHostGetDevicePointer(reinterpret_cast<void **>(&gp), hm, 0)); s = reinterpret_cast<uint64_t>(gp);
            }
            const char *nm[] = {"host memory, socket 0", "host memory, socket 1", "the card (all ones)  "};
            k_load1<<<1, 1>>>(reinterpret_cast<const volatile uint64_t *>(s), g, tick, 2000); HIP(hipDeviceSynchronize()); std::vector<uint64_t> v(tick, tick + 2000); std::sort(v.begin(), v.end());
            printf("ok   diag GPU %d, %s, from %s: one load %.2f us (p0 %.2f);", gpu, dev.c_str(), nm[where], v[1000] / MHZ, v[0] / MHZ);
            for (int nq : {1, 2, 4}) {
                HIP(hipMemset(g, 0, DATA)); HIP(hipDeviceSynchronize()); const double x = multi(Q, nq, s, src, DATA, 1 << 20, DATA, 5); HIP(hipMemcpy(back.data(), g, DATA, hipMemcpyDeviceToHost));
                uint64_t b = 0; for (uint64_t i = 0; i < DATA / 8; i++) b += back[i] != (where < 2 ? npat(i, 1024) : ~0ULL); ok &= x > 0 && !b; printf(" %d queue%s %.2f GB/s%s%s", nq, nq > 1 ? "s" : "", x > 0 ? DATA / x / 1e3 : 0., b || x < 0 ? " WRONG" : "", nq < 4 ? "," : "\n");
            }
            if (hm) { HIP(hipHostUnregister(hm)); munmap(hm, DATA); }
        }
        release_window(q, 1);
    } else if (mode == "xchg" || mode == "blast") {
        const bool srv = !strcmp(argv[2], "server"); void *st = srv ? q.initRDMA(STAGING, port) : q.initRDMA(STAGING, port, argv[2]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
        uint64_t *d = nullptr, boff = 0; int bfd = -1; HIP(hipMalloc(&d, GPUB)); HIP(hipMemset(d, 0, GPUB)); HIP(hipDeviceSynchronize());
        if (hsa_amd_portable_export_dmabuf(d, GPUB, &bfd, &boff) != HSA_STATUS_SUCCESS || boff) { printf("FAIL: GPU memory as a target\n"); return 1; }
        t.importDmabuf(bfd, d); uint64_t *e = host_page(t, &gseen); program_export(q, 1, t.getCtid(), d, GPUB); program_export(q, 2, t.getCtid(), e, PG);
        const int fd = tcp(srv ? "" : argv[2], uint16_t(port + 1)); NHello m{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), export_ref(2), 0}, h{};
        if (fd < 0 || !wr_full(fd, &m, sizeof(m)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("FAIL: hello\n"); return 1; }
        csr_write(q, RDMA_STAGING_VA, h.staging_va); const uint64_t win0 = csr_read(q, TX_CTL) & 0xff; std::vector<uint64_t> back(GPUB / 8); csr_write(q, TX_CTL, 32);
        program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), GPUB, 0, h.ctid); program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, DATA, h.ctid);
        const uint64_t w = window_for_gpu(q, DATA + (2 << 20)); auto meet = [&] { char b = 1; return wr_full(fd, &b, 1) && rd_full(fd, &b, 1); }; bool go_on = w != 0;
        if (mode == "blast") {      // both GPUs at once, no flags; a kernel that does not end within 10 s = the stores are stuck
            const double secs = getenv("BLAST_S") ? atof(getenv("BLAST_S")) : 20; uint64_t passes = 0; if (!go_on || !meet()) go_on = false; const auto t0 = clk::now();
            while (go_on && us(t0, clk::now()) < secs * 1e6) {
                k_blast<<<1024, 256>>>(reinterpret_cast<uint4 *>(w), GPUB / 16, 50, passes); const auto a = clk::now(); hipError_t e;
                while ((e = hipStreamQuery(0)) == hipErrorNotReady) if (us(a, clk::now()) > 10e6) { printf("FAIL blast: 50 passes did not finish in 10 s (the stores are stuck)\n"); go_on = false; break; }
                if (go_on && e != hipSuccess) HIP(e); if (go_on) passes += 50;
            }
            const double sec = us(t0, clk::now()) / 1e6; printf("%s blast: %lu passes of %lu KiB in %.1f s = %.2f GB/s this way, both GPUs at once\n", go_on ? "ok  " : "FAIL", (unsigned long) passes, (unsigned long) (GPUB >> 10), sec, double(passes) * double(GPUB) / sec / 1e9);
            ok &= go_on; if (go_on) go_on = meet();
        } else
        for (uint64_t sz : {65536ULL, 1048576ULL, 4194304ULL, (unsigned long long) DATA}) for (int both : {0, 1}) {
            const uint64_t R = sz == DATA ? 10 : 500, in = std::min(sz, SPAN), seed = base + R + (srv ? 500000 : 0), his = base + R + (srv ? 0 : 500000), mine = srv && !both ? 0 : sz, got = !srv && !both ? 0 : sz;
            if (mine) fill(g, in, seed); if (!go_on || !meet()) { go_on = false; break; }
            const double x = send(o, best, src, w, mine, 1 << 20, w + DATA, base, R, e, gseen); go_on = x > 0 && meet(); base += R; double sum = 0; for (uint64_t k = R / 10; k < R; k++) sum += tick[k] / MHZ; sum /= double(R - R / 10);
            uint64_t b = 0; if (got) { HIP(hipMemcpy(back.data(), d, in, hipMemcpyDeviceToHost)); b = wrong(back.data(), in, his); } ok &= x > 0 && !b;
            printf("%s xchg, %s %8lu B: %.1f us a round; this GPU sends %5.2f GB/s and receives %5.2f GB/s; wrong words %lu%s\n", x < 0 || b ? "FAIL" : "ok  ", both ? "both ways" : "one way  ", (unsigned long) sz, sum, mine / sum / 1e3, got / sum / 1e3, (unsigned long) b, x < 0 ? ", NO FLAG" : "");
            if (!go_on || !meet()) { go_on = false; break; }
        }
        ok &= go_on; csr_write(q, TX_CTL, win0); for (int i : {1, 2}) { release_window(q, i); release_export(q, i); }
    } else if (!net) {                                                             // 1. window -> this host's memory
        uint64_t *h = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, DATA})); memset(h, 0, DATA); uint64_t *f = host_page(t, &gseen);
        program_window(q, 1, false, t.getCtid(), h, DATA, 0); program_window(q, 2, false, t.getCtid(), f, PG, DATA); const uint64_t w = window_for_gpu(q, DATA + (2 << 20)); if (!w) return 1;
        for (Who who : {CPU, best}) for (uint64_t sz : {4096ULL, 65536ULL, 1048576ULL, (unsigned long long) DATA}) for (uint64_t pc : {4096ULL, 65536ULL, 1048576ULL}) {
            if (pc > sz || (sz < DATA && pc != std::min<uint64_t>(sz, 65536))) continue;
            const uint64_t R = sz == DATA ? 3 : 1000; fill(g, sz, base + R); const auto c0 = cnt();
            const double x = send(o, who, src, w, sz, pc, w + DATA, base, R, f, gseen); usleep(1000); const auto c1 = cnt(); const uint64_t b = wrong(h, sz, base + R); base += R; ok &= x >= 0 && !b;
            printf("%s local, %-11s %8lu B in %7lu B copies: us %s, %.2f GB/s at p0; %.0f B a burst, %.0f B a packet; wrong words %lu%s\n", x < 0 || b ? "FAIL" : "ok  ", NAME[who], (unsigned long) sz, (unsigned long) pc, lat(R).c_str(),
                   sz / (*std::min_element(tick, tick + R) / MHZ) / 1e3, double(sz * R) / double(std::max<uint64_t>(c1[0] - c0[0], 1)), double(sz * R) / double(std::max<uint64_t>(c1[1] - c0[1], 1)), (unsigned long) b, x < 0 ? ", NO FLAG" : "");
            if (x < 0) { queue_state(o); goto out; }
        }
        for (int i : {1, 2}) release_window(q, i);
    } else {                                                                       // 2. -> network -> the peer's memory; its CPU checks and echoes
        void *st = q.initRDMA(STAGING, port, argv[2]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
        uint64_t *e = host_page(t, &gseen); program_export(q, 2, t.getCtid(), e, PG); program_export(q, 3, t.getCtid(), e, PG);       // 3: the peer's unused GPU target
        const int fd = tcp(argv[2], uint16_t(port + 1)); NHello h{}, m{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), 0, export_ref(2), export_ref(3)};
        if (fd < 0 || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC || !wr_full(fd, &m, sizeof(m))) { printf("FAIL: hello\n"); return 1; }
        csr_write(q, RDMA_STAGING_VA, h.staging_va); const uint64_t win0 = csr_read(q, TX_CTL) & 0xff;
        program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), SPAN, 0, h.ctid); program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, DATA, h.ctid);
        const uint64_t w = window_for_gpu(q, DATA + (2 << 20)); char go; if (!w || !rd_full(fd, &go, 1)) return 1;
        auto run = [&](char op, Who who, uint64_t sz, uint64_t pc, uint64_t R, uint64_t win) {
            const uint64_t fs = std::min(sz, SPAN); if (fs) fill(g, fs, base + R); Cmd c{op, fs, base, R}; Res r{}; csr_write(q, TX_CTL, win); if (!wr_full(fd, &c, sizeof(c)) || !rd_full(fd, &go, 1)) return false;
            const auto c0 = cnt(); const double x = send(o, who, src, w, sz, pc, w + DATA, base, R, e, gseen); if (!rd_full(fd, &r, sizeof(r))) return false; const auto c1 = cnt(); base += R;
            const bool b = x < 0 || r.bad || r.timeout; ok &= !b; const double mn = *std::min_element(tick, tick + R) / MHZ, pk = double(std::max<uint64_t>(c1[1] - c0[1], 1));
            if (op == 'L') printf("%s net, %-11s %7lu B, window %2lu: round trip us %s (one way = half), %.0f B a packet; wrong words %lu%s\n", b ? "FAIL" : "ok  ", NAME[who], (unsigned long) sz, (unsigned long) win, lat(R).c_str(), double(sz * R) / pk, (unsigned long) r.bad, x < 0 ? ", NO ECHO" : "");
            else printf("%s net, %-11s stream %lu MiB in %7lu B copies, window %2lu: %.2f ms = %.2f GB/s incl. echo; %.0f B a burst, %.0f B a packet; wrong words %lu%s\n", b ? "FAIL" : "ok  ", NAME[who], (unsigned long) (sz >> 20), (unsigned long) pc, (unsigned long) win,
                        mn / 1e3, sz / mn / 1e3, double(sz * R) / double(std::max<uint64_t>(c1[0] - c0[0], 1)), double(sz * R) / pk, (unsigned long) r.bad, x < 0 ? ", NO ECHO" : "");
            if (b) queue_state(o); return !b;
        };
        bool go_on = run('L', CPU, 4096, 4096, 200, 16);
        if (read && go_on) {                                                       // 4. the peer's memory -> window -> GPU memory
            const uint64_t seed = 1024, rc = csr_read(q, RD_CTL); uint64_t *rf; HIP(hipHostMalloc(&rf, PG, hipHostMallocCoherent)); *rf = 0; std::vector<uint64_t> back(DATA / 8);   // seed: a class whose lines never look like a header (lost_beat/predict.py)
            const std::vector<uint32_t> C{RD_READS, RD_RA_READS, RD_FAILED, RD_SLOT_WAIT}; auto rcnt = [&] { std::vector<uint64_t> v; for (uint32_t c : C) v.push_back(csr_read(q, c)); return v; };
            auto peer_fill = [&](uint64_t win) { Cmd c{'F', SPAN, seed, win}; Res r{}; return wr_full(fd, &c, sizeof(c)) && rd_full(fd, &go, 1) && rd_full(fd, &r, sizeof(r)); };
            auto got = [&](uint64_t size) { const uint64_t sz = std::min(size, SPAN); HIP(hipMemcpy(back.data(), g, sz, hipMemcpyDeviceToHost)); return wrong(back.data(), sz, seed); };
            auto line = [&](const char *what, uint64_t sz, uint64_t R, double mn, double p50, uint64_t b, const std::vector<uint64_t> &a, const std::vector<uint64_t> &z, const char *more) {
                const double n = double(std::max<uint64_t>(z[0] - a[0], 1)); ok &= !b; printf("%s read, %s %8lu B: us min %.2f p50 %.2f = %.2f GB/s at p50; %.0f B a read, %.0f %% from read-ahead, %lu failed, %.0f cycles a read waited for a slot; wrong words %lu%s\n", b ? "FAIL" : "ok  ", what,
                       (unsigned long) sz, mn, p50, sz / p50 / 1e3, double(sz * R) / n, 100. * double(z[1] - a[1]) / n, (unsigned long) (z[2] - a[2]), double(z[3] - a[3]) / n, (unsigned long) b, more); };
            if (lim) {
                program_window(q, 3, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref + DATA), 65536, DATA + (1 << 20), h.ctid); program_window(q, 4, false, t.getCtid(), e, 65536, DATA + (1 << 20) + 65536);
                go_on = peer_fill(32); csr_write(q, RD_CTL, rd_ctl_ra(rc, true, 0, 0)); double p[3] = {0, 0, 0}; const uint64_t off[3] = {DATA + (1 << 20) + 65536, DATA + (1 << 20), 0};
                for (int rep = 0; rep < 3; rep++) for (int k = 0; k < 3; k++) {
                    k_load1<<<1, 1>>>(reinterpret_cast<const volatile uint64_t *>(w + off[k]), g, tick, 2000, 8192); HIP(hipDeviceSynchronize()); std::vector<uint64_t> v(tick, tick + 2000); std::sort(v.begin(), v.end()); p[k] = v[1000] / MHZ; HIP(hipMemcpy(back.data(), g, 16000, hipMemcpyDeviceToHost));
                    uint64_t b = 0; for (uint64_t r = 0; r < 2000; r++) b += back[r] != (k < 2 ? ~0ULL : npat(((r * 4097 % 1048576) * 8) % 8192, seed)); if (b) { printf("FAIL readlim: load kind %d, %lu wrong\n", k, (unsigned long) b); ok = false; }
                    if (k == 2) printf("ok   readlim, one 8 B load: near card answers %.2f us, far card refuses %.2f, far host's memory %.2f  =>  GPU and near card %.2f + network %.2f + far host's memory %.2f\n", p[0], p[1], p[2], p[0], p[1] - p[0], p[2] - p[1]);
                }
                auto cc = [&] { Cmd c{'C', 0, 0, 0}; Res r{}; go_on = go_on && wr_full(fd, &c, sizeof(c)) && rd_full(fd, &go, 1) && rd_full(fd, &r, sizeof(r)); return r; };
                for (uint64_t win : {8, 16, 24, 32, 64}) for (uint64_t dmax : {2, 4, 8, 16, 24, 32}) {
                    if (!go_on || (win != 32 && dmax != 32)) continue;
                    go_on = peer_fill(win); csr_write(q, RD_CTL, rd_ctl_ra(rc, false, unsigned(dmax), 0)); HIP(hipMemset(g, 0, DATA)); HIP(hipDeviceSynchronize()); const Res c0 = cc(); Q[0].at = o.at; const double x = multi(Q, 1, w, src, DATA, 1 << 20, DATA, 5); o.at = Q[0].at; const Res c1 = cc();
                    const uint64_t b = x < 0 ? 1 : got(DATA); ok &= !b; go_on = go_on && x > 0; const double cyc = x * 5 * 250;       // 250 MHz; 5 transfers
                    printf("%s readlim, 64 MiB, %2lu pages ahead, answers' window %2lu: %.2f GB/s; %lu KiB ahead / rate = %.1f us; far side waited %.0f %% of the time for acks, %.0f %% for its memory; wrong words %lu\n", b ? "FAIL" : "ok  ", (unsigned long) dmax, (unsigned long) win, DATA / x / 1e3,
                           (unsigned long) dmax * 4, double(dmax * 4096) / (DATA / x), 100. * double(c1.bad - c0.bad) / cyc, 100. * double(c1.timeout - c0.timeout) / cyc, (unsigned long) b);
                }
                // this side's ack window: every get request is a packet in it, so it bounds the pages asked for per round trip
                for (uint64_t own : {8, 16, 24, 32, 48, 64}) for (uint64_t dmax : {16, 32}) if (go_on) {
                    go_on = peer_fill(32); csr_write(q, TX_CTL, own); csr_write(q, RD_CTL, rd_ctl_ra(rc, false, unsigned(dmax), 0)); HIP(hipMemset(g, 0, DATA)); HIP(hipDeviceSynchronize()); const uint64_t f0 = csr_read(q, TX_WINFULL); Q[0].at = o.at;
                    const double x = multi(Q, 1, w, src, DATA, 1 << 20, DATA, 5); o.at = Q[0].at; const uint64_t f1 = csr_read(q, TX_WINFULL), b = x < 0 ? 1 : got(DATA); ok &= !b; go_on = go_on && x > 0;
                    printf("%s readlim, 64 MiB, the reader's own window %2lu, %2lu pages ahead: %.2f GB/s; its requests waited for the window %.0f %% of the time; wrong words %lu\n", b ? "FAIL" : "ok  ", (unsigned long) own, (unsigned long) dmax, DATA / x / 1e3, 100. * double(f1 - f0) / (x * 5 * 250), (unsigned long) b);
                }
                csr_write(q, TX_CTL, win0);
                for (int i : {3, 4}) release_window(q, i);
            }
            for (uint64_t win : {16, 32}) for (uint64_t dmax : {0, 32, 1000}) {
                if (lim) continue;    // the answering side's ack window; pages read ahead: default, 32, off
                if (!go_on || (win == 16 && dmax)) continue;
                go_on = peer_fill(win); csr_write(q, TX_CTL, win); csr_write(q, RD_CTL, rd_ctl_ra(rc, dmax == 1000, dmax == 1000 ? 0 : unsigned(dmax), 0)); char cfg[96]; snprintf(cfg, sizeof(cfg), ", ack windows %lu (both sides), read-ahead %s", (unsigned long) win, dmax == 1000 ? "off" : dmax ? "32" : "default");
                printf("     --%s\n", cfg + 1);
                for (uint64_t sz : {64ULL, 4096ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL, (unsigned long long) DATA}) for (Who who : {best, CPU}) {
                    if (!go_on || (who == CPU && sz < 1048576)) continue;
                    const uint64_t R = sz >= DATA ? 4 : sz >= 262144 ? 100 : 400; HIP(hipMemset(g, 0, std::min(sz, SPAN))); HIP(hipDeviceSynchronize()); const auto a = rcnt();
                    const double x = send(o, who, w, src, sz, 1 << 20, reinterpret_cast<uint64_t>(rf), base, R, rf, rf); base += R; const auto z = rcnt(); std::vector<uint64_t> v(tick, tick + R); std::sort(v.begin(), v.end());
                    const uint64_t b = x < 0 ? 1 : got(sz); line(who == CPU ? "copy engine (cpu)" : "copy engine (gpu)", sz, R, v[0] / MHZ, v[R / 2] / MHZ, b, a, z, x < 0 ? ", NO FLAG" : ""); if (x < 0) { queue_state(o); go_on = false; }
                }
                if (dmax == 32) continue;
                if (go_on && win == 32) for (int nq : {1, 2, 4}) {                  // several copy queues at once: is it the engine's reads in flight, or the card's?
                    HIP(hipMemset(g, 0, SPAN)); HIP(hipDeviceSynchronize()); const auto a = rcnt(); Q[0].at = o.at; const uint64_t S = dmax ? DATA / 4 : uint64_t(DATA); const double x = multi(Q, nq, w, src, S, 1 << 20, std::min(S, SPAN), 5); o.at = Q[0].at; const auto z = rcnt();
                    const uint64_t b = x < 0 ? 1 : got(S); char m[64]; snprintf(m, sizeof(m), "%d copy queue%s at once", nq, nq > 1 ? "s" : " "); line(m, S, 5, x, std::max(x, 1e-9), b, a, z, x < 0 ? ", NO FLAG" : ""); go_on = x > 0; }
                if (go_on && win == 32 && !dmax) { const auto a = rcnt(); k_load1<<<1, 1>>>(reinterpret_cast<const volatile uint64_t *>(w), g, tick, 2000, SPAN / 8); HIP(hipDeviceSynchronize()); const auto z = rcnt(); HIP(hipMemcpy(back.data(), g, 16000, hipMemcpyDeviceToHost)); uint64_t b = 0;
                    for (uint64_t r = 0; r < 2000; r++) b += back[r] != npat(((r * 4097 % 1048576) * 8) % (SPAN / 8), seed); std::vector<uint64_t> v(tick, tick + 2000); std::sort(v.begin(), v.end()); line("one 8 B load at a time", 8, 2000, v[0] / MHZ, v[1000] / MHZ, b, a, z, ""); }
                for (uint64_t sz : {4096ULL, 65536ULL, 1048576ULL, 16777216ULL}) if (go_on && sz <= SPAN) {
                    const uint64_t R = 5; HIP(hipMemset(g, 0, sz)); HIP(hipDeviceSynchronize()); std::vector<double> v; const auto a = rcnt();
                    for (uint64_t k = 0; k < R; k++) { const auto t0 = clk::now(); k_load<<<int(std::min<uint64_t>(sz / 2048, 2048)), 256>>>(reinterpret_cast<const volatile uint64_t *>(w), g, sz / 8); HIP(hipDeviceSynchronize()); v.push_back(us(t0, clk::now())); }
                    const auto z = rcnt(); std::sort(v.begin(), v.end()); line("GPU loads (incl. launch)", sz, R, v[0], v[R / 2], got(sz), a, z, "");
                }
            }
            csr_write(q, RD_CTL, rc); csr_write(q, TX_CTL, win0); go_on = go_on && ok;
        }
        if (crowd) {                                                              // many threads: writes first (they also check the link), then reads of the same shapes
            const uint64_t rc = csr_read(q, RD_CTL), seed = 1024; uint64_t *rf; HIP(hipHostMalloc(&rf, PG, hipHostMallocCoherent)); *rf = 0; std::vector<uint64_t> back(DATA / 8); csr_write(q, TX_CTL, 32);
            for (int rd : {0, 1}) {
                if (rd && go_on) { Cmd c{'F', SPAN, seed, 32}; Res r{}; go_on = wr_full(fd, &c, sizeof(c)) && rd_full(fd, &go, 1) && rd_full(fd, &r, sizeof(r)); csr_write(q, RD_CTL, rd_ctl_ra(rc, false, 32, 0)); }
                for (uint64_t sz : {256ULL, 4096ULL, 65536ULL}) for (auto [gr, th] : {std::pair<int, int>{1, 1}, {16, 1}, {64, 1}, {256, 1}, {1024, 1}, {1, 16}, {1, 64}, {4, 64}, {16, 64}}) for (uint64_t pk : {28, 32}) {
                    const int group = th > 1; if (!go_on || (pk == 32 && (gr != 1 || th != 64))) continue;
                    const uint64_t n = uint64_t(gr) * uint64_t(th), N = std::min<uint64_t>(4096, SPAN / sz), per = N / n, bytes = N * sz, R = 11; if (n > N) continue; std::vector<double> v, w2; uint64_t bad = 0; bool dead = false; const auto c0 = cnt(); const uint64_t r0 = csr_read(q, RD_READS), a0 = csr_read(q, RD_RA_READS);
                    if (!rd) { fill(g, bytes, base + R); Cmd c{'L', bytes, base, R}; if (!wr_full(fd, &c, sizeof(c)) || !rd_full(fd, &go, 1)) { go_on = false; break; } } else { HIP(hipMemset(g, 0, bytes)); HIP(hipDeviceSynchronize()); }
                    for (uint64_t k = 1; k <= R && !dead; k++) { double sub; const double x = rd ? many(o, gr, th, w, src, sz, per, group, pk, reinterpret_cast<uint64_t>(rf), base + k, rf, sub) : many(o, gr, th, src, w, sz, per, group, pk, w + DATA, base + k, gseen, sub); dead = x < 0; v.push_back(x); w2.push_back(sub); }
                    if (!rd) { Res r{}; if (!rd_full(fd, &r, sizeof(r))) { go_on = false; break; } bad = r.bad; dead |= r.timeout != 0; } else { HIP(hipMemcpy(back.data(), g, bytes, hipMemcpyDeviceToHost)); bad = wrong(back.data(), bytes, seed); }
                    const auto c1 = cnt(); const uint64_t r1 = csr_read(q, RD_READS), a1 = csr_read(q, RD_RA_READS); base += R; std::sort(v.begin(), v.end()); std::sort(w2.begin(), w2.end()); const double x = v[v.size() / 2]; const bool b = dead || bad; ok &= !b; go_on = !dead;
                    printf("%s many %s, %5lu B messages, %4lu threads (%2d x %2d), doorbell per %s: %8.1f us for %lu = %5.2f M messages/s, %5.2f GB/s; handed over after %.1f us; ", b ? "FAIL" : "ok  ", rd ? "read " : "write", (unsigned long) sz, (unsigned long) n, gr, th, group ? "group  " : "message", x, (unsigned long) N, N / x, bytes / x / 1e3, w2[w2.size() / 2]);
                    if (rd) printf("%.0f B a read, %.0f %% from read-ahead", double(bytes * R) / double(std::max<uint64_t>(r1 - r0, 1)), 100. * double(a1 - a0) / double(std::max<uint64_t>(r1 - r0, 1))); else printf("%.0f B a packet", double(bytes * R) / double(std::max<uint64_t>(c1[1] - c0[1], 1)));
                    printf("; wrong words %lu%s%s\n", (unsigned long) bad, pk == 32 ? "; a NOP behind each copy" : "", dead ? ", NO FLAG" : ""); if (dead) queue_state(o);
                }
            }
            csr_write(q, RD_CTL, rc);
        }
        if (!read && !crowd) {
        for (uint64_t win : {16, 32}) for (uint64_t sz : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 8192ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL, 4194304ULL}) if (win == 16 || sz >= 65536) go_on = go_on && run('L', best, sz, 1 << 20, 2100, win);
        for (uint64_t win : {16, 32}) for (uint64_t pc : {4096ULL, 65536ULL, 1048576ULL}) for (int k = 0; k < 3; k++) go_on = go_on && run('S', best, DATA, pc, 1, win);
        for (int k = 0; k < 3; k++) go_on = go_on && run('S', CPU, DATA, 1 << 20, 1, 32);
        }
        csr_write(q, TX_CTL, win0); Cmd z{'Q', 0, 0, 0}; wr_full(fd, &z, sizeof(z)); for (int i : {1, 2}) release_window(q, i); for (int i : {2, 3}) release_export(q, i); ok &= go_on;
    }
out:
    for (size_t i = 1; i < Q.size(); i++) queue_drop(Q[i]);
    queue_drop(o); printf("GPU SDMA %s (%s, submitted by %s)\n", ok ? "PASS" : "FAIL", mode.c_str(), NAME[best]); fflush(stdout); return ok ? 0 : 1;
}
