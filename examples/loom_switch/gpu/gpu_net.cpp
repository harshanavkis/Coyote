// An MI210 over Loom and the network: the GPU's own stores -> window -> U55C -> switch -> U55C -> another server's host memory.
//   gpu_net <peer ip> [port]      (gpu_net_peer runs on the other server)
// Latency: the GPU stores data + flag, the peer's CPU echoes the flag through Loom into this host's memory, the GPU waits for it and takes
// the times itself (one way = half). Stream: 64 MiB, then the flag, until the echo. Then the peer's CPU writes into this GPU's memory.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <cerrno>
#include <fcntl.h>
#include <linux/kfd_ioctl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <hip/hip_runtime.h>
#include <hsa/hsa.h>
#include <hsa/hsa_ext_amd.h>
#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "gpu_net.hpp"
using clk = std::chrono::steady_clock;
static double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
#define HIP(x) do { hipError_t e_ = (x); if (e_ != hipSuccess) { printf("FAIL: %s: %s\n", #x, hipGetErrorString(e_)); exit(1); } } while (0)

__global__ void k_fill(volatile uint64_t *d, uint64_t words, uint64_t s) {          // one 8 B store per work-item
    const uint64_t n = uint64_t(blockDim.x) * gridDim.x;
    for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < words; i += n)
        d[i] = (0x4c4f4f4d00000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL);
}
// A store stays in the GPU's L2 until a release at system scope writes it back: fence after the data, and after the flag.
#define SYS_RELEASE() __builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "")

__global__ void k_ping(volatile uint64_t *d, volatile uint64_t *f, uint64_t *echo, uint64_t *tick, uint64_t words, uint64_t base, uint64_t rounds) {
    for (uint64_t r = 1; r <= rounds; r++) {
        const uint64_t v = base + r; uint64_t a = 0;
        __syncthreads(); if (threadIdx.x == 0) a = wall_clock64(); __syncthreads();
        if (words) { for (uint64_t i = threadIdx.x; i < words; i += blockDim.x) d[i] = (0x4c4f4f4d00000000ULL + v * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); SYS_RELEASE(); }
        __syncthreads();
        if (threadIdx.x == 0) { *f = v; SYS_RELEASE(); uint64_t n = 0; while (__atomic_load_n(echo, __ATOMIC_ACQUIRE) != v && ++n < 20000000ULL) {} tick[r - 1] = wall_clock64() - a; }
        __syncthreads();
    }
}
__global__ void k_flag_sys(volatile uint64_t *f, uint64_t v) { SYS_RELEASE(); if (threadIdx.x == 0) { *f = v; SYS_RELEASE(); } }
static std::vector<hsa_agent_t> gpus() {
    std::vector<hsa_agent_t> v;
    hsa_init();
    hsa_iterate_agents([](hsa_agent_t a, void *p) {
        hsa_device_type_t t; hsa_agent_get_info(a, HSA_AGENT_INFO_DEVICE, &t);
        if (t == HSA_DEVICE_TYPE_GPU) static_cast<std::vector<hsa_agent_t> *>(p)->push_back(a);
        return HSA_STATUS_SUCCESS; }, &v);
    return v;
}
static const char *hs(hsa_status_t s) { const char *m = "?"; hsa_status_string(s, &m); return m; }

// the window as the GPU sees it: Loom's driver exports it as a dma-buf, ROCm maps it for the agent
static volatile uint64_t *window_for_gpu(coyote::cThread &t, hsa_agent_t a, uint64_t len) {
    const int fd = t.exportDmabuf(EXPORT_REGION_UWIN, 0, len);
    size_t sz = 0, msz = 0; const void *meta = nullptr; void *p = nullptr;
    hsa_status_t s = hsa_amd_interop_map_buffer(1, &a, fd, 0, &sz, &p, &msz, &meta);
    if (s == HSA_STATUS_SUCCESS) { printf("ok   window as dma-buf -> GPU through ROCr: %zu bytes at %p\n", sz, p); return static_cast<volatile uint64_t *>(p); }
    // ROCr asks KFD for the buffer's info first, and KFD answers only for amdgpu's own buffers (kernel 6.8, amdgpu_amdkfd_get_
    // dmabuf_info). KFD's import itself takes any dma-buf: import and map it here, at an address range reserved for it.
    uint32_t node = 0, gpu_id = 0; char path[128];
    hsa_agent_get_info(a, hsa_agent_info_t(HSA_AMD_AGENT_INFO_DRIVER_NODE_ID), &node);
    snprintf(path, sizeof(path), "/sys/class/kfd/kfd/topology/nodes/%u/gpu_id", node);
    if (FILE *f = fopen(path, "r")) { if (fscanf(f, "%u", &gpu_id) != 1) gpu_id = 0; fclose(f); }
    static int kfd = ::open("/dev/kfd", O_RDWR | O_CLOEXEC);
    void *va = loom_switch::reserve_va(len);
    kfd_ioctl_import_dmabuf_args im{}; im.va_addr = reinterpret_cast<uint64_t>(va); im.gpu_id = gpu_id; im.dmabuf_fd = uint32_t(fd);
    if (kfd < 0 || ioctl(kfd, AMDKFD_IOC_IMPORT_DMABUF, &im)) { printf("FAIL window -> GPU: KFD import (gpu_id %u): %s\n", gpu_id, strerror(errno)); return nullptr; }
    kfd_ioctl_map_memory_to_gpu_args mp{}; mp.handle = im.handle; mp.device_ids_array_ptr = reinterpret_cast<uint64_t>(&gpu_id); mp.n_devices = 1;
    if (ioctl(kfd, AMDKFD_IOC_MAP_MEMORY_TO_GPU, &mp) || mp.n_success != 1) { printf("FAIL window -> GPU: KFD map: %s, %u of 1\n", strerror(errno), mp.n_success); return nullptr; }
    printf("ok   window as dma-buf -> GPU through KFD (gpu_id %u): %lu bytes at %p\n", gpu_id, (unsigned long) len, va);
    return static_cast<volatile uint64_t *>(va);
}
// GPU memory as a Loom target: exported by ROCm, mapped into the switch's MMU at its GPU address
static bool gpu_target(coyote::cThread &t, void *g, uint64_t len) {
    int fd = -1; uint64_t off = 0;
    hsa_status_t s = hsa_amd_portable_export_dmabuf(g, len, &fd, &off);
    if (s != HSA_STATUS_SUCCESS || off) { printf("FAIL: export of GPU memory: %s, offset %lu\n", hs(s), (unsigned long) off); return false; }
    t.importDmabuf(fd, g);
    printf("ok   GPU memory %p, %lu bytes mapped for Loom\n", g, (unsigned long) len);
    return true;
}

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); if (argc < 2) { printf("usage: gpu_net <peer ip> [port]\n"); return 2; }
    const uint16_t port = argc > 2 ? uint16_t(atoi(argv[2])) : 18900; using namespace loom_switch;
    auto ag = gpus(); HIP(hipSetDevice(0)); bool ok = true;
    coyote::cThread q(0, getpid()), t(0, getpid());
    void *st = q.initRDMA(STAGING, port, argv[1]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    uint64_t *echo = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG})), *gecho = nullptr, *gmem = nullptr, *tick = nullptr; *echo = 0;
    HIP(hipHostRegister(echo, PG, hipHostRegisterDefault)); HIP(hipHostGetDevicePointer(reinterpret_cast<void **>(&gecho), echo, 0));
    HIP(hipMalloc(&gmem, GPUB)); HIP(hipMemset(gmem, 0, GPUB)); HIP(hipDeviceSynchronize()); if (!gpu_target(t, gmem, GPUB)) return 1;
    HIP(hipHostMalloc(&tick, 1 << 16, hipHostMallocCoherent));
    program_export(q, 2, t.getCtid(), echo, PG); program_export(q, 3, t.getCtid(), gmem, GPUB);
    const int fd = tcp(argv[1], uint16_t(port + 1)); NHello h{}, m{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), 0, export_ref(2), export_ref(3)};
    if (fd < 0 || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC || !wr_full(fd, &m, sizeof(m))) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), DATA, 0, h.ctid); program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, DATA, h.ctid);
    // TXWIN=n: the switch's ack window in packets (TX_CTL; 16 after programming; rdma_flow stops at 32 per QP). Stays until it is set again
    if (const char *e = getenv("TXWIN")) csr_write(q, TX_CTL, strtoull(e, nullptr, 0) & 0xff);
    printf("ack window %lu packets\n", (unsigned long) (csr_read(q, TX_CTL) & 0xff));
    volatile uint64_t *w = window_for_gpu(q, ag.at(0), DATA + (2 << 20)); char go; if (!w || !rd_full(fd, &go, 1)) return 1;
    uint64_t base = 1000; const uint64_t R = 2100; const double MHZ = 25;    // wall_clock64 on gfx90a (measured against the CPU below)
    const uint64_t SL = argc > 3 ? strtoull(argv[3], nullptr, 0) : DATA;
    auto ask = [&](Cmd c) { wr_full(fd, &c, sizeof(c)); return rd_full(fd, &go, 1); };
    for (uint64_t sz : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL}) {
        Res r{}; if (!ask({'L', sz, base, R})) return 1;
        const auto a = clk::now(); memset(tick, 0, 1 << 16); k_ping<<<1, 256>>>(w, w + DATA / 8, gecho, tick, sz / 8, base, R);
        for (double next = 1e6; hipStreamQuery(nullptr) != hipSuccess;) if (us(a, clk::now()) > next) {       // a stall: what has the switch seen so far?
            uint64_t n = 0; while (n < R && tick[n]) n++;
            printf("     stalled at %.1f s: GPU rounds done %lu, echo here %lu (first expected %lu), bursts %lu, stores %lu, rdma packets %lu, tx acks %lu, rx fwd %lu, rx drop %lu\n", next / 1e6, (unsigned long) n, (unsigned long) *static_cast<volatile uint64_t *>(echo), (unsigned long) base + 1,
                   (unsigned long) csr_read(q, ING_BURSTS), (unsigned long) csr_read(q, ING_STORES), (unsigned long) csr_read(q, ING_PKT_RDMA), (unsigned long) csr_read(q, TX_ACKS), (unsigned long) csr_read(q, RX_FWD), (unsigned long) csr_read(q, RX_DROP)); next += 1e6; if (next > 2e7) { printf("GPU NET FAIL (stall)\n"); _exit(1); } } const double tot = us(a, clk::now());
        rd_full(fd, &r, sizeof(r)); base += R; std::vector<double> v; double sum = 0; for (uint64_t i = 0; i < R; i++) sum += tick[i];
        for (uint64_t i = 100; i < R; i++) v.push_back(tick[i] / MHZ / 2); std::sort(v.begin(), v.end());
        const bool b = r.bad || r.timeout; ok &= !b;
        printf("%s GPU -> network -> peer memory %6lu B one-way us: p0 %.2f p50 %.2f p99 %.2f max %.1f; wrong words %lu%s (clock check: GPU %.0f us, CPU %.0f us)\n", b ? "FAIL" : "ok  ", (unsigned long) sz,
               v[0], v[v.size() / 2], v[v.size() * 99 / 100], v.back(), (unsigned long) r.bad, r.timeout ? " TIMEOUT" : "", sum / MHZ, tot);
        if (r.timeout) break;
    }
    auto cnt = [&](const char *w_, double at) {       // where a stream stands: what the GPU has written, what the switch has sent and got acked
        printf("     %s at %.0f ms: bursts %lu, rdma packets %lu, stores %lu, tx acks %lu, window-full cycles %lu, sq_wr wait %lu, echo %lu\n", w_, at / 1e3, (unsigned long) csr_read(q, ING_BURSTS), (unsigned long) csr_read(q, ING_PKT_RDMA),
               (unsigned long) csr_read(q, ING_STORES), (unsigned long) csr_read(q, TX_ACKS), (unsigned long) csr_read(q, TX_WINFULL), (unsigned long) csr_read(q, TX_REQWAIT), (unsigned long) *static_cast<volatile uint64_t *>(echo)); };
    for (int k = 0; k < 8 && ok; k++) {
        Res r{}; if (!ask({'S', SL, base, 1})) return 1; const uint64_t v = base + 1; cnt("before", 0);
        const auto a = clk::now(); k_fill<<<4096, 256>>>(w, SL / 8, v); k_flag_sys<<<1, 64>>>(w + DATA / 8, v); double next = 5e5;
        while (*static_cast<volatile uint64_t *>(echo) != v && us(a, clk::now()) < 8e6) if (us(a, clk::now()) > next) { cnt("waiting", next); printf("     GPU queue: %s\n", hipStreamQuery(nullptr) == hipSuccess ? "kernels done" : "kernels still running"); next *= 2; }
        const double x = us(a, clk::now()); HIP(hipDeviceSynchronize()); const double y = us(a, clk::now()); rd_full(fd, &r, sizeof(r)); base++; const bool b = r.bad || r.timeout; ok &= !b; cnt("after", y);
        printf("%s GPU stream %lu MiB -> peer memory: %.2f ms, %.2f GB/s incl. echo (kernels done at %.2f ms); wrong words %lu%s\n", b ? "FAIL" : "ok  ", (unsigned long) (SL >> 20), x / 1e3, SL / x / 1e3, y / 1e3, (unsigned long) r.bad, r.timeout ? " TIMEOUT" : "");
    }
    for (uint64_t sz : {4096ULL, 1048576ULL}) for (int k = 0; k < 3 && ok; k++) {
        Res r{}; base++; if (!ask({'G', sz, base, 1})) return 1; const auto a = clk::now();
        while (*static_cast<volatile uint64_t *>(echo) != base && us(a, clk::now()) < 8e6) {} const bool to = *static_cast<volatile uint64_t *>(echo) != base; usleep(2000); rd_full(fd, &r, sizeof(r));
        std::vector<uint64_t> bk(sz / 8); HIP(hipMemcpy(bk.data(), gmem, sz, hipMemcpyDeviceToHost)); uint64_t bad = 0; for (uint64_t i = 0; i < sz / 8; i++) bad += bk[i] != npat(i, base);
        ok &= !bad && !to; printf("%s peer CPU -> network -> GPU memory %lu B: wrong words %lu%s\n", bad || to ? "FAIL" : "ok  ", (unsigned long) sz, (unsigned long) bad, to ? " TIMEOUT" : "");
    }
    Cmd e{'Q', 0, 0, 0}; wr_full(fd, &e, sizeof(e)); for (int i : {1, 2}) release_window(q, i); for (int i : {2, 3}) release_export(q, i);
    printf("GPU NET %s\n", ok ? "PASS" : "FAIL"); return ok ? 0 : 1;
}
