// GPU <-> GPU ping-pong through Loom and the network: both sides are kernels. Each GPU stores data + flag into its card's window; the data lands in
// the other GPU's memory, the flag in host memory the other GPU polls.    gpu_pp <card id> <gpu> <server | client ip> <port>
// setip: gpu_pp setip <card id> <ip hex> <mac hex>   (two cards in one host load with one address; the driver's ioctl gives each its own)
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


__global__ void k_pp(volatile uint64_t *d, volatile uint64_t *f, uint64_t *in, uint64_t *tick, uint64_t words, uint64_t base, uint64_t rounds, int first, uint64_t side) {
    bool dead = false;
    for (uint64_t r = 1; r <= rounds; r++) {
        const uint64_t v = base + r; uint64_t a = 0, n = 0;
        __syncthreads(); if (threadIdx.x == 0) { a = wall_clock64(); if (!first && !dead) while (__atomic_load_n(in, __ATOMIC_ACQUIRE) != v) if (++n > 40000000ULL) { dead = true; break; } } __syncthreads();
        if (words) { for (uint64_t i = threadIdx.x; i < words; i += blockDim.x) d[i] = (0x4c4f4f4d00000000ULL + (v + side) * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); SYS_RELEASE(); }
        __syncthreads();
        if (threadIdx.x == 0) { *f = v; SYS_RELEASE(); if (first && !dead) while (__atomic_load_n(in, __ATOMIC_ACQUIRE) != v) if (++n > 40000000ULL) { dead = true; break; } tick[r - 1] = dead ? 0 : wall_clock64() - a; }
        __syncthreads();
    }
}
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
    setvbuf(stdout, nullptr, _IOLBF, 0); if (argc < 5) { printf("usage: gpu_pp <card> <gpu> <server|peer ip> <port> | setip <card> <ip> <mac>\n"); return 2; }
    if (std::string(argv[1]) == "setip") {
        const int fd = ::open(("/dev/loom_fpga_" + std::string(argv[2]) + "_v0").c_str(), O_RDWR); unsigned long v[8] = {strtoul(argv[3], nullptr, 16)}, m[8] = {strtoul(argv[4], nullptr, 16)}, g[8] = {}, h[8] = {};
        const bool ok = fd >= 0 && !ioctl(fd, IOCTL_SET_IP_ADDRESS, v) && !ioctl(fd, IOCTL_SET_MAC_ADDRESS, m) && !ioctl(fd, IOCTL_GET_IP_ADDRESS, g) && !ioctl(fd, IOCTL_GET_MAC_ADDRESS, h) && g[0] == v[0] && h[0] == m[0];
        printf("%s card %s: ip %08lx mac %012lx\n", ok ? "SETIP OK" : "SETIP FAILED", argv[2], g[0], h[0]); return !ok;
    }
    const std::string ca = argv[1]; const size_t co = ca.find(':'); const std::string pre = co == std::string::npos ? "loom_fpga" : ca.substr(0, co);   // <device prefix>:<id>: the card of a driver of its own (driver INST)
    const uint32_t card = uint32_t(atoi(ca.c_str() + (co == std::string::npos ? 0 : co + 1))); const int gpu = atoi(argv[2]); const bool srv = std::string(argv[3]) == "server"; const uint16_t port = uint16_t(atoi(argv[4])); using namespace loom_switch;
    auto ag = gpus(); HIP(hipSetDevice(gpu)); bool ok = true;
    coyote::cThread q(0, getpid(), card, nullptr, pre), t(0, getpid(), card, nullptr, pre); void *st = srv ? q.initRDMA(STAGING, port) : q.initRDMA(STAGING, port, argv[3]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    if (const char *e = getenv("TXWIN")) csr_write(q, TX_CTL, strtoull(e, nullptr, 0) & 0xff);      // the ack window in packets (gpu_net.cpp)
    printf("ack window %lu packets\n", (unsigned long) (csr_read(q, TX_CTL) & 0xff));
    uint64_t *in = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG})), *gin = nullptr, *gmem = nullptr, *tick = nullptr; *in = 0;
    HIP(hipHostRegister(in, PG, hipHostRegisterDefault)); HIP(hipHostGetDevicePointer(reinterpret_cast<void **>(&gin), in, 0));
    HIP(hipMalloc(&gmem, GPUB)); HIP(hipMemset(gmem, 0, GPUB)); HIP(hipDeviceSynchronize()); if (!gpu_target(t, gmem, GPUB)) return 1;
    HIP(hipHostMalloc(&tick, 1 << 16, hipHostMallocCoherent)); program_export(q, 1, t.getCtid(), gmem, GPUB); program_export(q, 2, t.getCtid(), in, PG);
    const int fd = tcp(srv ? "" : argv[3], uint16_t(port + 1)); NHello h{}, m{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), export_ref(2), 0};
    if (fd < 0 || !wr_full(fd, &m, sizeof(m)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va); program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), GPUB, 0, h.ctid); program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, GPUB, h.ctid);
    volatile uint64_t *w = window_for_gpu(q, ag.at(gpu), GPUB + (2 << 20)); if (!w) return 1; char go = 1; uint64_t base = 1000; const uint64_t R = 2100; const double MHZ = 25;
    for (uint64_t sz : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL, 262144ULL, 1048576ULL}) {
        wr_full(fd, &go, 1); if (!rd_full(fd, &go, 1)) break; memset(tick, 0, 1 << 16); const auto a = clk::now();
        k_pp<<<1, 256>>>(w, w + GPUB / 8, gin, tick, sz / 8, base, R, !srv, srv ? 7 : 0); HIP(hipDeviceSynchronize()); const double tot = us(a, clk::now()); usleep(2000); wr_full(fd, &go, 1); if (!rd_full(fd, &go, 1)) break;
        std::vector<uint64_t> bk(std::max<uint64_t>(sz / 8, 1)); if (sz) HIP(hipMemcpy(bk.data(), gmem, sz, hipMemcpyDeviceToHost)); uint64_t bad = 0, dead = 0; for (uint64_t i = 0; i < sz / 8; i++) bad += bk[i] != npat(i, base + R + (srv ? 0 : 7));
        std::vector<double> v; double sum = 0; for (uint64_t i = 0; i < R; i++) { dead += !tick[i]; sum += tick[i]; if (i >= 100) v.push_back(tick[i] / MHZ / 2); } std::sort(v.begin(), v.end()); base += R; const bool b = bad || dead; ok &= !b;
        if (!srv) printf("%s GPU <-> GPU %6lu B one-way us: p0 %.2f p50 %.2f p99 %.2f max %.1f; wrong words here %lu%s (clock check: GPU %.0f us, CPU %.0f us)\n", b ? "FAIL" : "ok  ", (unsigned long) sz, v[0], v[v.size() / 2], v[v.size() * 99 / 100], v.back(), (unsigned long) bad, dead ? ", ROUNDS LOST" : "", sum / MHZ, tot);
        else printf("%s server side %6lu B: wrong words here %lu%s\n", b ? "FAIL" : "ok  ", (unsigned long) sz, (unsigned long) bad, dead ? ", ROUNDS LOST" : "");
        if (b) break;
    }
    for (int i : {1, 2}) { release_window(q, i); release_export(q, i); } ::close(fd); HIP(hipHostUnregister(in)); q.connSync(!srv); printf("GPU PP %s (%s)\n", ok ? "PASS" : "FAIL", srv ? "server" : "client"); return ok ? 0 : 1;
}
