// An AMD GPU and Loom's window on one server, one U55C, windows routed locally (no network):
//   rocm      the GPU works at all: a kernel fills GPU memory, the CPU checks it
//   cpu2gpu   CPU stores -> window -> U55C -> GPU memory (the GPU buffer is the window's target)
//   gpu2host  a GPU kernel's stores -> window -> U55C -> host memory   (the GPU itself drives Loom)
//   gpu2gpu   a kernel on GPU 0 -> window -> U55C -> memory of GPU 1
//   register  which ways of giving the GPU the window work (dma-buf import, lock of the mapping, hipHostRegister IoMemory)
// Every word is checked. One mode per run: a GPU fault ends the process.     gpu_loom <mode> [bytes, default 1 MiB]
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

using clk = std::chrono::steady_clock;
static double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
static uint64_t pat(uint64_t i, uint64_t s) { return (0x4c4f4f4d00000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL); }
#define HIP(x) do { hipError_t e_ = (x); if (e_ != hipSuccess) { printf("FAIL: %s: %s\n", #x, hipGetErrorString(e_)); exit(1); } } while (0)

__global__ void k_fill(volatile uint64_t *d, uint64_t words, uint64_t s) {          // one 8 B store per work-item
    const uint64_t n = uint64_t(blockDim.x) * gridDim.x;
    for (uint64_t i = uint64_t(blockIdx.x) * blockDim.x + threadIdx.x; i < words; i += n)
        d[i] = (0x4c4f4f4d00000000ULL + s * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL);
}
__global__ void k_flag(volatile uint64_t *f, uint64_t v) { if (threadIdx.x == 0 && blockIdx.x == 0) *f = v; }

// A store stays in the GPU's L2 until a release at system scope writes it back: fence after the data, and after the flag.
#define SYS_RELEASE() __builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "")
// latency: one group waits for go == r (coherent host memory), stores words + flag, r = 1..rounds
__global__ void k_serve(uint64_t *go, volatile uint64_t *d, volatile uint64_t *f, uint64_t words, uint64_t rounds) {
    for (uint64_t r = 1; r <= rounds; r++) {
        if (threadIdx.x == 0) while (__atomic_load_n(go, __ATOMIC_ACQUIRE) < r) {}
        __syncthreads();
        for (uint64_t i = threadIdx.x; i < words; i += blockDim.x) d[i] = (0x4c4f4f4d00000000ULL + r * 0x1000000000ULL) ^ (i * 0x9E3779B97F4A7C15ULL);
        SYS_RELEASE();
        __syncthreads();
        if (threadIdx.x == 0) { *f = r; SYS_RELEASE(); }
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
static uint64_t check(const uint64_t *d, uint64_t words, uint64_t s) {
    uint64_t bad = 0, first = 0;
    for (uint64_t i = 0; i < words; i++) if (d[i] != pat(i, s)) { if (!bad) first = i; bad++; }
    if (bad) printf("     first wrong word %lu: %016lx, expected %016lx\n", (unsigned long) first, (unsigned long) d[first], (unsigned long) pat(first, s));
    return bad;
}

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    const std::string mode = argc > 1 ? argv[1] : "";
    const uint64_t len = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1ULL << 20, words = len / 8, PAGE = 4096;
    if (mode.empty() || len % PAGE || len > (8ULL << 20)) { printf("usage: gpu_loom rocm|cpu2gpu|gpu2host|gpu2gpu|register|perf [bytes, 4 KiB..8 MiB]\n"); return 2; }
    int n = 0; HIP(hipGetDeviceCount(&n)); auto ag = gpus();
    printf("%s: %d GPU(s), %lu bytes\n", mode.c_str(), n, (unsigned long) len);
    HIP(hipSetDevice(0));
    std::vector<uint64_t> back(words, 0);
    uint64_t bad = 0; bool ok = true;
    const int B = 256, G = int(std::min<uint64_t>(words / B, 256));

    if (mode == "rocm") {
        uint64_t *g; HIP(hipMalloc(&g, len)); k_fill<<<G, B>>>(g, words, 1); HIP(hipDeviceSynchronize());
        HIP(hipMemcpy(back.data(), g, len, hipMemcpyDeviceToHost)); bad = check(back.data(), words, 1);
        printf("GPU LOOM %s (rocm, wrong words %lu)\n", bad ? "FAIL" : "PASS", (unsigned long) bad); return bad != 0;
    }
    coyote::cThread t(0, getpid());
    using namespace loom_switch;
    const uint32_t pid = t.getCtid();
    const uint64_t ulen = (len + PAGE + 0x1fffff) & ~0x1fffffULL;                  // data, then the flag's page
    volatile uint64_t *flag = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PAGE}));
    *flag = 0;
    void *uw = t.mapUwin(ulen);
    uint64_t *dst = nullptr;

    if (mode == "register") {
        window_for_gpu(t, ag.at(0), ulen);
        void *p = nullptr; hsa_status_t s = hsa_amd_memory_lock(uw, ulen, &ag.at(0), 1, &p);
        printf("%s lock of the CPU mapping: %s\n", s == HSA_STATUS_SUCCESS ? "ok  " : "no  ", hs(s)); if (s == HSA_STATUS_SUCCESS) hsa_amd_memory_unlock(uw);
        hipError_t e = hipHostRegister(uw, ulen, hipHostRegisterIoMemory);
        printf("%s hipHostRegister IoMemory: %s\n", e == hipSuccess ? "ok  " : "no  ", hipGetErrorString(e)); if (e == hipSuccess) hipHostUnregister(uw);
        printf("GPU LOOM DONE (register)\n"); return 0;
    }
    if (mode == "perf") {                                                           // GPU 0 -> window -> host memory, against no Loom at all
        uint64_t *go, *direct; HIP(hipHostMalloc(&go, PAGE, hipHostMallocCoherent)); HIP(hipHostMalloc(&direct, 2 << 20, hipHostMallocCoherent));
        const uint64_t big = 256ULL << 20, wl = big + (2 << 20);
        t.unmapUwin(); t.mapUwin(wl);
        dst = nullptr; uint64_t *h = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, big}));
        memset(h, 0, big);
        program_window(t, 1, false, pid, h, big, 0); program_window(t, 2, false, pid, const_cast<uint64_t *>(flag), PAGE, big);
        volatile uint64_t *w = window_for_gpu(t, ag.at(0), wl);
        if (!w) return 1;
        const uint64_t rounds = 1000;
        for (int loom = 0; loom < 2; loom++) for (uint64_t sz : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL, 1048576ULL}) {
            volatile uint64_t *d = loom ? w : direct, *f = loom ? w + big / 8 : direct + (1 << 20) / 8 + 8, *seen = loom ? flag : f;
            if (!loom && sz == 1048576) f = seen = direct + (1 << 20) / 8 + 8;
            *go = 0; *const_cast<uint64_t *>(seen) = 0; _mm_mfence();
            k_serve<<<1, 256>>>(go, d, f, sz / 8, rounds);
            usleep(30000);
            std::vector<double> v;
            for (uint64_t r = 1; r <= rounds; r++) {
                const auto a = clk::now(); __atomic_store_n(go, r, __ATOMIC_RELEASE);
                while (*seen < r && us(a, clk::now()) < 1e6) {}
                v.push_back(us(a, clk::now())); usleep(20);
            }
            HIP(hipDeviceSynchronize());
            bad = check(loom ? h : direct, sz / 8, rounds); std::sort(v.begin() + 100, v.end());
            const size_t m = v.size() - 100; const bool to = v.back() > 9e5; ok &= !bad && !to;
            printf("%s %-7s %7lu B: go -> flag seen by the CPU, us: min %.2f p50 %.2f p99 %.2f%s, wrong words %lu\n", bad || to ? "FAIL" : "ok  ", loom ? "Loom" : "no Loom",
                   (unsigned long) sz, v[100], v[100 + m / 2], v[100 + m * 99 / 100], to ? " TIMEOUT" : "", (unsigned long) bad);
        }
        for (uint64_t r = 1; r <= 6; r++) {                                         // bandwidth: 256 MiB once over (more than L2 holds)
            *const_cast<uint64_t *>(flag) = 0; const IngressCounters c0 = IngressCounters::read(t);
            const auto a = clk::now(); k_fill<<<4096, 256>>>(w, big / 8, r + 2000); k_flag_sys<<<1, 64>>>(w + big / 8, r);
            while (*flag != r && us(a, clk::now()) < 2e7) _mm_pause();
            const double x = us(a, clk::now()); HIP(hipDeviceSynchronize()); bad = check(h, big / 8, r + 2000); ok &= !bad && *flag == r;
            const IngressCounters c1 = IngressCounters::read(t);
            printf("%s Loom stream 256 MiB: %.1f ms, %.2f GB/s, wrong words %lu, bursts %lu (%.0f B each)\n", bad || *flag != r ? "FAIL" : "ok  ", x / 1e3, big / x / 1e3,
                   (unsigned long) bad, (unsigned long) (c1.v[0] - c0.v[0]), double(big) / double(c1.v[0] - c0.v[0]));
        }
        printf("GPU LOOM %s (perf)\n", ok ? "PASS" : "FAIL"); return ok ? 0 : 1;
    }
    const int tgt = mode == "cpu2gpu" ? 0 : 1;                                      // which GPU's memory receives
    if (mode == "gpu2host") { dst = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, len})); memset(dst, 0, len); }
    else {
        if (tgt >= n) { printf("FAIL: no GPU %d\n", tgt); return 1; }
        HIP(hipSetDevice(tgt)); HIP(hipMalloc(&dst, len)); HIP(hipMemset(dst, 0, len)); HIP(hipDeviceSynchronize());
        if (!gpu_target(t, dst, len)) return 1;
        HIP(hipSetDevice(0));
    }
    program_window(t, 1, false, pid, dst, len, 0);
    program_window(t, 2, false, pid, const_cast<uint64_t *>(flag), PAGE, len);
    volatile uint64_t *gw = nullptr;
    if (mode != "cpu2gpu" && !(gw = window_for_gpu(t, ag.at(0), ulen))) { printf("GPU LOOM FAIL (%s: the GPU cannot map the window)\n", mode.c_str()); return 1; }
    std::vector<uint64_t> src(words);

    for (uint64_t r = 1; r <= 5; r++) {
        const IngressCounters c0 = IngressCounters::read(t);
        for (uint64_t i = 0; i < words; i++) src[i] = pat(i, r);
        const auto a = clk::now();
        if (mode == "cpu2gpu") { t.uwinWrite(0, src.data(), len); t.uwinWrite(len, &r, 8); }
        else { k_fill<<<G, B>>>(gw, words, r); k_flag_sys<<<1, 64>>>(gw + words, r); }
        while (*flag != r && us(a, clk::now()) < 2e6) _mm_pause();
        const double d = us(a, clk::now());
        if (mode != "cpu2gpu") HIP(hipDeviceSynchronize());
        usleep(2000);
        if (mode == "gpu2host") bad = check(dst, words, r);
        else { HIP(hipSetDevice(tgt)); HIP(hipMemcpy(back.data(), dst, len, hipMemcpyDeviceToHost)); HIP(hipSetDevice(0)); bad = check(back.data(), words, r); }
        const IngressCounters c1 = IngressCounters::read(t);
        const bool f = *flag == r; ok &= f && !bad;
        printf("%s round %lu: flag %s after %.1f us (%.2f GB/s with launch), wrong words %lu of %lu; bursts %lu, 8 B stores %lu\n", f && !bad ? "ok  " : "FAIL",
               (unsigned long) r, f ? "seen" : "NOT SEEN", d, len / d / 1e3, (unsigned long) bad, (unsigned long) words,
               (unsigned long) (c1.v[0] - c0.v[0]), (unsigned long) (c1.v[4] - c0.v[4]));
    }
    release_window(t, 1); release_window(t, 2);
    printf("GPU LOOM %s (%s, %lu bytes)\n", ok ? "PASS" : "FAIL", mode.c_str(), (unsigned long) len);
    return ok ? 0 : 1;
}
