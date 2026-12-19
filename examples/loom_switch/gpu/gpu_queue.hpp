// A GPU's own copy queue and Loom's window as that GPU sees it: shared by gpu_sdma and gpu_allreduce.
// The queue comes from KFD's ioctls directly (kernel 6.8, as the window's mapping). Packets and order of steps as AMD's rocSHMEM src/sdma (MIT).
#pragma once
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <fcntl.h>
#include <immintrin.h>
#include <linux/kfd_ioctl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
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
#define SYS_RELEASE() __builtin_amdgcn_fence(__ATOMIC_SEQ_CST, "")
constexpr uint64_t RING = 1ULL << 20, DBPAGE = 8192;                                // the ring; a process's doorbells of one GPU (1024 of 8 B)
constexpr double MHZ = 25;                                                         // wall_clock64 on gfx90a (measured in gpu_net)

// ---------------------------------------------------------------- the queue, usable from the CPU and from a kernel
struct Sq { volatile uint32_t *ring; volatile uint64_t *wptr, *rptr, *db, *req; };  // req: "please ring this" to the CPU (gpu+cpubell)
__host__ __device__ static inline uint64_t put(const Sq &q, uint64_t at, const uint32_t *p, uint32_t n) {      // n dwords at byte index at; a packet never wraps
    uint64_t o = at % RING; uint32_t *const ring = const_cast<uint32_t *>(q.ring);          // plain stores: a volatile one makes the GPU wait for each (~0.7 us); the fence after the packets waits once
    if (o + 4 * n > RING) { for (uint64_t i = o / 4; i < RING / 4; i++) ring[i] = 0; at += RING - o; o = 0; }  // 0 = NOP
    for (uint32_t i = 0; i < n; i++) ring[o / 4 + i] = p[i];
    return at + 4 * n;
}
__host__ __device__ static inline uint64_t put_copies(const Sq &q, uint64_t at, uint64_t src, uint64_t dst, uint64_t size, uint64_t piece, uint64_t span) {
    for (uint64_t o = 0; o < size; o += piece) {
        const uint64_t s = src + o % span, d = dst + o % span, n = size - o < piece ? size - o : piece;
        const uint32_t p[7] = {1, uint32_t(n - 1), 0, uint32_t(s), uint32_t(s >> 32), uint32_t(d), uint32_t(d >> 32)};       // COPY_LINEAR
        at = put(q, at, p, 7);
    }
    return at;
}
__host__ __device__ static inline uint64_t put_flag(const Sq &q, uint64_t at, uint64_t a, uint32_t v) {          // FENCE: v (4 B) to a after the copies
    const uint32_t p[4] = {5, uint32_t(a), uint32_t(a >> 32), v}; return put(q, at, p, 4);
}
struct Kfd { int fd = -1; uint32_t gpu_id = 0; uint8_t *db = nullptr; } K;
static bool kfd_open(hsa_agent_t a) {
    uint32_t node = 0; char path[128]; hsa_agent_get_info(a, hsa_agent_info_t(HSA_AMD_AGENT_INFO_DRIVER_NODE_ID), &node);
    snprintf(path, sizeof(path), "/sys/class/kfd/kfd/topology/nodes/%u/gpu_id", node);
    if (FILE *f = fopen(path, "r")) { if (fscanf(f, "%u", &K.gpu_id) != 1) K.gpu_id = 0; fclose(f); }
    K.fd = ::open("/dev/kfd", O_RDWR | O_CLOEXEC); if (K.fd < 0 || !K.gpu_id) { printf("FAIL: /dev/kfd: %s, gpu_id %u\n", strerror(errno), K.gpu_id); return false; }
    return true;
}
static bool kfd_map(uint64_t handle) {
    kfd_ioctl_map_memory_to_gpu_args mp{}; mp.handle = handle; mp.device_ids_array_ptr = reinterpret_cast<uint64_t>(&K.gpu_id); mp.n_devices = 1;
    if (ioctl(K.fd, AMDKFD_IOC_MAP_MEMORY_TO_GPU, &mp) || mp.n_success != 1) { printf("FAIL: KFD map to GPU: %s\n", strerror(errno)); return false; }
    return true;
}
struct Queue { Sq q{}; uint32_t id = 0; uint64_t at = 0; void *mem = nullptr; };
static bool queue_make(Queue &o) {      // ring and pointers in coherent host memory; the doorbell page mapped for the CPU and for the GPU
    HIP(hipHostMalloc(&o.mem, RING + 4096, hipHostMallocCoherent)); memset(o.mem, 0, RING + 4096); uint8_t *m = static_cast<uint8_t *>(o.mem), *p = m + RING;
    kfd_ioctl_create_queue_args c{}; c.ring_base_address = reinterpret_cast<uint64_t>(m); c.write_pointer_address = reinterpret_cast<uint64_t>(p); c.read_pointer_address = reinterpret_cast<uint64_t>(p + 64);
    c.ring_size = uint32_t(RING); c.gpu_id = K.gpu_id; c.queue_type = getenv("LOOM_SDMA_QTYPE") ? uint32_t(atoi(getenv("LOOM_SDMA_QTYPE"))) : KFD_IOC_QUEUE_TYPE_SDMA;      /* LOOM_SDMA_QTYPE=3: KFD's SDMA_XGMI engines (2026-12-19 test) */ c.queue_percentage = 100; c.queue_priority = 7;
    if (ioctl(K.fd, AMDKFD_IOC_CREATE_QUEUE, &c)) { printf("FAIL: KFD create SDMA queue: %s\n", strerror(errno)); return false; }
    o.id = c.queue_id; o.at = 0;
    if (!K.db) {
        uint8_t *va = static_cast<uint8_t *>(loom_switch::reserve_va(DBPAGE));
        kfd_ioctl_alloc_memory_of_gpu_args al{}; al.va_addr = reinterpret_cast<uint64_t>(va); al.size = DBPAGE; al.gpu_id = K.gpu_id;
        al.flags = uint32_t(KFD_IOC_ALLOC_MEM_FLAGS_DOORBELL) | uint32_t(KFD_IOC_ALLOC_MEM_FLAGS_WRITABLE) | uint32_t(KFD_IOC_ALLOC_MEM_FLAGS_COHERENT);
        if (ioctl(K.fd, AMDKFD_IOC_ALLOC_MEMORY_OF_GPU, &al)) { printf("FAIL: KFD doorbell page: %s\n", strerror(errno)); return false; }
        if (mmap(va, DBPAGE, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED, K.fd, off_t(c.doorbell_offset & ~(DBPAGE - 1))) != va) { printf("FAIL: mmap of the doorbells: %s\n", strerror(errno)); return false; }
        if (!kfd_map(al.handle)) return false;
        K.db = va;
    }
    o.q = {reinterpret_cast<volatile uint32_t *>(m), reinterpret_cast<volatile uint64_t *>(p), reinterpret_cast<volatile uint64_t *>(p + 64),
           reinterpret_cast<volatile uint64_t *>(K.db + (c.doorbell_offset & (DBPAGE - 1))), reinterpret_cast<volatile uint64_t *>(p + 128)};
    printf("ok   SDMA queue %u, doorbell slot %lu\n", o.id, (unsigned long) ((c.doorbell_offset & (DBPAGE - 1)) / 8)); return true;
}
static void queue_drop(Queue &o) { kfd_ioctl_destroy_queue_args d{}; d.queue_id = o.id; if (ioctl(K.fd, AMDKFD_IOC_DESTROY_QUEUE, &d)) printf("     destroy queue %u: %s\n", o.id, strerror(errno)); else (void) hipHostFree(o.mem); }
static void queue_state(const Queue &o) { printf("     queue %u: written %lu, read by the engine %lu, our index %lu\n", o.id, (unsigned long) *o.q.wptr, (unsigned long) *o.q.rptr, (unsigned long) o.at); }

static hsa_agent_t the_gpu(int n) {
    std::vector<hsa_agent_t> g; hsa_init();
    hsa_iterate_agents([](hsa_agent_t a, void *p) { hsa_device_type_t t; hsa_agent_get_info(a, HSA_AGENT_INFO_DEVICE, &t);
        if (t == HSA_DEVICE_TYPE_GPU) static_cast<std::vector<hsa_agent_t> *>(p)->push_back(a); return HSA_STATUS_SUCCESS; }, &g);
    return g.at(size_t(n));
}
static uint64_t window_for_gpu(coyote::cThread &t, uint64_t len) {                 // as gpu_net: KFD imports the driver's dma-buf of the window
    const int fd = t.exportDmabuf(EXPORT_REGION_UWIN, 0, len); void *va = loom_switch::reserve_va(len);
    kfd_ioctl_import_dmabuf_args im{}; im.va_addr = reinterpret_cast<uint64_t>(va); im.gpu_id = K.gpu_id; im.dmabuf_fd = uint32_t(fd);
    if (ioctl(K.fd, AMDKFD_IOC_IMPORT_DMABUF, &im)) { printf("FAIL: KFD import of the window: %s\n", strerror(errno)); return 0; }
    if (!kfd_map(im.handle)) return 0;
    printf("ok   window mapped for the GPU and its copy engines: %lu bytes at %p\n", (unsigned long) len, va); return reinterpret_cast<uint64_t>(va);
}
static uint64_t dmabuf_for_gpu(int fd, uint64_t len, const char *what) {           // any dma-buf (e.g. a card's register page, gpu_rdma) mapped for this GPU through KFD
    void *va = loom_switch::reserve_va(len); kfd_ioctl_import_dmabuf_args im{}; im.va_addr = reinterpret_cast<uint64_t>(va); im.gpu_id = K.gpu_id; im.dmabuf_fd = uint32_t(fd);
    if (fd < 0 || ioctl(K.fd, AMDKFD_IOC_IMPORT_DMABUF, &im)) { printf("FAIL: KFD import of %s: %s\n", what, strerror(errno)); return 0; }
    if (!kfd_map(im.handle)) return 0;
    printf("ok   %s mapped for the GPU: %lu bytes at %p\n", what, (unsigned long) len, va); return reinterpret_cast<uint64_t>(va);
}
static uint64_t *host_page(coyote::cThread &t, uint64_t **g) {                      // a page the card writes and both the CPU and the GPU poll
    uint64_t *h = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG})); memset(h, 0, PG);
    HIP(hipHostRegister(h, PG, hipHostRegisterDefault)); HIP(hipHostGetDevicePointer(reinterpret_cast<void **>(g), h, 0)); return h;
}

// ---------------------------------------------------------------- for GPU code that does not flush after its flags (RCCL)
// Linux 6.8 maps a foreign dma-buf (Loom's window) cached and non-coherent for this GPU, and offers no flag for it: a store stays in the L2 until a
// system-scope release, also a seq_cst one (that writes back what came BEFORE it). Flusher = such releases all the time, from outside the kernel that stores:
//   BARRIER   a thread sends empty barrier packets with a system-scope release through an HSA queue of its own (the command processor writes the L2 back)
//   KERNEL    one wave on a stream of its own loops over the fence
#include <atomic>
#include <thread>
__global__ void k_flusher(uint32_t *stop, uint64_t *n) { uint64_t k = 0; while (!__atomic_load_n(stop, __ATOMIC_RELAXED)) { SYS_RELEASE(); k++; __builtin_amdgcn_s_sleep(8); } *n = k; }
struct Flusher {
    enum Mode { NONE, BARRIER, KERNEL } mode = NONE; double gap_us = getenv("LOOM_FLUSH_GAP") ? atof(getenv("LOOM_FLUSH_GAP")) : 0; std::atomic<bool> run{false}; std::atomic<uint64_t> count{0}; std::thread th; hsa_queue_t *hq = nullptr; hipStream_t st = nullptr; uint32_t *stop_ = nullptr; uint64_t *n_ = nullptr;
    static Mode parse(const char *s) { return !s || !strcmp(s, "barrier") ? BARRIER : !strcmp(s, "kernel") ? KERNEL : NONE; }
    static const char *name(Mode m) { return m == BARRIER ? "barrier packets" : m == KERNEL ? "a flushing kernel" : "none"; }
    bool start(hsa_agent_t a, Mode m) {
        mode = m; count = 0; run = true; if (m == NONE) return true;
        if (m == KERNEL) { if (!st) { HIP(hipStreamCreateWithFlags(&st, hipStreamNonBlocking)); HIP(hipHostMalloc(&stop_, PG, hipHostMallocCoherent)); n_ = reinterpret_cast<uint64_t *>(stop_) + 8; } *stop_ = 0; k_flusher<<<1, 1, 0, st>>>(stop_, n_); (void) hipStreamQuery(st); return true; }
        if (!hq && hsa_queue_create(a, 1024, HSA_QUEUE_TYPE_SINGLE, nullptr, nullptr, UINT32_MAX, UINT32_MAX, &hq) != HSA_STATUS_SUCCESS) { printf("FAIL: queue for the barrier packets\n"); return false; }
        th = std::thread([this] {
            hsa_signal_t s; hsa_signal_create(1, 0, nullptr, &s);
            while (run) {
                hsa_signal_store_relaxed(s, 1); const uint64_t i = hsa_queue_add_write_index_scacq_screl(hq, 1); auto *p = static_cast<hsa_barrier_and_packet_t *>(hq->base_address) + (i & (hq->size - 1));
                memset(reinterpret_cast<char *>(p) + 2, 0, sizeof(*p) - 2); p->completion_signal = s;
                const uint16_t h = uint16_t((HSA_PACKET_TYPE_BARRIER_AND << HSA_PACKET_HEADER_TYPE) | (1 << HSA_PACKET_HEADER_BARRIER) | (HSA_FENCE_SCOPE_NONE << HSA_PACKET_HEADER_SCACQUIRE_FENCE_SCOPE) | (HSA_FENCE_SCOPE_SYSTEM << HSA_PACKET_HEADER_SCRELEASE_FENCE_SCOPE));
                __atomic_store_n(reinterpret_cast<uint16_t *>(p), h, __ATOMIC_RELEASE); hsa_signal_store_screlease(hq->doorbell_signal, hsa_signal_value_t(i));
                while (run && hsa_signal_wait_scacquire(s, HSA_SIGNAL_CONDITION_LT, 1, 1000000000ULL, HSA_WAIT_STATE_ACTIVE) >= 1) {}
                count++;
                if (gap_us > 0) { const auto t0 = clk::now(); while (run && us(t0, clk::now()) < gap_us) _mm_pause(); }      // LOOM_FLUSH_GAP: fewer packets for the command processor
            }
        });
        return true;
    }
    uint64_t stop() { run = false; if (mode == BARRIER && th.joinable()) th.join(); if (mode == KERNEL && st) { __atomic_store_n(stop_, 1u, __ATOMIC_SEQ_CST); (void) hipStreamSynchronize(st); count = *n_; } return count; }
};
