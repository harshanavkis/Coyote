// CUDA hello world + the host-facing features a remote GPU (through Loom) would have to provide.
// Build: nvcc -O2 -arch=sm_90 hello.cu -o hello   (in nvidia/cuda:12.8.0-cudnn-devel-ubuntu24.04)
#include <cstdio>
#include <cstring>
#include <cuda_runtime.h>

#define CK(x) do { cudaError_t e_ = (x); if (e_ != cudaSuccess) { \
    printf("FAIL %s: %s\n", #x, cudaGetErrorString(e_)); return false; } } while (0)

__global__ void hello() { if (threadIdx.x == 0 && blockIdx.x == 0) printf("hello from the GPU\n"); }
__global__ void vadd(const float *a, const float *b, float *c, int n) {
    int i = blockIdx.x * blockDim.x + threadIdx.x; if (i < n) c[i] = a[i] + b[i]; }
__global__ void touch(int *p, size_t n) {
    size_t i = blockIdx.x * (size_t)blockDim.x + threadIdx.x; if (i < n) p[i] += 1; }
__global__ void sys_atomic(unsigned long long *p, int reps) { for (int i = 0; i < reps; i++) atomicAdd_system(p, 1ULL); }

static int fails = 0;
static void report(const char *name, bool ok) { printf("%-34s %s\n", name, ok ? "PASS" : "FAIL"); fails += !ok; }

static bool t_hello() { hello<<<1, 32>>>(); CK(cudaDeviceSynchronize()); return true; }

static bool t_vadd() {
    const int n = 1 << 24; size_t sz = n * sizeof(float);
    float *ha = (float *)malloc(sz), *hb = (float *)malloc(sz), *hc = (float *)malloc(sz), *a, *b, *c;
    for (int i = 0; i < n; i++) { ha[i] = i; hb[i] = 2 * i; }
    CK(cudaMalloc(&a, sz)); CK(cudaMalloc(&b, sz)); CK(cudaMalloc(&c, sz));
    CK(cudaMemcpy(a, ha, sz, cudaMemcpyHostToDevice)); CK(cudaMemcpy(b, hb, sz, cudaMemcpyHostToDevice));
    vadd<<<(n + 255) / 256, 256>>>(a, b, c, n); CK(cudaMemcpy(hc, c, sz, cudaMemcpyDeviceToHost));
    bool ok = true; for (int i = 0; i < n; i++) if (hc[i] != 3.0f * i) { ok = false; break; }
    cudaFree(a); cudaFree(b); cudaFree(c); free(ha); free(hb); free(hc); return ok;
}

static bool t_copy(bool pinned) {   // H2D and D2H bandwidth, 256 MiB, best of 5
    size_t sz = 256ull << 20; void *h, *d; cudaEvent_t s, e; float ms, best_h2d = 1e9, best_d2h = 1e9;
    if (pinned) CK(cudaMallocHost(&h, sz)); else { h = malloc(sz); memset(h, 1, sz); }
    CK(cudaMalloc(&d, sz)); cudaEventCreate(&s); cudaEventCreate(&e);
    for (int r = 0; r < 5; r++) {
        cudaEventRecord(s); CK(cudaMemcpy(d, h, sz, cudaMemcpyHostToDevice)); cudaEventRecord(e); cudaEventSynchronize(e);
        cudaEventElapsedTime(&ms, s, e); if (ms < best_h2d) best_h2d = ms;
        cudaEventRecord(s); CK(cudaMemcpy(h, d, sz, cudaMemcpyDeviceToHost)); cudaEventRecord(e); cudaEventSynchronize(e);
        cudaEventElapsedTime(&ms, s, e); if (ms < best_d2h) best_d2h = ms;
    }
    printf("  %s copies: H2D %.1f GB/s, D2H %.1f GB/s\n", pinned ? "pinned" : "pageable", sz / best_h2d / 1e6, sz / best_d2h / 1e6);
    if (pinned) cudaFreeHost(h); else free(h); cudaFree(d); return true;
}

static bool t_zero_copy() {   // the GPU reads and writes host memory directly (mapped pinned memory)
    size_t n = 1 << 22; int *h, *d;
    CK(cudaHostAlloc(&h, n * sizeof(int), cudaHostAllocMapped)); for (size_t i = 0; i < n; i++) h[i] = (int)i;
    CK(cudaHostGetDevicePointer(&d, h, 0)); touch<<<(n + 255) / 256, 256>>>(d, n); CK(cudaDeviceSynchronize());
    bool ok = true; for (size_t i = 0; i < n; i++) if (h[i] != (int)i + 1) { ok = false; break; }
    cudaFreeHost(h); return ok;
}

static bool t_managed() {   // unified memory: pages migrate between host and GPU on faults (nvidia_uvm)
    size_t n = 64ull << 20; int *p;
    CK(cudaMallocManaged(&p, n * sizeof(int))); for (size_t i = 0; i < n; i++) p[i] = (int)i;
    touch<<<(n + 255) / 256, 256>>>(p, n); CK(cudaDeviceSynchronize());
    bool ok = true; for (size_t i = 0; i < n; i++) if (p[i] != (int)i + 1) { ok = false; break; }
    cudaFree(p); return ok;
}

static bool t_sys_atomic() {   // system-scope atomics on host memory (PCIe AtomicOps if hostNativeAtomicSupported)
    unsigned long long *h, *d; const int blocks = 64, threads = 128, reps = 100;
    CK(cudaHostAlloc(&h, sizeof(*h), cudaHostAllocMapped)); *h = 0; CK(cudaHostGetDevicePointer(&d, h, 0));
    sys_atomic<<<blocks, threads>>>(d, reps); CK(cudaDeviceSynchronize());
    bool ok = *h == (unsigned long long)blocks * threads * reps;
    printf("  host counter %llu (expected %d)\n", *h, blocks * threads * reps); cudaFreeHost(h); return ok;
}

int main() {
    int dev = 0, v; cudaDeviceProp p; cudaGetDeviceProperties(&p, dev);
    printf("device %s, compute %d.%d, %zu MiB, %d SMs, PCI %04x:%02x:%02x.0\n", p.name, p.major, p.minor,
           p.totalGlobalMem >> 20, p.multiProcessorCount, p.pciDomainID, p.pciBusID, p.pciDeviceID);
    struct { cudaDeviceAttr a; const char *n; } attrs[] = {
        {cudaDevAttrHostNativeAtomicSupported, "hostNativeAtomicSupported"},
        {cudaDevAttrCanMapHostMemory, "canMapHostMemory"},
        {cudaDevAttrUnifiedAddressing, "unifiedAddressing"},
        {cudaDevAttrConcurrentManagedAccess, "concurrentManagedAccess"},
        {cudaDevAttrPageableMemoryAccess, "pageableMemoryAccess"},
        {cudaDevAttrPageableMemoryAccessUsesHostPageTables, "pageableMemoryAccessUsesHostPageTables"},
        {cudaDevAttrHostRegisterSupported, "hostRegisterSupported"},
        {cudaDevAttrGPUDirectRDMASupported, "gpuDirectRDMASupported"},
        {cudaDevAttrMemoryPoolsSupported, "memoryPoolsSupported"},
    };
    for (auto &x : attrs) { cudaDeviceGetAttribute(&v, x.a, dev); printf("  %-40s %d\n", x.n, v); }
    report("kernel printf (hello)", t_hello());
    report("vector add, 16 Mi floats", t_vadd());
    report("pinned memcpy", t_copy(true));
    report("pageable memcpy", t_copy(false));
    report("zero-copy mapped host memory", t_zero_copy());
    report("managed memory (UVM faults)", t_managed());
    report("system-scope atomics on host", t_sys_atomic());
    printf("HELLO %s (%d failed)\n", fails ? "FAILED" : "DONE", fails);
    return fails != 0;
}
