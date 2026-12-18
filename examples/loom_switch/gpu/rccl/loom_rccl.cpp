// libloom_rccl.so: unchanged RCCL over Loom. Loaded before RCCL (LD_PRELOAD), it makes the other GPU's memory Loom's window while RCCL believes it is a GPU of
// the same server. RCCL's shared-memory transport (src/transport/p2p.cc) reaches a peer GPU in one way only: the owner calls hipIpcGetMemHandle for a buffer,
// the peer hipIpcOpenMemHandle, and then GPU kernels store data, flags and credits there. Here:
//   hipIpcGetMemHandle    the buffer becomes a Loom export (its dma-buf in the card's MMU); the 64 B handle carries the export's name
//   hipIpcOpenMemHandle   a Loom window to that export; the returned pointer is the window as this GPU sees it
//   hipIpcCloseMemHandle, hipFree    give the window / the export back
// Only writes: RCCL must not read from the peer (NCCL_P2P_READ_ENABLE=0). Two processes (ranks), so every peer is the remote one.
// env LOOM_RCCL_PEER=server|<ip of the server side>, LOOM_RCCL_PORT, LOOM_DEV=<device prefix> (the card), LOOM_RCCL_FLUSH=barrier|kernel|none (Flusher, gpu_queue.hpp)
//     LOOM_RCCL_HDP=<us> (0 = off): every <us> the CPU writes this GPU's HDP flush register. The card's writes into this GPU's memory (data, flags, credits) come in through the
//     GPU's PCIe window and its HDP; RCCL flushes the HDP only for GPUs other than gfx90a/gfx94x, and only when the peer is a GPU. Test: does the receiving side need it?
//     The DDP hook's gradient sums (loom_ddp.cpp, included at the end) use the same connection: everything of a PyTorch run goes through Loom.
#include "../gpu_allreduce.hpp"
#include <dlfcn.h>
#include <atomic>
#include <map>
#include <thread>
#include <mutex>
using namespace loom_switch;
namespace {
constexpr uint64_t MAGIC = 0x4c4f4f4d52434331ULL, SLOT = 16ULL << 20, REACH = 16ULL << 20; constexpr uint32_t N = 16;      // a window's place in the uwin; what the card's TLB holds in 4 KiB pages
struct Handle { uint64_t magic, ref, len, delta; uint32_t ctid, gpu; };
static_assert(sizeof(Handle) <= sizeof(hipIpcMemHandle_t), "handle");
struct Exp { uint32_t idx; uint64_t len; uint64_t cva; };          // cva: the address the card's TLB knows the export by (DESIGN.md 38)
// Card-side addresses (2026-12-18): RCCL's buffers have GPU addresses where more than four 2 MiB buffers can share one half of the card's 4 KiB TLB
// (1024 sets x 4 ways, set = VA bits 21..12): then landings miss, wait for the driver, and the two-way hang follows (DESIGN.md 38). So each export
// is imported at its own address in one reserved, 1 GiB-aligned block, 2 MiB slots back to back: the block's 16 MiB fill every set exactly 4 times.
// Slots are not reused (an import is not detached at hipFree); past 8 slots, or a buffer that does not start its dma-buf, the GPU's address as before.
constexpr uint64_t CSLOT = 2ULL << 20; constexpr int NSLOT = 8; uint8_t *cblk = nullptr; int cnext = 0;
std::mutex mu; coyote::cThread *q = nullptr, *t = nullptr; Flusher *fl; uint64_t win = 0, exported = 0, b0 = 0, p0 = 0, d0 = 0; uint32_t exp_used = 1, win_used = 1, peer_ctid = 0; std::map<void *, Exp> exps; std::map<void *, uint32_t> wins; int gpu = -1, cfd = -1; std::atomic<bool> hdp_run{false}; std::atomic<uint64_t> hdp_n{0}; std::thread hdp_th;   // index 0 is left out
template <class F> F real(const char *n) { void *p = dlsym(RTLD_NEXT, n); if (!p) { printf("LOOM-RCCL FAIL: no %s\n", n); _exit(3); } return reinterpret_cast<F>(p); }
int bit(uint32_t &m) { for (uint32_t i = 0; i < N; i++) if (!(m >> i & 1)) { m |= 1u << i; return int(i); } return -1; }
bool connect() {                                                                  // once, at the first handle: both ranks make their buffers before they exchange handles
    if (q) return true; const char *pe = getenv("LOOM_RCCL_PEER"), *de = getenv("LOOM_DEV"); if (!pe) { printf("LOOM-RCCL FAIL: LOOM_RCCL_PEER is not set\n"); return false; }
    const std::string dev = de ? de : "loom_fpga"; const uint16_t port = uint16_t(getenv("LOOM_RCCL_PORT") ? atoi(getenv("LOOM_RCCL_PORT")) : 18990); const bool srv = !strcmp(pe, "server");
    HIP(hipGetDevice(&gpu)); const hsa_agent_t ag = the_gpu(gpu); if (!kfd_open(ag)) return false; auto *a = new coyote::cThread(0, getpid(), 0, nullptr, dev); t = new coyote::cThread(0, getpid(), 0, nullptr, dev);      // never freed: the process's end gives them back
    const int fd = cfd = tcp(srv ? "" : pe, uint16_t(port + 1)); char go = 1; if (fd < 0 || (srv ? !wr_full(fd, &go, 1) : !rd_full(fd, &go, 1))) { printf("LOOM-RCCL FAIL: the other rank did not come\n"); return false; }
    void *st = nullptr; for (int k = 0; !st; k++) {                                // both ranks come here at about the same time, and initRDMA's client tries to connect once
        if (!srv) usleep(250000); try { st = srv ? a->initRDMA(STAGING, port) : a->initRDMA(STAGING, port, pe); } catch (const std::exception &e) { if (srv || k == 40) { printf("LOOM-RCCL FAIL: %s\n", e.what()); return false; } } }
    NHello m{NMAGIC, uint32_t(t->getCtid()), reinterpret_cast<uint64_t>(st), 0, 0, 0}, h{};
    if (!wr_full(fd, &m, sizeof(m)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("LOOM-RCCL FAIL: no connection to the other rank\n"); return false; }
    csr_write(*a, RDMA_STAGING_VA, h.staging_va); if (const char *dr = getenv("LOOM_RCCL_DRAIN")) csr_write(*a, 208, strtoull(dr, nullptr, 0)); /* DRAIN_CTL: cycles stuck before the ingress drains (0 = never) */ csr_write(*a, TX_CTL, getenv("LOOM_RCCL_TXWIN") ? uint64_t(atoi(getenv("LOOM_RCCL_TXWIN"))) : 32);      /* LOOM_RCCL_TXWIN: packet limit (default 32) */ peer_ctid = h.ctid; win = window_for_gpu(*a, N * SLOT); if (!win) return false;
    b0 = csr_read(*a, ING_BURSTS); p0 = csr_read(*a, ING_PKT_RDMA); d0 = csr_read(*a, RX_DROP); fl = new Flusher; if (!fl->start(ag, Flusher::parse(getenv("LOOM_RCCL_FLUSH")))) return false;
    const int hus = getenv("LOOM_RCCL_HDP") ? atoi(getenv("LOOM_RCCL_HDP")) : 0; hsa_amd_hdp_flush_t hf{};
    if (hus > 0) { if (hsa_agent_get_info(ag, hsa_agent_info_t(HSA_AMD_AGENT_INFO_HDP_FLUSH), &hf) != HSA_STATUS_SUCCESS || !hf.HDP_MEM_FLUSH_CNTL) { printf("LOOM-RCCL FAIL: no HDP flush register\n"); return false; }
        hdp_run = true; volatile uint32_t *reg = hf.HDP_MEM_FLUSH_CNTL; hdp_th = std::thread([reg, hus] { while (hdp_run) { *reg = 1; hdp_n++; const auto t0 = clk::now(); while (us(t0, clk::now()) < hus) _mm_pause(); } }); }
    q = a; printf("LOOM-RCCL: GPU %d, card %s, connected; flags pushed out by %s; HDP %s\n", gpu, dev.c_str(), Flusher::name(fl->mode), hus > 0 ? ("flushed every " + std::to_string(hus) + " us").c_str() : "not flushed"); return true;
}
}
extern "C" {
hipError_t hipIpcGetMemHandle(hipIpcMemHandle_t *out, void *p) {
    std::lock_guard<std::mutex> l(mu); if (!connect()) return hipErrorUnknown; hipDeviceptr_t bp = nullptr; size_t len = 0; if (hipMemGetAddressRange(&bp, &len, p) != hipSuccess) { printf("LOOM-RCCL FAIL: %p is no GPU buffer\n", p); return hipErrorInvalidValue; }
    auto it = exps.find(bp);
    if (it == exps.end()) {
        int fd = -1; uint64_t off = 0; const hsa_status_t s = hsa_amd_portable_export_dmabuf(bp, len, &fd, &off); const int i = bit(exp_used);
        if (s != HSA_STATUS_SUCCESS || i < 0 || len > SLOT) { printf("LOOM-RCCL FAIL: export of %zu bytes (status %d, export %d of %u)\n", len, int(s), i, N); return hipErrorUnknown; }
        const int ns = int((len + CSLOT - 1) / CSLOT); const bool cs = !off && cnext + ns <= NSLOT; if (cs && !cblk) cblk = static_cast<uint8_t *>(reserve_va(NSLOT * CSLOT));
        uint8_t *const cva = cs ? cblk + uint64_t(cnext) * CSLOT : static_cast<uint8_t *>(bp); if (cs) cnext += ns;
        t->importDmabuf(fd, cs ? static_cast<void *>(cva) : static_cast<void *>(static_cast<char *>(bp) - off)); program_export(*q, uint32_t(i), t->getCtid(), cva, len);
        it = exps.emplace(bp, Exp{uint32_t(i), len, reinterpret_cast<uint64_t>(cva)}).first; exported += len;
        printf("LOOM-RCCL: export %d = my buffer %p, %zu KiB, the card sees it at %p%s%s\n", i, static_cast<void *>(bp), len >> 10, static_cast<void *>(cva),
               cs ? "" : " (its GPU address: no card-side slot left)", exported > REACH ? " (more than the card's TLB holds: slow, page faults)" : "");
    }
    Handle h{MAGIC, reinterpret_cast<uint64_t>(export_ref(it->second.idx)), it->second.len, uint64_t(static_cast<char *>(p) - static_cast<char *>(bp)), uint32_t(t->getCtid()), uint32_t(gpu)}; memset(out, 0, sizeof(*out)); memcpy(out, &h, sizeof(h)); return hipSuccess;
}
hipError_t hipIpcOpenMemHandle(void **p, hipIpcMemHandle_t in, unsigned int flags) {
    Handle h; memcpy(&h, &in, sizeof(h)); if (h.magic != MAGIC) return real<hipError_t (*)(void **, hipIpcMemHandle_t, unsigned int)>("hipIpcOpenMemHandle")(p, in, flags);
    std::lock_guard<std::mutex> l(mu); if (!connect()) return hipErrorUnknown; const int i = bit(win_used); if (i < 0) { printf("LOOM-RCCL FAIL: all %u windows are used\n", N); return hipErrorUnknown; }
    program_window(*q, uint32_t(i), true, q->getCtid(), reinterpret_cast<void *>(h.ref), h.len, uint64_t(i) * SLOT, h.ctid); *p = reinterpret_cast<void *>(win + uint64_t(i) * SLOT + h.delta); wins[*p] = uint32_t(i);
    printf("LOOM-RCCL: window %d = the other rank's buffer, %lu KiB, seen by this GPU at %p\n", i, (unsigned long) h.len >> 10, *p); return hipSuccess;
}
hipError_t hipIpcCloseMemHandle(void *p) {
    { std::lock_guard<std::mutex> l(mu); auto it = wins.find(p); if (it != wins.end()) { release_window(*q, it->second); win_used &= ~(1u << it->second); wins.erase(it); return hipSuccess; } }
    return real<hipError_t (*)(void *)>("hipIpcCloseMemHandle")(p);
}
hipError_t hipFree(void *p) {
    { std::lock_guard<std::mutex> l(mu); auto it = exps.find(p); if (it != exps.end()) { release_export(*q, it->second.idx); exp_used &= ~(1u << it->second.idx); exported -= it->second.len; exps.erase(it); } }
    return real<hipError_t (*)(void *)>("hipFree")(p);
}
// for the test program: PCIe bursts this GPU sent into the window, packets sent to the other card, packets dropped here; 0 = not connected
int loom_rccl_counts(uint64_t *bursts, uint64_t *packets, uint64_t *drops) { std::lock_guard<std::mutex> l(mu); if (!q) return 0; *bursts = csr_read(*q, ING_BURSTS) - b0; *packets = csr_read(*q, ING_PKT_RDMA) - p0; *drops = csr_read(*q, RX_DROP) - d0; return 1; }
void loom_rccl_stop() { std::lock_guard<std::mutex> l(mu); if (fl) printf("LOOM-RCCL: %lu flushes\n", (unsigned long) fl->stop()); if (hdp_run) { hdp_run = false; hdp_th.join(); printf("LOOM-RCCL: %lu HDP flushes\n", (unsigned long) hdp_n.load()); } }
}
#include "loom_ddp.cpp"
