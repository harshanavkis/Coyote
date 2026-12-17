// Does a GPU's plain flag store leave the GPU? A kernel writes a flag into Loom's window with a seq_cst store and no fence after it, as RCCL does, then waits
// until it sees it land in host memory. One card, local route, no network: without help, then with each way of Flusher (gpu_queue.hpp).
//   gpu_flags        env GPU=n, LOOM_DEV=<device prefix>
#include "gpu_queue.hpp"
__global__ void k_flag(uint64_t *w, const uint64_t *seen, uint64_t base, uint64_t rounds, uint64_t *tick) {
    for (uint64_t r = 1; r <= rounds; r++) {
        const uint64_t v = base + r, a = wall_clock64(); __atomic_store_n(w, v, __ATOMIC_SEQ_CST); bool dead = false;
        while (__atomic_load_n(seen, __ATOMIC_RELAXED) != v) if (wall_clock64() - a > uint64_t(3e6 * MHZ)) { dead = true; break; }
        tick[r - 1] = dead ? 0 : wall_clock64() - a; SYS_RELEASE(); if (dead) return;
    }
}
int main() {
    setvbuf(stdout, nullptr, _IOLBF, 0); using namespace loom_switch; const int gpu = getenv("GPU") ? atoi(getenv("GPU")) : 0; const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga";
    const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1; coyote::cThread q(0, getpid(), 0, nullptr, dev), t(0, getpid(), 0, nullptr, dev);
    uint64_t *g, *h = host_page(t, &g), *tick, base = 1000; HIP(hipHostMalloc(&tick, 1 << 16, hipHostMallocCoherent)); program_window(q, 1, false, t.getCtid(), h, PG, 0); const uint64_t w = window_for_gpu(q, 2 << 20); if (!w) return 1;
    bool ok = false; for (Flusher::Mode m : {Flusher::NONE, Flusher::BARRIER, Flusher::KERNEL}) {
        static Flusher f; const uint64_t R = m == Flusher::NONE ? 3 : 2000; memset(tick, 0, R * 8); if (!f.start(ag, m)) continue; const auto a = clk::now();
        k_flag<<<1, 1>>>(reinterpret_cast<uint64_t *>(w), g, base, R, tick); HIP(hipStreamSynchronize(nullptr)); const double x = us(a, clk::now()); const uint64_t n = f.stop(); base += R + 10;
        std::vector<double> v; uint64_t dead = 0; for (uint64_t i = 0; i < R; i++) tick[i] ? v.push_back(tick[i] / MHZ) : void(dead++); std::sort(v.begin(), v.end()); const bool good = !dead; if (m != Flusher::NONE) ok |= good;
        printf("%s flag store without a fence, help: %-17s  %lu of %lu seen", good ? "ok  " : m == Flusher::NONE ? "info" : "FAIL", Flusher::name(m), (unsigned long) v.size(), (unsigned long) R); if (!v.empty()) printf(", us p50 %.1f p99 %.1f max %.1f", v[v.size() / 2], v[v.size() * 99 / 100], v.back());
        printf("; %lu flushes in %.0f us\n", (unsigned long) n, x);
    }
    release_window(q, 1); printf("GPU FLAGS %s\n", ok ? "PASS" : "FAIL"); fflush(stdout); _exit(!ok);
}
