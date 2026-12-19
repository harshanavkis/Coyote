// MoE dispatch and combine of two GPUs over Loom (moe.hpp), run by the GPUs: one kernel a round. The copy engine of each GPU, started by the GPU (gpu_allreduce's
// queue and flags, gpu_allreduce.hpp), copies every token straight from the ordinary activation buffer into the other GPU's DIN through Loom's window (one copy
// command a token, a flag behind them), and the expert results straight from the ordinary EOUT into the other GPU's CIN. Nothing is copied into a send
// buffer first: the card never reads the sender's memory, the copy engine pushes it. Compare: gpu_rdma moe (the same layer by GPU-initiated RDMA).
//   gpu_moe server|<peer ip> [port]      one process per GPU + card; env GPU=n, LOOM_DEV=<device prefix>; T = 32, 128, 512 tokens a GPU, MOE_H = 8 KiB a token
// Times inside the kernel, p50 of each round: dispatch (both GPUs ready -> the other's rows are in my DIN), combine (EOUT sent -> my rows are back in OUT).
#include "gpu_allreduce.hpp"
#include "moe.hpp"
constexpr uint64_t DIN = 0, CIN = MOE_NMAX * MOE_H, FLG = 2 * MOE_NMAX * MOE_H, REG = FLG + (64 << 10), WIN = 8ULL << 20, GRID = 64;
struct Moe { uint64_t n, np; const uint32_t *idx; uint8_t *act, *eout, *out, *din, *cin; uint64_t wdin, wcin; uint64_t *tick; uint32_t v; MoeSync *sync; uint8_t *pk; int pack; };
// pack (2026-12-19): the tokens are first gathered into one contiguous buffer (ordinary GPU memory, as RDMA's "pack" does into registered memory), then
// the copy engine sends it in 256 KiB pieces: the comparison with RDMA pack, both paying the gather, Loom without registering it
__device__ static void see(MoeSync *s) { moe_sync(s); if (threadIdx.x == 0) __builtin_amdgcn_fence(__ATOMIC_ACQUIRE, ""); __syncthreads(); }      // and what the card wrote
// one lane: copy commands for rows j < n (from src + (idx ? idx[j] : j) * MOE_H, or one contiguous copy in pieces), then the flag; one doorbell (as submit)
__device__ static void send(Ar *a, const uint32_t *idx, uint64_t src, uint64_t dst, uint64_t n, uint64_t slot, uint32_t v) {
    constexpr uint64_t PIECE = 256 << 10; const uint64_t len = n * MOE_H, np = idx ? n : (len + PIECE - 1) / PIECE, B = 28 * np + 16, s = wall_clock64();
    for (bool done = false; !done;) {
        const uint64_t at = ADD(&a->res, B); uint64_t e = at; done = at % RING + B <= RING;
        if (done) { if (idx) for (uint64_t j = 0; j < n; j++) e = put_copies(a->q, e, src + uint64_t(idx[j]) * MOE_H, dst + j * MOE_H, MOE_H, MOE_H, ~0ULL);
                    else if (len) e = put_copies(a->q, e, src, dst, len, PIECE, ~0ULL);
                    e = put_flag(a->q, e, a->wflg + 8 * slot, v); }
        else for (uint64_t k = 0; k < B; k += 4) const_cast<uint32_t *>(a->q.ring)[(at + k) % RING / 4] = 0;
        SYS_RELEASE(); while (LOAD(&a->com) != at) if (wall_clock64() - s > LIM) { STORE(&a->dead, 999); return; }
        *a->q.wptr = at + B; DONE(); *a->q.db = at + B; DONE(); STORE(&a->com, at + B);
    }
}
__global__ void k_moe(Ar *a, Moe m) {
    const bool lead = blockIdx.x == 0 && threadIdx.x == 0; uint64_t *const tk = m.tick;
    moe_sync(m.sync);
    if (lead) { submit(a, 0, 0, 0, 1, 0, m.v); wait_flag(a, 0, m.v); tk[0] = wall_clock64(); }                        // both GPUs are in this round
    moe_sync(m.sync);
    if (m.pack) { moe_rows(m.pk, m.act, m.idx, nullptr, m.n, 0); moe_sync(m.sync); }                                   // gather (pack)
    if (lead) { tk[5] = wall_clock64(); send(a, m.pack ? nullptr : m.idx, reinterpret_cast<uint64_t>(m.pack ? m.pk : m.act), m.wdin, m.n, 1, m.v); wait_flag(a, 1, m.v); tk[1] = wall_clock64(); }   // dispatch
    see(m.sync); moe_rows(m.eout, m.din, nullptr, nullptr, m.np, 1); moe_sync(m.sync);                                  // the experts
    if (lead) { tk[2] = wall_clock64(); send(a, nullptr, reinterpret_cast<uint64_t>(m.eout), m.wcin, m.np, 2, m.v); wait_flag(a, 2, m.v); }      // combine
    see(m.sync); moe_rows(m.out, m.cin, nullptr, m.idx, m.n, 0); moe_sync(m.sync);                                     // rows to their tokens
    if (lead) { tk[3] = wall_clock64(); tk[4] = LOAD(&a->dead); }
}
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); using namespace loom_switch; if (argc < 2) { printf("usage: gpu_moe server|<peer ip> [port]\n"); return 2; }
    const bool srv = std::string(argv[1]) == "server"; const uint64_t rank = srv ? 1 : 0; const uint16_t port = argc > 2 ? uint16_t(atoi(argv[2])) : 18960;
    const int gpu = getenv("GPU") ? atoi(getenv("GPU")) : 0; const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga";
    setenv("HSA_FORCE_FINE_GRAIN_PCIE", "1", 1); const hsa_agent_t ag = the_gpu(gpu); HIP(hipSetDevice(gpu)); if (!kfd_open(ag)) return 1; Queue o; if (!queue_make(o)) return 1;
    coyote::cThread q(0, getpid(), 0, nullptr, dev), t(0, getpid(), 0, nullptr, dev); void *st = srv ? q.initRDMA(STAGING, port) : q.initRDMA(STAGING, port, argv[1]); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    uint8_t *m = nullptr; uint64_t off = 0; int bfd = -1; HIP(hipExtMallocWithFlags(reinterpret_cast<void **>(&m), REG, hipDeviceMallocFinegrained)); HIP(hipMemset(m, 0, REG)); HIP(hipDeviceSynchronize());
    if (hsa_amd_portable_export_dmabuf(m, REG, &bfd, &off) != HSA_STATUS_SUCCESS || off) { printf("FAIL: GPU memory as a target (offset %lu)\n", (unsigned long) off); return 1; }
    t.importDmabuf(bfd, m); program_export(q, 1, t.getCtid(), m, REG);                       // only the receive buffers (DIN, CIN) and the flags are exported
    const int fd = tcp(srv ? "" : argv[1], uint16_t(port + 1)); NHello me{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), 0, 0}, h{};
    if (fd < 0 || !wr_full(fd, &me, sizeof(me)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va); const uint64_t win0 = csr_read(q, TX_CTL) & 0xff; csr_write(q, TX_CTL, 32);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), REG, 0, h.ctid); const uint64_t w = window_for_gpu(q, WIN); if (!w) return 1;
    const uint64_t M = reinterpret_cast<uint64_t>(m); Ar z{}; z.q = o.q; z.flg = M + FLG; z.wflg = w + FLG; z.rank = rank; z.res = z.com = o.at; Ar *a; HIP(hipMalloc(&a, sizeof(Ar))); HIP(hipMemcpy(a, &z, sizeof(z), hipMemcpyHostToDevice));
    uint8_t *act, *eout, *out, *pk; uint32_t *idx; HIP(hipMalloc(&pk, MOE_NMAX * MOE_H)); MoeSync *sy; uint64_t *tick; HIP(hipMalloc(&act, MOE_TMAX * MOE_H)); HIP(hipMalloc(&eout, MOE_NMAX * MOE_H)); HIP(hipMalloc(&out, MOE_TMAX * MOE_H));
    HIP(hipMalloc(&idx, MOE_TMAX * 4)); HIP(hipMalloc(&sy, sizeof(MoeSync))); HIP(hipMemset(sy, 0, sizeof(MoeSync))); HIP(hipHostMalloc(&tick, 1 << 20, hipHostMallocCoherent));
    printf("rank %lu, GPU %d, card %s: tokens of %lu B; DIN, CIN in GPU memory the card writes, activations and expert results in ordinary GPU memory\n", (unsigned long) rank, gpu, dev.c_str(), (unsigned long) MOE_H);
    auto meet = [&](bool mine) { char b = mine, c = 0; return wr_full(fd, &b, 1) && rd_full(fd, &c, 1) && b && c; }; bool ok = true; uint32_t v = 1000;
    std::vector<uint32_t> hidx(MOE_TMAX), host(MOE_TMAX * MOE_H / 4);
    for (int pack : {0, 1}) for (uint64_t T : {32ULL, 128ULL, 512ULL}) {
        const uint64_t n = moe_list(T, rank, hidx.data()); std::vector<uint32_t> pidx(MOE_TMAX); const uint64_t np = moe_list(T, 1 - rank, pidx.data()); const uint64_t R = 200;
        if (n > MOE_NMAX || np > MOE_NMAX || !meet(ok)) { printf("FAIL: %lu / %lu remote tokens\n", (unsigned long) n, (unsigned long) np); ok = false; break; }
        HIP(hipMemcpy(idx, hidx.data(), n * 4, hipMemcpyHostToDevice)); uint64_t bad = 0, dead = 0; std::vector<double> dis, com, exp, gat;
        for (uint64_t r = 0; r < R && !dead; r++) {
            k_moe_fill<<<256, 256>>>(reinterpret_cast<uint32_t *>(act), T, rank, v); HIP(hipMemset(out, 0, T * MOE_H)); HIP(hipDeviceSynchronize());
            Moe mo{n, np, idx, act, eout, out, m + DIN, m + CIN, w + DIN, w + CIN, tick, v, sy, pk, pack}; k_moe<<<GRID, 256>>>(a, mo); HIP(hipDeviceSynchronize());
            dead = tick[4]; HIP(hipMemcpy(host.data(), out, T * MOE_H, hipMemcpyDeviceToHost)); bad += moe_check(host.data(), hidx.data(), n, rank, v); v++;
            if (r >= R / 10 && !dead) { dis.push_back((tick[1] - tick[0]) / MHZ); exp.push_back((tick[2] - tick[1]) / MHZ); com.push_back((tick[3] - tick[2]) / MHZ); gat.push_back((tick[5] - tick[0]) / MHZ); }
        }
        auto p50 = [](std::vector<double> x) { if (x.empty()) return 0.; std::sort(x.begin(), x.end()); return x[x.size() / 2]; }; const bool g = !bad && !dead; ok &= g;
        printf("%s Loom MoE %-5s %3lu tokens a GPU (%3lu out, %3lu in, %lu KiB a token): dispatch p50 %7.1f us, combine %7.1f us, together %7.1f us (experts %.1f; gather %.1f); wrong words %lu%s\n",
               g ? "ok  " : "FAIL", pack ? "pack" : "copy", (unsigned long) T, (unsigned long) n, (unsigned long) np, (unsigned long) (MOE_H >> 10), p50(dis), p50(com), p50(dis) + p50(com), p50(exp), pack ? p50(gat) : 0., (unsigned long) bad, dead ? ", STOPPED WAITING" : "");
        if (!meet(g)) { ok = false; break; }
    }
    csr_write(q, TX_CTL, win0); release_window(q, 1); release_export(q, 1); queue_drop(o); printf("GPU MOE %s (rank %lu)\n", ok ? "PASS" : "FAIL", (unsigned long) rank); fflush(stdout); return ok ? 0 : 1;
}
