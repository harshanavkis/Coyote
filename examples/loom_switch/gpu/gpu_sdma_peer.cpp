// The other side of gpu_sdma pair: 4 MiB of a GPU's memory is the target (env GPU=n), the flag lands in host memory; the CPU echoes the flag through Loom, then
// copies the target out and checks it. Made from gpu_net_peer. env LOOM_DEV=<device prefix>: the card
#include <chrono>
#include <cstring>
#include <vector>
#include <hip/hip_runtime.h>
#include <hsa/hsa.h>
#include <hsa/hsa_ext_amd.h>
#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "gpu_net.hpp"
using namespace loom_switch; using clk = std::chrono::steady_clock;
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0); const uint16_t port = argc > 1 ? uint16_t(atoi(argv[1])) : 18900;
    const std::string dev = getenv("LOOM_DEV") ? getenv("LOOM_DEV") : "loom_fpga"; hsa_init(); if (hipSetDevice(getenv("GPU") ? atoi(getenv("GPU")) : 0) != hipSuccess) { printf("FAIL: GPU\n"); return 1; }
    coyote::cThread q(0, getpid(), 0, nullptr, dev), t(0, getpid(), 0, nullptr, dev);
    printf("peer: waiting on port %u\n", port);
    void *st = q.initRDMA(STAGING, port); if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    uint64_t *d = nullptr; int bfd = -1; uint64_t boff = 0; std::vector<uint64_t> back(GPUB / 8);
    if (hipMalloc(&d, GPUB) != hipSuccess || hipMemset(d, 0, GPUB) != hipSuccess || hipDeviceSynchronize() != hipSuccess || hsa_amd_portable_export_dmabuf(d, GPUB, &bfd, &boff) != HSA_STATUS_SUCCESS || boff) { printf("FAIL: GPU memory as a target\n"); return 1; }
    t.importDmabuf(bfd, d); printf("peer: GPU memory %p, %lu bytes is the target\n", static_cast<void *>(d), (unsigned long) GPUB);
    volatile uint64_t *f = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG}));
    *f = 0;
    program_export(q, 1, t.getCtid(), d, GPUB); program_export(q, 2, t.getCtid(), const_cast<uint64_t *>(f), PG);
    const int fd = tcp("", uint16_t(port + 1)); NHello m{NMAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), export_ref(2), 0}, h{};
    if (fd < 0 || !wr_full(fd, &m, sizeof(m)) || !rd_full(fd, &h, sizeof(h)) || h.magic != NMAGIC) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, 0, h.ctid);
    program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.gpu_ref), GPUB, 2 << 20, h.ctid);
    q.mapUwin((2 << 20) + GPUB);
    set_response_qp(q, q.getCtid());                                               // answers to the other GPU's reads (gpu_sdma readgpu)
    char go = 1; wr_full(fd, &go, 1);
    for (Cmd c; rd_full(fd, &c, sizeof(c)) && c.op != 'Q';) {
        Res r{0, 0}; go = 1; wr_full(fd, &go, 1);
        if (c.op == 'C') { r.bad = csr_read(q, GET_WAIT); r.timeout = csr_read(q, GET_STARVE); wr_full(fd, &r, sizeof(r)); continue; }   // cycles answers waited: for the ack window, for this host's memory
        if (c.op == 'F') {                                                         // data for the other GPU to read, into this GPU's memory
            csr_write(q, TX_CTL, c.rounds); for (uint64_t i = 0; i < c.size / 8; i++) back[i] = npat(i, c.base);
            if (hipMemcpy(d, back.data(), c.size, hipMemcpyHostToDevice) != hipSuccess || hipDeviceSynchronize() != hipSuccess) { printf("FAIL: fill\n"); return 1; }
        } else if (c.op == 'G') {
            std::vector<uint64_t> s(c.size / 8); for (uint64_t i = 0; i < s.size(); i++) s[i] = npat(i, c.base);
            q.uwinWrite(2 << 20, s.data(), c.size); q.uwinWrite(0, &c.base, 8);
        } else {
            for (uint64_t k = 1; k <= c.rounds && !r.timeout; k++) {
                const uint64_t v = c.base + k; const auto a = clk::now(); uint64_t n = 0;
                while (*f != v) if (!(++n & 0xffff) && clk::now() - a > std::chrono::seconds(8)) { r.timeout = 1;
                    printf("peer: no flag %lu (round %lu) in 8 s: flag is %lu, rx fwd %lu, rx drop %lu, stores %lu, tx acks %lu\n", (unsigned long) v, (unsigned long) k, (unsigned long) *f, (unsigned long) csr_read(q, RX_FWD), (unsigned long) csr_read(q, RX_DROP), (unsigned long) csr_read(q, ING_STORES), (unsigned long) csr_read(q, TX_ACKS)); break; }
                if (!r.timeout) q.uwinWrite(0, &v, 8);
            }
            if (c.size && hipMemcpy(back.data(), d, c.size, hipMemcpyDeviceToHost) != hipSuccess) { printf("FAIL: copy of the target\n"); return 1; }
            const uint64_t *d = back.data();
            for (uint64_t i = 0; i < c.size / 8; i++) r.bad += d[i] != npat(i, c.base + c.rounds);
            if (r.bad) {            // where the wrong words come from: the pattern is invertible, so a word names the place it was meant for
                uint64_t inv = 1; for (int k = 0; k < 6; k++) inv *= 2 - 0x9E3779B97F4A7C15ULL * inv;
                uint64_t old = 0, moved = 0, other = 0; int shown = 0;
                for (uint64_t i = 0; i < c.size / 8; i++) {
                    if (d[i] == npat(i, c.base + c.rounds)) continue;
                    if (d[i] == npat(i, c.base + c.rounds - 1) || d[i] == 0) { old++; continue; }
                    const uint64_t src = (d[i] ^ npat(0, c.base + c.rounds)) * inv; const bool in = src < c.size / 8; (in ? moved : other)++;
                    if (i % 8 == 0 && shown < 24) { printf("peer:   line %lu holds %s line %lu (word %lu)\n", (unsigned long) (i / 8), in ? "this round's" : "unknown", (unsigned long) (src / 8), (unsigned long) (src % 8)); shown++; }
                }
                printf("peer: wrong words: %lu never written, %lu hold another place's data of this round, %lu unknown\n", (unsigned long) old, (unsigned long) moved, (unsigned long) other);
            }
        }
        printf("peer: %c size %lu: wrong words %lu%s\n", c.op, (unsigned long) c.size, (unsigned long) r.bad, r.timeout ? " TIMEOUT" : ""); wr_full(fd, &r, sizeof(r));
    }
    q.unmapUwin(); for (int w : {1, 2}) { release_window(q, w); release_export(q, w); }
    printf("PEER DONE\n"); return 0;
}
