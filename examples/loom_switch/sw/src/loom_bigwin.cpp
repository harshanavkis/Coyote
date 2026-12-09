/**
 * loom_bigwin - a window anywhere in a large uwin (jigsaw DESIGN.md C6, loom_switch DESIGN.md 30)
 *
 * The uwin is the upper half of the U280's bypass BAR (BPSS_BAR_BITS): 128 MiB on the 256 MB BAR, 128 GiB on the
 * 256 GiB BAR. rose (--mem) exports a 512 MiB buffer of a known pattern (export 1). amy (--probe <rose ip>) puts
 * window 1 (rdma, onto export 1; length L = min(512 MiB, uwin / 2)) at the top of its uwin (or at --ustart) and
 * maps only that part (cThread::mapUwinAt). At points P (the window's first lines, around 2^28 = 256 MiB - the old
 * limit of a window's offsets - when L is larger, and its last line):
 *   loads   8 B loads at every P, against the pattern
 *   stores  a 64 B line and a 4 B store at every P; rose sends the bytes around P back: the stored bytes must
 *           have landed, every other byte must still hold the pattern
 *   bulk    16 MiB written with 64 B lines across the middle of the window (across 2^28 when L > 2^28), read
 *           back from rose and compared; GB/s with the window at the top, and again at uwin offset 0
 *   rose: loom_bigwin --mem [--port P]        amy: loom_bigwin --probe <rose ip> [--port P] [--ustart B]
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <immintrin.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <coyote/cThread.hpp>
#include "loom_switch.hpp"

namespace {

constexpr uint32_t MAGIC = 0x4a494757;                  // "JIGW"
constexpr uint64_t STAGING_SIZE = 1ULL << 20, BIG = 512ULL << 20, BULK = 16ULL << 20;
constexpr uint64_t OLD_LIMIT = 1ULL << 28;              // LEN_BITS: window offsets were 28 bits
using clk = std::chrono::steady_clock;

uint64_t pw(uint64_t word) { return (word * 0x9E3779B97F4A7C15ULL) ^ 0x5bd1e9955bd1e995ULL; }   // the pattern
uint64_t sw(uint64_t word, unsigned k) { return ~pw(word) ^ (0x1000ULL * (k + 1)); }              // a stored word
uint8_t pbyte(uint64_t at) { return uint8_t(pw(at / 8) >> (8 * (at % 8))); }

struct Hello { uint32_t magic, ctid; uint64_t ref1, staging_va, len; };
struct Get { char op; uint64_t off, len; };

bool write_full(int fd, const void *p, size_t n) {
    const char *c = static_cast<const char *>(p);
    while (n) { ssize_t k = ::write(fd, c, n); if (k <= 0) return false; c += k; n -= size_t(k); }
    return true;
}
bool read_full(int fd, void *p, size_t n) {
    char *c = static_cast<char *>(p);
    while (n) { ssize_t k = ::read(fd, c, n); if (k <= 0) return false; c += k; n -= size_t(k); }
    return true;
}
int sock(const std::string &ip, uint16_t port) {
    if (ip.empty()) {
        int l = ::socket(AF_INET, SOCK_STREAM, 0), one = 1;
        ::setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = INADDR_ANY; a.sin_port = htons(port);
        if (::bind(l, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0 || ::listen(l, 1) < 0) return -1;
        const int fd = ::accept(l, nullptr, nullptr);
        ::close(l);
        return fd;
    }
    for (int i = 0; i < 600; i++) {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port);
        ::inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
        if (::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) == 0) return fd;
        ::close(fd); usleep(100000);
    }
    return -1;
}

int run_mem(uint16_t port) {
    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    coyote::cThread t_data(0, getpid(), 0, nullptr, "loom_fpga");
    void *staging = t_qp.initRDMA(STAGING_SIZE, port);
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }
    uint64_t *b = static_cast<uint64_t *>(t_data.getMem({coyote::CoyoteAllocType::HPF, BIG}));
    for (uint64_t i = 0; i < BIG / 8; i++) b[i] = pw(i);
    loom_switch::program_export(t_qp, 1, t_data.getCtid(), b, BIG);
    const int fd = sock("", uint16_t(port + 1));
    Hello mine{MAGIC, uint32_t(t_data.getCtid()), loom_switch::export_ref(1), reinterpret_cast<uint64_t>(staging), BIG}, h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC) {
        printf("FAIL: hello\n"); return 1;
    }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    const uint64_t d0 = loom_switch::csr_read(t_qp, loom_switch::RX_DROP);
    printf("mem: export 1 = %lu MiB at %p\n", (unsigned long) (BIG >> 20), (void *) b);
    Get g{};
    while (read_full(fd, &g, sizeof(g)) && g.op == 'G' && g.off + g.len <= BIG) {
        std::atomic_thread_fence(std::memory_order_seq_cst);
        write_full(fd, reinterpret_cast<uint8_t *>(b) + g.off, g.len);
    }
    printf("mem (rose): rx drops %lu\n", (unsigned long) (loom_switch::csr_read(t_qp, loom_switch::RX_DROP) - d0));
    loom_switch::release_export(t_qp, 1);
    char c = 'E';
    write_full(fd, &c, 1);
    ::close(fd);
    t_qp.connSync(false);
    printf("LOOM BIGWIN MEM DONE\n");
    return 0;
}

bool fetch(int fd, uint64_t off, uint64_t len, std::vector<uint8_t> &out) {
    Get g{'G', off, len};
    out.resize(len);
    return write_full(fd, &g, sizeof(g)) && read_full(fd, out.data(), len);
}

bool g_u64 = false;    // --u64: bulk as 8 B stores (as cThread::uwinWrite), not 32 B streaming stores

// 64 B lines from src into the window with streaming stores (whole lines leave as one write each)
void put_lines(volatile uint8_t *dst, const uint64_t *src, uint64_t len) {
    if (g_u64) {
        volatile uint64_t *d = reinterpret_cast<volatile uint64_t *>(dst);
        for (uint64_t i = 0; i < len / 8; i++) d[i] = src[i];
        _mm_sfence();
        return;
    }
    for (uint64_t i = 0; i < len / 8; i += 8) {
        __m256i a = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(src + i));
        __m256i c = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(src + i + 4));
        _mm256_stream_si256(reinterpret_cast<__m256i *>(const_cast<uint8_t *>(dst) + 8 * i), a);
        _mm256_stream_si256(reinterpret_cast<__m256i *>(const_cast<uint8_t *>(dst) + 8 * i + 32), c);
    }
    _mm_sfence();
}

int run_probe(const std::string &ip, uint16_t port, int64_t ustart_arg) {
    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    void *staging = t_qp.initRDMA(STAGING_SIZE, port, ip.c_str());
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }
    const int fd = sock(ip, uint16_t(port + 1));
    Hello mine{MAGIC, uint32_t(t_qp.getCtid()), 0, reinterpret_cast<uint64_t>(staging), 0}, h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC) {
        printf("FAIL: hello\n"); return 1;
    }
    const uint64_t UT = loom_switch::uwin_bytes();
    if (!UT) { printf("FAIL: no U280 bypass BAR found in sysfs\n"); return 1; }
    const uint64_t L = std::min<uint64_t>(h.len, UT / 2);
    const uint64_t top = ustart_arg >= 0 ? uint64_t(ustart_arg) : UT - L;
    if (top % 4096 || top + L > UT) { printf("FAIL: window [%#lx, +%#lx) does not fit the %#lx-byte uwin\n",
                                            (unsigned long) top, (unsigned long) L, (unsigned long) UT); return 1; }
    printf("uwin %lu MiB (%#lx bytes); window 1: %lu MiB onto rose's export 1, at uwin offset %#lx (top) and %#lx (low)\n",
           (unsigned long) (UT >> 20), (unsigned long) UT, (unsigned long) (L >> 20), (unsigned long) top, 0UL);
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, true, 0, 0));

    std::vector<uint64_t> pts = {0, 4096 + 64, L / 2 - 64, L - 64};   // whole lines (put_lines: aligned streaming stores)
    if (L > OLD_LIMIT) for (uint64_t p : {OLD_LIMIT - 64, OLD_LIMIT, OLD_LIMIT + 0x1238}) pts.push_back(p & ~63ULL);
    std::sort(pts.begin(), pts.end());                  // distinct points (L / 2 - 64 is 2^28 - 64 at L = 512 MiB)
    pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
    bool ok = true;
    double gbs[2] = {0, 0};
    uint64_t b0_lo = 0, b0_hi = 0;                       // pass 0's bulk range (rose's memory holds it since)
    // what rose's memory holds at word w after pass 0: the bulk, a point's line, or the pattern
    // in the order pass 0 wrote: the pattern, the points' lines, their 4 B stores, the bulk
    auto held = [&](uint64_t w) {
        if (8 * w >= b0_lo && 8 * w < b0_hi) return sw(w, 100);
        uint64_t v = pw(w);
        for (size_t k = 0; k < pts.size(); k++) if (8 * w >= pts[k] && 8 * w < pts[k] + 64) v = sw(w, unsigned(k));
        for (size_t k = 0; k < pts.size(); k++)
            if (pts[k] + 128 <= L && 8 * w == pts[k] + 64)   // the store at +68: bytes 4-7 of this word
                v = (v & 0xFFFFFFFFULL) | (uint64_t(0xC0FFEE00u + unsigned(k)) << 32);
        return v;
    };
    std::vector<uint8_t> back;
    std::vector<uint64_t> src(BULK / 8);

    for (int pass = 0; pass < 2; pass++) {
        const uint64_t us = pass == 0 ? top : 0;
        const char *where = pass == 0 ? "top" : "low";
        loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ref1), L, us, h.ctid);
        volatile uint8_t *u = static_cast<volatile uint8_t *>(t_qp.mapUwinAt(us, L));

        // loads, then stores, at every point (pass 1 restores the pattern it finds from pass 0 first)
        unsigned bad_ld = 0, bad_st = 0;
        for (size_t k = 0; k < pts.size(); k++) {
            const uint64_t p = pts[k];
            for (unsigned j = 0; j < 8; j++) {
                const uint64_t want = pass == 0 ? pw(p / 8 + j) : held(p / 8 + j);
                const uint64_t got = *reinterpret_cast<volatile uint64_t *>(u + p + 8 * j);
                if (got != want) { if (bad_ld++ < 4) printf("  %s: load at %#lx: %#lx want %#lx\n", where,
                                                        (unsigned long) (p + 8 * j), (unsigned long) got, (unsigned long) want); }
            }
        }
        if (pass == 0) {
            for (size_t k = 0; k < pts.size(); k++) {
                uint64_t line[8];
                for (unsigned j = 0; j < 8; j++) line[j] = sw(pts[k] / 8 + j, unsigned(k));
                put_lines(u + pts[k], line, 64);
            }
            for (size_t k = 0; k < pts.size(); k++)
                if (pts[k] + 128 <= L) {
                    *reinterpret_cast<volatile uint32_t *>(u + pts[k] + 64 + 4) = 0xC0FFEE00u + unsigned(k);
                    _mm_sfence();
                }
            (void) *reinterpret_cast<volatile uint64_t *>(u + pts[0]);   // a read behind the stores
            usleep(20000);
            for (size_t k = 0; k < pts.size(); k++) {
                const uint64_t lo = pts[k] >= 64 ? pts[k] - 64 : 0, hi = std::min<uint64_t>(pts[k] + 192, L);
                if (!fetch(fd, lo, hi - lo, back)) { printf("FAIL: fetch\n"); return 1; }
                for (uint64_t a = lo; a < hi; a++) {
                    // in the order written: the pattern, every point's line, then every point's 4 B store
                    // (a 4 B store 68 B past one point may lie in the next point's line; the last write wins)
                    uint8_t want = pbyte(a);
                    for (size_t m = 0; m < pts.size(); m++)
                        if (a >= pts[m] && a < pts[m] + 64) want = uint8_t(sw(a / 8, unsigned(m)) >> (8 * (a % 8)));
                    for (size_t m = 0; m < pts.size(); m++)
                        if (pts[m] + 128 <= L && a >= pts[m] + 68 && a < pts[m] + 72)
                            want = uint8_t((0xC0FFEE00u + unsigned(m)) >> (8 * (a - pts[m] - 68)));
                    if (back[a - lo] != want) { if (bad_st++ < 4) printf("  %s: byte %#lx after the stores: %#x want %#x\n",
                                                                         where, (unsigned long) a, back[a - lo], want); }
                }
            }
        }
        printf("%s (uwin %#lx): loads at %zu points: %u wrong; stores: %u bytes wrong\n", where, (unsigned long) us,
               pts.size(), bad_ld, bad_st);
        if (bad_ld || bad_st) ok = false;

        // bulk: 16 MiB of 64 B lines across the middle (across 2^28 when the window is larger), read back
        const uint64_t bo = (std::min<uint64_t>(L / 2, L > OLD_LIMIT ? OLD_LIMIT : L / 2) - BULK / 2) & ~4095ULL;
        for (uint64_t i = 0; i < BULK / 8; i++) src[i] = sw(bo / 8 + i, 100 + unsigned(pass));
        const auto t0 = clk::now();
        put_lines(u + bo, src.data(), BULK);
        const auto t1 = clk::now();
        (void) *reinterpret_cast<volatile uint64_t *>(u + bo + BULK - 8);   // ordered behind the stores
        const double us_ = std::chrono::duration<double, std::micro>(clk::now() - t0).count();
        printf("%s: bulk stores issued in %.0f us, the read behind them back at %.0f us (%s)\n", pass == 0 ? "top" : "low",
               std::chrono::duration<double, std::micro>(t1 - t0).count(), us_, g_u64 ? "8 B stores" : "32 B streaming stores");
        gbs[pass] = BULK / us_ / 1e3;
        if (!fetch(fd, bo, BULK, back)) { printf("FAIL: fetch\n"); return 1; }
        uint64_t wrong = 0;
        for (uint64_t i = 0; i < BULK / 8; i++) if (reinterpret_cast<uint64_t *>(back.data())[i] != src[i]) wrong++;
        printf("%s (uwin %#lx): bulk 16 MiB at window offset %#lx..%#lx: %.2f GB/s (CPU stores to the read behind them), "
               "%lu of %lu words wrong\n", where, (unsigned long) us, (unsigned long) bo, (unsigned long) (bo + BULK),
               gbs[pass], (unsigned long) wrong, (unsigned long) (BULK / 8));
        if (wrong) ok = false;
        if (pass == 0) { b0_lo = bo; b0_hi = bo + BULK; }
        loom_switch::release_window(t_qp, 1);
        t_qp.unmapUwin();
    }
    Get g{'D', 0, 0};
    char c = 0;
    write_full(fd, &g, sizeof(g));
    read_full(fd, &c, 1);
    ::close(fd);
    t_qp.connSync(true);
    printf("bigwin: uwin %lu MiB, window %lu MiB at %#lx: bulk %.2f GB/s (top) vs %.2f GB/s (low)\n",
           (unsigned long) (UT >> 20), (unsigned long) (L >> 20), (unsigned long) top, gbs[0], gbs[1]);
    printf(ok ? "LOOM BIGWIN PASS\n" : "LOOM BIGWIN FAIL\n");
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::string ip; bool mem = false; uint16_t port = 22600; int64_t ustart = -1;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--mem") mem = true;
        else if (a == "--probe" && i + 1 < argc) ip = argv[++i];
        else if (a == "--port" && i + 1 < argc) port = uint16_t(atoi(argv[++i]));
        else if (a == "--ustart" && i + 1 < argc) ustart = int64_t(strtoull(argv[++i], nullptr, 0));
        else if (a == "--u64") g_u64 = true;
        else { mem = false; ip.clear(); break; }
    }
    if (mem == !ip.empty()) {
        printf("usage: %s --mem [--port P] | --probe <mem host ip> [--port P] [--ustart B] [--u64]\n", argv[0]);
        return 2;
    }
    return mem ? run_mem(port) : run_probe(ip, port, ustart);
}
