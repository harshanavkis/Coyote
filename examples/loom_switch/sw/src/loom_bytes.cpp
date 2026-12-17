/**
 * loom_bytes - Jigsaw on Loom: do exact bytes work on hardware? (jigsaw DESIGN.md U1 and U5)
 *
 * rose (--mem) exports a buffer filled with a byte pattern twice: export 1 = 1 MiB, export 2 = 0x1004 bytes (it ends
 * 4 B into a line). amy (--probe <rose ip>) reaches them through windows 1 and 2 and checks:
 *   U1 stores: CPU stores of 1, 2, 4 and 8 B at every offset of a line (unaligned and line-crossing ones included),
 *      each into its own two lines. rose then sends its memory back: every stored byte must have landed and every
 *      other byte must still hold the pattern (a masked write lands exactly its bytes; the old image drops
 *      every partly written 8 B word)
 *   U5 loads, bound: loads of the last 1, 2 and 4 bytes of export 2. A read of exactly the load's bytes stays inside
 *      the export and returns the pattern; a read to the end of the line runs past the export and is refused (all
 *      ones). So all ones here = the bridge did not tell the switch the load's size
 *   loads, values: loads of 1, 2, 4 and 8 B at every offset of a line of export 1, against the pattern
 *   random loads (--rounds N): N times every size at every offset, each from a random line of 12,288 lines of random
 *      data; wrong bits are counted per bit of the line, both ways (a 1 read as 0, a 0 read as 1)
 *   long reads (--rounds): the random data read in order by whole lines with read-ahead on, so that the far card reads its
 *      host in 4 KiB pieces; a wrong bit is compared with the same bit of the line before and after it
 * No load before the stores were found in rose's memory (checked over TCP): a CPU load through a dead link can crash
 * the host. Stops at the first 8 B load that returns all ones (never in the data).
 *
 *   rose: loom_bytes --mem [--port P]        amy: loom_bytes --probe <rose ip> [--port P] [--rounds N]
 */
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <immintrin.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <coyote/cThread.hpp>
#include "loom_switch.hpp"

namespace {

// LOOM_DEV=<device prefix>: the card of another Loom driver in this host (driver INST=, e.g. loom_fpgab)
std::string dev_prefix() { const char *e = getenv("LOOM_DEV"); return e ? e : "loom_fpga"; }

constexpr uint32_t MAGIC = 0x4a494742;                  // "JIGB"
constexpr uint64_t STAGING_SIZE = 1ULL << 20, BUF = 2ULL << 20, E1_LEN = 1ULL << 20, E2_LEN = 0x1004;
constexpr uint64_t ST_BASE = 0x10000, LD_BASE = 0x20000, SNAP = ST_BASE + 256 * 128;   // stores, loads; snapshot
constexpr uint64_t W2_U = 1ULL << 20;                   // amy: window 2 at uwin 1 MiB
const unsigned SIZES[4] = {1, 2, 4, 8};
constexpr uint64_t RND_BASE = 0x40000, RND_LINES = (E1_LEN - RND_BASE) / 64;           // random data (--rounds)

uint64_t mix(uint64_t x) {                              // splitmix64
    x += 0x9e3779b97f4a7c15ULL; x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL; x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}
uint8_t rb(uint64_t i) { return uint8_t(mix(i >> 3) >> (8 * (i & 7))); }              // random byte i of export 1

uint8_t pb(uint64_t i) { return uint8_t((i * 7 + 0x11) ^ (i >> 8)); }                 // the pattern
uint8_t vb(unsigned t, unsigned k, uint64_t at) {                                     // a stored byte, never the pattern
    const uint8_t v = uint8_t(t * 13 + k * 29 + 0x5a);
    return v == pb(at) ? uint8_t(~v) : v;
}
struct Hello { uint32_t magic, ctid; uint64_t ref1, ref2, staging_va; };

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
    coyote::cThread t_qp(0, getpid(), 0, nullptr, dev_prefix());
    coyote::cThread t_data(0, getpid(), 0, nullptr, dev_prefix());
    void *staging = t_qp.initRDMA(STAGING_SIZE, port);
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }
    uint8_t *b = static_cast<uint8_t *>(t_data.getMem({coyote::CoyoteAllocType::HPF, BUF}));
    for (uint64_t i = 0; i < BUF; i++) b[i] = pb(i % E1_LEN);
    for (uint64_t i = RND_BASE; i < E1_LEN; i++) b[i] = rb(i);
    loom_switch::program_export(t_qp, 1, t_data.getCtid(), b, E1_LEN);
    loom_switch::program_export(t_qp, 2, t_data.getCtid(), b + E1_LEN, E2_LEN);
    const int fd = sock("", uint16_t(port + 1));
    Hello mine{MAGIC, uint32_t(t_data.getCtid()), loom_switch::export_ref(1), loom_switch::export_ref(2),
               reinterpret_cast<uint64_t>(staging)}, h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC) {
        printf("FAIL: hello\n"); return 1;
    }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    const loom_switch::IngressCounters i0 = loom_switch::IngressCounters::read(t_qp);
    const uint64_t d0 = loom_switch::csr_read(t_qp, loom_switch::RX_DROP);
    char c = 'R';
    write_full(fd, &c, 1);
    printf("mem: exports 1 (%lu B) and 2 (%#lx B) ready\n", (unsigned long) E1_LEN, (unsigned long) E2_LEN);
    while (read_full(fd, &c, 1) && c == 'S') { std::atomic_thread_fence(std::memory_order_seq_cst); write_full(fd, b, SNAP); }
    printf("mem (rose): rx drops %lu; ingress counters (deltas):\n",
           (unsigned long) (loom_switch::csr_read(t_qp, loom_switch::RX_DROP) - d0));
    loom_switch::print_ingress_delta(i0, loom_switch::IngressCounters::read(t_qp));
    loom_switch::release_export(t_qp, 1);
    loom_switch::release_export(t_qp, 2);
    write_full(fd, &c, 1);
    ::close(fd);
    t_qp.connSync(false);
    printf("LOOM BYTES MEM DONE\n");
    return 0;
}

uint64_t load(volatile uint8_t *p, unsigned s) {
    switch (s) {
    case 1: return *p;
    case 2: return *reinterpret_cast<volatile uint16_t *>(p);
    case 4: return *reinterpret_cast<volatile uint32_t *>(p);
    default: return *reinterpret_cast<volatile uint64_t *>(p);
    }
}
uint64_t want(uint64_t at, unsigned s) { uint64_t v = 0; for (unsigned k = 0; k < s; k++) v |= uint64_t(pb(at + k)) << (8 * k); return v; }

// whole lines in order from the (write-combining) window
__attribute__((target("sse4.1"))) void read_lines(uint8_t *src, uint64_t *dst, uint64_t lines) {
    for (uint64_t i = 0; i < 4 * lines; i++)
        _mm_storeu_si128(reinterpret_cast<__m128i *>(dst + 2 * i), _mm_stream_load_si128(reinterpret_cast<__m128i *>(src + 16 * i)));
}

int run_probe(const std::string &ip, uint16_t port, uint64_t rounds) {
    coyote::cThread t_qp(0, getpid(), 0, nullptr, dev_prefix());
    void *staging = t_qp.initRDMA(STAGING_SIZE, port, ip.c_str());
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }
    const int fd = sock(ip, uint16_t(port + 1));
    Hello mine{MAGIC, uint32_t(t_qp.getCtid()), 0, 0, reinterpret_cast<uint64_t>(staging)}, h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC) {
        printf("FAIL: hello\n"); return 1;
    }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, true, 0, 0));
    loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ref1), E1_LEN, 0, h.ctid);
    loom_switch::program_window(t_qp, 2, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ref2), 0x2000, W2_U, h.ctid);
    volatile uint8_t *u = static_cast<volatile uint8_t *>(t_qp.mapUwin(W2_U + 0x2000));
    char c = 0;
    if (!read_full(fd, &c, 1) || c != 'R') { printf("FAIL: rose not ready\n"); return 1; }
    const loom_switch::IngressCounters i0 = loom_switch::IngressCounters::read(t_qp);
    bool ok = true;

    // U1: stores
    unsigned t = 0, n_exact = 0, n_end = 0;
    for (unsigned s : SIZES)
        for (unsigned o = 0; o < 64; o++, t++) {
            const uint64_t at = ST_BASE + 128 * t + o;
            uint64_t v = 0;
            for (unsigned k = 0; k < s; k++) v |= uint64_t(vb(t, k, at + k)) << (8 * k);
            volatile uint8_t *p = u + at;
            switch (s) {
            case 1: *p = uint8_t(v); break;
            case 2: *reinterpret_cast<volatile uint16_t *>(p) = uint16_t(v); break;
            case 4: *reinterpret_cast<volatile uint32_t *>(p) = uint32_t(v); break;
            default: *reinterpret_cast<volatile uint64_t *>(p) = v; break;
            }
            _mm_sfence();
        }
    usleep(20000);                                        // no load here: the link is not checked yet
    c = 'S';
    std::vector<uint8_t> snap(SNAP);
    if (!write_full(fd, &c, 1) || !read_full(fd, snap.data(), SNAP)) { printf("FAIL: snapshot\n"); return 1; }
    printf("U1 stores (CPU store -> amy's window -> rose's memory), per size: 64 offsets each\n");
    printf("  size   exact   not landed   partly landed   neighbours changed\n");
    t = 0;
    for (unsigned s : SIZES) {
        unsigned exact = 0, none = 0, part = 0, clob = 0;
        for (unsigned o = 0; o < 64; o++, t++) {
            const uint64_t base = ST_BASE + 128 * t;
            unsigned landed = 0, nb = 0;
            for (uint64_t i = base; i < base + 128; i++) {
                const bool tgt = i >= base + o && i < base + o + s;
                if (tgt) landed += snap[i] == vb(t, unsigned(i - base - o), i);
                else nb += snap[i] != pb(i);
            }
            if (landed == s && !nb) exact++;
            else if (!landed) none++;
            else if (landed < s) part++;
            if (nb) clob++;
        }
        printf("  %4u B  %5u   %10u   %13u   %18u\n", s, exact, none, part, clob);
        if (exact != 64) ok = false;
        n_exact += exact;
    }
    printf(ok ? "U1 STORES PASS (%u of 256 exact)\n" : "U1 STORES FAIL (%u of 256 exact)\n", n_exact);

    if (!ok) {
        printf("NO LOADS: the stores did not all land\nLOOM BYTES FAIL\n");
        c = 'D'; write_full(fd, &c, 1); read_full(fd, &c, 1); ::close(fd);
        loom_switch::release_window(t_qp, 1); loom_switch::release_window(t_qp, 2);
        t_qp.unmapUwin(); t_qp.connSync(true);
        return 1;
    }

    // U5: loads at the end of export 2
    printf("U5 loads at the end of export 2 (it ends at %#lx): exact read = the pattern, read to the line's end = all ones\n",
           (unsigned long) E2_LEN);
    struct L { uint64_t off; unsigned s; };
    for (const L &l : {L{E2_LEN - 1, 1}, L{E2_LEN - 2, 2}, L{E2_LEN - 4, 4}, L{0x1000, 4}, L{0xff8, 8}}) {
        const uint64_t got = load(u + W2_U + l.off, l.s), w = want(l.off, l.s);   // export 2 = pb(offset) too
        const uint64_t ones = l.s == 8 ? ~0ULL : ((1ULL << (8 * l.s)) - 1);
        const char *verdict = got == w ? "exact" : (got == ones ? "ALL ONES (read past the export)" : "WRONG");
        printf("  %u B at %#6lx: %#18lx  want %#18lx  %s\n", l.s, (unsigned long) l.off, (unsigned long) got,
               (unsigned long) w, verdict);
        if (got == w && l.off + l.s == E2_LEN) n_end++;
    }
    // U5 is reported, not failed: on the U280 the bridge presents a narrow load as a read to the line's end (12-04)
    printf("U5 LOADS %s (%u of 3 end-of-export loads exact)\n", n_end == 3 ? "EXACT" : "TO LINE END", n_end);

    // loads, values: every size at every offset
    printf("loads (amy's window -> rose's memory), every offset of a line\n");
    for (unsigned s : SIZES) {
        unsigned bad = 0;
        for (unsigned o = 0; o + s <= 64; o++) {
            const uint64_t at = LD_BASE + 64 * o + o;
            const uint64_t got = load(u + at, s), w = want(at, s);
            if (got == w) continue;
            if (++bad <= 16) {      // what came instead, and what two more loads of the same bytes return
                const uint64_t g2 = load(u + at, s), g3 = load(u + at, s);
                printf("    %u B at line %u byte %u: %#lx want %#lx (xor %#lx), again %s %s\n", s, o, o, (unsigned long) got, (unsigned long) w,
                       (unsigned long) (got ^ w), g2 == w ? "right" : g2 == got ? "the same" : "other", g3 == w ? "right" : g3 == got ? "the same" : "other");
            }
        }
        printf("  %u B: %u of %u wrong\n", s, bad, 65 - s);
        if (bad) ok = false;
    }

    bool ok_link = true;                                  // no load came back all ones
    // random loads: per bit of the line, how often it was read as 1 and as 0, and how often wrong
    if (rounds) {
        std::vector<uint64_t> n1(512), n0(512), w10(512), w01(512);
        uint64_t n = 0, bad = 0, shown = 0;
        bool dead = false;
        for (uint64_t q = 0; q < rounds && !dead; q++)
            for (unsigned k = 0; k < 4 && !dead; k++)
                for (unsigned o = 0; o + SIZES[k] <= 64; o++) {
                    const unsigned s = SIZES[k];
                    const uint64_t at = RND_BASE + 64 * (mix((q << 16) ^ (k << 8) ^ o ^ (1ULL << 60)) % RND_LINES) + o;
                    const uint64_t got = load(u + at, s);
                    uint64_t w = 0;
                    for (unsigned j = 0; j < s; j++) w |= uint64_t(rb(at + j)) << (8 * j);
                    n++;
                    for (unsigned j = 0; j < 8 * s; j++) {
                        const bool wb = w >> j & 1, gb = got >> j & 1;
                        (wb ? n1 : n0)[8 * o + j]++;
                        if (wb != gb) (wb ? w10 : w01)[8 * o + j]++;
                    }
                    if (got == w) continue;
                    bad++;
                    if (shown++ < 24) printf("    round %lu, %u B at byte %u: %#lx want %#lx (xor %#lx)\n", (unsigned long) q, s, o,
                                             (unsigned long) got, (unsigned long) w, (unsigned long) (got ^ w));
                    if (s == 8 && got == ~0ULL) { printf("    ALL ONES: stopped\n"); dead = true; ok_link = false; break; }
                }
        printf("random loads: %lu of %lu wrong (%lu rounds)\n", (unsigned long) bad, (unsigned long) n, (unsigned long) rounds);
        for (unsigned j = 0; j < 512; j++)
            if (w10[j] + w01[j])
                printf("  line bit %3u: a 1 read as 0 %lu of %lu, a 0 read as 1 %lu of %lu\n", j, (unsigned long) w10[j],
                       (unsigned long) n1[j], (unsigned long) w01[j], (unsigned long) n0[j]);
        if (bad) ok = false;
    }

    if (rounds && ok_link) {
        loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, false, 0, 0));
        std::vector<uint64_t> got(RND_LINES * 8), want(RND_LINES * 8);
        for (uint64_t i = 0; i < want.size(); i++) want[i] = mix((RND_BASE >> 3) + i);
        uint64_t w10 = 0, w01 = 0, before = 0, after = 0, lines = 0; std::vector<uint64_t> per(512);
        for (int q = 0; q < 8; q++) {
            _mm_mfence();
            read_lines(const_cast<uint8_t *>(u) + RND_BASE, got.data(), RND_LINES);
            for (uint64_t l = 0; l < RND_LINES; l++) {
                bool b = false;
                for (unsigned j = 0; j < 512; j++) {
                    auto bit = [&](int64_t n) { return want[8 * uint64_t(n) + j / 64] >> (j % 64) & 1; };
                    const uint64_t g = got[8 * l + j / 64] >> (j % 64) & 1;
                    if (g == bit(int64_t(l))) continue;
                    b = true; per[j]++; (g ? w01 : w10)++;
                    before += l > 0 && bit(int64_t(l) - 1) == g; after += l + 1 < RND_LINES && bit(int64_t(l) + 1) == g;
                }
                lines += b;
            }
        }
        printf("long reads: %lu of %lu lines wrong; a 1 read as 0 %lu times, a 0 read as 1 %lu times; the wrong bit equals the line before's %lu times, the line after's %lu times\n",
               (unsigned long) lines, (unsigned long) (8 * RND_LINES), (unsigned long) w10, (unsigned long) w01, (unsigned long) before, (unsigned long) after);
        for (unsigned j = 0; j < 512; j++) if (per[j]) printf("  line bit %3u: wrong %lu times\n", j, (unsigned long) per[j]);
        if (lines) ok = false;
    }

    const loom_switch::IngressCounters i1 = loom_switch::IngressCounters::read(t_qp);
    printf("probe (amy) ingress counters (deltas):\n");
    loom_switch::print_ingress_delta(i0, i1);
    c = 'D';
    write_full(fd, &c, 1);
    read_full(fd, &c, 1);
    ::close(fd);
    loom_switch::release_window(t_qp, 1);
    loom_switch::release_window(t_qp, 2);
    t_qp.unmapUwin();
    t_qp.connSync(true);
    printf(ok ? "LOOM BYTES PASS\n" : "LOOM BYTES FAIL\n");
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::string ip; bool mem = false; uint16_t port = 22500; uint64_t rounds = 0;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--mem") mem = true;
        else if (a == "--probe" && i + 1 < argc) ip = argv[++i];
        else if (a == "--port" && i + 1 < argc) port = uint16_t(atoi(argv[++i]));
        else if (a == "--rounds" && i + 1 < argc) rounds = strtoull(argv[++i], nullptr, 0);
        else { mem = false; ip.clear(); break; }
    }
    if (mem == !ip.empty()) { printf("usage: %s --mem [--port P] | --probe <mem host ip> [--port P] [--rounds N]\n", argv[0]); return 2; }
    return mem ? run_mem(port) : run_probe(ip, port, rounds);
}
