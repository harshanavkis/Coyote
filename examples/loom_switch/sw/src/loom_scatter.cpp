/**
 * loom_scatter - the write pattern of a GPU kernel, without a GPU (the lost beat in long GPU streams, HACC 2026-12-16)
 *
 * An MI210 that fills 64 MiB through the window hands over 256 B pieces in no particular order: ~262,000 rdma packets of
 * 256 B, nothing merged, the 16-packet ack window full ~96% of the time. After 1.7 such streams one 64 B beat was lost.
 * Here a CPU (or its DMA engines) writes the same shape, and the receiver checks every word of every round.
 *
 *   rose: loom_scatter --server [--port P]
 *   amy:  loom_scatter --client <rose ip> [--port P] --mode seq|scatter|dma [--threads T] [--ptq dev,dev,...]
 *                      [--rounds N] [--no-ping] [--magic never|only]
 *     seq      CPU stores in address order (packets fill to 4 KiB): the control
 *     scatter  CPU stores, 256 B pieces in a random order, new every round. T threads take the pieces in turn; with more
 *              than one, their lines interleave on PCIe and the packets come out as 64-256 B
 *     dma      PTDMA engines (ptdma_q, user mode) copy the 256 B pieces: 256 B bursts on PCIe, as the GPU's
 *   --magic  only rounds whose data never / always holds a beat that looks like a read request's header (magic_line)
 *   As gpu_net: first ping-pongs of 0 B - 64 KiB (2100 rounds each), then rounds of 64 MiB; every message ends with an
 *   8 B flag, which the receiver's CPU echoes through Loom. Stops at the first error.
 *
 * Every word names its place and round, so a wrong word tells where it was meant to go. "shift +1" = the line holds the
 * data of the line sent after it (exact for one thread; with more, "sent order" is only approximate).
 */
#include <arpa/inet.h>
#include <immintrin.h>
#include <netinet/tcp.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "ptq.hpp"

using namespace loom_switch;

namespace {

constexpr uint32_t MAGIC = 0x53434154;                          // "SCAT"
constexpr uint64_t DATA = 64ULL << 20, PG = 4096, STAGING = 1ULL << 20, PIECE = 256, MUL = 0x9E3779B97F4A7C15ULL;
using clk = std::chrono::steady_clock;

struct Hello { uint32_t magic, ctid; uint64_t staging_va, data_ref, flag_ref; };
struct Cmd { uint32_t op, scatter; uint64_t size, base, rounds; };     // op: 'L' rounds echoed, checked after the last; 'Q' quit
struct Res { uint64_t bad, timeout; };

double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
uint64_t seed_of(uint64_t round) { return 0x4c4f4f4d00000000ULL + round * 0x1000000000ULL; }
uint64_t pat(uint64_t word, uint64_t round) { return seed_of(round) ^ (word * MUL); }

// the order a round's pieces are written in; both sides compute it
std::vector<uint32_t> order_of(uint64_t n, uint64_t round, bool scatter) {
    std::vector<uint32_t> p(n);
    for (uint64_t i = 0; i < n; i++) p[i] = uint32_t(i);
    uint64_t x = round * MUL | 1;
    for (uint64_t i = n; scatter && i > 1; i--) {
        x ^= x << 13; x ^= x >> 7; x ^= x << 17;
        std::swap(p[i - 1], p[x % i]);
    }
    return p;
}

// the line after which a round's data looks like the header of an RDMA read request (bytes 0-1 = 45 02, byte 28 = 0c of a beat
// on the wire: lines follow 56 B of headers): hw/hdl/network/rdma/read_request_trimmer.sv tests payload beats too. -1 = none
int64_t magic_line(uint64_t round) {
    for (uint64_t l = 0; l < DATA / 64; l++)
        if ((pat(l * 8 + 1, round) & 0xffff) == 0x0245 && ((pat(l * 8 + 4, round) >> 32) & 0xff) == 0x0c) return int64_t(l);
    return -1;
}

bool io(int fd, void *p, size_t n, bool wr) {
    for (char *c = static_cast<char *>(p); n;) {
        const ssize_t k = wr ? ::write(fd, c, n) : ::read(fd, c, n);
        if (k <= 0) return false;
        c += k; n -= size_t(k);
    }
    return true;
}
template <class T> bool tx(int fd, T v) { return io(fd, &v, sizeof(v), true); }
template <class T> bool rx(int fd, T &v) { return io(fd, &v, sizeof(v), false); }

int tcp(const std::string &ip, uint16_t port) {
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port);
    int one = 1, fd = -1;
    if (ip.empty()) {
        const int l = ::socket(AF_INET, SOCK_STREAM, 0);
        ::setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        a.sin_addr.s_addr = INADDR_ANY;
        if (!::bind(l, reinterpret_cast<sockaddr *>(&a), sizeof(a)) && !::listen(l, 1)) fd = ::accept(l, nullptr, nullptr);
        ::close(l);
    } else {
        ::inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
        for (int i = 0; i < 300; i++) {
            fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (!::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a))) break;
            ::close(fd); fd = -1; usleep(100000);
        }
    }
    if (fd >= 0) ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return fd;
}

const std::pair<uint32_t, const char *> WORDS[] = {
    {ING_BURSTS, "bursts"}, {ING_PKT_RDMA, "rdma packets"}, {ING_STORES, "stores"}, {ING_DROPS, "bursts dropped"},
    {105, "bursts 1 line"}, {106, "bursts 2-4"}, {107, "bursts >4"}, {TX_ACKS, "tx acks"}, {67, "unacked now"},
    {TX_WINFULL, "window-full cycles"}, {TX_REQWAIT, "sq_wr wait"}, {CYC, "cycles"}, {RX_FWD, "rx fwd"}, {RX_DROP, "rx drop"},
    {26, "rx orphan"}, {RX_FIFO_FULL, "rx fifo full"}, {RX_BP, "rx bp"}, {47, "rx requests"}, {112, "rx bulk"}, {113, "rx masked"},
    {114, "rx packets dropped"}};
using Cnt = std::map<uint32_t, uint64_t>;
Cnt counters(coyote::cThread &q) { Cnt c; for (auto &w : WORDS) c[w.first] = csr_read(q, w.first); return c; }
void show(const char *who, const char *when, const Cnt &c) {
    printf("%s counters %s:", who, when);
    for (auto &w : WORDS) printf(" %s %lu;", w.second, (unsigned long) c.at(w.first));
    printf("\n");
}

uint64_t wrong(const uint64_t *d, uint64_t words, uint64_t round) {
    uint64_t bad = 0;
    for (uint64_t i = 0; i < words; i++) bad += d[i] != pat(i, round);
    return bad;
}

// where the wrong words came from
void decode(const uint64_t *d, uint64_t words, uint64_t round, bool scatter) {
    uint64_t inv = 1;
    for (int k = 0; k < 6; k++) inv *= 2 - MUL * inv;
    const uint64_t lines = words / 8, per = std::min<uint64_t>(PIECE / 64, lines), n = lines / per;
    const std::vector<uint32_t> ord = order_of(n, round, scatter);
    std::vector<uint32_t> rank(n);
    for (uint64_t k = 0; k < n; k++) rank[ord[k]] = uint32_t(k);
    auto sent = [&](uint64_t line) { return uint64_t(rank[line / per]) * per + line % per; };     // position in the sent order
    uint64_t old = 0, moved = 0, other = 0, first = ~0ULL, last = 0;
    std::map<int64_t, uint64_t> shift;
    std::vector<std::pair<uint64_t, uint64_t>> hit;      // (sent position, line) of wrong lines
    for (uint64_t i = 0; i < words; i++) {
        if (d[i] == pat(i, round)) continue;
        const uint64_t l = i / 8, s = sent(l);
        first = std::min(first, s); last = std::max(last, s);
        if (hit.empty() || hit.back().second != l) hit.push_back({s, l});
        if (d[i] == pat(i, round - 1) || d[i] == 0) { old++; continue; }
        const uint64_t src = (d[i] ^ seed_of(round)) * inv;
        if (src >= words) { other++; continue; }
        moved++; shift[int64_t(sent(src / 8)) - int64_t(s)]++;
    }
    printf("server: wrong words: %lu never written, %lu hold another place's data of this round, %lu unknown; wrong lines %zu, in sent order "
           "from line %lu (%.1f%%) to %lu (%.1f%%) of %lu\n", (unsigned long) old, (unsigned long) moved, (unsigned long) other, hit.size(),
           (unsigned long) first, 100.0 * double(first) / double(lines), (unsigned long) last, 100.0 * double(last) / double(lines), (unsigned long) lines);
    // the lost beat itself: a line whose data is nowhere in the buffer (word 0 names it)
    std::vector<bool> seen(lines);
    for (uint64_t l = 0; l < lines; l++) { const uint64_t w = (d[l * 8] ^ seed_of(round)) * inv; if (w < words && w % 8 == 0) seen[w / 8] = true; }
    uint64_t lost = 0;
    for (uint64_t l = 0; l < lines; l++) if (!seen[l] && lost++ < 12)
        printf("server:   line %lu (offset %#lx, sent line %lu) is nowhere; its place holds %s\n", (unsigned long) l, (unsigned long) (l * 64), (unsigned long) sent(l),
               d[l * 8] == pat(l * 8, round - 1) || !d[l * 8] ? "old data" : "another line's data");
    printf("server: %lu lines are nowhere\n", (unsigned long) lost);
    if (FILE *o = fopen("/tmp/loom_scatter_dump.bin", "w")) { fwrite(d, 8, words, o); fclose(o); printf("server: buffer saved to /tmp/loom_scatter_dump.bin, round %lu\n", (unsigned long) round); }
    std::vector<std::pair<uint64_t, int64_t>> top;
    for (auto &s : shift) top.push_back({s.second, s.first});
    std::sort(top.rbegin(), top.rend());
    for (size_t i = 0; i < top.size() && i < 6; i++) printf("server:   shift %+ld in sent order: %lu words\n", (long) top[i].second, (unsigned long) top[i].first);
    std::sort(hit.begin(), hit.end());
    for (size_t i = 0; i < hit.size() && i < 16; i++) {
        const uint64_t l = hit[i].second, w = d[l * 8], src = (w ^ seed_of(round)) * inv;
        if (src < words) printf("server:   sent line %lu (line %lu) holds line %lu word %lu\n", (unsigned long) hit[i].first, (unsigned long) l, (unsigned long) (src / 8), (unsigned long) (src % 8));
        else             printf("server:   sent line %lu (line %lu) holds %#lx (%s)\n", (unsigned long) hit[i].first, (unsigned long) l, (unsigned long) w, w == pat(l * 8, round) ? "word 0 is right" : w == pat(l * 8, round - 1) ? "last round's" : "unknown");
    }
}

int server(uint16_t port) {
    coyote::cThread q(0, getpid()), t(0, getpid());
    printf("server: waiting on port %u\n", port);
    void *st = q.initRDMA(STAGING, port);
    if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    auto *d = static_cast<uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, DATA}));
    auto *f = static_cast<volatile uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG}));
    memset(d, 0, DATA); *f = 0;
    program_export(q, 1, t.getCtid(), d, DATA);
    program_export(q, 2, t.getCtid(), const_cast<uint64_t *>(f), PG);
    const int fd = tcp("", uint16_t(port + 1));
    Hello h{};
    if (fd < 0 || !tx(fd, Hello{MAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), export_ref(1), export_ref(2)}) || !rx(fd, h) || h.magic != MAGIC) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, 0, h.ctid);
    q.mapUwin(PG);
    tx(fd, char(1));
    show("server", "at start", counters(q));
    bool ok = true;
    for (Cmd c{}; rx(fd, c) && c.op != 'Q';) {
        tx(fd, char(1));
        Res r{0, 0};
        uint64_t v = c.base;
        while (v < c.base + c.rounds && !r.timeout) {
            v++;
            const auto a = clk::now();
            for (uint64_t n = 0; *f != v && !r.timeout;) if (!(++n & 0xffff)) r.timeout = us(a, clk::now()) > 8e6;
            if (!r.timeout) q.uwinWrite(0, &v, 8);
        }
        r.bad = wrong(d, c.size / 8, v);
        if (r.bad || r.timeout) {
            ok = false;
            printf("server: size %lu round %lu: wrong words %lu%s, flag %lu\n", (unsigned long) c.size, (unsigned long) v, (unsigned long) r.bad, r.timeout ? ", NO FLAG in 8 s" : "", (unsigned long) *f);
            usleep(200000);
            const uint64_t again = wrong(d, c.size / 8, v);
            printf("server: 200 ms later: wrong words %lu%s\n", (unsigned long) again, again < r.bad ? " (some data was only late)" : "");
            show("server", "at the failure", counters(q));
            if (again) decode(d, c.size / 8, v, c.scatter);
        }
        tx(fd, r);
    }
    show("server", "at the end", counters(q));
    q.unmapUwin(); release_window(q, 1); release_export(q, 1); release_export(q, 2);
    printf("SCATTER SERVER %s\n", ok ? "DONE" : "FAIL");
    return ok ? 0 : 1;
}

struct Sender {
    char *w = nullptr;                                   // the window
    bool scatter = false;
    int threads = 1;
    std::vector<std::unique_ptr<ptq::Queue>> eng;        // dma mode
    std::vector<uint32_t> hs, hw;
    uint64_t *src = nullptr;

    static void piece(char *dst, uint64_t word, uint64_t words, uint64_t s) {
        uint64_t x = word * MUL;
        for (uint64_t i = 0; i < words; i += 4, x += 4 * MUL, dst += 32)
            _mm256_stream_si256(reinterpret_cast<__m256i *>(dst), _mm256_set_epi64x(int64_t(s ^ (x + 3 * MUL)), int64_t(s ^ (x + 2 * MUL)), int64_t(s ^ (x + MUL)), int64_t(s ^ x)));
    }
    template <class F> void parallel(int n, F f) {
        std::vector<std::thread> p;
        for (int i = 1; i < n; i++) p.emplace_back(f, i);
        f(0);
        for (auto &t : p) t.join();
    }
    // one message of size bytes for this round; returns when its last store has left (the engines are done)
    void fill(uint64_t size, uint64_t round) {           // the source in host memory, before the clock starts
        if (!eng.empty()) parallel(4, [&](int t) { for (uint64_t i = size / 32 * uint64_t(t); i < size / 32 * uint64_t(t + 1); i++) src[i] = pat(i, round); });
    }
    void put(uint64_t size, uint64_t round, const std::vector<uint32_t> &ord) {
        if (!size) return;
        const uint64_t len = std::min(size, PIECE), n = ord.size(), T = eng.empty() ? uint64_t(threads) : eng.size();
        parallel(int(std::min(T, n)), [&](int t) {
            if (eng.empty()) {
                for (uint64_t k = uint64_t(t); k < n; k += T) piece(w + ord[k] * len, ord[k] * len / 8, len / 8, seed_of(round));
                _mm_sfence();
                return;
            }
            ptq::Queue &q = *eng[size_t(t)];
            ptq_copy c[16]; uint32_t m = 0;
            for (uint64_t k = uint64_t(t); k < n; k += T) {
                c[m++] = {hs[size_t(t)], hw[size_t(t)], ord[k] * len, ord[k] * len, len};
                if (m == 16) { q.submit(c, m); m = 0; }
            }
            if (m) q.submit(c, m);
            for (const auto a = clk::now(); !q.done(q.seq());) if (us(a, clk::now()) > 5e6) { printf("FAIL: engine %d not done after 5 s\n", t); fflush(stdout); _exit(1); }
        });
    }
};

int client(const std::string &ip, uint16_t port, const std::string &mode, int threads, const std::string &devs, uint64_t rounds, bool ping, const std::string &magic) {
    coyote::cThread q(0, getpid()), t(0, getpid());
    void *st = q.initRDMA(STAGING, port, ip.c_str());
    if (!st) { printf("FAIL: initRDMA\n"); return 1; }
    auto *echo = static_cast<volatile uint64_t *>(t.getMem({coyote::CoyoteAllocType::HPF, PG}));
    *echo = 0;
    program_export(q, 2, t.getCtid(), const_cast<uint64_t *>(echo), PG);
    const int fd = tcp(ip, uint16_t(port + 1));
    Hello h{}; char go;
    if (fd < 0 || !rx(fd, h) || h.magic != MAGIC || !tx(fd, Hello{MAGIC, uint32_t(t.getCtid()), reinterpret_cast<uint64_t>(st), 0, export_ref(2)})) { printf("FAIL: hello\n"); return 1; }
    csr_write(q, RDMA_STAGING_VA, h.staging_va);
    program_window(q, 1, true, q.getCtid(), reinterpret_cast<void *>(h.data_ref), DATA, 0, h.ctid);
    program_window(q, 2, true, q.getCtid(), reinterpret_cast<void *>(h.flag_ref), PG, DATA, h.ctid);
    Sender s;
    s.w = static_cast<char *>(q.mapUwin(DATA + PG)); s.scatter = mode != "seq"; s.threads = threads;
    if (mode == "dma") {
        s.src = static_cast<uint64_t *>(mmap(nullptr, DATA, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE | (21 << MAP_HUGE_SHIFT), -1, 0));
        if (s.src == MAP_FAILED) { perror("FAIL: source buffer"); return 1; }
        for (size_t a = 0, b; a < devs.size(); a = b + 1) {
            b = std::min(devs.find(',', a), devs.size());
            s.eng.emplace_back(new ptq::Queue(devs.substr(a, b - a)));
            if (!s.eng.back()->enable_user()) { printf("FAIL: no user mode on %s\n", devs.substr(a, b - a).c_str()); return 1; }
            s.hs.push_back(s.eng.back()->reg_host(s.src, DATA)); s.hw.push_back(s.eng.back()->reg_uwin());
        }
        if (s.eng.empty()) { printf("FAIL: --mode dma needs --ptq\n"); return 1; }
    }
    if (!rx(fd, go)) return 1;
    show("client", "at start", counters(q));
    uint64_t base = 1000; bool ok = true;
    // one command: rounds messages of size bytes, each echoed; the time of the last
    auto run = [&](uint64_t size, uint64_t n, double *ms) {
        Res r{1, 1};
        if (!tx(fd, Cmd{'L', s.scatter, size, base, n}) || !rx(fd, go)) return r;
        bool to = false;
        for (uint64_t k = 0; k < n && !to; k++) {
            const uint64_t v = ++base;
            const auto ord = order_of(size ? std::max<uint64_t>(size / PIECE, 1) : 0, v, s.scatter);
            s.fill(size, v);
            const auto a = clk::now();
            s.put(size, v, ord);
            q.uwinWrite(DATA, &v, 8);
            while (*echo != v && !to) to = us(a, clk::now()) > 9e6;
            *ms = us(a, clk::now()) / 1e3;
        }
        if (!rx(fd, r)) r = {1, 1};
        r.timeout |= to;
        return r;
    };
    double ms = 0;
    if (ping) for (uint64_t sz : {0ULL, 64ULL, 256ULL, 1024ULL, 4096ULL, 16384ULL, 65536ULL}) {
        if (!ok) break;
        const Res r = run(sz, 2100, &ms);
        ok = !r.bad && !r.timeout;
        printf("%s ping %6lu B x 2100: wrong words %lu%s\n", ok ? "ok  " : "FAIL", (unsigned long) sz, (unsigned long) r.bad, r.timeout ? " TIMEOUT" : "");
    }
    const Cnt c0 = counters(q);
    double wait = 0, tot = 0; uint64_t k = 0, pmin = ~0ULL, pmax = 0;
    while (k < rounds && ok) {
        while (!magic.empty() && (magic_line(base + 1) >= 0) != (magic == "only")) base++;
        if (magic == "only") printf("round %lu's data looks like a read request after line %ld\n", (unsigned long) base + 1, (long) magic_line(base + 1));
        const uint64_t p = csr_read(q, ING_PKT_RDMA), y = csr_read(q, CYC), x = csr_read(q, TX_WINFULL);
        const Res r = run(DATA, 1, &ms);
        const uint64_t np = csr_read(q, ING_PKT_RDMA) - p, cyc = csr_read(q, CYC) - y, full = csr_read(q, TX_WINFULL) - x;
        (void) cyc; k++;
        ok = !r.bad && !r.timeout;
        tot += ms; wait += double(full); pmin = std::min(pmin, np); pmax = std::max(pmax, np);
        if (!ok || k <= 2 || k % 50 == 0 || k == rounds)
            printf("%s round %lu: 64 MiB in %.1f ms, %.2f GB/s; %lu packets (avg %lu B), window full %.0f%% of the time; wrong words %lu%s\n", ok ? "ok  " : "FAIL", (unsigned long) k,
                   ms, double(DATA) / ms / 1e6, (unsigned long) np, (unsigned long) (np ? DATA / np : 0), double(full) / (ms * 250e3) * 100, (unsigned long) r.bad, r.timeout ? " TIMEOUT" : "");
    }
    const Cnt c1 = counters(q);
    if (k) {
        printf("%lu rounds: packets a round %lu-%lu, window full %.0f%% of the time, %.2f GB/s; bursts of 1 line %lu, 2-4 lines %lu, more %lu\n", (unsigned long) k, (unsigned long) pmin, (unsigned long) pmax,
               wait / (tot * 250e3) * 100, double(k) * double(DATA) / tot / 1e6, (unsigned long) (c1.at(105) - c0.at(105)), (unsigned long) (c1.at(106) - c0.at(106)), (unsigned long) (c1.at(107) - c0.at(107)));
    }
    show("client", "at the end", c1);
    tx(fd, Cmd{'Q', 0, 0, 0, 0});
    for (size_t i = 0; i < s.eng.size(); i++) { s.eng[i]->unreg(s.hs[i]); s.eng[i]->unreg(s.hw[i]); }
    s.eng.clear();
    q.unmapUwin(); release_window(q, 1); release_window(q, 2); release_export(q, 2);
    printf("LOOM SCATTER %s (%s, %lu rounds)\n", ok ? "PASS" : "FAIL", mode.c_str(), (unsigned long) k);
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::string ip, mode = "scatter", devs, magic; bool srv = false, ping = true; int threads = 1; uint64_t rounds = 10; uint16_t port = 19300;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i]; const bool more = i + 1 < argc;
        if (a == "--server") srv = true;
        else if (a == "--no-ping") ping = false;
        else if (a == "--client" && more) ip = argv[++i];
        else if (a == "--port" && more) port = uint16_t(atoi(argv[++i]));
        else if (a == "--mode" && more) mode = argv[++i];
        else if (a == "--threads" && more) threads = std::max(1, atoi(argv[++i]));
        else if (a == "--magic" && more) magic = argv[++i];
        else if (a == "--ptq" && more) devs = argv[++i];
        else if (a == "--rounds" && more) rounds = strtoull(argv[++i], nullptr, 0);
        else { fprintf(stderr, "unknown or incomplete option %s (usage at the top of loom_scatter.cpp)\n", a.c_str()); return 2; }
    }
    if (srv == !ip.empty() || (mode != "seq" && mode != "scatter" && mode != "dma") || (!magic.empty() && magic != "never" && magic != "only")) { fprintf(stderr, "usage at the top of loom_scatter.cpp\n"); return 2; }
    try { return srv ? server(port) : client(ip, port, mode, threads, devs, rounds, ping, magic); }
    catch (const std::exception &e) { printf("FAIL: %s\n", e.what()); return 1; }
}
