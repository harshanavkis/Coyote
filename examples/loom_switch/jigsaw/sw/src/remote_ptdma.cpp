/**
 * remote_ptdma - Jigsaw on Loom, bare metal: drive a PCIe device on another host through Loom windows only.
 *
 * The device is an AMD PTDMA engine on rose (0000:e8:00.2). amy runs its driver as a user-space program: the
 * driver's register accesses are loads and stores into amy's Loom window, which rose's switch turns into reads and
 * writes of PTDMA's BAR; PTDMA's DMA goes peer-to-peer into rose's Loom window, which lands in (or reads from) a
 * buffer on amy. No software on either host between setup and teardown.
 *
 *   rose: remote_ptdma --dev [--pci BDF] [--iova X] [--mb L] [--port P] [--ra on|off]
 *   amy:  remote_ptdma --drv <rose ip> [--mb L] [--port P] [--phases regs,lat,order,bw] [--sizes a,b,..]
 *                      [--iters N] [--bw-iters N] [--batch K] [--order-size S] [--raw-iters N] [--w32]
 *                      (--w32: register writes as 4 B stores, as the stock driver; needs masked writes, step 1)
 *   either side: --ord-quiet G (this switch's loom_rd turns wait for G quiet bus cycles), --ord-delay D (this switch's
 *   loom_rx holds answers D cycles after their writes completed): ORD_CTL, jigsaw DESIGN.md U4 / U2
 *   rose (--dev, --dev --vm): --ra-drain = read-ahead's old start rule (RD_CTL[10], loom_switch DESIGN.md 28)
 *   rose alone: remote_ptdma --selftest [--pci BDF] [--iova X]       (PTDMA's DMA into DRAM and the uwin)
 *               remote_ptdma --irq [--pci BDF] [--iova X] [--iters N] (its MSI-X entry pointed at our own address)
 *   rose for a VM on amy: remote_ptdma --dev --vm [--pci BDF] [--port P] [--ra on|off]   (amy: loom_vfu)
 *
 * --dev (control path only, then idle until the driver is done):
 *   1. VFIO: the function must already be bound to vfio-pci (the run script does it). Type1 container, memory +
 *      bus master on, PTDMA's global init and the queue's interrupt-status clear as 4 B writes through vfio (the
 *      stock pt_core_init sequence; these registers share 8 B words with registers we do not know).
 *   2. IOMMU: IOVA [X, X + L) -> rose's uwin [0, L) (VFIO_IOMMU_MAP_DMA of the uwin mapping), so a PTDMA DMA to
 *      X + o is a peer-to-peer access of uwin offset o.
 *   3. Loom: BAR2 as a dma-buf (exported by Loom's driver, cThread::exportPciBar; the hosts' kernel 6.18 has no
 *      VFIO_DEVICE_FEATURE_DMA_BUF) imported into the switch's MMU = export 1 (R);
 *      window 1 = uwin [0, L) -> amy's export 1 (E); this switch answers amy's gets (register reads).
 * --drv:
 *   amy's buffer E (L bytes, 2 MiB pages) = export 1: ring at 0 (128 x 32 B), flag line at 0x1000, flag source at
 *   0x1040, src at 1 MiB, dst at L/2. Window 1 = uwin [0, BAR2 size) -> R: the register window. Read-ahead off here.
 *   Every register write is one aligned 8 B store (pairs, as ptdma_q pair8=1); reads are 4 B loads.
 *   Descriptors carry IOVAs X + offset into E. Completion = the head register (polled), as ptdma_q.
 * Phases (amy): regs  register values vs rose's local view, queue init by pairs, write+read-back race, load latency
 *               lat   one copy per doorbell: doorbell -> head done; the copy's last word checked at once
 *                     ("head ahead of data" = the head said done before the data landed)
 *               order copy + 8 B flag per doorbell; a poller checks each flag's data when the flag appears
 *               bw    K copies per doorbell, GB/s
 *               wr    device -> host: rose's own memory -> amy's (only writes cross Loom), one copy and K per doorbell
 *               rd    host -> device: amy's memory -> rose's own (only reads cross Loom; rose checks its memory)
 */
#include <arpa/inet.h>
#include <fcntl.h>
#include <immintrin.h>
#include <linux/vfio.h>
#include <netinet/in.h>
#include <poll.h>
#include <cpuid.h>
#include <linux/kvm.h>
#include <pthread.h>
#include <signal.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <x86intrin.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "vm_proto.hpp"

namespace {

using clk = std::chrono::steady_clock;
constexpr uint32_t MAGIC = 0x4a49474c;                 // "JIGL"
constexpr uint64_t STAGING_SIZE = 1ULL << 20;
uint64_t g_ord = 0;                                  // ORD_CTL for this switch (--ord-quiet, --ord-delay; jigsaw U4/U2)
bool g_ra_drain = false;                              // --ra-drain: RD_CTL[10], read-ahead's old start rule (DESIGN.md 28)
constexpr uint64_t PATTERN = 0x5054444d00000000ULL;
constexpr uint64_t POISON  = 0xa5a5a5a5a5a5a5a5ULL;

// PTDMA (drivers/dma/amd/ptdma, as ptdma_q.c): BAR2, queue registers at 0x1000
constexpr int      PT_BAR = 2;
constexpr uint32_t G_PRIO = 0x0, G_REQID = 0x4, G_TIMEOUT = 0x8, G_CONFIG = 0x1120, G_CLKGATE = 0x6004;
constexpr uint32_t Q = 0x1000;
constexpr uint32_t Q_CONTROL = Q + 0x0, Q_TAIL = Q + 0x4, Q_HEAD = Q + 0x8, Q_INT_EN = Q + 0xC,
                   Q_INT_STATUS = Q + 0x10, Q_STATUS = Q + 0x100, Q_INT_STATUS_RD = Q + 0x104;
constexpr uint32_t CMD_Q_RUN = 1, CMD_Q_HALT = 2, SUPPORTED_INTERRUPTS = 0x3;
constexpr uint32_t DESC_DW0 = 0x500012;                // passthru engine 5, eom, ioc (as the stock driver)
constexpr uint32_t QLEN = 128;
constexpr uint32_t REG_OFFS[7] = {Q_CONTROL, Q_TAIL, Q_HEAD, Q_INT_EN, Q_INT_STATUS, Q_STATUS, Q_INT_STATUS_RD};
constexpr const char *REG_NAMES[7] = {"Q_CONTROL", "Q_TAIL_LO", "Q_HEAD_LO", "Q_INT_ENABLE", "Q_INT_STATUS",
                                      "Q_STATUS", "Q_INT_STATUS_RD"};
struct Desc { uint32_t dw0, length, src_lo, dw3, dst_lo, dw5, rsvd1, rsvd2; };

// amy's buffer E
constexpr uint64_t E_RING = 0, E_FLAG = 0x1000, E_FLAGSRC = 0x1040, E_SRC = 1ULL << 20;

struct DevHello {
    uint32_t magic, ctid; uint64_t r_ref, bar_size, iova, len, staging_va; uint32_t regs[7], ra_off;
    uint64_t ring_ref, ring_iova;     // --ring local: the ring in rose's memory (export 2, this IOVA); 0 = ring in E
    uint64_t loc_iova, loc_len;       // rose's own buffer (the device side's memory): [0, len/2) pattern = wr's source,
                                      // [len/2, len) rd's destination (checked by rose on request)
};
constexpr uint64_t LOC_LEN = 64ULL << 20, LOC_HALF = LOC_LEN / 2;
struct Req { uint64_t off, len; };    // amy -> rose: 'P' poison / 'C' check (vs pat from off) [off, off + len) of LOC
struct DrvHello { uint32_t magic, ctid; uint64_t e_ref, len, staging_va; };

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
int connect_or_accept(const std::string &ip, uint16_t port) {
    int fd = -1;
    if (ip.empty()) {
        int lfd = ::socket(AF_INET, SOCK_STREAM, 0), one = 1;
        ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_addr.s_addr = INADDR_ANY; a.sin_port = htons(port);
        if (::bind(lfd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0 || ::listen(lfd, 1) < 0) return -1;
        fd = ::accept(lfd, nullptr, nullptr);
        ::close(lfd);
    } else {
        for (int i = 0; i < 600 && fd < 0; i++) {
            fd = ::socket(AF_INET, SOCK_STREAM, 0);
            sockaddr_in a{};
            a.sin_family = AF_INET; a.sin_port = htons(port);
            ::inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
            if (::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0) { ::close(fd); fd = -1; usleep(100000); }
        }
    }
    return fd;
}
uint64_t pat(uint64_t off) { return PATTERN ^ off; }
double us(clk::time_point a, clk::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, size_t(p * double(v.size())))];
}
std::vector<uint64_t> parse_list(const char *s) {
    std::vector<uint64_t> v;
    for (char *p = const_cast<char *>(s); *p;) { v.push_back(strtoull(p, &p, 0)); if (*p == ',') p++; }
    return v;
}

// Loom counters worth printing after a run (loom_switch.hpp words)
struct Counters {
    loom_switch::IngressCounters ing;
    uint64_t rd[14], get[8], rx_drop, ord[3];
    static Counters read(coyote::cThread &t) {
        Counters c;
        c.ing = loom_switch::IngressCounters::read(t);
        for (int i = 0; i < 14; i++) c.rd[i] = loom_switch::csr_read(t, loom_switch::RD_READS + i);
        for (int i = 0; i < 8; i++) c.get[i] = loom_switch::csr_read(t, loom_switch::GET_SENT + i);
        c.rx_drop = loom_switch::csr_read(t, loom_switch::RX_DROP);
        for (int i = 0; i < 3; i++) c.ord[i] = loom_switch::csr_read(t, loom_switch::ORD_CNT + i);
        return c;
    }
};
void print_counters(const char *who, const Counters &a, const Counters &b) {
    static const char *RD[14] = {"reads taken", "reads answered", "reads failed (all ones)", "  of them far-side rejects",
                                 "read slot wait cycles", "stray completions", "answer lines", "ra reads", "ra blocks",
                                 "ra starts", "ra drop: read", "ra drop: store landed", "ra drop: packet landed",
                                 "ra drop: uwin write"};
    static const char *GET[8] = {"gets sent", "(137)", "responder jobs", "responder errors", "responder packets",
                                 "responder completions", "responder wait cycles", "responder starve cycles"};
    printf("%s Loom counters (deltas):\n", who);
    loom_switch::print_ingress_delta(a.ing, b.ing);
    for (int i = 0; i < 14; i++) if (b.rd[i] != a.rd[i]) printf("    %-24s %lu\n", RD[i], (unsigned long) (b.rd[i] - a.rd[i]));
    for (int i = 0; i < 8; i++) if (b.get[i] != a.get[i] && i != 1) printf("    %-24s %lu\n", GET[i], (unsigned long) (b.get[i] - a.get[i]));
    if (b.rx_drop != a.rx_drop) printf("    %-24s %lu\n", "rx drops", (unsigned long) (b.rx_drop - a.rx_drop));
    static const char *ORD[3] = {"turns with the bus busy", "turn quiet-wait cycles", "release delay cycles"};
    for (int i = 0; i < 3; i++) if (b.ord[i] != a.ord[i]) printf("    %-24s %lu\n", ORD[i], (unsigned long) (b.ord[i] - a.ord[i]));
}

// ============================================================================ rose: the device's host
struct Vfio {
    int container = -1, group = -1, dev = -1;
    uint64_t bar_off = 0, bar_size = 0, cfg_off = 0;
    bool is_ptdma = false;                             // 1022:1498: PT_BAR holds PTDMA's registers
    std::vector<std::pair<uint64_t, uint64_t>> maps;   // {iova, len}

    uint32_t rd32(uint32_t off) const {
        uint32_t v = 0xffffffff;
        if (pread(dev, &v, 4, off_t(bar_off + off)) != 4) printf("vfio: BAR read at %#x failed\n", off);
        return v;
    }
    void wr32(uint32_t off, uint32_t v) const {
        if (pwrite(dev, &v, 4, off_t(bar_off + off)) != 4) printf("vfio: BAR write at %#x failed\n", off);
    }
    bool open(const std::string &bdf, bool need_pt_bar = true) {   // need_pt_bar = false: any device (--vm)
        char buf[512];
        const ssize_t n = readlink(("/sys/bus/pci/devices/" + bdf + "/iommu_group").c_str(), buf, sizeof(buf) - 1);
        if (n <= 0) { printf("FAIL: no IOMMU group for %s\n", bdf.c_str()); return false; }
        buf[n] = 0;
        const std::string grp = std::string(buf).substr(std::string(buf).rfind('/') + 1);
        container = ::open("/dev/vfio/vfio", O_RDWR);
        group = ::open(("/dev/vfio/" + grp).c_str(), O_RDWR);
        if (container < 0 || group < 0) { printf("FAIL: open /dev/vfio/vfio or /dev/vfio/%s (bound to vfio-pci?)\n", grp.c_str()); return false; }
        if (ioctl(container, VFIO_GET_API_VERSION) != VFIO_API_VERSION ||
            !ioctl(container, VFIO_CHECK_EXTENSION, VFIO_TYPE1v2_IOMMU)) { printf("FAIL: no VFIO type1v2\n"); return false; }
        vfio_group_status st{}; st.argsz = sizeof(st);
        if (ioctl(group, VFIO_GROUP_GET_STATUS, &st) || !(st.flags & VFIO_GROUP_FLAGS_VIABLE)) {
            printf("FAIL: VFIO group %s not viable (another device in it is not bound to vfio-pci)\n", grp.c_str()); return false;
        }
        if (ioctl(group, VFIO_GROUP_SET_CONTAINER, &container) || ioctl(container, VFIO_SET_IOMMU, VFIO_TYPE1v2_IOMMU)) {
            printf("FAIL: VFIO container / type1 IOMMU: %s\n", strerror(errno)); return false;
        }
        dev = ioctl(group, VFIO_GROUP_GET_DEVICE_FD, bdf.c_str());
        if (dev < 0) { printf("FAIL: VFIO device fd: %s\n", strerror(errno)); return false; }
        vfio_region_info ri{}; ri.argsz = sizeof(ri); ri.index = VFIO_PCI_BAR0_REGION_INDEX + PT_BAR;
        if (ioctl(dev, VFIO_DEVICE_GET_REGION_INFO, &ri)) { printf("FAIL: BAR%d region info\n", PT_BAR); return false; }
        bar_off = ri.offset; bar_size = ri.size;
        vfio_region_info ci{}; ci.argsz = sizeof(ci); ci.index = VFIO_PCI_CONFIG_REGION_INDEX;
        if (ioctl(dev, VFIO_DEVICE_GET_REGION_INFO, &ci)) { printf("FAIL: config region info\n"); return false; }
        cfg_off = ci.offset;
        uint16_t cmd = 0, id[2] = {0, 0};
        if (pread(dev, id, 4, off_t(cfg_off)) != 4 || pread(dev, &cmd, 2, off_t(cfg_off + 4)) != 2) { printf("FAIL: config read\n"); return false; }
        is_ptdma = id[0] == 0x1022 && id[1] == 0x1498 && bar_size >= 0x7000;
        cmd |= 0x6;                                   // memory space + bus master
        if (pwrite(dev, &cmd, 2, off_t(cfg_off + 4)) != 2) { printf("FAIL: config write\n"); return false; }
        pread(dev, &cmd, 2, off_t(cfg_off + 4));
        printf("vfio: %s group %s, BAR%d %lu B, command %#x\n", bdf.c_str(), grp.c_str(), PT_BAR,
               (unsigned long) bar_size, cmd);
        return !need_pt_bar || is_ptdma;
    }
    // PTDMA's global init (pt_core_init) and the queue's interrupt-status clear, 4 B each; queue stopped
    void init_ptdma() const {
        wr32(G_CONFIG, 1);                // CMD_CONFIG_VHB_EN
        wr32(G_PRIO, 0x6);                // CMD_QUEUE_PRIO
        wr32(G_TIMEOUT, 0);
        wr32(G_CLKGATE, 0x1001);          // CMD_CLK_GATE_CONFIG
        wr32(G_REQID, 0);
        wr32(Q_INT_EN, 0);
        wr32(Q_CONTROL, 0);
        (void) rd32(Q_INT_STATUS_RD);
        (void) rd32(Q_STATUS);
        wr32(Q_INT_STATUS, SUPPORTED_INTERRUPTS);
    }
    bool map_dma(void *vaddr, uint64_t iova_, uint64_t len_) {
        vfio_iommu_type1_dma_map m{};
        m.argsz = sizeof(m); m.flags = VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE;
        m.vaddr = reinterpret_cast<uint64_t>(vaddr); m.iova = iova_; m.size = len_;
        if (ioctl(container, VFIO_IOMMU_MAP_DMA, &m)) { printf("FAIL: VFIO_IOMMU_MAP_DMA iova %#lx: %s\n", (unsigned long) iova_, strerror(errno)); return false; }
        maps.push_back({iova_, len_});
        return true;
    }
    void unmap_all() {
        for (auto &m : maps) {
            vfio_iommu_type1_dma_unmap u{}; u.argsz = sizeof(u); u.iova = m.first; u.size = m.second;
            if (ioctl(container, VFIO_IOMMU_UNMAP_DMA, &u)) printf("vfio: unmap failed: %s\n", strerror(errno));
        }
        maps.clear();
    }
    void close_all() {
        unmap_all();
        if (dev >= 0) {
            if (is_ptdma) wr32(Q_CONTROL, 0);
            uint16_t cmd = 0;
            pread(dev, &cmd, 2, off_t(cfg_off + 4)); cmd &= uint16_t(~0x4); pwrite(dev, &cmd, 2, off_t(cfg_off + 4));
            ::close(dev); dev = -1;
        }
        if (group >= 0) { ::close(group); group = -1; }
        if (container >= 0) { ::close(container); container = -1; }
    }
};

constexpr uint64_t RING_BUF = 2ULL << 20;     // --ring local: rose's ring buffer (one 2 MiB page)
constexpr uint64_t RING_U = 1ULL << 20;       // ... and amy's window 2 onto it: uwin [1 MiB, 1 MiB + 64 KiB)
constexpr uint64_t RING_WLEN = 64ULL << 10;

int run_dev(const std::string &bdf, uint64_t iova, uint64_t len, uint16_t port, bool ra_off, bool ring_local) {
    Vfio v;
    if (!v.open(bdf)) { v.close_all(); return 1; }
    v.init_ptdma();
    DevHello mine{};
    for (int i = 0; i < 7; i++) mine.regs[i] = v.rd32(REG_OFFS[i]);
    printf("dev: PTDMA after init (local, vfio):");
    for (int i = 0; i < 7; i++) printf(" %s %#x", REG_NAMES[i], mine.regs[i]);
    printf("\n");

    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");     // QP owner, window, uwin mapping
    // owns the imported BAR; destroyed (its import released) before VFIO is closed
    std::unique_ptr<coyote::cThread> t_data(new coyote::cThread(0, getpid(), 0, nullptr, "loom_fpga"));
    printf("dev: QP exchange on port %u ...\n", port);
    void *staging = t_qp.initRDMA(STAGING_SIZE, port);
    if (!staging) { printf("FAIL: initRDMA\n"); v.close_all(); return 1; }
    void *uwin = t_qp.mapUwin(len);
    if (!v.map_dma(uwin, iova, len)) { v.close_all(); return 1; }
    int dbuf = -1;
    try { dbuf = t_data->exportPciBar(bdf, PT_BAR, 0, v.bar_size); }
    catch (const std::exception &e) { printf("FAIL: BAR%d dma-buf (Loom driver export): %s\n", PT_BAR, e.what()); v.close_all(); return 1; }
    void *bar_va = loom_switch::reserve_va(v.bar_size);
    t_data->importDmabuf(dbuf, bar_va);
    loom_switch::program_export(t_qp, 1, t_data->getCtid(), bar_va, v.bar_size);
    void *ring = nullptr;
    if (ring_local) {   // diagnostic: the descriptor ring in rose's memory, written by amy through Loom (export 2)
        ring = t_data->getMem({coyote::CoyoteAllocType::HPF, RING_BUF});
        memset(ring, 0, RING_BUF);
        if (!v.map_dma(ring, iova + (128ULL << 20), RING_BUF)) { v.close_all(); return 1; }
        loom_switch::program_export(t_qp, 2, t_data->getCtid(), ring, RING_BUF);
        mine.ring_ref = loom_switch::export_ref(2); mine.ring_iova = iova + (128ULL << 20);
        printf("dev: ring LOCAL: rose buffer %p at IOVA %#lx = export 2\n", ring, (unsigned long) mine.ring_iova);
    }
    // rose's own memory for the one-way phases (wr: device -> host = only writes cross Loom; rd: host -> device = reads)
    uint64_t *loc = static_cast<uint64_t *>(mmap(nullptr, LOC_LEN, PROT_READ | PROT_WRITE,
                                                 MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE, -1, 0));
    if (loc == MAP_FAILED) { printf("FAIL: rose's local buffer (huge pages)\n"); v.close_all(); return 1; }
    for (uint64_t k = 0; k < LOC_HALF / 8; k++) loc[k] = pat(8 * k);
    for (uint64_t k = LOC_HALF / 8; k < LOC_LEN / 8; k++) loc[k] = POISON;
    if (!v.map_dma(loc, iova + (256ULL << 20), LOC_LEN)) { v.close_all(); return 1; }
    mine.loc_iova = iova + (256ULL << 20); mine.loc_len = LOC_LEN;
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, ra_off, 0, 0) |
                                                          (g_ra_drain ? loom_switch::RD_CTL_RA_DRAIN : 0));
    loom_switch::csr_write(t_qp, loom_switch::ORD_CTL, g_ord);
    if (g_ord) printf("ORD_CTL %#lx (quiet %lu cycles, release delay %lu cycles)\n", (unsigned long) g_ord, (unsigned long) (g_ord & 0xffff), (unsigned long) (g_ord >> 16));
    printf("dev: local buffer %lu MiB at IOVA %#lx\n", (unsigned long) (LOC_LEN >> 20), (unsigned long) mine.loc_iova);
    printf("dev: IOVA [%#lx, %#lx) -> uwin [0, %#lx); BAR%d imported at VA %p = export 1; read-ahead %s\n",
           (unsigned long) iova, (unsigned long) (iova + len), (unsigned long) len, PT_BAR, bar_va, ra_off ? "off" : "on");

    const int fd = connect_or_accept("", uint16_t(port + 1));
    mine.magic = MAGIC; mine.ctid = uint32_t(t_data->getCtid()); mine.r_ref = loom_switch::export_ref(1);
    mine.bar_size = v.bar_size; mine.iova = iova; mine.len = len; mine.staging_va = reinterpret_cast<uint64_t>(staging);
    mine.ra_off = ra_off;
    DrvHello h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC || h.len != len) {
        printf("FAIL: hello (--mb must match on both sides)\n"); v.close_all(); return 1;
    }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(h.e_ref), len, 0, h.ctid);
    const Counters c0 = Counters::read(t_qp);
    char go = 'R';
    write_full(fd, &go, 1);
    printf("dev: ready; idle until the driver is done (answers poison/check requests on its own buffer)\n");
    bool ended = false;
    uint64_t nreq = 0;
    for (;;) {
        if (!read_full(fd, &go, 1)) break;
        if (go == 'D') { ended = true; break; }
        Req r{};
        if (!read_full(fd, &r, sizeof(r)) || r.off % 8 || r.len % 8 || r.off + r.len > LOC_LEN) break;
        uint64_t res = 0;
        volatile uint64_t *w = loc + r.off / 8;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (go == 'P') for (uint64_t k = 0; k < r.len / 8; k++) w[k] = POISON;
        else           for (uint64_t k = 0; k < r.len / 8; k++) res += w[k] != pat(8 * k);
        std::atomic_thread_fence(std::memory_order_seq_cst);
        nreq++;
        if (!write_full(fd, &res, sizeof(res))) break;
    }
    printf("dev: %lu poison/check requests answered\n", (unsigned long) nreq);
    const Counters c1 = Counters::read(t_qp);
    printf("dev: driver %s\n", ended ? "done" : "gone");
    printf("dev: PTDMA at the end (local, vfio):");
    for (int i = 0; i < 7; i++) printf(" %s %#x", REG_NAMES[i], v.rd32(REG_OFFS[i]));
    printf("\n");
    print_counters("dev (rose)", c0, c1);
    loom_switch::release_window(t_qp, 1);
    loom_switch::release_export(t_qp, 1);
    if (ring_local) loom_switch::release_export(t_qp, 2);
    v.unmap_all();
    munmap(loc, LOC_LEN);
    t_data.reset();
    ::close(dbuf);
    v.close_all();
    write_full(fd, &go, 1);
    ::close(fd);
    t_qp.unmapUwin();
    t_qp.connSync(false);
    printf("REMOTE PTDMA DEV DONE\n");
    return 0;
}

// ============================================================================ rose alone: --selftest
// PTDMA under VFIO with its registers written locally (vfio, 4 B as the stock driver), three copies:
//   1 DRAM -> DRAM, 2 DRAM -> rose's uwin (peer-to-peer write; no window: loom_ingress drops and counts it),
//   3 uwin -> DRAM (peer-to-peer read; no window: loom_read answers all ones and counts it).
// Ring and buffers in one 4 MiB huge-page buffer at IOVA --iova; the uwin at --iova + 256 MiB.
int run_selftest(const std::string &bdf, uint64_t ib) {
    Vfio v;
    if (!v.open(bdf)) { v.close_all(); return 1; }
    v.init_ptdma();
    coyote::cThread t(0, getpid(), 0, nullptr, "loom_fpga");
    constexpr uint64_t BUF = 4ULL << 20, UW = 2ULL << 20;
    const uint64_t IB = ib, IU = ib + 0x10000000ULL;      // buffer at --iova, the uwin 256 MiB above
    printf("selftest: buffer at IOVA %#lx, uwin at IOVA %#lx\n", (unsigned long) IB, (unsigned long) IU);
    void *b = mmap(nullptr, BUF, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB, -1, 0);
    if (b == MAP_FAILED) { printf("FAIL: huge-page buffer\n"); v.close_all(); return 1; }
    memset(b, 0, BUF);
    void *uwin = t.mapUwin(UW);
    if (!v.map_dma(b, IB, BUF) || !v.map_dma(uwin, IU, UW)) { v.close_all(); return 1; }
    uint8_t *e = static_cast<uint8_t *>(b);
    const uint32_t ring_lo = uint32_t(IB), qc = (uint32_t(__builtin_ffs(QLEN) - 2) & 0x1f) << 3 | (uint32_t(IB >> 32) << 16);
    struct T { const char *name; uint64_t src, dst; uint32_t len; };
    const T tests[3] = {{"1 DRAM -> DRAM", IB + (1 << 20), IB + (2 << 20), 4096},
                        {"2 DRAM -> uwin (p2p write)", IB + (1 << 20), IU + 0x1000, 4096},
                        {"3 uwin -> DRAM (p2p read)", IU + 0x1000, IB + (2 << 20), 4096}};
    bool all = true;
    for (const T &x : tests) {
        uint64_t *src = reinterpret_cast<uint64_t *>(e + (1 << 20)), *dst = reinterpret_cast<uint64_t *>(e + (2 << 20));
        for (uint64_t k = 0; k < x.len / 8; k++) { src[k] = pat(8 * k); dst[k] = POISON; }
        // fresh queue: stopped, head = tail = ring, interrupt status cleared
        v.wr32(Q_CONTROL, qc); v.wr32(Q_TAIL, ring_lo); v.wr32(Q_HEAD, ring_lo); v.wr32(Q_INT_STATUS, SUPPORTED_INTERRUPTS);
        Desc *d = reinterpret_cast<Desc *>(e);
        d->dw0 = DESC_DW0; d->length = x.len;
        d->src_lo = uint32_t(x.src); d->dw3 = uint32_t(x.src >> 32) & 0xffff;
        d->dst_lo = uint32_t(x.dst); d->dw5 = uint32_t(x.dst >> 32) & 0xffff;
        d->rsvd1 = d->rsvd2 = 0;
        std::atomic_thread_fence(std::memory_order_seq_cst);
        const Counters c0 = Counters::read(t);
        const auto a = clk::now();
        v.wr32(Q_TAIL, ring_lo + uint32_t(sizeof(Desc)));
        v.wr32(Q_CONTROL, qc | CMD_Q_RUN);
        bool done = false;
        while (us(a, clk::now()) < 100000) if (v.rd32(Q_HEAD) == ring_lo + sizeof(Desc)) { done = true; break; }
        const double t_us = us(a, clk::now());
        usleep(1000);
        const Counters c1 = Counters::read(t);
        uint64_t bad = 0;
        if (x.dst == IB + (2 << 20)) for (uint64_t k = 0; k < x.len / 8; k++) bad += dst[k] != pat(8 * k);
        printf("selftest %-28s %s after %.1f us: Q_STATUS %#x Q_INT_STATUS %#x HEAD %#x", x.name, done ? "DONE" : "NOT DONE",
               t_us, v.rd32(Q_STATUS), v.rd32(Q_INT_STATUS), v.rd32(Q_HEAD));
        if (x.dst == IB + (2 << 20)) printf(" | dst wrong words %lu of %u%s", (unsigned long) bad, x.len / 8,
                                            bad == x.len / 8 && dst[0] == ~0ULL ? " (all ones)" : "");
        printf("\n");
        print_counters("  rose", c0, c1);
        all &= done;
        v.wr32(Q_CONTROL, qc);
    }
    v.close_all();
    munmap(b, BUF);
    printf(all ? "SELFTEST: all three copies completed\n" : "SELFTEST: a copy did not complete\n");
    return all ? 0 : 1;
}

// ============================================================================ rose alone: --irq
// Interrupts, software version: can the device's real MSI-X entry be pointed at an address of ours while vfio-pci
// owns the function (the entry -> an interrupt word that a thread on the driver's host watches)?
// vfio-pci ignores config writes to the MSI-X capability and drops region writes into the table, but lets the
// table's BAR be mmapped (VFIO_REGION_INFO_CAP_MSIX_MAPPABLE). So MSI-X is enabled through VFIO_DEVICE_SET_IRQS
// (an eventfd: the host interrupt), then entry 0 is rewritten through the BAR's mapping (masked while written).
// PTDMA: one vector, table in BAR5 at 0. Queue interrupts on (completion, error), every descriptor has IOC.
//   0  the kernel's entry: one copy -> the eventfd counts 1 (PTDMA raises MSI-X with this queue setup)
//   1  entry -> IOVA of a word in rose's memory: per copy the word appears; the copy's data checked the moment it
//      does ("interrupt ahead of data"); the eventfd stays 0
//   2  entry -> IOVA in rose's uwin, no window programmed: the 4 B write reaches the switch (ingress counters)
//   3  entry -> the word again; a waiter thread (spin, or MONITORX/MWAITX) sees it, checks the data, signals an eventfd
//      that is a KVM irqfd of a one-vCPU guest (MSI route: APIC 0, vector 0x40); the guest's handler counts it and
//      exits to the host, which timestamps it: doorbell -> word seen -> guest handler, per copy
//   4  the kernel's entry back: one copy -> the eventfd counts 1
constexpr int      MSIX_BAR = 5;
constexpr uint32_t IRQ_DATA = 0x1a5e0001;                // the value our entry writes
struct MsixEntry { uint32_t lo, hi, data, ctrl; };

// region info with its capabilities: offset, size, flags, and whether the MSI-X table in it may be mmapped
bool region_caps(int dev, uint32_t index, uint64_t &off, uint64_t &size, uint32_t &flags, bool &msix_mappable) {
    std::vector<uint64_t> b(sizeof(vfio_region_info) / 8 + 1, 0);
    auto *ri = reinterpret_cast<vfio_region_info *>(b.data());
    ri->argsz = sizeof(vfio_region_info); ri->index = index;
    if (ioctl(dev, VFIO_DEVICE_GET_REGION_INFO, ri)) return false;
    if (ri->argsz > sizeof(vfio_region_info)) {
        const uint32_t n = ri->argsz;
        b.assign(n / 8 + 1, 0);
        ri = reinterpret_cast<vfio_region_info *>(b.data());
        ri->argsz = n; ri->index = index;
        if (ioctl(dev, VFIO_DEVICE_GET_REGION_INFO, ri)) return false;
    }
    off = ri->offset; size = ri->size; flags = ri->flags; msix_mappable = false;
    if (ri->flags & VFIO_REGION_INFO_FLAG_CAPS)
        for (uint32_t c = ri->cap_offset; c; ) {
            const auto *h = reinterpret_cast<const vfio_info_cap_header *>(reinterpret_cast<const uint8_t *>(b.data()) + c);
            if (h->id == VFIO_REGION_INFO_CAP_MSIX_MAPPABLE) msix_mappable = true;
            c = h->next;
        }
    return true;
}
// MSI-X vector 0 -> eventfd efd (efd < 0: MSI-X off)
bool set_msix(int dev, int efd, uint32_t nvec = 1) {     // vectors [0, nvec) -> efd
    alignas(8) uint8_t buf[sizeof(vfio_irq_set) + 64 * sizeof(int32_t)] = {};
    auto *s = reinterpret_cast<vfio_irq_set *>(buf);
    s->index = VFIO_PCI_MSIX_IRQ_INDEX; s->start = 0;
    if (efd >= 0) {
        nvec = std::min<uint32_t>(nvec, 64);
        s->argsz = uint32_t(sizeof(vfio_irq_set) + nvec * sizeof(int32_t));
        s->flags = VFIO_IRQ_SET_DATA_EVENTFD | VFIO_IRQ_SET_ACTION_TRIGGER; s->count = nvec;
        for (uint32_t k = 0; k < nvec; k++) memcpy(s->data + 4 * k, &efd, 4);
    } else { s->argsz = sizeof(vfio_irq_set); s->flags = VFIO_IRQ_SET_DATA_NONE | VFIO_IRQ_SET_ACTION_TRIGGER; s->count = 0; }
    if (ioctl(dev, VFIO_DEVICE_SET_IRQS, s)) { printf("vfio: SET_IRQS MSI-X %s: %s\n", efd >= 0 ? "on" : "off", strerror(errno)); return false; }
    return true;
}
// the device's own MSI-X Message Control (sysfs config space, not vfio's virtual view); 0xffff if not found
uint16_t msix_control(const std::string &bdf) {
    uint8_t c[256] = {};
    const int fd = ::open(("/sys/bus/pci/devices/" + bdf + "/config").c_str(), O_RDONLY);
    if (fd < 0) return 0xffff;
    const ssize_t n = pread(fd, c, sizeof(c), 0);
    ::close(fd);
    if (n < 256) return 0xffff;
    for (uint8_t p = c[0x34], k = 0; p && k < 48; p = c[p + 1], k++)
        if (c[p] == 0x11) return uint16_t(c[p + 2] | (c[p + 3] << 8));
    return 0xffff;
}
MsixEntry rd_entry(volatile uint32_t *t) { return {t[0], t[1], t[2], t[3]}; }
void wr_entry(volatile uint32_t *t, uint32_t lo, uint32_t hi, uint32_t data) {
    const uint32_t c = t[3];
    t[3] = c | 1;                                         // mask the vector while it changes
    t[0] = lo; t[1] = hi; t[2] = data;
    t[3] = c & ~1u;
    (void) t[3];                                          // read back: the writes have reached the device
}
void print_entry(const char *what, const MsixEntry &x) {
    printf("irq: %-34s address %#010x_%08x data %#010x vector control %#x\n", what, x.hi, x.lo, x.data, x.ctrl);
}
uint64_t eventfd_count(int efd, double wait_us) {        // what the host interrupt counted (0 if nothing in wait_us)
    pollfd p{efd, POLLIN, 0};
    if (::poll(&p, 1, int(wait_us / 1000)) <= 0) return 0;
    uint64_t n = 0;
    return ::read(efd, &n, 8) == 8 ? n : 0;
}
void pin(int cpu) {
    cpu_set_t s; CPU_ZERO(&s); CPU_SET(cpu, &s);
    pthread_setaffinity_np(pthread_self(), sizeof(s), &s);
}

// A one-vCPU KVM guest that takes interrupts: the stand-in for the VM. Real mode, x2APIC; IVT[0x40] = a handler that
// counts the interrupt at 0x500, EOIs and exits to the host (OUT 0x11), so the host timestamps every interrupt the
// guest takes. Assembled with GNU as (.code16):
//   0x1000: movl $0x1b,%ecx; rdmsr; orl $0xc00,%eax; wrmsr               IA32_APIC_BASE: x2APIC on
//           movl $0x80f,%ecx; movl $0x1ff,%eax; xorl %edx,%edx; wrmsr    spurious vector register: APIC on
//           movw $0x10,%dx; outb %al,%dx; sti; 1: hlt; jmp 1b             ready; wait for interrupts
//   0x1100: incl 0x500; movl $0x80b,%ecx; xorl %eax,%eax; xorl %edx,%edx; wrmsr (EOI); movw $0x11,%dx; outb %al,%dx; iret
//   0x1200: iret                                                          spurious vector 0xff
constexpr uint8_t G_START[] = {0x66, 0xb9, 0x1b, 0x00, 0x00, 0x00, 0x0f, 0x32, 0x66, 0x0d, 0x00, 0x0c, 0x00, 0x00,
                               0x0f, 0x30, 0x66, 0xb9, 0x0f, 0x08, 0x00, 0x00, 0x66, 0xb8, 0xff, 0x01, 0x00, 0x00,
                               0x66, 0x31, 0xd2, 0x0f, 0x30, 0xba, 0x10, 0x00, 0xee, 0xfb, 0xf4, 0xeb, 0xfd};
constexpr uint8_t G_HANDLER[] = {0x66, 0xff, 0x06, 0x00, 0x05, 0x66, 0xb9, 0x0b, 0x08, 0x00, 0x00, 0x66, 0x31, 0xc0,
                                 0x66, 0x31, 0xd2, 0x0f, 0x30, 0xba, 0x11, 0x00, 0xee, 0xcf};
constexpr uint32_t G_VECTOR = 0x40, G_GSI = 24;
void on_sigusr1(int) {}

struct MiniVm {
    int kvm = -1, vm = -1, vcpu = -1, irqfd = -1;
    kvm_run *run = nullptr; size_t run_sz = 0;
    uint8_t *mem = nullptr;
    static constexpr size_t MEM = 0x10000;
    std::atomic<uint64_t> taken{0};
    std::atomic<bool> ready{false}, stop{false}, done{false};
    std::vector<clk::time_point> t_taken;
    std::thread th;

    bool fail(const char *what) { printf("vm: %s: %s\n", what, strerror(errno)); return false; }
    bool create(int efd, size_t max_irqs, int cpu) {
        irqfd = efd;
        if ((kvm = ::open("/dev/kvm", O_RDWR | O_CLOEXEC)) < 0) return fail("open /dev/kvm");
        if ((vm = ioctl(kvm, KVM_CREATE_VM, 0)) < 0) return fail("KVM_CREATE_VM");
        if (ioctl(vm, KVM_CREATE_IRQCHIP, 0)) return fail("KVM_CREATE_IRQCHIP");
        mem = static_cast<uint8_t *>(mmap(nullptr, MEM, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
        if (mem == MAP_FAILED) { mem = nullptr; return fail("guest memory"); }
        memcpy(mem + 0x1000, G_START, sizeof(G_START));
        memcpy(mem + 0x1100, G_HANDLER, sizeof(G_HANDLER));
        mem[0x1200] = 0xcf;
        const uint16_t h = 0x1100, sp = 0x1200, z = 0;     // real-mode IVT: offset, segment
        memcpy(mem + 4 * G_VECTOR, &h, 2); memcpy(mem + 4 * G_VECTOR + 2, &z, 2);
        memcpy(mem + 4 * 0xff, &sp, 2);    memcpy(mem + 4 * 0xff + 2, &z, 2);
        kvm_userspace_memory_region r{};
        r.slot = 0; r.guest_phys_addr = 0; r.memory_size = MEM; r.userspace_addr = reinterpret_cast<uint64_t>(mem);
        if (ioctl(vm, KVM_SET_USER_MEMORY_REGION, &r)) return fail("KVM_SET_USER_MEMORY_REGION");
        if ((vcpu = ioctl(vm, KVM_CREATE_VCPU, 0)) < 0) return fail("KVM_CREATE_VCPU");
        run_sz = size_t(ioctl(kvm, KVM_GET_VCPU_MMAP_SIZE, 0));
        run = static_cast<kvm_run *>(mmap(nullptr, run_sz, PROT_READ | PROT_WRITE, MAP_SHARED, vcpu, 0));
        if (run == MAP_FAILED) { run = nullptr; return fail("mmap kvm_run"); }
        constexpr int NENT = 256;                           // CPUID as KVM supports it (x2APIC included)
        std::vector<uint64_t> cb((sizeof(kvm_cpuid2) + NENT * sizeof(kvm_cpuid_entry2)) / 8 + 1, 0);
        auto *cp = reinterpret_cast<kvm_cpuid2 *>(cb.data());
        cp->nent = NENT;
        if (ioctl(kvm, KVM_GET_SUPPORTED_CPUID, cp) || ioctl(vcpu, KVM_SET_CPUID2, cp)) return fail("CPUID");
        kvm_sregs s{};
        if (ioctl(vcpu, KVM_GET_SREGS, &s)) return fail("KVM_GET_SREGS");
        for (kvm_segment *g : {&s.cs, &s.ds, &s.es, &s.ss, &s.fs, &s.gs}) { g->base = 0; g->selector = 0; }
        if (ioctl(vcpu, KVM_SET_SREGS, &s)) return fail("KVM_SET_SREGS");
        kvm_regs g{}; g.rip = 0x1000; g.rflags = 0x2; g.rsp = 0x8000;
        if (ioctl(vcpu, KVM_SET_REGS, &g)) return fail("KVM_SET_REGS");
        // MSI route as QEMU sets one up for a guest's MSI-X vector: GSI 24 -> APIC 0, vector 0x40, fixed, edge
        std::vector<uint64_t> rb((sizeof(kvm_irq_routing) + sizeof(kvm_irq_routing_entry)) / 8 + 1, 0);
        auto *rt = reinterpret_cast<kvm_irq_routing *>(rb.data());
        rt->nr = 1;
        rt->entries[0].gsi = G_GSI; rt->entries[0].type = KVM_IRQ_ROUTING_MSI;
        rt->entries[0].u.msi.address_lo = 0xfee00000; rt->entries[0].u.msi.data = G_VECTOR;
        if (ioctl(vm, KVM_SET_GSI_ROUTING, rt)) return fail("KVM_SET_GSI_ROUTING");
        kvm_irqfd f{}; f.fd = uint32_t(efd); f.gsi = G_GSI;
        if (ioctl(vm, KVM_IRQFD, &f)) return fail("KVM_IRQFD");
        struct sigaction sa{}; sa.sa_handler = on_sigusr1; sigaction(SIGUSR1, &sa, nullptr);
        t_taken.resize(max_irqs + 8);
        th = std::thread([this, cpu] { pin(cpu); loop(); });
        const auto a = clk::now();
        while (!ready && !done && us(a, clk::now()) < 1e6) {}
        if (!ready) { printf("vm: the guest did not start\n"); return false; }
        return true;
    }
    void loop() {
        for (;;) {
            if (ioctl(vcpu, KVM_RUN, 0) < 0) {
                if (errno == EINTR && !stop) continue;
                if (!stop) printf("vm: KVM_RUN: %s\n", strerror(errno));
                break;
            }
            const auto now = clk::now();
            if (run->exit_reason == KVM_EXIT_IO && run->io.direction == KVM_EXIT_IO_OUT && run->io.port == 0x11) {
                const uint64_t k = taken.load(std::memory_order_relaxed);
                if (k < t_taken.size()) t_taken[k] = now;
                taken.store(k + 1, std::memory_order_release);
                if (stop) break;
                continue;
            }
            if (run->exit_reason == KVM_EXIT_IO && run->io.direction == KVM_EXIT_IO_OUT && run->io.port == 0x10) { ready = true; continue; }
            printf("vm: unexpected exit %u\n", run->exit_reason);
            break;
        }
        done = true;
    }
    uint32_t guest_count() const { uint32_t c = 0; memcpy(&c, mem + 0x500, 4); return c; }
    void destroy() {
        if (th.joinable()) {
            stop = true;
            uint64_t one = 1;
            if (::write(irqfd, &one, 8) != 8) {}            // one more interrupt: the guest exits, the thread ends
            for (int i = 0; i < 100 && !done; i++) { usleep(1000); if (!done) pthread_kill(th.native_handle(), SIGUSR1); }
            th.join();
        }
        if (vm >= 0 && irqfd >= 0) { kvm_irqfd f{}; f.fd = uint32_t(irqfd); f.gsi = G_GSI; f.flags = KVM_IRQFD_FLAG_DEASSIGN; ioctl(vm, KVM_IRQFD, &f); }
        if (run) munmap(run, run_sz);
        if (vcpu >= 0) ::close(vcpu);
        if (vm >= 0) ::close(vm);
        if (kvm >= 0) ::close(kvm);
        if (mem) munmap(mem, MEM);
        run = nullptr; mem = nullptr; vcpu = vm = kvm = -1;
    }
};

// The thread on the driver's host: waits for the interrupt word, checks the copy's data at that moment, clears the
// word and signals the vector's irqfd. Spin, or MONITORX/MWAITX (the core sleeps until the line is written or the
// timer of MWAITX_TICKS TSC ticks runs out; a DMA write waking it is what the "before the timer" count shows).
constexpr uint32_t MWAITX_TICKS = 200000;
bool has_mwaitx() { unsigned a, b, c, d; return __get_cpuid(0x80000001, &a, &b, &c, &d) && (c & (1u << 29)); }
struct Waiter {
    volatile uint32_t *word = nullptr;
    volatile uint64_t *dst = nullptr;
    uint64_t n = 0;
    int efd = -1;
    bool mwaitx = false;
    std::atomic<uint64_t> tag{0}, seen{0}, ahead{0}, wakes{0}, early{0};
    std::atomic<bool> stop{false};
    std::vector<clk::time_point> t_seen;

    __attribute__((target("mwaitx"))) bool wait_mwaitx() {
        for (int k = 0; k < 16; k++) {                      // then back to the caller (stop?)
            _mm_monitorx(const_cast<uint32_t *>(word), 0, 0);
            if (*word == IRQ_DATA) return true;
            const uint64_t a = __rdtsc();
            _mm_mwaitx(2, 0, MWAITX_TICKS);                 // extension bit 1: the timer
            wakes++;
            if (__rdtsc() - a < MWAITX_TICKS) early++;
            if (*word == IRQ_DATA) return true;
        }
        return false;
    }
    bool wait_spin() {
        for (int k = 0; k < 1000000; k++) { if (*word == IRQ_DATA) return true; _mm_pause(); }
        return false;
    }
    void loop() {
        while (!stop.load(std::memory_order_relaxed)) {
            if (!(mwaitx ? wait_mwaitx() : wait_spin())) continue;
            const auto now = clk::now();
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint64_t tg = tag.load(std::memory_order_acquire);
            if (dst[n - 1] != ~tg || dst[0] != tg) ahead++;
            *word = 0;
            const uint64_t k = seen.load(std::memory_order_relaxed);
            if (k < t_seen.size()) t_seen[k] = now;
            seen.store(k + 1, std::memory_order_release);
            uint64_t one = 1;
            if (::write(efd, &one, 8) != 8) printf("waiter: eventfd write failed\n");
        }
    }
};

int run_irq(const std::string &bdf, uint64_t ib, int iters) {
    pin(33);                                              // node 1 (PTDMA e9:00.2); waiter 34, vCPU 35
    Vfio v;
    if (!v.open(bdf)) { v.close_all(); return 1; }
    v.init_ptdma();
    coyote::cThread t(0, getpid(), 0, nullptr, "loom_fpga");
    constexpr uint64_t BUF = 4ULL << 20, UW = 2ULL << 20, WORD = 0x3000;
    const uint64_t IB = ib, IU = ib + 0x10000000ULL;
    void *b = mmap(nullptr, BUF, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB, -1, 0);
    if (b == MAP_FAILED) { printf("FAIL: huge-page buffer\n"); v.close_all(); return 1; }
    memset(b, 0, BUF);
    void *uwin = t.mapUwin(UW);
    if (!v.map_dma(b, IB, BUF) || !v.map_dma(uwin, IU, UW)) { v.close_all(); return 1; }
    uint8_t *e = static_cast<uint8_t *>(b);
    volatile uint32_t *word = reinterpret_cast<volatile uint32_t *>(e + WORD);
    printf("irq: buffer at IOVA %#lx (interrupt word at +%#lx), uwin at IOVA %#lx\n", (unsigned long) IB,
           (unsigned long) WORD, (unsigned long) IU);

    // the table's BAR through vfio
    uint64_t r_off = 0, r_size = 0; uint32_t r_flags = 0; bool mappable = false;
    if (!region_caps(v.dev, VFIO_PCI_BAR0_REGION_INDEX + MSIX_BAR, r_off, r_size, r_flags, mappable)) {
        printf("FAIL: BAR%d region info\n", MSIX_BAR); v.close_all(); return 1;
    }
    vfio_irq_info ii{}; ii.argsz = sizeof(ii); ii.index = VFIO_PCI_MSIX_IRQ_INDEX;
    ioctl(v.dev, VFIO_DEVICE_GET_IRQ_INFO, &ii);
    printf("irq: vfio BAR%d %lu B, mmap %s, MSIX_MAPPABLE %s; MSI-X vectors %u\n", MSIX_BAR, (unsigned long) r_size,
           (r_flags & VFIO_REGION_INFO_FLAG_MMAP) ? "yes" : "no", mappable ? "yes" : "no", ii.count);
    if (!(r_flags & VFIO_REGION_INFO_FLAG_MMAP) || ii.count < 1) { printf("IRQ CHECK FAIL: table BAR not mappable\n"); v.close_all(); return 1; }
    void *tm = mmap(nullptr, r_size, PROT_READ | PROT_WRITE, MAP_SHARED, v.dev, off_t(r_off));
    if (tm == MAP_FAILED) { printf("IRQ CHECK FAIL: mmap BAR%d: %s\n", MSIX_BAR, strerror(errno)); v.close_all(); return 1; }
    volatile uint32_t *tab = static_cast<volatile uint32_t *>(tm);

    const int efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    printf("irq: MSI-X control on the device before SET_IRQS %#06x\n", msix_control(bdf));
    if (!set_msix(v.dev, efd)) { munmap(tm, r_size); v.close_all(); return 1; }
    printf("irq: MSI-X control on the device after SET_IRQS  %#06x (bit 15 = enable, bit 14 = function mask)\n", msix_control(bdf));
    const MsixEntry kern = rd_entry(tab);
    print_entry("entry 0 as the kernel wrote it:", kern);

    // one copy of n bytes (src at 1 MiB, dst at 2 MiB) with a fresh queue; the doorbell is a vfio write
    const uint32_t ring_lo = uint32_t(IB), qc = (uint32_t(__builtin_ffs(QLEN) - 2) & 0x1f) << 3 | (uint32_t(IB >> 32) << 16);
    uint64_t *src = reinterpret_cast<uint64_t *>(e + (1 << 20)), *dst = reinterpret_cast<uint64_t *>(e + (2 << 20));
    auto start_copy = [&](uint32_t n) {
        v.wr32(Q_CONTROL, qc); v.wr32(Q_TAIL, ring_lo); v.wr32(Q_HEAD, ring_lo); v.wr32(Q_INT_STATUS, SUPPORTED_INTERRUPTS);
        Desc *d = reinterpret_cast<Desc *>(e);
        const uint64_t s = IB + (1 << 20), o = IB + (2 << 20);
        d->dw0 = DESC_DW0; d->length = n;
        d->src_lo = uint32_t(s); d->dw3 = uint32_t(s >> 32) & 0xffff;
        d->dst_lo = uint32_t(o); d->dw5 = uint32_t(o >> 32) & 0xffff;
        d->rsvd1 = d->rsvd2 = 0;
        std::atomic_thread_fence(std::memory_order_seq_cst);
        v.wr32(Q_TAIL, ring_lo + uint32_t(sizeof(Desc)));
        v.wr32(Q_CONTROL, qc | CMD_Q_RUN);
    };
    auto head_done = [&](double timeout_us) {
        const auto a = clk::now();
        while (us(a, clk::now()) < timeout_us) if (v.rd32(Q_HEAD) == ring_lo + sizeof(Desc)) return true;
        return false;
    };
    for (uint64_t k = 0; k < (1 << 20) / 8; k++) { src[k] = pat(8 * k); dst[k] = POISON; }
    v.wr32(Q_INT_EN, SUPPORTED_INTERRUPTS);
    bool ok = true;

    // 0: the kernel's entry
    (void) eventfd_count(efd, 0);
    start_copy(4096);
    const bool d0 = head_done(100000);
    const uint64_t n0 = eventfd_count(efd, 100000);
    printf("irq 0 kernel's entry: copy 4096 B %s, Q_INT_STATUS %#x, host interrupts (eventfd) %lu, word %#x\n",
           d0 ? "done" : "NOT DONE", v.rd32(Q_INT_STATUS), (unsigned long) n0, *word);
    if (!d0 || n0 != 1) ok = false;

    // 1: entry -> the word in rose's memory
    *word = 0;
    wr_entry(tab, uint32_t(IB + WORD), uint32_t((IB + WORD) >> 32), IRQ_DATA);
    print_entry("1 entry 0 rewritten, read back:", rd_entry(tab));
    for (uint32_t S : {64u, 4096u, 1u << 20}) {
        const uint64_t n = S / 8;
        for (uint64_t k = 0; k < n; k++) { src[k] = pat(8 * k); dst[k] = POISON; }   // fresh: the last size left tags
        std::vector<double> tw;
        uint64_t seen = 0, ahead = 0, late = 0, lost = 0, notdone = 0;
        for (int i = 0; i < iters; i++) {
            const uint64_t tag = (uint64_t(i + 1) << 32) | 0x1e9;
            src[0] = tag; src[n - 1] = ~tag; dst[0] = POISON; dst[n - 1] = POISON;
            *word = 0;
            std::atomic_thread_fence(std::memory_order_seq_cst);
            const auto a = clk::now();
            start_copy(S);
            bool got = false;
            while (us(a, clk::now()) < 100000) if (*word == IRQ_DATA) { got = true; break; }
            if (got) {
                tw.push_back(us(a, clk::now()));
                std::atomic_thread_fence(std::memory_order_acquire);
                seen++;
                volatile uint64_t *vd = dst;
                if (vd[n - 1] != ~tag || vd[0] != tag) {
                    ahead++;
                    const auto c = clk::now();
                    while ((vd[n - 1] != ~tag || vd[0] != tag) && us(c, clk::now()) < 10000) {}
                    if (vd[n - 1] == ~tag && vd[0] == tag) late++; else lost++;
                }
            }
            if (!head_done(100000)) notdone++;
            if (!got || notdone) break;
        }
        uint64_t bad = 0;
        for (uint64_t k = 1; k + 1 < n; k++) bad += dst[k] != pat(8 * k);
        const uint64_t ev = eventfd_count(efd, 0);
        printf("irq 1 size %8u: %d copies, word seen %lu, doorbell -> word p50 %.2f p99 %.2f us | interrupt ahead of "
               "data %lu (late %lu, never %lu) | wrong words %lu | host interrupts %lu%s\n", S, iters, (unsigned long) seen,
               pct(tw, 0.5), pct(tw, 0.99), (unsigned long) ahead, (unsigned long) late, (unsigned long) lost,
               (unsigned long) bad, (unsigned long) ev, notdone ? " | COPY NOT DONE" : "");
        if (seen != uint64_t(iters) || ahead || bad || ev || notdone) { ok = false; break; }
    }

    // 2: entry -> the uwin (no window programmed: the switch drops the write and counts it)
    *word = 0;
    wr_entry(tab, uint32_t(IU + 0x40), uint32_t((IU + 0x40) >> 32), IRQ_DATA);
    print_entry("2 entry 0 -> uwin, read back:", rd_entry(tab));
    const Counters c0 = Counters::read(t);
    uint64_t done2 = 0;
    for (int i = 0; i < 16; i++) { start_copy(4096); done2 += head_done(100000); usleep(100); }
    usleep(1000);
    const Counters c1 = Counters::read(t);
    const uint64_t ev2 = eventfd_count(efd, 0);
    printf("irq 2 16 copies done %lu, word in rose's memory %#x, host interrupts %lu\n", (unsigned long) done2, *word,
           (unsigned long) ev2);
    print_counters("  rose", c0, c1);
    if (done2 != 16 || *word || ev2) ok = false;

    // 3: entry -> the word; waiter -> irqfd -> the guest
    *word = 0;
    wr_entry(tab, uint32_t(IB + WORD), uint32_t((IB + WORD) >> 32), IRQ_DATA);
    print_entry("3 entry 0 -> the word, read back:", rd_entry(tab));
    for (bool mw : {false, true}) {
        if (mw && !has_mwaitx()) { printf("irq 3 no MONITORX/MWAITX on this CPU\n"); break; }
        constexpr uint32_t S = 4096;
        const uint64_t n = S / 8;
        for (uint64_t k = 0; k < n; k++) { src[k] = pat(8 * k); dst[k] = POISON; }
        const int qfd = eventfd(0, EFD_CLOEXEC);            // the vector's irqfd
        MiniVm vm;
        if (!vm.create(qfd, size_t(iters), 35)) { vm.destroy(); ::close(qfd); ok = false; break; }
        Waiter w;
        w.word = word; w.dst = dst; w.n = n; w.efd = qfd; w.mwaitx = mw;
        w.t_seen.resize(size_t(iters) + 8);
        std::thread wt([&w] { pin(34); w.loop(); });
        std::vector<clk::time_point> t0(static_cast<size_t>(iters));
        uint64_t lost = 0, notdone = 0;
        int i = 0;
        for (; i < iters; i++) {
            const uint64_t tag = (uint64_t(i + 1) << 32) | 0x3e9;
            src[0] = tag; src[n - 1] = ~tag; dst[0] = POISON; dst[n - 1] = POISON;
            w.tag.store(tag, std::memory_order_release);
            std::atomic_thread_fence(std::memory_order_seq_cst);
            t0[size_t(i)] = clk::now();
            start_copy(S);
            const auto a = clk::now();
            while (vm.taken.load(std::memory_order_acquire) <= uint64_t(i) && us(a, clk::now()) < 100000) {}
            if (vm.taken.load() <= uint64_t(i)) { lost++; break; }
            if (!head_done(100000)) { notdone++; break; }
        }
        w.stop = true;
        wt.join();
        const uint64_t got = std::min<uint64_t>(vm.taken.load(), uint64_t(i));
        std::vector<double> ds, dg;
        for (uint64_t k = 0; k < got; k++) {
            ds.push_back(us(t0[k], w.t_seen[k]));
            dg.push_back(us(w.t_seen[k], vm.t_taken[k]));
        }
        const uint32_t gc = vm.guest_count();
        vm.destroy();
        ::close(qfd);
        const uint64_t ev = eventfd_count(efd, 0);
        printf("irq 3 waiter %-6s: %d copies of %u B, guest took %lu (its counter %u) | doorbell -> word seen p50 %.2f "
               "p99 %.2f us | word seen -> guest handler's exit p50 %.2f p99 %.2f us | interrupt ahead of data %lu | "
               "host interrupts %lu", mw ? "mwaitx" : "spin", iters, S, (unsigned long) got, gc, pct(ds, 0.5),
               pct(ds, 0.99), pct(dg, 0.5), pct(dg, 0.99), (unsigned long) w.ahead.load(), (unsigned long) ev);
        if (mw) printf(" | mwaitx returns %lu, before the timer (%u ticks) %lu", (unsigned long) w.wakes.load(),
                       MWAITX_TICKS, (unsigned long) w.early.load());
        printf("%s%s\n", lost ? " | INTERRUPT LOST" : "", notdone ? " | COPY NOT DONE" : "");
        if (got != uint64_t(iters) || gc < uint32_t(iters) || w.ahead.load() || ev || lost || notdone) { ok = false; break; }
    }

    // 4: the kernel's entry back
    wr_entry(tab, kern.lo, kern.hi, kern.data);
    print_entry("4 entry 0 restored, read back:", rd_entry(tab));
    start_copy(4096);
    const bool d3 = head_done(100000);
    const uint64_t n3 = eventfd_count(efd, 100000);
    printf("irq 4 kernel's entry: copy 4096 B %s, host interrupts %lu\n", d3 ? "done" : "NOT DONE", (unsigned long) n3);
    if (!d3 || n3 != 1) ok = false;
    printf("irq: pending bits (PBA) %#x\n", tab[0x1000 / 4]);

    v.wr32(Q_INT_EN, 0);
    v.wr32(Q_CONTROL, qc);
    v.wr32(Q_INT_STATUS, SUPPORTED_INTERRUPTS);
    set_msix(v.dev, -1);
    printf("irq: MSI-X control on the device after MSI-X off %#06x\n", msix_control(bdf));
    munmap(tm, r_size);
    ::close(efd);
    v.close_all();
    munmap(b, BUF);
    printf(ok ? "IRQ CHECK PASS\n" : "IRQ CHECK FAIL\n");
    return ok ? 0 : 1;
}

// ============================================================================ rose: --dev --vm (the device of a VM on amy)
// Control path only (vm_proto.hpp has the address plan): the guest's stock driver does the rest through Loom. PTDMA
// is not initialised here; the guest's driver does it. The real MSI-X entries point at amy's interrupt line.
// The snapshot is vfio's view (what QEMU's own vfio-pci shows a guest): sysfs gives a user without root 64 B only.
bool config_snapshot(const Vfio &v, uint8_t *cfg) {
    memset(cfg, 0, 4096);
    ssize_t n = 0;
    for (ssize_t k; n < 4096 && (k = pread(v.dev, cfg + n, size_t(4096 - n), off_t(v.cfg_off) + n)) > 0;) n += k;
    if (n < 256) return false;
    cfg[4] &= uint8_t(~0x07);                             // command: memory, I/O, bus master off (the guest's firmware sets them)
    for (int b = 0; b < 6; b++) {                         // BAR addresses cleared, type bits kept (QEMU places the BARs)
        uint32_t r; memcpy(&r, cfg + 0x10 + 4 * b, 4);
        r = (r & 1) ? (r & 0x3) : (r & 0xf);
        memcpy(cfg + 0x10 + 4 * b, &r, 4);
    }
    cfg[0x3d] = 0;                                        // no INTx pin: MSI-X only
    for (uint8_t p = cfg[0x34], k = 0; p && k < 48; p = cfg[p + 1], k++) {
        if (cfg[p] == 0x05) cfg[p + 2] &= uint8_t(~0x01);                    // MSI enable off
        if (cfg[p] == 0x11) cfg[p + 3] &= uint8_t(~0xc0);                    // MSI-X enable, function mask off
    }
    return true;
}

// The MSI-X capability: the table's BAR and offset; false if the device has none
bool msix_table(const uint8_t *cfg, int &bir, uint32_t &off) {
    for (uint8_t p = cfg[0x34], k = 0; p && k < 48; p = cfg[p + 1], k++)
        if (cfg[p] == 0x11) { uint32_t t; memcpy(&t, cfg + p + 4, 4); bir = int(t & 7); off = t & ~7u; return true; }
    return false;
}

int run_dev_vm(const std::string &bdf, uint16_t port, bool ra_off) {
    Vfio v;
    if (!v.open(bdf, false)) { v.close_all(); return 1; }
    static vm::DevHello mine{};
    if (!config_snapshot(v, mine.cfg)) { printf("FAIL: config space of %s\n", bdf.c_str()); v.close_all(); return 1; }
    int tbir = -1; uint32_t toff = 0;
    if (!msix_table(mine.cfg, tbir, toff)) { printf("FAIL: %s has no MSI-X capability\n", bdf.c_str()); v.close_all(); return 1; }
    vfio_irq_info ii{}; ii.argsz = sizeof(ii); ii.index = VFIO_PCI_MSIX_IRQ_INDEX;
    ioctl(v.dev, VFIO_DEVICE_GET_IRQ_INFO, &ii);
    const uint32_t nvec = std::min<uint32_t>(ii.count, vm::MAX_VEC);
    // the memory BARs: vfio's regions, their type from the config space
    uint64_t r_off[vm::NBAR] = {}, r_size[vm::NBAR] = {};
    uint32_t r_flags[vm::NBAR] = {};
    for (int b = 0; b < vm::NBAR; b++) {
        bool mappable = false;
        uint32_t reg; memcpy(&reg, mine.cfg + 0x10 + 4 * b, 4);
        if (!region_caps(v.dev, VFIO_PCI_BAR0_REGION_INDEX + b, r_off[b], r_size[b], r_flags[b], mappable) || (reg & 1)) r_size[b] = 0;
        mine.bar[b].size = r_size[b];
        mine.bar[b].flags = (((reg >> 1) & 3) == 2 ? vm::BAR_MEM64 : 0) | ((reg & 8) ? vm::BAR_PREFETCH : 0) |
                            (b == tbir ? vm::BAR_MSIX : 0);
    }
    if (tbir < 0 || !r_size[tbir] || !(r_flags[tbir] & VFIO_REGION_INFO_FLAG_MMAP) || toff + 16 * nvec > r_size[tbir]) {
        printf("FAIL: the MSI-X table (BAR%d at %#x) is not mappable through vfio\n", tbir, toff); v.close_all(); return 1;
    }

    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    std::unique_ptr<coyote::cThread> t_data(new coyote::cThread(0, getpid(), 0, nullptr, "loom_fpga"));
    printf("dev vm: QP exchange on port %u ...\n", port);
    void *staging = t_qp.initRDMA(STAGING_SIZE, port);
    if (!staging) { printf("FAIL: initRDMA\n"); v.close_all(); return 1; }
    const uint64_t uwin_len = loom_switch::uwin_bytes();
    if (!uwin_len) { printf("FAIL: no U280 bypass BAR in sysfs\n"); v.close_all(); return 1; }
    // exports 1..n = the memory BARs vfio can map, at least a page (QEMU emulates the others' accesses as zeros)
    std::vector<int> dbufs;
    uint32_t nexp = 0;
    for (int b = 0; b < vm::NBAR; b++) {
        if (!r_size[b] || !(r_flags[b] & VFIO_REGION_INFO_FLAG_MMAP) || r_size[b] % 4096) continue;
        int dbuf = -1;
        try { dbuf = t_data->exportPciBar(bdf, uint32_t(b), 0, r_size[b]); }
        catch (const std::exception &e) { printf("FAIL: BAR%d dma-buf: %s\n", b, e.what()); v.close_all(); return 1; }
        void *va = loom_switch::reserve_va(r_size[b]);
        t_data->importDmabuf(dbuf, va);
        dbufs.push_back(dbuf);
        nexp++;
        loom_switch::program_export(t_qp, nexp, t_data->getCtid(), va, r_size[b]);
        mine.bar[b].ref = loom_switch::export_ref(nexp);
    }
    for (int b = 0; b < vm::NBAR; b++)
        if (r_size[b])
            printf("dev vm: %s BAR%d %lu B%s%s%s: %s\n", bdf.c_str(), b, (unsigned long) r_size[b],
                   (mine.bar[b].flags & vm::BAR_MEM64) ? ", 64-bit" : "", (mine.bar[b].flags & vm::BAR_PREFETCH) ? ", prefetchable" : "",
                   (mine.bar[b].flags & vm::BAR_MSIX) ? ", MSI-X table" : "",
                   mine.bar[b].ref ? ("export " + std::to_string(mine.bar[b].ref >> 40)).c_str() : "not exported");
    printf("dev vm: MSI-X table in BAR%d at %#x, vectors %u (forwarded %u)\n", tbir, toff, ii.count, nvec);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, ra_off, 0, 0) |
                                                          (g_ra_drain ? loom_switch::RD_CTL_RA_DRAIN : 0));
    loom_switch::csr_write(t_qp, loom_switch::ORD_CTL, g_ord);
    if (g_ord) printf("ORD_CTL %#lx (quiet %lu cycles, release delay %lu cycles)\n", (unsigned long) g_ord, (unsigned long) (g_ord & 0xffff), (unsigned long) (g_ord >> 16));

    auto release = [&] {
        for (uint32_t k = 1; k <= nexp; k++) loom_switch::release_export(t_qp, k);
        t_data.reset();
        for (int d : dbufs) ::close(d);
    };
    const int fd = connect_or_accept("", uint16_t(port + 1));
    mine.magic = vm::MAGIC; mine.ctid = uint32_t(t_data->getCtid());
    mine.staging_va = reinterpret_cast<uint64_t>(staging);
    mine.nvec = nvec; mine.uwin_len = uwin_len;
    vm::DrvHello h{};
    if (fd < 0 || !read_full(fd, &h, sizeof(h)) || h.magic != vm::MAGIC) {
        printf("FAIL: hello (amy's loom_vfu from the same build?)\n"); release(); v.close_all(); return 1;
    }
    if (vm::span(h.ram_len) > uwin_len) {
        printf("FAIL: a guest of %lu MiB spans %lu MiB of IOVA, more than the %lu MiB uwin\n", (unsigned long) (h.ram_len >> 20),
               (unsigned long) (vm::span(h.ram_len) >> 20), (unsigned long) (uwin_len >> 20));
        release(); v.close_all(); return 1;
    }
    if (!write_full(fd, &mine, sizeof(mine))) { printf("FAIL: hello\n"); release(); v.close_all(); return 1; }
    // IOVA = guest physical = uwin offset: the low RAM, the high RAM, the interrupt window (nothing else is mapped)
    const uint64_t ram_lo = vm::ram_low(h.ram_len), ram_hi = vm::ram_high(h.ram_len);
    uint8_t *uwin = static_cast<uint8_t *>(t_qp.mapUwin(vm::span(h.ram_len)));
    if (!v.map_dma(uwin, 0, ram_lo) || (ram_hi && !v.map_dma(uwin + vm::HIGH_GPA, vm::HIGH_GPA, ram_hi)) ||
        !v.map_dma(uwin + vm::IRQ_U, vm::IRQ_U, vm::IRQ_LEN)) { release(); v.close_all(); return 1; }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ram_ref), ram_lo, 0, h.ctid);
    if (ram_hi)
        loom_switch::program_window(t_qp, 3, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ram_hi_ref), ram_hi, vm::HIGH_GPA, h.ctid);
    loom_switch::program_window(t_qp, 2, true, t_qp.getCtid(), reinterpret_cast<void *>(h.irq_ref), vm::IRQ_LEN, vm::IRQ_U, h.ctid);

    // MSI-X: on through vfio (an eventfd nobody waits on), then entry v -> word v of amy's interrupt line, written
    // through vfio's mapping of the table's BAR
    const int efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    void *tm = mmap(nullptr, r_size[tbir], PROT_READ | PROT_WRITE, MAP_SHARED, v.dev, off_t(r_off[tbir]));
    if (tm == MAP_FAILED || !set_msix(v.dev, efd, nvec)) { printf("FAIL: MSI-X setup\n"); release(); v.close_all(); return 1; }
    volatile uint32_t *tab = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(tm) + toff);
    std::vector<MsixEntry> kern;
    for (uint32_t k = 0; k < nvec; k++) {
        kern.push_back(rd_entry(tab + 4 * k));
        wr_entry(tab + 4 * k, uint32_t(vm::IRQ_U + 4 * k), 0, vm::IRQ_DATA0 + k);
        char what[64]; snprintf(what, sizeof(what), "dev vm: entry %u -> amy, read back:", k);
        print_entry(what, rd_entry(tab + 4 * k));
    }
    printf("dev vm: guest RAM %lu MiB; IOVA = uwin offset (uwin %lu MiB): window 1 [0, %#lx) -> amy's low RAM, window 3 "
           "[%#lx, %#lx) -> amy's high RAM, window 2 [%#lx, +2 MiB) -> amy's interrupt line; %u BAR(s) exported; read-ahead %s\n",
           (unsigned long) (h.ram_len >> 20), (unsigned long) (uwin_len >> 20), (unsigned long) ram_lo,
           (unsigned long) (ram_hi ? vm::HIGH_GPA : 0), (unsigned long) (ram_hi ? vm::HIGH_GPA + ram_hi : 0),
           (unsigned long) vm::IRQ_U, nexp, ra_off ? "off" : "on");
    const Counters c0 = Counters::read(t_qp);
    char go = 'R';
    write_full(fd, &go, 1);
    printf("dev vm: ready; serving the guest's config accesses to vendor-specific capabilities until the VM is done\n");
    bool ended = false;
    uint64_t c_rd = 0, c_wr = 0, c_bad = 0;
    for (vm::CfgReq q; read_full(fd, &q, sizeof(q));) {
        if (q.tag == 'D') { ended = true; break; }
        vm::CfgRsp r{0, 0};
        if (q.tag != 'C' || (q.len != 1 && q.len != 2 && q.len != 4) || !vm::vendor_range(mine.cfg, q.off, q.len)) {
            r.err = -EINVAL; c_bad++;
        } else if (q.write) {
            r.err = pwrite(v.dev, &q.val, q.len, off_t(v.cfg_off + q.off)) == ssize_t(q.len) ? 0 : -EIO; c_wr++;
        } else {
            r.err = pread(v.dev, &r.val, q.len, off_t(v.cfg_off + q.off)) == ssize_t(q.len) ? 0 : -EIO; c_rd++;
        }
        if (!write_full(fd, &r, sizeof(r))) break;
    }
    printf("dev vm: the guest's config accesses forwarded to the device: %lu reads, %lu writes, %lu refused\n",
           (unsigned long) c_rd, (unsigned long) c_wr, (unsigned long) c_bad);
    const Counters c1 = Counters::read(t_qp);
    printf("dev vm: VM %s; host interrupts (should be 0) %lu\n", ended ? "done" : "gone", (unsigned long) eventfd_count(efd, 0));
    if (v.is_ptdma) {
        printf("dev vm: PTDMA at the end (local, vfio):");
        for (int i = 0; i < 7; i++) printf(" %s %#x", REG_NAMES[i], v.rd32(REG_OFFS[i]));
        printf("\n");
    }
    print_counters("dev vm (rose)", c0, c1);
    for (uint32_t k = 0; k < nvec; k++) wr_entry(tab + 4 * k, kern[k].lo, kern[k].hi, kern[k].data);
    set_msix(v.dev, -1);
    munmap(tm, r_size[tbir]);
    ::close(efd);
    loom_switch::release_window(t_qp, 1);
    loom_switch::release_window(t_qp, 2);
    if (ram_hi) loom_switch::release_window(t_qp, 3);
    v.unmap_all();
    release();
    v.close_all();
    write_full(fd, &go, 1);
    ::close(fd);
    t_qp.unmapUwin();
    t_qp.connSync(false);
    printf("REMOTE PTDMA DEV VM DONE\n");
    return 0;
}

// ============================================================================ amy: the driver
struct Driver {
    volatile uint8_t *regs = nullptr;
    volatile uint8_t *ringw = nullptr;    // --ring local: the ring through window 2 (8 B stores), else in E
    uint8_t *e = nullptr;                 // amy's buffer E
    uint64_t iova = 0, len = 0, dst = 0;  // dst = E offset of the destination region
    uint32_t ring_lo = 0, qcontrol = 0;
    uint64_t submitted = 0;
    int fd = -1;                          // the control connection to the device side
    uint64_t loc_iova = 0;                // rose's own buffer

    uint64_t dev_req(char op, uint64_t off, uint64_t len_) const {
        Req r{off, len_};
        uint64_t res = ~0ULL;
        if (!write_full(fd, &op, 1) || !write_full(fd, &r, sizeof(r)) || !read_full(fd, &res, sizeof(res))) printf("  request %c failed\n", op);
        return res;
    }
    uint32_t rd32(uint32_t off) const { return *reinterpret_cast<volatile uint32_t *>(regs + off); }
    bool w32 = false;                                    // --w32: every register write a 4 B store, as the stock driver
    void wr64(uint32_t off, uint64_t val) const {        // one aligned 8 B store, out of the WC buffer at once
        if (w32) {                                       // or two 4 B stores, in the stock driver's order: a CONTROL
            // that starts the queue goes after TAIL; any other (one that stops it) goes first, else the engine runs to
            // the new TAIL while still running (2026-12-04: TAIL = 0 before the stop made it run through the ring)
            const bool start = off == Q_CONTROL && (uint32_t(val) & CMD_Q_RUN);
            volatile uint32_t *lo = reinterpret_cast<volatile uint32_t *>(regs + off), *hi = lo + 1;
            if (start) { *hi = uint32_t(val >> 32); _mm_sfence(); *lo = uint32_t(val); }
            else       { *lo = uint32_t(val); _mm_sfence(); *hi = uint32_t(val >> 32); }
            _mm_sfence();
            return;
        }
        *reinterpret_cast<volatile uint64_t *>(regs + off) = val;
        _mm_sfence();
    }
    uint64_t *w(uint64_t off) const { return reinterpret_cast<uint64_t *>(e + off); }
    // ptdma_q pair8: {CONTROL, TAIL} and {HEAD, INT_ENABLE}
    void reset_ring() {
        wr64(Q_CONTROL, 0);
        wr64(Q_HEAD, 0);
        wr64(Q_HEAD, uint64_t(ring_lo));                                     // HEAD = ring, INT_ENABLE = 0
        wr64(Q_CONTROL, (uint64_t(ring_lo) << 32) | qcontrol);              // CONTROL = qcontrol (stopped), TAIL = ring
        submitted = 0;
    }
    void put(uint64_t src_off, uint64_t dst_off, uint32_t len_) { put_abs(iova + src_off, iova + dst_off, len_); }
    void put_abs(uint64_t s, uint64_t t, uint32_t len_) {      // one copy between two IOVAs
        if (ringw) {      // four aligned 8 B stores into rose's ring through Loom; the doorbell follows them
            volatile uint64_t *q = reinterpret_cast<volatile uint64_t *>(ringw + (submitted % QLEN) * sizeof(Desc));
            q[0] = (uint64_t(len_) << 32) | DESC_DW0;
            q[1] = (uint64_t(uint32_t(s >> 32) & 0xffff) << 32) | uint32_t(s);
            q[2] = (uint64_t(uint32_t(t >> 32) & 0xffff) << 32) | uint32_t(t);
            q[3] = 0;
            submitted++;
            return;
        }
        Desc *d = reinterpret_cast<Desc *>(e + E_RING) + (submitted % QLEN);
        d->dw0 = DESC_DW0; d->length = len_;
        d->src_lo = uint32_t(s); d->dw3 = uint32_t(s >> 32) & 0xffff;
        d->dst_lo = uint32_t(t); d->dw5 = uint32_t(t >> 32) & 0xffff;
        d->rsvd1 = d->rsvd2 = 0;
        submitted++;
    }
    void kick() const {
        std::atomic_thread_fence(std::memory_order_seq_cst);
        _mm_sfence();                                                        // descriptors in memory first
        const uint32_t tail = ring_lo + uint32_t((submitted % QLEN) * sizeof(Desc));
        wr64(Q_CONTROL, (uint64_t(tail) << 32) | (qcontrol | CMD_Q_RUN));
    }
    uint64_t completed() const {
        const uint32_t head = (rd32(Q_HEAD) - ring_lo) / uint32_t(sizeof(Desc));
        const uint32_t tail = uint32_t(submitted % QLEN);
        return submitted - ((tail - head) & (QLEN - 1));
    }
    // poll the head until everything submitted is done; false after timeout_us
    bool wait_done(double timeout_us, clk::time_point *t_done = nullptr) const {
        const auto t0 = clk::now();
        for (;;) {
            if (completed() == submitted) { if (t_done) *t_done = clk::now(); return true; }
            if (us(t0, clk::now()) > timeout_us) return false;
        }
    }
    void dump(const char *why) const {
        printf("  %s: registers through Loom:", why);
        for (int i = 0; i < 7; i++) printf(" %s %#x", REG_NAMES[i], rd32(REG_OFFS[i]));
        printf(" (submitted %lu)\n", (unsigned long) submitted);
    }
};


bool phase_regs(Driver &d, const DevHello &h, int raw_iters) {
    printf("== regs\n");
    bool ok = true;
    std::vector<double> t;
    printf("  register        rose (vfio)   amy (Loom load)   load us\n");
    for (int i = 0; i < 7; i++) {
        const auto a = clk::now();
        const uint32_t x = d.rd32(REG_OFFS[i]);
        const auto b = clk::now();
        printf("  %-15s %#12x   %#12x   %7.2f%s\n", REG_NAMES[i], h.regs[i], x, us(a, b),
               x == 0xffffffff ? "  <- all ones: the read failed" : (x != h.regs[i] ? "  <- differs" : ""));
        if (x == 0xffffffff) ok = false;
        if (i < 4 && x != h.regs[i]) ok = false;
    }
    d.reset_ring();
    const uint32_t c = d.rd32(Q_CONTROL), tl = d.rd32(Q_TAIL), hd = d.rd32(Q_HEAD), ie = d.rd32(Q_INT_EN);
    // CONTROL bit 1 is a read-only status bit (HALT: set while the queue is stopped; rose's vfio view showed 0x2
    // before anything was written, 2026-11-17 r0), so it is masked out of the comparison
    printf("  queue init by 8 B pairs: CONTROL %#x (want %#x, bit 1 = halted status) TAIL %#x HEAD %#x (want %#x) "
           "INT_ENABLE %#x (want 0)\n", c, d.qcontrol, tl, hd, d.ring_lo, ie);
    if ((c & ~CMD_Q_HALT) != d.qcontrol || tl != d.ring_lo || hd != d.ring_lo || ie != 0) {
        printf("  FAIL: queue init by 8 B pairs\n"); return false;
    }
    // write + read back (queue stopped): does the read see the write it follows?
    uint64_t mism = 0, first_i = 0; uint32_t first_got = 0, first_want = 0;
    t.clear();
    for (int i = 0; i < raw_iters; i++) {
        const uint32_t want = d.ring_lo + uint32_t((i % QLEN) * sizeof(Desc));
        d.wr64(Q_HEAD, want);
        const auto a = clk::now();
        const uint32_t x = d.rd32(Q_HEAD);
        t.push_back(us(a, clk::now()));
        if (x != want) { if (!mism++) { first_i = uint64_t(i); first_got = x; first_want = want; } }
    }
    printf("  write HEAD + read back x%d: %lu reads saw the old value (read passed the write)", raw_iters, (unsigned long) mism);
    if (mism) printf(", first at %lu: %#x, want %#x", (unsigned long) first_i, first_got, first_want);
    printf("; read p50 %.2f p99 %.2f us\n", pct(t, 0.5), pct(t, 0.99));
    t.clear();
    for (int i = 0; i < raw_iters; i++) { const auto a = clk::now(); (void) d.rd32(Q_STATUS); t.push_back(us(a, clk::now())); }
    printf("  load Q_STATUS x%d: p50 %.2f p99 %.2f us\n", raw_iters, pct(t, 0.5), pct(t, 0.99));
    d.reset_ring();
    printf(ok ? "  regs PASS\n" : "  regs FAIL\n");
    return ok;
}

// lat: one copy of S per doorbell, src at E_SRC, dst at d.dst
bool phase_lat(Driver &d, const std::vector<uint64_t> &sizes, int iters) {
    printf("== lat (one copy per doorbell; doorbell -> head done)\n");
    bool ok = true;
    for (uint64_t S : sizes) {
        if (S % 8 || S < 16 || E_SRC + S > d.dst || d.dst + S > d.len) { printf("  size %lu skipped (8 B multiple, fits)\n", (unsigned long) S); continue; }
        uint64_t *src = d.w(E_SRC), *dst = d.w(d.dst);
        const uint64_t n = S / 8;
        for (uint64_t k = 0; k < n; k++) { src[k] = pat(8 * k); dst[k] = POISON; }
        std::vector<double> t;
        uint64_t ahead = 0, late = 0, lost = 0, timeouts = 0;
        d.reset_ring();
        for (int i = 0; i < iters; i++) {
            const uint64_t tag = (uint64_t(i + 1) << 32) | 0x7a6;
            src[0] = tag; src[n - 1] = ~tag;
            dst[0] = POISON; dst[n - 1] = POISON;
            d.put(E_SRC, d.dst, uint32_t(S));
            const auto a = clk::now();
            d.kick();
            clk::time_point b;
            if (!d.wait_done(100000, &b)) { timeouts++; d.dump("timeout"); ok = false; break; }
            t.push_back(us(a, b));
            volatile uint64_t *vd = dst;
            if (vd[n - 1] != ~tag || vd[0] != tag) {
                ahead++;
                const auto c = clk::now();
                while ((vd[n - 1] != ~tag || vd[0] != tag) && us(c, clk::now()) < 10000) {}
                if (vd[n - 1] == ~tag && vd[0] == tag) late++; else lost++;
            }
        }
        uint64_t bad = 0;
        for (uint64_t k = 1; k + 1 < n; k++) bad += dst[k] != pat(8 * k);
        printf("  size %8lu: one copy p50 %8.2f p99 %8.2f us | head ahead of data %lu (late %lu, never %lu) | "
               "wrong words after %d copies %lu%s\n", (unsigned long) S, pct(t, 0.5), pct(t, 0.99), (unsigned long) ahead,
               (unsigned long) late, (unsigned long) lost, int(t.size()), (unsigned long) bad, timeouts ? " | TIMEOUT" : "");
        if (lost || bad || timeouts) ok = false;
        if (timeouts) break;
    }
    printf(ok ? "  lat PASS\n" : "  lat FAIL\n");
    return ok;
}

// order: copy S + 8 B flag per doorbell, a poller checks each flag's data
bool phase_order(Driver &d, uint64_t S, int iters) {
    printf("== order (copy %lu B + 8 B flag per doorbell)\n", (unsigned long) S);
    uint64_t *src = d.w(E_SRC), *dst = d.w(d.dst);
    volatile uint64_t *flag = d.w(E_FLAG), *fsrc = d.w(E_FLAGSRC);
    const uint64_t n = S / 8;
    for (uint64_t k = 0; k < n; k++) { src[k] = pat(8 * k); dst[k] = POISON; }
    *flag = 0; *fsrc = 0;
    std::atomic<uint64_t> seen{0}, ahead{0};
    std::atomic<bool> stop{false};
    std::thread poller([&] {
        uint64_t last = 0;
        while (!stop.load(std::memory_order_relaxed)) {
            const uint64_t v = *flag;
            if (v == last) continue;
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint64_t tag = (v << 32) | 0x0de;
            if (reinterpret_cast<volatile uint64_t *>(dst)[0] != tag || reinterpret_cast<volatile uint64_t *>(dst)[n - 1] != ~tag) ahead++;
            last = v;
            seen.store(v, std::memory_order_release);
        }
    });
    d.reset_ring();
    bool ok = true;
    for (int i = 0; i < iters; i++) {
        const uint64_t v = uint64_t(i + 1), tag = (v << 32) | 0x0de;
        src[0] = tag; src[n - 1] = ~tag; *fsrc = v;
        d.put(E_SRC, d.dst, uint32_t(S));
        d.put(E_FLAGSRC, E_FLAG, 8);
        d.kick();
        if (!d.wait_done(100000)) { d.dump("timeout"); ok = false; break; }
        const auto c = clk::now();
        while (seen.load(std::memory_order_acquire) != v && us(c, clk::now()) < 10000) {}
        if (seen.load() != v) { printf("  flag %lu not seen within 10 ms of head done\n", (unsigned long) v); ok = false; break; }
    }
    stop = true;
    poller.join();
    printf("  %d data+flag pairs, last flag seen %lu, %lu flags ahead of their data\n", iters, (unsigned long) seen.load(),
           (unsigned long) ahead.load());
    if (ahead.load()) ok = false;
    printf(ok ? "  order PASS\n" : "  order FAIL\n");
    return ok;
}

// bw: K copies of S per doorbell (dst blocks k * S), GB/s
bool phase_bw(Driver &d, const std::vector<uint64_t> &sizes, int iters, int K) {
    printf("== bw (%d copies per doorbell)\n", K);
    bool ok = true;
    for (uint64_t S : sizes) {
        if (S < 4096 || S % 8 || E_SRC + S > d.dst || d.dst + uint64_t(K) * S > d.len) continue;
        uint64_t *src = d.w(E_SRC);
        const uint64_t n = S / 8;
        for (uint64_t k = 0; k < n; k++) src[k] = pat(8 * k);
        for (uint64_t k = 0; k < uint64_t(K) * n; k++) d.w(d.dst)[k] = POISON;
        d.reset_ring();
        std::vector<double> g;
        bool to = false;
        for (int i = 0; i < iters && !to; i++) {
            for (int k = 0; k < K; k++) d.put(E_SRC, d.dst + uint64_t(k) * S, uint32_t(S));
            const auto a = clk::now();
            d.kick();
            clk::time_point b;
            if (!d.wait_done(1e6, &b)) { d.dump("timeout"); to = true; break; }
            g.push_back(double(K) * double(S) / us(a, b) / 1e3);
        }
        uint64_t bad = 0;
        for (int k = 0; k < K; k++) for (uint64_t j = 0; j < n; j++) bad += d.w(d.dst + uint64_t(k) * S)[j] != pat(8 * j);
        printf("  size %8lu x %d: GB/s p50 %6.2f min %6.2f max %6.2f | wrong words %lu%s\n", (unsigned long) S, K,
               pct(g, 0.5), pct(g, 0.0), pct(g, 1.0), (unsigned long) bad, to ? " | TIMEOUT" : "");
        if (bad || to) ok = false;
        if (to) break;
    }
    printf(ok ? "  bw PASS\n" : "  bw FAIL\n");
    return ok;
}

// wr (device -> host): src = rose's own buffer (pattern), dst = amy's E; only PTDMA's writes cross Loom
// rd (host -> device): src = amy's E (pattern), dst = rose's own buffer; only PTDMA's reads cross Loom (rose checks)
bool phase_dir(Driver &d, bool wr, const std::vector<uint64_t> &sizes, int iters, int bw_iters, int K) {
    printf("== %s (%s; one copy per doorbell, then %d per doorbell)\n", wr ? "wr" : "rd",
           wr ? "device -> host: rose's memory -> amy's, only writes cross Loom"
              : "host -> device: amy's memory -> rose's, only reads cross Loom", K);
    bool ok = true;
    uint64_t *src = d.w(E_SRC), *dst = d.w(d.dst);
    for (uint64_t S : sizes) {
        if (S % 8 || S < 16 || E_SRC + S > d.dst || d.dst + uint64_t(K) * S > d.len || uint64_t(K) * S > LOC_HALF) continue;
        const uint64_t n = S / 8;
        const uint64_t s_iova = wr ? d.loc_iova : d.iova + E_SRC, t_iova = wr ? d.iova + d.dst : d.loc_iova + LOC_HALF;
        if (wr) for (uint64_t k = 0; k < n; k++) dst[k] = POISON;
        else { for (uint64_t k = 0; k < n; k++) src[k] = pat(8 * k); d.dev_req('P', LOC_HALF, S); }
        // one copy per doorbell
        std::vector<double> t, lag;   // lag: us from the head saying done to the data being there (copies with the head ahead)
        uint64_t ahead = 0, late = 0, lost = 0, miss_first = 0, miss_last = 0;
        bool to = false;
        d.reset_ring();
        for (int i = 0; i < iters; i++) {
            if (wr) { dst[0] = POISON; dst[n - 1] = POISON; }
            d.put_abs(s_iova, t_iova, uint32_t(S));
            const auto a = clk::now();
            d.kick();
            clk::time_point b;
            if (!d.wait_done(1e6, &b)) { d.dump("timeout"); to = true; break; }
            t.push_back(us(a, b));
            if (wr) {
                volatile uint64_t *vd = dst;
                if (vd[n - 1] != pat(8 * (n - 1)) || vd[0] != pat(0)) {
                    ahead++;
                    if (vd[0] != pat(0)) miss_first++;
                    if (vd[n - 1] != pat(8 * (n - 1))) miss_last++;
                    const auto c = clk::now();
                    while ((vd[n - 1] != pat(8 * (n - 1)) || vd[0] != pat(0)) && us(c, clk::now()) < 10000) {}
                    if (vd[n - 1] == pat(8 * (n - 1)) && vd[0] == pat(0)) { late++; lag.push_back(us(b, clk::now())); }
                    else lost++;
                }
            }
        }
        uint64_t bad = 0;
        if (wr) for (uint64_t k = 0; k < n; k++) bad += dst[k] != pat(8 * k);
        else bad = d.dev_req('C', LOC_HALF, S);
        printf("  size %8lu: one copy p50 %8.2f p99 %8.2f us", (unsigned long) S, pct(t, 0.5), pct(t, 0.99));
        if (wr) printf(" | head ahead of data %lu (late %lu, never %lu)", (unsigned long) ahead, (unsigned long) late, (unsigned long) lost);
        if (wr && ahead)   // 2026-12-04: how late, and which end of the copy was missing when the head said done
            printf(" | late by p50 %.2f max %.2f us, first word missing %lu, last %lu", pct(lag, 0.5), pct(lag, 1.0),
                   (unsigned long) miss_first, (unsigned long) miss_last);
        printf(" | wrong words %lu%s", (unsigned long) bad, to ? " | TIMEOUT" : "");
        if (to || bad || lost) { ok = false; printf("\n"); break; }
        // K copies per doorbell (dst blocks k * S), GB/s
        if (S >= 4096) {
            if (wr) for (uint64_t k = 0; k < uint64_t(K) * n; k++) dst[k] = POISON;
            else d.dev_req('P', LOC_HALF, uint64_t(K) * S);
            std::vector<double> g;
            d.reset_ring();
            for (int i = 0; i < bw_iters && !to; i++) {
                for (int k = 0; k < K; k++) d.put_abs(s_iova, t_iova + uint64_t(k) * S, uint32_t(S));
                const auto a = clk::now();
                d.kick();
                clk::time_point b;
                if (!d.wait_done(1e6, &b)) { d.dump("timeout"); to = true; break; }
                g.push_back(double(K) * double(S) / us(a, b) / 1e3);
            }
            uint64_t bb = 0;
            for (int k = 0; k < K; k++) {
                if (wr) for (uint64_t j = 0; j < n; j++) bb += d.w(d.dst + uint64_t(k) * S)[j] != pat(8 * j);
                else bb += d.dev_req('C', LOC_HALF + uint64_t(k) * S, S);
            }
            printf(" | x%d: GB/s p50 %6.2f min %6.2f max %6.2f, wrong words %lu%s", K, pct(g, 0.5), pct(g, 0.0), pct(g, 1.0),
                   (unsigned long) bb, to ? " | TIMEOUT" : "");
            if (bb || to) ok = false;
        }
        printf("\n");
        if (!ok) break;
    }
    printf(ok ? "  %s PASS\n" : "  %s FAIL\n", wr ? "wr" : "rd");
    return ok;
}

int run_drv(const std::string &ip, uint64_t len, uint16_t port, const std::string &phases, const std::vector<uint64_t> &sizes,
            int iters, int bw_iters, int K, uint64_t order_size, int raw_iters, bool w32) {
    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    coyote::cThread t_data(0, getpid(), 0, nullptr, "loom_fpga");
    printf("drv: QP exchange with %s on port %u ...\n", ip.c_str(), port);
    void *staging = t_qp.initRDMA(STAGING_SIZE, port, ip.c_str());
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }
    Driver d;
    d.len = len; d.dst = len / 2; d.w32 = w32;
    d.e = static_cast<uint8_t *>(t_data.getMem({coyote::CoyoteAllocType::HPF, len}));
    for (uint64_t k = 0; k < len / 8; k++) d.w(0)[k] = POISON;
    memset(d.e + E_RING, 0, QLEN * sizeof(Desc));
    loom_switch::program_export(t_qp, 1, t_data.getCtid(), d.e, len);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, true, 0, 0));
    loom_switch::csr_write(t_qp, loom_switch::ORD_CTL, g_ord);
    if (g_ord) printf("ORD_CTL %#lx (quiet %lu cycles, release delay %lu cycles)\n", (unsigned long) g_ord, (unsigned long) (g_ord & 0xffff), (unsigned long) (g_ord >> 16));

    const int fd = connect_or_accept(ip, uint16_t(port + 1));
    DrvHello mine{MAGIC, uint32_t(t_data.getCtid()), loom_switch::export_ref(1), len, reinterpret_cast<uint64_t>(staging)};
    DevHello h{};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &h, sizeof(h)) || h.magic != MAGIC || h.len != len) {
        printf("FAIL: hello (--mb must match on both sides)\n"); return 1;
    }
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, h.staging_va);
    loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(h.r_ref), h.bar_size, 0, h.ctid);
    if (h.ring_iova) {
        loom_switch::program_window(t_qp, 2, true, t_qp.getCtid(), reinterpret_cast<void *>(h.ring_ref), RING_WLEN, RING_U, h.ctid);
        d.regs = static_cast<volatile uint8_t *>(t_qp.mapUwin(std::max(h.bar_size, RING_U + RING_WLEN)));
        d.ringw = d.regs + RING_U;
    } else {
        d.regs = static_cast<volatile uint8_t *>(t_qp.mapUwin(h.bar_size));
    }
    d.iova = h.iova;
    d.fd = fd; d.loc_iova = h.loc_iova;
    const uint64_t ring_iova = h.ring_iova ? h.ring_iova : d.iova + E_RING;
    d.ring_lo = uint32_t(ring_iova);
    d.qcontrol = (uint32_t(__builtin_ffs(QLEN) - 2) & 0x1f) << 3 | (uint32_t(ring_iova >> 32) << 16);
    printf("drv: descriptor ring at IOVA %#lx (%s)\n", (unsigned long) ring_iova, h.ring_iova ? "rose's memory, written through Loom window 2" : "amy's buffer E");
    char go = 0;
    if (!read_full(fd, &go, 1) || go != 'R') { printf("FAIL: device side not ready\n"); return 1; }
    printf("drv: register writes as %s\n", w32 ? "4 B stores (--w32)" : "8 B pairs");
    printf("drv: device ready: BAR%d %lu B through window 1, IOVA base %#lx, buffer %lu MiB (dst at %#lx), rose read-ahead %s\n",
           PT_BAR, (unsigned long) h.bar_size, (unsigned long) d.iova, (unsigned long) (len >> 20), (unsigned long) d.dst,
           h.ra_off ? "off" : "on");
    const Counters c0 = Counters::read(t_qp);

    bool ok = true;
    std::stringstream ss(phases);
    std::string p;
    while (ok && std::getline(ss, p, ',')) {
        if (p == "regs")       ok = phase_regs(d, h, raw_iters);
        else if (p == "lat")   ok = phase_lat(d, sizes, iters);
        else if (p == "order") ok = phase_order(d, order_size, iters);
        else if (p == "bw")    ok = phase_bw(d, sizes, bw_iters, K);
        else if (p == "wr")    ok = phase_dir(d, true, sizes, iters, bw_iters, K);
        else if (p == "rd")    ok = phase_dir(d, false, sizes, iters, bw_iters, K);
        else { printf("unknown phase %s\n", p.c_str()); ok = false; }
    }
    if (!ok) d.dump("after the failed phase");
    d.wr64(Q_CONTROL, uint64_t(d.rd32(Q_TAIL)) << 32);     // stop the queue: {CONTROL 0, TAIL unchanged}
    const Counters c1 = Counters::read(t_qp);
    print_counters("drv (amy)", c0, c1);
    go = 'D';
    write_full(fd, &go, 1);
    read_full(fd, &go, 1);                                  // the device side has torn down
    ::close(fd);
    loom_switch::release_window(t_qp, 1);
    loom_switch::release_window(t_qp, 2);
    loom_switch::release_export(t_qp, 1);
    t_qp.unmapUwin();
    t_qp.connSync(true);
    printf(ok ? "REMOTE PTDMA PASS\n" : "REMOTE PTDMA FAIL\n");
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    std::string ip, bdf = "0000:e8:00.2", phases = "regs,lat,order,bw";
    bool dev = false, ra_off = false, ring_local = false, selftest = false, irq = false, vmode = false, w32 = false;
    uint16_t port = 22300;
    uint64_t iova = 0x100000000ULL, mb = 32, order_size = 65536;
    std::vector<uint64_t> sizes = {64, 256, 4096, 65536, 1048576};
    int iters = 1000, bw_iters = 20, K = 16, raw_iters = 10000;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&] { return i + 1 < argc ? argv[++i] : (char *) "0"; };
        if (a == "--dev")                 dev = true;
        else if (a == "--selftest")       selftest = true;
        else if (a == "--irq")            irq = true;
        else if (a == "--vm")             vmode = true;
        else if (a == "--drv")            ip = next();
        else if (a == "--pci")            bdf = next();
        else if (a == "--iova")           iova = strtoull(next(), nullptr, 0);
        else if (a == "--mb")             mb = strtoull(next(), nullptr, 0);
        else if (a == "--port")           port = uint16_t(atoi(next()));
        else if (a == "--ra")             ra_off = std::string(next()) == "off";
        else if (a == "--ra-drain")       g_ra_drain = true;
        else if (a == "--ring")           ring_local = std::string(next()) == "local";
        else if (a == "--phases")         phases = next();
        else if (a == "--sizes")          sizes = parse_list(next());
        else if (a == "--iters")          iters = atoi(next());
        else if (a == "--bw-iters")       bw_iters = atoi(next());
        else if (a == "--batch")          K = atoi(next());
        else if (a == "--order-size")     order_size = strtoull(next(), nullptr, 0);
        else if (a == "--raw-iters")      raw_iters = atoi(next());
        else if (a == "--w32")            w32 = true;
        else if (a == "--ord-quiet")      g_ord |= strtoull(next(), nullptr, 0) & 0xffff;
        else if (a == "--ord-delay")      g_ord |= (strtoull(next(), nullptr, 0) & 0xffff) << 16;
        else { dev = false; ip.clear(); break; }
    }
    const uint64_t len = mb << 20;
    if (selftest) return run_selftest(bdf, iova);
    if (irq) return run_irq(bdf, iova, iters);
    if (dev && vmode) return run_dev_vm(bdf, port, ra_off);
    if (dev == !ip.empty() || mb < 4 || mb > 128 || mb % 2 || iova % (2ULL << 20) || K < 1 || K > int(QLEN) - 2 ||
        order_size % 8 || order_size < 16) {
        printf("usage: %s --dev [--pci BDF] [--iova X (2 MiB aligned)] [--mb L (even, 4..128)] [--port P] [--ra on|off] [--ring local]\n"
               "       %s --drv <dev host ip> [--mb L] [--port P] [--phases regs,lat,order,bw] [--sizes a,b,..]\n"
               "              [--iters N] [--bw-iters N] [--batch K] [--order-size S] [--raw-iters N] [--w32]\n", argv[0], argv[0]);
        return 2;
    }
    return dev ? run_dev(bdf, iova, len, port, ra_off, ring_local)
               : run_drv(ip, len, port, phases, sizes, iters, bw_iters, K, order_size, raw_iters, w32);
}
