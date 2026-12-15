/**
 * loom_vfu - Jigsaw on Loom, VM: a remote PCIe device for an unmodified QEMU (vfio-user-pci) on amy.
 *
 * The device is on rose (remote_ptdma --dev --vm). QEMU talks vfio-user to this server over a UNIX socket; between
 * setup and teardown neither this server nor rose's agent is on the data path:
 *   - config space: rose's snapshot of the device's (BAR addresses and enables cleared); QEMU places the BARs and
 *     emulates the MSI-X table itself, as for vfio-pci
 *   - BARs: every memory BAR rose exports (vm_proto.hpp: exports 1..n) is one of amy's Loom windows 1..n, at the
 *     uwin offset bar_layout gives it; QEMU maps it (an fd of Loom's driver at MMAP_UWIN_AT + that offset): the
 *     guest's loads and stores of the device's BARs go through Loom with no exit. QEMU emulates the MSI-X table on
 *     top of its BAR, as for vfio-pci; a BAR rose does not export reads as zeros
 *   - DMA: the guest's RAM is a hugetlbfs file this server creates and exports through Loom, as q35 lays it out
 *     (vm_proto.hpp): export 1 = the low RAM (guest physical [0, min(R, 2 GiB))), export 3 = the rest (guest
 *     physical 4 GiB up, file offset 2 GiB); QEMU maps the same file (memory-backend-file, share=on). rose maps
 *     IOVA = guest physical address onto its windows 1 and 3, so the device's DMA lands in (and reads from) the
 *     guest's RAM. Each DMA region QEMU registers is checked against that layout (a cookie written through our
 *     mapping of the file must read back through QEMU's)
 *   - interrupts: the device's MSI-X messages land in amy's interrupt line (export 2, word v = vector v); a thread
 *     waits on the line (MONITORX/MWAITX) and writes the vector's eventfd, which QEMU gave us as its KVM irqfd
 *
 *   loom_vfu --rose <ip> [--port P] [--sock PATH] [--ram-file PATH] [--ram-mb N]
 */
#include <cpuid.h>
#include <linux/pci_regs.h>
#include <fcntl.h>
#include <linux/memfd.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/vfs.h>
#include <sys/sysmacros.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <unistd.h>
#include <x86intrin.h>

#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include <coyote/cThread.hpp>
#include "loom_switch.hpp"
#include "vm_proto.hpp"

extern "C" {
#include <vfio-user/libvfio-user.h>
}

namespace {

constexpr uint64_t STAGING_SIZE = 1ULL << 20;
constexpr off_t MMAP_UWIN_AT = off_t(0x100000000ULL << 12);   // Loom driver: + uwin offset = the uwin from there

struct State {
    vm::DevHello dev{};
    uint8_t cfg[4096];
    volatile uint8_t *ram = nullptr;                      // our mapping of the guest's RAM file
    uint64_t ram_len = 0;
    dev_t ram_dev = 0; ino_t ram_ino = 0;                 // the RAM file, to recognize it behind QEMU's regions
    std::atomic<uint64_t> layout_ok{0}, layout_bad{0}, high_ok{0};
    volatile uint8_t *bar[vm::NBAR] = {};                 // our own mappings of the BARs' windows (accesses QEMU does not map)
    uint64_t uoff[vm::NBAR] = {};                         // their uwin offsets (bar_layout)
    std::atomic<uint64_t> cfg_rd{0}, cfg_wr{0}, bar_rd{0}, bar_wr{0}, bar_zero{0}, dma_maps{0}, resets{0};
    int fd = -1;                                          // rose's agent: forwarded config accesses (vm::CfgReq)
    uint64_t fwd_rd = 0, fwd_wr = 0, fwd_err = 0;         // (vfu_run_ctx's thread only)
};
State st;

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
int connect_to(const std::string &ip, uint16_t port) {
    for (int i = 0; i < 600; i++) {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(port);
        ::inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
        if (::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) == 0) return fd;
        ::close(fd); usleep(100000);
    }
    return -1;
}

// ---- vfio-user callbacks
// An access to a vendor-specific capability: done on the device by rose's agent (vm_proto.hpp)
ssize_t cfg_forward(char *buf, size_t count, uint32_t off, bool is_write) {
    vm::CfgReq q{'C', uint8_t(is_write), uint8_t(count), 0, off, 0};
    if (is_write) memcpy(&q.val, buf, count);
    vm::CfgRsp r{};
    if (st.fd < 0 || !write_full(st.fd, &q, sizeof(q)) || !read_full(st.fd, &r, sizeof(r)) || r.err) {
        st.fwd_err++; errno = EIO; return -1;
    }
    if (!is_write) memcpy(buf, &r.val, count);
    (is_write ? st.fwd_wr : st.fwd_rd)++;
    return ssize_t(count);
}
ssize_t cfg_access(vfu_ctx_t *, char *buf, size_t count, loff_t off, bool is_write) {
    if (off < 0 || size_t(off) + count > sizeof(st.cfg)) return -1;
    if ((count == 1 || count == 2 || count == 4) && vm::vendor_range(st.dev.cfg, uint32_t(off), uint32_t(count)))
        return cfg_forward(buf, count, uint32_t(off), is_write);
    if (is_write) { st.cfg_wr++; memcpy(st.cfg + off, buf, count); }   // QEMU emulates BARs and MSI-X itself
    else          { st.cfg_rd++; memcpy(buf, st.cfg + off, count); }
    return ssize_t(count);
}
// A BAR's accesses QEMU does not map (around the MSI-X table it emulates, or a client that reads through the socket):
// through our mapping of its window, aligned 1, 2, 4 or 8 B; a BAR rose does not export reads as zeros
template <int B> ssize_t bar_access(vfu_ctx_t *, char *buf, size_t count, loff_t off, bool is_write) {
    if (off < 0 || size_t(off) + count > st.dev.bar[B].size) return -1;
    volatile uint8_t *p = st.bar[B] ? st.bar[B] + off : nullptr;
    if (!p) { st.bar_zero++; if (!is_write) memset(buf, 0, count); return ssize_t(count); }
    if ((count != 1 && count != 2 && count != 4 && count != 8) || off % count) return -1;
    if (is_write) {
        st.bar_wr++;
        switch (count) {
        case 1: *p = uint8_t(buf[0]); break;
        case 2: *reinterpret_cast<volatile uint16_t *>(p) = *reinterpret_cast<uint16_t *>(buf); break;
        case 4: *reinterpret_cast<volatile uint32_t *>(p) = *reinterpret_cast<uint32_t *>(buf); break;
        default: *reinterpret_cast<volatile uint64_t *>(p) = *reinterpret_cast<uint64_t *>(buf);
        }
        _mm_sfence();
    } else {
        st.bar_rd++;
        switch (count) {
        case 1: buf[0] = char(*p); break;
        case 2: *reinterpret_cast<uint16_t *>(buf) = *reinterpret_cast<volatile uint16_t *>(p); break;
        case 4: *reinterpret_cast<uint32_t *>(buf) = *reinterpret_cast<volatile uint32_t *>(p); break;
        default: *reinterpret_cast<uint64_t *>(buf) = *reinterpret_cast<volatile uint64_t *>(p);
        }
    }
    return ssize_t(count);
}
constexpr vfu_region_access_cb_t *BAR_CB[vm::NBAR] = {bar_access<0>, bar_access<1>, bar_access<2>,
                                                      bar_access<3>, bar_access<4>, bar_access<5>};
// The offset in the guest's RAM file that va (libvfio-user's mapping of a region QEMU sent) maps, from
// /proc/self/maps; -1 if va is not a mapping of that file
int64_t ram_file_offset(const void *va) {
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) return -1;
    const unsigned long a = reinterpret_cast<unsigned long>(va);
    unsigned long s, e, off, ino; unsigned maj, mnr; char line[512];
    int64_t r = -1;
    while (r < 0 && fgets(line, sizeof(line), f))
        if (sscanf(line, "%lx-%lx %*s %lx %x:%x %lu", &s, &e, &off, &maj, &mnr, &ino) == 6 && a >= s && a < e &&
            ino == st.ram_ino && maj == major(st.ram_dev) && mnr == minor(st.ram_dev))
            r = int64_t(off + (a - s));
    fclose(f);
    return r;
}
void dma_register(vfu_ctx_t *, vfu_dma_info_t *info) {
    st.dma_maps++;
    const uint64_t g = reinterpret_cast<uint64_t>(info->iova.iov_base), n = info->iova.iov_len;
    const uint64_t low = vm::ram_low(st.ram_len), high = vm::ram_high(st.ram_len);
    // where the plan puts guest physical g in the file: low RAM at its own offset, high RAM from offset low
    int64_t fo = -1;
    if (g + n <= low) fo = int64_t(g);
    else if (g >= vm::HIGH_GPA && g + n <= vm::HIGH_GPA + high) fo = int64_t(low + (g - vm::HIGH_GPA));
    const char *verdict = "not RAM";
    if (fo >= 0 && info->vaddr) {
        volatile uint64_t *ours = reinterpret_cast<volatile uint64_t *>(st.ram + fo);
        volatile uint64_t *qemu = static_cast<volatile uint64_t *>(info->vaddr);
        const uint64_t old = *ours, cookie = 0x4c4f4f4d00000000ULL ^ g;
        *ours = cookie;
        const bool same = *qemu == cookie;
        *ours = old;
        verdict = same ? "layout ok" : "LAYOUT MISMATCH";
        (same ? st.layout_ok : st.layout_bad)++;
        if (same && g >= vm::HIGH_GPA) st.high_ok++;
    } else if (fo >= 0) {
        verdict = "RAM, not mapped here (unchecked)";
    } else if (info->vaddr && (fo = ram_file_offset(info->vaddr)) >= 0) {
        // the guest's RAM where the plan has none (2026-12-10: QEMU on an AMD host moves the RAM above 4 GiB to
        // 1 TiB when RAM + pci-hole64 reach its HyperTransport hole at 1012 GiB): rose maps no IOVA there
        verdict = "GUEST RAM AT AN ADDRESS THE LAYOUT DOES NOT PLAN: LAYOUT MISMATCH (vm_proto.hpp; QEMU moved it?)";
        st.layout_bad++;
    }
    printf("vfu: DMA map guest [%#lx, %#lx) -> file offset %s%#lx: %s\n", (unsigned long) g, (unsigned long) (g + n),
           fo < 0 ? "- " : "", (unsigned long) (fo < 0 ? 0 : fo), verdict);
}
void dma_unregister(vfu_ctx_t *, vfu_dma_info_t *) {}
int reset(vfu_ctx_t *, vfu_reset_type_t t) { st.resets++; printf("vfu: reset (type %d)\n", int(t)); return 0; }

// ---- the interrupt waiter: word v of the line != 0 -> clear it, write vector v's eventfd
__attribute__((target("mwaitx"))) void waiter(vfu_ctx_t *ctx, volatile uint32_t *line, uint32_t nvec,
                                              std::atomic<bool> *stop, std::atomic<uint64_t> *fwd,
                                              std::atomic<uint64_t> *nofd) {
    while (!stop->load(std::memory_order_relaxed)) {
        _mm_monitorx(const_cast<uint32_t *>(line), 0, 0);
        bool any = false;
        for (uint32_t v = 0; v < nvec; v++) if (line[v]) { any = true; break; }
        if (!any) { _mm_mwaitx(2, 0, 2000000); continue; }
        for (uint32_t v = 0; v < nvec; v++) {
            if (!line[v]) continue;
            line[v] = 0;
            if (vfu_irq_trigger(ctx, v) == 0) (*fwd)++; else (*nofd)++;   // no fd: the guest has not enabled it
        }
    }
}

}  // namespace

int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    // the guest's RAM, in whole pages of the shell's huge page (DESIGN.md 32: 2 MiB, or 1 GiB on a 1 GiB-page image):
    // a memfd of that page size (no mount needed; QEMU opens it as /proc/<our pid>/fd/<n>, printed below), or a file
    // on a hugetlbfs of that page size (--ram-file)
    const uint64_t page = loom_switch::huge_page_bytes();
    std::string rose, sock = "/tmp/loom_vfu.sock", ram_file = "memfd";
    uint16_t port = 22400;
    uint64_t ram_mb = 120;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&] { return i + 1 < argc ? argv[++i] : (char *) ""; };
        if (a == "--rose") rose = next();
        else if (a == "--port") port = uint16_t(atoi(next()));
        else if (a == "--sock") sock = next();
        else if (a == "--ram-file") ram_file = next();
        else if (a == "--ram-mb") ram_mb = strtoull(next(), nullptr, 0);
        else { rose.clear(); break; }
    }
    const uint64_t ram_len = ram_mb << 20, page_mb = page ? page >> 20 : 2;
    if (rose.empty() || !ram_mb || ram_mb % page_mb) {
        printf("usage: %s --rose <ip> [--port P] [--sock PATH] [--ram-file memfd | PATH (hugetlbfs)] [--ram-mb N (a multiple of "
               "the shell's huge page, %lu MiB; the guest must fit rose's uwin, vm_proto.hpp)]\n", argv[0],
               (unsigned long) page_mb);
        return 2;
    }
    const bool memfd = ram_file == "memfd";
    if (!memfd) {   // the file system's page must be the shell's (the driver refuses others, vfpga_gup.c)
        struct statfs sf{};
        const std::string dir = ram_file.substr(0, ram_file.find_last_of('/'));
        if (statfs(dir.c_str(), &sf) || uint64_t(sf.f_bsize) != (page ? page : (2ULL << 20))) {
            printf("FAIL: guest RAM file %s: its file system's page is %lu B, the shell's huge page %lu B (mount a "
                   "hugetlbfs of that page size; setup_loom_hosts.sh does for 1 GiB)\n", ram_file.c_str(),
                   (unsigned long) sf.f_bsize, (unsigned long) page);
            return 1;
        }
    }
    const uint64_t ram_lo = vm::ram_low(ram_len), ram_hi = vm::ram_high(ram_len);

    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    coyote::cThread t_data(0, getpid(), 0, nullptr, "loom_fpga");
    printf("vfu: QP exchange with %s on port %u ...\n", rose.c_str(), port);
    void *staging = t_qp.initRDMA(STAGING_SIZE, port, rose.c_str());
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }

    // the guest's RAM: huge pages QEMU maps too (share=on); export 1 = its low part, export 3 = the rest
    int rfd = -1;
    if (memfd) {
        rfd = memfd_create("loom_vm_ram", MFD_HUGETLB | unsigned(__builtin_ctzll(page ? page : (2ULL << 20))) << MFD_HUGE_SHIFT);
        ram_file = "/proc/" + std::to_string(getpid()) + "/fd/" + std::to_string(rfd);
    } else {
        unlink(ram_file.c_str());
        rfd = ::open(ram_file.c_str(), O_CREAT | O_RDWR, 0600);
    }
    if (rfd < 0 || ftruncate(rfd, off_t(ram_len))) { printf("FAIL: guest RAM file %s: %s\n", ram_file.c_str(), strerror(errno)); return 1; }
    void *ram = mmap(nullptr, ram_len, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE, rfd, 0);
    if (ram == MAP_FAILED) { printf("FAIL: mmap guest RAM: %s (enough free huge pages of %lu MiB?)\n", strerror(errno), (unsigned long) page_mb); return 1; }
    printf("vfu: guest RAM file %s\n", ram_file.c_str());
    struct stat rs{};
    if (fstat(rfd, &rs)) { printf("FAIL: fstat guest RAM file: %s\n", strerror(errno)); return 1; }
    st.ram_dev = rs.st_dev; st.ram_ino = rs.st_ino;
    memset(ram, 0, ram_len);
    st.ram = static_cast<volatile uint8_t *>(ram); st.ram_len = ram_len;
    t_data.userMap(ram, ram_len);
    loom_switch::program_export(t_qp, 1, t_data.getCtid(), ram, ram_lo);
    if (ram_hi) loom_switch::program_export(t_qp, 3, t_data.getCtid(), static_cast<uint8_t *>(ram) + ram_lo, ram_hi);
    // the interrupt line (export 2): word v = vector v
    auto *irqbuf = static_cast<volatile uint32_t *>(t_data.getMem({coyote::CoyoteAllocType::HPF, vm::IRQ_LEN}));
    memset(const_cast<uint32_t *>(irqbuf), 0, vm::IRQ_LEN);
    loom_switch::program_export(t_qp, 2, t_data.getCtid(), const_cast<uint32_t *>(irqbuf), vm::IRQ_LEN);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, true, 0, 0));

    const int fd = connect_to(rose, uint16_t(port + 1));
    vm::DrvHello mine{vm::MAGIC, uint32_t(t_data.getCtid()), loom_switch::export_ref(1), ram_len,
                      loom_switch::export_ref(2), reinterpret_cast<uint64_t>(staging), loom_switch::export_ref(3)};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &st.dev, sizeof(st.dev)) || st.dev.magic != vm::MAGIC) {
        printf("FAIL: hello with rose (rose refuses a guest whose span %lu MiB exceeds its uwin; see its log)\n",
               (unsigned long) (vm::span(ram_len) >> 20));
        return 1;
    }
    memcpy(st.cfg, st.dev.cfg, sizeof(st.cfg));
    st.fd = fd;
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, st.dev.staging_va);
    // the BARs: window k (1..n, in BAR order) onto rose's export k, at the uwin offset bar_layout gives it
    const uint64_t need = vm::bar_layout(st.dev.bar, st.uoff), have = loom_switch::uwin_bytes();
    if (!need || need > have) {
        printf("FAIL: the device's exported BARs need %lu MiB of amy's uwin, which has %lu MiB (resize the largest BAR on "
               "rose first: sysfs resourceN_resize)\n", (unsigned long) (need >> 20), (unsigned long) (have >> 20));
        return 1;
    }
    const int dfd = ::open("/dev/loom_fpga_0_v0", O_RDWR | O_CLOEXEC);
    if (dfd < 0) { printf("FAIL: open /dev/loom_fpga_0_v0: %s\n", strerror(errno)); return 1; }
    uint32_t nwin = 0;
    for (int b = 0; b < vm::NBAR; b++) {
        if (!st.dev.bar[b].ref) continue;
        loom_switch::program_window(t_qp, ++nwin, true, t_qp.getCtid(), reinterpret_cast<void *>(st.dev.bar[b].ref),
                                    st.dev.bar[b].size, st.uoff[b], st.dev.ctid);
        void *m = mmap(nullptr, st.dev.bar[b].size, PROT_READ | PROT_WRITE, MAP_SHARED, dfd, MMAP_UWIN_AT + off_t(st.uoff[b]));
        if (m == MAP_FAILED) { printf("FAIL: mmap BAR%d's window: %s\n", b, strerror(errno)); return 1; }
        st.bar[b] = static_cast<volatile uint8_t *>(m);
    }
    char go = 0;
    if (!read_full(fd, &go, 1) || go != 'R') { printf("FAIL: rose not ready\n"); return 1; }
    uint16_t vid, did; memcpy(&vid, st.cfg, 2); memcpy(&did, st.cfg + 2, 2);
    printf("vfu: device %04x:%04x, %u vectors; guest RAM %lu MiB (%s): export 1 = guest physical [0, %#lx), export 3 = "
           "[%#lx, %#lx); interrupt line = export 2; rose's uwin %lu MiB\n", vid, did, st.dev.nvec,
           (unsigned long) ram_mb, ram_file.c_str(), (unsigned long) ram_lo, (unsigned long) (ram_hi ? vm::HIGH_GPA : 0),
           (unsigned long) (ram_hi ? vm::HIGH_GPA + ram_hi : 0), (unsigned long) (st.dev.uwin_len >> 20));
    for (int b = 0, k = 0; b < vm::NBAR; b++) {
        if (!st.dev.bar[b].size) continue;
        const char *msix = (st.dev.bar[b].flags & vm::BAR_MSIX) ? ", MSI-X table (QEMU emulates it)" : "";
        if (st.bar[b])
            printf("vfu: BAR%d %lu B%s: window %d at uwin offset %#lx, first word through Loom %#x\n", b,
                   (unsigned long) st.dev.bar[b].size, msix, ++k, (unsigned long) st.uoff[b],
                   *reinterpret_cast<volatile uint32_t *>(st.bar[b]));
        else
            printf("vfu: BAR%d %lu B%s: not exported, reads as zeros\n", b, (unsigned long) st.dev.bar[b].size, msix);
    }
    const loom_switch::IngressCounters i0 = loom_switch::IngressCounters::read(t_qp);

    // vfio-user
    unlink(sock.c_str());
    vfu_ctx_t *ctx = vfu_create_ctx(VFU_TRANS_SOCK, sock.c_str(), 0, &st, VFU_DEV_TYPE_PCI);
    iovec area[vm::NBAR];
    bool ok = ctx &&
        vfu_pci_init(ctx, VFU_PCI_TYPE_EXPRESS, PCI_HEADER_TYPE_NORMAL, 0) == 0 &&
        (vfu_pci_set_id(ctx, vid, did, *reinterpret_cast<uint16_t *>(st.cfg + 0x2c), *reinterpret_cast<uint16_t *>(st.cfg + 0x2e)), true) &&
        vfu_setup_region(ctx, VFU_PCI_DEV_CFG_REGION_IDX, sizeof(st.cfg), cfg_access,
                         VFU_REGION_FLAG_RW | VFU_REGION_FLAG_ALWAYS_CB, nullptr, 0, -1, 0) == 0;
    for (int b = 0; ok && b < vm::NBAR; b++) {
        if (!st.dev.bar[b].size) continue;
        area[b] = {nullptr, st.dev.bar[b].size};
        ok = st.bar[b] ? vfu_setup_region(ctx, VFU_PCI_DEV_BAR0_REGION_IDX + b, st.dev.bar[b].size, BAR_CB[b],
                                          VFU_REGION_FLAG_RW | VFU_REGION_FLAG_MEM, &area[b], 1, dfd,
                                          uint64_t(MMAP_UWIN_AT + off_t(st.uoff[b]))) == 0
                       : vfu_setup_region(ctx, VFU_PCI_DEV_BAR0_REGION_IDX + b, st.dev.bar[b].size, BAR_CB[b],
                                          VFU_REGION_FLAG_RW | VFU_REGION_FLAG_MEM, nullptr, 0, -1, 0) == 0;
    }
    ok = ok &&
        vfu_setup_device_dma(ctx, LIBVFIO_USER_MAX_DMA_REGIONS, dma_register, dma_unregister) == 0 &&
        vfu_setup_device_reset_cb(ctx, reset) == 0 &&
        vfu_setup_device_nr_irqs(ctx, VFU_DEV_INTX_IRQ, 1) == 0 &&
        vfu_setup_device_nr_irqs(ctx, VFU_DEV_MSIX_IRQ, st.dev.nvec) == 0 &&
        vfu_realize_ctx(ctx) == 0;
    if (!ok) { printf("FAIL: vfio-user setup: %s\n", strerror(errno)); return 1; }
    printf("vfu: listening on %s\n", sock.c_str());
    if (vfu_attach_ctx(ctx) < 0) { printf("FAIL: vfio-user attach: %s\n", strerror(errno)); return 1; }
    printf("vfu: QEMU attached\n");

    std::atomic<bool> stop{false};
    std::atomic<uint64_t> fwd{0}, nofd{0};
    unsigned a, b, c, d;
    const bool mw = __get_cpuid(0x80000001, &a, &b, &c, &d) && (c & (1u << 29));
    if (!mw) { printf("FAIL: no MONITORX/MWAITX\n"); return 1; }
    std::thread w(waiter, ctx, irqbuf, st.dev.nvec, &stop, &fwd, &nofd);
    for (;;) {
        const int r = vfu_run_ctx(ctx);
        if (r < 0 && errno == EINTR) continue;
        if (r < 0) { printf("vfu: client gone (%s)\n", strerror(errno)); break; }
    }
    stop = true;
    w.join();
    const loom_switch::IngressCounters i1 = loom_switch::IngressCounters::read(t_qp);
    printf("vfu: config reads %lu writes %lu | BAR accesses through the socket: reads %lu writes %lu, zero-filled %lu | DMA maps %lu | "
           "resets %lu | interrupts forwarded %lu, without an eventfd %lu\n", (unsigned long) st.cfg_rd.load(),
           (unsigned long) st.cfg_wr.load(), (unsigned long) st.bar_rd.load(), (unsigned long) st.bar_wr.load(),
           (unsigned long) st.bar_zero.load(), (unsigned long) st.dma_maps.load(), (unsigned long) st.resets.load(),
           (unsigned long) fwd.load(), (unsigned long) nofd.load());
    printf("vfu: config accesses forwarded to rose (vendor-specific capabilities): %lu reads, %lu writes, %lu failed\n",
           (unsigned long) st.fwd_rd, (unsigned long) st.fwd_wr, (unsigned long) st.fwd_err);
    if (ram_hi && st.dma_maps && !st.high_ok) {   // a guest with RAM above 2 GiB must have shown it at 4 GiB
        printf("vfu: the guest's RAM above 2 GiB never appeared at guest physical 4 GiB: LAYOUT MISMATCH\n");
        st.layout_bad++;
    }
    printf("vfu: guest RAM regions checked against the layout: %lu ok, %lu MISMATCH\n", (unsigned long) st.layout_ok.load(),
           (unsigned long) st.layout_bad.load());
    printf("vfu (amy) Loom ingress counters (deltas):\n");
    loom_switch::print_ingress_delta(i0, i1);
    vfu_destroy_ctx(ctx);
    ::close(dfd);
    const vm::CfgReq done{'D', 0, 0, 0, 0, 0};
    write_full(fd, &done, sizeof(done));
    read_full(fd, &go, 1);
    ::close(fd);
    for (uint32_t k = 1; k <= nwin; k++) loom_switch::release_window(t_qp, k);
    for (int b = 0; b < vm::NBAR; b++) if (st.bar[b]) munmap(const_cast<uint8_t *>(st.bar[b]), st.dev.bar[b].size);
    loom_switch::release_export(t_qp, 1);
    loom_switch::release_export(t_qp, 2);
    if (ram_hi) loom_switch::release_export(t_qp, 3);
    t_data.userUnmap(ram);
    munmap(ram, ram_len);
    ::close(rfd);
    if (!memfd) unlink(ram_file.c_str());
    t_qp.connSync(true);
    printf("LOOM VFU DONE\n");
    return 0;
}
