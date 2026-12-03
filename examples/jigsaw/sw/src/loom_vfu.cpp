/**
 * loom_vfu - Jigsaw on Loom, VM: a remote PCIe device for an unmodified QEMU (vfio-user-pci) on amy.
 *
 * The device is on rose (remote_ptdma --dev --vm). QEMU talks vfio-user to this server over a UNIX socket; between
 * setup and teardown neither this server nor rose's agent is on the data path:
 *   - config space: rose's snapshot of the device's (BAR addresses and enables cleared); QEMU places the BARs and
 *     emulates the MSI-X table itself, as for vfio-pci
 *   - BAR2: QEMU maps amy's Loom window 1 (an fd of Loom's driver at MMAP_UWIN), which is rose's export of the BAR:
 *     the guest's loads and stores of its registers go through Loom with no exit
 *   - DMA: the guest's RAM is a hugetlbfs file this server creates and exports through Loom (export 1, offset = guest
 *     physical address); QEMU maps the same file (memory-backend-file, share=on). rose maps IOVA = guest physical
 *     address onto its window 1, so the device's DMA lands in (and reads from) the guest's RAM
 *   - interrupts: the device's MSI-X messages land in amy's interrupt line (export 2, word v = vector v); a thread
 *     waits on the line (MONITORX/MWAITX) and writes the vector's eventfd, which QEMU gave us as its KVM irqfd
 *
 *   loom_vfu --rose <ip> [--port P] [--sock PATH] [--ram-file PATH] [--ram-mb N]
 */
#include <cpuid.h>
#include <linux/pci_regs.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/socket.h>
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
constexpr off_t MMAP_UWIN_OFF = 0x4 << 12;                // Loom driver: vm_pgoff 4 = the user data window

struct State {
    vm::DevHello dev{};
    uint8_t cfg[4096];
    volatile uint8_t *bar2 = nullptr;                     // our own mapping of the window (accesses QEMU does not map)
    std::atomic<uint64_t> cfg_rd{0}, cfg_wr{0}, bar_rd{0}, bar_wr{0}, bar5{0}, dma_maps{0}, resets{0};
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
ssize_t cfg_access(vfu_ctx_t *, char *buf, size_t count, loff_t off, bool is_write) {
    if (off < 0 || size_t(off) + count > sizeof(st.cfg)) return -1;
    if (is_write) { st.cfg_wr++; memcpy(st.cfg + off, buf, count); }   // QEMU emulates BARs and MSI-X itself
    else          { st.cfg_rd++; memcpy(buf, st.cfg + off, count); }
    return ssize_t(count);
}
// BAR2 accesses QEMU does not map (it maps the whole BAR; kept for a client that reads through the socket)
ssize_t bar2_access(vfu_ctx_t *, char *buf, size_t count, loff_t off, bool is_write) {
    if (off < 0 || size_t(off) + count > st.dev.bar2_size || (count != 4 && count != 8) || off % count) return -1;
    volatile uint8_t *p = st.bar2 + off;
    if (is_write) { st.bar_wr++; if (count == 4) *reinterpret_cast<volatile uint32_t *>(p) = *reinterpret_cast<uint32_t *>(buf);
                                  else *reinterpret_cast<volatile uint64_t *>(p) = *reinterpret_cast<uint64_t *>(buf);
                                  _mm_sfence(); }
    else          { st.bar_rd++; if (count == 4) *reinterpret_cast<uint32_t *>(buf) = *reinterpret_cast<volatile uint32_t *>(p);
                                  else *reinterpret_cast<uint64_t *>(buf) = *reinterpret_cast<volatile uint64_t *>(p); }
    return ssize_t(count);
}
// BAR5 holds only the MSI-X table and PBA, which QEMU emulates
ssize_t bar5_access(vfu_ctx_t *, char *buf, size_t count, loff_t, bool is_write) {
    st.bar5++;
    if (!is_write) memset(buf, 0, count);
    return ssize_t(count);
}
void dma_register(vfu_ctx_t *, vfu_dma_info_t *info) {
    st.dma_maps++;
    printf("vfu: DMA map guest [%#lx, %#lx)\n", (unsigned long) reinterpret_cast<uint64_t>(info->iova.iov_base),
           (unsigned long) (reinterpret_cast<uint64_t>(info->iova.iov_base) + info->iova.iov_len));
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
    std::string rose, sock = "/tmp/loom_vfu.sock", ram_file = "/dev/hugepages/loom_vm_ram";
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
    const uint64_t ram_len = ram_mb << 20;
    if (rose.empty() || ram_mb % 2 || ram_len > vm::RAM_MAX) {
        printf("usage: %s --rose <ip> [--port P] [--sock PATH] [--ram-file PATH (hugetlbfs)] [--ram-mb N (even, <= %lu)]\n",
               argv[0], (unsigned long) (vm::RAM_MAX >> 20));
        return 2;
    }

    coyote::cThread t_qp(0, getpid(), 0, nullptr, "loom_fpga");
    coyote::cThread t_data(0, getpid(), 0, nullptr, "loom_fpga");
    printf("vfu: QP exchange with %s on port %u ...\n", rose.c_str(), port);
    void *staging = t_qp.initRDMA(STAGING_SIZE, port, rose.c_str());
    if (!staging) { printf("FAIL: initRDMA\n"); return 1; }

    // the guest's RAM: a hugetlbfs file QEMU maps too (share=on), exported whole (offset = guest physical address)
    unlink(ram_file.c_str());
    const int rfd = ::open(ram_file.c_str(), O_CREAT | O_RDWR, 0600);
    if (rfd < 0 || ftruncate(rfd, off_t(ram_len))) { printf("FAIL: guest RAM file %s: %s\n", ram_file.c_str(), strerror(errno)); return 1; }
    void *ram = mmap(nullptr, ram_len, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_POPULATE, rfd, 0);
    if (ram == MAP_FAILED) { printf("FAIL: mmap guest RAM: %s\n", strerror(errno)); return 1; }
    memset(ram, 0, ram_len);
    t_data.userMap(ram, ram_len);
    loom_switch::program_export(t_qp, 1, t_data.getCtid(), ram, ram_len);
    // the interrupt line (export 2): word v = vector v
    auto *irqbuf = static_cast<volatile uint32_t *>(t_data.getMem({coyote::CoyoteAllocType::HPF, vm::IRQ_LEN}));
    memset(const_cast<uint32_t *>(irqbuf), 0, vm::IRQ_LEN);
    loom_switch::program_export(t_qp, 2, t_data.getCtid(), const_cast<uint32_t *>(irqbuf), vm::IRQ_LEN);
    loom_switch::csr_write(t_qp, loom_switch::RD_CTL, loom_switch::rd_ctl_ra(t_qp.getCtid() & 0x3F, true, 0, 0));

    const int fd = connect_to(rose, uint16_t(port + 1));
    vm::DrvHello mine{vm::MAGIC, uint32_t(t_data.getCtid()), loom_switch::export_ref(1), ram_len,
                      loom_switch::export_ref(2), reinterpret_cast<uint64_t>(staging)};
    if (fd < 0 || !write_full(fd, &mine, sizeof(mine)) || !read_full(fd, &st.dev, sizeof(st.dev)) || st.dev.magic != vm::MAGIC) {
        printf("FAIL: hello with rose\n"); return 1;
    }
    memcpy(st.cfg, st.dev.cfg, sizeof(st.cfg));
    loom_switch::csr_write(t_qp, loom_switch::RDMA_STAGING_VA, st.dev.staging_va);
    loom_switch::program_window(t_qp, 1, true, t_qp.getCtid(), reinterpret_cast<void *>(st.dev.r_ref), st.dev.bar2_size, 0, st.dev.ctid);
    st.bar2 = static_cast<volatile uint8_t *>(t_qp.mapUwin(st.dev.bar2_size));
    char go = 0;
    if (!read_full(fd, &go, 1) || go != 'R') { printf("FAIL: rose not ready\n"); return 1; }
    uint16_t vid, did; memcpy(&vid, st.cfg, 2); memcpy(&did, st.cfg + 2, 2);
    printf("vfu: device %04x:%04x, BAR2 %lu B through window 1, BAR5 %lu B (MSI-X table), %u vectors; guest RAM %lu MiB "
           "(%s) = export 1, interrupt line = export 2\n", vid, did, (unsigned long) st.dev.bar2_size,
           (unsigned long) st.dev.bar5_size, st.dev.nvec, (unsigned long) ram_mb, ram_file.c_str());
    printf("vfu: BAR2 first registers through Loom: %#x %#x %#x\n", *reinterpret_cast<volatile uint32_t *>(st.bar2 + 0x1000),
           *reinterpret_cast<volatile uint32_t *>(st.bar2 + 0x1008), *reinterpret_cast<volatile uint32_t *>(st.bar2 + 0x1100));
    const loom_switch::IngressCounters i0 = loom_switch::IngressCounters::read(t_qp);

    // vfio-user
    unlink(sock.c_str());
    vfu_ctx_t *ctx = vfu_create_ctx(VFU_TRANS_SOCK, sock.c_str(), 0, &st, VFU_DEV_TYPE_PCI);
    const int dfd = ::open("/dev/loom_fpga_0_v0", O_RDWR | O_CLOEXEC);
    iovec bar2_area{nullptr, st.dev.bar2_size};
    bool ok = ctx && dfd >= 0 &&
        vfu_pci_init(ctx, VFU_PCI_TYPE_EXPRESS, PCI_HEADER_TYPE_NORMAL, 0) == 0 &&
        (vfu_pci_set_id(ctx, vid, did, *reinterpret_cast<uint16_t *>(st.cfg + 0x2c), *reinterpret_cast<uint16_t *>(st.cfg + 0x2e)), true) &&
        vfu_setup_region(ctx, VFU_PCI_DEV_CFG_REGION_IDX, sizeof(st.cfg), cfg_access,
                         VFU_REGION_FLAG_RW | VFU_REGION_FLAG_ALWAYS_CB, nullptr, 0, -1, 0) == 0 &&
        vfu_setup_region(ctx, VFU_PCI_DEV_BAR2_REGION_IDX, st.dev.bar2_size, bar2_access,
                         VFU_REGION_FLAG_RW | VFU_REGION_FLAG_MEM, &bar2_area, 1, dfd, uint64_t(MMAP_UWIN_OFF)) == 0 &&
        vfu_setup_region(ctx, VFU_PCI_DEV_BAR5_REGION_IDX, st.dev.bar5_size, bar5_access,
                         VFU_REGION_FLAG_RW | VFU_REGION_FLAG_MEM, nullptr, 0, -1, 0) == 0 &&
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
    printf("vfu: config reads %lu writes %lu | BAR2 through the socket: reads %lu writes %lu | BAR5 %lu | DMA maps %lu | "
           "resets %lu | interrupts forwarded %lu, without an eventfd %lu\n", (unsigned long) st.cfg_rd.load(),
           (unsigned long) st.cfg_wr.load(), (unsigned long) st.bar_rd.load(), (unsigned long) st.bar_wr.load(),
           (unsigned long) st.bar5.load(), (unsigned long) st.dma_maps.load(), (unsigned long) st.resets.load(),
           (unsigned long) fwd.load(), (unsigned long) nofd.load());
    printf("vfu (amy) Loom ingress counters (deltas):\n");
    loom_switch::print_ingress_delta(i0, i1);
    vfu_destroy_ctx(ctx);
    ::close(dfd);
    go = 'D';
    write_full(fd, &go, 1);
    read_full(fd, &go, 1);
    ::close(fd);
    loom_switch::release_window(t_qp, 1);
    loom_switch::release_export(t_qp, 1);
    loom_switch::release_export(t_qp, 2);
    t_data.userUnmap(ram);
    munmap(ram, ram_len);
    ::close(rfd);
    unlink(ram_file.c_str());
    t_qp.unmapUwin();
    t_qp.connSync(true);
    printf("LOOM VFU DONE\n");
    return 0;
}
