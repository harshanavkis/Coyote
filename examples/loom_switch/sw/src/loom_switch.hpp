#pragma once

#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <dirent.h>
#include <sys/mman.h>
#include <coyote/cThread.hpp>

/**
 * The switch's CSR page (hw/src/hdl/loom_ctrl.sv) and window programming.
 * Word numbers follow examples/loom where the register survives.
 */
namespace loom_switch {

// Word indices
constexpr uint32_t TBL_IDX         = 0;
constexpr uint32_t TBL_CFG         = 1;    // bit0 valid, bit1 route (0 local, 1 rdma)
constexpr uint32_t TBL_PID         = 2;    // [5:0] pid (local: destination; rdma: QP owner), [13:8] far pid
constexpr uint32_t TBL_BASE        = 3;
constexpr uint32_t TBL_LEN         = 4;
constexpr uint32_t TBL_COMMIT      = 5;
constexpr uint32_t TBL_USTART      = 80;   // the window's start in the uwin
// This host's export table: where peers' self-describing packets may land
constexpr uint32_t EXP_IDX         = 176;
constexpr uint32_t EXP_CFG         = 177;  // bit0 valid
constexpr uint32_t EXP_PID         = 178;  // the landing address space
constexpr uint32_t EXP_BASE        = 179;  // the landing VA
constexpr uint32_t EXP_LEN         = 180;
constexpr uint32_t EXP_COMMIT      = 181;
constexpr uint32_t ORD_CTL         = 216;  // [15:0] quiet-bus cycles a loom_rd turn waits for; [31:16] loom_rx release delay (jigsaw U4/U2)
constexpr uint32_t ORD_CNT         = 217;  // 217 turns queued with the bus busy, 218 cycles waiting for quiet, 219 cycles held by the delay
constexpr uint32_t RD_CTL          = 184;  // [5:0] the QP owner the get responses go out on; [8] read-ahead off; [9] early start
// Gets (loom_ctrl.sv 136-143): a read of an rdma window is a get
constexpr uint32_t GET_SENT        = 136;  // get requests sent
constexpr uint32_t GET_JOBS        = 138;  // responder: requests taken
constexpr uint32_t GET_ERRS        = 139;  // responder: error completions (bad requests)
constexpr uint32_t GET_PKTS        = 140;  // responder: response packets
constexpr uint32_t GET_CMPS        = 141;  // responder: completions
constexpr uint32_t GET_WAIT        = 142;  // responder: cycles a request waited on the window or sq_wr
constexpr uint32_t GET_STARVE      = 143;  // responder: cycles a packet waited for its read data
// Reads on the uwin (loom_ctrl.sv 192-198, loom_read)
constexpr uint32_t RD_READS        = 192;  // reads taken
constexpr uint32_t RD_DONE         = 193;  // reads answered
constexpr uint32_t RD_FAILED       = 194;  // reads answered with all ones
constexpr uint32_t RD_FAR_ERR      = 195;  // ... because the far side rejected the get
constexpr uint32_t RD_SLOT_WAIT    = 196;  // cycles a read waited for a free slot
constexpr uint32_t RD_STRAY        = 197;  // completions for no outstanding get (must be 0)
constexpr uint32_t RD_LINES        = 198;  // answer lines into the read buffer
// read-ahead (loom_read, DESIGN.md 17; on unless RD_CTL bit 8)
constexpr uint32_t RD_RA_READS      = 199;  // reads answered from read-ahead
constexpr uint32_t RD_RA_BLOCKS     = 200;  // read-ahead blocks (pages) requested
constexpr uint32_t RD_RA_STARTS     = 201;  // streams started
constexpr uint32_t RD_RA_DROP_READ  = 202;  // streams dropped by a read that did not continue
constexpr uint32_t RD_RA_DROP_STORE = 203;  // ... by an inline store landing here
constexpr uint32_t RD_RA_DROP_PKT   = 204;  // ... by a packet landing here
constexpr uint32_t RD_RA_DROP_WRITE = 205;  // ... by a write into the uwin
constexpr uint64_t RD_CTL_RA_OFF    = 1ULL << 8;
constexpr uint64_t RD_CTL_RA_EARLY  = 1ULL << 9;    // a stream starts on the second consecutive read (the first rule)
constexpr uint64_t RD_CTL_RA_DRAIN  = 1ULL << 10;   // a new stream waits until the dropped one's blocks have all arrived
                                                    // (the rule before 2026-12-04; images from then on)
// RD_CTL [21:16] the most pages read-ahead fetches ahead, [29:24] the pages ahead at a stream's start (0 = defaults)
inline uint64_t rd_ctl_ra(uint64_t rd_ctl, bool off, unsigned dmax, unsigned d0) {
    rd_ctl &= ~(RD_CTL_RA_OFF | (0x3FULL << 16) | (0x3FULL << 24));
    return rd_ctl | (off ? RD_CTL_RA_OFF : 0) | (uint64_t(dmax & 0x3F) << 16) | (uint64_t(d0 & 0x3F) << 24);
}
constexpr uint32_t RDMA_STAGING_VA = 16;
constexpr uint32_t RX_FWD          = 36;
constexpr uint32_t RX_DROP         = 41;
constexpr uint32_t CYC             = 48;
constexpr uint32_t TX_CTL          = 66;
constexpr uint32_t TX_STATE        = 67;
constexpr uint32_t TX_ACKS         = 68;
constexpr uint32_t RX_CTL          = 76;     // [3:0] landings loom_rx keeps in the shell, posted and not complete (0 = no limit; reset 4; DESIGN.md 38)
// Where the cycles go (loom_ctrl.sv)
constexpr uint32_t TX_WINFULL      = 69;   // an rdma packet waited on the ack window
constexpr uint32_t TX_REQWAIT      = 70;   // an rdma packet waited on sq_wr.ready
constexpr uint32_t WR_WAIT_LOCAL   = 72;   // a local request waited on sq_wr.ready
constexpr uint32_t WR_WAIT_RDMA    = 73;   // an rdma request waited on sq_wr.ready
constexpr uint32_t RX_FIFO_FULL    = 14;   // loom_rx's ingress FIFO refused a beat
constexpr uint32_t RX_BP           = 30;   // loom_rx refused a beat the FIFO offered
constexpr uint32_t RX_MOVE         = 42;   // loom_rx forwarded a beat
constexpr uint32_t RX_STARVE       = 43;   // loom_rx had nothing to forward
constexpr uint32_t RX_STALL        = 44;   // loom_rx had a beat, the host write was not ready
// Ingress counters, 88-94, then its debug counters, 95-108 (loom_ctrl.sv)
constexpr uint32_t ING_BURSTS      = 88;
constexpr uint32_t ING_DROPS       = 89;
constexpr uint32_t ING_PKT_LOCAL   = 90;
constexpr uint32_t ING_PKT_RDMA    = 91;
constexpr uint32_t ING_STORES      = 92;
constexpr uint32_t ING_STORE_DROPS = 93;
constexpr uint32_t ING_FLUSHES     = 94;
constexpr uint32_t ING_DBG         = 95;
constexpr int      N_ING           = 21;
constexpr int      I_DBG           = ING_DBG - ING_BURSTS;   // first debug counter in IngressCounters

inline const char *const ING_NAMES[N_ING] = {
    "bursts", "bursts dropped", "local packets", "rdma packets",
    "stores", "partial words", "idle flushes",
    "host out bp", "net out bp", "send fifo empty",
    "W wait: no aw", "W wait: B slot", "W wait: fifo", "W wait: queue", "W wait: stores",
    "drop: no window", "drop: past end",
    "bursts 1 beat", "bursts 2-4", "bursts >4", "misaligned"};

// reserve_va: an address range to import a peer's dma-buf at, aligned to the
// largest huge page, so the driver can map the peer's contiguous BAR pages as
// huge TLB entries (vfpga_gup.c coalesces 4 KiB pages only at VAs aligned to
// the shell's huge page). At a 4 KiB-aligned VA every page takes a small-TLB
// entry, and a window larger than the small TLB is served through page faults.
// The user data window's size: the upper half of the U280's bypass BAR (BAR4 of the QDMA static 913f, or of the
// XDMA static 903f), as the driver and cr_ctrl.tcl place it (BPSS_BAR_BITS; 256 MB BAR: 128 MiB). 0 if none found.
inline uint64_t uwin_bytes() {
    auto rd = [](const std::string &f) { char b[64] = {0}; FILE *p = fopen(f.c_str(), "r");
                                         if (p) { if (!fgets(b, sizeof(b), p)) b[0] = 0; fclose(p); } return std::string(b); };
    DIR *dir = opendir("/sys/bus/pci/devices");
    if (!dir) return 0;
    uint64_t len = 0;
    for (dirent *e; !len && (e = readdir(dir));) {
        const std::string d = std::string("/sys/bus/pci/devices/") + e->d_name;
        const std::string dev = rd(d + "/device");
        if (rd(d + "/vendor").rfind("0x10ee", 0) != 0 || (dev.rfind("0x913f", 0) != 0 && dev.rfind("0x903f", 0) != 0)) continue;
        FILE *f = fopen((d + "/resource").c_str(), "r");
        unsigned long long s = 0, x = 0, fl = 0;
        for (int i = 0; f && i <= 4; i++) if (fscanf(f, "%llx %llx %llx", &s, &x, &fl) != 3) { s = x = 0; break; }
        if (f) fclose(f);
        if (x > s && x - s + 1 >= (256ULL << 20)) len = (x - s + 1) / 2;
    }
    closedir(dir);
    return len;
}

// The shell's huge page (TLBL_BITS: 2 MiB, or 1 GiB on the 1 GiB-page images, DESIGN.md 32), as the driver reports
// it (sysfs cyt_attr_cnfg "tlb hugepage page size"); 0 if not readable (no card, or not root). Every huge-page buffer
// the switch's MMU maps must have this page size: the driver refuses others (vfpga_gup.c).
inline uint64_t huge_page_bytes() {
    FILE *f = fopen("/sys/kernel/loom_sysfs_0/cyt_attr_cnfg", "r");
    if (!f) return 0;
    char line[256];
    unsigned long long v = 0;
    while (fgets(line, sizeof(line), f)) if (sscanf(line, "tlb hugepage page size: %llu", &v) == 1) break;
    fclose(f);
    return v;
}
// The hugetlbfs mount for that page size: /dev/hugepages (the hosts' default, 2 MiB) or /dev/hugepages1G
// (setup_loom_hosts.sh mounts it for a 1 GiB-page image)
inline std::string huge_dir(uint64_t page = huge_page_bytes()) {
    return page == (1ULL << 30) ? "/dev/hugepages1G" : "/dev/hugepages";
}

// 1 GiB-aligned (the largest huge page a shell may use; 2 MiB-aligned for a 2 MiB-page shell, as before)
inline void *reserve_va(uint64_t len) {
    constexpr uint64_t HUGE = 1ULL << 30;
    void *p = mmap(nullptr, len + HUGE, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) throw std::runtime_error("mmap for a reserved address failed");
    const uint64_t a = (reinterpret_cast<uint64_t>(p) + HUGE - 1) & ~(HUGE - 1);
    return reinterpret_cast<void *>(a);
}

inline void csr_write(coyote::cThread &t, uint32_t word, uint64_t val) { t.setCSR(val, word); }
inline uint64_t csr_read(coyote::cThread &t, uint32_t word) { return t.getCSR(word); }

// A remote reference: what an rdma window's base holds, and what every
// packet's RETH carries - export idx of the far host, offset into it
inline uint64_t export_ref(uint32_t idx, uint64_t off = 0) { return (uint64_t(idx) << 40) | off; }

// One window: uwin bytes [ustart, ustart + len) land at base + offset under
// pid (local), or, over pid's QP (rdma), at the far host's export
// reference base + offset (base = export_ref(idx, off) from that host).
// Reading an rdma window reads those bytes of the far host's export (a
// failed read returns all ones); the far host answers with
// set_response_qp done.
inline void program_window(coyote::cThread &t, uint32_t win, bool rdma, uint32_t pid,
                           const void *base, uint64_t len, uint64_t ustart,
                           uint32_t dst_pid = 0) {
    csr_write(t, TBL_IDX,    win);
    csr_write(t, TBL_CFG,    0b01 | (rdma ? 0b10 : 0b00));
    csr_write(t, TBL_PID,    (uint64_t(dst_pid & 0x3F) << 8) | (pid & 0x3F));
    csr_write(t, TBL_BASE,   reinterpret_cast<uint64_t>(base));
    csr_write(t, TBL_LEN,    len);
    csr_write(t, TBL_USTART, ustart);
    csr_write(t, TBL_COMMIT, 1);
    // The table writes are posted, and they reach the vFPGA on a different
    // port than data written to the uwin afterwards: read back so the entry
    // is in place before anything is written through it
    (void) csr_read(t, TBL_IDX);
}

// This host answers peers' gets on pid's QP (the QP owner's ctid)
inline void set_response_qp(coyote::cThread &t, uint32_t pid) {
    csr_write(t, RD_CTL, pid & 0x3F);
    (void) csr_read(t, RD_CTL);
}

inline void release_window(coyote::cThread &t, uint32_t win) {
    csr_write(t, TBL_IDX,    win);
    csr_write(t, TBL_CFG,    0);
    csr_write(t, TBL_COMMIT, 1);
}

// Export idx (0..15): peers' packets for export_ref(idx, off) land at
// base + off under pid, if off + their length <= len; anything else is
// dropped (and counted) by loom_rx
inline void program_export(coyote::cThread &t, uint32_t idx, uint32_t pid, const void *base, uint64_t len) {
    csr_write(t, EXP_IDX,    idx);
    csr_write(t, EXP_CFG,    1);
    csr_write(t, EXP_PID,    pid & 0x3F);
    csr_write(t, EXP_BASE,   reinterpret_cast<uint64_t>(base));
    csr_write(t, EXP_LEN,    len);
    csr_write(t, EXP_COMMIT, 1);
    (void) csr_read(t, EXP_IDX);     // in place before a peer can send
}

inline void release_export(coyote::cThread &t, uint32_t idx) {
    csr_write(t, EXP_IDX,    idx);
    csr_write(t, EXP_CFG,    0);
    csr_write(t, EXP_COMMIT, 1);
}

struct IngressCounters {
    uint64_t v[N_ING];
    static IngressCounters read(coyote::cThread &t) {
        IngressCounters c;
        for (int i = 0; i < N_ING; i++) c.v[i] = csr_read(t, ING_BURSTS + i);
        return c;
    }
};

// Counters [first, first + n) that moved from a to b, as "name delta" pairs
inline void print_ingress_delta(const IngressCounters &a, const IngressCounters &b,
                                int first = 0, int n = N_ING) {
    for (int i = first; i < first + n; i++)
        if (b.v[i] != a.v[i])
            printf("    %-17s %lu\n", ING_NAMES[i], (unsigned long) (b.v[i] - a.v[i]));
}

} // namespace loom_switch
