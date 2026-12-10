// Jigsaw on Loom, VM: what rose's agent (remote_ptdma --dev --vm) and amy's vfio-user server (loom_vfu) exchange
// over TCP: at setup the hellos; then only the guest's config accesses to the device's vendor-specific capabilities
// (the device's own registers: an NVIDIA GPU reads its UUID through a mailbox there at load, DESIGN.md 11), which
// rose's agent does on the device through vfio's config region; 'D' ends the VM. The data path never crosses it.
//
// Address plan (no vIOMMU: the guest's DMA addresses are guest physical addresses, GPA). QEMU runs q35 with
// max-ram-below-4g=2G (run_vm.sh), so the guest's RAM of R bytes is
//   low  = GPA [0, L),             L = min(R, 2 GiB), file offset 0
//   high = GPA [4 GiB, 4 GiB + H), H = R - L,         file offset L   (only for R > 2 GiB)
// and GPA [L, 4 GiB) holds no RAM; the interrupt window sits there, at IRQ_U.
//   rose: IOVA = GPA -> rose's uwin at the same offset (VFIO type1; only the RAM and the interrupt window are mapped)
//         window 1: uwin [0, L)                 -> amy's export 1 = the low RAM
//         window 3: uwin [4 GiB, 4 GiB + H)     -> amy's export 3 = the high RAM
//         window 2: uwin [IRQ_U, IRQ_U + 2 MiB) -> amy's export 2 = the interrupt line
//         exports 1..n = the device's memory BARs vfio can map (in BAR order; the MSI-X table's BAR too)
//         MSI-X entry v -> IOVA IRQ_U + 4 v, data IRQ_DATA0 + v: the message lands in word v of amy's interrupt line
//   amy:  windows 1..n: one per exported BAR (bar_layout: largest first, each at a uwin offset aligned to its size and
//         at least 2 MiB), onto rose's exports 1..n; QEMU maps window k as the guest's BAR. amy's uwin must hold them
//         all: a larger BAR (an H200's 256 GiB BAR2) is resized on rose first (sysfs resourceN_resize).
// rose's uwin (128 GiB on the 256 GiB BAR, loom_switch DESIGN.md 30) bounds the guest: span(R) <= uwin.
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>

namespace vm {
constexpr uint32_t MAGIC = 0x4a494750;                  // "JIGP" (config forwarding; "JIGO" several BARs; "JIGN" BAR2+BAR5)
constexpr uint64_t LOW_MAX = 2ULL << 30;                // q35 max-ram-below-4g (run_vm.sh)
constexpr uint64_t HIGH_GPA = 4ULL << 30;               // where q35 puts the RAM above LOW_MAX
constexpr uint64_t IRQ_U = 0xF0000000ULL, IRQ_LEN = 2ULL << 20;   // in the gap [LOW_MAX, 4 GiB): no RAM there
constexpr uint32_t IRQ_DATA0 = 0x1a5e0001;              // MSI-X data of vector v: IRQ_DATA0 + v (never 0)
constexpr uint32_t MAX_VEC = 16;                        // one 64 B interrupt line: 16 words of 4 B

constexpr int NBAR = 6;
constexpr uint32_t BAR_MEM64 = 1, BAR_PREFETCH = 2, BAR_MSIX = 4;   // BAR_MSIX: the MSI-X table is in this BAR
struct Bar {
    uint64_t size;                                       // 0: no memory BAR (none, an I/O BAR, a 64-bit BAR's upper half)
    uint64_t ref;                                        // rose's export of it (export_ref), 0: not exported (QEMU emulates)
    uint32_t flags, rsvd;
};

inline uint64_t ram_low(uint64_t ram)  { return std::min(ram, LOW_MAX); }
inline uint64_t ram_high(uint64_t ram) { return ram - ram_low(ram); }
// the uwin span rose maps for the device: to the end of the high RAM, at least past the interrupt window
inline uint64_t span(uint64_t ram) { return std::max<uint64_t>(IRQ_U + IRQ_LEN, ram_high(ram) ? HIGH_GPA + ram_high(ram) : 0); }
// amy's uwin offsets of the exported BARs (uoff[i], ~0 if not exported), largest first, each aligned to its size (at
// least 2 MiB); returns the uwin bytes they need
inline uint64_t bar_layout(const Bar *bar, uint64_t *uoff) {
    uint64_t end = 0;
    bool done[NBAR] = {};
    for (int n = 0; n < NBAR; n++) uoff[n] = ~0ULL;
    for (;;) {
        int b = -1;
        for (int i = 0; i < NBAR; i++)
            if (bar[i].ref && !done[i] && (b < 0 || bar[i].size > bar[b].size)) b = i;
        if (b < 0) return end;
        const uint64_t a = std::max<uint64_t>(bar[b].size, 2ULL << 20);
        uoff[b] = (end + a - 1) / a * a; end = uoff[b] + a; done[b] = true;
    }
}

struct DevHello {                                        // rose -> amy
    uint32_t magic, ctid;
    uint64_t staging_va;
    Bar bar[NBAR];
    uint64_t uwin_len;                                   // rose's uwin: the guest must fit, span(ram) <= uwin_len
    uint32_t nvec, rsvd;
    uint8_t cfg[4096];                                   // the device's config space, BAR addresses and enables cleared
};
// After rose's 'R': amy -> rose CfgReq ('C' an access, answered by a CfgRsp; 'D' the VM is done)
struct CfgReq { uint8_t tag, write, len, rsvd; uint32_t off, val; };
struct CfgRsp { uint32_t val; int32_t err; };
// Config bytes [off, off + len) lie inside one vendor-specific capability (ID 0x09, its length at +2; extended ID
// 0x000b, its length in the VSEC header's bits 31:20): those accesses are forwarded, and rose serves no others
inline bool vendor_range(const uint8_t *cfg, uint32_t off, uint32_t len) {
    for (uint32_t p = cfg[0x34] & ~3u, k = 0; p >= 0x40 && p < 0x100 && k < 48; p = cfg[p + 1] & ~3u, k++)
        if (cfg[p] == 0x09 && off >= p && off + len <= p + cfg[p + 2]) return true;
    for (uint32_t p = 0x100, k = 0; p >= 0x100 && p + 8 <= 4096 && k < 64; k++) {
        uint32_t h, v; memcpy(&h, cfg + p, 4); memcpy(&v, cfg + p + 4, 4);
        if (!h || h == 0xffffffffu) break;
        if ((h & 0xffff) == 0x000b && off >= p && off + len <= p + (v >> 20)) return true;
        p = h >> 20;
    }
    return false;
}
struct DrvHello {                                        // amy -> rose
    uint32_t magic, ctid;
    uint64_t ram_ref, ram_len, irq_ref, staging_va;     // ram_ref: export 1 = the low RAM, ram_low(ram_len) bytes
    uint64_t ram_hi_ref;                                 // export 3 = the high RAM, ram_high(ram_len) bytes (if any)
};
}  // namespace vm
