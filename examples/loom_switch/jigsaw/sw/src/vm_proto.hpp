// Jigsaw on Loom, VM: what rose's agent (remote_ptdma --dev --vm) and amy's vfio-user server (loom_vfu) exchange
// over TCP at setup. Nothing crosses this connection between setup and teardown.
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
//         export 1 = the device's BAR2
//         MSI-X entry v -> IOVA IRQ_U + 4 v, data IRQ_DATA0 + v: the message lands in word v of amy's interrupt line
//   amy:  window 1: uwin [0, bar2_size) -> rose's export 1 (the BAR); QEMU maps this as the guest's BAR2
// rose's uwin (128 GiB on the 256 GiB BAR, loom_switch DESIGN.md 30) bounds the guest: span(R) <= uwin.
#pragma once
#include <algorithm>
#include <cstdint>

namespace vm {
constexpr uint32_t MAGIC = 0x4a49474e;                  // "JIGN" (the address plan with high RAM)
constexpr uint64_t LOW_MAX = 2ULL << 30;                // q35 max-ram-below-4g (run_vm.sh)
constexpr uint64_t HIGH_GPA = 4ULL << 30;               // where q35 puts the RAM above LOW_MAX
constexpr uint64_t IRQ_U = 0xF0000000ULL, IRQ_LEN = 2ULL << 20;   // in the gap [LOW_MAX, 4 GiB): no RAM there
constexpr uint32_t IRQ_DATA0 = 0x1a5e0001;              // MSI-X data of vector v: IRQ_DATA0 + v (never 0)
constexpr uint32_t MAX_VEC = 16;                        // one 64 B interrupt line: 16 words of 4 B

inline uint64_t ram_low(uint64_t ram)  { return std::min(ram, LOW_MAX); }
inline uint64_t ram_high(uint64_t ram) { return ram - ram_low(ram); }
// the uwin span rose maps for the device: to the end of the high RAM, at least past the interrupt window
inline uint64_t span(uint64_t ram) { return std::max<uint64_t>(IRQ_U + IRQ_LEN, ram_high(ram) ? HIGH_GPA + ram_high(ram) : 0); }

struct DevHello {                                        // rose -> amy
    uint32_t magic, ctid;
    uint64_t r_ref, bar2_size, bar5_size, staging_va;
    uint64_t uwin_len;                                   // rose's uwin: the guest must fit, span(ram) <= uwin_len
    uint32_t nvec, rsvd;
    uint8_t cfg[4096];                                   // the device's config space, BAR addresses and enables cleared
};
struct DrvHello {                                        // amy -> rose
    uint32_t magic, ctid;
    uint64_t ram_ref, ram_len, irq_ref, staging_va;     // ram_ref: export 1 = the low RAM, ram_low(ram_len) bytes
    uint64_t ram_hi_ref;                                 // export 3 = the high RAM, ram_high(ram_len) bytes (if any)
};
}  // namespace vm
