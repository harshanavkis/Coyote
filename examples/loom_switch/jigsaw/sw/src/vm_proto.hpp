// Jigsaw on Loom, VM: what rose's agent (remote_ptdma --dev --vm) and amy's vfio-user server (loom_vfu) exchange
// over TCP at setup. Nothing crosses this connection between setup and teardown.
//
// Address plan (no vIOMMU: the guest's DMA addresses are guest physical addresses):
//   rose: IOVA [0, VM_UWIN) -> rose's uwin [0, VM_UWIN) (VFIO type1)
//         window 1: uwin [0, ram_len)          -> amy's export 1 = the guest's RAM (offset = guest physical address)
//         window 2: uwin [IRQ_U, IRQ_U + 2 MiB) -> amy's export 2 = the interrupt line
//         export 1 = the device's BAR2
//         MSI-X entry v -> IOVA IRQ_U + 4 v, data IRQ_DATA0 + v: the message lands in word v of amy's interrupt line
//   amy:  window 1: uwin [0, bar2_size) -> rose's export 1 (the BAR); QEMU maps this as the guest's BAR2
#pragma once
#include <cstdint>

namespace vm {
constexpr uint32_t MAGIC = 0x4a49474d;                  // "JIGM"
constexpr uint64_t VM_UWIN = 128ULL << 20;              // rose's uwin mapped for the device's DMA
constexpr uint64_t IRQ_U = 126ULL << 20, IRQ_LEN = 2ULL << 20;
constexpr uint64_t RAM_MAX = IRQ_U;                     // the guest's RAM must fit below the interrupt window
constexpr uint32_t IRQ_DATA0 = 0x1a5e0001;              // MSI-X data of vector v: IRQ_DATA0 + v (never 0)
constexpr uint32_t MAX_VEC = 16;                        // one 64 B interrupt line: 16 words of 4 B

struct DevHello {                                        // rose -> amy
    uint32_t magic, ctid;
    uint64_t r_ref, bar2_size, bar5_size, staging_va;
    uint32_t nvec, rsvd;
    uint8_t cfg[4096];                                   // the device's config space, BAR addresses and enables cleared
};
struct DrvHello {                                        // amy -> rose
    uint32_t magic, ctid;
    uint64_t ram_ref, ram_len, irq_ref, staging_va;
};
}  // namespace vm
