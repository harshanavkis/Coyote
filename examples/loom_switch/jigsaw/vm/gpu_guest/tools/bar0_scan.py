# Read-only: BAR0's chip ID and where in BAR0 [0x80000, 0xa0000) the PCI config mirror starts (vendor/device ID).
import mmap, os, sys
d = f"/sys/bus/pci/devices/{sys.argv[1]}"
fd = os.open(f"{d}/resource0", os.O_RDONLY | os.O_SYNC)
b0 = memoryview(mmap.mmap(fd, 16 << 20, mmap.MAP_SHARED, mmap.PROT_READ)).cast("I")
print(f"BAR0[0x0] (PMC_BOOT_0) = 0x{b0[0]:08x}")
want = int.from_bytes(open(f"{d}/config", "rb").read(4), "little")
hits = [p for p in range(0x80000, 0xa0000, 0x1000) if b0[p // 4] == want]
print(f"config ID 0x{want:08x} at BAR0 pages: {[hex(h) for h in hits] or 'none'}")
print("samples:", " ".join(f"{p:#x}=0x{b0[p // 4]:08x}" for p in range(0x84000, 0x94000, 0x2000)))
