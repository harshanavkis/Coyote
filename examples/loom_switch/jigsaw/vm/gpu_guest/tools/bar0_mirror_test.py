# Does an NVIDIA GPU's BAR0 config mirror (BAR0 + 0x88000) carry the vendor-specific mailbox the driver uses at load
# (config 0x9c-0xaf: 0xac enable, 0xa4 data in, 0xa0 command/status, bit 31 busy, 0xa8 result)? Reads config space and
# the mirror side by side, then runs the driver's UUID query (commands 0x80100000, 0x8b100000..0x8b130000) through the
# mirror. Run as root on the GPU's host, the GPU unbound or on vfio-pci with no user, memory decoding on:
#   sudo python3 -I bar0_mirror_test.py 0000:15:00.0
import mmap, os, struct, sys, time
bdf = sys.argv[1]; d = f"/sys/bus/pci/devices/{bdf}"
cfg = open(f"{d}/config", "rb").read()
fd = os.open(f"{d}/resource0", os.O_RDWR | os.O_SYNC)
m = mmap.mmap(fd, 16 << 20, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
b0 = memoryview(m).cast("I")
M = int(sys.argv[2], 0) if len(sys.argv) > 2 else 0x88000   # Hopper (GH100): 0x92000
rd = lambda off: b0[(M + off) // 4]
def wr(off, v): b0[(M + off) // 4] = v
print("offset  config      BAR0 mirror")
for off in (0x0, 0x4, 0x8, 0x60, 0x68, 0x9c, 0xa0, 0xa4, 0xa8, 0xac, 0xb0):
    print(f"0x{off:02x}    0x{struct.unpack_from('<I', cfg, off)[0]:08x}  0x{rd(off):08x}")
if rd(0) != struct.unpack_from("<I", cfg, 0)[0]:
    print("MIRROR TEST: the mirror does not match config space at 0x0; not running the mailbox"); sys.exit(1)
res = []
wr(0xac, 0x15)
for i, (din, cmd) in enumerate([(0x0, 0x80100000)] + [(0x80, 0x8b100000 + (k << 16)) for k in range(4)]):
    wr(0xa4, din); wr(0xa0, cmd)
    t = time.time()
    while rd(0xa0) & 0x80000000 and time.time() - t < 1.0: pass
    st, out = rd(0xa0), rd(0xa8)
    res.append(out)
    print(f"cmd 0x{cmd:08x}: status 0x{st:08x} ({'done' if not st & 0x80000000 else 'STILL BUSY'}), result 0x{out:08x}")
wr(0xac, 0x0)
uuid = b"".join(struct.pack("<I", x) for x in res[1:]).hex()
print(f"UUID through the BAR0 mirror: {uuid[:8]}-{uuid[8:12]}-{uuid[12:16]}-{uuid[16:20]}-{uuid[20:]}")
