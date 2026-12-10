# The driver's UUID query through real config space (as rose's agent would forward it, via vfio's config region):
#   sudo python3 -I cfg_mailbox_test.py 0000:15:00.0
import os, struct, sys, time
fd = os.open(f"/sys/bus/pci/devices/{sys.argv[1]}/config", os.O_RDWR)
rd = lambda off: struct.unpack("<I", os.pread(fd, 4, off))[0]
def wr(off, v): os.pwrite(fd, struct.pack("<I", v), off)
res = []
wr(0xac, 0x15)
for din, cmd in [(0x0, 0x80100000)] + [(0x80, 0x8b100000 + (k << 16)) for k in range(4)]:
    wr(0xa4, din); wr(0xa0, cmd)
    t = time.time()
    while rd(0xa0) & 0x80000000 and time.time() - t < 1.0: pass
    st, out = rd(0xa0), rd(0xa8); res.append(out)
    print(f"cmd 0x{cmd:08x}: status 0x{st:08x} ({'done' if not st & 0x80000000 else 'STILL BUSY'}), result 0x{out:08x}")
wr(0xac, 0x0)
u = b"".join(struct.pack("<I", x) for x in res[1:]).hex()
print(f"UUID through config space: GPU-{u[:8]}-{u[8:12]}-{u[12:16]}-{u[16:20]}-{u[20:]}")
