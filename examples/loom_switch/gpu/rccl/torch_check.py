#!/usr/bin/env python3
"""A small data-parallel training with unchanged PyTorch on two GPUs (one process each), made to be compared bit by bit.
  torch_check.py <rank 0|1> <ip of rank 0> <port> <record file> [steps]      DistributedDataParallel, RCCL sums the gradients
  torch_check.py both - - <record file> [steps]                              the reference without any RCCL: one GPU works out both ranks' halves and adds them itself
The record has one line per step: step, this rank's loss, a checksum over the summed gradients, one over all weights after the step ("both" writes one record per rank, <file>.rank0/.rank1).
With two ranks a gradient is a + b, and a + b has the same bits in every order: all runs must give IDENTICAL records (cmp), over Loom or not.
The model learns to predict the next byte of PyTorch's own Python sources (no download, the same text for every run). With libloom_rccl.so loaded before RCCL it also
asks whether the gradients went through Loom's window. TORCH_DEVICE=cpu: gloo on the CPU, to test this program without a GPU.
TORCH_HOOK=loom: a DDP communication hook sums each gradient bucket with libloom_ddp.so (gpu_allreduce's method: the GPU starts its copy engine, the flag behind the
data in the same queue) instead of RCCL's all-reduce; RCCL stays for everything else. After every step both ranks compare checksums of every number and sum that
crossed Loom (loom_ddp_check). LOOM_DDP_LIB = the library (default libloom_ddp.so on the loader's path), LOOM_DEV = the card, LOOM_DDP_PORT (default port + 6000).
TORCH_HOOK=fake: the same hook, but the sum by the process group (gloo / RCCL): tests the hook's Python part without Loom (on the CPU too)."""
import ctypes, datetime, glob, os, sys, time
os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
import torch, torch.nn as nn, torch.nn.functional as F, torch.distributed as dist

WIDTH, LAYERS, HEADS, LENGTH, BATCH = 384, 6, 6, 128, 32                               # 10.9 million weights = 43.6 MB of gradients a step; BATCH per rank


class Block(nn.Module):
    def __init__(self):
        super().__init__()
        self.n1, self.n2, self.qkv, self.out = nn.LayerNorm(WIDTH), nn.LayerNorm(WIDTH), nn.Linear(WIDTH, 3 * WIDTH), nn.Linear(WIDTH, WIDTH)
        self.mlp = nn.Sequential(nn.Linear(WIDTH, 4 * WIDTH), nn.GELU(), nn.Linear(4 * WIDTH, WIDTH))

    def forward(self, x, mask):                                                         # attention written out: PyTorch's fast versions need not give the same bits twice
        b, t, _ = x.shape
        q, k, v = (y.view(b, t, HEADS, -1).transpose(1, 2) for y in self.qkv(self.n1(x)).split(WIDTH, 2))
        a = (q @ k.transpose(2, 3) / k.shape[-1] ** 0.5).masked_fill(mask, float("-inf")).softmax(-1)
        x = x + self.out((a @ v).transpose(1, 2).reshape(b, t, WIDTH))
        return x + self.mlp(self.n2(x))


class Model(nn.Module):
    def __init__(self):
        super().__init__()
        self.byte, self.place = nn.Embedding(256, WIDTH), nn.Embedding(LENGTH, WIDTH)
        self.blocks, self.norm, self.head = nn.ModuleList(Block() for _ in range(LAYERS)), nn.LayerNorm(WIDTH), nn.Linear(WIDTH, 256)
        self.register_buffer("mask", torch.ones(LENGTH, LENGTH, dtype=torch.bool).triu(1), persistent=False)

    def forward(self, x, y):
        h = self.byte(x) + self.place.weight
        for b in self.blocks:
            h = b(h, self.mask)
        return F.cross_entropy(self.head(self.norm(h)).flatten(0, 1), y.flatten())


def checksum(tensors, odd):                                                               # every number's bits times an odd number of its own, added up modulo 2^64
    w = torch.cat([p.detach().flatten() for p in tensors]).view(torch.int32).to(torch.int64)
    return int((w * odd).sum()) & 0xFFFFFFFFFFFFFFFF


class LoomSum:
    """DDP communication hook: each bucket is halved (as DDP's own all-reduce hook does; x / 2 and x * 0.5 are the same bits) and summed with the other rank's"""

    def __init__(self, fake, rank, ip, port, dev):
        self.fake, self.stream, self.lib = fake, None if dev.type == "cpu" else torch.cuda.Stream(dev), None
        if not fake:
            self.lib = ctypes.CDLL(os.environ.get("LOOM_DDP_LIB", "libloom_ddp.so"))
            self.lib.loom_ddp_check.restype = ctypes.c_int64
            port = int(os.environ.get("LOOM_DDP_PORT", int(port) + 6000))
            if not self.lib.loom_ddp_init(b"server" if rank == 0 else ip.encode(), port, os.environ.get("LOOM_DEV", "loom_fpga").encode()):
                sys.exit("FAIL: libloom_ddp could not connect")

    def sum_bucket(self, state, bucket):                                                # DDP takes a function (it asks for its __name__), not a callable object
        b = bucket.buffer()
        b.div_(2)
        if self.fake:
            return dist.all_reduce(b, async_op=True).get_future().then(lambda f: f.value()[0])
        self.stream.wait_stream(torch.cuda.current_stream(b.device))                     # a stream of its own: the backward pass goes on meanwhile
        with torch.cuda.stream(self.stream):
            if not self.lib.loom_ddp_sum(ctypes.c_void_p(b.data_ptr()), ctypes.c_uint64(b.numel()), ctypes.c_void_p(self.stream.cuda_stream)):
                sys.exit("FAIL: loom_ddp_sum")
            b.record_stream(self.stream)
            f = torch.futures.Future(devices=[b.device])
            f.set_result(b)                                                             # done when this stream is: DDP's stream waits for it, not the CPU
        return f

    def check(self):                                                                    # number of wrong sums so far, 0 if all right
        return int(self.lib.loom_ddp_check()) if self.lib else 0


def main():
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    who, ip, port, record, steps = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], int(sys.argv[5]) if len(sys.argv) > 5 else 200
    c = ctypes.CDLL(None)
    c.setvbuf(ctypes.c_void_p.in_dll(c, "stdout"), None, 1, 0)                          # the add-on and RCCL print with printf: line by line, in order
    say = lambda *a: print(*a, flush=True)
    cpu, both, rank, hook = os.environ.get("TORCH_DEVICE") == "cpu", who == "both", 0 if who == "both" else int(who), os.environ.get("TORCH_HOOK", "")
    dev = torch.device("cpu") if cpu else torch.device("cuda", rank)
    if not cpu:
        torch.cuda.set_device(dev)
    torch.use_deterministic_algorithms(True)
    say(f"PyTorch {torch.__version__}, {dev} {'' if cpu else torch.cuda.get_device_name(dev)}, {'no communication' if both else 'rank ' + who}{', gradient sums by the hook ' + hook if hook and not both else ''}")

    files = sorted(glob.glob(os.path.join(os.path.dirname(torch.__file__), "nn", "**", "*.py"), recursive=True))
    text = torch.frombuffer(bytearray(b"".join(open(f, "rb").read() for f in files)), dtype=torch.uint8).long()
    torch.manual_seed(1)
    model = Model().to(dev)
    if not both and rank == 1:                                                          # rank 1 starts with other weights: DDP's broadcast has to replace them
        for p in model.parameters():
            p.data.add_(1.0)
    n = sum(p.numel() for p in model.parameters())
    odd = 2 * torch.arange(n, device=dev) + 1
    if not both:
        dist.init_process_group("gloo" if cpu else "nccl", init_method=f"tcp://{ip}:{port}", rank=rank, world_size=2, timeout=datetime.timedelta(seconds=60))
        model = nn.parallel.DistributedDataParallel(model, device_ids=None if cpu else [rank])
        if hook:
            if hook not in ("loom", "fake"):
                sys.exit(f"FAIL: TORCH_HOOK={hook}: loom or fake")
            hook = LoomSum(hook == "fake", rank, ip, port, dev)
            model.register_comm_hook(None, hook.sum_bucket)
    opt = torch.optim.AdamW(model.parameters(), lr=3e-4)
    say(f"{n} weights, {4 * n / 1e6:.1f} MB of gradients a step, {len(text)} bytes of text, {steps} steps")

    ranks = (0, 1) if both else (rank,)
    rec = {r: open(record + (f".rank{r}" if both else ""), "w") for r in ranks}
    place, times, ok = torch.arange(LENGTH + 1), [], True
    for r in ranks:
        rec[r].write(f"start - - {checksum(model.parameters(), odd):016x}\n")
    if hook and not both:
        hook.check()                                                                    # the ranks meet before the first sum (a kernel waits at most 2 s for the other's flags)
    for step in range(steps):
        at = torch.randint(len(text) - LENGTH - 1, (2 * BATCH,), generator=torch.Generator().manual_seed(1000 + step))      # both ranks draw the same places, each takes its half
        part = text[at[:, None] + place]
        t, loss, grads = time.perf_counter(), {}, {}
        for r in ranks:
            b = part[r * BATCH:(r + 1) * BATCH].to(dev)
            opt.zero_grad(set_to_none=True)
            loss[r] = model(b[:, :-1], b[:, 1:])
            loss[r].backward()
            if both:
                grads[r] = [p.grad * 0.5 for p in model.parameters()]                   # as DDP: half of each rank's gradient, then the sum
        if both:
            for p, a, b in zip(model.parameters(), grads[0], grads[1]):
                p.grad = a + b
        g = checksum((p.grad for p in model.parameters()), odd)
        opt.step()
        loss = {r: float(v.detach()) for r, v in loss.items()}                          # waits for the GPU
        times.append(time.perf_counter() - t)
        s = checksum(model.parameters(), odd)
        for r in ranks:
            rec[r].write(f"{step} {loss[r].hex()} {g:016x} {s:016x}\n")
        if step % 50 == 0 or step == steps - 1:
            say(f"step {step}: loss {' '.join(f'{v:.4f}' for v in loss.values())}, weights {s:016x}")
        if step == 0:
            first = sum(loss.values()) / len(loss)
        if hook and not both and hook.check():                                          # after the step is recorded, not timed: RCCL's runs have no such check
            say(f"FAIL: wrong gradient sums by the hook in step {step}")
            ok = False
            break
    last = sum(loss.values()) / len(loss)
    for f in rec.values():
        f.close()
    say(f"{'ok  ' if last < 0.7 * first else 'FAIL'} it learns: loss {first:.3f} -> {last:.3f}; p50 {sorted(times)[len(times) // 2] * 1e3:.1f} ms a step")
    ok &= last < 0.7 * first
    if not both:
        bursts, packets, drops, must = ctypes.c_uint64(), ctypes.c_uint64(), ctypes.c_uint64(), steps * 4 * n                # each rank has to send at least as much as its gradients
        lib = hook.lib if hook else c if hasattr(c, "loom_rccl_counts") else None
        count = lib and (lib.loom_ddp_counts if hook else lib.loom_rccl_counts)
        if count:
            g = bool(count(ctypes.byref(bursts), ctypes.byref(packets), ctypes.byref(drops))) and bursts.value * 256 >= must and not drops.value
            ok &= g
            say(f"{'ok  ' if g else 'FAIL'} through Loom: {bursts.value} bursts (at most 256 B) and {packets.value} packets sent, {drops.value} dropped here; the gradients were {must} bytes = at least {must // 256} bursts")
        else:
            say("info not through Loom")
        if hook and hook.lib:
            g = hook.check() == 0
            ok &= g
            say(f"{'ok  ' if g else 'FAIL'} every gradient sum of the hook checked on both ranks")
            hook.lib.loom_ddp_stop()
        dist.destroy_process_group()
        if hasattr(c, "loom_rccl_stop"):
            c.loom_rccl_stop()
    say(f"TORCH CHECK {'DONE' if ok else 'FAIL'} ({who}, {steps} steps); the records decide whether it was right")
    c.fflush(None)
    os._exit(not ok)                                                                    # as rccl_check: do not wait for the libraries to take themselves down


main()
