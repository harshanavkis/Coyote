# GPU programs over Loom's window, AMD GPUs (hipcc). On a machine with ROCm:
#   make [ROCM=/opt/rocm] [GPUARCH=gfx90a] [MARCH=native] [OUT=build]
#   gpu_loom       the window for a GPU on one card: GPU stores -> window -> host / GPU memory, latency and stream
#   gpu_net        a GPU's own stores over the network (gpu_net_peer on the other server)
#   gpu_sdma       the GPU starts its copy engine itself: local | net (gpu_net_peer) | pair (gpu_sdma_peer: into another GPU's memory)
#   gpu_allreduce  all-reduce of two GPUs, run by the GPUs themselves (copy engine + reduction in one kernel)
#   gpu_rdma       the baseline: GPU-initiated RDMA on Coyote's own RDMA (09_perf_rdma image, same cards): the GPU posts the commands itself
#   gpu_moe        MoE dispatch + combine of two GPUs over Loom (moe.hpp; the RDMA side: gpu_rdma moe)
#   gpu_flags      does a flag stored without a fence after it leave the GPU (RCCL stores like that)
#   rccl/          unchanged RCCL over Loom: libloom_rccl.so (LD_PRELOAD) and rccl_check, its operations with every value checked
#                  (with rccl/loom_ddp.cpp: PyTorch DDP's gradient sums with gpu_allreduce's method, torch_check.py TORCH_HOOK=loom)
#                  rccl/torch_check.py (not built): a small PyTorch training on two GPUs, compared bit by bit with the same run without Loom
#   gpu_pp         GPU <-> GPU ping-pong with stores          gpu_p2p_local  GPU -> GPU without Loom
ROCM    ?= /opt/rocm
GPUARCH ?= gfx90a
MARCH   ?= native
OUT     ?= build
C       := ../../..
INC     := -I$(C)/sw/include -I../sw/src
FLAGS   := -O2 -std=c++17 -march=$(MARCH) -DEN_AVX $(INC)
HIP     := $(ROCM)/bin/hipcc --offload-arch=$(GPUARCH) $(FLAGS) -I$(ROCM)/include
HIPLIBS := -L$(OUT) -lcoyote -L$(ROCM)/lib -lhsa-runtime64 -lpthread
PROGS   := gpu_loom gpu_net gpu_pp gpu_p2p_local gpu_sdma gpu_sdma_peer gpu_allreduce gpu_flags gpu_rdma gpu_moe

all: $(addprefix $(OUT)/,$(PROGS) gpu_net_peer libloom_rccl.so rccl_check)
$(OUT)/libcoyote.so: $(C)/sw/src/cThread.cpp
	@mkdir -p $(OUT)
	g++ -O2 -std=c++17 -march=$(MARCH) -mavx -fPIC -shared -DEN_AVX -I$(C)/sw/include -o $@ $< -lpthread -lrt
$(addprefix $(OUT)/,$(PROGS)): $(OUT)/%: %.cpp gpu_net.hpp gpu_queue.hpp gpu_allreduce.hpp moe.hpp ../sw/src/loom_switch.hpp $(OUT)/libcoyote.so
	$(HIP) $< -o $@ $(HIPLIBS)
$(OUT)/gpu_net_peer: gpu_net_peer.cpp gpu_net.hpp ../sw/src/loom_switch.hpp $(OUT)/libcoyote.so
	g++ $(FLAGS) $< -o $@ -L$(OUT) -lcoyote -lpthread
$(OUT)/libloom_rccl.so: rccl/loom_rccl.cpp rccl/loom_ddp.cpp gpu_allreduce.hpp gpu_queue.hpp gpu_net.hpp ../sw/src/loom_switch.hpp $(OUT)/libcoyote.so
	$(HIP) -fPIC -shared $< -o $@ $(HIPLIBS) -ldl
$(OUT)/rccl_check: rccl/rccl_check.cpp gpu_net.hpp
	$(HIP) $< -o $@ -L$(ROCM)/lib -lrccl -ldl -rdynamic
.PHONY: all
