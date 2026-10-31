# 2026-10-29/30: HLS project of the retransmitter fix F1-F6 for the tb/roce2 runs (HLSV=hls_fix/rocev2_prj/solution1/syn/verilog).
# src/ = cp -a hw/services/network/hls (branch offs6, the F1-F6 commit); vitis_hls -f make.tcl in xilinx-shell, ~3 min.
open_project rocev2_prj
open_solution "solution1"
set_part xcu280-fsvh2892-2L-e

create_clock -period 4 -name default
set_clock_uncertainty  default

set_top rocev2_top

add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../axi_utils.cpp
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../ipv4/ipv4_utils.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../ipv4/ipv4.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../ipv6/ipv6.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../udp/udp.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../crc/crc.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../ib_transport_protocol/ib_utils.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/../ib_transport_protocol/ib_transport_protocol.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"
add_files /scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/tb/roce2/hls_fix/src/rocev2/rocev2.cpp -cflags "-I/scratch/harshanavkis/loom-proj/Coyote/examples/09_perf_rdma/hw/build_oct23_rdma_stamp_noila/network/hls/rocev2"

# config_rtl -disable_start_propagation
config_rtl -reset all -reset_level low

csynth_design

exit
