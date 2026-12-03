cmake_minimum_required(VERSION 3.5)
project(example_jigsaw_sw)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_subdirectory(../../../sw ${CMAKE_BINARY_DIR}/coyote)

set(TARGET_DIR "${CMAKE_SOURCE_DIR}/src/")

# Jigsaw on Loom: a PTDMA engine on another host, driven only through Loom windows (both sides in one binary)
add_executable(remote_ptdma ${TARGET_DIR}/remote_ptdma.cpp)
target_include_directories(remote_ptdma PRIVATE ${CMAKE_SOURCE_DIR}/../../loom_switch/sw/src)
target_link_libraries(remote_ptdma PUBLIC Coyote pthread)

# Jigsaw on Loom, VM: the vfio-user server for an unmodified QEMU (vfio-user-pci) on the driver's host. libvfio-user
# (github.com/nutanix/libvfio-user) is built outside the repo: meson setup build -Ddefault_library=static -Dprefix=<dir>
set(LIBVFIO_USER_DIR "/scratch/harshanavkis/loom-proj/libvfio-user/install" CACHE PATH "libvfio-user install prefix")
set(JSONC_LIB "/nix/store/nj21c2s3hvxnbdz9855vfbd4q9dhz8ld-json-c-0.18/lib/libjson-c.so.5" CACHE FILEPATH "json-c that libvfio-user was built against")
add_executable(loom_vfu ${TARGET_DIR}/loom_vfu.cpp)
target_include_directories(loom_vfu PRIVATE ${CMAKE_SOURCE_DIR}/../../loom_switch/sw/src ${LIBVFIO_USER_DIR}/include)
target_link_libraries(loom_vfu PUBLIC Coyote pthread ${LIBVFIO_USER_DIR}/lib/libvfio-user.a ${JSONC_LIB})

# Jigsaw on Loom: exact bytes on hardware (DESIGN.md U1 stores of 1-8 B at every offset, U5 load sizes)
add_executable(loom_bytes ${TARGET_DIR}/loom_bytes.cpp)
target_include_directories(loom_bytes PRIVATE ${CMAKE_SOURCE_DIR}/../../loom_switch/sw/src)
target_link_libraries(loom_bytes PUBLIC Coyote pthread)
