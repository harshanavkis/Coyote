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
