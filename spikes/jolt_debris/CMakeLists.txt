# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
# Debris spike (docs/spikes/debris.md): the game's debris pile in Jolt Physics, timed.
#   cmake -S spikes/jolt_debris -B build/spikes/jolt_debris -G Ninja -DCMAKE_BUILD_TYPE=Release \
#         -DJOLT_DIR=$PWD/build/third_party/JoltPhysics-5.7.0
cmake_minimum_required(VERSION 3.20)
project(jolt_debris CXX)
set(CMAKE_CXX_STANDARD 17)
set(JOLT_DIR "" CACHE PATH "Jolt Physics source (its top folder)")
if(NOT EXISTS "${JOLT_DIR}/Build/CMakeLists.txt")
    message(FATAL_ERROR "set JOLT_DIR to a Jolt Physics source tree")
endif()
foreach(opt TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER
            JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_CPU_COMPUTE)  # no GPU compute: rigid bodies only
    set(${opt} OFF CACHE BOOL "" FORCE)
endforeach()
set(INTERPROCEDURAL_OPTIMIZATION ON CACHE BOOL "" FORCE)
add_subdirectory("${JOLT_DIR}/Build" jolt)
add_executable(jolt_debris main.cpp)
target_link_libraries(jolt_debris PRIVATE Jolt)
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_link_options(jolt_debris PRIVATE -fuse-ld=lld)  # LTO objects need LLVM's linker
endif()
