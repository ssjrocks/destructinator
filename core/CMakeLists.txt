# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Standalone build of DestructCore (the simulation core) for unit tests and benchmarks, without Unreal.
# Unreal builds the same sources as the DestructCore module (Source/DestructCore).
cmake_minimum_required(VERSION 3.24)
project(DestructCore CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)

set(DC_SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/../Source/DestructCore)
file(GLOB_RECURSE DC_SOURCES CONFIGURE_DEPENDS ${DC_SOURCE}/Private/*.cpp)
# Unreal-only glue (module registration) is not part of the standalone build.
list(FILTER DC_SOURCES EXCLUDE REGEX ".*/Private/Unreal/.*")

add_library(DestructCore STATIC ${DC_SOURCES})
target_include_directories(DestructCore PUBLIC ${DC_SOURCE}/Public PRIVATE ${DC_SOURCE}/Private
                           ${DC_SOURCE}/Private/ThirdParty/JoltPhysics)
target_link_libraries(DestructCore PUBLIC Eigen3::Eigen)
target_compile_options(DestructCore PRIVATE -Wall -Wextra -Wno-unused-parameter)
target_compile_definitions(DestructCore PUBLIC EIGEN_MPL2_ONLY)

# Every tests/*.cpp: a new test file needs no edit here.
file(GLOB DC_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp)
add_executable(dc_tests ${DC_TESTS})
target_link_libraries(dc_tests PRIVATE DestructCore)

add_executable(dc_bench bench/BenchMain.cpp)
target_link_libraries(dc_bench PRIVATE DestructCore)

add_executable(dc_collapse bench/CollapseProbe.cpp)
target_link_libraries(dc_collapse PRIVATE DestructCore)
add_executable(dc_stepprobe bench/StepProbe.cpp)
target_link_libraries(dc_stepprobe PRIVATE DestructCore)

enable_testing()
add_test(NAME dc_tests COMMAND dc_tests)
