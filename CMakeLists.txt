cmake_minimum_required(VERSION 3.20)
project(aero_rt VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(Options)

# Header-only numerical core. Flags here propagate to every consumer, so no
# -fno-exceptions/-fno-rtti on this target; see aero_rt_loop later.
add_library(aero_core INTERFACE)
target_include_directories(aero_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(aero_core INTERFACE aero_flags)

add_library(aero_platform STATIC src/platform.cpp)
target_link_libraries(aero_platform PUBLIC aero_core)

# Build id for log headers: git short hash + compiler id (fixed per build).
execute_process(COMMAND git rev-parse --short=12 HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                OUTPUT_VARIABLE AERO_GIT_HASH OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT AERO_GIT_HASH)
  set(AERO_GIT_HASH "nogit")
endif()
set(AERO_BUILD_ID "${AERO_GIT_HASH} ${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}")
string(TOUPPER "${CMAKE_BUILD_TYPE}" _bt)
set(AERO_FLAGS_STRING "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${_bt}} -ffp-contract=off")
if(AERO_NATIVE)
  string(APPEND AERO_FLAGS_STRING " -march=native")
endif()

# Allocation hook: counting replacement of operator new/delete (or a stub with the same API).
add_library(aero_alloc_hook OBJECT src/alloc_hook.cpp)
target_link_libraries(aero_alloc_hook PUBLIC aero_core)
target_compile_definitions(aero_alloc_hook PRIVATE AERO_ALLOC_HOOK_ENABLED=1)
add_library(aero_alloc_stub OBJECT src/alloc_hook.cpp)
target_link_libraries(aero_alloc_stub PUBLIC aero_core)
target_compile_definitions(aero_alloc_stub PRIVATE AERO_ALLOC_HOOK_ENABLED=0)
if(AERO_ALLOC_HOOK)
  set(AERO_ALLOC_OBJ aero_alloc_hook)
else()
  set(AERO_ALLOC_OBJ aero_alloc_stub)
endif()

# The Mode 1 hot loop: the only translation unit built without exceptions and RTTI.
add_library(aero_rt_loop STATIC src/rt_loop.cpp)
target_link_libraries(aero_rt_loop PUBLIC aero_core aero_platform)
target_compile_options(aero_rt_loop PRIVATE -fno-exceptions -fno-rtti)

# Session setup around the loop (config, ring, writer, summary); exceptions on.
add_library(aero_session STATIC src/rt_session.cpp)
target_link_libraries(aero_session PUBLIC aero_rt_loop)
target_compile_definitions(aero_session PRIVATE AERO_BUILD_ID="${AERO_BUILD_ID}"
                                               AERO_CXX_FLAGS="${AERO_FLAGS_STRING}")

add_executable(aero_rt src/rt_main.cpp)
target_link_libraries(aero_rt PRIVATE aero_session ${AERO_ALLOC_OBJ})

add_executable(aero_replay src/replay_main.cpp)
target_link_libraries(aero_replay PRIVATE aero_core)

# Monte Carlo: lane engine, naive baseline, statistics and CLI.
add_library(aero_mc_lib STATIC src/mc_cli.cpp src/naive_engine.cpp)
target_link_libraries(aero_mc_lib PUBLIC aero_session)

add_executable(aero_mc src/mc_main.cpp)
target_link_libraries(aero_mc PRIVATE aero_mc_lib aero_alloc_stub)

add_executable(aero_bench src/bench_main.cpp)
target_link_libraries(aero_bench PRIVATE aero_mc_lib ${AERO_ALLOC_OBJ})

if(AERO_BUILD_TESTS)
  enable_testing()
  include(Catch2)
  add_subdirectory(tests)
endif()
