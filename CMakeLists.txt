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

add_executable(aero_rt src/rt_main.cpp)
target_link_libraries(aero_rt PRIVATE aero_platform)

if(AERO_BUILD_TESTS)
  enable_testing()
  include(Catch2)
  add_subdirectory(tests)
endif()
