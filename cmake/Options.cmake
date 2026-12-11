option(AERO_NATIVE "Compile with -march=native (bench preset)" OFF)
option(AERO_BUILD_TESTS "Build aero_tests" ON)
option(AERO_ALLOC_HOOK "Count heap allocations on armed threads (tests, aero_rt)" ON)
set(AERO_SANITIZE "" CACHE STRING "Sanitizer set: '', 'address,undefined', or 'thread'")

add_library(aero_flags INTERFACE)
target_compile_options(aero_flags INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion -Werror
  # Masks for S = double are plain bools combined with | and & on purpose (no branches),
  # so clang's suggestion to use || and && does not apply.
  $<$<CXX_COMPILER_ID:Clang>:-Wno-bitwise-instead-of-logical>
  # Determinism: no FMA contraction, no fast-math, ever.
  -ffp-contract=off -fno-math-errno -fno-fast-math)

if(AERO_NATIVE)
  target_compile_options(aero_flags INTERFACE -march=native)
  target_compile_definitions(aero_flags INTERFACE AERO_NATIVE=1)
endif()

if(AERO_SANITIZE)
  target_compile_options(aero_flags INTERFACE -fsanitize=${AERO_SANITIZE} -fno-omit-frame-pointer -fno-sanitize-recover=all)
  target_link_options(aero_flags INTERFACE -fsanitize=${AERO_SANITIZE})
endif()

find_package(Threads REQUIRED)
target_link_libraries(aero_flags INTERFACE Threads::Threads)
