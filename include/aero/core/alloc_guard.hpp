// Allocation counting for the zero-allocation gate. The hook (src/alloc_hook.cpp)
// replaces the global operator new/delete family and counts calls made on a thread
// while that thread is armed; other threads are never counted.
#pragma once

#include <cstdint>

namespace aero::alloc {

struct Counts {
  std::uint64_t allocs = 0;
  std::uint64_t frees = 0;
  std::uint64_t bytes = 0;
};

// True when the counting hook is linked into this binary.
bool hook_active() noexcept;
// Starts counting on the calling thread (counters reset).
void arm() noexcept;
// Stops counting on the calling thread and returns what was counted since arm().
Counts disarm() noexcept;
// Process-wide counting on every thread (benchmarks with worker pools). Turning it on
// resets the counters. Costs one relaxed load per allocation while off.
void count_process(bool on) noexcept;
Counts process_counts() noexcept;

}  // namespace aero::alloc

namespace aero {

// RAII: arms on construction; disarm() (or destruction) stops counting.
class AllocGuard {
 public:
  AllocGuard() noexcept { alloc::arm(); }
  ~AllocGuard() {
    if (armed_) alloc::disarm();
  }
  AllocGuard(const AllocGuard&) = delete;
  AllocGuard& operator=(const AllocGuard&) = delete;
  alloc::Counts disarm() noexcept {
    armed_ = false;
    return alloc::disarm();
  }

 private:
  bool armed_ = true;
};

}  // namespace aero
