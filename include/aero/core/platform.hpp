// OS-specific capabilities behind one interface. Every call returns a
// status instead of aborting; unsupported features report "unavailable".
#pragma once

#include <cstddef>
#include <cstdint>

#if defined(__x86_64__)
#include <immintrin.h>
#include <x86intrin.h>
#endif

namespace aero::platform {

enum class Status { Ok, Unavailable, Denied, Error };
const char* to_string(Status s) noexcept;

// Clock used for absolute-deadline sleeps (CLOCK_MONOTONIC on Linux). Deadlines
// are always expressed in this clock.
std::int64_t deadline_clock_ns() noexcept;
// Raw monotonic clock (CLOCK_MONOTONIC_RAW on Linux, CLOCK_UPTIME_RAW on macOS).
std::int64_t raw_clock_ns() noexcept;
// Sleep until `deadline_ns` in the deadline clock, then return (no spin).
Status sleep_until_deadline(std::int64_t deadline_ns) noexcept;

Status pin_current_thread(int cpu) noexcept;
Status set_fifo_priority(int prio) noexcept;
// mlockall(MCL_CURRENT): call after every hot-path buffer exists. MCL_FUTURE is not used:
// under a small RLIMIT_MEMLOCK it turns later allocations into failures.
Status lock_memory() noexcept;
// Touch every page in [p, p + bytes) with a write.
void prefault(void* p, std::size_t bytes) noexcept;

// Set flush-to-zero and denormals-are-zero on the calling thread (--ftz only).
Status enable_ftz_daz() noexcept;

// ---- fast timestamp ---------------------------------------------------------------
// lfence; rdtsc on x86-64, cntvct_el0 on aarch64, otherwise the raw clock in ns.
inline std::uint64_t fast_ticks() noexcept {
#if defined(__x86_64__)
  _mm_lfence();
  return __rdtsc();
#elif defined(__aarch64__)
  std::uint64_t v;
  asm volatile("isb; mrs %0, cntvct_el0" : "=r"(v));
  return v;
#else
  return static_cast<std::uint64_t>(raw_clock_ns());
#endif
}

inline void cpu_relax() noexcept {
#if defined(__x86_64__)
  _mm_pause();
#elif defined(__aarch64__)
  asm volatile("yield");
#endif
}

// Linear map from the fast counter to the deadline clock (offset + rate), calibrated at
// startup. All latency timestamps are fast-clock reads mapped through it, so they live
// in the same time base as the sleep deadlines.
struct FastClock {
  double ns_per_tick = 1.0;
  std::uint64_t base_ticks = 0;
  std::int64_t base_ns = 0;

  std::int64_t to_ns(std::uint64_t t) const noexcept {
    return base_ns + static_cast<std::int64_t>(static_cast<double>(static_cast<std::int64_t>(t - base_ticks)) *
                                               ns_per_tick);
  }
  std::int64_t now_ns() const noexcept { return to_ns(fast_ticks()); }

  // Median of `rounds` rate measurements over `window_ms` each.
  static FastClock calibrate(int rounds = 5, int window_ms = 50) noexcept;
  // Deadline-clock time minus mapped fast-clock time, in ppm of the elapsed time since
  // calibration (recorded as clock_drift_ppm).
  double drift_ppm() const noexcept;
};

// Median cost of two back-to-back fast_ticks() reads, in ns.
double timer_overhead_ns(const FastClock& c) noexcept;

}  // namespace aero::platform
