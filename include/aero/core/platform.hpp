// OS-specific capabilities behind one interface. Every call returns a
// status instead of aborting; unsupported features report "unavailable".
#pragma once

#include <cstddef>
#include <cstdint>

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
Status lock_memory() noexcept;
// Touch every page in [p, p + bytes) with a write.
void prefault(void* p, std::size_t bytes) noexcept;

}  // namespace aero::platform
