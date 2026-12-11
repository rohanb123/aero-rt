#include "aero/core/platform.hpp"

#include <cerrno>
#include <ctime>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#elif defined(__APPLE__)
#include <sys/mman.h>
#include <time.h>
#endif

namespace aero::platform {

const char* to_string(Status s) noexcept {
  switch (s) {
    case Status::Ok: return "ok";
    case Status::Unavailable: return "unavailable";
    case Status::Denied: return "denied";
    case Status::Error: return "error";
  }
  return "?";
}

static std::int64_t ts_ns(const timespec& t) noexcept {
  return static_cast<std::int64_t>(t.tv_sec) * 1'000'000'000LL + t.tv_nsec;
}

std::int64_t deadline_clock_ns() noexcept {
  timespec t{};
  clock_gettime(CLOCK_MONOTONIC, &t);
  return ts_ns(t);
}

std::int64_t raw_clock_ns() noexcept {
#if defined(__linux__)
  timespec t{};
  clock_gettime(CLOCK_MONOTONIC_RAW, &t);
  return ts_ns(t);
#elif defined(__APPLE__)
  return static_cast<std::int64_t>(clock_gettime_nsec_np(CLOCK_UPTIME_RAW));
#else
  return deadline_clock_ns();
#endif
}

Status sleep_until_deadline(std::int64_t deadline_ns) noexcept {
#if defined(__linux__)
  timespec t{};
  t.tv_sec = deadline_ns / 1'000'000'000LL;
  t.tv_nsec = deadline_ns % 1'000'000'000LL;
  int rc;
  do {
    rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr);
  } while (rc == EINTR);
  return rc == 0 ? Status::Ok : Status::Error;
#else
  const std::int64_t now = deadline_clock_ns();
  if (deadline_ns <= now) return Status::Ok;
  const std::int64_t d = deadline_ns - now;
  timespec t{};
  t.tv_sec = d / 1'000'000'000LL;
  t.tv_nsec = d % 1'000'000'000LL;
  while (nanosleep(&t, &t) != 0 && errno == EINTR) {
  }
  return Status::Ok;
#endif
}

Status pin_current_thread(int cpu) noexcept {
#if defined(__linux__)
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  return rc == 0 ? Status::Ok : (rc == EPERM ? Status::Denied : Status::Error);
#else
  (void)cpu;
  return Status::Unavailable;
#endif
}

Status set_fifo_priority(int prio) noexcept {
#if defined(__linux__)
  sched_param p{};
  p.sched_priority = prio;
  if (sched_setscheduler(0, SCHED_FIFO, &p) == 0) return Status::Ok;
  return errno == EPERM ? Status::Denied : Status::Error;
#else
  (void)prio;
  return Status::Unavailable;
#endif
}

Status lock_memory() noexcept {
#if defined(__linux__)
  if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) return Status::Ok;
  return (errno == EPERM || errno == ENOMEM) ? Status::Denied : Status::Error;
#else
  return Status::Unavailable;
#endif
}

void prefault(void* p, std::size_t bytes) noexcept {
  auto* c = static_cast<volatile unsigned char*>(p);
  constexpr std::size_t kPage = 4096;
  for (std::size_t i = 0; i < bytes; i += kPage) c[i] = c[i];
  if (bytes) c[bytes - 1] = c[bytes - 1];
}

}  // namespace aero::platform
