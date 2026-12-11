#include <catch2/catch_test_macros.hpp>
#include <atomic>
#include <memory>
#include <thread>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

#include "aero/core/alloc_guard.hpp"
#include "aero/rt/rt_loop.hpp"
#include "sim_fixture.hpp"

using namespace aero;

TEST_CASE("Allocation hook negative control: new inside an armed region is counted", "[alloc]") {
  REQUIRE(alloc::hook_active());
  AllocGuard g;
  int* volatile p = new int(42);
  delete p;
  const auto c = g.disarm();
  REQUIRE(c.allocs == 1);
  REQUIRE(c.frees == 1);
  REQUIRE(c.bytes == sizeof(int));
}

TEST_CASE("Allocation hook counts only the armed thread", "[alloc]") {
  AllocGuard g;
  std::thread t([] {
    for (int i = 0; i < 100; ++i) {
      int* volatile p = new int(i);
      delete p;
    }
  });
  t.join();  // std::thread's own state is allocated on this thread
  const auto c = g.disarm();
  REQUIRE(c.allocs <= 1);  // the thread's state block, if any
}

TEST_CASE("Hot-path pieces allocate nothing: wind, plant, sensors, EKF, controller, tick", "[alloc]") {
  test::Run r(3, 1, kMultiFault);
  r.start();
  r.run(0, 100);  // warm
  AllocGuard g;
  r.core.tick(100);
  for (long k = 101; k < 2000; ++k) r.core.tick(k);
  const auto c = g.disarm();
  REQUIRE(c.allocs == 0);
  REQUIRE(c.frees == 0);
}

TEST_CASE("Zero-allocation gate: 10 s of the Mode 1 loop with a live consumer thread", "[alloc]") {
  test::Run r(9, 4, kMultiFault);
  r.start();
  auto ring = std::make_unique<TelemetryRing>();
  std::atomic<bool> stop{false};
  std::uint64_t consumed = 0;
  std::thread consumer([&] {
    for (;;) {
      if (ring->peek()) {
        ring->pop();
        ++consumed;
      } else if (stop.load(std::memory_order_acquire)) {
        if (!ring->peek()) break;
      } else {
        std::this_thread::yield();
      }
    }
  });
  const auto clk = platform::FastClock::calibrate(1, 5);
  RtLoopOptions o;
  o.n_ticks = 10000;
  o.warmup_ticks = 0;
  o.realtime = false;
  auto st = std::make_unique<RtLoopStats>();
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33))
  const auto before = mallinfo2();
#endif
  run_rt_loop(r.core, 9, 4, ring.get(), clk, o, *st);
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33))
  const auto after = mallinfo2();
  CHECK(after.uordblks == before.uordblks);  // catches malloc calls that bypass operator new
#endif
  stop.store(true, std::memory_order_release);
  consumer.join();
  REQUIRE(st->allocs.allocs == 0);
  REQUIRE(st->allocs.frees == 0);
  REQUIRE(st->ticks_run == 10000);
  REQUIRE(consumed + st->claim_fail == 10000);
}
