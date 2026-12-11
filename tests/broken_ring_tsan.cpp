// Built only on request (see tests/CMakeLists.txt). With AERO_BROKEN_RING_TEST the ring
// publishes with a relaxed store, so slot writes are not ordered before the index update;
// ThreadSanitizer must report a data race on the slot.
#include <cstdint>
#include <cstdio>
#include <thread>

#include "aero/io/spsc_ring.hpp"

int main() {
  struct Item {
    std::uint64_t a, b;
  };
  static aero::SpscRing<Item, 64, aero::LosslessRingOpts> ring;
  constexpr std::uint64_t n = 200000;
  std::uint64_t bad = 0;
  std::thread c([&] {
    for (std::uint64_t i = 0; i < n;) {
      if (const Item* p = ring.peek()) {
        bad += p->a != i || p->b != ~i;
        ring.pop();
        ++i;
      }
    }
  });
  for (std::uint64_t i = 0; i < n; ++i) {
    Item* s = ring.claim();
    s->a = i;
    s->b = ~i;
    ring.publish();
  }
  c.join();
  std::printf("done, %llu torn items observed\n", static_cast<unsigned long long>(bad));
  return 0;
}
