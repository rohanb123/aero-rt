#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdint>
#include <random>
#include <thread>
#include <vector>

#include "aero/io/frame.hpp"
#include "aero/io/spsc_ring.hpp"

using namespace aero;

#if defined(__SANITIZE_THREAD__)
#define AERO_TSAN 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define AERO_TSAN 1
#endif
#endif
#ifndef AERO_TSAN
#define AERO_TSAN 0
#endif

namespace {

// Payload with a sequence number and a checksum over its own words (detects torn reads).
template <std::size_t Bytes>
struct Item {
  static constexpr std::size_t kWords = Bytes / 8 - 2;
  std::uint64_t seq;
  std::uint64_t words[kWords];
  std::uint64_t check;
};
static_assert(sizeof(Item<64>) == 64 && sizeof(Item<704>) == 704);

template <class T>
void make_item(T& it, std::uint64_t seq) {
  it.seq = seq;
  std::uint64_t c = seq * 0x9E3779B97F4A7C15ull;
  for (auto& w : it.words) {
    c = c * 6364136223846793005ull + 1442695040888963407ull;
    w = c;
  }
  std::uint64_t s = seq;
  for (auto w : it.words) s = (s ^ w) * 0x100000001b3ull;
  it.check = s;
}
template <class T>
bool item_ok(const T& it) {
  std::uint64_t s = it.seq;
  for (auto w : it.words) s = (s ^ w) * 0x100000001b3ull;
  return s == it.check;
}

void micro_pause(std::mt19937_64& g) {
  if ((g() & 1023) == 0) std::this_thread::sleep_for(std::chrono::microseconds(g() % 50));
}

enum class Slow { None, Producer, Consumer };

template <class T, std::size_t Cap>
void stress_lossless(std::uint64_t n, Slow slow) {
  SpscRing<T, Cap, LosslessRingOpts> ring;
  std::uint64_t received = 0;
  bool order_ok = true, check_ok = true;
  std::thread consumer([&] {
    std::mt19937_64 g(2);
    std::uint64_t expect = 0;
    while (expect < n) {
      if (const T* p = ring.peek()) {
        order_ok &= p->seq == expect;
        check_ok &= item_ok(*p);
        ring.pop();
        ++expect;
        ++received;
        if (slow == Slow::Consumer) micro_pause(g);
      }
    }
  });
  std::mt19937_64 g(1);
  for (std::uint64_t i = 0; i < n; ++i) {
    T* s = ring.claim();
    make_item(*s, i);
    ring.publish();
    if (slow == Slow::Producer) micro_pause(g);
  }
  consumer.join();
  REQUIRE(order_ok);
  REQUIRE(check_ok);
  REQUIRE(received == n);
  REQUIRE(ring.dropped() == 0);
}

template <class T, std::size_t Cap>
void stress_dropping(std::uint64_t n, Slow slow) {
  SpscRing<T, Cap> ring;
  std::atomic<bool> done{false};
  std::uint64_t received = 0, last = 0;
  bool first = true, increasing = true, check_ok = true;
  std::thread consumer([&] {
    std::mt19937_64 g(4);
    std::vector<T> buf(64);
    for (;;) {
      const bool fin = done.load(std::memory_order_acquire);
      const std::size_t k = ring.pop_batch(buf.data(), buf.size());
      for (std::size_t i = 0; i < k; ++i) {
        increasing &= first || buf[i].seq > last;
        first = false;
        last = buf[i].seq;
        check_ok &= item_ok(buf[i]);
        ++received;
      }
      if (k == 0 && fin) break;
      if (slow == Slow::Consumer) micro_pause(g);
    }
  });
  std::mt19937_64 g(3);
  for (std::uint64_t i = 0; i < n; ++i) {
    if (T* s = ring.claim()) {
      make_item(*s, i);
      ring.publish();
    }
    if (slow == Slow::Producer) micro_pause(g);
  }
  done.store(true, std::memory_order_release);
  consumer.join();
  REQUIRE(increasing);
  REQUIRE(check_ok);
  REQUIRE(received + ring.dropped() == n);
  REQUIRE(ring.pushed() == received);
}

constexpr std::uint64_t kQuickN = AERO_TSAN ? 200'000 : 2'000'000;
constexpr std::uint64_t kFullN = AERO_TSAN ? 2'000'000 : 50'000'000;

}  // namespace

TEST_CASE("Ring single-thread semantics: empty, full, drop, FIFO, wrap, pop_batch", "[ring]") {
  SpscRing<std::uint64_t, 8> r;
  REQUIRE(r.peek() == nullptr);
  REQUIRE(r.size_approx() == 0);
  for (std::uint64_t i = 0; i < 8; ++i) REQUIRE(r.try_push(i));
  REQUIRE(r.claim() == nullptr);
  REQUIRE(r.dropped() == 1);
  REQUIRE_FALSE(r.try_push(99));
  REQUIRE(r.dropped() == 2);
  REQUIRE(r.size_approx() == 8);
  for (std::uint64_t i = 0; i < 8; ++i) {
    const auto* p = r.peek();
    REQUIRE(p);
    REQUIRE(*p == i);
    r.pop();
  }
  REQUIRE(r.peek() == nullptr);
  // Wrap many times, mixing pop and pop_batch.
  std::uint64_t next_in = 0, next_out = 0;
  std::uint64_t buf[8];
  for (int round = 0; round < 1000; ++round) {
    const int k = 1 + round % 8;
    for (int i = 0; i < k; ++i) REQUIRE(r.try_push(next_in++));
    if (round % 2) {
      const std::size_t got = r.pop_batch(buf, 8);
      REQUIRE(got == static_cast<std::size_t>(k));
      for (std::size_t i = 0; i < got; ++i) REQUIRE(buf[i] == next_out++);
    } else {
      for (int i = 0; i < k; ++i) {
        REQUIRE(*r.peek() == next_out++);
        r.pop();
      }
    }
  }
  REQUIRE(r.pop_batch(buf, 8) == 0);
  REQUIRE(r.high_water_mark() == 8);
  REQUIRE(r.pushed() == next_in + 8);
}

TEST_CASE("Ring layout: producer and consumer indices on separate cache lines, aligned slots", "[ring]") {
  SpscRing<TickFrame, 16> r;
  const auto* t = static_cast<const char*>(r.debug_tail_addr());
  const auto* h = static_cast<const char*>(r.debug_head_addr());
  REQUIRE(std::abs(h - t) >= 64);
  REQUIRE(alignof(SpscRing<TickFrame, 16>) >= 64);
  REQUIRE(reinterpret_cast<std::uintptr_t>(r.debug_slots()) % 64 == 0);
  SpscRing<std::uint64_t, 16, DefaultRingOpts> r2;
  REQUIRE(reinterpret_cast<std::uintptr_t>(&r2) % 64 == 0);
}

TEST_CASE("Ring two-thread stress, lossless, 64-byte items", "[ring][stress]") {
  stress_lossless<Item<64>, 1024>(kQuickN, Slow::None);
  stress_lossless<Item<64>, 64>(kQuickN / 10, Slow::Producer);
  stress_lossless<Item<64>, 64>(kQuickN / 10, Slow::Consumer);
}

TEST_CASE("Ring two-thread stress, lossless, 704-byte items", "[ring][stress]") {
  stress_lossless<Item<704>, 256>(kQuickN / 4, Slow::None);
  stress_lossless<Item<704>, 64>(kQuickN / 20, Slow::Consumer);
}

TEST_CASE("Ring two-thread stress, dropping mode", "[ring][stress]") {
  stress_dropping<Item<64>, 256>(kQuickN, Slow::None);
  stress_dropping<Item<64>, 64>(kQuickN / 10, Slow::Consumer);
  stress_dropping<Item<704>, 64>(kQuickN / 10, Slow::Consumer);
  stress_dropping<Item<704>, 64>(kQuickN / 10, Slow::Producer);
}

TEST_CASE("Ring full-size stress, 5e7 items or 2e6 under TSan", "[ring][stress][slow]") {
  stress_lossless<Item<64>, 1024>(kFullN, Slow::None);
  stress_dropping<Item<64>, 1024>(kFullN, Slow::None);
}
