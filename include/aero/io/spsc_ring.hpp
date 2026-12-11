// Bounded single-producer single-consumer ring buffer.
//
// Indices are free-running 64-bit counters; slot = index & (Capacity - 1). The producer
// owns tail_ and the consumer owns head_; each side keeps a private cached copy of the
// other side's index and reloads it (acquire) only when the cache says full/empty.
//
// Synchronization edges:
//   producer fills slot -> tail_.store(release)  ==sync==>  tail_.load(acquire) -> consumer reads slot
//   consumer reads slot -> head_.store(release)  ==sync==>  head_.load(acquire) -> producer reuses slot
//
// Opts are compile-time switches for the ablation benchmark only; the default path has
// no runtime branches on them.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <thread>
#include <type_traits>

#include "aero/core/platform.hpp"

namespace aero {

struct DefaultRingOpts {
  static constexpr bool padded = true;        // producer and consumer indices on separate cache lines
  static constexpr bool cached_index = true;  // reload the other side's index only on apparent full/empty
  static constexpr bool seq_cst = false;      // seq_cst everywhere (ablation)
  static constexpr bool lossless = false;     // claim() spins when full instead of dropping
};

struct LosslessRingOpts : DefaultRingOpts {
  static constexpr bool lossless = true;
};

inline constexpr std::size_t kCacheLine = 64;

namespace ring_detail {

// Producer-owned and consumer-owned fields. Padded: each group on its own line.
template <bool Padded>
struct Indices;

template <>
struct Indices<true> {
  // ---- producer line
  alignas(kCacheLine) std::atomic<std::uint64_t> tail{0};
  std::uint64_t cached_head = 0;
  std::atomic<std::uint64_t> dropped{0};  // producer writes (relaxed); others read for diagnostics
  std::atomic<std::uint64_t> pushed{0};
  // ---- consumer line
  alignas(kCacheLine) std::atomic<std::uint64_t> head{0};
  std::uint64_t cached_tail = 0;
  std::atomic<std::uint64_t> hwm{0};  // consumer-side max observed occupancy
  // Keep the next object off the consumer line.
  alignas(kCacheLine) unsigned char end_pad[1]{};
};

template <>
struct Indices<false> {
  // Everything on one line: demonstrates false sharing in the ablation.
  alignas(kCacheLine) std::atomic<std::uint64_t> tail{0};
  std::atomic<std::uint64_t> head{0};
  std::uint64_t cached_head = 0;
  std::uint64_t cached_tail = 0;
  std::atomic<std::uint64_t> dropped{0};
  std::atomic<std::uint64_t> pushed{0};
  std::atomic<std::uint64_t> hwm{0};
};

}  // namespace ring_detail

template <class T, std::size_t Capacity, class Opts = DefaultRingOpts>
class SpscRing {
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0, "Capacity must be a power of two >= 2");
  static_assert(std::is_trivially_copyable_v<T>, "ring slots are copied with memcpy");
  static_assert(std::atomic<std::uint64_t>::is_always_lock_free, "64-bit atomics must be lock-free");

  static constexpr std::uint64_t kMask = Capacity - 1;
  static constexpr auto kRlx = Opts::seq_cst ? std::memory_order_seq_cst : std::memory_order_relaxed;
  static constexpr auto kAcq = Opts::seq_cst ? std::memory_order_seq_cst : std::memory_order_acquire;
#if defined(AERO_BROKEN_RING_TEST)
  // Deliberately wrong (relaxed publish) so ThreadSanitizer can be shown to catch it.
  static constexpr auto kRel = std::memory_order_relaxed;
#else
  static constexpr auto kRel = Opts::seq_cst ? std::memory_order_seq_cst : std::memory_order_release;
#endif

 public:
  using value_type = T;
  static constexpr std::size_t capacity = Capacity;

  SpscRing() {
    slots_ = static_cast<T*>(::operator new(sizeof(T) * Capacity, std::align_val_t{kCacheLine}));
    std::memset(static_cast<void*>(slots_), 0, sizeof(T) * Capacity);  // prefault with a write pass
  }
  ~SpscRing() { ::operator delete(slots_, std::align_val_t{kCacheLine}); }
  SpscRing(const SpscRing&) = delete;
  SpscRing& operator=(const SpscRing&) = delete;

  // ---- producer (single thread) ------------------------------------------------------
  // Next writable slot, or nullptr when full (dropped() is incremented). In lossless mode
  // it spins until the consumer frees a slot.
  T* claim() noexcept {
    // own index: relaxed (only this thread writes tail_)
    const std::uint64_t t = ix_.tail.load(kRlx);
    if (t - head_view() >= Capacity) {
      if constexpr (Opts::lossless) {
        int spins = 0;
        while (t - reload_head() >= Capacity) {
          if (++spins < 64) {
            platform::cpu_relax();
          } else {
            std::this_thread::yield();
          }
        }
      } else {
        if (t - reload_head() >= Capacity) {
          ix_.dropped.store(ix_.dropped.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
          return nullptr;
        }
      }
    }
    return &slots_[t & kMask];
  }

  // Makes the slot returned by the last claim() visible to the consumer.
  void publish() noexcept {
    const std::uint64_t t = ix_.tail.load(kRlx);
    // release: slot writes happen-before the consumer's acquire load of tail_
    ix_.tail.store(t + 1, kRel);
    ix_.pushed.store(ix_.pushed.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
  }

  bool try_push(const T& v) noexcept {
    T* s = claim();
    if (!s) return false;
    std::memcpy(static_cast<void*>(s), &v, sizeof(T));
    publish();
    return true;
  }

  // ---- consumer (single thread) ------------------------------------------------------
  // Oldest unread slot, or nullptr when empty.
  const T* peek() noexcept {
    // own index: relaxed (only this thread writes head_)
    const std::uint64_t h = ix_.head.load(kRlx);
    if (h == tail_view() && h == reload_tail()) return nullptr;
    note_occupancy(h);
    return &slots_[h & kMask];
  }

  void pop() noexcept {
    const std::uint64_t h = ix_.head.load(kRlx);
    // release: our reads of the slot happen-before the producer reuses it
    ix_.head.store(h + 1, kRel);
  }

  // Copies up to `max` items into `out` (oldest first) and frees them with one store.
  std::size_t pop_batch(T* out, std::size_t max) noexcept {
    const std::uint64_t h = ix_.head.load(kRlx);
    std::uint64_t avail = tail_view() - h;
    if (avail == 0) avail = reload_tail() - h;
    if (avail == 0) return 0;
    note_occupancy(h);
    const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(avail, max));
    const std::size_t first = static_cast<std::size_t>(h & kMask);
    const std::size_t run1 = std::min(n, Capacity - first);
    std::memcpy(static_cast<void*>(out), &slots_[first], run1 * sizeof(T));
    if (n > run1) std::memcpy(static_cast<void*>(out + run1), &slots_[0], (n - run1) * sizeof(T));
    // release: the copies above happen-before the producer reuses these slots
    ix_.head.store(h + n, kRel);
    return n;
  }

  // ---- diagnostics (not for the hot path) ---------------------------------------------
  std::size_t size_approx() const noexcept {
    const std::uint64_t t = ix_.tail.load(std::memory_order_acquire);
    const std::uint64_t h = ix_.head.load(std::memory_order_acquire);
    return static_cast<std::size_t>(t - h);
  }
  std::uint64_t dropped() const noexcept { return ix_.dropped.load(std::memory_order_relaxed); }
  std::uint64_t pushed() const noexcept { return ix_.pushed.load(std::memory_order_relaxed); }
  std::uint64_t high_water_mark() const noexcept { return ix_.hwm.load(std::memory_order_relaxed); }

  // Layout checks for tests.
  const void* debug_tail_addr() const noexcept { return &ix_.tail; }
  const void* debug_head_addr() const noexcept { return &ix_.head; }
  const T* debug_slots() const noexcept { return slots_; }

 private:
  std::uint64_t head_view() noexcept {
    if constexpr (Opts::cached_index) {
      return ix_.cached_head;
    } else {
      return reload_head();
    }
  }
  std::uint64_t reload_head() noexcept {
    // acquire: pairs with the consumer's release store of head_ (slot is free to reuse)
    const std::uint64_t h = ix_.head.load(kAcq);
    if constexpr (Opts::cached_index) ix_.cached_head = h;
    return h;
  }
  std::uint64_t tail_view() noexcept {
    if constexpr (Opts::cached_index) {
      return ix_.cached_tail;
    } else {
      return reload_tail();
    }
  }
  std::uint64_t reload_tail() noexcept {
    // acquire: pairs with the producer's release store of tail_ (slot contents visible)
    const std::uint64_t t = ix_.tail.load(kAcq);
    if constexpr (Opts::cached_index) ix_.cached_tail = t;
    return t;
  }
  void note_occupancy(std::uint64_t h) noexcept {
    const std::uint64_t occ = (Opts::cached_index ? ix_.cached_tail : ix_.tail.load(kAcq)) - h;
    if (occ > ix_.hwm.load(std::memory_order_relaxed)) ix_.hwm.store(occ, std::memory_order_relaxed);
  }

  alignas(kCacheLine) T* slots_ = nullptr;  // read-only after construction
  ring_detail::Indices<Opts::padded> ix_;
};

}  // namespace aero
