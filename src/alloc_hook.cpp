// Global operator new/delete replacement that counts calls on armed threads and forwards
// to malloc/free. Linked only into the test, aero_rt and aero_bench targets
// (AERO_ALLOC_HOOK). Built with AERO_ALLOC_HOOK_ENABLED=0 it provides the arm/disarm API
// without replacing anything.
#include <cstdlib>
#include <new>

#include "aero/core/alloc_guard.hpp"

namespace {
// Trivial thread_locals (no dynamic initialization), safe to touch from operator new.
thread_local bool t_armed = false;
thread_local std::uint64_t t_allocs = 0;
thread_local std::uint64_t t_frees = 0;
thread_local std::uint64_t t_bytes = 0;
}  // namespace

namespace aero::alloc {

bool hook_active() noexcept { return AERO_ALLOC_HOOK_ENABLED != 0; }

void arm() noexcept {
  t_allocs = t_frees = t_bytes = 0;
  t_armed = true;
}

Counts disarm() noexcept {
  t_armed = false;
  return Counts{t_allocs, t_frees, t_bytes};
}

}  // namespace aero::alloc

#if AERO_ALLOC_HOOK_ENABLED

namespace {

inline void note_alloc(std::size_t n) noexcept {
  if (t_armed) {
    ++t_allocs;
    t_bytes += n;
  }
}
inline void note_free(void* p) noexcept {
  if (p && t_armed) ++t_frees;
}

void* do_alloc(std::size_t n) {
  note_alloc(n);
  if (n == 0) n = 1;
  void* p = std::malloc(n);
  if (!p) throw std::bad_alloc();
  return p;
}
void* do_alloc_nothrow(std::size_t n) noexcept {
  note_alloc(n);
  return std::malloc(n == 0 ? 1 : n);
}
void* do_alloc_aligned(std::size_t n, std::align_val_t al) {
  note_alloc(n);
  std::size_t a = static_cast<std::size_t>(al);
  if (a < sizeof(void*)) a = sizeof(void*);
  void* p = nullptr;
  if (posix_memalign(&p, a, n == 0 ? 1 : n) != 0) throw std::bad_alloc();
  return p;
}
void* do_alloc_aligned_nothrow(std::size_t n, std::align_val_t al) noexcept {
  note_alloc(n);
  std::size_t a = static_cast<std::size_t>(al);
  if (a < sizeof(void*)) a = sizeof(void*);
  void* p = nullptr;
  return posix_memalign(&p, a, n == 0 ? 1 : n) == 0 ? p : nullptr;
}
void do_free(void* p) noexcept {
  note_free(p);
  std::free(p);
}

}  // namespace

void* operator new(std::size_t n) { return do_alloc(n); }
void* operator new[](std::size_t n) { return do_alloc(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return do_alloc_nothrow(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return do_alloc_nothrow(n); }
void* operator new(std::size_t n, std::align_val_t a) { return do_alloc_aligned(n, a); }
void* operator new[](std::size_t n, std::align_val_t a) { return do_alloc_aligned(n, a); }
void* operator new(std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
  return do_alloc_aligned_nothrow(n, a);
}
void* operator new[](std::size_t n, std::align_val_t a, const std::nothrow_t&) noexcept {
  return do_alloc_aligned_nothrow(n, a);
}

void operator delete(void* p) noexcept { do_free(p); }
void operator delete[](void* p) noexcept { do_free(p); }
void operator delete(void* p, std::size_t) noexcept { do_free(p); }
void operator delete[](void* p, std::size_t) noexcept { do_free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { do_free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { do_free(p); }
void operator delete(void* p, std::align_val_t) noexcept { do_free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { do_free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { do_free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { do_free(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { do_free(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { do_free(p); }

#endif  // AERO_ALLOC_HOOK_ENABLED
