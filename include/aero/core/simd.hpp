// Lane-generic scalar abstraction.
//
// All numerical code is written once as `template <class S>` and instantiated with
//   S = double     (Mode 1, scalar reference engine), or
//   S = Pack<W>    (SoA lane engine: W independent scenarios advanced together).
// Pack<W> is W doubles with elementwise operators written as plain loops so the
// compiler may vectorize them. No intrinsics. Comparisons on Pack return Mask<W>,
// which deliberately has no conversion to bool: data-dependent control flow must
// use select/min/max/clamp/any/all.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace aero {

template <int W>
struct Mask {
  static_assert(W >= 1);
  bool m[W]{};

  friend constexpr Mask operator&(const Mask& a, const Mask& b) noexcept {
    Mask r;
    for (int i = 0; i < W; ++i) r.m[i] = a.m[i] && b.m[i];
    return r;
  }
  friend constexpr Mask operator|(const Mask& a, const Mask& b) noexcept {
    Mask r;
    for (int i = 0; i < W; ++i) r.m[i] = a.m[i] || b.m[i];
    return r;
  }
  friend constexpr Mask operator!(const Mask& a) noexcept {
    Mask r;
    for (int i = 0; i < W; ++i) r.m[i] = !a.m[i];
    return r;
  }
  constexpr Mask& operator&=(const Mask& b) noexcept { return *this = *this & b; }
  constexpr Mask& operator|=(const Mask& b) noexcept { return *this = *this | b; }
};

namespace detail {
constexpr std::size_t pack_align(int w) {
  const std::size_t bytes = static_cast<std::size_t>(w) * sizeof(double);
  return bytes >= 64 ? 64 : (bytes >= 32 ? 32 : (bytes >= 16 ? 16 : 8));
}
}  // namespace detail

template <int W>
struct alignas(detail::pack_align(W)) Pack {
  static_assert(W >= 1);
  static constexpr int width = W;
  double v[W];  // uninitialized by default; `Pack{}` or `Pack(0.0)` for zeros

  constexpr Pack() noexcept = default;
  // Implicit broadcast so generic code can write `x * 0.5` or `S(1.0)`.
  constexpr Pack(double s) noexcept {  // NOLINT(google-explicit-constructor)
    for (int i = 0; i < W; ++i) v[i] = s;
  }

  constexpr double& operator[](int i) noexcept { return v[i]; }
  constexpr const double& operator[](int i) const noexcept { return v[i]; }

#define AERO_PACK_BINOP(OP)                                                   \
  friend constexpr Pack operator OP(const Pack& a, const Pack& b) noexcept { \
    Pack r;                                                                   \
    for (int i = 0; i < W; ++i) r.v[i] = a.v[i] OP b.v[i];                    \
    return r;                                                                 \
  }
  AERO_PACK_BINOP(+)
  AERO_PACK_BINOP(-)
  AERO_PACK_BINOP(*)
  AERO_PACK_BINOP(/)
#undef AERO_PACK_BINOP

#define AERO_PACK_CMP(OP)                                                     \
  friend constexpr Mask<W> operator OP(const Pack& a, const Pack& b) noexcept { \
    Mask<W> r;                                                                \
    for (int i = 0; i < W; ++i) r.m[i] = a.v[i] OP b.v[i];                    \
    return r;                                                                 \
  }
  AERO_PACK_CMP(<)
  AERO_PACK_CMP(<=)
  AERO_PACK_CMP(>)
  AERO_PACK_CMP(>=)
  AERO_PACK_CMP(==)
  AERO_PACK_CMP(!=)
#undef AERO_PACK_CMP

  friend constexpr Pack operator-(const Pack& a) noexcept {
    Pack r;
    for (int i = 0; i < W; ++i) r.v[i] = -a.v[i];
    return r;
  }
  constexpr Pack& operator+=(const Pack& b) noexcept { return *this = *this + b; }
  constexpr Pack& operator-=(const Pack& b) noexcept { return *this = *this - b; }
  constexpr Pack& operator*=(const Pack& b) noexcept { return *this = *this * b; }
  constexpr Pack& operator/=(const Pack& b) noexcept { return *this = *this / b; }
};

static_assert(std::is_trivially_copyable_v<Pack<4>>);
static_assert(!std::is_convertible_v<Mask<4>, bool>, "Mask must not convert to bool");

// ---- traits ---------------------------------------------------------------
template <class S>
struct lane_traits;
template <>
struct lane_traits<double> {
  static constexpr int width = 1;
  using mask = bool;
};
template <int W>
struct lane_traits<Pack<W>> {
  static constexpr int width = W;
  using mask = Mask<W>;
};
template <class S>
using MaskOf = typename lane_traits<S>::mask;
template <class S>
inline constexpr int lanes_v = lane_traits<S>::width;

// Lane accessors (uniform for scalar and pack).
inline constexpr double& lane(double& x, int) noexcept { return x; }
inline constexpr double lane(const double& x, int) noexcept { return x; }
template <int W>
constexpr double& lane(Pack<W>& x, int i) noexcept { return x.v[i]; }
template <int W>
constexpr double lane(const Pack<W>& x, int i) noexcept { return x.v[i]; }
inline constexpr bool& lane(bool& m, int) noexcept { return m; }
inline constexpr bool lane(const bool& m, int) noexcept { return m; }
template <int W>
constexpr bool& lane(Mask<W>& m, int i) noexcept { return m.m[i]; }
template <int W>
constexpr bool lane(const Mask<W>& m, int i) noexcept { return m.m[i]; }

// ---- scalar (double / bool) versions ----------------------------------------
inline constexpr double select(bool m, double a, double b) noexcept { return m ? a : b; }
inline constexpr bool select(bool m, bool a, bool b) noexcept { return m ? a : b; }
inline constexpr bool any(bool m) noexcept { return m; }
inline constexpr bool all(bool m) noexcept { return m; }
inline constexpr double vmin(double a, double b) noexcept { return a < b ? a : b; }
inline constexpr double vmax(double a, double b) noexcept { return a > b ? a : b; }
inline constexpr double clamp(double x, double lo, double hi) noexcept { return vmin(vmax(x, lo), hi); }
inline double vabs(double x) noexcept { return std::fabs(x); }
inline double vsqrt(double x) noexcept { return std::sqrt(x); }
inline double vsin(double x) noexcept { return std::sin(x); }
inline double vcos(double x) noexcept { return std::cos(x); }
inline double vtan(double x) noexcept { return std::tan(x); }
inline double vasin(double x) noexcept { return std::asin(x); }
inline double vatan2(double y, double x) noexcept { return std::atan2(y, x); }
inline double vexp(double x) noexcept { return std::exp(x); }
inline double vlog(double x) noexcept { return std::log(x); }
inline double vfloor(double x) noexcept { return std::floor(x); }
inline bool visnan(double x) noexcept { return x != x; }

// ---- pack versions ------------------------------------------------------------
template <int W>
constexpr Pack<W> select(const Mask<W>& m, const Pack<W>& a, const Pack<W>& b) noexcept {
  Pack<W> r;
  for (int i = 0; i < W; ++i) r.v[i] = m.m[i] ? a.v[i] : b.v[i];
  return r;
}
template <int W>
constexpr Mask<W> select(const Mask<W>& m, const Mask<W>& a, const Mask<W>& b) noexcept {
  Mask<W> r;
  for (int i = 0; i < W; ++i) r.m[i] = m.m[i] ? a.m[i] : b.m[i];
  return r;
}
template <int W>
constexpr bool any(const Mask<W>& m) noexcept {
  bool r = false;
  for (int i = 0; i < W; ++i) r = r || m.m[i];
  return r;
}
template <int W>
constexpr bool all(const Mask<W>& m) noexcept {
  bool r = true;
  for (int i = 0; i < W; ++i) r = r && m.m[i];
  return r;
}
template <int W>
constexpr Pack<W> vmin(const Pack<W>& a, const Pack<W>& b) noexcept {
  Pack<W> r;
  for (int i = 0; i < W; ++i) r.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i];
  return r;
}
template <int W>
constexpr Pack<W> vmax(const Pack<W>& a, const Pack<W>& b) noexcept {
  Pack<W> r;
  for (int i = 0; i < W; ++i) r.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i];
  return r;
}
template <int W>
constexpr Pack<W> clamp(const Pack<W>& x, const Pack<W>& lo, const Pack<W>& hi) noexcept {
  return vmin(vmax(x, lo), hi);
}

// Per-lane map with the scalar libm function.
#define AERO_PACK_MAP1(NAME, FN)                               \
  template <int W>                                             \
  inline Pack<W> NAME(const Pack<W>& x) noexcept {             \
    Pack<W> r;                                                 \
    for (int i = 0; i < W; ++i) r.v[i] = FN(x.v[i]);           \
    return r;                                                  \
  }
AERO_PACK_MAP1(vabs, std::fabs)
AERO_PACK_MAP1(vsqrt, std::sqrt)
AERO_PACK_MAP1(vsin, std::sin)
AERO_PACK_MAP1(vcos, std::cos)
AERO_PACK_MAP1(vtan, std::tan)
AERO_PACK_MAP1(vasin, std::asin)
AERO_PACK_MAP1(vexp, std::exp)
AERO_PACK_MAP1(vlog, std::log)
AERO_PACK_MAP1(vfloor, std::floor)
#undef AERO_PACK_MAP1

template <int W>
inline Pack<W> vatan2(const Pack<W>& y, const Pack<W>& x) noexcept {
  Pack<W> r;
  for (int i = 0; i < W; ++i) r.v[i] = std::atan2(y.v[i], x.v[i]);
  return r;
}
template <int W>
constexpr Mask<W> visnan(const Pack<W>& x) noexcept {
  Mask<W> r;
  for (int i = 0; i < W; ++i) r.m[i] = x.v[i] != x.v[i];
  return r;
}

// Mask helpers usable in generic code.
template <class S>
constexpr MaskOf<S> mask_all(bool b) noexcept {
  if constexpr (std::is_same_v<S, double>) {
    return b;
  } else {
    MaskOf<S> r;
    for (int i = 0; i < lanes_v<S>; ++i) r.m[i] = b;
    return r;
  }
}
// Convert a mask to S (1.0 where true, 0.0 where false).
template <class S>
constexpr S mask_to(const MaskOf<S>& m) noexcept {
  return select(m, S(1.0), S(0.0));
}

// Wrap an angle to (-pi, pi].
template <class S>
inline S wrap_pi(const S& a) noexcept {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double k2Pi = 2.0 * kPi;
  S w = a - S(k2Pi) * vfloor((a + S(kPi)) / S(k2Pi));  // [-pi, pi)
  return select(w <= S(-kPi), w + S(k2Pi), w);          // (-pi, pi]
}

}  // namespace aero
