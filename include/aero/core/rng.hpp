// Deterministic random number generation.
//   SplitMix64 for seeding, xoshiro256++ per stream, Box-Muller normals with a
//   per-stream cache. LaneRng<W> holds W independent xoshiro256++ states in SoA
//   layout (s[4][W]); its draws are bit-identical to W scalar generators.
#pragma once

#include <cmath>
#include <cstdint>

#include "aero/core/simd.hpp"

namespace aero {

struct SplitMix64 {
  std::uint64_t x;
  constexpr explicit SplitMix64(std::uint64_t seed) noexcept : x(seed) {}
  constexpr std::uint64_t next() noexcept {
    x += 0x9E3779B97F4A7C15ull;
    std::uint64_t z = x;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
};

// One SplitMix64 output for state `v` (`mix`).
constexpr std::uint64_t mix64(std::uint64_t v) noexcept { return SplitMix64(v).next(); }

constexpr std::uint64_t rotl64(std::uint64_t x, int k) noexcept { return (x << k) | (x >> (64 - k)); }

enum class Stream : std::uint64_t { Params = 0, Init = 1, Turb = 2, Sens = 3 };

constexpr std::uint64_t scenario_seed(std::uint64_t master, std::uint64_t index) noexcept {
  return mix64(master + index * 0x9E3779B97F4A7C15ull);
}

struct Xoshiro256pp {
  std::uint64_t s[4]{};

  constexpr Xoshiro256pp() noexcept = default;
  // State = four consecutive SplitMix64 outputs from state `sm_seed`.
  constexpr explicit Xoshiro256pp(std::uint64_t sm_seed) noexcept {
    SplitMix64 sm(sm_seed);
    for (auto& w : s) w = sm.next();
  }
  constexpr std::uint64_t next() noexcept {
    const std::uint64_t result = rotl64(s[0] + s[3], 23) + s[0];
    const std::uint64_t t = s[1] << 17;
    s[2] ^= s[0];
    s[3] ^= s[1];
    s[1] ^= s[2];
    s[0] ^= s[3];
    s[2] ^= t;
    s[3] = rotl64(s[3], 45);
    return result;
  }
};

// Stream generator for scenario seed `seed_i`: SplitMix64 started at
// mix(seed_i + stream_id * 0xD1B54A32D192ED03), four outputs -> xoshiro state.
constexpr Xoshiro256pp make_stream(std::uint64_t seed_i, Stream id) noexcept {
  return Xoshiro256pp(mix64(seed_i + static_cast<std::uint64_t>(id) * 0xD1B54A32D192ED03ull));
}

constexpr double kTwoPow53Inv = 1.0 / 9007199254740992.0;  // 2^-53

// u in (0, 1] and [0, 1) from one 64-bit word.
constexpr double u01_open0(std::uint64_t x) noexcept {
  return static_cast<double>((x >> 11) + 1) * kTwoPow53Inv;
}
constexpr double u01(std::uint64_t x) noexcept { return static_cast<double>(x >> 11) * kTwoPow53Inv; }

// Box-Muller pair from two words: u1 = ((w1 >> 11) + 1) * 2^-53 in (0, 1],
// u2 = (w2 >> 11) * 2^-53 in [0, 1). Taking u1 and u2 from the same word (as the
// original spec read) would make the angle a function of the radius, so a pair
// consumes two words (DECISIONS.md, 7.2).
struct BoxMuller {
  static void pair(std::uint64_t w1, std::uint64_t w2, double& n0, double& n1) noexcept {
    constexpr double kTwoPi = 6.28318530717958647692;
    const double u1 = u01_open0(w1);
    const double u2 = u01(w2);
    const double r = std::sqrt(-2.0 * std::log(u1));
    const double a = kTwoPi * u2;
    n0 = r * std::cos(a);
    n1 = r * std::sin(a);
  }
};

// Scalar normal stream with second-value cache.
struct NormalRng {
  Xoshiro256pp g;
  double cached = 0.0;
  bool has_cached = false;

  NormalRng() noexcept = default;
  explicit NormalRng(const Xoshiro256pp& gen) noexcept : g(gen) {}

  std::uint64_t next_u64() noexcept { return g.next(); }
  double uniform() noexcept { return u01(g.next()); }
  double normal() noexcept {
    if (has_cached) {
      has_cached = false;
      return cached;
    }
    double n0, n1;
    const std::uint64_t w1 = g.next();
    const std::uint64_t w2 = g.next();
    BoxMuller::pair(w1, w2, n0, n1);
    cached = n1;
    has_cached = true;
    return n0;
  }
};

// W-lane normal stream. Draw counts are lane-uniform by construction, so the cache
// flag is a single bool shared by all lanes.
template <int W>
struct LaneNormalRng {
  std::uint64_t s[4][W]{};
  double cached[W]{};
  bool has_cached = false;

  // Seeding any lane drops the shared Box-Muller cache, so a reused group starts exactly
  // like a freshly constructed one (as NormalRng does on re-seeding).
  void seed_lane(int lane_i, const Xoshiro256pp& gen) noexcept {
    for (int k = 0; k < 4; ++k) s[k][lane_i] = gen.s[k];
    has_cached = false;
  }
  void next_u64(std::uint64_t out[W]) noexcept {
    for (int i = 0; i < W; ++i) {
      const std::uint64_t result = rotl64(s[0][i] + s[3][i], 23) + s[0][i];
      const std::uint64_t t = s[1][i] << 17;
      s[2][i] ^= s[0][i];
      s[3][i] ^= s[1][i];
      s[1][i] ^= s[2][i];
      s[0][i] ^= s[3][i];
      s[2][i] ^= t;
      s[3][i] = rotl64(s[3][i], 45);
      out[i] = result;
    }
  }
  Pack<W> normal() noexcept {
    Pack<W> r;
    if (has_cached) {
      has_cached = false;
      for (int i = 0; i < W; ++i) r.v[i] = cached[i];
      return r;
    }
    std::uint64_t w1[W], w2[W];
    next_u64(w1);
    next_u64(w2);
    for (int i = 0; i < W; ++i) BoxMuller::pair(w1[i], w2[i], r.v[i], cached[i]);
    has_cached = true;
    return r;
  }
  Pack<W> uniform() noexcept {
    std::uint64_t w[W];
    next_u64(w);
    Pack<W> r;
    for (int i = 0; i < W; ++i) r.v[i] = u01(w[i]);
    return r;
  }
};

// Generic accessor: NormalRngOf<double> = NormalRng, NormalRngOf<Pack<W>> = LaneNormalRng<W>.
template <class S>
struct normal_rng_of;
template <>
struct normal_rng_of<double> {
  using type = NormalRng;
};
template <int W>
struct normal_rng_of<Pack<W>> {
  using type = LaneNormalRng<W>;
};
template <class S>
using NormalRngOf = typename normal_rng_of<S>::type;

}  // namespace aero
