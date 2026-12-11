#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>
#include <type_traits>

#include "aero/core/simd.hpp"

using namespace aero;

static_assert(!std::is_convertible_v<Mask<4>, bool>, "Mask<W> must not convert to bool");
static_assert(!std::is_convertible_v<Mask<1>, bool>, "Mask<1> must not convert to bool");
static_assert(std::is_same_v<MaskOf<double>, bool>);
static_assert(alignof(Pack<4>) == 32 && alignof(Pack<8>) == 64);

template <int W>
static void check_pack_ops(std::mt19937_64& rng) {
  std::uniform_real_distribution<double> d(-10.0, 10.0);
  for (int rep = 0; rep < 200; ++rep) {
    Pack<W> a, b, c;
    for (int i = 0; i < W; ++i) {
      a.v[i] = d(rng);
      b.v[i] = d(rng);
      c.v[i] = std::fabs(d(rng)) + 0.1;
    }
    const auto sum = a + b, dif = a - b, prd = a * b, quo = a / c;
    const auto mn = vmin(a, b), mx = vmax(a, b), cl = clamp(a, Pack<W>(-1.0), Pack<W>(2.0));
    const auto sq = vsqrt(c), sn = vsin(a), at = vatan2(a, b), neg = -a;
    const Mask<W> lt = a < b;
    const auto sel = select(lt, a, b);
    for (int i = 0; i < W; ++i) {
      const double x = a.v[i], y = b.v[i], z = c.v[i];
      REQUIRE(sum.v[i] == x + y);
      REQUIRE(dif.v[i] == x - y);
      REQUIRE(prd.v[i] == x * y);
      REQUIRE(quo.v[i] == x / z);
      REQUIRE(mn.v[i] == vmin(x, y));
      REQUIRE(mx.v[i] == vmax(x, y));
      REQUIRE(cl.v[i] == clamp(x, -1.0, 2.0));
      REQUIRE(sq.v[i] == std::sqrt(z));
      REQUIRE(sn.v[i] == std::sin(x));
      REQUIRE(at.v[i] == std::atan2(x, y));
      REQUIRE(neg.v[i] == -x);
      REQUIRE(lt.m[i] == (x < y));
      REQUIRE(sel.v[i] == select(x < y, x, y));
    }
  }
}

TEST_CASE("Pack<W> ops equal scalar ops lane by lane", "[simd]") {
  std::mt19937_64 rng(7);
  check_pack_ops<1>(rng);
  check_pack_ops<4>(rng);
  check_pack_ops<8>(rng);
}

TEST_CASE("Mask any/all and logic", "[simd]") {
  Mask<4> m{};
  REQUIRE_FALSE(any(m));
  m.m[2] = true;
  REQUIRE(any(m));
  REQUIRE_FALSE(all(m));
  REQUIRE(all(!(m & !m)));
  REQUIRE(all(m | !m));
}

TEST_CASE("wrap_pi maps angles into the range from -pi exclusive to pi inclusive", "[simd]") {
  const double pi = 3.14159265358979323846;
  REQUIRE(wrap_pi(pi) == pi);
  REQUIRE(wrap_pi(-pi) == pi);
  REQUIRE(std::fabs(wrap_pi(3 * pi + 0.1) - (-pi + 0.1)) < 1e-12);
  REQUIRE(std::fabs(wrap_pi(0.3) - 0.3) < 1e-15);
  const Pack<4> p = wrap_pi(Pack<4>(7.0));
  REQUIRE(p.v[3] == wrap_pi(7.0));
}
