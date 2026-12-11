#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "aero/core/rng.hpp"

using namespace aero;

TEST_CASE("SplitMix64 known answers (reference implementation)", "[rng]") {
  SplitMix64 sm(1234567);
  REQUIRE(sm.next() == 6457827717110365317ull);
  REQUIRE(sm.next() == 3203168211198807973ull);
  REQUIRE(sm.next() == 9817491932198370423ull);
}

TEST_CASE("xoshiro256++ known answers (reference implementation)", "[rng]") {
  Xoshiro256pp g;
  g.s[0] = 1;
  g.s[1] = 2;
  g.s[2] = 3;
  g.s[3] = 4;
  REQUIRE(g.next() == 41943041ull);
  REQUIRE(g.next() == 58720359ull);
  REQUIRE(g.next() == 3588806011781223ull);
  REQUIRE(g.next() == 3591011842654386ull);
  Xoshiro256pp h(42);  // state from SplitMix64(42)
  REQUIRE(h.next() == 15021278609987233951ull);
  REQUIRE(h.next() == 5881210131331364753ull);
  REQUIRE(h.next() == 18149643915985481100ull);
}

TEST_CASE("Box-Muller normals: mean, variance, skewness, kurtosis", "[rng]") {
  NormalRng r(make_stream(scenario_seed(20261211, 0), Stream::Sens));
  const int n = 10'000'000;
  double s1 = 0, s2 = 0, s3 = 0, s4 = 0;
  for (int i = 0; i < n; ++i) {
    const double x = r.normal();
    const double x2 = x * x;
    s1 += x;
    s2 += x2;
    s3 += x2 * x;
    s4 += x2 * x2;
  }
  const double mean = s1 / n, var = s2 / n - mean * mean;
  const double skew = s3 / n, kurt = s4 / n;
  REQUIRE(std::fabs(mean) < 4 * std::sqrt(1.0 / n));
  REQUIRE(std::fabs(var - 1) < 4 * std::sqrt(2.0 / n));
  REQUIRE(std::fabs(skew) < 4 * std::sqrt(15.0 / n));
  REQUIRE(std::fabs(kurt - 3) < 4 * std::sqrt(96.0 / n));
}

TEST_CASE("Streams of one scenario are uncorrelated", "[rng]") {
  const auto seed = scenario_seed(20261211, 17);
  NormalRng a(make_stream(seed, Stream::Turb)), b(make_stream(seed, Stream::Sens));
  const int n = 1'000'000;
  double sab = 0, saa = 0, sbb = 0;
  for (int i = 0; i < n; ++i) {
    const double x = a.normal(), y = b.normal();
    sab += x * y;
    saa += x * x;
    sbb += y * y;
  }
  REQUIRE(std::fabs(sab / std::sqrt(saa * sbb)) < 1e-3 * 4);  // 4 standard errors at n = 1e6
}

TEST_CASE("LaneNormalRng lanes equal scalar streams bit for bit", "[rng]") {
  LaneNormalRng<4> lanes;
  NormalRng sc[4];
  for (int i = 0; i < 4; ++i) {
    const auto g = make_stream(scenario_seed(99, static_cast<std::uint64_t>(i)), Stream::Turb);
    lanes.seed_lane(i, g);
    sc[i] = NormalRng(g);
  }
  for (int k = 0; k < 1001; ++k) {
    const Pack<4> v = lanes.normal();
    for (int i = 0; i < 4; ++i) REQUIRE(v.v[i] == sc[i].normal());
  }
}
