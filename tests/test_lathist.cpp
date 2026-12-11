#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <random>

#include "aero/core/lat_hist.hpp"

using aero::LatHist;

TEST_CASE("LatHist bucket index is exact below 128 and has <= 1/128 relative error above", "[lathist]") {
  for (std::uint64_t v = 0; v < 128; ++v) REQUIRE(LatHist::index_of(v) == v);
  REQUIRE(LatHist::index_of(128) == 128);
  // Every index is used, buckets are contiguous and increasing.
  for (std::size_t i = 1; i < LatHist::kBuckets; ++i) {
    REQUIRE(LatHist::lower_bound(i) > LatHist::lower_bound(i - 1));
    REQUIRE(LatHist::index_of(LatHist::lower_bound(i)) == i);
    REQUIRE(LatHist::index_of(LatHist::lower_bound(i) - 1) == i - 1);
  }
  std::mt19937_64 g(5);
  for (int n = 0; n < 100000; ++n) {
    const std::uint64_t v = g() >> (24 + g() % 40);
    const std::size_t i = LatHist::index_of(v);
    REQUIRE(LatHist::lower_bound(i) <= v);
    REQUIRE(v <= LatHist::upper_bound(i));
    const double width = static_cast<double>(LatHist::upper_bound(i) - LatHist::lower_bound(i) + 1);
    if (v >= 128) REQUIRE(width / static_cast<double>(LatHist::lower_bound(i)) <= 1.0 / 128.0 + 1e-12);
  }
  REQUIRE(LatHist::index_of(~0ull) == LatHist::kBuckets - 1);
}

TEST_CASE("LatHist percentiles, min/max/mean and merge", "[lathist]") {
  auto h = std::make_unique<LatHist>();
  for (std::uint64_t v = 1; v <= 10000; ++v) h->record(v);
  REQUIRE(h->count() == 10000);
  REQUIRE(h->min() == 1);
  REQUIRE(h->max() == 10000);
  REQUIRE(h->mean() == 5000.5);
  const auto p50 = h->value_at_percentile(50);
  REQUIRE(p50 >= 5000);
  REQUIRE(static_cast<double>(p50) <= 5000 * (1 + 1.0 / 128));
  const auto p99 = h->value_at_percentile(99);
  REQUIRE(p99 >= 9900);
  REQUIRE(static_cast<double>(p99) <= 9900 * (1 + 1.0 / 128));
  REQUIRE(h->value_at_percentile(100) == 10000);
  auto h2 = std::make_unique<LatHist>();
  h2->record(1'000'000);
  h->merge(*h2);
  REQUIRE(h->count() == 10001);
  REQUIRE(h->max() == 1'000'000);
  REQUIRE(h->value_at_percentile(100) == 1'000'000);
  h->record_signed(-5);
  REQUIRE(h->min() == 0);
}
