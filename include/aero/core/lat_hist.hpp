// Fixed-size log-linear latency histogram (HdrHistogram-style), no allocation after
// construction. Range 0 .. 2^40 ns, SUB_BITS = 7: values below 128 map to themselves;
// above that, with e = floor(log2 v) >= 7, index = (e - 6) * 128 + (v >> (e - 7)) - 128,
// so every bucket is used and the relative error is at most 1/128.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace aero {

namespace lathist_detail {
inline constexpr std::uint64_t kMaxValue = (1ull << 40) - 1;
constexpr std::size_t index_of(std::uint64_t v) noexcept {
  if (v > kMaxValue) v = kMaxValue;
  if (v < 128) return static_cast<std::size_t>(v);
  const int e = 63 - std::countl_zero(v);
  return static_cast<std::size_t>((e - 6) * 128) + static_cast<std::size_t>(v >> (e - 7)) - 128;
}
constexpr std::uint64_t lower_bound(std::size_t i) noexcept {
  if (i < 128) return i;
  const int e = static_cast<int>(i / 128) + 6;
  const std::uint64_t mant = i % 128 + 128;
  return mant << (e - 7);
}
inline constexpr std::size_t kBuckets = index_of(kMaxValue) + 1;
}  // namespace lathist_detail

class LatHist {
 public:
  static constexpr int kSubBits = 7;
  static constexpr std::uint64_t kSub = 1ull << kSubBits;  // 128
  static constexpr std::uint64_t kMaxValue = lathist_detail::kMaxValue;

  static constexpr std::size_t index_of(std::uint64_t v) noexcept { return lathist_detail::index_of(v); }
  static constexpr std::uint64_t lower_bound(std::size_t i) noexcept { return lathist_detail::lower_bound(i); }
  static constexpr std::size_t kBuckets = lathist_detail::kBuckets;
  static constexpr std::uint64_t upper_bound(std::size_t i) noexcept {  // inclusive
    return i + 1 < kBuckets ? lower_bound(i + 1) - 1 : kMaxValue;
  }

  void record(std::uint64_t v) noexcept {
    ++counts_[index_of(v)];
    ++count_;
    sum_ += static_cast<double>(v);
    min_ = std::min(min_, v);
    max_ = std::max(max_, v);
  }
  // Signed convenience: negative values (possible for clock-mapping noise) record as 0.
  void record_signed(std::int64_t v) noexcept { record(v < 0 ? 0 : static_cast<std::uint64_t>(v)); }

  void merge(const LatHist& o) noexcept {
    for (std::size_t i = 0; i < kBuckets; ++i) counts_[i] += o.counts_[i];
    count_ += o.count_;
    sum_ += o.sum_;
    min_ = std::min(min_, o.min_);
    max_ = std::max(max_, o.max_);
  }
  void reset() noexcept { *this = LatHist{}; }

  std::uint64_t count() const noexcept { return count_; }
  std::uint64_t min() const noexcept { return count_ ? min_ : 0; }
  std::uint64_t max() const noexcept { return max_; }  // exact
  double mean() const noexcept { return count_ ? sum_ / static_cast<double>(count_) : 0.0; }

  // Highest value equivalent to the bucket holding the p-th percentile, capped at the
  // exact max (so p = 100 returns max()).
  std::uint64_t value_at_percentile(double p) const noexcept {
    if (count_ == 0) return 0;
    const double want = std::ceil(std::clamp(p, 0.0, 100.0) / 100.0 * static_cast<double>(count_));
    const std::uint64_t target = std::max<std::uint64_t>(1, static_cast<std::uint64_t>(want));
    std::uint64_t acc = 0;
    for (std::size_t i = 0; i < kBuckets; ++i) {
      acc += counts_[i];
      if (acc >= target) return std::min(upper_bound(i), max_);
    }
    return max_;
  }

  // CSV: bucket lower bound (ns), count; non-empty buckets only.
  bool dump_csv(const char* path) const noexcept {
    std::FILE* f = std::fopen(path, "w");
    if (!f) return false;
    std::fprintf(f, "lower_ns,count\n");
    for (std::size_t i = 0; i < kBuckets; ++i)
      if (counts_[i])
        std::fprintf(f, "%llu,%llu\n", static_cast<unsigned long long>(lower_bound(i)),
                     static_cast<unsigned long long>(counts_[i]));
    return std::fclose(f) == 0;
  }

  std::uint64_t bucket_count(std::size_t i) const noexcept { return counts_[i]; }

 private:
  std::array<std::uint64_t, kBuckets> counts_{};
  std::uint64_t count_ = 0;
  double sum_ = 0;
  std::uint64_t min_ = std::numeric_limits<std::uint64_t>::max();
  std::uint64_t max_ = 0;
};

static_assert(LatHist::index_of(127) == 127 && LatHist::index_of(128) == 128 && LatHist::index_of(255) == 255 &&
              LatHist::index_of(256) == 256);
static_assert(LatHist::lower_bound(LatHist::index_of(1000)) <= 1000 &&
              LatHist::upper_bound(LatHist::index_of(1000)) >= 1000);

}  // namespace aero
