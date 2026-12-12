// Statistics for the Monte Carlo report: order-statistic quantiles with distribution-free
// confidence intervals, Wilson score intervals, exact McNemar test, Student-t mean
// intervals, and a paired bootstrap of a quantile difference.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "aero/core/rng.hpp"

namespace aero::stats {

inline constexpr double kInf = std::numeric_limits<double>::infinity();

// p-quantile of ascending data: x_(ceil(p n)), 1-based rank clamped to [1, n].
inline std::size_t quantile_rank(std::size_t n, double p) noexcept {
  const double r = std::ceil(p * static_cast<double>(n) - 1e-12);
  return static_cast<std::size_t>(std::clamp(r, 1.0, static_cast<double>(n)));
}
inline double quantile_sorted(const std::vector<double>& s, double p) noexcept {
  return s.empty() ? std::nan("") : s[quantile_rank(s.size(), p) - 1];
}

// log of the binomial pmf.
inline double log_binom_pmf(std::size_t k, std::size_t n, double p) noexcept {
  const double kk = static_cast<double>(k), nn = static_cast<double>(n);
  const double lc = std::lgamma(nn + 1) - std::lgamma(kk + 1) - std::lgamma(nn - kk + 1);
  const double a = p <= 0 ? (k == 0 ? 0.0 : -kInf) : kk * std::log(p);
  const double b = p >= 1 ? (k == n ? 0.0 : -kInf) : (nn - kk) * std::log1p(-p);
  return lc + a + b;
}

// cdf[r] = P(X <= r) for X ~ Bin(n, p), r = 0..n (summed in log-sum-exp form).
inline std::vector<double> binom_cdf_table(std::size_t n, double p) {
  std::vector<double> lp(n + 1);
  double mx = -kInf;
  for (std::size_t k = 0; k <= n; ++k) mx = std::max(mx, lp[k] = log_binom_pmf(k, n, p));
  std::vector<double> cdf(n + 1);
  double acc = 0;
  for (std::size_t k = 0; k <= n; ++k) {
    acc += std::exp(lp[k] - mx);
    cdf[k] = acc;
  }
  for (double& c : cdf) c /= acc;
  return cdf;
}

// Ranks [l, u] (1-based) of a distribution-free 95% CI for the p-quantile: l is the
// largest r with P(X <= r - 1) <= 0.025, u the smallest r with P(X <= r - 1) >= 0.975.
// l = 0 means unbounded below; u = n + 1 means unbounded above.
struct RankCi {
  std::size_t l = 0, u = 0;
};
inline RankCi quantile_ci_ranks(std::size_t n, double p) {
  RankCi c;
  if (n == 0) return c;
  if (n > 20000) {  // normal approximation
    const double m = static_cast<double>(n) * p, h = 1.96 * std::sqrt(m * (1 - p));
    c.l = static_cast<std::size_t>(std::max(0.0, std::floor(m - h)));
    const double u = std::ceil(m + h) + 1;
    c.u = u > static_cast<double>(n) ? n + 1 : static_cast<std::size_t>(u);
    return c;
  }
  const auto cdf = binom_cdf_table(n, p);
  auto F = [&](std::size_t r) { return r == 0 ? 0.0 : cdf[r - 1]; };  // P(X <= r - 1)
  c.l = 0;
  for (std::size_t r = 1; r <= n; ++r)
    if (F(r) <= 0.025) c.l = r;
  c.u = n + 1;
  for (std::size_t r = 1; r <= n; ++r)
    if (F(r) >= 0.975) {
      c.u = r;
      break;
    }
  return c;
}

struct QuantileEst {
  double value = 0, lo = 0, hi = 0;  // lo = -inf / hi = +inf when the data cannot bound it
};
inline QuantileEst quantile_with_ci(const std::vector<double>& sorted, double p) {
  QuantileEst q;
  const std::size_t n = sorted.size();
  if (n == 0) return {std::nan(""), std::nan(""), std::nan("")};
  q.value = quantile_sorted(sorted, p);
  const RankCi c = quantile_ci_ranks(n, p);
  q.lo = c.l == 0 ? -kInf : sorted[c.l - 1];
  q.hi = c.u > n ? kInf : sorted[c.u - 1];
  return q;
}

struct Interval {
  double est = 0, lo = 0, hi = 0;
};

// Wilson score interval for x successes out of n (z = 1.96).
inline Interval wilson(std::uint64_t x, std::uint64_t n, double z = 1.96) noexcept {
  if (n == 0) return {std::nan(""), 0, 1};
  const double nn = static_cast<double>(n), ph = static_cast<double>(x) / nn, z2 = z * z;
  const double centre = (ph + z2 / (2 * nn)) / (1 + z2 / nn);
  const double half = z / (1 + z2 / nn) * std::sqrt(ph * (1 - ph) / nn + z2 / (4 * nn * nn));
  return {ph, std::max(0.0, centre - half), std::min(1.0, centre + half)};
}

// Exact two-sided McNemar p-value: binomial test of min(b, c) out of b + c at p = 0.5.
inline double mcnemar_exact(std::uint64_t b, std::uint64_t c) noexcept {
  const std::uint64_t n = b + c;
  if (n == 0) return 1.0;
  const std::uint64_t k = std::min(b, c);
  double s = 0;
  for (std::uint64_t i = 0; i <= k; ++i) s += std::exp(log_binom_pmf(i, n, 0.5));
  return std::min(1.0, 2 * s);
}

// ---- Student t ------------------------------------------------------------------------
// Regularized incomplete beta I_x(a, b) by Lentz's continued fraction.
inline double betacf(double a, double b, double x) noexcept {
  const double tiny = 1e-300;
  double qab = a + b, qap = a + 1, qam = a - 1, c = 1, d = 1 - qab * x / qap;
  if (std::fabs(d) < tiny) d = tiny;
  d = 1 / d;
  double h = d;
  for (int m = 1; m <= 300; ++m) {
    const double m2 = 2 * m;
    double aa = m * (b - m) * x / ((qam + m2) * (a + m2));
    d = 1 + aa * d;
    if (std::fabs(d) < tiny) d = tiny;
    c = 1 + aa / c;
    if (std::fabs(c) < tiny) c = tiny;
    d = 1 / d;
    h *= d * c;
    aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2));
    d = 1 + aa * d;
    if (std::fabs(d) < tiny) d = tiny;
    c = 1 + aa / c;
    if (std::fabs(c) < tiny) c = tiny;
    d = 1 / d;
    const double del = d * c;
    h *= del;
    if (std::fabs(del - 1) < 1e-15) break;
  }
  return h;
}
inline double inc_beta(double a, double b, double x) noexcept {
  if (x <= 0) return 0;
  if (x >= 1) return 1;
  const double lbt = std::lgamma(a + b) - std::lgamma(a) - std::lgamma(b) + a * std::log(x) + b * std::log1p(-x);
  if (x < (a + 1) / (a + b + 2)) return std::exp(lbt) * betacf(a, b, x) / a;
  return 1 - std::exp(lbt) * betacf(b, a, 1 - x) / b;
}
inline double t_cdf(double t, double df) noexcept {
  const double x = df / (df + t * t);
  const double tail = 0.5 * inc_beta(df / 2, 0.5, x);
  return t >= 0 ? 1 - tail : tail;
}
// Two-sided critical value t_{1 - alpha/2, df} by bisection.
inline double t_crit(double df, double conf = 0.95) noexcept {
  const double target = 1 - (1 - conf) / 2;
  double lo = 0, hi = 1000;
  for (int i = 0; i < 200; ++i) {
    const double mid = 0.5 * (lo + hi);
    (t_cdf(mid, df) < target ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}

// Mean with a 95% Student-t interval from the standard error across samples.
inline Interval mean_ci(const std::vector<double>& v) noexcept {
  const std::size_t n = v.size();
  if (n == 0) return {std::nan(""), std::nan(""), std::nan("")};
  double m = 0;
  for (double x : v) m += x;
  m /= static_cast<double>(n);
  if (n < 2) return {m, -kInf, kInf};
  double ss = 0;
  for (double x : v) ss += (x - m) * (x - m);
  const double se = std::sqrt(ss / static_cast<double>(n - 1) / static_cast<double>(n));
  const double t = t_crit(static_cast<double>(n - 1));
  return {m, m - t * se, m + t * se};
}

// Paired bootstrap of quantile(b) - quantile(a) over resampled scenario indices.
inline Interval paired_bootstrap_quantile_diff(const std::vector<double>& a, const std::vector<double>& b, double p,
                                               int resamples, std::uint64_t seed) {
  const std::size_t n = a.size();
  auto q = [&](std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return quantile_sorted(v, p);
  };
  Interval out;
  if (n == 0 || b.size() != n) return {std::nan(""), std::nan(""), std::nan("")};
  out.est = q(b) - q(a);
  Xoshiro256pp g(seed);
  std::vector<double> diffs(static_cast<std::size_t>(resamples));
  std::vector<double> ra(n), rb(n);
  for (int r = 0; r < resamples; ++r) {
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t j = static_cast<std::size_t>(g.next() % n);
      ra[i] = a[j];
      rb[i] = b[j];
    }
    diffs[static_cast<std::size_t>(r)] = q(rb) - q(ra);
  }
  std::sort(diffs.begin(), diffs.end());
  out.lo = quantile_sorted(diffs, 0.025);
  out.hi = quantile_sorted(diffs, 0.975);
  return out;
}

}  // namespace aero::stats
