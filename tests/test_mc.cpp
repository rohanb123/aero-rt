#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "aero/mc/mc_cli.hpp"
#include "aero/mc/stats.hpp"

using namespace aero;
using Catch::Approx;

namespace {

McSetup setup(double horizon_s, std::uint64_t seed = 4242) {
  Config cfg = Config::from_file(AERO_SOURCE_DIR "/config/default.cfg");
  cfg.merge(Config::from_file(AERO_SOURCE_DIR "/config/scenarios.cfg"));
  cfg.set("horizon_s", std::to_string(horizon_s));
  return make_mc_setup(cfg, seed);
}

McRun run(const McSetup& s, int level, std::size_t n, int threads, std::size_t first = 0, int order = 0) {
  McRunOptions o;
  o.first = first;
  o.n = n;
  o.level = level;
  o.group_order = order;
  return run_level(s, o, threads);
}

int hw() { return static_cast<int>(std::max(1u, std::thread::hardware_concurrency())); }

void require_same(const McRun& a, const McRun& b) {
  REQUIRE(a.results.size() == b.results.size());
  for (std::size_t i = 0; i < a.results.size(); ++i) {
    INFO("scenario " << i);
    REQUIRE(results_bit_equal(a.results[i], b.results[i]));
  }
  REQUIRE(a.hash == b.hash);
}

}  // namespace

namespace {
void lane_equivalence(double horizon) {
  const McSetup s = setup(horizon);
  const McRun ref = run(s, 3, 64, 1);
  for (int level : {4, 5, 6})
    for (int threads : {1, 3, hw()})
      for (int order : {0, 1}) {
        INFO("level " << level << " threads " << threads << " order " << order);
        require_same(ref, run(s, level, 64, threads, 0, order));
      }
}
}  // namespace

TEST_CASE("Lane equivalence: L3 scalar, L4/L5/L6 lanes, any thread count and group order (5 s)", "[mc]") {
  lane_equivalence(5.0);
}

TEST_CASE("Lane equivalence on 64 scenarios x 60 s", "[mc][slow]") { lane_equivalence(60.0); }

TEST_CASE("Thread-count invariance of result_hash (L2 and L6)", "[mc]") {
  const McSetup s = setup(4.0);
  for (int level : {2, 6}) {
    const auto h1 = run(s, level, 48, 1).hash;
    for (int t : {2, 4, hw()}) REQUIRE(run(s, level, 48, t).hash == h1);
  }
}

TEST_CASE("Scenario i does not depend on how many scenarios are requested", "[mc]") {
  const McSetup s = setup(5.0);
  const McRun a = run(s, 5, 40, 2), b = run(s, 5, 80, 3);
  for (std::size_t i = 0; i < 40; ++i) REQUIRE(results_bit_equal(a.results[i], b.results[i]));
  const McRun c = run(s, 5, 20, 2, 20);  // [20, 40) on its own
  for (std::size_t i = 0; i < 20; ++i) REQUIRE(results_bit_equal(a.results[20 + i], c.results[i]));
}

TEST_CASE("Naive L0 equals L1 and L2 bit for bit (quick)", "[mc][naive]") {
  const McSetup s = setup(10.0);
  const McRun l0 = run(s, 0, 24, 3), l1 = run(s, 1, 24, 2), l2 = run(s, 2, 24, 3);
  require_same(l0, l2);
  require_same(l1, l2);
}

TEST_CASE("Naive L0 equals L2 on 200 scenarios x 60 s", "[mc][naive][slow]") {
  const McSetup s = setup(60.0);
  require_same(run(s, 0, 200, hw()), run(s, 2, 200, hw()));
}

TEST_CASE("Structured (L3) vs dense (L2): flags and central quantiles agree", "[mc][slow]") {
  const McSetup s = setup(60.0);
  const McRun d = run(s, 2, 200, hw()), st = run(s, 3, 200, hw());
  std::size_t flag_diff = 0;
  std::vector<double> ed, es;
  for (std::size_t i = 0; i < 200; ++i) {
    flag_diff += d.results[i].fail_bits != st.results[i].fail_bits;
    ed.push_back(d.results[i].max_abs_e_h);
    es.push_back(st.results[i].max_abs_e_h);
  }
  std::sort(ed.begin(), ed.end());
  std::sort(es.begin(), es.end());
  REQUIRE(flag_diff <= 1);  // 0.5% of 200
  for (double p : {0.5, 0.95}) {
    const double a = stats::quantile_sorted(ed, p), b = stats::quantile_sorted(es, p);
    REQUIRE(std::abs(a - b) <= 1e-6 * std::abs(a));
  }
  for (double p : {0.99, 0.999, 1.0})
    WARN("p" << p << " dense " << stats::quantile_sorted(ed, p) << " structured " << stats::quantile_sorted(es, p));
}

TEST_CASE("Smoke: 200 scenarios x 20 s, nominal cohort never fails", "[mc]") {
  const McSetup s = setup(20.0, 20261211);
  const auto t0 = std::chrono::steady_clock::now();
  const McRun r = run(s, 6, 200, hw());
  REQUIRE(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 60.0);
  std::size_t nominal = 0, nominal_fail = 0;
  for (const auto& x : r.results)
    if (x.cohort == kNominal) {
      ++nominal;
      nominal_fail += x.failed();
    }
  REQUIRE(nominal > 10);
  REQUIRE(nominal_fail == 0);
}

// ---- statistics ---------------------------------------------------------------------
TEST_CASE("Wilson interval known values", "[stats]") {
  const auto a = stats::wilson(0, 10000);
  REQUIRE(a.lo == 0.0);
  REQUIRE(a.hi == Approx(3.840125e-4).epsilon(1e-6));
  REQUIRE(a.hi == Approx(3.8416 / (10000 + 3.8416)).epsilon(1e-9));
  const auto b = stats::wilson(5, 20);
  REQUIRE(b.lo == Approx(0.111860052789).epsilon(1e-9));
  REQUIRE(b.hi == Approx(0.468705009958).epsilon(1e-9));
}

TEST_CASE("Quantile definition is x_(ceil(p n))", "[stats]") {
  std::vector<double> x;
  for (int i = 1; i <= 10000; ++i) x.push_back(i);
  REQUIRE(stats::quantile_sorted(x, 0.999) == 9990);  // the 10th largest
  REQUIRE(stats::quantile_sorted(x, 0.5) == 5000);
  REQUIRE(stats::quantile_sorted(x, 1.0) == 10000);
  REQUIRE(stats::quantile_sorted(x, 0.0) == 1);
  REQUIRE(stats::quantile_sorted({1, 2, 3}, 0.5) == 2);
}

TEST_CASE("Distribution-free quantile CI ranks match brute-force binomial sums", "[stats]") {
  for (std::size_t n : {5u, 10u, 20u, 37u, 60u})
    for (double p : {0.1, 0.5, 0.9, 0.99}) {
      // Brute force: CDF by direct summation of C(n, i) p^i (1-p)^(n-i) with exact binomials.
      std::vector<double> cdf(n + 1);
      double acc = 0, c = 1;
      for (std::size_t i = 0; i <= n; ++i) {
        if (i > 0) c = c * static_cast<double>(n - i + 1) / static_cast<double>(i);
        acc += c * std::pow(p, static_cast<double>(i)) * std::pow(1 - p, static_cast<double>(n - i));
        cdf[i] = acc;
      }
      auto F = [&](std::size_t r) { return r == 0 ? 0.0 : cdf[r - 1]; };
      std::size_t l = 0, u = n + 1;
      for (std::size_t r = 1; r <= n; ++r)
        if (F(r) <= 0.025) l = r;
      for (std::size_t r = 1; r <= n; ++r)
        if (F(r) >= 0.975) {
          u = r;
          break;
        }
      const auto ci = stats::quantile_ci_ranks(n, p);
      INFO("n " << n << " p " << p);
      REQUIRE(ci.l == l);
      REQUIRE(ci.u == u);
    }
  // Small samples cannot bound high quantiles: the upper limit is +inf.
  std::vector<double> x{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
  REQUIRE(std::isinf(stats::quantile_with_ci(x, 0.999).hi));
}

TEST_CASE("Exact McNemar p-value equals the hand-computed binomial tail", "[stats]") {
  REQUIRE(stats::mcnemar_exact(1, 9) == Approx(22.0 / 1024.0).epsilon(1e-12));
  REQUIRE(stats::mcnemar_exact(0, 0) == 1.0);
  REQUIRE(stats::mcnemar_exact(5, 5) == 1.0);
  REQUIRE(stats::mcnemar_exact(0, 6) == Approx(2.0 / 64.0).epsilon(1e-12));
}

TEST_CASE("Student-t mean interval (NEES interval formula)", "[stats]") {
  REQUIRE(stats::t_crit(4) == Approx(2.776445105).epsilon(1e-7));
  REQUIRE(stats::t_crit(1000) == Approx(1.962339).epsilon(1e-5));
  const auto m = stats::mean_ci({1, 2, 3, 4, 5});
  REQUIRE(m.est == 3.0);
  const double half = 2.776445105 * std::sqrt(2.5) / std::sqrt(5.0);
  REQUIRE(m.lo == Approx(3.0 - half).epsilon(1e-7));
  REQUIRE(m.hi == Approx(3.0 + half).epsilon(1e-7));
}

TEST_CASE("Paired bootstrap of a quantile difference is zero for identical arms", "[stats]") {
  std::vector<double> a;
  for (int i = 0; i < 500; ++i) a.push_back(std::sin(i * 0.37) * 10 + i * 0.01);
  const auto z = stats::paired_bootstrap_quantile_diff(a, a, 0.99, 200, 1);
  REQUIRE(z.est == 0.0);
  REQUIRE(z.lo == 0.0);
  REQUIRE(z.hi == 0.0);
  std::vector<double> b = a;
  for (double& v : b) v += 2.0;
  const auto d = stats::paired_bootstrap_quantile_diff(a, b, 0.99, 200, 1);
  REQUIRE(d.est == Approx(2.0));
  REQUIRE(d.lo == Approx(2.0));
}
