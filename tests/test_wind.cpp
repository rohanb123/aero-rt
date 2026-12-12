#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

#include "aero/core/rng.hpp"
#include "aero/sim/dryden.hpp"
#include "aero/sim/wind.hpp"

using namespace aero;

namespace {
const DrydenShape& shape() {
  static const DrydenShape s = DrydenShape::make(533.0, 55.0, 1e-3);
  return s;
}
double cpc(const DrydenShape& s, const Mat<double, 2, 2>& M) {
  return s.c[0] * s.c[0] * M(0, 0) + s.c[0] * s.c[1] * (M(0, 1) + M(1, 0)) + s.c[1] * s.c[1] * M(1, 1);
}
}  // namespace

TEST_CASE("Van Loan Qd matches a brute-force Simpson integral", "[wind]") {
  const auto& s = shape();
  const double tau = s.tau, dt = 1e-3;
  // Q = int_0^dt e^{A u} B B^T e^{A^T u} du with A = (1/tau)[[-1,0],[1,-1]], B = [1/tau, 0]^T.
  // e^{A u} = e^{-u/tau} [[1,0],[u/tau,1]], so e^{A u} B = e^{-u/tau} [1/tau, u/tau^2].
  auto integrand = [&](double u) {
    const double e = std::exp(-u / tau);
    const double g0 = e / tau, g1 = e * u / (tau * tau);
    Mat<double, 2, 2> m{};
    m(0, 0) = g0 * g0;
    m(0, 1) = m(1, 0) = g0 * g1;
    m(1, 1) = g1 * g1;
    return m;
  };
  const int n = 2000;
  Mat<double, 2, 2> Q{};
  for (int i = 0; i <= n; ++i) {
    const double w = (i == 0 || i == n) ? 1.0 : (i % 2 ? 4.0 : 2.0);
    Q += integrand(dt * i / n) * (w * dt / (3.0 * n));
  }
  REQUIRE(std::fabs(s.Qd(0, 0) - Q(0, 0)) / Q(0, 0) < 1e-8);
  REQUIRE(std::fabs(s.Qd(0, 1) - Q(0, 1)) / Q(0, 1) < 1e-8);
  REQUIRE(std::fabs(s.Qd(1, 1) - Q(1, 1)) / Q(1, 1) < 1e-8);
  // Phi is the exact transition e^{-d} [[1,0],[d,1]].
  REQUIRE(std::fabs(s.Phi(0, 0) - std::exp(-s.d)) < 1e-15);
  REQUIRE(std::fabs(s.Phi(1, 0) - s.d * std::exp(-s.d)) < 1e-15);
  REQUIRE(std::fabs(s.Phi(0, 1)) < 1e-18);
}

TEST_CASE("Dryden stationary covariance solves the discrete Lyapunov equation", "[wind]") {
  const auto& s = shape();
  const auto R = s.Phi * s.Pinf * transpose(s.Phi) + s.Qd - s.Pinf;
  for (double v : R.a) REQUIRE(std::fabs(v) < 1e-12 * s.Pinf(0, 0));
  // Output variance per unit sigma is exactly 1 after the gain.
  REQUIRE(std::fabs(s.g1 * s.g1 * cpc(s, s.Pinf) - 1.0) < 1e-12);
}

TEST_CASE("Dryden ensemble: stationary variance and autocorrelation", "[wind][slow]") {
  const auto& s = shape();
  const double sigma = 2.0;
  const int nseeds = 4000;
  const long lag_tau = std::lround(s.tau / 1e-3), lag_half = lag_tau / 2, lag_2 = 2 * lag_tau;
  const long t0 = 20000;            // reference time for the autocorrelation (20 s)
  const long t_end = t0 + lag_2;    // 20 s + 2 tau ~ 39.4 s; variance also checked at 50 s below
  std::vector<double> u0(nseeds), u50(nseeds), uref(nseeds), ulag(nseeds);
  std::vector<double> vref(nseeds), vh(nseeds), v1(nseeds), v2(nseeds), w50(nseeds), v0(nseeds);
  for (int i = 0; i < nseeds; ++i) {
    NormalRng r(make_stream(scenario_seed(31337, static_cast<std::uint64_t>(i)), Stream::Turb));
    DrydenState<double> st;
    dryden_init(s, st, sigma, r);
    const auto g0 = dryden_output(s, st);
    u0[i] = g0[0];
    v0[i] = g0[1];
    for (long k = 1; k <= 50000; ++k) {
      const auto g = dryden_step(s, st, r);
      if (k == t0) {
        uref[i] = g[0];
        vref[i] = g[1];
      }
      if (k == t0 + lag_half) vh[i] = g[1];
      if (k == t0 + lag_tau) {
        ulag[i] = g[0];
        v1[i] = g[1];
      }
      if (k == t_end) v2[i] = g[1];
      if (k == 50000) {
        u50[i] = g[0];
        w50[i] = g[2];
      }
    }
  }
  auto var = [](const std::vector<double>& x) {
    double s2 = 0;
    for (double v : x) s2 += v * v;
    return s2 / static_cast<double>(x.size());
  };
  auto corr = [](const std::vector<double>& a, const std::vector<double>& b) {
    double ab = 0, aa = 0, bb = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
      ab += a[i] * b[i];
      aa += a[i] * a[i];
      bb += b[i] * b[i];
    }
    return ab / std::sqrt(aa * bb);
  };
  const double s2 = sigma * sigma;
  REQUIRE(std::fabs(var(u0) / s2 - 1) < 0.07);
  REQUIRE(std::fabs(var(u50) / s2 - 1) < 0.07);
  REQUIRE(std::fabs(var(v0) / s2 - 1) < 0.07);
  REQUIRE(std::fabs(var(w50) / s2 - 1) < 0.07);
  const double ru = static_cast<double>(lag_tau) * 1e-3 / s.tau;
  REQUIRE(std::fabs(corr(uref, ulag) - std::exp(-ru)) < 0.05);
  // v: theoretical autocorrelation c^T Phi^n Pinf c / c^T Pinf c.
  auto theory = [&](long n) {
    Mat<double, 2, 2> Pn = Mat<double, 2, 2>::identity();
    for (long j = 0; j < n; ++j) Pn = Pn * s.Phi;
    return cpc(s, Pn * s.Pinf) / cpc(s, s.Pinf);
  };
  REQUIRE(std::fabs(corr(vref, vh) - theory(lag_half)) < 0.05);
  REQUIRE(std::fabs(corr(vref, v1) - theory(lag_tau)) < 0.05);
  REQUIRE(std::fabs(corr(vref, v2) - theory(lag_2)) < 0.05);
}

TEST_CASE("1-cosine gust: zero before, peak Vm at t_g + H, zero after", "[wind]") {
  const double tg = 10, H = 2, Vm = 7;
  REQUIRE(one_cosine_gust(9.999, tg, H, Vm) == 0.0);
  REQUIRE(one_cosine_gust(tg, tg, H, Vm) == 0.0);
  REQUIRE(std::fabs(one_cosine_gust(tg + H, tg, H, Vm) - Vm) < 1e-12);
  REQUIRE(std::fabs(one_cosine_gust(tg + 2 * H, tg, H, Vm)) < 1e-12);
  REQUIRE(one_cosine_gust(tg + 2 * H + 1e-9, tg, H, Vm) == 0.0);
  REQUIRE(std::fabs(one_cosine_gust(tg + 0.5 * H, tg, H, Vm) - 0.5 * Vm) < 1e-12);
}

TEST_CASE("Shear ramp is linear between t_shear and t_shear + T and clamped outside", "[wind]") {
  REQUIRE(ramp01(1.0, 2.0, 4.0) == 0.0);
  REQUIRE(ramp01(3.0, 2.0, 4.0) == 0.25);
  REQUIRE(ramp01(5.0, 2.0, 4.0) == 0.75);
  REQUIRE(ramp01(9.0, 2.0, 4.0) == 1.0);
  WindModel<double> w;
  w.shape = shape();
  w.par.shear_on = true;
  w.par.dw = vec3<double>(10, 0, 4);
  w.par.t_shear = 2.0;
  w.par.T_ramp = 4.0;
  w.turb.sigma = 0.0;  // no turbulence
  NormalRng r(make_stream(1, Stream::Turb));
  const auto a = w.step(3000, 1e-3, r);  // t = 3 s
  REQUIRE(std::fabs(a.mean_ned[0] - 2.5) < 1e-12);
  REQUIRE(std::fabs(a.mean_ned[2] - 1.0) < 1e-12);
  REQUIRE(a.gust_b[0] == 0.0);
}
