#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <initializer_list>

#include "aero/sim/trim.hpp"

using namespace aero;

namespace {

constexpr double kDeg = kPi / 180.0;

const TrimResult& trim0() {
  static const TrimResult t = trim_level(PlantParams{}, 55.0, 1000.0);
  return t;
}

template <class F>
PlantState<double> simulate(const PlantParams& P, PlantState<double> x, const Surfaces<double>& u,
                            const WindInput<double>& w, int ticks, F&& on_tick) {
  for (int k = 1; k <= ticks; ++k) {
    x = plant_rk4(P, x, u, w, 1e-3);
    on_tick(k, x);
  }
  return x;
}

double state_maxdiff(const PlantState<double>& a, const PlantState<double>& b) {
  double m = 0;
  for (int i = 0; i < 3; ++i) {
    m = std::fmax(m, std::fabs(a.p[i] - b.p[i]));
    m = std::fmax(m, std::fabs(a.vb[i] - b.vb[i]));
    m = std::fmax(m, std::fabs(a.om[i] - b.om[i]));
  }
  m = std::fmax(m, std::fabs(a.q.w - b.q.w));
  m = std::fmax(m, std::fabs(a.q.x - b.q.x));
  m = std::fmax(m, std::fabs(a.q.y - b.q.y));
  m = std::fmax(m, std::fabs(a.q.z - b.q.z));
  return m;
}

}  // namespace

TEST_CASE("Trim converges at 55 m/s and 1000 m with plausible values", "[plant][trim]") {
  const auto& t = trim0();
  REQUIRE(t.converged);
  REQUIRE(t.residual_norm < 1e-6);
  REQUIRE(t.alpha > 0.0);
  REQUIRE(t.alpha < 2.0 * kDeg);
  REQUIRE(t.de > 0.0);  // small trailing-edge-down angle
  REQUIRE(t.dt > 0.5);
  REQUIRE(t.dt < 0.8);
  const auto d = plant_eval(PlantParams{}, t.state, t.surfaces, WindInput<double>{});
  for (int i = 0; i < 3; ++i) {
    REQUIRE(std::fabs(d.vbdot[i]) < 1e-6);
    REQUIRE(std::fabs(d.omdot[i]) < 1e-6);
  }
  REQUIRE(std::fabs(d.pdot[2]) < 1e-9);                     // level: no vertical speed
  REQUIRE(std::fabs(norm(t.state.vb) - 55.0) < 1e-12);      // V0 holds
  REQUIRE(std::fabs(-t.state.p[2] - 1000.0) < 1e-12);       // h0 holds
}

TEST_CASE("Control and wind sign conventions", "[plant][signs]") {
  const auto& t = trim0();
  const PlantParams P;
  const WindInput<double> calm{};
  auto final_state = [&](Surfaces<double> u, int ticks) {
    return simulate(P, t.state, u, calm, ticks, [](int, const PlantState<double>&) {});
  };
  SECTION("+de (trailing edge down) gives a nose-down pitch rate within 0.2 s") {
    auto u = t.surfaces;
    u.de += 2 * kDeg;
    REQUIRE(final_state(u, 200).om[1] < 0.0);
  }
  SECTION("+da gives positive roll rate") {
    auto u = t.surfaces;
    u.da += 2 * kDeg;
    REQUIRE(final_state(u, 200).om[0] > 0.0);
  }
  SECTION("+dr gives positive yaw rate") {
    auto u = t.surfaces;
    u.dr += 2 * kDeg;
    REQUIRE(final_state(u, 200).om[2] > 0.0);
  }
  SECTION("+dt increases forward acceleration") {
    auto u = t.surfaces;
    const double a0 = plant_eval(P, t.state, u, calm).vbdot[0];
    u.dt += 0.1;
    REQUIRE(plant_eval(P, t.state, u, calm).vbdot[0] > a0 + 0.1);
  }
  SECTION("a headwind increases airspeed") {
    WindInput<double> head{};
    head.mean_ned = vec3<double>(-10.0, 0.0, 0.0);  // heading north, wind blowing toward south
    AeroAux<double> a0, a1;
    plant_eval(P, t.state, t.surfaces, calm, &a0);
    plant_eval(P, t.state, t.surfaces, head, &a1);
    REQUIRE(a1.Va > a0.Va + 9.9);
  }
  SECTION("positive alpha increases CL below stall") {
    const AeroCoeffs c;
    REQUIRE(lift_coeff(c, 0.10, 0.0, 0.0) > lift_coeff(c, 0.05, 0.0, 0.0));
  }
}

TEST_CASE("Vacuum invariants: energy and angular momentum over 10 s of tumbling", "[plant][invariants]") {
  PlantParams P;
  P.vacuum = true;
  PlantState<double> x;
  x.p = vec3<double>(0, 0, -1000);
  x.vb = vec3<double>(40, -5, 12);
  x.q = quat_from_euler<double>(0.3, -0.2, 1.1);
  x.om = vec3<double>(1.2, -0.7, 2.0);
  const auto& ac = P.ac;
  auto energy = [&](const PlantState<double>& s) {
    return 0.5 * ac.mass * dot(s.vb, s.vb) - ac.mass * kG * s.p[2];
  };
  auto hvec = [&](const PlantState<double>& s) {
    return dcm(s.q) * vec3<double>(ac.Ixx * s.om[0], ac.Iyy * s.om[1], ac.Izz * s.om[2]);
  };
  auto krot = [&](const PlantState<double>& s) {
    return 0.5 * (ac.Ixx * s.om[0] * s.om[0] + ac.Iyy * s.om[1] * s.om[1] + ac.Izz * s.om[2] * s.om[2]);
  };
  const double E0 = energy(x), K0 = krot(x);
  const auto H0 = hvec(x);
  const auto x1 = simulate(P, x, Surfaces<double>{}, WindInput<double>{}, 10'000, [](int, const auto&) {});
  REQUIRE(std::fabs(energy(x1) - E0) / std::fabs(E0) < 1e-9);
  REQUIRE(std::fabs(krot(x1) - K0) / K0 < 1e-9);
  REQUIRE(norm(hvec(x1) - H0) / norm(H0) < 1e-9);
}

TEST_CASE("Convergence order: RK4 ~16x and Euler ~2x per step halving", "[plant][convergence]") {
  const auto& t = trim0();
  const PlantParams P;
  auto x0 = t.state;
  x0.om = vec3<double>(0.05, 0.03, -0.02);
  const double T = 4.0;
  auto run = [&](double dt, bool rk4) {
    auto x = x0;
    const int n = static_cast<int>(std::llround(T / dt));
    for (int k = 0; k < n; ++k)
      x = rk4 ? plant_rk4(P, x, t.surfaces, WindInput<double>{}, dt)
              : plant_euler(P, x, t.surfaces, WindInput<double>{}, dt);
    return x;
  };
  const auto ref = run(0.125e-3, true);
  // RK4 reaches the double-precision floor (~1e-11 on ~1000 m positions) below 4 ms,
  // so its ladder is 32/16/8/4 ms (DECISIONS.md).
  double prev = state_maxdiff(run(32e-3, true), ref);
  for (double dt : {16e-3, 8e-3, 4e-3}) {
    const double e = state_maxdiff(run(dt, true), ref);
    INFO("RK4 dt=" << dt << " ratio=" << prev / e);
    REQUIRE(prev / e > 12.0);
    REQUIRE(prev / e < 20.0);
    prev = e;
  }
  prev = state_maxdiff(run(16e-3, false), ref);
  for (double dt : {8e-3, 4e-3, 2e-3, 1e-3}) {
    const double e = state_maxdiff(run(dt, false), ref);
    INFO("Euler dt=" << dt << " ratio=" << prev / e);
    REQUIRE(prev / e > 1.8);
    REQUIRE(prev / e < 2.3);
    prev = e;
  }
}

TEST_CASE("Open-loop modes are stable or slow (time domain)", "[plant][modes]") {
  const auto& t = trim0();
  const PlantParams P;
  const WindInput<double> calm{};
  SECTION("short period: +2 deg alpha perturbation, pitch rate below 10% of peak by 2.5-3 s") {
    auto x = t.state;
    const double V = norm(x.vb), a = t.alpha + 2 * kDeg;
    x.vb = vec3<double>(V * std::cos(a), 0.0, V * std::sin(a));
    double peak = 0, late = 0;
    simulate(P, x, t.surfaces, calm, 3000, [&](int k, const PlantState<double>& s) {
      if (k < 500) peak = std::fmax(peak, std::fabs(s.om[1]));
      if (k > 2500) late = std::fmax(late, std::fabs(s.om[1]));
    });
    REQUIRE(late < 0.1 * peak);
  }
  SECTION("roll subsidence: +5 deg/s roll rate below 10% within 2 s") {
    auto x = t.state;
    x.om[0] = 5 * kDeg;
    const auto end = simulate(P, x, t.surfaces, calm, 2000, [](int, const auto&) {});
    REQUIRE(std::fabs(end.om[0]) < 0.1 * 5 * kDeg);
  }
  SECTION("Dutch roll: +3 deg sideslip, yaw-rate envelope decays") {
    auto x = t.state;
    x.vb[1] = norm(x.vb) * std::sin(3 * kDeg);
    double first = 0, last = 0;
    simulate(P, x, t.surfaces, calm, 20000, [&](int k, const PlantState<double>& s) {
      if (k < 3000) first = std::fmax(first, std::fabs(s.om[2]));
      if (k > 17000) last = std::fmax(last, std::fabs(s.om[2]));
    });
    REQUIRE(last < 0.05 * first);
  }
  SECTION("phugoid: +2 m/s speed perturbation does not double in amplitude over 40 s") {
    auto x = t.state;
    x.vb[0] += 2.0;
    const double h0 = -x.p[2];
    double a1 = 0, a2 = 0;
    simulate(P, x, t.surfaces, calm, 80000, [&](int k, const PlantState<double>& s) {
      const double d = std::fabs(-s.p[2] - h0);
      if (k < 40000) a1 = std::fmax(a1, d);
      else a2 = std::fmax(a2, d);
    });
    REQUIRE(a2 < 2.0 * a1);
  }
}

TEST_CASE("60 s open-loop run from trim stays finite and level", "[plant]") {
  const auto& t = trim0();
  bool finite = true;
  const auto x = simulate(PlantParams{}, t.state, t.surfaces, WindInput<double>{}, 60000,
                          [&](int, const PlantState<double>& s) {
                            finite = finite && std::isfinite(s.p[2]) && std::isfinite(s.om[1]);
                          });
  REQUIRE(finite);
  REQUIRE(std::fabs(-x.p[2] - 1000.0) < 1.0);
  REQUIRE(std::fabs(norm(x.vb) - 55.0) < 0.1);
}

TEST_CASE("Stall: a large +alpha raises alpha past alpha_s and CL drops beyond it", "[plant][stall]") {
  const AeroCoeffs c;
  REQUIRE(lift_coeff(c, c.alpha_s + 0.1, 0.0, 0.0) < lift_coeff(c, c.alpha_s, 0.0, 0.0));
  REQUIRE(lift_coeff(c, -c.alpha_s - 0.1, 0.0, 0.0) > lift_coeff(c, -c.alpha_s, 0.0, 0.0));
  REQUIRE(lift_coeff(c, 1.5, 0.0, 0.0) >= c.CL_floor);
  // Closed-form drive: nose-up elevator (negative de) from trim pushes alpha through alpha_s.
  const auto& t = trim0();
  auto u = t.surfaces;
  u.de = -0.45;
  u.dt = 0.0;
  bool stalled = false;
  const PlantParams P;
  simulate(P, t.state, u, WindInput<double>{}, 15000, [&](int, const PlantState<double>& s) {
    AeroAux<double> a;
    plant_eval(P, s, u, WindInput<double>{}, &a);
    stalled = stalled || a.alpha > c.alpha_s;
  });
  REQUIRE(stalled);
}
