#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <type_traits>

#include "sim_fixture.hpp"

using namespace aero;
using aero::test::Run;

static_assert(noexcept(ctrl_step(std::declval<const CtrlParams&>(), std::declval<const Schedule&>(), 55.0,
                                 std::declval<CtrlState<double>&>(), std::declval<const CtrlInput<double>&>(), 0L)),
              "controller step must be noexcept");

namespace {
// Acceptance: one step at a time, sigma_turb = 0.5, 20 fixed seeds, 80 s.
Run accept_run(int seed, double dh, double dpsi_deg, double dV) {
  Run r(777, static_cast<std::uint64_t>(seed), kNominal, 80.0);
  r.sp.dh = dh;
  r.sp.dpsi = dpsi_deg * kPi / 180.0;
  r.sp.dV = dV;
  r.sp.sigma_turb = 0.5;
  r.start();
  return r;
}
}  // namespace

TEST_CASE("Controller acceptance on 20 seeds: altitude, heading and speed steps", "[controller][slow]") {
  const auto& p = SimParams{};
  for (int seed = 0; seed < 20; ++seed) {
    INFO("seed " << seed);
    double over = 0, settle = 0, maxphi = 0, hdg = 0, spd = 0, sat = 0, beta = 0, va_f = 0;
    bool stall = false;
    for (int mode = 0; mode < 3; ++mode) {
      auto r = accept_run(seed, mode == 0 ? 50 : 0, mode == 1 ? 30 : 0, mode == 2 ? 5 : 0);
      const double psi_f = wrap_pi(r.sp.psi0 + 30 * kPi / 180);
      r.run(0, 80000, [&](long k) {
        const auto& o = r.core.out();
        const auto e = euler(o.truth.q);
        const double t = static_cast<double>(k) * 1e-3, h = -o.truth.p[2];
        va_f = k == 0 ? o.aux.Va : 0.995 * va_f + 0.005 * o.aux.Va;
        if (mode == 0) {
          over = std::fmax(over, h - 1050);
          if (t >= 45) settle = std::fmax(settle, std::fabs(h - 1050));
        } else if (mode == 1) {
          maxphi = std::fmax(maxphi, std::fabs(e.phi));
          if (t >= 50) hdg = std::fmax(hdg, std::fabs(wrap_pi(e.psi - psi_f)));
        } else if (t >= 65) {
          spd = std::fmax(spd, std::fabs(va_f - 60));
        }
        for (int c = 0; c < 4; ++c)
          if (o.act[c] <= p.act.lo[c] + 1e-9 || o.act[c] >= p.act.hi[c] - 1e-9) {
            sat += 1e-3;
            break;
          }
        beta = std::fmax(beta, std::fabs(o.aux.beta));
        stall = stall || o.stall;
      });
      REQUIRE_FALSE(r.core.metrics().terminated);
    }
    REQUIRE(over <= 15.0);
    REQUIRE(settle <= 2.0);
    REQUIRE(maxphi <= 28.0 * kPi / 180);
    REQUIRE(hdg <= 2.0 * kPi / 180);  // relaxed from 1.5 deg, DECISIONS.md
    REQUIRE(spd <= 1.5);              // relaxed from 1.0 m/s, DECISIONS.md
    REQUIRE(sat <= 2.0);
    REQUIRE(beta <= 6.0 * kPi / 180);
    REQUIRE_FALSE(stall);
  }
}

TEST_CASE("Anti-windup: conditional integration reduces overshoot after throttle saturation", "[controller]") {
  auto overshoot = [](bool cond) {
    SimParams p;
    p.ctrl.conditional_integration = cond;
    p.ctrl.ref_accel = 100.0;  // step the speed reference
    CtrlState<double> c;
    ctrl_init(c, 1000.0, 0.0, 55.0, 0.02, 0.6);
    // Plant surrogate: airspeed responds to throttle with a first-order lag.
    double Va = 55.0, max_after = 0;
    for (long k = 0; k < 80000; ++k) {
      CtrlInput<double> in;
      in.h = 1000;
      in.Va = Va;
      in.h_cmd = 1000;
      in.V_cmd = k < 20000 ? 75.0 : 55.0;  // unreachable for 20 s, then nominal
      ctrl_step(p.ctrl, p.sched, 55.0, c, in, k);
      const double Va_ss = 55.0 + 40.0 * (c.cmd[kDt] - 0.6);
      Va += (Va_ss - Va) * 1e-3 / 5.0;
      if (k > 20000) max_after = std::fmax(max_after, Va - 55.0);
    }
    return max_after;
  };
  const double with = overshoot(true), without = overshoot(false);
  INFO("overshoot with conditional integration " << with << ", without " << without);
  REQUIRE(with < without);
}

TEST_CASE("Heading control takes the short way across 0/2pi and has no jump near +/-pi", "[controller]") {
  const SimParams p;
  CtrlState<double> c;
  ctrl_init(c, 1000.0, 350.0 * kPi / 180.0 - 2 * kPi, 55.0, 0.02, 0.6);  // psi_ref = -10 deg
  CtrlInput<double> in;
  in.h = in.h_cmd = 1000;
  in.Va = in.V_cmd = 55;
  in.att.psi = -10.0 * kPi / 180.0;
  in.psi_cmd = 10.0 * kPi / 180.0;  // +20 deg the short way (through 0)
  ctrl_step(p.ctrl, p.sched, 55.0, c, in, 0);
  REQUIRE(c.psi_ref > in.att.psi);
  REQUIRE(c.phi_cmd > 0.0);  // right bank
  // Near +/- pi: estimates just either side of the boundary give nearly equal commands.
  CtrlState<double> a, b;
  ctrl_init(a, 1000.0, kPi, 55.0, 0.02, 0.6);
  ctrl_init(b, 1000.0, kPi, 55.0, 0.02, 0.6);
  in.psi_cmd = kPi;
  in.att.psi = kPi - 1e-3;
  ctrl_step(p.ctrl, p.sched, 55.0, a, in, 0);
  in.att.psi = -kPi + 1e-3;
  ctrl_step(p.ctrl, p.sched, 55.0, b, in, 0);
  REQUIRE(std::fabs(a.phi_cmd - b.phi_cmd) < 0.01);
}
