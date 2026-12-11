#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "aero/sim/actuators.hpp"

using namespace aero;

TEST_CASE("Actuators obey position and rate limits exactly under random commands", "[actuators]") {
  ActuatorParams p;
  p.init();
  const auto m = ActuatorMods<double>::nominal(p);
  std::mt19937_64 rng(9);
  std::uniform_real_distribution<double> u(-2, 2);
  ActuatorState<double> s{};
  for (int k = 0; k < 200000; ++k) {
    double cmd[4];
    for (double& c : cmd) c = (k % 300 < 150) ? u(rng) : 0.3;
    const auto n = actuator_step(p, s, cmd, m);
    for (int i = 0; i < 4; ++i) {
      REQUIRE(n.x[i] >= p.lo[i]);
      REQUIRE(n.x[i] <= p.hi[i]);
      if (i < 3) REQUIRE(std::fabs(n.x[i] - s.x[i]) <= p.rate[i] * p.dt * (1 + 1e-15));
    }
    s = n;
  }
}

TEST_CASE("Actuator lag converges to the command with time constant tau", "[actuators]") {
  ActuatorParams p;
  p.init();
  const auto m = ActuatorMods<double>::nominal(p);
  ActuatorState<double> s{};
  double cmd[4] = {0.01, 0.01, 0.01, 0.5};
  for (int k = 0; k < 300; ++k) s = actuator_step(p, s, cmd, m);  // 0.3 s = one throttle tau
  REQUIRE(std::fabs(s.x[3] - 0.5 * (1 - std::exp(-1.0))) < 1e-9);
  REQUIRE(std::fabs(s.x[0] - 0.01) < 1e-4);  // surfaces: 6 tau, small step under the rate limit
}

TEST_CASE("Stuck actuator freezes, and reduced limits and gain apply", "[actuators]") {
  ActuatorParams p;
  p.init();
  auto m = ActuatorMods<double>::nominal(p);
  ActuatorState<double> s{};
  s.x[0] = 0.1;
  m.stuck[0] = true;
  m.hi_eff[1] = 0.05;
  m.gain[2] = 0.5;
  double cmd[4] = {-0.4, 0.3, 0.2, 1.0};
  for (int k = 0; k < 2000; ++k) s = actuator_step(p, s, cmd, m);
  REQUIRE(s.x[0] == 0.1);
  REQUIRE(s.x[1] <= 0.05);
  REQUIRE(s.x[1] > 0.05 - 1e-12);
  REQUIRE(std::fabs(actuator_applied(s, m, 2) - 0.1) < 1e-12);
}
