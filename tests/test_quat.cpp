#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "aero/core/fixed_math.hpp"
#include "aero/sim/plant.hpp"

using namespace aero;

static Quat<double> random_unit(std::mt19937_64& rng) {
  std::normal_distribution<double> n(0, 1);
  return normalize(Quat<double>{n(rng), n(rng), n(rng), n(rng)});
}

TEST_CASE("Quaternion product, conjugate, identity", "[quat]") {
  std::mt19937_64 rng(1);
  const auto a = random_unit(rng), b = random_unit(rng), c = random_unit(rng);
  const auto ab_c = (a * b) * c, a_bc = a * (b * c);
  REQUIRE(std::fabs(ab_c.w - a_bc.w) < 1e-15);
  REQUIRE(std::fabs(ab_c.z - a_bc.z) < 1e-15);
  const auto e = a * conj(a);
  REQUIRE(std::fabs(e.w - 1) < 1e-15);
  REQUIRE(std::fabs(e.x) < 1e-15);
  // R(a*b) = R(a) R(b)
  const auto Rab = dcm(a * b), RaRb = dcm(a) * dcm(b);
  for (int i = 0; i < 9; ++i) REQUIRE(std::fabs(Rab.a[i] - RaRb.a[i]) < 1e-14);
}

TEST_CASE("R(q) is orthogonal with determinant 1", "[quat]") {
  std::mt19937_64 rng(2);
  for (int rep = 0; rep < 1000; ++rep) {
    const auto R = dcm(random_unit(rng));
    const auto E = R * transpose(R);
    double mx = 0;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) mx = std::fmax(mx, std::fabs(E(i, j) - (i == j)));
    REQUIRE(mx < 1e-14);
    const double det = R(0, 0) * (R(1, 1) * R(2, 2) - R(1, 2) * R(2, 1)) -
                       R(0, 1) * (R(1, 0) * R(2, 2) - R(1, 2) * R(2, 0)) +
                       R(0, 2) * (R(1, 0) * R(2, 1) - R(1, 1) * R(2, 0));
    REQUIRE(std::fabs(det - 1) < 1e-14);
  }
}

TEST_CASE("R(q) rotates body x of a 90 deg yaw to NED east", "[quat]") {
  const auto q = quat_from_euler<double>(0.0, 0.0, kPi / 2);
  const auto v = rotate(q, vec3<double>(1, 0, 0));
  REQUIRE(std::fabs(v[0]) < 1e-15);
  REQUIRE(std::fabs(v[1] - 1) < 1e-15);
  const auto e = euler(quat_from_euler<double>(0.1, -0.2, 2.5));
  REQUIRE(std::fabs(e.phi - 0.1) < 1e-14);
  REQUIRE(std::fabs(e.theta + 0.2) < 1e-14);
  REQUIRE(std::fabs(e.psi - 2.5) < 1e-14);
}

TEST_CASE("Exp/Log round trip for small and large angles", "[quat]") {
  std::mt19937_64 rng(4);
  std::uniform_real_distribution<double> u(-1, 1);
  for (double mag : {1e-12, 1e-9, 1e-6, 1e-3, 0.5, 2.0, 3.0}) {
    for (int rep = 0; rep < 50; ++rep) {
      auto a = vec3<double>(u(rng), u(rng), u(rng));
      a = a * (mag / norm(a));
      const auto b = qlog(qexp(a));
      for (int i = 0; i < 3; ++i) REQUIRE(std::fabs(b[i] - a[i]) <= 1e-12 * std::fmax(mag, 1e-3));
      REQUIRE(std::fabs(qnorm(qexp(a)) - 1) < 1e-15);
    }
  }
}

TEST_CASE("Exp series branch is continuous at the switch point", "[quat]") {
  const double t = 1e-8;  // |a|^2 = 1e-16 is the switch
  const auto lo = qexp(vec3<double>(t * (1 - 1e-6), 0, 0));
  const auto hi = qexp(vec3<double>(t * (1 + 1e-6), 0, 0));
  // Across the switch the output must change by the derivative times the input step
  // (d x / d a = 0.5), with no jump.
  const double da = t * 2e-6;
  REQUIRE(std::fabs((hi.x - lo.x) - 0.5 * da) < 1e-22);
  REQUIRE(std::fabs(lo.w - hi.w) < 1e-15);
}

TEST_CASE("|q| stays 1 after 1e6 RK4 steps of a random-rate torque-free body", "[quat]") {
  PlantParams P;
  P.vacuum = true;
  PlantState<double> x;
  x.om = vec3<double>(0.7, -1.3, 0.4);
  for (int k = 0; k < 1'000'000; ++k) x = plant_rk4(P, x, Surfaces<double>{}, WindInput<double>{}, 1e-3);
  REQUIRE(std::fabs(qnorm(x.q) - 1) < 1e-12);
}
