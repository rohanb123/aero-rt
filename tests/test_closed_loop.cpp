#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "sim_fixture.hpp"

using namespace aero;
using aero::test::Run;

TEST_CASE("Nominal 60 s closed loop tracks altitude, heading and speed commands", "[closed_loop]") {
  for (std::uint64_t i = 0; i < 4; ++i) {
    Run r(2026, i, kNominal);
    r.start();
    r.run(0, 60000);
    const auto res = metrics_result(r.core.metrics(), 0);
    INFO("scenario " << i << " max |e_h| " << res.max_abs_e_h);
    REQUIRE(res.fail_bits == 0);
    REQUIRE(res.max_abs_e_h < 10.0);
    REQUIRE(res.rms_pos_err < 2.0);
  }
}

TEST_CASE("Same seed gives bit-identical results; different seed differs", "[closed_loop][determinism]") {
  auto result = [](std::uint64_t idx) {
    Run r(99, idx, kMultiFault);
    r.start();
    r.run(0, 20000);
    return metrics_result(r.core.metrics(), 0);
  };
  const auto a = result(5), b = result(5), c = result(6);
  REQUIRE(aero::test::bit_identical(a, b));
  REQUIRE_FALSE(aero::test::bit_identical(a, c));
}

template <int W>
static void check_lanes(int cohort) {
  SimParams p;
  ScenarioConfig sc;
  SimCore<Pack<W>> lanes;
  lanes.setup(p, aero::test::default_trim(), sc);
  ScenarioParams sp[W];
  for (int i = 0; i < W; ++i) {
    sp[i] = make_scenario(8080, static_cast<std::uint64_t>(i), sc, 60.0, cohort);
    lanes.set_lane(i, sp[i]);
  }
  lanes.start();
  for (long k = 0; k < 30000; ++k) lanes.tick(k);
  for (int i = 0; i < W; ++i) {
    SimCore<double> s;
    s.setup(p, aero::test::default_trim(), sc);
    s.set_lane(0, sp[i]);
    s.start();
    for (long k = 0; k < 30000; ++k) s.tick(k);
    const auto a = metrics_result(s.metrics(), 0), b = metrics_result(lanes.metrics(), i);
    INFO("lane " << i);
    REQUIRE(aero::test::bit_identical(a, b));
    REQUIRE(s.ekf().P(4, 7) == lane(lanes.ekf().P(4, 7), i));
  }
}

TEST_CASE("Lane engine W = 1, 4, 8 is bit-identical to the scalar engine per scenario", "[closed_loop][lanes]") {
  check_lanes<1>(kMultiFault);
  check_lanes<4>(kMultiFault);
  check_lanes<8>(-1);  // drawn cohorts, mixed faults across lanes
}
