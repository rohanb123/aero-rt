#include <catch2/catch_test_macros.hpp>
#include <cmath>

#include "aero/sim/config_load.hpp"
#include "aero/sim/params.hpp"
#include "aero/sim/scenario.hpp"

using namespace aero;

TEST_CASE("Scenario i is a pure function of (master seed, index, config)", "[scenario]") {
  ScenarioConfig sc;
  const auto a = make_scenario(20261211, 42, sc, 60.0), b = make_scenario(20261211, 42, sc, 60.0);
  REQUIRE(a == b);
  const auto c = make_scenario(20261211, 43, sc, 60.0);
  REQUIRE(a.seed != c.seed);
}

TEST_CASE("Cohort frequencies follow the configured probabilities", "[scenario]") {
  ScenarioConfig sc;
  int count[kNumCohorts] = {};
  const int n = 20000;
  for (int i = 0; i < n; ++i) ++count[make_scenario(7, static_cast<std::uint64_t>(i), sc, 60.0).cohort];
  for (int c = 0; c < kNumCohorts; ++c) {
    const double p = sc.cohort_p[c], se = std::sqrt(p * (1 - p) / n);
    INFO(cohort_name(c) << " observed " << static_cast<double>(count[c]) / n);
    REQUIRE(std::fabs(static_cast<double>(count[c]) / n - p) < 4 * se);
  }
}

TEST_CASE("Fault parameters stay inside the catalog ranges", "[scenario]") {
  ScenarioConfig sc;
  for (int i = 0; i < 5000; ++i) {
    const auto s = make_scenario(3, static_cast<std::uint64_t>(i), sc, 60.0);
    for (int b = 0; b < kNumFaults; ++b) {
      if (!s.has(b)) continue;
      REQUIRE(s.t_start[b] >= 8000);
      REQUIRE(s.t_start[b] <= 45000);
      REQUIRE(s.t_end[b] > s.t_start[b]);
    }
    if (s.has(kBaroBias)) REQUIRE((std::fabs(s.baro_bias) >= 5 && std::fabs(s.baro_bias) <= 30));
    if (s.has(kCompassBias)) REQUIRE((std::fabs(s.compass_bias) >= 0.1 && std::fabs(s.compass_bias) <= 0.5));
    if (s.has(kGpsLatency)) REQUIRE((s.gps_delay_samples >= 1 && s.gps_delay_samples <= 3));
    if (s.cohort == kMultiFault) {
      const int nf = __builtin_popcount(s.fault_mask);
      REQUIRE((nf == 2 || nf == 3));
    }
    if (s.cohort == kNominal) REQUIRE(s.fault_mask == 0);
  }
}

TEST_CASE("Config parsing, unknown keys and canonical hash", "[config]") {
  const auto c = Config::from_string("# comment\n ctrl_Kh = 0.2 \nekf_gate=off\nbogus_key = 1\n");
  const auto p = load_sim_params(c);
  REQUIRE(p.ctrl.Kh == 0.2);
  REQUIRE_FALSE(p.ekf.gating);
  REQUIRE(c.unknown_keys().size() == 1);
  REQUIRE_THROWS(c.require_all_known());
  const auto c2 = Config::from_string("ekf_gate = off\nctrl_Kh = 0.2\n");
  load_sim_params(c2);
  REQUIRE(c.hash() == c2.hash());  // same effective values, different text order
  const auto c3 = Config::from_string("ctrl_Kh = 0.25\n");
  load_sim_params(c3);
  REQUIRE(c3.hash() != c2.hash());
  REQUIRE_THROWS(Config::from_string("ctrl_Kh = abc\n").num("ctrl_Kh", 0));
}

TEST_CASE("config/default.cfg contains only known keys and matches the built-in defaults", "[config]") {
  const auto c = Config::from_file(AERO_SOURCE_DIR "/config/default.cfg");
  const auto p = load_sim_params(c);
  load_scenario_config(c);
  REQUIRE(load_force_cohort(c) == -1);
  REQUIRE(c.unknown_keys().empty());
  const Config empty;
  load_sim_params(empty);
  load_scenario_config(empty);
  load_force_cohort(empty);
  REQUIRE(c.hash() == empty.hash());
  REQUIRE(p.ctrl.Kv_p == SimParams{}.ctrl.Kv_p);
}
