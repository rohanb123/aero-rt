#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <vector>

#include "aero/sim/sensors.hpp"
#include "aero/sim/trim.hpp"

using namespace aero;

namespace {

struct Rig {
  SimParams p{};
  PlantState<double> x{};
  AeroAux<double> aux{};
  FaultSet<double> f{};  // no faults: every window is empty
  Rig() {
    const auto t = trim_level(p.plant, p.V0, p.h0, 0.3);
    x = t.state;
    plant_eval(p.plant, x, t.surfaces, WindInput<double>{}, &aux);
  }
  FaultSet<double> with(const ScenarioParams& sp) const {
    FaultSet<double> g;
    g.set_lane(0, sp);
    return g;
  }
};

ScenarioParams fault_at(int bit, std::int32_t start, std::int32_t end) {
  ScenarioParams sp;
  sp.fault_mask = 1u << bit;
  sp.t_start[bit] = start;
  sp.t_end[bit] = end;
  return sp;
}

}  // namespace

TEST_CASE("Sensor noise means and standard deviations within 4 standard errors", "[sensors]") {
  Rig r;
  r.p.sens.sigma_ba = r.p.sens.sigma_bg = 0;  // freeze biases
  SensorState<double> st;  // zero biases
  NormalRng rng(make_stream(7, Stream::Sens));
  const int n = 200000;
  double sa = 0, sa2 = 0, sg = 0, sg2 = 0, sb = 0, sb2 = 0, sgp = 0, sgp2 = 0;
  int nb = 0, ngps = 0;
  for (long k = 0; k < n; ++k) {
    const auto z = sensors_sample(r.p.sens, r.p.sched, st, r.f, r.x, r.aux, k, rng);
    const double ea = z.accel[0] - r.aux.f_b[0], eg = z.gyro[1] - r.x.om[1];
    sa += ea, sa2 += ea * ea, sg += eg, sg2 += eg * eg;
    if (z.baro_valid) {
      const double eb = z.baro + r.x.p[2];
      sb += eb, sb2 += eb * eb, ++nb;
    }
    if (z.gps_valid) {
      const double ep = z.gps_pos[2] - r.x.p[2];
      sgp += ep, sgp2 += ep * ep, ++ngps;
    }
  }
  auto check = [](double s, double s2, int cnt, double sigma) {
    const double mean = s / cnt, var = s2 / cnt - mean * mean;
    REQUIRE(std::fabs(mean) < 4 * sigma / std::sqrt(cnt));
    REQUIRE(std::fabs(std::sqrt(var) / sigma - 1) < 4 * std::sqrt(0.5 / cnt));
  };
  check(sa, sa2, n, r.p.sens.sigma_a);
  check(sg, sg2, n, r.p.sens.sigma_g);
  check(sb, sb2, nb, r.p.sens.sigma_h);
  check(sgp, sgp2, ngps, r.p.sens.sigma_gps_d);
  REQUIRE(nb == n / 10);
  REQUIRE(ngps == n / 100);
}

TEST_CASE("IMU bias random walk variance at 100 s", "[sensors][slow]") {
  Rig r;
  const int nseeds = 700;
  double va = 0, vg = 0;
  for (int i = 0; i < nseeds; ++i) {
    SensorState<double> st;  // start from zero bias
    NormalRng rng(make_stream(scenario_seed(5, static_cast<std::uint64_t>(i)), Stream::Sens));
    for (long k = 0; k < 100000; ++k) sensors_sample(r.p.sens, r.p.sched, st, r.f, r.x, r.aux, k, rng);
    for (int a = 0; a < 3; ++a) {
      va += st.ba[a] * st.ba[a];
      vg += st.bg[a] * st.bg[a];
    }
  }
  const double n = 3.0 * nseeds;
  REQUIRE(std::fabs(va / n / (r.p.sens.sigma_ba * r.p.sens.sigma_ba * 100.0) - 1) < 0.10);
  REQUIRE(std::fabs(vg / n / (r.p.sens.sigma_bg * r.p.sens.sigma_bg * 100.0) - 1) < 0.10);
}

TEST_CASE("Compass wraps at the +/- pi boundary", "[sensors]") {
  Rig r;
  r.p.sens.sigma_psi = 0.0;
  const auto t = trim_level(r.p.plant, r.p.V0, r.p.h0, 3.14159);
  SensorState<double> st;
  NormalRng rng(make_stream(1, Stream::Sens));
  auto sp = fault_at(kCompassBias, 0, kForever);
  sp.compass_bias = 0.01;  // pushes 3.14159 past +pi
  const auto f = r.with(sp);
  const auto z = sensors_sample(r.p.sens, r.p.sched, st, f, t.state, r.aux, 10, rng);
  REQUIRE(z.compass_valid);
  REQUIRE(z.compass < -3.1);
  REQUIRE(z.compass > -kPi);
}

TEST_CASE("GPS dropout gives invalid, zeroed samples", "[sensors]") {
  Rig r;
  SensorState<double> st;
  NormalRng rng(make_stream(1, Stream::Sens));
  const auto f = r.with(fault_at(kGpsDropout, 0, 1000));
  const auto z = sensors_sample(r.p.sens, r.p.sched, st, f, r.x, r.aux, 50, rng);
  REQUIRE_FALSE(z.gps_valid);
  REQUIRE(z.gps_pos[0] == 0.0);
  REQUIRE(z.gps_vel[2] == 0.0);
  const auto z2 = sensors_sample(r.p.sens, r.p.sched, st, f, r.x, r.aux, 1050, rng);
  REQUIRE(z2.gps_valid);
}

TEST_CASE("A GPS spike affects exactly one sample", "[sensors]") {
  Rig r;
  r.p.sens.sigma_gps_ne = r.p.sens.sigma_gps_d = r.p.sens.sigma_gps_v = 0.0;
  auto sp = fault_at(kGpsSpike, 0, kForever);
  sp.gps_spike_tick[0] = 250;
  sp.gps_spike_dir[0] = 0.0f;
  sp.gps_spike_dpos[0] = 100.0f;
  sp.gps_spike_dvel[0] = 5.0f;
  const auto f = r.with(sp);
  SensorState<double> st;
  NormalRng rng(make_stream(1, Stream::Sens));
  int hits = 0;
  for (long k = 0; k < 1000; ++k) {
    const auto z = sensors_sample(r.p.sens, r.p.sched, st, f, r.x, r.aux, k, rng);
    if (z.gps_valid && std::fabs(z.gps_pos[0] - r.x.p[0]) > 50) {
      ++hits;
      REQUIRE(k == 250);
      REQUIRE(std::fabs(z.gps_pos[0] - r.x.p[0] - 100.0) < 1e-9);
    }
  }
  REQUIRE(hits == 1);
}

TEST_CASE("GPS latency delay line returns the right old sample", "[sensors]") {
  Rig r;
  r.p.sens.sigma_gps_ne = r.p.sens.sigma_gps_d = r.p.sens.sigma_gps_v = 0.0;
  auto sp = fault_at(kGpsLatency, 0, kForever);
  sp.gps_delay_samples = 2;
  const auto f = r.with(sp);
  SensorState<double> st;
  NormalRng rng(make_stream(1, Stream::Sens));
  auto x = r.x;
  std::vector<double> truth_n;
  for (long k = 0; k <= 650; ++k) {
    x.p[0] = 0.001 * static_cast<double>(k);  // moving truth
    const auto z = sensors_sample(r.p.sens, r.p.sched, st, f, x, r.aux, k, rng);
    if (k % 100 == 50) {
      truth_n.push_back(x.p[0]);
      if (truth_n.size() > 3) REQUIRE(z.gps_pos[0] == truth_n[truth_n.size() - 3]);  // two samples old
    }
  }
}

TEST_CASE("Faults never change the number of PRNG draws", "[sensors]") {
  Rig r;
  ScenarioParams all;
  for (int b = 0; b < kNumFaults; ++b) {
    all.fault_mask |= 1u << b;
    all.t_start[b] = 100;
    all.t_end[b] = 3000;
  }
  all.gps_delay_samples = 3;
  all.airspeed_stuck = 1;
  const auto f = r.with(all);
  SensorState<double> s1, s2;
  NormalRng a(make_stream(9, Stream::Sens)), b(make_stream(9, Stream::Sens));
  for (long k = 0; k < 5000; ++k) {
    sensors_sample(r.p.sens, r.p.sched, s1, r.f, r.x, r.aux, k, a);
    sensors_sample(r.p.sens, r.p.sched, s2, f, r.x, r.aux, k, b);
  }
  for (int i = 0; i < 4; ++i) REQUIRE(a.g.s[i] == b.g.s[i]);
  REQUIRE(a.has_cached == b.has_cached);
}

TEST_CASE("Airspeed stuck fault freezes the output at the value at fault start", "[sensors]") {
  Rig r;
  auto sp = fault_at(kAirspeedFault, 1000, kForever);
  sp.airspeed_stuck = 1;
  const auto f = r.with(sp);
  SensorState<double> st;
  NormalRng rng(make_stream(3, Stream::Sens));
  double held = -1;
  for (long k = 0; k < 3000; ++k) {
    const auto z = sensors_sample(r.p.sens, r.p.sched, st, f, r.x, r.aux, k, rng);
    if (!z.airspeed_valid || k < 1000) continue;
    if (held < 0) held = z.airspeed;
    REQUIRE(z.airspeed == held);
  }
}
