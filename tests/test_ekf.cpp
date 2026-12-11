#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <initializer_list>
#include <random>
#include <thread>
#include <vector>

#include "aero/sim/ekf.hpp"
#include "sim_fixture.hpp"

using namespace aero;
using aero::test::Run;

namespace {

// Error-state derivative from the true continuous dynamics, evaluated at
// x_true = x_hat (+) dx (only the components that A couples).
Vec<double, kNx> error_rate(const EkfState<double>& e, const Vec3<double>& a_m, const Vec3<double>& w_m,
                            const Vec<double, kNx>& dx) {
  const Vec3<double> dth = vec3<double>(dx[DTH], dx[DTH + 1], dx[DTH + 2]);
  const Quat<double> E = qexp(dth);
  const Vec3<double> ba_t = vec3<double>(e.ba[0] + dx[DBA], e.ba[1] + dx[DBA + 1], e.ba[2] + dx[DBA + 2]);
  const Vec3<double> bg_t = vec3<double>(e.bg[0] + dx[DBG], e.bg[1] + dx[DBG + 1], e.bg[2] + dx[DBG + 2]);
  const Vec3<double> vdot_t = dcm(e.q * E) * (a_m - ba_t);
  const Vec3<double> vdot = dcm(e.q) * (a_m - e.ba);
  const Vec3<double> wt = w_m - bg_t, w = w_m - e.bg;
  // q_t = q (x) E  =>  dE/dt = 0.5 (E (x) w_t - w (x) E); dtheta' = 2 vec(dE/dt) to first order.
  const Quat<double> a = E * Quat<double>{0, wt[0], wt[1], wt[2]};
  const Quat<double> b = Quat<double>{0, w[0], w[1], w[2]} * E;
  Vec<double, kNx> r{};
  for (int i = 0; i < 3; ++i) {
    r[DP + i] = dx[DV + i];
    r[DV + i] = vdot_t[i] - vdot[i];
  }
  r[DTH] = a.x - b.x;
  r[DTH + 1] = a.y - b.y;
  r[DTH + 2] = a.z - b.z;
  return r;
}

EkfState<double> random_state(std::mt19937_64& g, double max_theta) {
  std::uniform_real_distribution<double> u(-1, 1);
  EkfState<double> e;
  e.q = quat_from_euler<double>(0.8 * u(g), max_theta * u(g), 3.0 * u(g));
  e.v = vec3<double>(50 + 5 * u(g), 10 * u(g), 2 * u(g));
  e.p = vec3<double>(100 * u(g), 100 * u(g), -1000);
  e.bg = vec3<double>(0.01 * u(g), 0.01 * u(g), 0.01 * u(g));
  e.ba = vec3<double>(0.1 * u(g), 0.1 * u(g), 0.1 * u(g));
  e.wn = 5 * u(g);
  e.we = 5 * u(g);
  return e;
}

}  // namespace

TEST_CASE("Error-state A matches central finite differences of the true dynamics", "[ekf][jacobian]") {
  std::mt19937_64 g(21);
  std::uniform_real_distribution<double> u(-1, 1);
  for (int rep = 0; rep < 20; ++rep) {
    const auto e = random_state(g, 60.0 * kPi / 180.0);
    const auto a_m = vec3<double>(2 * u(g), 2 * u(g), -9.8 + u(g));
    const auto w_m = vec3<double>(0.3 * u(g), 0.3 * u(g), 0.3 * u(g));
    const auto A = ekf_A_continuous(dcm(e.q), a_m - e.ba, w_m - e.bg);
    const double eps = 1e-6;
    for (int j = 0; j < kNx; ++j) {
      Vec<double, kNx> dp{}, dm{};
      dp[j] = eps;
      dm[j] = -eps;
      const auto rp = error_rate(e, a_m, w_m, dp), rm = error_rate(e, a_m, w_m, dm);
      for (int i = 0; i < kNx; ++i) {
        const double fd = (rp[i] - rm[i]) / (2 * eps);
        INFO("A(" << i << "," << j << ") analytic " << A(i, j) << " fd " << fd);
        REQUIRE(std::fabs(fd - A(i, j)) <= 1e-5 * std::fmax(1.0, std::fabs(A(i, j))));
      }
    }
  }
}

TEST_CASE("Measurement Jacobians H match central finite differences", "[ekf][jacobian]") {
  std::mt19937_64 g(22);
  // Measurement models as functions of the true state x_hat (+) dx.
  auto inject = [](EkfState<double> e, const Vec<double, kNx>& dx) {
    for (int i = 0; i < 3; ++i) {
      e.p[i] += dx[DP + i];
      e.v[i] += dx[DV + i];
    }
    e.q = e.q * qexp(vec3<double>(dx[DTH], dx[DTH + 1], dx[DTH + 2]));
    e.wn += dx[DW];
    e.we += dx[DW + 1];
    return e;
  };
  auto h_air = [](const EkfState<double>& e) { return norm(vec3<double>(e.v[0] - e.wn, e.v[1] - e.we, e.v[2])); };
  auto h_cmp = [](const EkfState<double>& e) { return euler(e.q).psi; };
  auto h_baro = [](const EkfState<double>& e) { return -e.p[2]; };
  for (int rep = 0; rep < 20; ++rep) {
    const auto e = random_state(g, 60.0 * kPi / 180.0);
    const auto eu = euler(e.q);
    const auto vr = vec3<double>(e.v[0] - e.wn, e.v[1] - e.we, e.v[2]);
    const double nr = norm(vr);
    double Hair[kNx]{}, Hcmp[kNx]{}, Hbaro[kNx]{};
    for (int i = 0; i < 3; ++i) Hair[DV + i] = vr[i] / nr;
    Hair[DW] = -vr[0] / nr;
    Hair[DW + 1] = -vr[1] / nr;
    Hcmp[DTH + 1] = std::sin(eu.phi) / std::cos(eu.theta);
    Hcmp[DTH + 2] = std::cos(eu.phi) / std::cos(eu.theta);
    Hbaro[DP + 2] = -1.0;
    const double eps = 1e-6;
    for (int j = 0; j < kNx; ++j) {
      Vec<double, kNx> dp{}, dm{};
      dp[j] = eps;
      dm[j] = -eps;
      const auto ep = inject(e, dp), em = inject(e, dm);
      const double fa = (h_air(ep) - h_air(em)) / (2 * eps);
      const double fc = wrap_pi(h_cmp(ep) - h_cmp(em)) / (2 * eps);
      const double fb = (h_baro(ep) - h_baro(em)) / (2 * eps);
      INFO("column " << j);
      REQUIRE(std::fabs(fa - Hair[j]) <= 1e-5 * std::fmax(1.0, std::fabs(Hair[j])));
      REQUIRE(std::fabs(fc - Hcmp[j]) <= 1e-5 * std::fmax(1.0, std::fabs(Hcmp[j])));
      REQUIRE(std::fabs(fb - Hbaro[j]) <= 1e-5);
    }
  }
}

TEST_CASE("Dead reckoning with a perfect IMU stays within 0.5 m over 10 s", "[ekf]") {
  const SimParams p;
  const auto& t = aero::test::default_trim();
  auto x = t.state;
  x.om = vec3<double>(0.05, 0.02, 0.03);  // gentle maneuver
  EkfState<double> e;
  e.p = x.p;
  e.v = dcm(x.q) * x.vb;
  e.q = x.q;
  for (long k = 0; k < 10000; ++k) {
    AeroAux<double> aux;
    const auto k1 = plant_eval(p.plant, x, t.surfaces, WindInput<double>{}, &aux);
    ekf_propagate(p.sens, p.ekf, e, aux.f_b, x.om, 1e-3);
    x = plant_rk4(p.plant, x, t.surfaces, WindInput<double>{}, k1, 1e-3);
  }
  REQUIRE(norm(e.p - x.p) < 0.5);
}

TEST_CASE("A scalar baro update matches the closed-form Kalman result", "[ekf]") {
  const SimParams p;
  EkfState<double> e;
  e.p = vec3<double>(0, 0, -1000);
  for (int i = 0; i < kNx; ++i) e.P(i, i) = 1.0;
  e.P(DP + 2, DP + 2) = 4.0;
  for (int s = 0; s < kNumSensors; ++s) e.rej_start[s] = -1;
  SensorSample<double> z;
  z.baro = 1003.0;
  z.baro_valid = true;
  ekf_update_all(p.sens, p.ekf, e, z, UpdateCtx{10, 1e-3}, false, true, false, false);
  const double R = p.sens.sigma_h * p.sens.sigma_h, P0 = 4.0, y = 3.0;
  const double K = P0 / (P0 + R);
  REQUIRE(std::fabs(-e.p[2] - (1000.0 + K * y)) < 1e-12);
  REQUIRE(std::fabs(e.P(DP + 2, DP + 2) - P0 * R / (P0 + R)) < 1e-12);
  REQUIRE(std::fabs(e.nis[kSensBaro] - y * y / (P0 + R)) < 1e-12);
  REQUIRE(e.P(0, 0) == 1.0);
}

TEST_CASE("Gating rejects a 100 m GPS spike and a 50 m baro spike; gate off does not", "[ekf][gating]") {
  auto make = [](bool gate, std::int32_t gps_tick) {
    Run r(11, 0);
    r.p.ekf.gating = gate;
    r.sp.fault_mask = (1u << kGpsSpike) | (1u << kBaroSpike);
    r.sp.t_start[kGpsSpike] = r.sp.t_start[kBaroSpike] = 0;
    r.sp.t_end[kGpsSpike] = r.sp.t_end[kBaroSpike] = kForever;
    r.sp.gps_spike_tick[0] = gps_tick;
    r.sp.gps_spike_dir[0] = 0.0f;
    r.sp.gps_spike_dpos[0] = 100.0f;
    r.sp.gps_spike_dvel[0] = 0.0f;
    r.sp.baro_spike_tick[0] = 40000;
    r.sp.baro_spike_mag[0] = 50.0f;
    r.start();
    return r;
  };
  {
    auto r = make(true, 30050);
    r.run(0, 30050);
    const double before = r.core.ekf().p[0];
    r.run(30050, 30051);
    REQUIRE(r.core.out().gated[kSensGpsPos]);
    REQUIRE(r.core.out().nis[kSensGpsPos] > 16.266);
    REQUIRE(std::fabs(r.core.ekf().p[0] - before) < 1.0);
    r.run(30051, 31051);
    REQUIRE(aero::test::pos_err(r.core) < 5.0);
    r.run(31051, 40000);
    r.run(40000, 40001);
    REQUIRE(r.core.out().gated[kSensBaro]);
    REQUIRE(r.core.out().nis[kSensBaro] > 10.828);
  }
  // Negative control on the first GPS sample (tick 50), while the position prior is
  // still wide (sigma 3 m): the gate rejects the spike; with the gate off it moves the
  // estimate by more than 20 m. Later in the run P is tight (sigma ~0.1 m), so an
  // ungated spike moves the estimate under 1 m (DECISIONS.md).
  for (bool gate : {true, false}) {
    auto r = make(gate, 50);
    r.run(0, 50);
    const double before = r.core.ekf().p[0];
    r.run(50, 51);
    REQUIRE(r.core.out().gated[kSensGpsPos] == gate);
    if (gate)
      REQUIRE(std::fabs(r.core.ekf().p[0] - before) < 1.0);
    else
      REQUIRE(std::fabs(r.core.ekf().p[0] - before) > 20.0);
  }
}

TEST_CASE("Joseph-form covariance stays symmetric positive definite over 1e6 ticks", "[ekf][slow]") {
  Run r(3, 0, kNominal, 1000.0);
  r.start();
  bool ok_all = true;
  r.run(0, 1'000'000, [&](long k) {
    if (k % 1000) return;
    const auto& P = r.core.ekf().P;
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < i; ++j) ok_all = ok_all && P(i, j) == P(j, i);
    bool ok;
    chol_solve(P, Vec<double, kNx>{}, ok);
    ok_all = ok_all && ok;
  });
  REQUIRE(ok_all);
  REQUIRE_FALSE(r.core.metrics().terminated);
}

TEST_CASE("Dropout recovery: GPS out for 15 s, then back under 5 m within 5 s", "[ekf]") {
  // Horizontal position covariance must grow monotonically while GPS is out.
  Run r(12, 0);
  r.sp.fault_mask = 1u << kGpsDropout;
  r.sp.t_start[kGpsDropout] = 20000;
  r.sp.t_end[kGpsDropout] = 35000;
  r.start();
  r.run(0, 20000);
  double prev_tr = 0, max_err = 0;
  bool monotone = true;
  r.run(20000, 35000, [&](long k) {
    const auto& P = r.core.ekf().P;
    const double tr = P(0, 0) + P(1, 1);  // horizontal: baro still constrains down
    if (k > 20000 && tr < prev_tr) monotone = false;
    prev_tr = tr;
    max_err = std::fmax(max_err, aero::test::pos_err(r.core));
  });
  REQUIRE(monotone);
  INFO("max position error during dropout " << max_err);
  REQUIRE(max_err < 30.0);  // (measure) see DECISIONS.md
  r.run(35000, 40000);
  REQUIRE(aero::test::pos_err(r.core) < 5.0);
}

TEST_CASE("Gyro bias is observable on the roll and pitch axes within 60 s", "[ekf]") {
  for (int axis = 0; axis < 2; ++axis) {
    Run r(13, static_cast<std::uint64_t>(axis));
    r.sp.fault_mask = 1u << kImuBias;
    r.sp.t_start[kImuBias] = 0;
    r.sp.t_end[kImuBias] = kForever;
    r.sp.imu_gyro_axis = axis;
    r.sp.imu_gyro_bias = 0.006;
    r.sp.imu_accel_bias = 0.0;
    r.start();
    r.run(0, 60000);
    const double truth = r.core.sensor_state().bg[axis] + 0.006;
    INFO("axis " << axis << " truth " << truth << " est " << r.core.ekf().bg[axis]);
    REQUIRE(std::fabs(r.core.ekf().bg[axis] - truth) < 0.3 * std::fabs(truth));
  }
}

TEST_CASE("Structured and dense propagation agree (normalized metric) and stay PSD", "[ekf]") {
  SimParams pd, ps;
  ps.ekf.prop = EkfProp::Structured;
  EkfState<double> a, b;
  a.q = b.q = quat_from_euler<double>(0.1, 0.05, 1.0);
  for (int i = 0; i < kNx; ++i) a.P(i, i) = b.P(i, i) = 0.1 * (i + 1);
  std::mt19937_64 g(5);
  std::normal_distribution<double> n(0, 1);
  for (int k = 0; k < 100000; ++k) {
    const auto am = vec3<double>(0.5 * n(g), 0.3 * n(g), -9.8 + 0.5 * n(g));
    const auto wm = vec3<double>(0.05 * n(g), 0.05 * n(g), 0.05 * n(g));
    ekf_propagate(pd.sens, pd.ekf, a, am, wm, 1e-3);
    ekf_propagate(ps.sens, ps.ekf, b, am, wm, 1e-3);
  }
  double worst = 0;
  for (int i = 0; i < kNx; ++i)
    for (int j = 0; j < kNx; ++j)
      worst = std::fmax(worst, std::fabs(a.P(i, j) - b.P(i, j)) / std::sqrt(a.P(i, i) * a.P(j, j)));
  INFO("max normalized difference " << worst);
  REQUIRE(worst < 1e-12);
  bool oka, okb;
  chol_solve(a.P, Vec<double, kNx>{}, oka);
  chol_solve(b.P, Vec<double, kNx>{}, okb);
  REQUIRE(oka);
  REQUIRE(okb);
}

TEST_CASE("Lockout recovery accepts a persistent baro bias after the timeout", "[ekf][recovery]") {
  auto run = [](bool recover) {
    Run r(14, 0);
    r.p.ekf.recover = recover;
    r.sp.fault_mask = 1u << kBaroBias;
    r.sp.t_start[kBaroBias] = 10000;
    r.sp.t_end[kBaroBias] = kForever;
    r.sp.baro_bias = 20.0;
    r.start();
    int accepted_after = 0;
    r.run(0, 30000, [&](long k) {
      if (k > 16000 && r.core.out().nis[kSensBaro] >= 0 && !r.core.out().gated[kSensBaro]) ++accepted_after;
    });
    return std::pair<int, bool>(accepted_after, r.core.metrics().lockout[kSensBaro]);
  };
  const auto off = run(false);
  REQUIRE(off.first == 0);
  REQUIRE(off.second);
  const auto on = run(true);
  REQUIRE(on.first > 0);
}

TEST_CASE("EKF consistency on 300 nominal scenarios: NEES, NIS, false-reject rate", "[ekf][slow]") {
  const int n = 300, nthreads = 4;
  std::vector<ScenarioResult> res(n);
  std::vector<std::thread> pool;
  for (int t = 0; t < nthreads; ++t)
    pool.emplace_back([&, t] {
      for (int i = t; i < n; i += nthreads) {
        Run r(4242, static_cast<std::uint64_t>(i), kNominal);
        r.start();
        r.run(0, 60000);
        res[i] = metrics_result(r.core.metrics(), 0);
      }
    });
  for (auto& th : pool) th.join();
  double nees = 0, nis[kNumSensors]{}, rej[kNumSensors]{}, cnt[kNumSensors]{};
  for (const auto& r : res) {
    REQUIRE(r.fail_bits == 0);
    nees += r.mean_nees;
    for (int s = 0; s < kNumSensors; ++s) {
      nis[s] += r.nis_sum[s] / r.nis_count[s];
      rej[s] += r.gate_reject[s];
      cnt[s] += r.nis_count[s];
    }
  }
  nees /= n;
  INFO("mean NEES " << nees);
  REQUIRE(std::fabs(nees - 9.0) < 0.35 * 9.0);
  const int dim[kNumSensors] = {3, 3, 1, 1, 1};
  for (int s = 0; s < kNumSensors; ++s) {
    const double m = nis[s] / n / dim[s];
    INFO("sensor " << s << " mean NIS/dim " << m << " reject rate " << rej[s] / cnt[s]);
    REQUIRE(m > 0.7);
    REQUIRE(m < 1.4);
    REQUIRE(rej[s] / cnt[s] < 0.003);
  }
}
