// Shared helpers for closed-loop tests.
#pragma once

#include <bit>
#include <cstdint>
#include <functional>

#include "aero/sim/sim_core.hpp"

namespace aero::test {

inline const TrimResult& default_trim() {
  static const SimParams p{};
  static const TrimResult t = trim_level(p.plant, p.V0, p.h0);
  return t;
}

struct Run {
  SimParams p{};
  ScenarioConfig sc{};
  ScenarioParams sp{};
  SimCore<double> core{};

  explicit Run(std::uint64_t seed = 1, std::uint64_t index = 0, int cohort = kNominal, double horizon = 60.0) {
    p.act.init();
    sp = make_scenario(seed, index, sc, horizon, cohort);
  }
  void start() {
    core.setup(p, default_trim(), sc);
    core.set_lane(0, sp);
    core.start();
  }
  // Runs ticks [from, to); `f(k)` is called after each tick.
  void run(long from, long to, const std::function<void(long)>& f = {}) {
    for (long k = from; k < to; ++k) {
      core.tick(k);
      if (f) f(k);
    }
  }
};

// Bit-for-bit equality of two results, field by field (memcmp would also compare padding).
inline bool same_bits(double a, double b) noexcept {
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}
static_assert(sizeof(ScenarioResult) == 296, "ScenarioResult changed: update bit_identical");
inline bool bit_identical(const ScenarioResult& a, const ScenarioResult& b) noexcept {
  bool ok = a.scenario_id == b.scenario_id && a.cohort == b.cohort && a.fault_mask == b.fault_mask &&
            a.fail_bits == b.fail_bits && a.lockout_bits == b.lockout_bits;
  const double* da[] = {&a.sigma_turb, &a.wind_speed, &a.t_first_violation, &a.max_abs_e_h, &a.rms_e_h,
                        &a.max_abs_e_psi, &a.rms_e_psi, &a.max_abs_e_V, &a.max_abs_phi, &a.max_abs_theta,
                        &a.max_alpha, &a.min_Va, &a.max_Va, &a.rms_pos_err, &a.max_pos_err,
                        &a.rms_vel_err, &a.max_att_err, &a.mean_nees, &a.ticks_run};
  const double* db[] = {&b.sigma_turb, &b.wind_speed, &b.t_first_violation, &b.max_abs_e_h, &b.rms_e_h,
                        &b.max_abs_e_psi, &b.rms_e_psi, &b.max_abs_e_V, &b.max_abs_phi, &b.max_abs_theta,
                        &b.max_alpha, &b.min_Va, &b.max_Va, &b.rms_pos_err, &b.max_pos_err,
                        &b.rms_vel_err, &b.max_att_err, &b.mean_nees, &b.ticks_run};
  for (std::size_t i = 0; i < std::size(da); ++i) ok = ok && same_bits(*da[i], *db[i]);
  for (int s = 0; s < kNumSensors; ++s)
    ok = ok && same_bits(a.nis_sum[s], b.nis_sum[s]) && same_bits(a.nis_count[s], b.nis_count[s]) &&
         same_bits(a.gate_reject[s], b.gate_reject[s]);
  return ok;
}

inline double pos_err(const SimCore<double>& c) { return norm(c.ekf().p - c.truth().p); }

}  // namespace aero::test
