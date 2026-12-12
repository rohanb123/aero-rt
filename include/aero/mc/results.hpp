// Per-scenario result slots and the order-independent result hash. One ScenarioResult per
// scenario index, preallocated once and written exactly once by whichever worker ran it.
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "aero/core/hash.hpp"
#include "aero/sim/metrics.hpp"
#include "aero/sim/scenario.hpp"

namespace aero {

// Fills the identifying fields that come from the scenario rather than the metrics.
inline void stamp_scenario(ScenarioResult& r, const ScenarioParams& sp) noexcept {
  r.scenario_id = sp.index;
  r.cohort = sp.cohort;
  r.fault_mask = sp.fault_mask;
  r.sigma_turb = sp.sigma_turb;
  r.wind_speed = std::sqrt(sp.wind_n * sp.wind_n + sp.wind_e * sp.wind_e);
}

// Visits every field as (name, 64-bit word, is_double). The single source for the CSV
// columns and the result hash, so neither depends on struct padding.
template <class F>
inline void for_each_field(const ScenarioResult& r, F&& f) {
  auto d = [&](const char* n, double v) { f(n, std::bit_cast<std::uint64_t>(v), true); };
  auto u = [&](const char* n, std::uint64_t v) { f(n, v, false); };
  u("scenario_id", r.scenario_id);
  u("cohort", static_cast<std::uint64_t>(r.cohort));
  u("fault_mask", r.fault_mask);
  d("sigma_turb", r.sigma_turb);
  d("wind_speed", r.wind_speed);
  u("fail_bits", r.fail_bits);
  u("lockout_bits", r.lockout_bits);
  d("t_first_violation", r.t_first_violation);
  d("max_abs_e_h", r.max_abs_e_h);
  d("rms_e_h", r.rms_e_h);
  d("max_abs_e_psi", r.max_abs_e_psi);
  d("rms_e_psi", r.rms_e_psi);
  d("max_abs_e_V", r.max_abs_e_V);
  d("max_abs_phi", r.max_abs_phi);
  d("max_abs_theta", r.max_abs_theta);
  d("max_alpha", r.max_alpha);
  d("min_Va", r.min_Va);
  d("max_Va", r.max_Va);
  d("rms_pos_err", r.rms_pos_err);
  d("max_pos_err", r.max_pos_err);
  d("rms_vel_err", r.rms_vel_err);
  d("max_att_err", r.max_att_err);
  d("mean_nees", r.mean_nees);
  static const char* nis_n[kNumSensors] = {"nis_sum_gps_pos", "nis_sum_gps_vel", "nis_sum_baro", "nis_sum_airspeed",
                                           "nis_sum_compass"};
  static const char* cnt_n[kNumSensors] = {"nis_count_gps_pos", "nis_count_gps_vel", "nis_count_baro",
                                           "nis_count_airspeed", "nis_count_compass"};
  static const char* rej_n[kNumSensors] = {"gate_reject_gps_pos", "gate_reject_gps_vel", "gate_reject_baro",
                                           "gate_reject_airspeed", "gate_reject_compass"};
  for (int s = 0; s < kNumSensors; ++s) d(nis_n[s], r.nis_sum[s]);
  for (int s = 0; s < kNumSensors; ++s) d(cnt_n[s], r.nis_count[s]);
  for (int s = 0; s < kNumSensors; ++s) d(rej_n[s], r.gate_reject[s]);
  d("ticks_run", r.ticks_run);
}

inline bool results_bit_equal(const ScenarioResult& a, const ScenarioResult& b) {
  std::vector<std::uint64_t> wa, wb;
  for_each_field(a, [&](const char*, std::uint64_t w, bool) { wa.push_back(w); });
  for_each_field(b, [&](const char*, std::uint64_t w, bool) { wb.push_back(w); });
  return wa == wb;
}

// FNV-1a over every field of every result in scenario-index order.
inline std::uint64_t result_hash(const std::vector<ScenarioResult>& rs) noexcept {
  std::uint64_t h = kFnvOffset;
  for (const auto& r : rs) for_each_field(r, [&](const char*, std::uint64_t w, bool) { h = fold_word(h, w); });
  return h;
}

}  // namespace aero
