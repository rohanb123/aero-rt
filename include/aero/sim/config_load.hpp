// Setup-only loaders: map a Config onto SimParams and ScenarioConfig. Uses std::string,
// so it is kept out of the hot-path headers.
#pragma once

#include <stdexcept>
#include <string>

#include "aero/core/config.hpp"
#include "aero/sim/params.hpp"
#include "aero/sim/scenario.hpp"
#include "aero/sim/sim_core.hpp"
#include "aero/sim/trim.hpp"

namespace aero {

inline SimParams load_sim_params(const Config& c) {
  SimParams p;
  auto& s = p.sched;
  s.div_baro = c.integer("div_baro", s.div_baro);
  s.off_baro = c.integer("off_baro", s.off_baro);
  s.div_airspeed = c.integer("div_airspeed", s.div_airspeed);
  s.off_airspeed = c.integer("off_airspeed", s.off_airspeed);
  s.div_compass = c.integer("div_compass", s.div_compass);
  s.off_compass = c.integer("off_compass", s.off_compass);
  s.div_gps = c.integer("div_gps", s.div_gps);
  s.off_gps = c.integer("off_gps", s.off_gps);
  s.div_inner = c.integer("div_inner", s.div_inner);
  s.div_outer = c.integer("div_outer", s.div_outer);

  auto& n = p.sens;
  n.sigma_a = c.num("sens_sigma_a", n.sigma_a);
  n.sigma_ba = c.num("sens_sigma_ba", n.sigma_ba);
  n.ba0 = c.num("sens_ba0", n.ba0);
  n.sigma_g = c.num("sens_sigma_g", n.sigma_g);
  n.sigma_bg = c.num("sens_sigma_bg", n.sigma_bg);
  n.bg0 = c.num("sens_bg0", n.bg0);
  n.sigma_h = c.num("sens_sigma_h", n.sigma_h);
  n.sigma_V = c.num("sens_sigma_V", n.sigma_V);
  n.sigma_psi = c.num("sens_sigma_psi", n.sigma_psi);
  n.sigma_gps_ne = c.num("sens_sigma_gps_ne", n.sigma_gps_ne);
  n.sigma_gps_d = c.num("sens_sigma_gps_d", n.sigma_gps_d);
  n.sigma_gps_v = c.num("sens_sigma_gps_v", n.sigma_gps_v);

  auto& e = p.ekf;
  e.f_a = c.num("ekf_f_a", e.f_a);
  e.f_g = c.num("ekf_f_g", e.f_g);
  e.sigma_w = c.num("ekf_sigma_w", e.sigma_w);
  e.sigma_turb_assumed = c.num("ekf_sigma_turb_assumed", e.sigma_turb_assumed);
  e.gate_1 = c.num("gate_1", e.gate_1);
  e.gate_3 = c.num("gate_3", e.gate_3);
  e.gating = c.flag("ekf_gate", e.gating);
  e.recover = c.flag("ekf_recover", e.recover);
  e.recover_timeout_s = c.num("recover_timeout_s", e.recover_timeout_s);
  const std::string prop = c.str("ekf_prop", "dense");
  if (prop != "dense" && prop != "structured") throw std::runtime_error("ekf_prop must be dense|structured");
  e.prop = prop == "dense" ? EkfProp::Dense : EkfProp::Structured;

  auto& k = p.ctrl;
  k.Kh = c.num("ctrl_Kh", k.Kh);
  k.Kvs_p = c.num("ctrl_Kvs_p", k.Kvs_p);
  k.Kvs_i = c.num("ctrl_Kvs_i", k.Kvs_i);
  k.Ktheta = c.num("ctrl_Ktheta", k.Ktheta);
  k.Kq = c.num("ctrl_Kq", k.Kq);
  k.Kv_p = c.num("ctrl_Kv_p", k.Kv_p);
  k.Kv_i = c.num("ctrl_Kv_i", k.Kv_i);
  k.Kpsi = c.num("ctrl_Kpsi", k.Kpsi);
  k.Kphi = c.num("ctrl_Kphi", k.Kphi);
  k.Kp = c.num("ctrl_Kp", k.Kp);
  k.Kr = c.num("ctrl_Kr", k.Kr);
  k.vs_max = c.num("ctrl_vs_max", k.vs_max);
  k.ref_climb = c.num("ctrl_ref_climb", k.ref_climb);

  p.V0 = c.num("trim_V0", p.V0);
  p.h0 = c.num("trim_h0", p.h0);
  p.horizon_s = c.num("horizon_s", p.horizon_s);
  p.act.init();
  return p;
}

inline ScenarioConfig load_scenario_config(const Config& c) {
  ScenarioConfig s;
  for (int i = 0; i < kNumCohorts; ++i)
    s.cohort_p[i] = c.num(std::string("p_") + cohort_name(i), s.cohort_p[i]);
  s.t_dh = c.num("t_dh", s.t_dh);
  s.t_dpsi = c.num("t_dpsi", s.t_dpsi);
  s.t_dV = c.num("t_dV", s.t_dV);
  return s;
}

// `scenario_cohort`: "mix" (draw from the cohort probabilities) or a cohort name.
inline int load_force_cohort(const Config& c) {
  const std::string v = c.str("scenario_cohort", "mix");
  if (v == "mix") return -1;
  for (int i = 0; i < kNumCohorts; ++i)
    if (v == cohort_name(i)) return i;
  throw std::runtime_error("config key 'scenario_cohort': unknown cohort '" + v + "'");
}

// Everything needed to start scenario (seed, id) from a config, shared by aero_rt and
// aero_replay so a replay reconstructs exactly what the run used.
struct SimSetup {
  SimParams p;
  ScenarioConfig sc;
  int force_cohort = -1;
  ScenarioParams sp;
  TrimResult trim;
  std::uint64_t config_hash = 0;
};

inline SimSetup make_setup(const Config& cfg, std::uint64_t seed, std::uint64_t id) {
  SimSetup s;
  s.p = load_sim_params(cfg);
  s.sc = load_scenario_config(cfg);
  s.force_cohort = load_force_cohort(cfg);
  cfg.require_all_known();
  s.p.act.init();
  s.sp = make_scenario(seed, id, s.sc, s.p.horizon_s, s.force_cohort);
  s.trim = trim_level(s.p.plant, s.p.V0, s.p.h0);
  s.config_hash = cfg.hash();
  return s;
}

inline void start_core(SimCore<double>& core, const SimSetup& s) {
  core.setup(s.p, s.trim, s.sc);
  core.set_lane(0, s.sp);
  core.start();
}

}  // namespace aero
