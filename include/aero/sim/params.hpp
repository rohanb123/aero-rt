// All simulation parameters, with defaults matching config/default.cfg.
// Loaded once at setup from a Config; plain data afterwards.
#pragma once

#include "aero/core/config.hpp"
#include "aero/sim/actuators.hpp"
#include "aero/sim/plant.hpp"

namespace aero {

struct Schedule {
  double dt = 1e-3;
  int div_baro = 10, off_baro = 0;
  int div_airspeed = 10, off_airspeed = 5;
  int div_compass = 20, off_compass = 10;
  int div_gps = 100, off_gps = 50;
  int div_inner = 5;
  int div_outer = 20;
  int nees_div = 100;
  bool baro_due(long k) const noexcept { return k % div_baro == off_baro; }
  bool airspeed_due(long k) const noexcept { return k % div_airspeed == off_airspeed; }
  bool compass_due(long k) const noexcept { return k % div_compass == off_compass; }
  bool gps_due(long k) const noexcept { return k % div_gps == off_gps; }
  bool inner_due(long k) const noexcept { return k % div_inner == 0; }
  bool outer_due(long k) const noexcept { return k % div_outer == 0; }
};

struct SensorParams {
  double sigma_a = 0.03, sigma_ba = 1e-3, ba0 = 0.05;     // accel: noise, bias RW, initial bias sigma
  double sigma_g = 0.002, sigma_bg = 1e-5, bg0 = 0.003;   // gyro
  double sigma_h = 0.5;                                   // baro, m
  double sigma_V = 0.5;                                   // airspeed, m/s
  double sigma_psi = 0.02;                                // compass, rad
  double sigma_gps_ne = 1.5, sigma_gps_d = 2.5;           // GPS position, m
  double sigma_gps_v = 0.1;                               // GPS velocity, m/s
};

enum class EkfProp { Dense, Structured };

struct EkfParams {
  double f_a = 1.5, f_g = 1.5;           // process-noise inflation factors
  double sigma_w = 0.05;                 // wind random walk, m/s/sqrt(s)
  double sigma_turb_assumed = 0.6;       // m/s, airspeed R inflation (tuned on the nominal cohort)
  double gate_1 = 10.828, gate_3 = 16.266;
  bool gating = true;
  bool recover = false;                  // lockout recovery, off by default
  double recover_timeout_s = 5.0;
  EkfProp prop = EkfProp::Dense;
  double init_pos = 3.0, init_vel = 0.5, init_att = 0.05, init_wind = 3.0;
  double compass_max_theta = 80.0 * kPi / 180.0;
};

struct CtrlParams {
  double Kh = 0.15, Kvs_p = 0.04, Kvs_i = 0.01, Ktheta = 1.2, Kq = 0.35;
  double Kv_p = 0.12, Kv_i = 0.005, Kpsi = 1.3, Kphi = 1.0, Kp = 0.25, Kr = 0.5;
  double vs_max = 3.0, theta_max = 0.26, phi_max = 0.436, tau_w = 2.0;
  double ref_climb = 2.5, ref_hdg_rate = 3.0 * kPi / 180.0, ref_accel = 1.0;
  bool conditional_integration = true;
};

struct SimParams {
  Schedule sched{};
  PlantParams plant{};
  ActuatorParams act{};
  SensorParams sens{};
  EkfParams ekf{};
  CtrlParams ctrl{};
  double V0 = 55.0, h0 = 1000.0;
  double horizon_s = 60.0;
  double dryden_L = 533.0;
  double lockout_s = 5.0;
};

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

}  // namespace aero
