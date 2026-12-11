// All simulation parameters, with defaults matching config/default.cfg.
// Loaded once at setup from a Config; plain data afterwards.
#pragma once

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

}  // namespace aero
