// Per-scenario streaming metrics and failure detection. Updated every tick with
// select (no data-dependent branches); a terminated lane stops accumulating.
#pragma once

#include <cmath>
#include <cstdint>

#include "aero/core/fixed_math.hpp"
#include "aero/sim/ekf.hpp"

namespace aero {

enum FailBit : int { kFailStall = 0, kFailOverspeed, kFailBank, kFailPitch, kFailGround, kFailEkf, kFailCtrl, kFailNan, kNumFail };

struct FailLimits {
  double stall_time_s = 0.2;
  double overspeed = 90.0;
  double bank = 75.0 * kPi / 180.0;
  double pitch = 45.0 * kPi / 180.0;
  double ground_h = 50.0;
  double ekf_att = 20.0 * kPi / 180.0;
  double ctrl_loss_h = 150.0;
  double ctrl_loss_after_s = 20.0;
  double lockout_s = 5.0;
};

template <class S>
struct Metrics {
  MaskOf<S> fail[kNumFail]{};
  MaskOf<S> terminated{};
  MaskOf<S> violation{};  // any failure condition held on the latest tick (telemetry)
  S t_first_violation{};  // s, NaN if none (set at finalize)
  S stall_time{};
  // Tracking (truth minus reference).
  S max_abs_e_h{}, sum_e_h2{}, max_abs_e_psi{}, sum_e_psi2{}, max_abs_e_V{};
  S max_abs_phi{}, max_abs_theta{}, max_alpha{}, min_Va{S(1e9)}, max_Va{};
  // Estimator vs truth.
  S sum_pos_err2{}, max_pos_err{}, sum_vel_err2{}, max_att_err{};
  S nees_sum{}, nees_count{};
  S nis_sum[kNumSensors]{}, nis_count[kNumSensors]{}, gate_reject[kNumSensors]{};
  MaskOf<S> lockout[kNumSensors]{};
  S ticks_run{};
};

template <class S>
inline void metrics_init(Metrics<S>& m) noexcept {
  m = Metrics<S>{};
  m.t_first_violation = S(-1.0);
  for (int i = 0; i < kNumFail; ++i) m.fail[i] = mask_all<S>(false);
  m.terminated = mask_all<S>(false);
  for (int s = 0; s < kNumSensors; ++s) m.lockout[s] = mask_all<S>(false);
}


template <class S>
struct MetricsInput {
  const PlantState<S>* x;   // truth at the start of the tick
  const AeroAux<S>* aux;    // air data at the start of the tick
  const EkfState<S>* e;     // estimate after this tick's updates
  S h_ref, psi_ref, V_ref;
};

// Per-tick update. Returns the mask of lanes that terminated on this tick.
template <class S>
inline MaskOf<S> metrics_update(const FailLimits& L, double dt, Metrics<S>& m, const MetricsInput<S>& in, long k,
                                bool nees_due) noexcept {
  const MaskOf<S> live = !m.terminated;
  const S t(static_cast<double>(k) * dt);
  const PlantState<S>& x = *in.x;
  const EkfState<S>& e = *in.e;
  const Euler<S> eu = euler(x.q);
  const S h = -x.p[2];
  const S Va = in.aux->Va, alpha = in.aux->alpha;

  auto upd_max = [&](S& acc, const S& v) { acc = select(live, vmax(acc, v), acc); };
  auto upd_add = [&](S& acc, const S& v) { acc = select(live, acc + v, acc); };

  const S e_h = h - in.h_ref;
  const S e_psi = wrap_pi(eu.psi - in.psi_ref);
  const S e_V = Va - in.V_ref;
  upd_max(m.max_abs_e_h, vabs(e_h));
  upd_add(m.sum_e_h2, e_h * e_h);
  upd_max(m.max_abs_e_psi, vabs(e_psi));
  upd_add(m.sum_e_psi2, e_psi * e_psi);
  upd_max(m.max_abs_e_V, vabs(e_V));
  upd_max(m.max_abs_phi, vabs(eu.phi));
  upd_max(m.max_abs_theta, vabs(eu.theta));
  upd_max(m.max_alpha, alpha);
  m.min_Va = select(live, vmin(m.min_Va, Va), m.min_Va);
  upd_max(m.max_Va, Va);

  const Vec3<S> v_ned = dcm(x.q) * x.vb;
  const Vec3<S> dp = e.p - x.p, dv = e.v - v_ned;
  const Vec3<S> dth = ekf_att_error(e.q, x.q);
  const S pe2 = dot(dp, dp), ve2 = dot(dv, dv), ae = norm(dth);
  upd_add(m.sum_pos_err2, pe2);
  upd_max(m.max_pos_err, vsqrt(pe2));
  upd_add(m.sum_vel_err2, ve2);
  upd_max(m.max_att_err, ae);

  if (nees_due) {
    Mat<S, 9, 9> P9{};
    for (int i = 0; i < 9; ++i)
      for (int j = 0; j < 9; ++j) P9(i, j) = e.P(i, j);
    Vec<S, 9> err{};
    for (int i = 0; i < 3; ++i) {
      err[i] = dp[i];
      err[3 + i] = dv[i];
      err[6 + i] = dth[i];
    }
    MaskOf<S> ok;
    const Vec<S, 9> sol = chol_solve(P9, err, ok);
    const S nees = dotn(err, sol);
    const MaskOf<S> use = live & ok;
    m.nees_sum = select(use, m.nees_sum + nees, m.nees_sum);
    m.nees_count = select(use, m.nees_count + S(1.0), m.nees_count);
  }
  for (int s = 0; s < kNumSensors; ++s) {
    const MaskOf<S> has = live & (e.nis[s] >= S(0.0)) & (e.nis[s] < S(1e299));
    m.nis_sum[s] = select(has, m.nis_sum[s] + e.nis[s], m.nis_sum[s]);
    m.nis_count[s] = select(has, m.nis_count[s] + S(1.0), m.nis_count[s]);
    m.gate_reject[s] = select(live & e.gated[s], m.gate_reject[s] + S(1.0), m.gate_reject[s]);
    const MaskOf<S> lock = (e.rej_start[s] >= S(0.0)) & ((S(static_cast<double>(k)) - e.rej_start[s]) * S(dt) > S(L.lockout_s));
    m.lockout[s] = m.lockout[s] | (live & lock);
  }

  // Failure checks.
  m.stall_time = select(live & (alpha > S(PlantParams{}.ac.aero.alpha_s)), m.stall_time + S(dt), m.stall_time);
  MaskOf<S> f[kNumFail];
  f[kFailStall] = m.stall_time > S(L.stall_time_s);
  f[kFailOverspeed] = Va > S(L.overspeed);
  f[kFailBank] = vabs(eu.phi) > S(L.bank);
  f[kFailPitch] = vabs(eu.theta) > S(L.pitch);
  f[kFailGround] = h < S(L.ground_h);
  const MaskOf<S> any_nan = visnan(h) | visnan(Va) | visnan(e.p[2]) | visnan(e.q.w) | visnan(e.P(0, 0));
  f[kFailEkf] = (ae > S(L.ekf_att)) | visnan(ae);
  f[kFailCtrl] = (t > S(L.ctrl_loss_after_s)) & (vabs(e_h) > S(L.ctrl_loss_h));
  f[kFailNan] = any_nan;
  MaskOf<S> any_fail = mask_all<S>(false);
  for (int i = 0; i < kNumFail; ++i) {
    m.fail[i] = m.fail[i] | (live & f[i]);
    any_fail = any_fail | f[i];
  }
  const MaskOf<S> newly = live & any_fail;
  m.violation = any_fail;
  m.t_first_violation = select(newly, t, m.t_first_violation);
  m.terminated = m.terminated | newly;
  m.ticks_run = select(live, m.ticks_run + S(1.0), m.ticks_run);
  return newly;
}

// Plain per-scenario result (one lane), as written to ResultsSoA / CSV.
struct ScenarioResult {
  std::uint64_t scenario_id = 0;
  std::int32_t cohort = 0;
  std::uint32_t fault_mask = 0;
  double sigma_turb = 0, wind_speed = 0;
  std::uint32_t fail_bits = 0;     // FailBit mask
  std::uint32_t lockout_bits = 0;  // SensorId mask
  double t_first_violation = 0;    // NaN if none
  double max_abs_e_h = 0, rms_e_h = 0, max_abs_e_psi = 0, rms_e_psi = 0, max_abs_e_V = 0;
  double max_abs_phi = 0, max_abs_theta = 0, max_alpha = 0, min_Va = 0, max_Va = 0;
  double rms_pos_err = 0, max_pos_err = 0, rms_vel_err = 0, max_att_err = 0;
  double mean_nees = 0;
  double nis_sum[kNumSensors]{}, nis_count[kNumSensors]{}, gate_reject[kNumSensors]{};
  double ticks_run = 0;
  bool failed() const noexcept { return fail_bits != 0; }
};

template <class S>
inline ScenarioResult metrics_result(const Metrics<S>& m, int i) noexcept {
  ScenarioResult r;
  for (int b = 0; b < kNumFail; ++b)
    if (lane(m.fail[b], i)) r.fail_bits |= 1u << b;
  for (int s = 0; s < kNumSensors; ++s)
    if (lane(m.lockout[s], i)) r.lockout_bits |= 1u << s;
  const double tfv = lane(m.t_first_violation, i);
  r.t_first_violation = tfv < 0 ? std::nan("") : tfv;
  const double n = lane(m.ticks_run, i);
  const double inv = n > 0 ? 1.0 / n : 0.0;
  r.max_abs_e_h = lane(m.max_abs_e_h, i);
  r.rms_e_h = std::sqrt(lane(m.sum_e_h2, i) * inv);
  r.max_abs_e_psi = lane(m.max_abs_e_psi, i);
  r.rms_e_psi = std::sqrt(lane(m.sum_e_psi2, i) * inv);
  r.max_abs_e_V = lane(m.max_abs_e_V, i);
  r.max_abs_phi = lane(m.max_abs_phi, i);
  r.max_abs_theta = lane(m.max_abs_theta, i);
  r.max_alpha = lane(m.max_alpha, i);
  r.min_Va = lane(m.min_Va, i);
  r.max_Va = lane(m.max_Va, i);
  r.rms_pos_err = std::sqrt(lane(m.sum_pos_err2, i) * inv);
  r.max_pos_err = lane(m.max_pos_err, i);
  r.rms_vel_err = std::sqrt(lane(m.sum_vel_err2, i) * inv);
  r.max_att_err = lane(m.max_att_err, i);
  const double nc = lane(m.nees_count, i);
  r.mean_nees = nc > 0 ? lane(m.nees_sum, i) / nc : std::nan("");
  for (int s = 0; s < kNumSensors; ++s) {
    r.nis_sum[s] = lane(m.nis_sum[s], i);
    r.nis_count[s] = lane(m.nis_count[s], i);
    r.gate_reject[s] = lane(m.gate_reject[s], i);
  }
  r.ticks_run = n;
  return r;
}

}  // namespace aero
