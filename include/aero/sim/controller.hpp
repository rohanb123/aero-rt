// Cascaded PID flight controller with a rate-limited reference shaper.
// Inputs are estimator outputs only (never truth): altitude, vertical speed, airspeed
// estimate, Euler angles from q_hat, and body rates from the bias-corrected gyro.
// Inner loops (attitude, rate damping) at 200 Hz, outer loops and the reference
// shaper at 50 Hz; between runs the last outputs are held.
#pragma once

#include "aero/core/fixed_math.hpp"
#include "aero/sim/actuators.hpp"
#include "aero/sim/params.hpp"

namespace aero {

template <class S>
struct CtrlInput {
  S h{}, vs{}, Va{};
  Euler<S> att{};
  Vec3<S> rates{};
  S h_cmd{}, psi_cmd{}, V_cmd{};
};

template <class S>
struct CtrlState {
  S h_ref{}, psi_ref{}, V_ref{};
  S I_vs{}, I_v{}, xw{};
  S theta_cmd{}, phi_cmd{}, dt_cmd{};
  S cmd[4]{};
  S de_trim{}, dt_trim{};
};

template <class S>
inline void ctrl_init(CtrlState<S>& c, const S& h0, const S& psi0, const S& V0, const S& de_trim,
                      const S& dt_trim) noexcept {
  c = CtrlState<S>{};
  c.h_ref = h0;
  c.psi_ref = psi0;
  c.V_ref = V0;
  c.de_trim = de_trim;
  c.dt_trim = dt_trim;
  c.theta_cmd = S(0.0);
  c.dt_cmd = dt_trim;
  c.cmd[kDe] = de_trim;
  c.cmd[kDt] = dt_trim;
}

// Conditional integration: integrate unless saturated in the direction of the error.
template <class S>
inline S integrate_cond(const S& I, const S& unsat, const S& lo, const S& hi, const S& err, const S& gain_dt,
                        bool enabled) noexcept {
  const S In = I + gain_dt * err;
  if (!enabled) return In;
  const MaskOf<S> sat_hi = unsat > hi, sat_lo = unsat < lo;
  const MaskOf<S> blocked = (sat_hi & (err > S(0.0))) | (sat_lo & (err < S(0.0)));
  return select(blocked, I, In);
}

template <class S>
inline void ctrl_step(const CtrlParams& kp, const Schedule& sch, double V0, CtrlState<S>& c, const CtrlInput<S>& in,
                      long k) noexcept {
  if (sch.outer_due(k)) {
    const double dto = sch.dt * sch.div_outer;
    // Reference shaper.
    const S dh_ref = clamp(in.h_cmd - c.h_ref, S(-kp.ref_climb * dto), S(kp.ref_climb * dto));
    c.h_ref = c.h_ref + dh_ref;
    const S h_ref_rate = dh_ref / S(dto);  // reference climb rate, fed forward below
    c.psi_ref = wrap_pi(c.psi_ref + clamp(wrap_pi(in.psi_cmd - c.psi_ref), S(-kp.ref_hdg_rate * dto),
                                          S(kp.ref_hdg_rate * dto)));
    c.V_ref = c.V_ref + clamp(in.V_cmd - c.V_ref, S(-kp.ref_accel * dto), S(kp.ref_accel * dto));
    // Longitudinal outer loops.
    const S vs_cmd = clamp(h_ref_rate + S(kp.Kh) * (c.h_ref - in.h), S(-kp.vs_max), S(kp.vs_max));
    const S e_vs = vs_cmd - in.vs;
    const S th_unsat = vs_cmd / S(V0) + S(kp.Kvs_p) * e_vs + c.I_vs;
    c.theta_cmd = clamp(th_unsat, S(-kp.theta_max), S(kp.theta_max));
    c.I_vs = integrate_cond(c.I_vs, th_unsat, S(-kp.theta_max), S(kp.theta_max), e_vs, S(kp.Kvs_i * dto),
                            kp.conditional_integration);
    const S e_V = c.V_ref - in.Va;
    const S dt_unsat = c.dt_trim + S(kp.Kv_p) * e_V + c.I_v;
    c.dt_cmd = clamp(dt_unsat, S(0.0), S(1.0));
    c.I_v = integrate_cond(c.I_v, dt_unsat, S(0.0), S(1.0), e_V, S(kp.Kv_i * dto), kp.conditional_integration);
    // Lateral outer loop.
    c.phi_cmd = clamp(S(kp.Kpsi) * wrap_pi(c.psi_ref - in.att.psi), S(-kp.phi_max), S(kp.phi_max));
  }
  if (sch.inner_due(k)) {
    const double dti = sch.dt * sch.div_inner;
    c.cmd[kDe] = c.de_trim - S(kp.Ktheta) * (c.theta_cmd - in.att.theta) + S(kp.Kq) * in.rates[1];
    c.cmd[kDa] = S(kp.Kphi) * (c.phi_cmd - in.att.phi) - S(kp.Kp) * in.rates[0];
    const S r_hp = in.rates[2] - c.xw;
    c.xw = c.xw + S(dti / kp.tau_w) * (in.rates[2] - c.xw);
    c.cmd[kDr] = -S(kp.Kr) * r_hp;
  }
  c.cmd[kDt] = c.dt_cmd;
}

}  // namespace aero
