// One-tick orchestration, written once and instantiated for S = double (Mode 1, scalar
// reference) and S = Pack<W> (lane-batched Monte Carlo). Tick order (the replay contract):
//   1. W_k = wind.step(k)
//   2. (k1, f_k) = plant.eval(X_k, A_k, W_k)
//   3. S_k = sensors.sample(X_k, f_k, k)
//   4. E_{k+1} = ekf.step(E_k, S_k)            propagate, then GPS pos, GPS vel, baro, airspeed, compass
//   5. (cmd_k, C_{k+1}) = controller.step(C_k, E_{k+1}, k)
//   6. A_{k+1} = actuators.step(A_k, cmd_k)
//   7. X_{k+1} = plant.rk4(X_k, A_k, W_k, k1)  (one-tick actuator delay is intentional)
//   8. telemetry (Mode 1 driver) and metrics
#pragma once

#include <cstdint>

#include "aero/core/rng.hpp"
#include "aero/sim/controller.hpp"
#include "aero/sim/ekf.hpp"
#include "aero/sim/faults.hpp"
#include "aero/sim/metrics.hpp"
#include "aero/sim/params.hpp"
#include "aero/sim/scenario.hpp"
#include "aero/sim/sensors.hpp"
#include "aero/sim/trim.hpp"
#include "aero/sim/wind.hpp"

namespace aero {

// Stage probe that does nothing (default for tick()).
struct NoProbe {
  void mark(int) noexcept {}
};

inline void seed_rng_lane(NormalRng& r, int, const Xoshiro256pp& g) noexcept { r = NormalRng(g); }
template <int W>
inline void seed_rng_lane(LaneNormalRng<W>& r, int i, const Xoshiro256pp& g) noexcept {
  r.seed_lane(i, g);
}

// Everything a telemetry frame needs from one tick.
template <class S>
struct TickOut {
  SensorSample<S> sens{};
  S ekf18[18]{};
  S P_diag[kNx]{};
  S nis[kNumSensors]{};
  MaskOf<S> gated[kNumSensors]{};
  S cmd[4]{};
  S act[4]{};          // applied to the plant this tick (A_k after gain)
  PlantState<S> truth{};  // X_k, start of tick
  AeroAux<S> aux{};       // air data at X_k (true airspeed, alpha, beta, specific force)
  MaskOf<S> stall{};
  MaskOf<S> terminated{};
  MaskOf<S> violation{};  // any failure condition this tick
};

template <class S>
class SimCore {
 public:
  // ---- setup ------------------------------------------------------------------
  void setup(const SimParams& p, const TrimResult& trim, const ScenarioConfig& sc) {
    P_ = p;
    trim_ = trim;
    scfg_ = sc;
    wind_.shape = DrydenShape::make(p.dryden_L, p.V0, p.sched.dt);
  }

  void set_lane(int i, const ScenarioParams& sp) noexcept {
    lane(psi0_, i) = sp.psi0;
    lane(dh_, i) = sp.dh;
    lane(dpsi_, i) = sp.dpsi;
    lane(dV_, i) = sp.dV;
    lane(sigma_turb_, i) = sp.sigma_turb;
    faults_.set_lane(i, sp);
    set_wind_lane(wind_.par, i, sp);
    seed_rng_lane(rng_init_, i, make_stream(sp.seed, Stream::Init));
    seed_rng_lane(rng_turb_, i, make_stream(sp.seed, Stream::Turb));
    seed_rng_lane(rng_sens_, i, make_stream(sp.seed, Stream::Sens));
  }

  // Lane-generic initialization; all lanes draw the same number of variates.
  void start() noexcept {
    const SimParams& p = P_;
    // Truth: trim + velocity (3, body) and attitude (3) perturbations from the init stream.
    x_ = PlantState<S>{};
    x_.p = vec3<S>(S(0.0), S(0.0), S(-p.h0));
    for (int i = 0; i < 3; ++i) x_.vb[i] = S(trim_.state.vb[i]) + rng_init_.normal();
    Vec3<S> dth{};
    for (int i = 0; i < 3; ++i) dth[i] = S(kPi / 180.0) * rng_init_.normal();
    x_.q = normalize(quat_from_euler<S>(S(0.0), S(trim_.alpha), psi0_) * qexp(dth));
    x_.om = Vec3<S>{};
    // Estimator initialization error (init stream, after the truth draws).
    ekf_init(p.sens, p.ekf, ekf_, x_, rng_init_);
    // Sensors: initial biases (sens stream). Turbulence: stationary start (turb stream).
    sens_ = SensorState<S>{};
    sensors_init(p.sens, sens_, rng_sens_);
    dryden_init(wind_.shape, wind_.turb, sigma_turb_, rng_turb_);
    // Actuators at trim; controller at trim with references at the initial commands.
    act_ = ActuatorState<S>{};
    act_.x[kDe] = S(trim_.de);
    act_.x[kDt] = S(trim_.dt);
    ctrl_init(ctrl_, S(p.h0), psi0_, S(p.V0), S(trim_.de), S(trim_.dt));
    metrics_init(met_);
  }

  // ---- one tick -------------------------------------------------------------------
  // `probe.mark(i)` is called after stage i: 0 wind, 1 plant eval, 2 sensors, 3 EKF,
  // 4 controller (command ready), 5 actuators + RK4 + outputs. The Mode 1 loop uses it for
  // per-stage latency; NoProbe compiles away.
  void tick(long k) noexcept {
    NoProbe np;
    tick(k, np);
  }

  template <class Probe>
  void tick(long k, Probe& probe) noexcept {
    const SimParams& p = P_;
    const Schedule& sch = p.sched;
    const MaskOf<S> was_term = met_.terminated;
    // 1. wind
    const WindInput<S> W = wind_.step(k, sch.dt, rng_turb_);
    probe.mark(0);
    // 2. plant derivative at X_k with A_k
    const ActuatorMods<S> mods = faults_.actuator_mods(p.act, k);
    const Surfaces<S> u{actuator_applied(act_, mods, kDe), actuator_applied(act_, mods, kDa),
                        actuator_applied(act_, mods, kDr), actuator_applied(act_, mods, kDt)};
    AeroAux<S> aux;
    const PlantDeriv<S> k1 = plant_eval(p.plant, x_, u, W, &aux);
    probe.mark(1);
    // 3. sensors
    const SensorSample<S> z = sensors_sample(p.sens, sch, sens_, faults_, x_, aux, k, rng_sens_);
    probe.mark(2);
    // 4. estimator
    const bool any_term = any(was_term);
    if (any_term) e_prev_ = ekf_;  // 9 KB at W = 4: copy only when a lane must be frozen
    estimate(k, z);
    probe.mark(3);
    // 5. controller (estimates only)
    const CtrlState<S> c_prev = ctrl_;
    control(k, z);
    probe.mark(4);
    // 6. actuators
    ActuatorState<S> a_next = actuator_step(p.act, act_, ctrl_.cmd, mods);
    // 7. plant
    PlantState<S> x_next = plant_rk4(p.plant, x_, u, W, k1, sch.dt);

    // 8. metrics (truth at the start of the tick), then outputs.
    out_.sens = z;
    out_.act[0] = u.de;
    out_.act[1] = u.da;
    out_.act[2] = u.dr;
    out_.act[3] = u.dt;
    out_.truth = x_;
    out_.aux = aux;
    out_.stall = aux.alpha > S(p.plant.ac.aero.alpha_s);
    MetricsInput<S> mi{&x_, &aux, &ekf_, ctrl_.h_ref, ctrl_.psi_ref, ctrl_.V_ref};
    metrics_update(lim_, sch.dt, met_, mi, k, k % sch.nees_div == 0);
    out_.terminated = met_.terminated;
    out_.violation = met_.violation;

    // Freeze lanes that were already terminated before this tick.
    if (any_term) {
      x_next = PlantState<S>{select_mat(was_term, x_.p, x_next.p), select_mat(was_term, x_.vb, x_next.vb),
                             select_quat(was_term, x_.q, x_next.q), select_mat(was_term, x_.om, x_next.om)};
      for (int c = 0; c < 4; ++c) a_next.x[c] = select(was_term, act_.x[c], a_next.x[c]);
      freeze_ekf(was_term, e_prev_, ekf_);
      freeze_ctrl(was_term, c_prev, ctrl_);
    }
    fill_est_out();
    x_ = x_next;
    act_ = a_next;
    probe.mark(5);
  }

  // Replay of steps 4 and 5 only, from a logged sensor sample. `was_term` is the
  // terminated flag logged on the previous tick. Produces the same estimator and
  // command outputs as tick() given the same sensor stream.
  void resim_tick(long k, const SensorSample<S>& z, const MaskOf<S>& was_term) noexcept {
    const bool any_term = any(was_term);
    if (any_term) e_prev_ = ekf_;  // 9 KB at W = 4: copy only when a lane must be frozen
    estimate(k, z);
    const CtrlState<S> c_prev = ctrl_;
    control(k, z);
    if (any_term) {
      freeze_ekf(was_term, e_prev_, ekf_);
      freeze_ctrl(was_term, c_prev, ctrl_);
    }
    out_.sens = z;
    fill_est_out();
  }

  // ---- accessors ------------------------------------------------------------------
  const TickOut<S>& out() const noexcept { return out_; }
  const Metrics<S>& metrics() const noexcept { return met_; }
  const PlantState<S>& truth() const noexcept { return x_; }
  const EkfState<S>& ekf() const noexcept { return ekf_; }
  const CtrlState<S>& ctrl() const noexcept { return ctrl_; }
  const SensorState<S>& sensor_state() const noexcept { return sens_; }  // debug: true biases
  const FaultSet<S>& faults() const noexcept { return faults_; }
  const TrimResult& trim() const noexcept { return trim_; }
  FailLimits& limits() noexcept { return lim_; }
  NormalRngOf<S>& rng_sens() noexcept { return rng_sens_; }
  NormalRngOf<S>& rng_turb() noexcept { return rng_turb_; }

 private:
  void estimate(long k, const SensorSample<S>& z) noexcept {
    const SimParams& p = P_;
    const Schedule& sch = p.sched;
    ekf_propagate(p.sens, p.ekf, ekf_, z.accel, z.gyro, sch.dt);
    ekf_update_all(p.sens, p.ekf, ekf_, z, UpdateCtx{k, sch.dt}, sch.gps_due(k), sch.baro_due(k),
                   sch.airspeed_due(k), sch.compass_due(k));
  }

  void control(long k, const SensorSample<S>& z) noexcept {
    const SimParams& p = P_;
    const Schedule& sch = p.sched;
    const S t(static_cast<double>(k) * sch.dt);
    CtrlInput<S> ci;
    ci.h = -ekf_.p[2];
    ci.vs = -ekf_.v[2];
    ci.Va = norm(vec3<S>(ekf_.v[0] - ekf_.wn, ekf_.v[1] - ekf_.we, ekf_.v[2]));
    ci.att = euler(ekf_.q);
    ci.rates = z.gyro - ekf_.bg;
    ci.h_cmd = S(p.h0) + select(t >= S(scfg_.t_dh), dh_, S(0.0));
    ci.psi_cmd = wrap_pi(psi0_ + select(t >= S(scfg_.t_dpsi), dpsi_, S(0.0)));
    ci.V_cmd = S(p.V0) + select(t >= S(scfg_.t_dV), dV_, S(0.0));
    ctrl_step(p.ctrl, sch, p.V0, ctrl_, ci, k);
  }

  // Estimator and command outputs, after any freeze.
  void fill_est_out() noexcept {
    ekf_output18(ekf_, out_.ekf18);
    for (int i = 0; i < kNx; ++i) out_.P_diag[i] = ekf_.P(i, i);
    for (int s = 0; s < kNumSensors; ++s) {
      out_.nis[s] = ekf_.nis[s];
      out_.gated[s] = ekf_.gated[s];
    }
    for (int c = 0; c < 4; ++c) out_.cmd[c] = ctrl_.cmd[c];
  }

  static void freeze_ekf(const MaskOf<S>& m, const EkfState<S>& old, EkfState<S>& e) noexcept {
    e.p = select_mat(m, old.p, e.p);
    e.v = select_mat(m, old.v, e.v);
    e.q = select_quat(m, old.q, e.q);
    e.bg = select_mat(m, old.bg, e.bg);
    e.ba = select_mat(m, old.ba, e.ba);
    e.wn = select(m, old.wn, e.wn);
    e.we = select(m, old.we, e.we);
    select_into(m, old.P, e.P);
  }
  static void freeze_ctrl(const MaskOf<S>& m, const CtrlState<S>& old, CtrlState<S>& c) noexcept {
    c.h_ref = select(m, old.h_ref, c.h_ref);
    c.psi_ref = select(m, old.psi_ref, c.psi_ref);
    c.V_ref = select(m, old.V_ref, c.V_ref);
    c.I_vs = select(m, old.I_vs, c.I_vs);
    c.I_v = select(m, old.I_v, c.I_v);
    c.xw = select(m, old.xw, c.xw);
    c.theta_cmd = select(m, old.theta_cmd, c.theta_cmd);
    c.phi_cmd = select(m, old.phi_cmd, c.phi_cmd);
    c.dt_cmd = select(m, old.dt_cmd, c.dt_cmd);
    for (int i = 0; i < 4; ++i) c.cmd[i] = select(m, old.cmd[i], c.cmd[i]);
  }

  SimParams P_{};  // owned copy: no dangling references to the caller's params
  TrimResult trim_{};
  ScenarioConfig scfg_{};
  FailLimits lim_{};
  // Per-lane scenario values.
  S psi0_{}, dh_{}, dpsi_{}, dV_{}, sigma_turb_{};
  FaultSet<S> faults_{};
  WindModel<S> wind_{};
  // State.
  PlantState<S> x_{};
  ActuatorState<S> act_{};
  EkfState<S> ekf_{};
  EkfState<S> e_prev_{};  // scratch for freezing terminated lanes
  CtrlState<S> ctrl_{};
  SensorState<S> sens_{};
  Metrics<S> met_{};
  NormalRngOf<S> rng_init_{}, rng_turb_{}, rng_sens_{};
  TickOut<S> out_{};
};

}  // namespace aero
