#include "aero/baseline/naive_engine.hpp"

#include <algorithm>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>

namespace aero {

namespace {

using DynMat = std::vector<std::vector<double>>;

DynMat zeros(int r, int c) { return DynMat(static_cast<std::size_t>(r), std::vector<double>(static_cast<std::size_t>(c), 0.0)); }
DynMat identity(int n) {
  DynMat m = zeros(n, n);
  for (int i = 0; i < n; ++i) m[i][i] = 1.0;
  return m;
}
int rows(const DynMat& m) { return static_cast<int>(m.size()); }
int cols(const DynMat& m) { return static_cast<int>(m[0].size()); }

DynMat mul(const DynMat& x, const DynMat& y) {
  DynMat r = zeros(rows(x), cols(y));
  for (int i = 0; i < rows(x); ++i)
    for (int j = 0; j < cols(y); ++j) {
      double acc = x[i][0] * y[0][j];
      for (int k = 1; k < cols(x); ++k) acc = acc + x[i][k] * y[k][j];
      r[i][j] = acc;
    }
  return r;
}
DynMat transpose(const DynMat& x) {
  DynMat r = zeros(cols(x), rows(x));
  for (int i = 0; i < rows(x); ++i)
    for (int j = 0; j < cols(x); ++j) r[j][i] = x[i][j];
  return r;
}
DynMat sub(const DynMat& a, const DynMat& b) {
  DynMat r = a;
  for (int i = 0; i < rows(a); ++i)
    for (int j = 0; j < cols(a); ++j) r[i][j] = a[i][j] - b[i][j];
  return r;
}
DynMat add(const DynMat& a, const DynMat& b) {
  DynMat r = a;
  for (int i = 0; i < rows(a); ++i)
    for (int j = 0; j < cols(a); ++j) r[i][j] = a[i][j] + b[i][j];
  return r;
}
void symmetrize(DynMat& P) {
  for (int i = 0; i < rows(P); ++i)
    for (int j = i + 1; j < rows(P); ++j) {
      const double m = 0.5 * (P[i][j] + P[j][i]);
      P[i][j] = m;
      P[j][i] = m;
    }
}
// Cholesky solve A X = B (A symmetric positive definite); ok = false if a pivot is <= 0.
DynMat chol_solve(const DynMat& A, const DynMat& b, bool& ok) {
  const int M = rows(A), C = cols(b);
  DynMat L = zeros(M, M);
  ok = true;
  for (int j = 0; j < M; ++j) {
    double d = A[j][j];
    for (int k = 0; k < j; ++k) d = d - L[j][k] * L[j][k];
    const bool pos = d > 0.0;
    ok = ok && pos;
    const double ljj = std::sqrt(pos ? d : 1.0);
    L[j][j] = ljj;
    for (int i = j + 1; i < M; ++i) {
      double s = A[i][j];
      for (int k = 0; k < j; ++k) s = s - L[i][k] * L[j][k];
      L[i][j] = s / ljj;
    }
  }
  DynMat x = zeros(M, C);
  for (int c = 0; c < C; ++c) {
    std::vector<double> y(static_cast<std::size_t>(M));
    for (int i = 0; i < M; ++i) {
      double s = b[i][c];
      for (int k = 0; k < i; ++k) s = s - L[i][k] * y[k];
      y[i] = s / L[i][i];
    }
    for (int i = M - 1; i >= 0; --i) {
      double s = y[i];
      for (int k = i + 1; k < M; ++k) s = s - L[k][i] * x[k][c];
      x[i][c] = s / L[i][i];
    }
  }
  return x;
}

struct NaiveEkf {
  std::vector<double> p = std::vector<double>(3), v = std::vector<double>(3), bg = std::vector<double>(3),
                      ba = std::vector<double>(3), q = std::vector<double>(4);
  double wn = 0, we = 0;
  DynMat P = zeros(kNx, kNx);
  double nis[kNumSensors]{};
  bool gated[kNumSensors]{};
  double rej_start[kNumSensors]{};
};

Vec3<double> v3(const std::vector<double>& a) { return vec3<double>(a[0], a[1], a[2]); }
void put(std::vector<double>& a, const Vec3<double>& v) {
  for (int i = 0; i < 3; ++i) a[i] = v[i];
}
Quat<double> qt(const std::vector<double>& a) { return Quat<double>{a[0], a[1], a[2], a[3]}; }
void put(std::vector<double>& a, const Quat<double>& q) { a = {q.w, q.x, q.y, q.z}; }

NaiveEkf from_state(const EkfState<double>& e) {
  NaiveEkf n;
  put(n.p, e.p);
  put(n.v, e.v);
  put(n.bg, e.bg);
  put(n.ba, e.ba);
  put(n.q, e.q);
  n.wn = e.wn;
  n.we = e.we;
  for (int i = 0; i < kNx; ++i)
    for (int j = 0; j < kNx; ++j) n.P[i][j] = e.P(i, j);
  for (int s = 0; s < kNumSensors; ++s) {
    n.nis[s] = e.nis[s];
    n.gated[s] = e.gated[s];
    n.rej_start[s] = e.rej_start[s];
  }
  return n;
}
EkfState<double> to_state(const NaiveEkf& n) {
  EkfState<double> e;
  e.p = v3(n.p);
  e.v = v3(n.v);
  e.bg = v3(n.bg);
  e.ba = v3(n.ba);
  e.q = qt(n.q);
  e.wn = n.wn;
  e.we = n.we;
  for (int i = 0; i < kNx; ++i)
    for (int j = 0; j < kNx; ++j) e.P(i, j) = n.P[i][j];
  for (int s = 0; s < kNumSensors; ++s) {
    e.nis[s] = n.nis[s];
    e.gated[s] = n.gated[s];
    e.rej_start[s] = n.rej_start[s];
  }
  return e;
}

void naive_propagate(const SensorParams& sp, const EkfParams& ep, NaiveEkf& e, const Vec3<double>& a_m,
                     const Vec3<double>& w_m, double dt) {
  const Vec3<double> a_c = a_m - v3(e.ba);
  const Vec3<double> w_c = w_m - v3(e.bg);
  const Mat3<double> R = dcm(qt(e.q));
  const Vec3<double> acc = R * a_c + vec3<double>(0.0, 0.0, kG);
  put(e.p, v3(e.p) + v3(e.v) * dt + acc * (0.5 * dt * dt));
  put(e.v, v3(e.v) + acc * dt);
  put(e.q, normalize(qt(e.q) * qexp(w_c * dt)));

  double qd[kNx];
  ekf_process_noise_diag<double>(sp, ep, dt, qd);
  const Mat3<double> Ma = -(R * skew(a_c));
  const Mat3<double> Mb = -R;
  const Mat3<double> Mc = -skew(w_c);
  DynMat A = zeros(kNx, kNx);
  for (int i = 0; i < 3; ++i) {
    A[DP + i][DV + i] = 1.0;
    A[DTH + i][DBG + i] = -1.0;
    for (int j = 0; j < 3; ++j) {
      A[DV + i][DTH + j] = Ma(i, j);
      A[DV + i][DBA + j] = Mb(i, j);
      A[DTH + i][DTH + j] = Mc(i, j);
    }
  }
  DynMat F = identity(kNx);
  for (int i = 0; i < kNx; ++i)
    for (int j = 0; j < kNx; ++j) F[i][j] = F[i][j] + A[i][j] * dt;
  DynMat Pn = mul(mul(F, e.P), transpose(F));
  for (int i = 0; i < kNx; ++i) Pn[i][i] = Pn[i][i] + qd[i];
  symmetrize(Pn);
  e.P = Pn;
}

bool naive_update(const EkfParams& ep, NaiveEkf& e, int sensor, const std::vector<double>& y, const DynMat& H,
                  const DynMat& Rm, bool valid, const UpdateCtx& ctx) {
  const int M = static_cast<int>(y.size());
  const double K_ = static_cast<double>(ctx.k);
  e.nis[sensor] = -1.0;
  e.gated[sensor] = false;
  if (!valid) return false;
  const bool streak = e.rej_start[sensor] >= 0.0;
  const bool force = ep.recover && valid && streak && ((K_ - e.rej_start[sensor]) * ctx.dt >= ep.recover_timeout_s);
  DynMat P = e.P;
  if (ep.recover && force) {
    for (int a = 0; a < kNx; ++a)
      for (int b = 0; b < kNx; ++b) {
        double addv = 0.0;
        for (int m = 0; m < M; ++m) addv = addv + H[m][a] * (y[m] * y[m]) * H[m][b];
        P[a][b] = P[a][b] + (force ? addv : 0.0);
      }
  }
  const DynMat PHt = mul(P, transpose(H));
  DynMat Sm = mul(H, PHt);
  for (int i = 0; i < M; ++i)
    for (int j = 0; j < M; ++j) Sm[i][j] = Sm[i][j] + Rm[i][j];
  DynMat ycol = zeros(M, 1);
  for (int i = 0; i < M; ++i) ycol[i][0] = y[i];
  bool ok1 = true, ok2 = true;
  const DynMat Siy = chol_solve(Sm, ycol, ok1);
  double nis = y[0] * Siy[0][0];
  for (int i = 1; i < M; ++i) nis = nis + y[i] * Siy[i][0];
  const DynMat X = chol_solve(Sm, transpose(PHt), ok2);
  const bool ok = ok2;  // matches the fixed-size code, where the second solve sets ok
  const DynMat K = transpose(X);

  const double gate = M == 1 ? ep.gate_1 : ep.gate_3;
  const bool pass = (nis <= gate) || !ep.gating || force;
  const bool accept = valid && ok && pass;
  const bool reject = valid && !accept;
  e.nis[sensor] = valid ? (ok ? nis : 1e300) : -1.0;
  e.gated[sensor] = reject;
  e.rej_start[sensor] = reject ? (streak ? e.rej_start[sensor] : K_) : (accept ? -1.0 : e.rej_start[sensor]);
  if (!accept) return false;

  const DynMat dxm = mul(K, ycol);
  const DynMat HP = mul(H, P);
  const DynMat A = sub(P, mul(K, HP));
  const DynMat AHt = mul(A, transpose(H));
  const DynMat KR = mul(K, Rm);
  DynMat Pn = add(sub(A, mul(AHt, transpose(K))), mul(KR, transpose(K)));

  std::vector<double> dx(kNx);
  for (int i = 0; i < kNx; ++i) dx[i] = dxm[i][0];
  const Vec3<double> dth = vec3<double>(dx[DTH], dx[DTH + 1], dx[DTH + 2]);
  for (int i = 0; i < 3; ++i) {
    e.p[i] = e.p[i] + dx[DP + i];
    e.v[i] = e.v[i] + dx[DV + i];
    e.bg[i] = e.bg[i] + dx[DBG + i];
    e.ba[i] = e.ba[i] + dx[DBA + i];
  }
  e.wn = e.wn + dx[DW];
  e.we = e.we + dx[DW + 1];
  put(e.q, normalize(qt(e.q) * qexp(dth)));

  const Mat3<double> G = Mat3<double>::identity() - skew(dth * 0.5);
  for (int j = 0; j < kNx; ++j) {
    double r[3];
    for (int i = 0; i < 3; ++i) r[i] = G(i, 0) * Pn[DTH][j] + G(i, 1) * Pn[DTH + 1][j] + G(i, 2) * Pn[DTH + 2][j];
    for (int i = 0; i < 3; ++i) Pn[DTH + i][j] = r[i];
  }
  for (int j = 0; j < kNx; ++j) {
    double c[3];
    for (int i = 0; i < 3; ++i) c[i] = Pn[j][DTH] * G(i, 0) + Pn[j][DTH + 1] * G(i, 1) + Pn[j][DTH + 2] * G(i, 2);
    for (int i = 0; i < 3; ++i) Pn[j][DTH + i] = c[i];
  }
  symmetrize(Pn);
  for (int i = 0; i < kNx; ++i) Pn[i][i] = vmax(Pn[i][i], 1e-14);
  e.P = Pn;
  return true;
}

void naive_update_all(const SensorParams& sp, const EkfParams& ep, NaiveEkf& e, const SensorSample<double>& z,
                      const UpdateCtx& ctx, bool gps_due, bool baro_due, bool as_due, bool cmp_due) {
  for (int s = 0; s < kNumSensors; ++s) {
    e.nis[s] = -1.0;
    e.gated[s] = false;
  }
  if (gps_due) {
    {
      std::vector<double> y(3);
      for (int i = 0; i < 3; ++i) y[i] = z.gps_pos[i] - e.p[i];
      DynMat H = zeros(3, kNx), R = zeros(3, 3);
      for (int i = 0; i < 3; ++i) H[i][DP + i] = 1.0;
      R[0][0] = sp.sigma_gps_ne * sp.sigma_gps_ne;
      R[1][1] = sp.sigma_gps_ne * sp.sigma_gps_ne;
      R[2][2] = sp.sigma_gps_d * sp.sigma_gps_d;
      naive_update(ep, e, kSensGpsPos, y, H, R, z.gps_valid, ctx);
    }
    {
      std::vector<double> y(3);
      for (int i = 0; i < 3; ++i) y[i] = z.gps_vel[i] - e.v[i];
      DynMat H = zeros(3, kNx), R = zeros(3, 3);
      for (int i = 0; i < 3; ++i) H[i][DV + i] = 1.0;
      for (int i = 0; i < 3; ++i) R[i][i] = sp.sigma_gps_v * sp.sigma_gps_v;
      naive_update(ep, e, kSensGpsVel, y, H, R, z.gps_valid, ctx);
    }
  }
  if (baro_due) {
    std::vector<double> y{z.baro - (-e.p[2])};
    DynMat H = zeros(1, kNx), R = zeros(1, 1);
    H[0][DP + 2] = -1.0;
    R[0][0] = sp.sigma_h * sp.sigma_h;
    naive_update(ep, e, kSensBaro, y, H, R, z.baro_valid, ctx);
  }
  if (as_due) {
    const Vec3<double> vr = vec3<double>(e.v[0] - e.wn, e.v[1] - e.we, e.v[2]);
    const double nr = norm(vr);
    const bool ok = nr >= 1.0;
    const double nd = ok ? nr : 1.0;
    std::vector<double> y{z.airspeed - nr};
    DynMat H = zeros(1, kNx), R = zeros(1, 1);
    for (int i = 0; i < 3; ++i) H[0][DV + i] = vr[i] / nd;
    H[0][DW] = -vr[0] / nd;
    H[0][DW + 1] = -vr[1] / nd;
    const double st = 0.5 * ep.sigma_turb_assumed;
    R[0][0] = sp.sigma_V * sp.sigma_V + st * st;
    naive_update(ep, e, kSensAirspeed, y, H, R, z.airspeed_valid && ok, ctx);
  }
  if (cmp_due) {
    const Euler<double> eu = euler(qt(e.q));
    const double ct = vcos(eu.theta);
    const bool ok = vabs(eu.theta) < ep.compass_max_theta;
    const double cts = ok ? ct : 1.0;
    std::vector<double> y{wrap_pi(z.compass - eu.psi)};
    DynMat H = zeros(1, kNx), R = zeros(1, 1);
    H[0][DTH + 1] = vsin(eu.phi) / cts;
    H[0][DTH + 2] = vcos(eu.phi) / cts;
    R[0][0] = sp.sigma_psi * sp.sigma_psi;
    naive_update(ep, e, kSensCompass, y, H, R, z.compass_valid && ok, ctx);
  }
}

// One scenario as a heap object: the same tick as SimCore<double>, with the naive EKF.
struct NaiveScenario {
  const McSetup* s = nullptr;
  ScenarioParams sp;
  double psi0 = 0, dh = 0, dpsi = 0, dV = 0, sigma_turb = 0;
  FaultSet<double> faults;
  WindModel<double> wind;
  PlantState<double> x;
  ActuatorState<double> act;
  NaiveEkf ekf;
  CtrlState<double> ctrl;
  SensorState<double> sens;
  Metrics<double> met;
  FailLimits lim;
  NormalRng rng_init, rng_turb, rng_sens;
  std::vector<double> nees_samples;  // grows per NEES sample (as a first version would)

  NaiveScenario(const McSetup& setup, std::size_t index) : s(&setup) {
    const SimParams& p = s->p;
    sp = make_scenario(s->master_seed, index, s->sc, p.horizon_s, s->force_cohort);
    wind.shape = DrydenShape::make(p.dryden_L, p.V0, p.sched.dt);
    psi0 = sp.psi0;
    dh = sp.dh;
    dpsi = sp.dpsi;
    dV = sp.dV;
    sigma_turb = sp.sigma_turb;
    faults.set_lane(0, sp);
    set_wind_lane(wind.par, 0, sp);
    rng_init = NormalRng(make_stream(sp.seed, Stream::Init));
    rng_turb = NormalRng(make_stream(sp.seed, Stream::Turb));
    rng_sens = NormalRng(make_stream(sp.seed, Stream::Sens));
    start();
  }

  void start() {
    const SimParams& p = s->p;
    const TrimResult& trim = s->trim;
    x = PlantState<double>{};
    x.p = vec3<double>(0.0, 0.0, -p.h0);
    for (int i = 0; i < 3; ++i) x.vb[i] = trim.state.vb[i] + rng_init.normal();
    Vec3<double> dth{};
    for (int i = 0; i < 3; ++i) dth[i] = (kPi / 180.0) * rng_init.normal();
    x.q = normalize(quat_from_euler<double>(0.0, trim.alpha, psi0) * qexp(dth));
    x.om = Vec3<double>{};
    EkfState<double> e0;
    ekf_init(p.sens, p.ekf, e0, x, rng_init);
    ekf = from_state(e0);
    sens = SensorState<double>{};
    sensors_init(p.sens, sens, rng_sens);
    dryden_init(wind.shape, wind.turb, sigma_turb, rng_turb);
    act = ActuatorState<double>{};
    act.x[kDe] = trim.de;
    act.x[kDt] = trim.dt;
    ctrl_init(ctrl, p.h0, psi0, p.V0, trim.de, trim.dt);
    metrics_init(met);
  }

  void tick(long k) {
    const SimParams& p = s->p;
    const Schedule& sch = p.sched;
    const bool was_term = met.terminated;
    const WindInput<double> W = wind.step(k, sch.dt, rng_turb);
    const ActuatorMods<double> mods = faults.actuator_mods(p.act, k);
    const Surfaces<double> u{actuator_applied(act, mods, kDe), actuator_applied(act, mods, kDa),
                             actuator_applied(act, mods, kDr), actuator_applied(act, mods, kDt)};
    AeroAux<double> aux;
    const PlantDeriv<double> k1 = plant_eval(p.plant, x, u, W, &aux);
    const SensorSample<double> z = sensors_sample(p.sens, sch, sens, faults, x, aux, k, rng_sens);
    const NaiveEkf e_prev = ekf;
    naive_propagate(p.sens, p.ekf, ekf, z.accel, z.gyro, sch.dt);
    naive_update_all(p.sens, p.ekf, ekf, z, UpdateCtx{k, sch.dt}, sch.gps_due(k), sch.baro_due(k),
                     sch.airspeed_due(k), sch.compass_due(k));
    const CtrlState<double> c_prev = ctrl;
    {
      const double t = static_cast<double>(k) * sch.dt;
      CtrlInput<double> ci;
      ci.h = -ekf.p[2];
      ci.vs = -ekf.v[2];
      ci.Va = norm(vec3<double>(ekf.v[0] - ekf.wn, ekf.v[1] - ekf.we, ekf.v[2]));
      ci.att = euler(qt(ekf.q));
      ci.rates = z.gyro - v3(ekf.bg);
      ci.h_cmd = p.h0 + (t >= s->sc.t_dh ? dh : 0.0);
      ci.psi_cmd = wrap_pi(psi0 + (t >= s->sc.t_dpsi ? dpsi : 0.0));
      ci.V_cmd = p.V0 + (t >= s->sc.t_dV ? dV : 0.0);
      ctrl_step(p.ctrl, sch, p.V0, ctrl, ci, k);
    }
    ActuatorState<double> a_next = actuator_step(p.act, act, ctrl.cmd, mods);
    PlantState<double> x_next = plant_rk4(p.plant, x, u, W, k1, sch.dt);
    const EkfState<double> view = to_state(ekf);
    const bool nees_due = k % sch.nees_div == 0;
    MetricsInput<double> mi{&x, &aux, &view, ctrl.h_ref, ctrl.psi_ref, ctrl.V_ref};
    metrics_update(lim, sch.dt, met, mi, k, nees_due);
    if (nees_due) nees_samples.push_back(met.nees_sum);
    if (was_term) {
      x_next = x;
      a_next = act;
      // Freeze the estimator state but keep this tick's NIS/gate bookkeeping, as SimCore does.
      NaiveEkf frozen = e_prev;
      for (int i = 0; i < kNumSensors; ++i) {
        frozen.nis[i] = ekf.nis[i];
        frozen.gated[i] = ekf.gated[i];
        frozen.rej_start[i] = ekf.rej_start[i];
      }
      ekf = frozen;
      ctrl = c_prev;
    }
    x = x_next;
    act = a_next;
  }
};

}  // namespace

std::vector<ScenarioResult> run_naive(const McSetup& s, std::size_t first, std::size_t n, int threads) {
  std::queue<int> work;
  for (std::size_t j = 0; j < n; ++j) work.push(static_cast<int>(first + j));
  std::mutex qm, rm;
  std::vector<ScenarioResult> results;  // push_back without reserve
  const long n_ticks = mc_ticks(s);
  auto worker = [&] {
    for (;;) {
      int id;
      {
        std::lock_guard<std::mutex> lk(qm);
        if (work.empty()) return;
        id = work.front();
        work.pop();
      }
      auto sc = std::make_unique<NaiveScenario>(s, static_cast<std::size_t>(id));
      for (long k = 0; k < n_ticks; ++k) {
        sc->tick(k);
        if (sc->met.terminated) break;
      }
      ScenarioResult r = metrics_result(sc->met, 0);
      stamp_scenario(r, sc->sp);
      {
        std::lock_guard<std::mutex> lk(rm);
        results.push_back(r);
      }
      mc_progress().fetch_add(1, std::memory_order_relaxed);
    }
  };
  mc_progress().store(0);
  std::vector<std::thread> ts;
  for (int t = 0; t < std::max(1, threads); ++t) ts.emplace_back(worker);
  for (auto& t : ts) t.join();
  std::sort(results.begin(), results.end(),
            [](const ScenarioResult& a, const ScenarioResult& b) { return a.scenario_id < b.scenario_id; });
  return results;
}

}  // namespace aero
