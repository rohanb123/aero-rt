// 17-state error-state EKF (ESKF).
//   Nominal: p, v (NED), q (body->NED), bg, ba, wind (north, east).
//   Error:   [dp(3), dv(3), dtheta(3), dbg(3), dba(3), dw(2)], local attitude error
//            q_true = q_hat (x) Exp(dtheta).
// Propagation: dense (F P F^T, plain i-j-k loops) or structured (block-sparse A);
// both use F = I + A dt. Updates: Cholesky solve of S (M = 1 or 3), NIS gating,
// Joseph-form covariance update, injection, ESKF reset, symmetrize, diagonal clamp.
#pragma once

#include "aero/core/fixed_math.hpp"
#include "aero/sim/aircraft.hpp"
#include "aero/sim/params.hpp"
#include "aero/sim/sensors.hpp"

namespace aero {

inline constexpr int kNx = 17;
inline constexpr int DP = 0, DV = 3, DTH = 6, DBG = 9, DBA = 12, DW = 15;

template <class S>
using Cov = Mat<S, kNx, kNx>;

template <class S>
struct EkfState {
  Vec3<S> p{}, v{};
  Quat<S> q = Quat<S>::identity();
  Vec3<S> bg{}, ba{};
  S wn{}, we{};
  Cov<S> P{};
  // Per-sensor bookkeeping (GPS pos, GPS vel, baro, airspeed, compass).
  S nis[kNumSensors]{};               // NIS of this tick's update, -1 if none
  MaskOf<S> gated[kNumSensors]{};     // update rejected by the gate this tick
  S rej_start[kNumSensors]{};         // tick at which the current rejection streak began, -1 if none
};

// The 18 logged estimator outputs: q[4], p[3], v[3], bg[3], ba[3], wind[2].
template <class S>
inline void ekf_output18(const EkfState<S>& e, S out[18]) noexcept {
  out[0] = e.q.w; out[1] = e.q.x; out[2] = e.q.y; out[3] = e.q.z;
  for (int i = 0; i < 3; ++i) {
    out[4 + i] = e.p[i];
    out[7 + i] = e.v[i];
    out[10 + i] = e.bg[i];
    out[13 + i] = e.ba[i];
  }
  out[16] = e.wn;
  out[17] = e.we;
}

namespace ekf_detail {

template <class S>
inline void set_block3(Cov<S>& A, int r, int c, const Mat3<S>& B) noexcept {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) A(r + i, c + j) = B(i, j);
}

// Y = A X for the block-sparse error-state A (already scaled by dt):
//   A[DP,DV] = I dt, A[DV,DTH] = Ma, A[DV,DBA] = Mb, A[DTH,DTH] = Mc, A[DTH,DBG] = -I dt.
// Only rows DP..DTH (0-8) of A X are nonzero, so the result is the 9 x 17 top block.
// `X(r, j)` is any accessor for the 17 x 17 operand.
template <class S>
using Top9 = Mat<S, 9, kNx>;
template <class S, class XFn>
inline Top9<S> apply_A(const XFn& X, const S& dt, const Mat3<S>& Ma, const Mat3<S>& Mb,
                       const Mat3<S>& Mc) noexcept {
  Top9<S> Y;
  for (int j = 0; j < kNx; ++j) {
    for (int i = 0; i < 3; ++i) {
      Y(DP + i, j) = X(DV + i, j) * dt;
      Y(DV + i, j) = Ma(i, 0) * X(DTH + 0, j) + Ma(i, 1) * X(DTH + 1, j) + Ma(i, 2) * X(DTH + 2, j) +
                     (Mb(i, 0) * X(DBA + 0, j) + Mb(i, 1) * X(DBA + 1, j) + Mb(i, 2) * X(DBA + 2, j));
      Y(DTH + i, j) = Mc(i, 0) * X(DTH + 0, j) + Mc(i, 1) * X(DTH + 1, j) + Mc(i, 2) * X(DTH + 2, j) -
                      X(DBG + i, j) * dt;
    }
  }
  return Y;
}

}  // namespace ekf_detail

// Continuous error-state dynamics matrix A (d dx/dt = A dx). Nonzero blocks:
//   A[DP,DV] = I, A[DV,DTH] = -R [a_c]x, A[DV,DBA] = -R, A[DTH,DTH] = -[w_c]x, A[DTH,DBG] = -I.
template <class S>
inline Cov<S> ekf_A_continuous(const Mat3<S>& R, const Vec3<S>& a_c, const Vec3<S>& w_c) noexcept {
  Cov<S> A{};
  const Mat3<S> Ma = -(R * skew(a_c));
  const Mat3<S> Mb = -R;
  const Mat3<S> Mc = -skew(w_c);
  for (int i = 0; i < 3; ++i) {
    A(DP + i, DV + i) = S(1.0);
    A(DTH + i, DBG + i) = S(-1.0);
    for (int j = 0; j < 3; ++j) {
      A(DV + i, DTH + j) = Ma(i, j);
      A(DV + i, DBA + j) = Mb(i, j);
      A(DTH + i, DTH + j) = Mc(i, j);
    }
  }
  return A;
}

template <class S>
inline void ekf_process_noise_diag(const SensorParams& sp, const EkfParams& ep, double dt, S q[kNx]) noexcept {
  const double va = ep.f_a * sp.sigma_a * dt, vg = ep.f_g * sp.sigma_g * dt;
  for (int i = 0; i < 3; ++i) {
    q[DP + i] = S(0.0);
    q[DV + i] = S(va * va);
    q[DTH + i] = S(vg * vg);
    q[DBG + i] = S(sp.sigma_bg * sp.sigma_bg * dt);
    q[DBA + i] = S(sp.sigma_ba * sp.sigma_ba * dt);
  }
  q[DW] = q[DW + 1] = S(ep.sigma_w * ep.sigma_w * dt);
}

// Nominal + covariance propagation with one IMU sample over dt.
template <class S>
inline void ekf_propagate(const SensorParams& sp, const EkfParams& ep, EkfState<S>& e, const Vec3<S>& a_m,
                          const Vec3<S>& w_m, double dt_) noexcept {
  const S dt(dt_);
  const Vec3<S> a_c = a_m - e.ba;
  const Vec3<S> w_c = w_m - e.bg;
  const Mat3<S> R = dcm(e.q);
  const Vec3<S> acc = R * a_c + vec3<S>(S(0.0), S(0.0), S(kG));
  e.p = e.p + e.v * dt + acc * (S(0.5) * dt * dt);
  e.v = e.v + acc * dt;
  e.q = normalize(e.q * qexp(w_c * dt));

  const Mat3<S> Ma = (-(R * skew(a_c))) * dt;  // A[DV,DTH] dt
  const Mat3<S> Mb = (-R) * dt;                // A[DV,DBA] dt
  const Mat3<S> Mc = (-skew(w_c)) * dt;        // A[DTH,DTH] dt
  S qd[kNx];
  ekf_process_noise_diag<S>(sp, ep, dt_, qd);

  if (ep.prop == EkfProp::Dense) {
    const Cov<S> A = ekf_A_continuous(R, a_c, w_c);
    Cov<S> F = Cov<S>::identity();
    for (int i = 0; i < kNx * kNx; ++i) F.a[i] = F.a[i] + A.a[i] * dt;
    const Cov<S> FP = F * e.P;
    Cov<S> Pn = FP * transpose(F);
    for (int i = 0; i < kNx; ++i) Pn(i, i) = Pn(i, i) + qd[i];
    symmetrize(Pn);  // F P F^T is symmetric only up to rounding
    e.P = Pn;
  } else {
    // P' = P + A P + (A P)^T + A (A P)^T + Q   (= (I + A) P (I + A)^T + Q for symmetric P).
    // B = A P and C = A B^T are zero below row 9; those entries are the literal +0.0 the
    // full 17 x 17 form adds, so the result is bit-identical to it. Updated in place.
    const ekf_detail::Top9<S> B = ekf_detail::apply_A([&](int r, int c) { return e.P(r, c); }, dt, Ma, Mb, Mc);
    const ekf_detail::Top9<S> C =
        ekf_detail::apply_A([&](int r, int c) { return c < 9 ? B(c, r) : S(0.0); }, dt, Ma, Mb, Mc);
    for (int i = 0; i < kNx; ++i)
      for (int j = 0; j < kNx; ++j) {
        const S bij = i < 9 ? B(i, j) : S(0.0);
        const S bji = j < 9 ? B(j, i) : S(0.0);
        const S cij = i < 9 ? C(i, j) : S(0.0);
        e.P(i, j) = ((e.P(i, j) + bij) + bji) + cij;
      }
    for (int i = 0; i < kNx; ++i) e.P(i, i) = e.P(i, i) + qd[i];
    symmetrize(e.P);  // F P F^T is symmetric only up to rounding
  }
}

struct UpdateCtx {
  long k;
  double dt;
};

// Generic measurement update with innovation y, Jacobian H (w.r.t. error state), noise R.
// Returns the per-lane "accepted" mask.
template <class S, int M>
inline MaskOf<S> ekf_update(const EkfParams& ep, EkfState<S>& e, int sensor, const Vec<S, M>& y,
                            const Mat<S, M, kNx>& H, const Mat<S, M, M>& Rm, const MaskOf<S>& valid,
                            const UpdateCtx& ctx) noexcept {
  const S K_(static_cast<double>(ctx.k));
  e.nis[sensor] = S(-1.0);
  e.gated[sensor] = mask_all<S>(false);
  if (!any(valid)) return mask_all<S>(false);

  // Lockout recovery: after a long rejection streak, inflate P along H by the innovation.
  const MaskOf<S> streak = e.rej_start[sensor] >= S(0.0);
  const MaskOf<S> force =
      mask_all<S>(ep.recover) & valid & streak &
      ((K_ - e.rej_start[sensor]) * S(ctx.dt) >= S(ep.recover_timeout_s));
  // P is e.P unless recovery inflates it (copy only then).
  Cov<S> Pf;
  const bool inflate = ep.recover && any(force);
  if (inflate) {
    Pf = e.P;
    for (int a = 0; a < kNx; ++a)
      for (int b = 0; b < kNx; ++b) {
        S add(0.0);
        for (int m = 0; m < M; ++m) add = add + H(m, a) * (y[m] * y[m]) * H(m, b);
        Pf(a, b) = Pf(a, b) + select(force, add, S(0.0));
      }
  }
  const Cov<S>& P = inflate ? Pf : e.P;

  const Mat<S, kNx, M> PHt = P * transpose(H);
  Mat<S, M, M> Sm = H * PHt;
  for (int i = 0; i < M * M; ++i) Sm.a[i] = Sm.a[i] + Rm.a[i];
  MaskOf<S> ok;
  const Vec<S, M> Siy = chol_solve(Sm, y, ok);
  const S nis = dotn(y, Siy);
  const Mat<S, M, kNx> X = chol_solve(Sm, transpose(PHt), ok);  // S^-1 (P H^T)^T
  const Mat<S, kNx, M> K = transpose(X);

  const double gate = M == 1 ? ep.gate_1 : ep.gate_3;
  const MaskOf<S> pass = (nis <= S(gate)) | mask_all<S>(!ep.gating) | force;
  const MaskOf<S> accept = valid & ok & pass;
  const MaskOf<S> reject = valid & !accept;
  e.nis[sensor] = select(valid, select(ok, nis, S(1e300)), S(-1.0));
  e.gated[sensor] = reject;
  e.rej_start[sensor] = select(reject, select(streak, e.rej_start[sensor], K_), select(accept, S(-1.0), e.rej_start[sensor]));
  if (!any(accept)) return accept;

  // dx = K y
  Vec<S, kNx> dx = K * y;
  // Joseph form: P' = (I - K H) P (I - K H)^T + K R K^T, computed as
  //   A = P - K (H P);  P' = A - (A H^T) K^T + K R K^T.
  // Written out elementwise into one buffer, in the same operation order as
  //   A = P - K * HP;  Pn = (A - AHt * K^T) + KR * K^T   (plain i-j-k products).
  const Mat<S, M, kNx> HP = H * P;
  Cov<S> Pn;
  for (int a = 0; a < kNx; ++a)
    for (int b = 0; b < kNx; ++b) {
      S acc = K(a, 0) * HP(0, b);
      for (int m = 1; m < M; ++m) acc = acc + K(a, m) * HP(m, b);
      Pn(a, b) = P(a, b) - acc;
    }
  const Mat<S, kNx, M> AHt = Pn * transpose(H);
  const Mat<S, kNx, M> KR = K * Rm;
  for (int a = 0; a < kNx; ++a)
    for (int b = 0; b < kNx; ++b) {
      S x = AHt(a, 0) * K(b, 0);
      S z = KR(a, 0) * K(b, 0);
      for (int m = 1; m < M; ++m) {
        x = x + AHt(a, m) * K(b, m);
        z = z + KR(a, m) * K(b, m);
      }
      Pn(a, b) = (Pn(a, b) - x) + z;
    }

  // Inject into the nominal state (committed per lane below).
  const Vec3<S> dth = vec3<S>(dx[DTH], dx[DTH + 1], dx[DTH + 2]);
  Vec3<S> np, nv, nbg, nba;
  for (int i = 0; i < 3; ++i) {
    np[i] = e.p[i] + dx[DP + i];
    nv[i] = e.v[i] + dx[DV + i];
    nbg[i] = e.bg[i] + dx[DBG + i];
    nba[i] = e.ba[i] + dx[DBA + i];
  }
  const S nwn = e.wn + dx[DW];
  const S nwe = e.we + dx[DW + 1];
  const Quat<S> nq = normalize(e.q * qexp(dth));

  // ESKF reset: P <- G P G^T with G = I - [0.5 dtheta]x on the attitude block.
  const Mat3<S> G = Mat3<S>::identity() - skew(dth * S(0.5));
  for (int j = 0; j < kNx; ++j) {  // rows
    S r[3];
    for (int i = 0; i < 3; ++i) r[i] = G(i, 0) * Pn(DTH, j) + G(i, 1) * Pn(DTH + 1, j) + G(i, 2) * Pn(DTH + 2, j);
    for (int i = 0; i < 3; ++i) Pn(DTH + i, j) = r[i];
  }
  for (int j = 0; j < kNx; ++j) {  // columns
    S c[3];
    for (int i = 0; i < 3; ++i) c[i] = Pn(j, DTH) * G(i, 0) + Pn(j, DTH + 1) * G(i, 1) + Pn(j, DTH + 2) * G(i, 2);
    for (int i = 0; i < 3; ++i) Pn(j, DTH + i) = c[i];
  }
  symmetrize(Pn);
  for (int i = 0; i < kNx; ++i) Pn(i, i) = vmax(Pn(i, i), S(1e-14));

  // Commit accepted lanes only.
  e.p = select_mat(accept, np, e.p);
  e.v = select_mat(accept, nv, e.v);
  e.bg = select_mat(accept, nbg, e.bg);
  e.ba = select_mat(accept, nba, e.ba);
  e.wn = select(accept, nwn, e.wn);
  e.we = select(accept, nwe, e.we);
  e.q = select_quat(accept, nq, e.q);
  select_into(accept, Pn, e.P);
  return accept;
}

// Aiding updates in the fixed order GPS position, GPS velocity, baro, airspeed, compass.
template <class S>
inline void ekf_update_all(const SensorParams& sp, const EkfParams& ep, EkfState<S>& e, const SensorSample<S>& z,
                           const UpdateCtx& ctx, bool gps_due, bool baro_due, bool as_due, bool cmp_due) noexcept {
  for (int s = 0; s < kNumSensors; ++s) {
    e.nis[s] = S(-1.0);
    e.gated[s] = mask_all<S>(false);
  }
  if (gps_due) {
    {  // GPS position
      Vec3<S> y = z.gps_pos - e.p;
      Mat<S, 3, kNx> H{};
      for (int i = 0; i < 3; ++i) H(i, DP + i) = S(1.0);
      Mat3<S> R{};
      R(0, 0) = S(sp.sigma_gps_ne * sp.sigma_gps_ne);
      R(1, 1) = S(sp.sigma_gps_ne * sp.sigma_gps_ne);
      R(2, 2) = S(sp.sigma_gps_d * sp.sigma_gps_d);
      ekf_update<S, 3>(ep, e, kSensGpsPos, y, H, R, z.gps_valid, ctx);
    }
    {  // GPS velocity
      Vec3<S> y = z.gps_vel - e.v;
      Mat<S, 3, kNx> H{};
      for (int i = 0; i < 3; ++i) H(i, DV + i) = S(1.0);
      Mat3<S> R{};
      for (int i = 0; i < 3; ++i) R(i, i) = S(sp.sigma_gps_v * sp.sigma_gps_v);
      ekf_update<S, 3>(ep, e, kSensGpsVel, y, H, R, z.gps_valid, ctx);
    }
  }
  if (baro_due) {
    Vec<S, 1> y{};
    y[0] = z.baro - (-e.p[2]);
    Mat<S, 1, kNx> H{};
    H(0, DP + 2) = S(-1.0);
    Mat<S, 1, 1> R{};
    R(0, 0) = S(sp.sigma_h * sp.sigma_h);
    ekf_update<S, 1>(ep, e, kSensBaro, y, H, R, z.baro_valid, ctx);
  }
  if (as_due) {
    const Vec3<S> vr = vec3<S>(e.v[0] - e.wn, e.v[1] - e.we, e.v[2]);
    const S nr = norm(vr);
    const MaskOf<S> ok = nr >= S(1.0);
    const S nd = select(ok, nr, S(1.0));
    Vec<S, 1> y{};
    y[0] = z.airspeed - nr;
    Mat<S, 1, kNx> H{};
    for (int i = 0; i < 3; ++i) H(0, DV + i) = vr[i] / nd;
    H(0, DW) = -vr[0] / nd;
    H(0, DW + 1) = -vr[1] / nd;
    Mat<S, 1, 1> R{};
    const double st = 0.5 * ep.sigma_turb_assumed;
    R(0, 0) = S(sp.sigma_V * sp.sigma_V + st * st);
    ekf_update<S, 1>(ep, e, kSensAirspeed, y, H, R, z.airspeed_valid & ok, ctx);
  }
  if (cmp_due) {
    const Euler<S> eu = euler(e.q);
    const S ct = vcos(eu.theta);
    const MaskOf<S> ok = vabs(eu.theta) < S(ep.compass_max_theta);
    const S cts = select(ok, ct, S(1.0));
    Vec<S, 1> y{};
    y[0] = wrap_pi(z.compass - eu.psi);
    Mat<S, 1, kNx> H{};
    H(0, DTH + 1) = vsin(eu.phi) / cts;
    H(0, DTH + 2) = vcos(eu.phi) / cts;
    Mat<S, 1, 1> R{};
    R(0, 0) = S(sp.sigma_psi * sp.sigma_psi);
    ekf_update<S, 1>(ep, e, kSensCompass, y, H, R, z.compass_valid & ok, ctx);
  }
}

// Initialization from truth plus a perturbation drawn from the init stream:
// position (3), velocity (3), attitude (3), in that order.
template <class S, class Rng>
inline void ekf_init(const SensorParams& sp, const EkfParams& ep, EkfState<S>& e, const PlantState<S>& truth,
                     Rng& rng) noexcept {
  const Vec3<S> v_ned = dcm(truth.q) * truth.vb;
  for (int i = 0; i < 3; ++i) e.p[i] = truth.p[i] + S(ep.init_pos) * rng.normal();
  for (int i = 0; i < 3; ++i) e.v[i] = v_ned[i] + S(ep.init_vel) * rng.normal();
  Vec3<S> dth0{};
  for (int i = 0; i < 3; ++i) dth0[i] = S(ep.init_att) * rng.normal();
  e.q = normalize(truth.q * qexp(-dth0));  // q_true = q_hat (x) Exp(dth0)
  e.bg = Vec3<S>{};
  e.ba = Vec3<S>{};
  e.wn = e.we = S(0.0);
  e.P = Cov<S>{};
  for (int i = 0; i < 3; ++i) {
    e.P(DP + i, DP + i) = S(ep.init_pos * ep.init_pos);
    e.P(DV + i, DV + i) = S(ep.init_vel * ep.init_vel);
    e.P(DTH + i, DTH + i) = S(ep.init_att * ep.init_att);
    e.P(DBG + i, DBG + i) = S(sp.bg0 * sp.bg0);
    e.P(DBA + i, DBA + i) = S(sp.ba0 * sp.ba0);
  }
  e.P(DW, DW) = e.P(DW + 1, DW + 1) = S(ep.init_wind * ep.init_wind);
  for (int s = 0; s < kNumSensors; ++s) {
    e.nis[s] = S(-1.0);
    e.gated[s] = mask_all<S>(false);
    e.rej_start[s] = S(-1.0);
  }
}

// Attitude error vector between estimate and truth (small-angle log map).
template <class S>
inline Vec3<S> ekf_att_error(const Quat<S>& q_hat, const Quat<S>& q_true) noexcept {
  return qlog(conj(q_hat) * q_true);
}

}  // namespace aero
