// Dryden turbulence with exact discretization.
//   u: Ornstein-Uhlenbeck / exact AR(1) with stationary variance sigma^2.
//   v, w: (1 + sqrt(3) tau s) / (1 + tau s)^2 as two cascaded lags, discretized
//         exactly (Phi, Van Loan Qd), scaled so the output variance is sigma^2.
// The shaping constants depend only on (L, V0, dt), which are common to all
// lanes; sigma is per lane and enters as a linear gain.
#pragma once

#include <cmath>

#include "aero/core/fixed_math.hpp"
#include "aero/core/rng.hpp"

namespace aero {

namespace dryden_detail {

// exp(M) for a small dense matrix: scaling and squaring with a Taylor series (setup only).
template <int N>
Mat<double, N, N> expm(const Mat<double, N, N>& M) {
  double nrm = 0;
  for (int i = 0; i < N; ++i) {
    double r = 0;
    for (int j = 0; j < N; ++j) r += std::fabs(M(i, j));
    nrm = std::fmax(nrm, r);
  }
  int s = 0;
  while (nrm > 0.5) {
    nrm *= 0.5;
    ++s;
  }
  const Mat<double, N, N> A = M * std::ldexp(1.0, -s);
  Mat<double, N, N> E = Mat<double, N, N>::identity(), term = Mat<double, N, N>::identity();
  for (int k = 1; k <= 20; ++k) {
    term = (term * A) * (1.0 / k);
    E += term;
  }
  for (int i = 0; i < s; ++i) E = E * E;
  return E;
}

}  // namespace dryden_detail

// Shaping constants shared by all lanes.
struct DrydenShape {
  double tau = 0, d = 0;
  double a_u = 0, b_u = 0;          // u: x' = a x + b eps  (unit sigma)
  Mat<double, 2, 2> Phi{};          // v/w state transition
  Mat<double, 2, 2> Qd{};           // v/w discrete process noise (unit-intensity input)
  Mat<double, 2, 2> Lq{};           // chol(Qd)
  Mat<double, 2, 2> Pinf{};         // stationary state covariance
  Mat<double, 2, 2> Lp{};           // chol(Pinf)
  double c[2] = {1.7320508075688772, 1.0 - 1.7320508075688772};
  double g1 = 0;                    // 1 / sqrt(c^T Pinf c): output gain per unit sigma

  static Mat<double, 2, 2> chol2(const Mat<double, 2, 2>& A) {
    Mat<double, 2, 2> L{};
    L(0, 0) = std::sqrt(A(0, 0));
    L(1, 0) = A(1, 0) / L(0, 0);
    L(1, 1) = std::sqrt(A(1, 1) - L(1, 0) * L(1, 0));
    return L;
  }

  static DrydenShape make(double L, double V0, double dt) {
    DrydenShape s;
    s.tau = L / V0;
    s.d = dt / s.tau;
    s.a_u = std::exp(-s.d);
    s.b_u = std::sqrt(1.0 - s.a_u * s.a_u);
    // Continuous system: y1' = (-y1 + wn)/tau, y2' = (-y2 + y1)/tau.
    Mat<double, 2, 2> A{};
    A(0, 0) = -1.0 / s.tau;
    A(1, 0) = 1.0 / s.tau;
    A(1, 1) = -1.0 / s.tau;
    Mat<double, 2, 1> B{};
    B(0, 0) = 1.0 / s.tau;
    // Van Loan: exp([[-A, B B^T], [0, A^T]] dt) = [[., E12], [0, E22]];
    // Phi = E22^T, Qd = Phi * E12.
    Mat<double, 4, 4> M{};
    const auto BBt = B * transpose(B);
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 2; ++j) {
        M(i, j) = -A(i, j) * dt;
        M(i, j + 2) = BBt(i, j) * dt;
        M(i + 2, j + 2) = A(j, i) * dt;
      }
    const auto E = dryden_detail::expm(M);
    Mat<double, 2, 2> E12, E22;
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 2; ++j) {
        E12(i, j) = E(i, j + 2);
        E22(i, j) = E(i + 2, j + 2);
      }
    s.Phi = transpose(E22);
    s.Qd = s.Phi * E12;
    s.Qd(0, 1) = s.Qd(1, 0) = 0.5 * (s.Qd(0, 1) + s.Qd(1, 0));
    s.Lq = chol2(s.Qd);
    // Discrete Lyapunov P = Phi P Phi^T + Qd by Smith doubling.
    Mat<double, 2, 2> P = s.Qd, Ak = s.Phi;
    for (int it = 0; it < 64; ++it) {
      P = P + Ak * P * transpose(Ak);
      Ak = Ak * Ak;
    }
    s.Pinf = P;
    s.Lp = chol2(P);
    const double var = s.c[0] * s.c[0] * P(0, 0) + 2 * s.c[0] * s.c[1] * P(0, 1) + s.c[1] * s.c[1] * P(1, 1);
    s.g1 = 1.0 / std::sqrt(var);
    return s;
  }
};

template <class S>
struct DrydenState {
  S xu{};
  S yv[2]{}, yw[2]{};
  S sigma{};  // per-lane intensity, m/s
};

// Stationary initialization: draws 5 normals (u, v1, v2, w1, w2) from `rng`.
template <class S, class Rng>
inline void dryden_init(const DrydenShape& sh, DrydenState<S>& st, const S& sigma, Rng& rng) noexcept {
  st.sigma = sigma;
  const S e0 = rng.normal(), e1 = rng.normal(), e2 = rng.normal(), e3 = rng.normal(), e4 = rng.normal();
  st.xu = sigma * e0;
  st.yv[0] = S(sh.Lp(0, 0)) * e1;
  st.yv[1] = S(sh.Lp(1, 0)) * e1 + S(sh.Lp(1, 1)) * e2;
  st.yw[0] = S(sh.Lp(0, 0)) * e3;
  st.yw[1] = S(sh.Lp(1, 0)) * e3 + S(sh.Lp(1, 1)) * e4;
}

// One tick; always draws exactly 5 normals. Returns the body-axis gust vector.
template <class S, class Rng>
inline Vec3<S> dryden_step(const DrydenShape& sh, DrydenState<S>& st, Rng& rng) noexcept {
  const S e0 = rng.normal(), e1 = rng.normal(), e2 = rng.normal(), e3 = rng.normal(), e4 = rng.normal();
  st.xu = S(sh.a_u) * st.xu + st.sigma * S(sh.b_u) * e0;
  auto adv = [&](S y[2], const S& n1, const S& n2) {
    const S y0 = S(sh.Phi(0, 0)) * y[0] + S(sh.Phi(0, 1)) * y[1] + S(sh.Lq(0, 0)) * n1;
    const S y1 = S(sh.Phi(1, 0)) * y[0] + S(sh.Phi(1, 1)) * y[1] + S(sh.Lq(1, 0)) * n1 + S(sh.Lq(1, 1)) * n2;
    y[0] = y0;
    y[1] = y1;
  };
  adv(st.yv, e1, e2);
  adv(st.yw, e3, e4);
  const S gv = st.sigma * S(sh.g1) * (S(sh.c[0]) * st.yv[0] + S(sh.c[1]) * st.yv[1]);
  const S gw = st.sigma * S(sh.g1) * (S(sh.c[0]) * st.yw[0] + S(sh.c[1]) * st.yw[1]);
  return vec3<S>(st.xu, gv, gw);
}

// Current output without advancing.
template <class S>
inline Vec3<S> dryden_output(const DrydenShape& sh, const DrydenState<S>& st) noexcept {
  const S gv = st.sigma * S(sh.g1) * (S(sh.c[0]) * st.yv[0] + S(sh.c[1]) * st.yv[1]);
  const S gw = st.sigma * S(sh.g1) * (S(sh.c[0]) * st.yw[0] + S(sh.c[1]) * st.yw[1]);
  return vec3<S>(st.xu, gv, gw);
}

}  // namespace aero
