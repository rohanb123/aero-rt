// Level-flight trim. Setup only (scalar double, may allocate, may be slow).
// Unknowns (alpha, de, dt); residuals (udot, wdot, qdot) at Va = V0, h = h0, wings
// level, flight-path angle 0 (theta = alpha), still air. Damped Newton with a
// central finite-difference 3x3 Jacobian.
#pragma once

#include <cmath>

#include "aero/sim/plant.hpp"

namespace aero {

struct TrimResult {
  bool converged = false;
  int iterations = 0;
  double alpha = 0, de = 0, dt = 0;
  double residual_norm = 0;
  PlantState<double> state{};
  Surfaces<double> surfaces{};
};

inline PlantState<double> trim_state(double V0, double h0, double psi0, double alpha) noexcept {
  PlantState<double> x;
  x.p = vec3<double>(0.0, 0.0, -h0);
  x.vb = vec3<double>(V0 * std::cos(alpha), 0.0, V0 * std::sin(alpha));
  x.q = quat_from_euler<double>(0.0, alpha, psi0);
  x.om = vec3<double>(0.0, 0.0, 0.0);
  return x;
}

inline Vec3<double> trim_residual(const PlantParams& P, double V0, double h0, const double z[3]) noexcept {
  const PlantState<double> x = trim_state(V0, h0, 0.0, z[0]);
  const Surfaces<double> u{z[1], 0.0, 0.0, z[2]};
  const PlantDeriv<double> d = plant_eval(P, x, u, WindInput<double>{});
  return vec3<double>(d.vbdot[0], d.vbdot[2], d.omdot[1]);
}

inline TrimResult trim_level(const PlantParams& P, double V0, double h0, double psi0 = 0.0, double tol = 1e-10,
                             int max_iter = 50) {
  double z[3] = {0.02, 0.0, 0.5};
  TrimResult res;
  auto rnorm = [](const Vec3<double>& r) { return std::sqrt(dot(r, r)); };
  Vec3<double> r = trim_residual(P, V0, h0, z);
  for (int it = 0; it < max_iter; ++it) {
    res.iterations = it;
    if (rnorm(r) < tol) {
      res.converged = true;
      break;
    }
    Mat3<double> J{};
    for (int j = 0; j < 3; ++j) {
      const double hstep = 1e-7;
      double zp[3] = {z[0], z[1], z[2]}, zm[3] = {z[0], z[1], z[2]};
      zp[j] += hstep;
      zm[j] -= hstep;
      const Vec3<double> rp = trim_residual(P, V0, h0, zp), rm = trim_residual(P, V0, h0, zm);
      for (int i = 0; i < 3; ++i) J(i, j) = (rp[i] - rm[i]) / (2 * hstep);
    }
    // Solve J dz = -r by Gaussian elimination with partial pivoting (3x3).
    double A[3][4];
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) A[i][j] = J(i, j);
      A[i][3] = -r[i];
    }
    for (int c = 0; c < 3; ++c) {
      int piv = c;
      for (int i = c + 1; i < 3; ++i)
        if (std::fabs(A[i][c]) > std::fabs(A[piv][c])) piv = i;
      for (int j = 0; j < 4; ++j) std::swap(A[c][j], A[piv][j]);
      for (int i = c + 1; i < 3; ++i) {
        const double f = A[i][c] / A[c][c];
        for (int j = c; j < 4; ++j) A[i][j] -= f * A[c][j];
      }
    }
    double dz[3];
    for (int i = 2; i >= 0; --i) {
      double s = A[i][3];
      for (int j = i + 1; j < 3; ++j) s -= A[i][j] * dz[j];
      dz[i] = s / A[i][i];
    }
    // Damping: backtrack until the residual decreases.
    double lam = 1.0;
    Vec3<double> rn{};
    double zn[3];
    for (int k = 0; k < 30; ++k) {
      for (int i = 0; i < 3; ++i) zn[i] = z[i] + lam * dz[i];
      rn = trim_residual(P, V0, h0, zn);
      if (rnorm(rn) < rnorm(r)) break;
      lam *= 0.5;
    }
    for (int i = 0; i < 3; ++i) z[i] = zn[i];
    r = rn;
  }
  if (!res.converged && rnorm(r) < tol) res.converged = true;
  res.alpha = z[0];
  res.de = z[1];
  res.dt = z[2];
  res.residual_norm = rnorm(r);
  res.state = trim_state(V0, h0, psi0, z[0]);
  res.surfaces = Surfaces<double>{z[1], 0.0, 0.0, z[2]};
  return res;
}

}  // namespace aero
