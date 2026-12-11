// 6-DOF rigid-body plant with quaternion attitude and RK4.
//   State: p (NED, m), vb (body, m/s), q (body->NED), om = [p, q, r] (body, rad/s).
//   Controls and wind are held constant over a step (zero-order hold).
#pragma once

#include "aero/core/fixed_math.hpp"
#include "aero/sim/aircraft.hpp"
#include "aero/sim/atmosphere.hpp"

namespace aero {

template <class S>
struct PlantState {
  Vec3<S> p{};
  Vec3<S> vb{};
  Quat<S> q = Quat<S>::identity();
  Vec3<S> om{};
};

template <class S>
struct PlantDeriv {
  Vec3<S> pdot{};
  Vec3<S> vbdot{};
  Quat<S> qdot{};
  Vec3<S> omdot{};
};

// Surface positions as applied to the plant (after actuator gain).
template <class S>
struct Surfaces {
  S de{}, da{}, dr{}, dt{};
};

template <class S>
struct WindInput {
  Vec3<S> mean_ned{};  // deterministic mean wind (incl. shear), NED
  Vec3<S> gust_b{};    // Dryden turbulence, body axes
};

// Auxiliary outputs of one evaluation (for sensors, metrics, tests).
template <class S>
struct AeroAux {
  S alpha{}, beta{}, Va{}, qbar{}, CL{};
  Vec3<S> f_b{};  // specific force, body frame (aero + thrust) / m
  Vec3<S> M_b{};  // body moments
};

struct PlantParams {
  AircraftParams ac{};
  bool vacuum = false;  // disables aerodynamics and thrust (invariant tests)
};

// Lift coefficient with the crude symmetric stall model (select-based).
template <class S>
inline S lift_coeff(const AeroCoeffs& c, const S& alpha, const S& qhat, const S& de) noexcept {
  const S rest = S(c.CLq) * qhat + S(c.CLde) * de;
  const S CL_lin = S(c.CL0) + S(c.CLa) * alpha + rest;
  const S CL_pos = vmax(S(c.CL0) + S(c.CLa * c.alpha_s) + rest - S(c.k_post) * (alpha - S(c.alpha_s)),
                        S(c.CL_floor));
  const S CL_neg = vmin(S(c.CL0) - S(c.CLa * c.alpha_s) + rest - S(c.k_post) * (alpha + S(c.alpha_s)),
                        S(-c.CL_floor));
  return select(alpha > S(c.alpha_s), CL_pos, select(alpha < S(-c.alpha_s), CL_neg, CL_lin));
}

template <class S>
inline PlantDeriv<S> plant_eval(const PlantParams& P, const PlantState<S>& x, const Surfaces<S>& u,
                                const WindInput<S>& w, AeroAux<S>* aux = nullptr) noexcept {
  const AircraftParams& ac = P.ac;
  const AeroCoeffs& c = ac.aero;
  const Mat3<S> R = dcm(x.q);
  const Mat3<S> Rt = transpose(R);

  Vec3<S> F{};  // body force excluding gravity
  Vec3<S> M{};
  AeroAux<S> a{};

  if (!P.vacuum) {
    const Vec3<S> wind_b = Rt * w.mean_ned + w.gust_b;
    const Vec3<S> va = x.vb - wind_b;
    const S Va = vmax(norm(va), S(ac.Va_floor));
    const S alpha = vatan2(va[2], va[0]);
    const S beta = vasin(clamp(va[1] / Va, S(-1.0), S(1.0)));
    const S rho = isa_density(-x.p[2]);
    const S qbar = S(0.5) * rho * Va * Va;
    const S phat = x.om[0] * S(ac.b) / (S(2.0) * Va);
    const S qhat = x.om[1] * S(ac.cbar) / (S(2.0) * Va);
    const S rhat = x.om[2] * S(ac.b) / (S(2.0) * Va);

    const S CL = lift_coeff(c, alpha, qhat, u.de);
    const S abs_a = vabs(alpha);
    const S s_st = vsin(abs_a - S(c.alpha_s));
    const S CD_stall = select(abs_a > S(c.alpha_s), S(c.CD_stall_k) * s_st * s_st, S(0.0));
    const S CD = S(c.CD0) + S(c.K) * CL * CL + CD_stall;
    const S CY = S(c.CYb) * beta + (S(c.CYp) * phat + S(c.CYr) * rhat) + S(c.CY_dr) * u.dr;
    const S Cl = S(c.Clb) * beta + S(c.Clp) * phat + S(c.Clr) * rhat + S(c.Cl_da) * u.da + S(c.Cl_dr) * u.dr;
    const S Cm = S(c.Cm0) + S(c.Cma) * alpha + S(c.Cmq) * qhat + S(c.Cmde) * u.de;
    const S Cn = S(c.Cnb) * beta + S(c.Cnp) * phat + S(c.Cnr) * rhat + S(c.Cn_da) * u.da + S(c.Cn_dr) * u.dr;

    const S qS = qbar * S(ac.S);
    const S L = qS * CL, D = qS * CD, Y = qS * CY;
    const S ca = vcos(alpha), sa = vsin(alpha), cb = vcos(beta), sb = vsin(beta);
    // Fa_b = Rbw * [-D, Y, -L]
    F[0] = ca * cb * (-D) - ca * sb * Y - sa * (-L);
    F[1] = sb * (-D) + cb * Y;
    F[2] = sa * cb * (-D) - sa * sb * Y + ca * (-L);
    const S T = u.dt * vmin(S(ac.eta * ac.Pmax) / vmax(Va, S(ac.Va_thrust_floor)), S(ac.T0));
    F[0] = F[0] + T;
    M[0] = qS * S(ac.b) * Cl;
    M[1] = qS * S(ac.cbar) * Cm;
    M[2] = qS * S(ac.b) * Cn;
    a.alpha = alpha;
    a.beta = beta;
    a.Va = Va;
    a.qbar = qbar;
    a.CL = CL;
  }

  const S inv_m = S(1.0 / ac.mass);
  PlantDeriv<S> d;
  d.pdot = R * x.vb;
  const Vec3<S> g_b = Rt * vec3<S>(S(0.0), S(0.0), S(kG));
  const Vec3<S> fb = F * inv_m;
  d.vbdot = fb + g_b - cross(x.om, x.vb);
  const Vec3<S> Iw = vec3<S>(S(ac.Ixx) * x.om[0], S(ac.Iyy) * x.om[1], S(ac.Izz) * x.om[2]);
  const Vec3<S> net = M - cross(x.om, Iw);
  d.omdot = vec3<S>(net[0] / S(ac.Ixx), net[1] / S(ac.Iyy), net[2] / S(ac.Izz));
  const Quat<S> wq{S(0.0), x.om[0], x.om[1], x.om[2]};
  const Quat<S> qq = x.q * wq;
  d.qdot = Quat<S>{S(0.5) * qq.w, S(0.5) * qq.x, S(0.5) * qq.y, S(0.5) * qq.z};

  if (aux) {
    a.f_b = fb;
    a.M_b = M;
    *aux = a;
  }
  return d;
}

template <class S>
inline PlantState<S> plant_add(const PlantState<S>& x, const PlantDeriv<S>& d, const S& h) noexcept {
  PlantState<S> r;
  r.p = x.p + d.pdot * h;
  r.vb = x.vb + d.vbdot * h;
  r.q = qadd_scaled(x.q, d.qdot, h);
  r.om = x.om + d.omdot * h;
  return r;
}

// Classical RK4 over dt; `k1` is the derivative already evaluated at x (reused from
// step 2 of the tick). Quaternion renormalized after the step only.
template <class S>
inline PlantState<S> plant_rk4(const PlantParams& P, const PlantState<S>& x, const Surfaces<S>& u,
                               const WindInput<S>& w, const PlantDeriv<S>& k1, double dt) noexcept {
  const S h(dt), h2(0.5 * dt);
  const PlantDeriv<S> k2 = plant_eval(P, plant_add(x, k1, h2), u, w);
  const PlantDeriv<S> k3 = plant_eval(P, plant_add(x, k2, h2), u, w);
  const PlantDeriv<S> k4 = plant_eval(P, plant_add(x, k3, h), u, w);
  const S c1(dt / 6.0), c2(dt / 3.0);
  PlantState<S> r;
  for (int i = 0; i < 3; ++i) {
    r.p[i] = x.p[i] + (k1.pdot[i] * c1 + k2.pdot[i] * c2 + k3.pdot[i] * c2 + k4.pdot[i] * c1);
    r.vb[i] = x.vb[i] + (k1.vbdot[i] * c1 + k2.vbdot[i] * c2 + k3.vbdot[i] * c2 + k4.vbdot[i] * c1);
    r.om[i] = x.om[i] + (k1.omdot[i] * c1 + k2.omdot[i] * c2 + k3.omdot[i] * c2 + k4.omdot[i] * c1);
  }
  r.q.w = x.q.w + (k1.qdot.w * c1 + k2.qdot.w * c2 + k3.qdot.w * c2 + k4.qdot.w * c1);
  r.q.x = x.q.x + (k1.qdot.x * c1 + k2.qdot.x * c2 + k3.qdot.x * c2 + k4.qdot.x * c1);
  r.q.y = x.q.y + (k1.qdot.y * c1 + k2.qdot.y * c2 + k3.qdot.y * c2 + k4.qdot.y * c1);
  r.q.z = x.q.z + (k1.qdot.z * c1 + k2.qdot.z * c2 + k3.qdot.z * c2 + k4.qdot.z * c1);
  r.q = normalize(r.q);
  return r;
}

template <class S>
inline PlantState<S> plant_rk4(const PlantParams& P, const PlantState<S>& x, const Surfaces<S>& u,
                               const WindInput<S>& w, double dt) noexcept {
  return plant_rk4(P, x, u, w, plant_eval(P, x, u, w), dt);
}

// Forward Euler (convergence-order test only).
template <class S>
inline PlantState<S> plant_euler(const PlantParams& P, const PlantState<S>& x, const Surfaces<S>& u,
                                 const WindInput<S>& w, double dt) noexcept {
  PlantState<S> r = plant_add(x, plant_eval(P, x, u, w), S(dt));
  r.q = normalize(r.q);
  return r;
}

}  // namespace aero
