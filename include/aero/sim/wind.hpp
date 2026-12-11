// Deterministic mean wind with shear/downdraft ramp and a discrete 1-cosine gust,
// plus Dryden turbulence. Wind is held constant over [t_k, t_{k+1}).
#pragma once

#include "aero/core/fixed_math.hpp"
#include "aero/sim/aircraft.hpp"
#include "aero/sim/dryden.hpp"
#include "aero/sim/plant.hpp"

namespace aero {

// 1-cosine gust: g(t) = (Vm/2)(1 - cos(pi (t - t_g) / H)) on [t_g, t_g + 2H], else 0.
// Zero before t_g, peak Vm at t_g + H, zero after t_g + 2H.
template <class S>
inline S one_cosine_gust(const S& t, const S& t_g, const S& H, const S& Vm) noexcept {
  const MaskOf<S> on = (t >= t_g) & (t <= t_g + S(2.0) * H);
  const S g = S(0.5) * Vm * (S(1.0) - vcos(S(kPi) * (t - t_g) / H));
  return select(on, g, S(0.0));
}

// Linear ramp from 0 at t0 to 1 at t0 + T, clamped.
template <class S>
inline S ramp01(const S& t, const S& t0, const S& T) noexcept {
  return clamp((t - t0) / T, S(0.0), S(1.0));
}

// Per-lane wind scenario parameters.
template <class S>
struct WindParams {
  Vec3<S> w0{};                       // mean wind NED
  MaskOf<S> shear_on{};
  Vec3<S> dw{};                       // shear increment NED (downdraft is +down)
  S t_shear{}, T_ramp{S(1.0)};
  MaskOf<S> gust_on{};
  S t_g{}, H{S(1.0)}, Vm_x{}, Vm_z{};  // gust on body x and z axes
};

template <class S>
struct WindModel {
  DrydenShape shape{};
  DrydenState<S> turb{};
  WindParams<S> par{};

  // Advances turbulence (5 normals, always) and evaluates the profiles at tick k.
  template <class Rng>
  WindInput<S> step(long k, double dt, Rng& rng) noexcept {
    const S t(static_cast<double>(k) * dt);
    WindInput<S> w;
    const Vec3<S> gust_turb = dryden_step(shape, turb, rng);
    const S r = select(par.shear_on, ramp01(t, par.t_shear, par.T_ramp), S(0.0));
    w.mean_ned = par.w0 + par.dw * r;
    const S gx = select(par.gust_on, one_cosine_gust(t, par.t_g, par.H, par.Vm_x), S(0.0));
    const S gz = select(par.gust_on, one_cosine_gust(t, par.t_g, par.H, par.Vm_z), S(0.0));
    w.gust_b = gust_turb + vec3<S>(gx, S(0.0), gz);
    return w;
  }
};

}  // namespace aero
