// Actuators: exact first-order lag, rate limit, position limit, fault effects.
// Channel order everywhere: 0 elevator, 1 aileron, 2 rudder, 3 throttle.
// Sign convention (radians): +elevator = trailing edge down (nose-down moment, Cm_de < 0),
// +aileron = roll right (Cl_da > 0), +rudder = yaw right (Cn_dr > 0); throttle in [0, 1].
#pragma once

#include <cmath>

#include "aero/core/simd.hpp"

namespace aero {

inline constexpr int kDe = 0, kDa = 1, kDr = 2, kDt = 3;

struct ActuatorParams {
  double tau[4] = {0.05, 0.05, 0.05, 0.30};          // s
  double lo[4] = {-0.489, -0.35, -0.28, 0.0};         // rad / throttle fraction
  double hi[4] = {0.401, 0.35, 0.28, 1.0};
  double rate[4] = {1.0, 1.0, 1.0, 1.0e9};            // rad/s; throttle is lag only
  double dt = 1e-3;
  double a[4]{};                                       // 1 - exp(-dt/tau), see init()

  void init() noexcept {
    for (int i = 0; i < 4; ++i) a[i] = 1.0 - std::exp(-dt / tau[i]);
  }
};

// Effective limits and fault modifiers, per channel (per lane for S = Pack).
template <class S>
struct ActuatorMods {
  S lo_eff[4]{}, hi_eff[4]{}, rate_eff[4]{}, gain[4]{};
  MaskOf<S> stuck[4]{};

  static ActuatorMods nominal(const ActuatorParams& p) noexcept {
    ActuatorMods m;
    for (int i = 0; i < 4; ++i) {
      m.lo_eff[i] = S(p.lo[i]);
      m.hi_eff[i] = S(p.hi[i]);
      m.rate_eff[i] = S(p.rate[i]);
      m.gain[i] = S(1.0);
      m.stuck[i] = mask_all<S>(false);
    }
    return m;
  }
};

template <class S>
struct ActuatorState {
  S x[4]{};
};

template <class S>
inline ActuatorState<S> actuator_step(const ActuatorParams& p, const ActuatorState<S>& st, const S cmd[4],
                                      const ActuatorMods<S>& m) noexcept {
  ActuatorState<S> nx;
  for (int i = 0; i < 4; ++i) {
    const S target = clamp(cmd[i], m.lo_eff[i], m.hi_eff[i]);
    const S rmax = m.rate_eff[i] * S(p.dt);
    const S step = clamp(S(p.a[i]) * (target - st.x[i]), -rmax, rmax);
    const S moved = clamp(st.x[i] + step, m.lo_eff[i], m.hi_eff[i]);
    nx.x[i] = select(m.stuck[i], st.x[i], moved);
  }
  return nx;
}

// Value seen by the plant: effectiveness gain times position.
template <class S>
inline S actuator_applied(const ActuatorState<S>& st, const ActuatorMods<S>& m, int i) noexcept {
  return m.gain[i] * st.x[i];
}

}  // namespace aero
