// Per-lane fault schedule. Built from ScenarioParams at setup; "active" is
// evaluated with masks, so lanes with different faults share one instruction stream.
#pragma once

#include <cstdint>

#include "aero/core/fixed_math.hpp"
#include "aero/sim/actuators.hpp"
#include "aero/sim/scenario.hpp"
#include "aero/sim/wind.hpp"

namespace aero {

template <class S>
struct FaultSet {
  S start[kNumFaults]{}, end[kNumFaults]{};  // ticks; start = +inf-like when absent
  S gps_spike_tick[3]{}, gps_spike_dn[3]{}, gps_spike_de[3]{}, gps_spike_vn[3]{}, gps_spike_ve[3]{};
  S gps_delay{};  // samples (1..3)
  S baro_bias{};
  S baro_spike_tick[3]{}, baro_spike_mag[3]{};
  MaskOf<S> airspeed_stuck{};
  S airspeed_bias{};
  S compass_bias{};
  Vec3<S> imu_accel{}, imu_gyro{};
  MaskOf<S> eff_on_elevator{};
  S eff_gain{S(1.0)};

  MaskOf<S> active(int bit, const S& K) const noexcept { return (K >= start[bit]) & (K < end[bit]); }

  void set_lane(int i, const ScenarioParams& sp) noexcept {
    for (int b = 0; b < kNumFaults; ++b) {
      const bool on = sp.has(b);
      lane(start[b], i) = on ? sp.t_start[b] : 1e18;
      lane(end[b], i) = on ? sp.t_end[b] : 1e18;
    }
    for (int j = 0; j < 3; ++j) {
      const double c = std::cos(static_cast<double>(sp.gps_spike_dir[j]));
      const double s = std::sin(static_cast<double>(sp.gps_spike_dir[j]));
      lane(gps_spike_tick[j], i) = sp.gps_spike_tick[j];
      lane(gps_spike_dn[j], i) = sp.gps_spike_dpos[j] * c;
      lane(gps_spike_de[j], i) = sp.gps_spike_dpos[j] * s;
      lane(gps_spike_vn[j], i) = sp.gps_spike_dvel[j] * c;
      lane(gps_spike_ve[j], i) = sp.gps_spike_dvel[j] * s;
      lane(baro_spike_tick[j], i) = sp.baro_spike_tick[j];
      lane(baro_spike_mag[j], i) = sp.baro_spike_mag[j];
    }
    lane(gps_delay, i) = sp.gps_delay_samples;
    lane(baro_bias, i) = sp.baro_bias;
    lane(airspeed_stuck, i) = sp.airspeed_stuck != 0;
    lane(airspeed_bias, i) = sp.airspeed_bias;
    lane(compass_bias, i) = sp.compass_bias;
    for (int a = 0; a < 3; ++a) {
      lane(imu_accel[a], i) = (a == sp.imu_accel_axis) ? sp.imu_accel_bias : 0.0;
      lane(imu_gyro[a], i) = (a == sp.imu_gyro_axis) ? sp.imu_gyro_bias : 0.0;
    }
    lane(eff_on_elevator, i) = sp.eff_channel == 0;
    lane(eff_gain, i) = sp.eff_gain;
  }

  // Bitmask of active faults per lane (for telemetry and metrics).
  std::uint64_t mask_lane(int i, long k) const noexcept {
    std::uint64_t m = 0;
    const double K = static_cast<double>(k);
    for (int b = 0; b < kNumFaults; ++b)
      if (K >= lane(start[b], i) && K < lane(end[b], i)) m |= 1ull << b;
    return m;
  }

  // Actuator modifiers at tick k.
  ActuatorMods<S> actuator_mods(const ActuatorParams& p, long k) const noexcept {
    const S K(static_cast<double>(k));
    ActuatorMods<S> m = ActuatorMods<S>::nominal(p);
    m.stuck[kDe] = active(kElevatorStuck, K);
    const MaskOf<S> eff = active(kEffectivenessLoss, K);
    m.gain[kDe] = select(eff & eff_on_elevator, eff_gain, S(1.0));
    m.gain[kDa] = select(eff & !eff_on_elevator, eff_gain, S(1.0));
    const MaskOf<S> lim = active(kLimitReduction, K);
    for (int c = 0; c < 3; ++c) {
      m.lo_eff[c] = select(lim, S(0.5 * p.lo[c]), S(p.lo[c]));
      m.hi_eff[c] = select(lim, S(0.5 * p.hi[c]), S(p.hi[c]));
      m.rate_eff[c] = select(lim, S(0.5 * p.rate[c]), S(p.rate[c]));
    }
    return m;
  }
};

// Wind parameters for one lane from the scenario (mean wind, shear, gust).
template <class S>
inline void set_wind_lane(WindParams<S>& w, int i, const ScenarioParams& sp) noexcept {
  lane(w.w0[0], i) = sp.wind_n;
  lane(w.w0[1], i) = sp.wind_e;
  lane(w.w0[2], i) = 0.0;
  lane(w.shear_on, i) = sp.has(kWindShear);
  lane(w.dw[0], i) = sp.shear_dn;
  lane(w.dw[1], i) = sp.shear_de;
  lane(w.dw[2], i) = sp.shear_dd;
  lane(w.t_shear, i) = sp.has(kWindShear) ? sp.t_start[kWindShear] * 1e-3 : 0.0;
  lane(w.T_ramp, i) = sp.shear_T;
  lane(w.gust_on, i) = sp.has(kDiscreteGust);
  lane(w.t_g, i) = sp.has(kDiscreteGust) ? sp.t_start[kDiscreteGust] * 1e-3 : 0.0;
  lane(w.H, i) = sp.gust_H;
  lane(w.Vm_x, i) = sp.gust_Vx;
  lane(w.Vm_z, i) = sp.gust_Vz;
}

}  // namespace aero
