// Sensor generation with fault injection. Noise-free truth in, measurements out.
// Draw counts depend only on the tick schedule (identical across lanes), never on
// fault state, dropouts, or termination: faults modify drawn values, they never
// skip draws.
#pragma once

#include <cmath>

#include "aero/core/fixed_math.hpp"
#include "aero/core/rng.hpp"
#include "aero/sim/faults.hpp"
#include "aero/sim/params.hpp"
#include "aero/sim/plant.hpp"

namespace aero {

enum SensorId : int { kSensGpsPos = 0, kSensGpsVel, kSensBaro, kSensAirspeed, kSensCompass, kNumSensors };

template <class S>
struct SensorSample {
  Vec3<S> accel{}, gyro{};
  Vec3<S> gps_pos{}, gps_vel{};
  S baro{}, airspeed{}, compass{};
  MaskOf<S> gps_valid{}, baro_valid{}, airspeed_valid{}, compass_valid{};
};

template <class S>
struct SensorState {
  Vec3<S> ba{}, bg{};  // true IMU biases (not logged; regenerable from the seed)
  // GPS delay line: last 4 noisy samples, newest at index `head`.
  Vec3<S> dl_pos[4]{}, dl_vel[4]{};
  int head = 0;
  S airspeed_hold{};
  MaskOf<S> airspeed_held{};
};

// Initial biases: 3 gyro then 3 accel normals (setup, before tick 0).
template <class S, class Rng>
inline void sensors_init(const SensorParams& p, SensorState<S>& st, Rng& rng) noexcept {
  for (int i = 0; i < 3; ++i) st.bg[i] = S(p.bg0) * rng.normal();
  for (int i = 0; i < 3; ++i) st.ba[i] = S(p.ba0) * rng.normal();
}

template <class S, class Rng>
inline SensorSample<S> sensors_sample(const SensorParams& p, const Schedule& sch, SensorState<S>& st,
                                      const FaultSet<S>& f, const PlantState<S>& x, const AeroAux<S>& aux,
                                      long k, Rng& rng) noexcept {
  SensorSample<S> out;
  const S K(static_cast<double>(k));
  const double sq_dt = std::sqrt(sch.dt);

  // IMU: 12 normals per tick (accel noise, gyro noise, accel bias RW, gyro bias RW).
  const MaskOf<S> imu_f = f.active(kImuBias, K);
  for (int i = 0; i < 3; ++i) {
    const S n = rng.normal();
    out.accel[i] = aux.f_b[i] + st.ba[i] + S(p.sigma_a) * n + select(imu_f, f.imu_accel[i], S(0.0));
  }
  for (int i = 0; i < 3; ++i) {
    const S n = rng.normal();
    out.gyro[i] = x.om[i] + st.bg[i] + S(p.sigma_g) * n + select(imu_f, f.imu_gyro[i], S(0.0));
  }
  for (int i = 0; i < 3; ++i) st.ba[i] = st.ba[i] + S(p.sigma_ba * sq_dt) * rng.normal();
  for (int i = 0; i < 3; ++i) st.bg[i] = st.bg[i] + S(p.sigma_bg * sq_dt) * rng.normal();

  const MaskOf<S> no = mask_all<S>(false);
  out.gps_valid = out.baro_valid = out.airspeed_valid = out.compass_valid = no;

  if (sch.baro_due(k)) {
    const S n = rng.normal();
    S h = -x.p[2] + S(p.sigma_h) * n + select(f.active(kBaroBias, K), f.baro_bias, S(0.0));
    const MaskOf<S> spike_on = f.active(kBaroSpike, K);
    for (int j = 0; j < 3; ++j) h = h + select(spike_on & (K == f.baro_spike_tick[j]), f.baro_spike_mag[j], S(0.0));
    out.baro = h;
    out.baro_valid = mask_all<S>(true);
  }
  if (sch.airspeed_due(k)) {
    const S n = rng.normal();
    const S v = aux.Va + S(p.sigma_V) * n;
    const MaskOf<S> on = f.active(kAirspeedFault, K);
    const MaskOf<S> stuck = on & f.airspeed_stuck;
    const MaskOf<S> capture = stuck & !st.airspeed_held;
    st.airspeed_hold = select(capture, v, st.airspeed_hold);
    st.airspeed_held = st.airspeed_held | capture;
    const S biased = v + select(on & !f.airspeed_stuck, f.airspeed_bias, S(0.0));
    out.airspeed = select(stuck, st.airspeed_hold, biased);
    out.airspeed_valid = mask_all<S>(true);
  }
  if (sch.compass_due(k)) {
    const S n = rng.normal();
    const Euler<S> e = euler(x.q);
    out.compass = wrap_pi(e.psi + S(p.sigma_psi) * n + select(f.active(kCompassBias, K), f.compass_bias, S(0.0)));
    out.compass_valid = mask_all<S>(true);
  }
  if (sch.gps_due(k)) {
    const Vec3<S> v_ned = dcm(x.q) * x.vb;
    const double sp[3] = {p.sigma_gps_ne, p.sigma_gps_ne, p.sigma_gps_d};
    Vec3<S> pm, vm;
    for (int i = 0; i < 3; ++i) pm[i] = x.p[i] + S(sp[i]) * rng.normal();
    for (int i = 0; i < 3; ++i) vm[i] = v_ned[i] + S(p.sigma_gps_v) * rng.normal();
    const MaskOf<S> spike_on = f.active(kGpsSpike, K);
    for (int j = 0; j < 3; ++j) {
      const MaskOf<S> hit = spike_on & (K == f.gps_spike_tick[j]);
      pm[0] = pm[0] + select(hit, f.gps_spike_dn[j], S(0.0));
      pm[1] = pm[1] + select(hit, f.gps_spike_de[j], S(0.0));
      vm[0] = vm[0] + select(hit, f.gps_spike_vn[j], S(0.0));
      vm[1] = vm[1] + select(hit, f.gps_spike_ve[j], S(0.0));
    }
    // Delay line (fixed 4 slots, sample-and-hold of an older sample while latency is active).
    st.head = (st.head + 1) & 3;
    st.dl_pos[st.head] = pm;
    st.dl_vel[st.head] = vm;
    const S delay = select(f.active(kGpsLatency, K), f.gps_delay, S(0.0));
    Vec3<S> po = pm, vo = vm;
    for (int dsm = 1; dsm <= 3; ++dsm) {
      const int idx = (st.head - dsm) & 3;
      const MaskOf<S> use = delay == S(static_cast<double>(dsm));
      po = select_mat(use, st.dl_pos[idx], po);
      vo = select_mat(use, st.dl_vel[idx], vo);
    }
    const MaskOf<S> drop = f.active(kGpsDropout, K);
    out.gps_valid = !drop;
    out.gps_pos = select_mat(drop, Vec3<S>{}, po);
    out.gps_vel = select_mat(drop, Vec3<S>{}, vo);
  }
  return out;
}

}  // namespace aero
