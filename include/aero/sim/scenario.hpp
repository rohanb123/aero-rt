// Scenario generation: every scenario is a pure function of
// (master_seed, scenario_index, scenario config). Draw order on stream 0 is fixed:
// cohort, initial heading, altitude step, heading step, speed step, wind speed,
// wind direction, turbulence sigma, then faults in catalog (bit) order, each fault
// drawing its start time first and then its parameters in the order written below.
// Reordering changes every result and requires a DECISIONS.md note.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

#include "aero/core/config.hpp"
#include "aero/core/rng.hpp"
#include "aero/sim/aircraft.hpp"

namespace aero {

enum Cohort : int {
  kNominal = 0,
  kTurbOnly,
  kShearGust,
  kGpsFault,
  kBaroAirspeedFault,
  kCompassFault,
  kImuFault,
  kActuatorFault,
  kMultiFault,
  kNumCohorts
};
inline const char* cohort_name(int c) {
  static const char* names[] = {"nominal",       "turb_only",  "shear_gust",     "gps_fault",  "baro_airspeed_fault",
                                "compass_fault", "imu_fault",  "actuator_fault", "multi_fault"};
  return (c >= 0 && c < kNumCohorts) ? names[c] : "?";
}

// Fault catalog bit positions.
enum FaultBit : int {
  kGpsDropout = 0,
  kGpsSpike,
  kGpsLatency,
  kBaroBias,
  kBaroSpike,
  kAirspeedFault,
  kCompassBias,
  kImuBias,
  kElevatorStuck,
  kEffectivenessLoss,
  kLimitReduction,
  kWindShear,
  kDiscreteGust,
  kNumFaults
};

inline constexpr std::int32_t kForever = 0x3FFFFFFF;  // "persists to end" end tick

struct ScenarioParams {
  std::uint64_t index = 0, seed = 0;
  std::int32_t cohort = kNominal;
  std::uint32_t fault_mask = 0;
  double psi0 = 0, dh = 0, dpsi = 0, dV = 0;  // initial heading and command steps
  double wind_n = 0, wind_e = 0, sigma_turb = 0.5;
  // Fault windows in ticks [start, end).
  std::int32_t t_start[kNumFaults]{}, t_end[kNumFaults]{};
  // GPS spikes: tick, horizontal direction, position and velocity offset magnitudes.
  std::int32_t gps_spike_tick[3]{-1, -1, -1};
  float gps_spike_dir[3]{}, gps_spike_dpos[3]{}, gps_spike_dvel[3]{};
  std::int32_t gps_delay_samples = 0;
  double baro_bias = 0;
  std::int32_t baro_spike_tick[3]{-1, -1, -1};
  float baro_spike_mag[3]{};
  std::int32_t airspeed_stuck = 0;  // 1 = frozen output, 0 = bias
  double airspeed_bias = 0;
  double compass_bias = 0;
  std::int32_t imu_accel_axis = 0, imu_gyro_axis = 0;
  double imu_accel_bias = 0, imu_gyro_bias = 0;
  std::int32_t eff_channel = 0;  // 0 elevator, 1 aileron
  double eff_gain = 1.0;
  // Wind shear / downdraft and discrete gust.
  double shear_T = 5, shear_dn = 0, shear_de = 0, shear_dd = 0;
  double gust_H = 1, gust_Vx = 0, gust_Vz = 0;

  bool has(int bit) const noexcept { return (fault_mask >> bit) & 1u; }
  bool operator==(const ScenarioParams&) const = default;
};
static_assert(sizeof(ScenarioParams) < 512, "ScenarioParams must stay under 512 bytes");

struct ScenarioConfig {
  double cohort_p[kNumCohorts] = {0.15, 0.15, 0.15, 0.12, 0.10, 0.05, 0.05, 0.13, 0.10};
  double dh_choices[5] = {-100, -50, 0, 50, 100};
  double dpsi_choices_deg[5] = {-60, -30, 0, 30, 60};
  double dV_choices[3] = {-5, 0, 5};
  double t_dh = 5, t_dpsi = 20, t_dV = 40;  // s
  double fault_t_min = 8, fault_t_margin = 15;  // start ~ U(8, horizon - 15)
};

inline ScenarioConfig load_scenario_config(const Config& c) {
  ScenarioConfig s;
  for (int i = 0; i < kNumCohorts; ++i)
    s.cohort_p[i] = c.num(std::string("p_") + cohort_name(i), s.cohort_p[i]);
  s.t_dh = c.num("t_dh", s.t_dh);
  s.t_dpsi = c.num("t_dpsi", s.t_dpsi);
  s.t_dV = c.num("t_dV", s.t_dV);
  return s;
}

namespace scen_detail {

struct Draw {
  NormalRng r;
  double u() noexcept { return r.uniform(); }
  double uni(double a, double b) noexcept { return a + (b - a) * u(); }
  int pick(int n) noexcept {
    int k = static_cast<int>(u() * n);
    return k < n ? k : n - 1;
  }
  double sign() noexcept { return u() < 0.5 ? -1.0 : 1.0; }
};

inline std::int32_t tick_of(double t_s) { return static_cast<std::int32_t>(std::llround(t_s * 1000.0)); }

inline double turb_sigma(int cohort, Draw& d) {
  if (cohort == kNominal) return 0.5;
  if (cohort == kShearGust) {
    const double ch[3] = {0.5, 1.0, 2.0};
    return ch[d.pick(3)];
  }
  const double u = d.u();
  return u < 0.30 ? 0.5 : (u < 0.60 ? 1.0 : (u < 0.85 ? 2.0 : 4.0));
}

// Draws one fault's start time and parameters (catalog order inside).
inline void draw_fault(int bit, ScenarioParams& s, Draw& d, const ScenarioConfig& cfg, double horizon) {
  const double t0 = d.uni(cfg.fault_t_min, horizon - cfg.fault_t_margin);
  std::int32_t start = tick_of(t0), end = kForever;
  switch (bit) {
    case kGpsDropout:
      end = start + tick_of(d.uni(5, 20));
      break;
    case kGpsSpike: {
      const int n = 1 + d.pick(3);
      for (int i = 0; i < 3; ++i) {
        // Each event: time in [t0, horizon - 2), snapped to a GPS tick (k % 100 == 50).
        const double te = d.uni(t0, horizon - 2.0);
        const double dir = d.uni(0, 2 * kPi), dp = d.uni(50, 200), dv = d.uni(3, 10);
        if (i < n) {
          const std::int32_t k = tick_of(te);
          s.gps_spike_tick[i] = (k / 100) * 100 + 50;
          s.gps_spike_dir[i] = static_cast<float>(dir);
          s.gps_spike_dpos[i] = static_cast<float>(dp);
          s.gps_spike_dvel[i] = static_cast<float>(dv);
        }
      }
      break;
    }
    case kGpsLatency: {
      const double delay = d.uni(0.100, 0.300);
      s.gps_delay_samples = static_cast<std::int32_t>(std::lround(delay / 0.1));
      if (s.gps_delay_samples < 1) s.gps_delay_samples = 1;
      if (s.gps_delay_samples > 3) s.gps_delay_samples = 3;
      end = start + tick_of(d.uni(10, 30));
      break;
    }
    case kBaroBias:
      s.baro_bias = d.sign() * d.uni(5, 30);
      break;
    case kBaroSpike: {
      const int n = 1 + d.pick(3);
      for (int i = 0; i < 3; ++i) {
        const double te = d.uni(t0, horizon - 2.0);
        const double mag = d.sign() * d.uni(20, 100);
        if (i < n) {
          s.baro_spike_tick[i] = (tick_of(te) / 10) * 10;  // baro ticks: k % 10 == 0
          s.baro_spike_mag[i] = static_cast<float>(mag);
        }
      }
      break;
    }
    case kAirspeedFault:
      s.airspeed_stuck = d.u() < 0.5 ? 1 : 0;
      s.airspeed_bias = d.sign() * d.uni(3, 8);
      break;
    case kCompassBias:
      s.compass_bias = d.sign() * d.uni(0.1, 0.5);
      break;
    case kImuBias:
      s.imu_accel_axis = d.pick(3);
      s.imu_accel_bias = d.sign() * d.uni(0.3, 1.0);
      s.imu_gyro_axis = d.pick(3);
      s.imu_gyro_bias = d.sign() * d.uni(0.005, 0.02);
      break;
    case kElevatorStuck: {
      const bool permanent = d.u() < 0.5;
      const double dur = d.uni(5, 30);
      if (!permanent) end = start + tick_of(dur);
      break;
    }
    case kEffectivenessLoss:
      s.eff_channel = d.u() < 0.5 ? 0 : 1;
      s.eff_gain = d.uni(0.3, 0.7);
      break;
    case kLimitReduction:
      break;
    case kWindShear: {
      s.shear_T = d.uni(3, 8);
      const double mag = d.uni(5, 20), dir = d.uni(0, 2 * kPi);
      s.shear_dn = mag * std::cos(dir);
      s.shear_de = mag * std::sin(dir);
      s.shear_dd = d.uni(0, 5);
      break;
    }
    case kDiscreteGust: {
      s.gust_H = d.uni(50, 200) / 55.0;  // H = Lgust / V0
      s.gust_Vx = d.sign() * d.uni(3, 10);
      s.gust_Vz = d.sign() * d.uni(3, 10);
      end = start + tick_of(2 * s.gust_H) + 1;
      break;
    }
    default:
      break;
  }
  s.t_start[bit] = start;
  s.t_end[bit] = end;
  s.fault_mask |= 1u << bit;
}

}  // namespace scen_detail

// Generates scenario `index`. If `force_cohort >= 0` that cohort is used instead of the
// drawn one (the cohort draw is still consumed, so other draws are unchanged).
inline ScenarioParams make_scenario(std::uint64_t master_seed, std::uint64_t index, const ScenarioConfig& cfg,
                                    double horizon_s, int force_cohort = -1) {
  using namespace scen_detail;
  ScenarioParams s;
  s.index = index;
  s.seed = scenario_seed(master_seed, index);
  Draw d{NormalRng(make_stream(s.seed, Stream::Params))};
  // 1. cohort
  const double uc = d.u();
  double acc = 0;
  int cohort = kNumCohorts - 1;
  for (int i = 0; i < kNumCohorts; ++i) {
    acc += cfg.cohort_p[i];
    if (uc < acc) {
      cohort = i;
      break;
    }
  }
  if (force_cohort >= 0) cohort = force_cohort;
  s.cohort = cohort;
  // 2. heading and command steps
  s.psi0 = d.uni(0, 2 * kPi);
  s.dh = cfg.dh_choices[d.pick(5)];
  s.dpsi = cfg.dpsi_choices_deg[d.pick(5)] * kPi / 180.0;
  s.dV = cfg.dV_choices[d.pick(3)];
  // 3. mean wind and turbulence
  const double wmax = cohort == kNominal ? 5.0 : 10.0;
  const double ws = d.uni(0, wmax), wdir = d.uni(0, 2 * kPi);
  s.wind_n = ws * std::cos(wdir);
  s.wind_e = ws * std::sin(wdir);
  s.sigma_turb = turb_sigma(cohort, d);
  // 4. fault selection (as a bit set), then parameters in bit order
  std::uint32_t pick = 0;
  switch (cohort) {
    case kShearGust: {
      const int which = d.pick(3);  // 0 shear, 1 gust, 2 both
      if (which != 1) pick |= 1u << kWindShear;
      if (which != 0) pick |= 1u << kDiscreteGust;
      break;
    }
    case kGpsFault: pick |= 1u << (kGpsDropout + d.pick(3)); break;
    case kBaroAirspeedFault: pick |= 1u << (kBaroBias + d.pick(3)); break;
    case kCompassFault: pick |= 1u << kCompassBias; break;
    case kImuFault: pick |= 1u << kImuBias; break;
    case kActuatorFault: pick |= 1u << (kElevatorStuck + d.pick(3)); break;
    case kMultiFault: {
      const int n = 2 + d.pick(2);
      int bits[kNumFaults];
      for (int i = 0; i < kNumFaults; ++i) bits[i] = i;
      for (int i = 0; i < n; ++i) {  // partial Fisher-Yates
        const int j = i + d.pick(kNumFaults - i);
        const int t = bits[i];
        bits[i] = bits[j];
        bits[j] = t;
        pick |= 1u << bits[i];
      }
      break;
    }
    default: break;
  }
  for (int b = 0; b < kNumFaults; ++b)
    if ((pick >> b) & 1u) draw_fault(b, s, d, cfg, horizon_s);
  return s;
}

}  // namespace aero
