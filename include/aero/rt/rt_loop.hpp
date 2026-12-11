// Mode 1 hot loop interface. The loop itself lives in src/rt_loop.cpp, compiled with
// -fno-exceptions -fno-rtti; everything it touches is preallocated by the caller.
#pragma once

#include <cstdint>

#include "aero/core/alloc_guard.hpp"
#include "aero/core/lat_hist.hpp"
#include "aero/core/platform.hpp"
#include "aero/io/frame.hpp"
#include "aero/io/spsc_ring.hpp"
#include "aero/sim/sim_core.hpp"

namespace aero {

inline constexpr std::size_t kTelemetryRingCap = 16384;  // ~11.5 MB, ~16 s at 1 kHz
using TelemetryRing = SpscRing<TickFrame, kTelemetryRingCap>;
using TelemetryRingLossless = SpscRing<TickFrame, kTelemetryRingCap, LosslessRingOpts>;

enum Stage : int { kStWind = 0, kStPlant, kStSensors, kStEkf, kStCtrl, kStActEmit, kNumStages };
inline constexpr const char* kStageNames[kNumStages] = {"wind", "plant_eval", "sensors",
                                                         "ekf", "controller", "act_rk4_emit"};

struct RtLoopOptions {
  long n_ticks = 60000;
  long warmup_ticks = 2000;      // executed but excluded from the histograms
  bool realtime = true;          // false: --pace asap
  std::int64_t spin_ns = 50000;  // sleep until deadline - spin, then spin on the fast clock
  std::int64_t t0_ns = 0;        // deadline of tick 0, deadline clock (realtime only)
  std::uint32_t* lat_trace = nullptr;  // optional: 2 * n_ticks entries (tick_to_cmd, wake_jitter)
  bool arm_alloc_guard = true;
};

struct RtLoopStats {
  LatHist wake_jitter, tick_to_cmd, tick_total, sched_to_cmd;
  LatHist stage[kNumStages];
  std::uint64_t deadline_miss = 0;
  std::uint64_t claim_fail = 0;
  std::uint64_t frames_published = 0;
  std::uint64_t final_state_hash = 0;
  long ticks_run = 0;
  std::int64_t wall_ns = 0;  // first wake to last emit
  alloc::Counts allocs{};
};

// Runs ticks [0, n_ticks) of an already started SimCore. `ring` may be null (--no-log):
// frames are still built and hashed into a scratch frame.
template <class Ring>
void run_rt_loop(SimCore<double>& core, std::uint64_t scenario_seed, std::uint64_t scenario_id, Ring* ring,
                 const platform::FastClock& clk, const RtLoopOptions& opt, RtLoopStats& st) noexcept;

extern template void run_rt_loop<TelemetryRing>(SimCore<double>&, std::uint64_t, std::uint64_t, TelemetryRing*,
                                                 const platform::FastClock&, const RtLoopOptions&,
                                                 RtLoopStats&) noexcept;
extern template void run_rt_loop<TelemetryRingLossless>(SimCore<double>&, std::uint64_t, std::uint64_t,
                                                        TelemetryRingLossless*, const platform::FastClock&,
                                                        const RtLoopOptions&, RtLoopStats&) noexcept;

}  // namespace aero
