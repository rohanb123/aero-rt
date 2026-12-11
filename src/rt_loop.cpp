// Mode 1 hot loop. Compiled with -fno-exceptions -fno-rtti. Per tick: wait for the
// absolute deadline (sleep, then spin on the fast clock), run the tick with a stage probe,
// fold the state hash, build the frame in a claimed ring slot and publish it. Only
// preallocated histograms are touched; no I/O and no allocation.
#include "aero/rt/rt_loop.hpp"

namespace aero {

namespace {

struct StageProbe {
  std::uint64_t t[kNumStages]{};
  void mark(int i) noexcept { t[i] = platform::fast_ticks(); }
};

}  // namespace

template <class Ring>
void run_rt_loop(SimCore<double>& core, std::uint64_t scenario_seed, std::uint64_t scenario_id, Ring* ring,
                 const platform::FastClock& clk, const RtLoopOptions& opt, RtLoopStats& st) noexcept {
  constexpr std::int64_t kPeriodNs = 1'000'000;
  StateHash hash;
  hash.init(scenario_seed, scenario_id);
  alignas(64) TickFrame scratch;  // --no-log target
  StageProbe probe;
  std::int64_t first_wake = 0, last_emit = 0;

  if (opt.arm_alloc_guard) alloc::arm();
  for (long k = 0; k < opt.n_ticks; ++k) {
    const std::int64_t deadline = opt.t0_ns + k * kPeriodNs;
    if (opt.realtime) {
      // Overrun: the deadline has already passed, so run immediately (no skipped ticks).
      if (clk.now_ns() < deadline - opt.spin_ns) platform::sleep_until_deadline(deadline - opt.spin_ns);
      while (clk.now_ns() < deadline) platform::cpu_relax();
    }
    const std::uint64_t f_wake = platform::fast_ticks();

    core.tick(k, probe);

    const TickOut<double>& o = core.out();
    hash.fold_tick(static_cast<std::uint64_t>(k), o.ekf18, o.cmd);
    const std::uint64_t faults = core.faults().mask_lane(0, k);
    if (ring) {
      if (TickFrame* slot = ring->claim()) {
        fill_frame(*slot, k, o, hash.h, faults);
        ring->publish();
        ++st.frames_published;
      } else {
        ++st.claim_fail;
      }
    } else {
      fill_frame(scratch, k, o, hash.h, faults);
    }
    const std::uint64_t f_emit = platform::fast_ticks();

    const std::int64_t t_wake = clk.to_ns(f_wake);
    const std::int64_t t_cmd = clk.to_ns(probe.t[kStCtrl]);
    const std::int64_t t_emit = clk.to_ns(f_emit);
    if (k == 0) first_wake = t_wake;
    last_emit = t_emit;
    if (opt.realtime && t_emit > deadline + kPeriodNs) ++st.deadline_miss;
    if (opt.lat_trace) {
      opt.lat_trace[2 * k] = static_cast<std::uint32_t>(t_cmd - t_wake);
      opt.lat_trace[2 * k + 1] =
          opt.realtime ? static_cast<std::uint32_t>(t_wake > deadline ? t_wake - deadline : 0) : 0u;
    }
    if (k >= opt.warmup_ticks) {
      st.tick_to_cmd.record_signed(t_cmd - t_wake);
      st.tick_total.record_signed(t_emit - t_wake);
      if (opt.realtime) {
        st.wake_jitter.record_signed(t_wake - deadline);
        st.sched_to_cmd.record_signed(t_cmd - deadline);
      }
      std::uint64_t prev = f_wake;
      for (int s = 0; s < kNumStages; ++s) {
        const std::uint64_t end = s == kStActEmit ? f_emit : probe.t[s];
        st.stage[s].record_signed(static_cast<std::int64_t>(static_cast<double>(end - prev) * clk.ns_per_tick));
        prev = end;
      }
    }
    st.ticks_run = k + 1;
  }
  if (opt.arm_alloc_guard) st.allocs = alloc::disarm();
  st.final_state_hash = hash.h;
  st.wall_ns = last_emit - first_wake;
}

template void run_rt_loop<TelemetryRing>(SimCore<double>&, std::uint64_t, std::uint64_t, TelemetryRing*,
                                         const platform::FastClock&, const RtLoopOptions&, RtLoopStats&) noexcept;
template void run_rt_loop<TelemetryRingLossless>(SimCore<double>&, std::uint64_t, std::uint64_t,
                                                 TelemetryRingLossless*, const platform::FastClock&,
                                                 const RtLoopOptions&, RtLoopStats&) noexcept;

}  // namespace aero
