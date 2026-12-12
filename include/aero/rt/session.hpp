// One complete Mode 1 run: config, scenario, trim, ring and writer, platform setup,
// clock calibration, the hot loop, footer, summary and JSON. aero_rt is a thin CLI over
// run_session(); tests call it directly.
#pragma once

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "aero/io/log_writer.hpp"
#include "aero/rt/rt_loop.hpp"
#include "aero/sim/metrics.hpp"

namespace aero {

struct SessionOptions {
  std::uint64_t seed = 1;
  std::uint64_t scenario_id = 0;
  std::string config_path;
  std::vector<std::pair<std::string, std::string>> overrides;
  double duration_s = 60.0;
  double warmup_s = 2.0;
  bool realtime = true;
  double spin_us = 50.0;
  int pin_cpu = -1;
  int writer_cpu = -1;
  int fifo_prio = 0;  // 0: no SCHED_FIFO
  bool no_log = false;
  std::string log_path = "aero_rt.alog";
  std::string udp_target;  // empty: no UDP
  bool lossless = false;
  bool ftz = false;
  bool mlock = true;
  double settle_ms = 100.0;
  std::string json_path;
  std::string lat_trace_path;
  std::string hist_dir;  // write one CSV per histogram here
  bool quiet = false;
};

struct SessionResult {
  std::unique_ptr<RtLoopStats> loop;
  LogWriterStats writer{};
  std::uint64_t ring_dropped = 0;
  std::uint64_t config_hash = 0;
  ScenarioResult scenario{};
  int cohort = 0;
  std::uint32_t fault_mask = 0;
  double clock_drift_ppm = 0;
  double timer_overhead_ns = 0;
  std::string platform_json;
  int exit_code = 0;
};

// Returns the process exit code: 0 ok, 3 hot-path allocations, 4 log I/O error.
// Throws std::exception on configuration or setup errors.
int run_session(const SessionOptions& o, SessionResult& r, std::FILE* out = stdout);

// Platform block (OS, CPU, governor, virtualization, compiler, flags...) for result JSON.
std::string platform_json(int pinned_cpu = -1, bool fifo = false, bool mlock = false, bool ftz = false);

// Build identifier written into log headers: git short hash + compiler id.
const char* build_id() noexcept;

}  // namespace aero
