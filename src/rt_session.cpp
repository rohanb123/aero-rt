#include "aero/rt/session.hpp"

#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "aero/core/config.hpp"
#include "aero/sim/config_load.hpp"

#if defined(__unix__) || defined(__APPLE__)
#include <sys/utsname.h>
#include <unistd.h>
#endif

#ifndef AERO_BUILD_ID
#define AERO_BUILD_ID "unknown"
#endif
#ifndef AERO_CXX_FLAGS
#define AERO_CXX_FLAGS ""
#endif

namespace aero {

const char* build_id() noexcept { return AERO_BUILD_ID; }

namespace {

std::string read_first_line(const char* path) {
  std::ifstream in(path);
  std::string s;
  if (in) std::getline(in, s);
  return s;
}

std::string json_escape(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      o += ' ';
    } else {
      o += c;
    }
  }
  return o;
}

std::string cpuinfo_field(const std::string& key) {
  std::ifstream in("/proc/cpuinfo");
  std::string line;
  while (std::getline(in, line))
    if (line.rfind(key, 0) == 0) {
      const auto c = line.find(':');
      if (c != std::string::npos) return line.substr(c + 2);
    }
  return {};
}

std::string cmdline_param(const std::string& cmdline, const std::string& key) {
  std::istringstream ss(cmdline);
  std::string tok;
  while (ss >> tok)
    if (tok.rfind(key + "=", 0) == 0) return tok.substr(key.size() + 1);
  return {};
}

std::string detect_virtualization() {
  std::string v;
#if defined(__linux__)
  if (std::FILE* p = ::popen("systemd-detect-virt 2>/dev/null", "r")) {
    char buf[64] = {};
    if (std::fgets(buf, sizeof buf, p)) v = buf;
    ::pclose(p);
    while (!v.empty() && (v.back() == '\n' || v.back() == ' ')) v.pop_back();
  }
  if (v.empty() || v == "none") {
    const std::string flags = cpuinfo_field("flags");
    if (flags.find(" hypervisor") != std::string::npos) v = "hypervisor";
    const std::string prod = read_first_line("/sys/class/dmi/id/product_name");
    for (const char* k : {"KVM", "VMware", "VirtualBox", "QEMU", "Virtual Machine", "Google Compute", "HVM"})
      if (prod.find(k) != std::string::npos) v = prod;
  }
#endif
  return v.empty() ? "none" : v;
}

struct PlatformFacts {
  int pinned_cpu = -1;
  bool fifo = false, mlock = false, ftz = false;
  double timer_overhead_ns = 0;
  double resolution_ns = 0;
};

std::string platform_json_impl(const PlatformFacts& pf) {
  std::string os = "unknown", kernel, arch;
#if defined(__unix__) || defined(__APPLE__)
  utsname u{};
  if (::uname(&u) == 0) {
    os = u.sysname;
    kernel = u.release;
    arch = u.machine;
  }
#endif
  std::string cpu = cpuinfo_field("model name");
  if (cpu.empty()) cpu = cpuinfo_field("Model");
  const unsigned ncpu = std::thread::hardware_concurrency();
  const std::string smt = read_first_line("/sys/devices/system/cpu/smt/active");
  const std::string gov = read_first_line("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor");
  const std::string cmdline = read_first_line("/proc/cmdline");
  const std::string flags = cpuinfo_field("flags");
  const bool tsc_inv = flags.find("constant_tsc") != std::string::npos && flags.find("nonstop_tsc") != std::string::npos;
  std::ostringstream j;
  j << "{\"os\":\"" << json_escape(os) << "\",\"kernel\":\"" << json_escape(kernel) << "\",\"arch\":\""
    << json_escape(arch) << "\",\"cpu_model\":\"" << json_escape(cpu) << "\",\"logical_cpus\":" << ncpu
    << ",\"smt\":\"" << (smt.empty() ? "unknown" : json_escape(smt)) << "\",\"compiler\":\"" << json_escape(__VERSION__)
    << "\",\"flags\":\"" << json_escape(AERO_CXX_FLAGS) << "\",\"governor\":\""
    << (gov.empty() ? "unknown" : json_escape(gov)) << "\",\"isolcpus\":\""
    << json_escape(cmdline_param(cmdline, "isolcpus")) << "\",\"nohz_full\":\""
    << json_escape(cmdline_param(cmdline, "nohz_full")) << "\",\"virtualized\":\""
    << json_escape(detect_virtualization()) << "\",\"pinned_cpu\":" << pf.pinned_cpu
    << ",\"sched_fifo_granted\":" << (pf.fifo ? "true" : "false")
    << ",\"mlock_granted\":" << (pf.mlock ? "true" : "false") << ",\"ftz\":" << (pf.ftz ? "true" : "false")
    << ",\"tsc_invariant\":" << (tsc_inv ? "true" : "false") << ",\"timer_overhead_ns\":" << pf.timer_overhead_ns
    << ",\"fast_clock_resolution_ns\":" << pf.resolution_ns
    << ",\"build_id\":\"" << json_escape(AERO_BUILD_ID) << "\"}";
  return j.str();
}

void hist_json(std::ostringstream& j, const char* name, const LatHist& h) {
  j << "\"" << name << "\":{\"count\":" << h.count() << ",\"mean\":" << h.mean() << ",\"p50\":"
    << h.value_at_percentile(50) << ",\"p90\":" << h.value_at_percentile(90)
    << ",\"p99\":" << h.value_at_percentile(99) << ",\"p99_9\":" << h.value_at_percentile(99.9)
    << ",\"p99_99\":" << h.value_at_percentile(99.99) << ",\"max\":" << h.max() << "}";
}

void hist_line(std::FILE* out, const char* name, const LatHist& h) {
  if (h.count() == 0) return;
  std::fprintf(out, "  %-16s p50 %8.2f  p90 %8.2f  p99 %8.2f  p99.9 %8.2f  p99.99 %8.2f  max %9.2f  (us)\n", name,
               static_cast<double>(h.value_at_percentile(50)) / 1e3, static_cast<double>(h.value_at_percentile(90)) / 1e3,
               static_cast<double>(h.value_at_percentile(99)) / 1e3,
               static_cast<double>(h.value_at_percentile(99.9)) / 1e3,
               static_cast<double>(h.value_at_percentile(99.99)) / 1e3, static_cast<double>(h.max()) / 1e3);
}

template <class Ring>
void run_with_ring(const SessionOptions& o, SimCore<double>& core, const SimSetup&, const FileHeader& hdr,
                   const platform::FastClock& clk, RtLoopOptions& lo, SessionResult& r, bool& mlock_ok) {
  auto ring = o.no_log && o.udp_target.empty() ? nullptr : std::make_unique<Ring>();
  UdpSink udp;
  if (!o.udp_target.empty()) {
    std::string err;
    if (!udp.open(o.udp_target, err)) throw std::runtime_error("--udp: " + err);
  }
  std::unique_ptr<LogWriter<Ring>> writer;
  if (ring) {
    platform::prefault(const_cast<TickFrame*>(ring->debug_slots()), sizeof(TickFrame) * Ring::capacity);
    writer = std::make_unique<LogWriter<Ring>>(*ring, o.no_log ? std::string{} : o.log_path, hdr,
                                               o.udp_target.empty() ? nullptr : &udp, o.writer_cpu);
  }
  // Every buffer the loop touches now exists: lock what is resident.
  if (o.mlock) {
    mlock_ok = platform::lock_memory() == platform::Status::Ok;
    if (!mlock_ok && !o.quiet) std::fprintf(stderr, "warning: mlockall failed (RLIMIT_MEMLOCK?); continuing\n");
  }
  // Settle, then fix tick 0's deadline a little in the future.
  if (o.settle_ms > 0)
    std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long>(o.settle_ms * 1000.0)));
  lo.t0_ns = platform::deadline_clock_ns() + 2'000'000;
  run_rt_loop(core, hdr.scenario_seed, hdr.scenario_id, ring.get(), clk, lo, *r.loop);
  if (ring) {
    r.ring_dropped = ring->dropped();
    r.writer = writer->finish(r.ring_dropped, r.loop->final_state_hash);
  }
}

}  // namespace

std::string platform_json(int pinned_cpu, bool fifo, bool mlock, bool ftz) {
  PlatformFacts pf;
  pf.pinned_cpu = pinned_cpu;
  pf.fifo = fifo;
  pf.mlock = mlock;
  pf.ftz = ftz;
  const platform::FastClock clk = platform::FastClock::calibrate(3, 20);
  pf.timer_overhead_ns = platform::timer_overhead_ns(clk);
  pf.resolution_ns = clk.ns_per_tick;
  return platform_json_impl(pf);
}

int run_session(const SessionOptions& o, SessionResult& r, std::FILE* out) {
  // 1. Config and scenario.
  Config cfg = o.config_path.empty() ? Config{} : Config::from_file(o.config_path);
  for (const auto& [k, v] : o.overrides) cfg.set(k, v);
  const SimSetup s = make_setup(cfg, o.seed, o.scenario_id);
  r.config_hash = s.config_hash;
  r.cohort = s.sp.cohort;
  r.fault_mask = s.sp.fault_mask;
  if (o.duration_s <= 0) throw std::runtime_error("--duration-s must be positive");

  std::uint32_t hflags = 0;
  if (o.ftz) hflags |= kHdrFtz;
  if (o.lossless) hflags |= kHdrLossless;
  if (!s.p.ekf.gating) hflags |= kHdrGatingOff;
  if (s.p.ekf.prop == EkfProp::Structured) hflags |= kHdrStructuredCov;
  if (s.p.ekf.recover) hflags |= kHdrRecovery;
  const long n_ticks = std::lround(o.duration_s * 1000.0);
  const FileHeader hdr =
      make_header(o.seed, o.scenario_id, s.config_hash, hflags, static_cast<std::uint64_t>(n_ticks), build_id());

  auto core = std::make_unique<SimCore<double>>();
  start_core(*core, s);

  r.loop = std::make_unique<RtLoopStats>();
  std::vector<std::uint32_t> trace;
  if (!o.lat_trace_path.empty()) trace.assign(static_cast<std::size_t>(2 * n_ticks), 0u);

  // 2. Platform: memory lock, affinity, priority, FTZ, clock calibration.
  PlatformFacts pf;
  if (o.pin_cpu >= 0) {
    const auto st = platform::pin_current_thread(o.pin_cpu);
    if (st == platform::Status::Ok)
      pf.pinned_cpu = o.pin_cpu;
    else if (!o.quiet)
      std::fprintf(out, "warning: --pin-cpu %d: %s\n", o.pin_cpu, platform::to_string(st));
  }
  if (o.fifo_prio > 0) {
    const auto st = platform::set_fifo_priority(o.fifo_prio);
    pf.fifo = st == platform::Status::Ok;
    if (!pf.fifo && !o.quiet) std::fprintf(out, "warning: --fifo %d: %s (continuing)\n", o.fifo_prio, platform::to_string(st));
  }
  if (o.ftz) pf.ftz = platform::enable_ftz_daz() == platform::Status::Ok;
  const platform::FastClock clk = platform::FastClock::calibrate();
  pf.timer_overhead_ns = platform::timer_overhead_ns(clk);
  pf.resolution_ns = clk.ns_per_tick;
  r.timer_overhead_ns = pf.timer_overhead_ns;

  RtLoopOptions lo;
  lo.n_ticks = n_ticks;
  lo.warmup_ticks = std::min<long>(n_ticks, std::lround(o.warmup_s * 1000.0));
  lo.realtime = o.realtime;
  lo.spin_ns = static_cast<std::int64_t>(o.spin_us * 1000.0);
  lo.lat_trace = trace.empty() ? nullptr : trace.data();

  // 3. Writer thread, hot loop, footer.
  if (o.lossless)
    run_with_ring<TelemetryRingLossless>(o, *core, s, hdr, clk, lo, r, pf.mlock);
  else
    run_with_ring<TelemetryRing>(o, *core, s, hdr, clk, lo, r, pf.mlock);
  r.clock_drift_ppm = clk.drift_ppm();
  r.scenario = metrics_result(core->metrics(), 0);
  r.platform_json = platform_json_impl(pf);

  const RtLoopStats& L = *r.loop;
  r.exit_code = 0;
  if (L.allocs.allocs != 0 || L.allocs.frees != 0) r.exit_code = 3;
  if (r.writer.io_error) r.exit_code = 4;

  // 4. Outputs.
  if (!trace.empty()) {
    std::FILE* f = std::fopen(o.lat_trace_path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot write " + o.lat_trace_path);
    std::fprintf(f, "tick,tick_to_cmd_ns,wake_jitter_ns\n");
    for (long k = 0; k < L.ticks_run; ++k)
      std::fprintf(f, "%ld,%u,%u\n", k, trace[static_cast<std::size_t>(2 * k)],
                   trace[static_cast<std::size_t>(2 * k + 1)]);
    std::fclose(f);
  }
  if (!o.hist_dir.empty()) {
    const std::string d = o.hist_dir + "/";
    L.wake_jitter.dump_csv((d + "wake_jitter_ns.csv").c_str());
    L.tick_to_cmd.dump_csv((d + "tick_to_cmd_ns.csv").c_str());
    L.tick_total.dump_csv((d + "tick_total_ns.csv").c_str());
    L.sched_to_cmd.dump_csv((d + "sched_to_cmd_ns.csv").c_str());
    for (int i = 0; i < kNumStages; ++i) L.stage[i].dump_csv((d + "stage_" + kStageNames[i] + "_ns.csv").c_str());
  }
  const double sim_s = static_cast<double>(L.ticks_run) / 1000.0;
  const double wall_s = static_cast<double>(L.wall_ns) / 1e9;
  if (!o.json_path.empty()) {
    std::ostringstream j;
    j << "{\"tool\":\"aero_rt\",\"platform\":" << r.platform_json << ",\"run\":{\"seed\":" << o.seed
      << ",\"scenario_id\":" << o.scenario_id << ",\"cohort\":\"" << cohort_name(r.cohort) << "\",\"fault_mask\":"
      << r.fault_mask << ",\"config_hash\":\"" << std::hex << r.config_hash << std::dec << "\",\"pace\":\""
      << (o.realtime ? "realtime" : "asap") << "\",\"spin_us\":" << o.spin_us << ",\"duration_s\":" << o.duration_s
      << ",\"warmup_s\":" << o.warmup_s << ",\"log\":" << (o.no_log ? "false" : "true")
      << ",\"udp\":" << (o.udp_target.empty() ? "false" : "true") << ",\"lossless\":" << (o.lossless ? "true" : "false")
      << ",\"ticks\":" << L.ticks_run << ",\"wall_s\":" << wall_s << ",\"sim_per_wall\":" << (wall_s > 0 ? sim_s / wall_s : 0)
      << ",\"final_state_hash\":\"" << std::hex << L.final_state_hash << std::dec << "\"},\"latency_ns\":{";
    hist_json(j, "wake_jitter_ns", L.wake_jitter);
    j << ",";
    hist_json(j, "tick_to_cmd_ns", L.tick_to_cmd);
    j << ",";
    hist_json(j, "tick_total_ns", L.tick_total);
    j << ",";
    hist_json(j, "sched_to_cmd_ns", L.sched_to_cmd);
    j << ",\"stage_ns\":{";
    for (int i = 0; i < kNumStages; ++i) {
      if (i) j << ",";
      hist_json(j, kStageNames[i], L.stage[i]);
    }
    j << "}},\"counters\":{\"deadline_miss\":" << L.deadline_miss << ",\"claim_fail\":" << L.claim_fail
      << ",\"ring_dropped\":" << r.ring_dropped << ",\"frames_written\":" << r.writer.frames_written
      << ",\"udp_sent\":" << r.writer.udp_sent << ",\"udp_dropped\":" << r.writer.udp_dropped
      << ",\"ring_high_water\":" << r.writer.high_water << ",\"hot_path_allocs\":" << L.allocs.allocs
      << ",\"hot_path_frees\":" << L.allocs.frees << ",\"alloc_hook\":" << (alloc::hook_active() ? "true" : "false")
      << ",\"clock_drift_ppm\":" << r.clock_drift_ppm << "},\"scenario\":{\"fail_bits\":" << r.scenario.fail_bits
      << ",\"max_abs_e_h\":" << r.scenario.max_abs_e_h << ",\"rms_pos_err\":" << r.scenario.rms_pos_err
      << ",\"mean_nees\":" << (std::isnan(r.scenario.mean_nees) ? -1.0 : r.scenario.mean_nees) << "}}\n";
    std::ofstream f(o.json_path);
    if (!f) throw std::runtime_error("cannot write " + o.json_path);
    f << j.str();
  }
  if (!o.quiet) {
    std::fprintf(out, "aero_rt  seed=%llu id=%llu cohort=%s faults=0x%x config_hash=%016llx build=%s\n",
                 static_cast<unsigned long long>(o.seed), static_cast<unsigned long long>(o.scenario_id),
                 cohort_name(r.cohort), r.fault_mask, static_cast<unsigned long long>(r.config_hash), build_id());
    std::fprintf(out, "run      pace=%s ticks=%ld sim_s=%.3f wall_s=%.3f sim_per_wall=%.1f\n",
                 o.realtime ? "realtime" : "asap", L.ticks_run, sim_s, wall_s, wall_s > 0 ? sim_s / wall_s : 0.0);
    std::fprintf(out, "latency  (after %.1f s warm-up)\n", o.warmup_s);
    hist_line(out, "wake_jitter", L.wake_jitter);
    hist_line(out, "sched_to_cmd", L.sched_to_cmd);
    hist_line(out, "tick_to_cmd", L.tick_to_cmd);
    hist_line(out, "tick_total", L.tick_total);
    for (int i = 0; i < kNumStages; ++i) hist_line(out, kStageNames[i], L.stage[i]);
    std::fprintf(out,
                 "counters deadline_miss=%llu claim_fail=%llu frames_written=%llu udp_sent=%llu udp_dropped=%llu "
                 "ring_high_water=%llu\n",
                 static_cast<unsigned long long>(L.deadline_miss), static_cast<unsigned long long>(L.claim_fail),
                 static_cast<unsigned long long>(r.writer.frames_written),
                 static_cast<unsigned long long>(r.writer.udp_sent), static_cast<unsigned long long>(r.writer.udp_dropped),
                 static_cast<unsigned long long>(r.writer.high_water));
    std::fprintf(out, "         hot_path_allocs=%llu (hook %s) clock_drift_ppm=%.2f timer_overhead_ns=%.1f\n",
                 static_cast<unsigned long long>(L.allocs.allocs), alloc::hook_active() ? "on" : "off",
                 r.clock_drift_ppm, r.timer_overhead_ns);
    std::fprintf(out, "scenario max|e_h|=%.2f m rms_pos_err=%.2f m NEES=%.2f fail_bits=0x%x final_hash=%016llx\n",
                 r.scenario.max_abs_e_h, r.scenario.rms_pos_err, r.scenario.mean_nees, r.scenario.fail_bits,
                 static_cast<unsigned long long>(L.final_state_hash));
    if (!o.no_log) std::fprintf(out, "log      %s\n", o.log_path.c_str());
    if (r.exit_code == 3) std::fprintf(out, "FAIL: allocations on the hot path\n");
    if (r.exit_code == 4) std::fprintf(out, "FAIL: log I/O error\n");
  }
  return r.exit_code;
}

}  // namespace aero
