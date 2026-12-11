// aero_rt: Mode 1 driver. This is the minimal closed-loop runner (scalar core, no log,
// pace asap); pacing, logging and latency histograms are added with the real-time runner.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>

#include "aero/core/config.hpp"
#include "aero/sim/sim_core.hpp"

namespace {

struct Args {
  std::uint64_t seed = 1;
  std::uint64_t scenario_id = 0;
  int cohort = -1;  // -1: drawn from the cohort mix
  double duration_s = -1;  // -1: horizon_s from the config
  std::string config;
  std::string pace = "asap";
  bool no_log = false;
};

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "aero_rt: %s\n"
               "usage: aero_rt --no-log --pace asap [--seed S] [--scenario-id I] [--cohort NAME]\n"
               "               [--duration-s D] [--config FILE]\n",
               msg);
  std::exit(2);
}

int parse_cohort(const std::string& s) {
  for (int c = 0; c < aero::kNumCohorts; ++c)
    if (s == aero::cohort_name(c)) return c;
  usage(("unknown cohort: " + s).c_str());
}

Args parse(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string f = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("missing value for " + f).c_str());
      return argv[++i];
    };
    if (f == "--seed") a.seed = std::strtoull(val().c_str(), nullptr, 0);
    else if (f == "--scenario-id") a.scenario_id = std::strtoull(val().c_str(), nullptr, 0);
    else if (f == "--cohort") a.cohort = parse_cohort(val());
    else if (f == "--duration-s") a.duration_s = std::strtod(val().c_str(), nullptr);
    else if (f == "--config") a.config = val();
    else if (f == "--pace") a.pace = val();
    else if (f == "--no-log") a.no_log = true;
    else if (f == "-h" || f == "--help") usage("help");
    else usage(("unknown flag: " + f).c_str());
  }
  if (a.pace != "asap") usage("only --pace asap is supported in this build");
  if (!a.no_log) usage("logging is not available in this build; pass --no-log");
  return a;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace aero;
  try {
    const Args a = parse(argc, argv);
    const Config cfg = a.config.empty() ? Config{} : Config::from_file(a.config);
    SimParams p = load_sim_params(cfg);
    const ScenarioConfig sc = load_scenario_config(cfg);
    cfg.require_all_known();
    p.act.init();
    const double horizon = a.duration_s > 0 ? a.duration_s : p.horizon_s;
    const ScenarioParams sp = make_scenario(a.seed, a.scenario_id, sc, horizon, a.cohort);
    const TrimResult trim = trim_level(p.plant, p.V0, p.h0);

    SimCore<double> core;
    core.setup(p, trim, sc);
    core.set_lane(0, sp);
    core.start();
    const long n = std::lround(horizon / p.sched.dt);
    const auto t0 = std::chrono::steady_clock::now();
    long k = 0;
    for (; k < n; ++k) {
      core.tick(k);
      if (lane(core.metrics().terminated, 0)) { ++k; break; }
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const ScenarioResult r = metrics_result(core.metrics(), 0);
    const double ticks = static_cast<double>(k);

    std::printf("scenario  seed=%llu id=%llu cohort=%s faults=0x%x sigma_turb=%.3f config_hash=%016llx\n",
                static_cast<unsigned long long>(a.seed), static_cast<unsigned long long>(a.scenario_id),
                cohort_name(sp.cohort), sp.fault_mask, sp.sigma_turb,
                static_cast<unsigned long long>(cfg.hash()));
    std::printf("run       ticks=%ld sim_s=%.3f wall_s=%.4f sim_per_wall=%.1f ticks_per_s=%.0f\n", k,
                ticks * p.sched.dt, wall, ticks * p.sched.dt / wall, ticks / wall);
    std::printf("tracking  max|e_h|=%.2f m  rms e_h=%.2f m  max|e_psi|=%.2f deg  max|e_V|=%.2f m/s\n",
                r.max_abs_e_h, r.rms_e_h, r.max_abs_e_psi * 180.0 / M_PI, r.max_abs_e_V);
    std::printf("estimator rms pos=%.2f m  max pos=%.2f m  rms vel=%.3f m/s  max att=%.2f deg  NEES=%.2f\n",
                r.rms_pos_err, r.max_pos_err, r.rms_vel_err, r.max_att_err * 180.0 / M_PI, r.mean_nees);
    std::printf("result    fail_bits=0x%x lockout_bits=0x%x %s\n", r.fail_bits, r.lockout_bits,
                r.failed() ? "FAILED" : "ok");
    return r.failed() ? 1 : 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "aero_rt: %s\n", e.what());
    return 2;
  }
}
