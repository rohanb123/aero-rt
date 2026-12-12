#include "aero/mc/mc_cli.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

#include "aero/baseline/naive_engine.hpp"
#include "aero/rt/session.hpp"
#include "aero/sim/config_load.hpp"

namespace aero {

McSetup make_mc_setup(const Config& cfg, std::uint64_t master_seed, ReportOptions* ro) {
  McSetup s;
  s.p = load_sim_params(cfg);
  s.sc = load_scenario_config(cfg);
  s.force_cohort = load_force_cohort(cfg);
  ReportOptions r;
  r.bootstrap_resamples = cfg.integer("bootstrap_resamples", r.bootstrap_resamples);
  r.bootstrap_seed = static_cast<std::uint64_t>(cfg.num("bootstrap_seed", static_cast<double>(r.bootstrap_seed)));
  if (ro) *ro = r;
  cfg.require_all_known();
  s.p.act.init();
  s.trim = trim_level(s.p.plant, s.p.V0, s.p.h0);
  s.master_seed = master_seed;
  return s;
}

McRun run_level(const McSetup& s, const McRunOptions& o, int threads, bool pin) {
  if (o.level == 0) {
    if (o.prop == 1) throw std::runtime_error("level 0 (naive) supports only dense propagation");
    McSetup d = s;
    d.p.ekf.prop = EkfProp::Dense;
    McRun r;
    const auto t0 = std::chrono::steady_clock::now();
    r.results = run_naive(d, o.first, o.n, threads);
    r.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    r.hash = result_hash(r.results);
    return r;
  }
  ThreadPool pool(threads, pin);
  return run_mc(s, o, pool);
}

namespace {

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s%s"
               "usage: aero_mc [options]\n"
               "  --scenarios N (10000)  --first I (0)  --horizon-s S (60)  --master-seed X (20261211)\n"
               "  --threads T (all)  --level L (0 naive .. 6 = lanes W=8; default 6)  --lanes W (sets L4/L5/L6)\n"
               "  --ekf-gate on|off  --ekf-recover on|off  --ekf-prop dense|structured (default: by level)\n"
               "  --ablate-gate          run gate off / gate on / gate on + recovery on the same scenarios\n"
               "  --cohort NAME          run one cohort only\n"
               "  --config FILE (config/default.cfg)  --scenarios-config FILE (config/scenarios.cfg)\n"
               "  --override KEY=VALUE   --out DIR (mc_out)  --per-scenario-csv  --pin  --quiet\n",
               msg, *msg ? "\n" : "");
  std::exit(2);
}

bool parse_onoff(const std::string& v) {
  if (v == "on") return true;
  if (v == "off") return false;
  usage(("expected on|off, got " + v).c_str());
}

void write_file(const std::string& path, const std::string& text) {
  std::ofstream f(path);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << text;
}

}  // namespace

int mc_main(int argc, char** argv) {
  std::size_t n = 10000, first = 0;
  double horizon = 60;
  std::uint64_t master = 20261211;
  int threads = static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
  int level = 6, prop = -1;
  std::string gate, recover, config = "config/default.cfg", scen_config = "config/scenarios.cfg", out = "mc_out";
  bool ablate = false, csv = false, pin = false, quiet = false;
  std::vector<std::pair<std::string, std::string>> ov;
  for (int i = 1; i < argc; ++i) {
    const std::string f = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("missing value for " + f).c_str());
      return argv[++i];
    };
    if (f == "--scenarios") n = std::strtoull(val().c_str(), nullptr, 10);
    else if (f == "--first") first = std::strtoull(val().c_str(), nullptr, 10);
    else if (f == "--horizon-s") horizon = std::strtod(val().c_str(), nullptr);
    else if (f == "--master-seed") master = std::strtoull(val().c_str(), nullptr, 0);
    else if (f == "--threads") threads = std::atoi(val().c_str());
    else if (f == "--level") level = std::atoi(val().c_str());
    else if (f == "--lanes") {
      const int w = std::atoi(val().c_str());
      level = w == 1 ? 4 : w == 4 ? 5 : w == 8 ? 6 : -1;
      if (level < 0) usage("--lanes must be 1, 4 or 8");
    } else if (f == "--ekf-gate") gate = val();
    else if (f == "--ekf-recover") recover = val();
    else if (f == "--ekf-prop") {
      const std::string v = val();
      if (v != "dense" && v != "structured") usage("--ekf-prop must be dense or structured");
      prop = v == "structured" ? 1 : 0;
    } else if (f == "--ablate-gate") ablate = true;
    else if (f == "--cohort") ov.emplace_back("scenario_cohort", val());
    else if (f == "--config") config = val();
    else if (f == "--scenarios-config") scen_config = val();
    else if (f == "--override") {
      const std::string kv = val();
      const auto eq = kv.find('=');
      if (eq == std::string::npos) usage("--override expects KEY=VALUE");
      ov.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    } else if (f == "--out") out = val();
    else if (f == "--per-scenario-csv") csv = true;
    else if (f == "--pin") pin = true;
    else if (f == "--quiet") quiet = true;
    else if (f == "-h" || f == "--help") usage("");
    else usage(("unknown flag " + f).c_str());
  }
  if (level < 0 || level > 6) usage("--level must be 0..6");
  if (threads < 1) threads = 1;

  Config cfg = config.empty() ? Config{} : Config::from_file(config);
  if (!scen_config.empty()) cfg.merge(Config::from_file(scen_config));
  cfg.set("horizon_s", std::to_string(horizon));
  if (!gate.empty()) cfg.set("ekf_gate", parse_onoff(gate) ? "on" : "off");
  if (!recover.empty()) cfg.set("ekf_recover", parse_onoff(recover) ? "on" : "off");
  for (const auto& [k, v] : ov) cfg.set(k, v);
  ReportOptions ro;
  const McSetup setup = make_mc_setup(cfg, master, &ro);

  McRunOptions o;
  o.first = first;
  o.n = n;
  o.level = level;
  o.prop = prop;

  std::filesystem::create_directories(out);
  std::atomic<bool> done{false};
  std::thread monitor([&] {
    auto last = std::chrono::steady_clock::now();
    while (!done.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const auto now = std::chrono::steady_clock::now();
      if (!quiet && now - last >= std::chrono::seconds(1)) {
        std::fprintf(stderr, "\r  %llu / %zu scenarios", static_cast<unsigned long long>(mc_progress().load()), n);
        last = now;
      }
    }
  });

  struct Arm {
    std::string name;
    McSetup s;
    McRun run;
  };
  std::vector<Arm> arms;
  if (ablate) {
    McSetup off = setup, on = setup, rec = setup;
    off.p.ekf.gating = false;
    off.p.ekf.recover = false;
    on.p.ekf.gating = true;
    on.p.ekf.recover = false;
    rec.p.ekf.gating = true;
    rec.p.ekf.recover = true;
    arms.push_back({"gate_off", off, {}});
    arms.push_back({"gate_on", on, {}});
    arms.push_back({"gate_on_recovery", rec, {}});
  } else {
    arms.push_back({"main", setup, {}});
  }
  for (auto& a : arms) {
    if (!quiet) std::fprintf(stderr, "running %s: %zu scenarios, L%d, %d threads\n", a.name.c_str(), n, level, threads);
    a.run = run_level(a.s, o, threads, pin);
    if (!quiet) std::fprintf(stderr, "\r  %zu / %zu scenarios in %.1f s\n", n, n, a.run.wall_s);
  }
  done.store(true);
  monitor.join();

  // The primary arm for the summary: the one matching the requested gate settings.
  std::size_t primary = 0;
  if (ablate) primary = setup.p.ekf.gating ? (setup.p.ekf.recover ? 2 : 1) : 0;
  const McRun& R = arms[primary].run;
  const char* prop_name = (prop < 0 ? level_uses_structured(level) : prop == 1) ? "structured" : "dense";
  const int lanes = level == 4 ? 1 : level == 5 ? 4 : level == 6 ? 8 : 1;
  char hash[32];
  std::snprintf(hash, sizeof hash, "%016llx", static_cast<unsigned long long>(R.hash));
  char chash[32];
  std::snprintf(chash, sizeof chash, "%016llx", static_cast<unsigned long long>(cfg.hash()));
  std::ostringstream hdr;
  hdr << "\"tool\":\"aero_mc\",\"master_seed\":" << master << ",\"first\":" << first << ",\"scenarios\":" << n
      << ",\"horizon_s\":" << horizon << ",\"level\":" << level << ",\"lanes\":" << lanes << ",\"threads\":" << threads
      << ",\"ekf_prop\":\"" << prop_name << "\",\"ekf_gate\":" << (arms[primary].s.p.ekf.gating ? "true" : "false")
      << ",\"ekf_recover\":" << (arms[primary].s.p.ekf.recover ? "true" : "false") << ",\"primary_arm\":\""
      << arms[primary].name << "\",\"wall_s\":" << R.wall_s << ",\"scenarios_per_s\":" << (static_cast<double>(n) / R.wall_s)
      << ",\"sim_s_per_wall_s\":" << (static_cast<double>(n) * horizon / R.wall_s) << ",\"result_hash\":\"" << hash
      << "\",\"config_hash\":\"" << chash << "\",\"build_id\":\"" << build_id() << "\"";
  std::vector<ArmResults> ar;
  if (ablate)
    for (const auto& a : arms) ar.push_back({a.name, &a.run.results});
  const auto [json, md] = make_report(R.results, ar, ro, hdr.str());
  write_file(out + "/mc_summary.json", json);
  std::ostringstream mdh;
  mdh << md << "\n---\n" << n << " scenarios x " << horizon << " s, master seed " << master << ", level L" << level
      << " (" << prop_name << " covariance propagation), " << threads << " threads, " << R.wall_s
      << " s wall. result_hash " << hash << ".\n";
  write_file(out + "/mc_summary.md", mdh.str());
  write_file(out + "/mc_hash.txt", std::string(hash) + "\n");
  write_file(out + "/platform.json", platform_json(pin ? 0 : -1) + "\n");
  if (csv) write_file(out + "/mc_scenarios.csv", results_csv(R.results));
  if (!quiet) {
    std::uint64_t f = 0;
    for (const auto& r : R.results) f += r.failed() ? 1 : 0;
    std::printf("aero_mc: %zu scenarios, %llu failures, %.1f s wall (%.1f scenarios/s), result_hash %s -> %s/\n", n,
                static_cast<unsigned long long>(f), R.wall_s, static_cast<double>(n) / R.wall_s, hash, out.c_str());
  }
  return 0;
}

}  // namespace aero
