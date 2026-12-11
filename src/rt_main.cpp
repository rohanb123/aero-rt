// aero_rt: Mode 1 real-time loop. See `aero_rt --help`.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>

#include "aero/rt/session.hpp"

namespace {

[[noreturn]] void usage(const char* msg, int code = 2) {
  std::fprintf(code ? stderr : stdout,
               "%s%s"
               "usage: aero_rt [options]\n"
               "  --seed S --scenario-id I       scenario (master seed, index)\n"
               "  --config FILE                  key = value config (default: built-in values)\n"
               "  --override KEY=VALUE           override one config key (repeatable)\n"
               "  --cohort NAME                  shorthand for --override scenario_cohort=NAME\n"
               "  --duration-s D (60)            --warmup-s W (2): excluded from histograms\n"
               "  --pace realtime|asap           realtime (default) or back-to-back ticks\n"
               "  --spin-us N (50)               sleep until deadline - N us, then spin\n"
               "  --pin-cpu C  --writer-cpu C  --fifo PRIO  --no-mlock  --ftz\n"
               "  --log PATH (aero_rt.alog) | --no-log    --udp HOST:PORT    --lossless\n"
               "  --json PATH  --lat-trace PATH  --hist-dir DIR  --quiet\n"
               "exit codes: 0 ok, 2 usage/config error, 3 hot-path allocations, 4 log I/O error\n",
               msg, *msg ? "\n" : "");
  std::exit(code);
}

}  // namespace

int main(int argc, char** argv) {
  aero::SessionOptions o;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string f = argv[i];
      auto val = [&]() -> std::string {
        if (i + 1 >= argc) usage(("aero_rt: missing value for " + f).c_str());
        return argv[++i];
      };
      auto num = [&]() { return std::strtod(val().c_str(), nullptr); };
      if (f == "--seed") o.seed = std::strtoull(val().c_str(), nullptr, 0);
      else if (f == "--scenario-id") o.scenario_id = std::strtoull(val().c_str(), nullptr, 0);
      else if (f == "--config") o.config_path = val();
      else if (f == "--override") {
        const std::string kv = val();
        const auto eq = kv.find('=');
        if (eq == std::string::npos) usage(("aero_rt: --override expects KEY=VALUE, got " + kv).c_str());
        o.overrides.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
      } else if (f == "--cohort") o.overrides.emplace_back("scenario_cohort", val());
      else if (f == "--duration-s") o.duration_s = num();
      else if (f == "--warmup-s") o.warmup_s = num();
      else if (f == "--pace") {
        const std::string p = val();
        if (p != "realtime" && p != "asap") usage("aero_rt: --pace must be realtime or asap");
        o.realtime = p == "realtime";
      } else if (f == "--spin-us") o.spin_us = num();
      else if (f == "--pin-cpu") o.pin_cpu = static_cast<int>(num());
      else if (f == "--writer-cpu") o.writer_cpu = static_cast<int>(num());
      else if (f == "--fifo") o.fifo_prio = static_cast<int>(num());
      else if (f == "--no-mlock") o.mlock = false;
      else if (f == "--ftz") o.ftz = true;
      else if (f == "--log") o.log_path = val();
      else if (f == "--no-log") o.no_log = true;
      else if (f == "--udp") o.udp_target = val();
      else if (f == "--lossless") o.lossless = true;
      else if (f == "--json") o.json_path = val();
      else if (f == "--lat-trace") o.lat_trace_path = val();
      else if (f == "--hist-dir") o.hist_dir = val();
      else if (f == "--quiet") o.quiet = true;
      else if (f == "-h" || f == "--help") usage("", 0);
      else usage(("aero_rt: unknown flag " + f).c_str());
    }
    aero::SessionResult r;
    return aero::run_session(o, r);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "aero_rt: %s\n", e.what());
    return 2;
  }
}
