// Helpers for log/replay tests: a per-process temp directory and quiet sessions.
#pragma once

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <unistd.h>

#include "aero/rt/session.hpp"

namespace aero::test {

inline std::string temp_dir() {
  static const std::string d = [] {
    const auto p = std::filesystem::temp_directory_path() / ("aero_tests_" + std::to_string(::getpid()));
    std::filesystem::create_directories(p);
    return p.string();
  }();
  return d;
}

inline std::string temp_path(const std::string& name) { return temp_dir() + "/" + name; }

inline SessionOptions quiet_asap(std::uint64_t seed, std::uint64_t id, double duration_s, const std::string& log) {
  SessionOptions o;
  o.seed = seed;
  o.scenario_id = id;
  o.duration_s = duration_s;
  o.warmup_s = 0;
  o.realtime = false;
  o.lossless = true;
  o.mlock = false;
  o.settle_ms = 0;
  o.quiet = true;
  if (log.empty()) {
    o.no_log = true;
  } else {
    o.log_path = log;
  }
  return o;
}

inline std::vector<unsigned char> slurp(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

inline void spit(const std::string& path, const std::vector<unsigned char>& b) {
  std::ofstream out(path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
}

}  // namespace aero::test
