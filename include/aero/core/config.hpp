// Setup-only `key = value` configuration. May allocate; never used on
// the hot path. Every key read is recorded with its effective value, and the canonical
// text (sorted `key=value` lines, numbers as %.17g) is hashed with FNV-1a 64 into the
// log header's config_hash. Keys present in a file but never read are an error.
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace aero {

class Config {
 public:
  Config() = default;

  static Config from_file(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open config: " + path);
    std::stringstream ss;
    ss << in.rdbuf();
    return from_string(ss.str(), path);
  }

  static Config from_string(const std::string& text, const std::string& origin = "<string>") {
    Config c;
    std::istringstream in(text);
    std::string line;
    int lineno = 0;
    while (std::getline(in, line)) {
      ++lineno;
      const auto hash = line.find('#');
      if (hash != std::string::npos) line.resize(hash);
      const auto eq = line.find('=');
      const std::string k = trim(line.substr(0, eq == std::string::npos ? line.size() : eq));
      if (k.empty()) continue;
      if (eq == std::string::npos)
        throw std::runtime_error(origin + ":" + std::to_string(lineno) + ": expected key = value");
      c.set(k, trim(line.substr(eq + 1)));
    }
    return c;
  }

  // Later sets override earlier ones (used for --override key=value).
  void set(const std::string& key, const std::string& value) { kv_[key] = value; }
  void merge(const Config& other) {
    for (const auto& [k, v] : other.kv_) kv_[k] = v;
  }

  double num(const std::string& key, double def) const {
    double v = def;
    if (auto it = kv_.find(key); it != kv_.end()) {
      char* end = nullptr;
      v = std::strtod(it->second.c_str(), &end);
      if (end == it->second.c_str() || *end != '\0')
        throw std::runtime_error("config key '" + key + "': not a number: " + it->second);
    }
    used_[key] = fmt_num(v);
    return v;
  }
  int integer(const std::string& key, int def) const { return static_cast<int>(num(key, def)); }
  std::string str(const std::string& key, const std::string& def) const {
    std::string v = def;
    if (auto it = kv_.find(key); it != kv_.end()) v = it->second;
    used_[key] = v;
    return v;
  }
  bool flag(const std::string& key, bool def) const {
    const std::string v = str(key, def ? "on" : "off");
    if (v == "on" || v == "true" || v == "1") return true;
    if (v == "off" || v == "false" || v == "0") return false;
    throw std::runtime_error("config key '" + key + "': expected on/off, got " + v);
  }

  std::vector<std::string> unknown_keys() const {
    std::vector<std::string> out;
    for (const auto& [k, v] : kv_)
      if (!used_.count(k)) out.push_back(k);
    return out;
  }
  void require_all_known() const {
    const auto u = unknown_keys();
    if (!u.empty()) throw std::runtime_error("unknown config key: " + u.front());
  }

  // Canonical text of every effective (read) value, sorted by key.
  std::string canonical() const {
    std::string s;
    for (const auto& [k, v] : used_) s += k + "=" + v + "\n";
    return s;
  }
  std::uint64_t hash() const {
    std::uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned char c : canonical()) h = (h ^ c) * 0x100000001b3ull;
    return h;
  }

 private:
  static std::string trim(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return {};
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
  }
  static std::string fmt_num(double v) {
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return buf;
  }
  std::map<std::string, std::string> kv_;
  mutable std::map<std::string, std::string> used_;
};

}  // namespace aero
