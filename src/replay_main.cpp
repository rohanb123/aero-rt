// aero_replay: verify, resim, resim-full, ab and csv on a telemetry log.
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <vector>

#include "aero/io/replay.hpp"

namespace {

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s%s"
               "usage:\n"
               "  aero_replay verify <log>\n"
               "  aero_replay resim <log> [--config FILE] [--override KEY=VALUE ...]\n"
               "  aero_replay resim-full <log> [--config FILE] [--override KEY=VALUE ...]\n"
               "  aero_replay ab <log> [--config FILE] [--override KEY=VALUE ...] [--variant-config FILE]\n"
               "              [--variant KEY=VALUE ...]\n"
               "  aero_replay csv <log> --fields tick,ekf,... [--decimate N]\n"
               "  aero_replay refs <log> [--config FILE] [--override KEY=VALUE ...] [--decimate N]\n"
               "--config/--override give the configuration the log was recorded with (default: built-in).\n",
               msg, *msg ? "\n" : "");
  std::exit(2);
}

aero::Config load(const std::string& path, const std::vector<std::pair<std::string, std::string>>& ov) {
  aero::Config c = path.empty() ? aero::Config{} : aero::Config::from_file(path);
  for (const auto& [k, v] : ov) c.set(k, v);
  return c;
}

std::pair<std::string, std::string> split_kv(const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) usage(("expected KEY=VALUE, got " + kv).c_str());
  return {kv.substr(0, eq), kv.substr(eq + 1)};
}

int report_resim(const char* what, const aero::ResimReport& r) {
  if (!r.note.empty()) std::printf("%s\n", r.note.c_str());
  if (r.ok) {
    std::printf("%s: OK, %zu frames bit-exact\n", what, r.frames_checked);
    return 0;
  }
  std::printf("%s: FAIL after %zu matching frames: %s\n", what, r.frames_checked, r.message.c_str());
  return 1;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) usage("");
  const std::string cmd = argv[1], path = argv[2];
  std::string config, variant_config, fields;
  std::vector<std::pair<std::string, std::string>> ov, var_ov;
  std::size_t decimate = 1;
  for (int i = 3; i < argc; ++i) {
    const std::string f = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("missing value for " + f).c_str());
      return argv[++i];
    };
    if (f == "--config") config = val();
    else if (f == "--override") ov.push_back(split_kv(val()));
    else if (f == "--variant-config") variant_config = val();
    else if (f == "--variant") var_ov.push_back(split_kv(val()));
    else if (f == "--fields") fields = val();
    else if (f == "--decimate") decimate = std::strtoull(val().c_str(), nullptr, 10);
    else usage(("unknown option " + f).c_str());
  }
  try {
    const aero::LogData d = aero::read_log(path);
    if (cmd == "verify") {
      const aero::VerifyReport r = aero::verify_log(d);
      std::printf("frames %zu, gaps %zu (%llu missing ticks), bad tag %zu, bad crc %zu, bad hash %zu%s\n", r.frames,
                  r.gaps, static_cast<unsigned long long>(r.missing_ticks), r.bad_tag, r.bad_crc, r.bad_hash,
                  r.truncated ? ", TRUNCATED" : "");
      for (const auto& n : r.notes) std::printf("note: %s\n", n.c_str());
      if (r.ok) {
        std::printf("verify: OK\n");
        return 0;
      }
      std::printf("verify: FAIL: %s (frame %ld, byte offset %ld)\n", r.first_error.c_str(), r.first_error_frame,
                  r.first_error_offset);
      return 1;
    }
    if (cmd == "resim") return report_resim("resim", aero::resim(d, load(config, ov)));
    if (cmd == "resim-full") return report_resim("resim-full", aero::resim_full(d, load(config, ov)));
    if (cmd == "ab") {
      std::vector<std::pair<std::string, std::string>> all = ov;
      all.insert(all.end(), var_ov.begin(), var_ov.end());
      const aero::Config base = load(config, ov);
      const aero::Config var = load(variant_config.empty() ? config : variant_config, all);
      const aero::AbReport r = aero::ab_compare(d, base, var);
      if (!r.ok) {
        std::printf("ab: FAIL: %s\n", r.message.c_str());
        return 1;
      }
      if (!r.note.empty()) std::printf("%s\n", r.note.c_str());
      std::fputs(aero::ab_text(r).c_str(), stdout);
      return 0;
    }
    if (cmd == "refs") {
      if (!aero::write_refs(d, load(config, ov), decimate, stdout)) {
        std::fprintf(stderr, "aero_replay: log is not contiguous\n");
        return 1;
      }
      return 0;
    }
    if (cmd == "csv") {
      if (fields.empty()) usage("csv needs --fields");
      std::string err;
      const auto sel = aero::select_fields(fields, err);
      if (!err.empty()) usage(err.c_str());
      if (auto e = aero::check_header(d); !e.empty()) {
        std::fprintf(stderr, "aero_replay: %s\n", e.c_str());
        return 1;
      }
      aero::write_csv(d, sel, decimate, stdout);
      return 0;
    }
    usage(("unknown command " + cmd).c_str());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "aero_replay: %s\n", e.what());
    return 2;
  }
}
