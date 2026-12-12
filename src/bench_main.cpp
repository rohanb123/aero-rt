// aero_bench: rt | ring | mc | math | all.
// Each subcommand writes bench/results/<host>_<UTC date>_<git hash>/<name>.json (raw
// per-repetition values plus the platform block) and <name>.csv. Medians, ranges and
// the SUMMARY.md tables come from tools/make_summary.py, not from this program.
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "aero/core/alloc_guard.hpp"
#include "aero/core/config.hpp"
#include "aero/core/lat_hist.hpp"
#include "aero/core/platform.hpp"
#include "aero/io/spsc_ring.hpp"
#include "aero/mc/mc_cli.hpp"
#include "aero/rt/session.hpp"
#include "aero/sim/ekf.hpp"

namespace fs = std::filesystem;
using namespace aero;

namespace {

// ---- options and output ------------------------------------------------------------------
struct Opts {
  std::string cmd;
  std::string out_dir;  // empty: bench/results/<host>_<date>_<hash>
  int reps = 5;         // including the discarded warm-up repetition
  std::string config = "config/default.cfg";
  // rt
  double rt_seconds = 120.0;
  double asap_seconds = 60.0;
  int pin_cpu = -1;  // -1: last logical CPU
  // ring
  double ring_seconds = 10.0;
  // mc
  long mc_scenarios = 2000;
  double mc_horizon = 60.0;
  std::string mc_levels = "0,1,2,3,4,5,6";
  bool quiet = false;
};

std::string git_hash() {
  std::string b = build_id();
  const auto sp = b.find(' ');
  if (sp != std::string::npos) b = b.substr(0, sp);
  return b.substr(0, std::min<std::size_t>(7, b.size()));
}

std::string default_out_dir() {
  char host[256] = {};
  gethostname(host, sizeof(host) - 1);
  std::time_t t = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char date[16];
  std::strftime(date, sizeof(date), "%Y%m%d", &tm);
  std::string h = host;
  for (char& c : h)
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-') c = '_';
  return "bench/results/" + h + "_" + date + "_" + git_hash();
}

std::string read_file(const std::string& p) {
  std::ifstream f(p);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

void write_file(const std::string& p, const std::string& s) {
  std::ofstream f(p);
  if (!f) throw std::runtime_error("cannot write " + p);
  f << s;
}

std::string jnum(double v) {
  if (!std::isfinite(v)) return "null";
  char b[64];
  std::snprintf(b, sizeof(b), "%.9g", v);
  return b;
}

std::string jstr(const std::string& s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    o += c;
  }
  return o + "\"";
}

std::string method_json(const Opts& o) {
  return "{\"repetitions\":" + std::to_string(o.reps) +
         ",\"warmup_repetitions_discarded\":1,\"order\":\"configurations shuffled per repetition (fixed seed)\"}";
}

int last_cpu() { return std::max(0, static_cast<int>(std::thread::hardware_concurrency()) - 1); }

template <class T>
void shuffle_order(std::vector<T>& v, int rep) {
  std::mt19937_64 g(0xA3E0B5u + static_cast<std::uint64_t>(rep));
  std::shuffle(v.begin(), v.end(), g);
}

void say(const Opts& o, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
void say(const Opts& o, const char* fmt, ...) {
  if (o.quiet) return;
  va_list ap;
  va_start(ap, fmt);
  std::vfprintf(stderr, fmt, ap);
  va_end(ap);
  std::fflush(stderr);
}

// ---- rt ----------------------------------------------------------------------------------
struct RtConfig {
  std::string name, desc;
  double spin_us = 0;
  bool pin = false, fifo = false, log = false, udp = false;
};

void bench_rt(const Opts& o, const std::string& dir) {
  const std::string rdir = dir + "/rt";
  fs::create_directories(rdir);
  const int cpu = o.pin_cpu >= 0 ? o.pin_cpu : last_cpu();
  const int wcpu = cpu > 0 ? cpu - 1 : -1;
  const std::vector<RtConfig> cfgs = {
      {"a", "default: no pin, no FIFO, no spin, no log", 0, false, false, false, false},
      {"b", "spin 50 us", 50, false, false, false, false},
      {"c", "pinned + spin 50 us", 50, true, false, false, false},
      {"d", "pinned + spin + SCHED_FIFO 80 (if permitted)", 50, true, true, false, false},
      {"e", "(d) + binary log through the ring", 50, true, true, true, false},
      {"f", "(e) + UDP to 127.0.0.1", 50, true, true, true, true},
  };
  auto run_one = [&](const RtConfig& c, int rep, bool last) {
    SessionOptions s;
    s.config_path = o.config;
    s.duration_s = o.rt_seconds + 2.0;  // the session duration includes the warm-up
    s.warmup_s = 2.0;
    s.spin_us = c.spin_us;
    s.pin_cpu = c.pin ? cpu : -1;
    s.writer_cpu = c.pin ? wcpu : -1;
    s.fifo_prio = c.fifo ? 80 : 0;
    s.no_log = !c.log;
    s.log_path = rdir + "/tmp_" + c.name + ".alog";
    if (c.udp) s.udp_target = "127.0.0.1:39123";
    s.json_path = rdir + "/" + c.name + "_rep" + std::to_string(rep) + ".json";
    if (last) {
      s.hist_dir = rdir + "/hist_" + c.name;
      fs::create_directories(s.hist_dir);
      if (c.name == "c") s.lat_trace_path = rdir + "/trace_c.csv";
    }
    s.quiet = true;
    SessionResult r;
    std::FILE* devnull = std::fopen("/dev/null", "w");
    const int rc = run_session(s, r, devnull);
    if (devnull) std::fclose(devnull);
    std::error_code ec;
    fs::remove(s.log_path, ec);
    say(o, "  rt %s rep %d: rc %d, tick_to_cmd p99 %llu ns\n", c.name.c_str(), rep, rc,
        static_cast<unsigned long long>(r.loop ? r.loop->tick_to_cmd.value_at_percentile(99.0) : 0));
    return s.json_path;
  };

  std::vector<std::vector<std::string>> files(cfgs.size());
  for (int rep = 0; rep < o.reps; ++rep) {
    std::vector<std::size_t> order(cfgs.size());
    std::iota(order.begin(), order.end(), 0);
    shuffle_order(order, rep);
    for (std::size_t i : order) files[i].push_back(run_one(cfgs[i], rep, rep == o.reps - 1));
  }

  // --pace asap throughput with and without logging.
  struct Asap {
    std::string name;
    bool log;
  };
  const std::vector<Asap> asaps = {{"asap_nolog", false}, {"asap_log", true}};
  std::vector<std::vector<std::string>> afiles(asaps.size());
  for (int rep = 0; rep < o.reps; ++rep)
    for (std::size_t i = 0; i < asaps.size(); ++i) {
      SessionOptions s;
      s.config_path = o.config;
      s.realtime = false;
      s.duration_s = o.asap_seconds;
      s.warmup_s = 0.0;
      s.pin_cpu = cpu;
      s.writer_cpu = wcpu;
      s.no_log = !asaps[i].log;
      s.lossless = asaps[i].log;
      s.log_path = rdir + "/tmp_asap.alog";
      s.json_path = rdir + "/" + asaps[i].name + "_rep" + std::to_string(rep) + ".json";
      s.quiet = true;
      SessionResult r;
      std::FILE* devnull = std::fopen("/dev/null", "w");
      run_session(s, r, devnull);
      if (devnull) std::fclose(devnull);
      std::error_code ec;
      fs::remove(s.log_path, ec);
      afiles[i].push_back(s.json_path);
      say(o, "  rt %s rep %d done\n", asaps[i].name.c_str(), rep);
    }

  std::string j = "{\"tool\":\"aero_bench\",\"bench\":\"rt\",\"platform\":" + platform_json() +
                  ",\"method\":" + method_json(o) + ",\"duration_s\":" + jnum(o.rt_seconds) +
                  ",\"pin_cpu\":" + std::to_string(cpu) + ",\"configs\":[";
  for (std::size_t i = 0; i < cfgs.size(); ++i) {
    j += std::string(i ? "," : "") + "{\"name\":" + jstr(cfgs[i].name) + ",\"desc\":" + jstr(cfgs[i].desc) +
         ",\"reps\":[";
    for (std::size_t k = 0; k < files[i].size(); ++k) j += (k ? "," : "") + read_file(files[i][k]);
    j += "]}";
  }
  j += "],\"asap\":[";
  for (std::size_t i = 0; i < asaps.size(); ++i) {
    j += std::string(i ? "," : "") + "{\"name\":" + jstr(asaps[i].name) + ",\"reps\":[";
    for (std::size_t k = 0; k < afiles[i].size(); ++k) j += (k ? "," : "") + read_file(afiles[i][k]);
    j += "]}";
  }
  j += "]}\n";
  write_file(dir + "/rt.json", j);
  for (auto& v : files)
    for (auto& f : v) fs::remove(f);
  for (auto& v : afiles)
    for (auto& f : v) fs::remove(f);
}

// ---- ring --------------------------------------------------------------------------------
template <std::size_t N>
struct Item {
  static_assert(N >= 16);
  std::uint64_t tsc;
  std::uint64_t seq;
  unsigned char pad[N - 16];
};

struct NoCacheOpts : DefaultRingOpts {
  static constexpr bool cached_index = false;
};
struct UnpaddedOpts : DefaultRingOpts {
  static constexpr bool padded = false;
};
struct SeqCstOpts : DefaultRingOpts {
  static constexpr bool seq_cst = true;
};

// Baseline: std::mutex + std::deque, same producer/consumer interface.
template <class T>
class MutexQueue {
 public:
  explicit MutexQueue(std::size_t cap) : cap_(cap) {}
  bool try_push(const T& v) {
    std::lock_guard<std::mutex> g(m_);
    if (q_.size() >= cap_) return false;
    q_.push_back(v);
    return true;
  }
  bool try_take(T& out) {
    std::lock_guard<std::mutex> g(m_);
    if (q_.empty()) return false;
    out = q_.front();
    q_.pop_front();
    return true;
  }

 private:
  std::mutex m_;
  std::deque<T> q_;
  std::size_t cap_;
};

template <class T, class Opt>
struct RingAdapter {
  static constexpr std::size_t kCap = 4096;
  SpscRing<T, kCap, Opt> r;
  bool try_push(const T& v) noexcept { return r.try_push(v); }
  bool try_take(T& out) noexcept {
    const T* p = r.peek();
    if (!p) return false;
    std::memcpy(static_cast<void*>(&out), p, sizeof(T));
    r.pop();
    return true;
  }
};
template <class T>
struct MutexAdapter {
  MutexQueue<T> q{4096};
  bool try_push(const T& v) { return q.try_push(v); }
  bool try_take(T& out) { return q.try_take(out); }
};

struct RingRep {
  double items_per_s = 0, gb_per_s = 0;
  LatHist lat;  // one-way latency, ns
  bool pinned = false;
};

template <class Q, class T>
RingRep ring_rep(double seconds, int pcpu, int ccpu, const platform::FastClock& clk) {
  RingRep out;
  auto q = std::make_unique<Q>();
  // Phase 1: throughput, producer and consumer flat out.
  {
    std::atomic<bool> stop{false}, prod_done{false};
    std::atomic<int> ready{0};
    std::uint64_t consumed = 0;
    std::atomic<bool> pinned_ok{true};
    std::thread cons([&] {
      if (ccpu >= 0 && platform::pin_current_thread(ccpu) != platform::Status::Ok) pinned_ok = false;
      ready.fetch_add(1);
      T v;
      std::uint64_t n = 0;
      for (;;) {
        if (q->try_take(v)) {
          ++n;
        } else if (prod_done.load(std::memory_order_acquire)) {
          while (q->try_take(v)) ++n;  // drain: phase 2 must start from an empty queue
          break;
        } else {
          platform::cpu_relax();
        }
      }
      consumed = n;
    });
    std::thread prod([&] {
      if (pcpu >= 0 && platform::pin_current_thread(pcpu) != platform::Status::Ok) pinned_ok = false;
      ready.fetch_add(1);
      while (ready.load() < 2) platform::cpu_relax();
      T v{};
      std::uint64_t seq = 0;
      while (!stop.load(std::memory_order_relaxed)) {
        for (int b = 0; b < 64; ++b) {
          v.seq = seq;
          while (!q->try_push(v)) platform::cpu_relax();
          ++seq;
        }
      }
      prod_done.store(true, std::memory_order_release);
    });
    while (ready.load() < 2) std::this_thread::yield();
    const auto t0 = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    stop = true;
    prod.join();
    cons.join();
    const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    out.items_per_s = static_cast<double>(consumed) / el;
    out.gb_per_s = out.items_per_s * static_cast<double>(sizeof(T)) / 1e9;
    out.pinned = pinned_ok.load() && pcpu >= 0;
  }
  // Phase 2: one-way latency, producer paced at one item per ~2 us (queue near empty).
  {
    std::atomic<bool> done{false};
    std::thread cons([&] {
      if (ccpu >= 0) platform::pin_current_thread(ccpu);
      T v;
      for (;;) {
        if (q->try_take(v)) {
          const std::uint64_t now = platform::fast_ticks();
          out.lat.record_signed(clk.to_ns(now) - clk.to_ns(v.tsc));
        } else if (done.load(std::memory_order_acquire)) {
          break;
        } else {
          platform::cpu_relax();
        }
      }
    });
    std::thread prod([&] {
      if (pcpu >= 0) platform::pin_current_thread(pcpu);
      T v{};
      const long n = static_cast<long>(std::min(200000.0, seconds * 100000.0));
      for (long i = 0; i < n; ++i) {
        const std::int64_t until = clk.now_ns() + 2000;
        v.seq = static_cast<std::uint64_t>(i);
        v.tsc = platform::fast_ticks();
        while (!q->try_push(v)) platform::cpu_relax();
        while (clk.now_ns() < until) platform::cpu_relax();
      }
      done.store(true, std::memory_order_release);
    });
    prod.join();
    cons.join();
  }
  return out;
}

void bench_ring(const Opts& o, const std::string& dir) {
  const platform::FastClock clk = platform::FastClock::calibrate();
  const int hw = static_cast<int>(std::thread::hardware_concurrency());
  const int pcpu = hw >= 2 ? hw - 2 : -1, ccpu = hw >= 2 ? hw - 1 : -1;
  struct Variant {
    std::string name;
    int payload;
    std::function<RingRep()> fn;
  };
  const double sec = o.ring_seconds;
  std::vector<Variant> vs;
  auto add = [&](const std::string& name, auto q64, auto q704) {
    using Q64 = typename decltype(q64)::type;
    using Q704 = typename decltype(q704)::type;
    vs.push_back({name, 64, [=, &clk] { return ring_rep<Q64, Item<64>>(sec, pcpu, ccpu, clk); }});
    vs.push_back({name, 704, [=, &clk] { return ring_rep<Q704, Item<704>>(sec, pcpu, ccpu, clk); }});
  };
  struct Tag64D { using type = RingAdapter<Item<64>, DefaultRingOpts>; };
  struct Tag704D { using type = RingAdapter<Item<704>, DefaultRingOpts>; };
  struct Tag64N { using type = RingAdapter<Item<64>, NoCacheOpts>; };
  struct Tag704N { using type = RingAdapter<Item<704>, NoCacheOpts>; };
  struct Tag64U { using type = RingAdapter<Item<64>, UnpaddedOpts>; };
  struct Tag704U { using type = RingAdapter<Item<704>, UnpaddedOpts>; };
  struct Tag64S { using type = RingAdapter<Item<64>, SeqCstOpts>; };
  struct Tag704S { using type = RingAdapter<Item<704>, SeqCstOpts>; };
  struct Tag64M { using type = MutexAdapter<Item<64>>; };
  struct Tag704M { using type = MutexAdapter<Item<704>>; };
  add("default", Tag64D{}, Tag704D{});
  add("no_cached_index", Tag64N{}, Tag704N{});
  add("unpadded", Tag64U{}, Tag704U{});
  add("seq_cst", Tag64S{}, Tag704S{});
  add("mutex_deque", Tag64M{}, Tag704M{});

  std::vector<std::vector<RingRep>> reps(vs.size());
  for (int rep = 0; rep < o.reps; ++rep) {
    std::vector<std::size_t> order(vs.size());
    std::iota(order.begin(), order.end(), 0);
    shuffle_order(order, rep);
    for (std::size_t i : order) {
      reps[i].push_back(vs[i].fn());
      say(o, "  ring %-16s %3d B rep %d: %.2f M items/s, p50 %llu ns\n", vs[i].name.c_str(), vs[i].payload, rep,
          reps[i].back().items_per_s / 1e6,
          static_cast<unsigned long long>(reps[i].back().lat.value_at_percentile(50)));
    }
  }
  const bool pinned = !reps.empty() && !reps[0].empty() && reps[0][0].pinned;
  std::string j = "{\"tool\":\"aero_bench\",\"bench\":\"ring\",\"platform\":" + platform_json() +
                  ",\"method\":" + method_json(o) + ",\"seconds_per_rep\":" + jnum(sec) +
                  ",\"capacity\":4096,\"producer_cpu\":" + std::to_string(pcpu) +
                  ",\"consumer_cpu\":" + std::to_string(ccpu) + ",\"pinned\":" + (pinned ? "true" : "false") +
                  ",\"smt_siblings\":\"unknown (VM: smt=0 reported)\",\"latency_pacing_ns\":2000,\"variants\":[";
  std::string csv = "variant,payload_bytes,rep,items_per_s,gb_per_s,lat_p50_ns,lat_p99_ns,lat_p999_ns,lat_max_ns\n";
  for (std::size_t i = 0; i < vs.size(); ++i) {
    j += std::string(i ? "," : "") + "{\"name\":" + jstr(vs[i].name) + ",\"payload_bytes\":" +
         std::to_string(vs[i].payload) + ",\"reps\":[";
    for (std::size_t k = 0; k < reps[i].size(); ++k) {
      const RingRep& r = reps[i][k];
      const auto pct = [&](double p) { return std::to_string(r.lat.value_at_percentile(p)); };
      j += std::string(k ? "," : "") + "{\"items_per_s\":" + jnum(r.items_per_s) + ",\"gb_per_s\":" +
           jnum(r.gb_per_s) + ",\"lat_ns\":{\"p50\":" + pct(50) + ",\"p90\":" + pct(90) + ",\"p99\":" + pct(99) +
           ",\"p99_9\":" + pct(99.9) + ",\"max\":" + std::to_string(r.lat.max()) +
           ",\"count\":" + std::to_string(r.lat.count()) + "}}";
      csv += vs[i].name + "," + std::to_string(vs[i].payload) + "," + std::to_string(k) + "," +
             jnum(r.items_per_s) + "," + jnum(r.gb_per_s) + "," + pct(50) + "," + pct(99) + "," + pct(99.9) + "," +
             std::to_string(r.lat.max()) + "\n";
    }
    j += "]}";
  }
  j += "]}\n";
  write_file(dir + "/ring.json", j);
  write_file(dir + "/ring.csv", csv);
}

// ---- mc ----------------------------------------------------------------------------------
struct McRep {
  double wall_s = 0;
  std::uint64_t hash = 0;
  long maxrss_kb = 0;
  std::uint64_t allocs = 0;
  bool ok = false;
};

// Runs one ladder configuration in a forked child so peak RSS is per run.
McRep mc_child(const McSetup& s, int level, int threads, long n, bool count_allocs) {
  int fd[2];
  if (pipe(fd) != 0) throw std::runtime_error("pipe failed");
  const pid_t pid = fork();
  if (pid < 0) throw std::runtime_error("fork failed");
  if (pid == 0) {
    close(fd[0]);
    McRunOptions ro;
    ro.first = 0;
    ro.n = static_cast<std::size_t>(n);
    ro.level = level;
    if (count_allocs) alloc::count_process(true);
    const McRun r = run_level(s, ro, threads);
    const alloc::Counts c = alloc::process_counts();
    alloc::count_process(false);
    double buf[3] = {r.wall_s, 0, static_cast<double>(c.allocs)};
    std::uint64_t h = r.hash;
    std::memcpy(&buf[1], &h, sizeof(h));
    const ssize_t w = write(fd[1], buf, sizeof(buf));
    _exit(w == static_cast<ssize_t>(sizeof(buf)) ? 0 : 1);
  }
  close(fd[1]);
  double buf[3] = {};
  const ssize_t got = read(fd[0], buf, sizeof(buf));
  close(fd[0]);
  int status = 0;
  rusage ru{};
  wait4(pid, &status, 0, &ru);
  McRep rep;
  rep.ok = got == static_cast<ssize_t>(sizeof(buf)) && WIFEXITED(status) && WEXITSTATUS(status) == 0;
  rep.wall_s = buf[0];
  std::memcpy(&rep.hash, &buf[1], sizeof(rep.hash));
  rep.allocs = static_cast<std::uint64_t>(buf[2]);
  rep.maxrss_kb = ru.ru_maxrss;
  return rep;
}

std::string hex64(std::uint64_t v) {
  char b[24];
  std::snprintf(b, sizeof(b), "%016llx", static_cast<unsigned long long>(v));
  return b;
}

void bench_mc(const Opts& o, const std::string& dir) {
  const Config cfg = Config::from_file(o.config);
  McSetup s = make_mc_setup(cfg, 20261211);
  s.p.horizon_s = o.mc_horizon;
  const int hw = static_cast<int>(std::thread::hardware_concurrency());
  std::vector<int> levels;
  {
    std::stringstream ss(o.mc_levels);
    std::string t;
    while (std::getline(ss, t, ',')) levels.push_back(std::stoi(t));
  }
  struct Cfg {
    int level, threads;
    std::vector<McRep> reps;
  };
  std::vector<Cfg> cfgs;
  for (int L : levels)
    for (int t : {1, hw}) {
      if (t == 1 || hw > 1) cfgs.push_back({L, t, {}});
    }
  for (int rep = 0; rep < o.reps; ++rep) {
    std::vector<std::size_t> order(cfgs.size());
    std::iota(order.begin(), order.end(), 0);
    shuffle_order(order, rep);
    for (std::size_t i : order) {
      cfgs[i].reps.push_back(mc_child(s, cfgs[i].level, cfgs[i].threads, o.mc_scenarios, false));
      const McRep& r = cfgs[i].reps.back();
      say(o, "  mc L%d x%d rep %d: %.2f s %s rss %ld KB\n", cfgs[i].level, cfgs[i].threads, rep, r.wall_s,
          hex64(r.hash).c_str(), r.maxrss_kb);
    }
  }
  auto median_wall = [](const std::vector<McRep>& v) {
    std::vector<double> w;
    for (std::size_t k = 1; k < v.size(); ++k) w.push_back(v[k].wall_s);
    if (w.empty() && !v.empty()) w.push_back(v[0].wall_s);
    std::sort(w.begin(), w.end());
    return w.empty() ? 0.0 : (w.size() % 2 ? w[w.size() / 2] : 0.5 * (w[w.size() / 2 - 1] + w[w.size() / 2]));
  };
  // Thread-scaling sweep for the fastest level at all threads.
  int best = levels.back();
  double best_w = 1e300;
  for (const Cfg& c : cfgs)
    if (c.threads == hw && median_wall(c.reps) < best_w) {
      best_w = median_wall(c.reps);
      best = c.level;
    }
  std::vector<int> tlist;
  for (int t = 1; t < hw; t *= 2) tlist.push_back(t);
  tlist.push_back(hw);
  std::vector<Cfg> scale;
  for (int t : tlist) scale.push_back({best, t, {}});
  for (int rep = 0; rep < o.reps; ++rep) {
    std::vector<std::size_t> order(scale.size());
    std::iota(order.begin(), order.end(), 0);
    shuffle_order(order, rep + 100);
    for (std::size_t i : order) {
      scale[i].reps.push_back(mc_child(s, best, scale[i].threads, o.mc_scenarios, false));
      say(o, "  scale L%d x%d rep %d: %.2f s\n", best, scale[i].threads, rep, scale[i].reps.back().wall_s);
    }
  }
  // Separate allocation-counting run per level (1 thread, process-wide hook counters).
  std::vector<std::pair<int, McRep>> allocs;
  for (int L : levels) {
    allocs.push_back({L, mc_child(s, L, 1, o.mc_scenarios, true)});
    say(o, "  allocs L%d: %llu\n", L, static_cast<unsigned long long>(allocs.back().second.allocs));
  }

  const long ticks = mc_ticks(s);
  auto cfg_json = [&](const Cfg& c) {
    std::string j = "{\"level\":" + std::to_string(c.level) + ",\"threads\":" + std::to_string(c.threads) + ",\"reps\":[";
    for (std::size_t k = 0; k < c.reps.size(); ++k)
      j += std::string(k ? "," : "") + "{\"wall_s\":" + jnum(c.reps[k].wall_s) + ",\"result_hash\":\"" +
           hex64(c.reps[k].hash) + "\",\"peak_rss_kb\":" + std::to_string(c.reps[k].maxrss_kb) +
           ",\"ok\":" + (c.reps[k].ok ? "true" : "false") + "}";
    return j + "]}";
  };
  std::string j = "{\"tool\":\"aero_bench\",\"bench\":\"mc\",\"platform\":" + platform_json() +
                  ",\"method\":" + method_json(o) + ",\"scenarios\":" + std::to_string(o.mc_scenarios) +
                  ",\"horizon_s\":" + jnum(o.mc_horizon) + ",\"ticks_per_scenario\":" + std::to_string(ticks) +
                  ",\"hardware_threads\":" + std::to_string(hw) + ",\"alloc_hook\":" +
                  (alloc::hook_active() ? "true" : "false") + ",\"ladder\":[";
  std::string csv = "kind,level,threads,rep,wall_s,result_hash,peak_rss_kb\n";
  for (std::size_t i = 0; i < cfgs.size(); ++i) {
    j += (i ? "," : "") + cfg_json(cfgs[i]);
    for (std::size_t k = 0; k < cfgs[i].reps.size(); ++k)
      csv += "ladder," + std::to_string(cfgs[i].level) + "," + std::to_string(cfgs[i].threads) + "," +
             std::to_string(k) + "," + jnum(cfgs[i].reps[k].wall_s) + "," + hex64(cfgs[i].reps[k].hash) + "," +
             std::to_string(cfgs[i].reps[k].maxrss_kb) + "\n";
  }
  j += "],\"scaling_level\":" + std::to_string(best) + ",\"scaling\":[";
  for (std::size_t i = 0; i < scale.size(); ++i) {
    j += (i ? "," : "") + cfg_json(scale[i]);
    for (std::size_t k = 0; k < scale[i].reps.size(); ++k)
      csv += "scaling," + std::to_string(best) + "," + std::to_string(scale[i].threads) + "," + std::to_string(k) +
             "," + jnum(scale[i].reps[k].wall_s) + "," + hex64(scale[i].reps[k].hash) + "," +
             std::to_string(scale[i].reps[k].maxrss_kb) + "\n";
  }
  j += "],\"allocations\":[";
  for (std::size_t i = 0; i < allocs.size(); ++i)
    j += std::string(i ? "," : "") + "{\"level\":" + std::to_string(allocs[i].first) +
         ",\"threads\":1,\"heap_allocations\":" + std::to_string(allocs[i].second.allocs) + "}";
  j += "]}\n";
  write_file(dir + "/mc.json", j);
  write_file(dir + "/mc.csv", csv);
}

// ---- math --------------------------------------------------------------------------------
template <class F>
double ns_per_call(F&& f, long n) {
  const auto t0 = std::chrono::steady_clock::now();
  for (long i = 0; i < n; ++i) f();
  return std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() /
         static_cast<double>(n);
}

template <class S>
double lane0(const S& x) {
  return lane(x, 0);
}

struct StageProbe {
  std::uint64_t last = 0;
  double acc[6] = {};
  void mark(int i) noexcept {
    const std::uint64_t t = platform::fast_ticks();
    if (i > 0) acc[i] += static_cast<double>(t - last);
    last = t;
  }
};

template <class S>
std::string math_for(const char* type, const McSetup& s, const platform::FastClock& clk, long n,
                     volatile double& sink) {
  constexpr int W = lanes_v<S>;
  std::string j = "{\"type\":\"" + std::string(type) + "\",\"lanes\":" + std::to_string(W);
  SensorParams sp = s.p.sens;
  EkfState<S> e{};
  for (int i = 0; i < kNx; ++i) e.P(i, i) = S(1e-2);
  const Vec3<S> a = vec3<S>(S(0.1), S(0.2), S(-9.8)), w = vec3<S>(S(0.01), S(0.02), S(0.03));
  for (int prop = 0; prop < 2; ++prop) {
    EkfParams ep = s.p.ekf;
    ep.prop = prop ? EkfProp::Structured : EkfProp::Dense;
    EkfState<S> x = e;
    const double ns = ns_per_call([&] { ekf_propagate(sp, ep, x, a, w, 0.001); }, n);
    sink = sink + lane0(x.P(3, 3));
    j += std::string(",\"ekf_propagate_") + (prop ? "structured" : "dense") + "_ns_per_lane\":" + jnum(ns / W);
  }
  {
    EkfParams ep = s.p.ekf;
    EkfState<S> x = e;
    Vec<S, 1> y{};
    y[0] = S(0.1);
    Mat<S, 1, kNx> H{};
    H(0, 2) = S(-1.0);
    Mat<S, 1, 1> R{};
    R(0, 0) = S(1.0);
    const UpdateCtx ctx{0, 0.001};
    const double ns = ns_per_call(
        [&] {
          ekf_update<S, 1>(ep, x, 2, y, H, R, mask_all<S>(true), ctx);
          for (int i = 0; i < kNx; ++i) x.P(i, i) = x.P(i, i) + S(1e-6);
        },
        n);
    sink = sink + lane0(x.P(2, 2));
    j += ",\"ekf_update_m1_ns_per_lane\":" + jnum(ns / W);
  }
  // Whole-tick stage breakdown of the Monte Carlo core (cycles mapped to ns).
  {
    SimCore<S> core;
    core.setup(s.p, s.trim, s.sc);
    StageProbe pr;
    double tot = 0;
    const int groups = std::max(1, 16 / W);
    const long ticks = 4000;
    for (int g = 0; g < groups; ++g) {
      for (int l = 0; l < W; ++l)
        core.set_lane(l, make_scenario(s.master_seed, static_cast<std::uint64_t>(g * W + l), s.sc, s.p.horizon_s,
                                       s.force_cohort));
      core.start();
      for (long k = 0; k < ticks; ++k) {
        const std::uint64_t t0 = platform::fast_ticks();
        core.tick(k, pr);
        tot += static_cast<double>(platform::fast_ticks() - t0);
      }
    }
    const double per = clk.ns_per_tick / (static_cast<double>(groups) * W * static_cast<double>(ticks));
    const char* names[6] = {"", "wind_plant_eval", "sensors", "estimator", "controller", "actuators_rk4_metrics"};
    j += ",\"tick_ns_per_lane\":" + jnum(tot * per) + ",\"stage_ns_per_lane\":{";
    for (int i = 1; i < 6; ++i) j += std::string(i > 1 ? "," : "") + "\"" + names[i] + "\":" + jnum(pr.acc[i] * per);
    j += "}";
  }
  return j + "}";
}

void bench_math(const Opts& o, const std::string& dir) {
  const Config cfg = Config::from_file(o.config);
  McSetup s = make_mc_setup(cfg, 20261211);
  s.p.ekf.prop = EkfProp::Structured;
  const platform::FastClock clk = platform::FastClock::calibrate();
  volatile double sink = 0;
  std::string j = "{\"tool\":\"aero_bench\",\"bench\":\"math\",\"platform\":" + platform_json() +
                  ",\"method\":" + method_json(o) + ",\"reps\":[";
  for (int rep = 0; rep < o.reps; ++rep) {
    j += std::string(rep ? "," : "") + "[" + math_for<double>("double", s, clk, 100000, sink) + "," +
         math_for<Pack<1>>("Pack<1>", s, clk, 100000, sink) + "," + math_for<Pack<4>>("Pack<4>", s, clk, 50000, sink) + "," +
         math_for<Pack<8>>("Pack<8>", s, clk, 25000, sink) + "]";
    say(o, "  math rep %d done\n", rep);
  }
  j += "]}\n";
  write_file(dir + "/math.json", j);
}

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s%s"
               "usage: aero_bench rt|ring|mc|math|all [options]\n"
               "  --out DIR (bench/results/<host>_<date>_<hash>)  --reps N (5, first discarded)\n"
               "  --config FILE (config/default.cfg)  --quiet\n"
               "  rt:   --rt-seconds S (120)  --asap-seconds S (60)  --pin-cpu C (last CPU)\n"
               "  ring: --ring-seconds S (10)\n"
               "  mc:   --scenarios N (2000)  --horizon-s S (60)  --levels 0,1,...,6\n",
               msg ? msg : "", msg ? "\n" : "");
  std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
  Opts o;
  if (argc < 2) usage(nullptr);
  o.cmd = argv[1];
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("missing value for " + a).c_str());
      return argv[++i];
    };
    if (a == "--out") o.out_dir = val();
    else if (a == "--reps") o.reps = std::stoi(val());
    else if (a == "--config") o.config = val();
    else if (a == "--rt-seconds") o.rt_seconds = std::stod(val());
    else if (a == "--asap-seconds") o.asap_seconds = std::stod(val());
    else if (a == "--pin-cpu") o.pin_cpu = std::stoi(val());
    else if (a == "--ring-seconds") o.ring_seconds = std::stod(val());
    else if (a == "--scenarios") o.mc_scenarios = std::stol(val());
    else if (a == "--horizon-s") o.mc_horizon = std::stod(val());
    else if (a == "--levels") o.mc_levels = val();
    else if (a == "--quiet") o.quiet = true;
    else usage(("unknown option " + a).c_str());
  }
  if (o.reps < 2) usage("--reps must be at least 2 (the first is discarded)");
  try {
    const std::string dir = o.out_dir.empty() ? default_out_dir() : o.out_dir;
    fs::create_directories(dir);
    const bool all = o.cmd == "all";
    if (!all && o.cmd != "rt" && o.cmd != "ring" && o.cmd != "mc" && o.cmd != "math") usage("unknown subcommand");
    if (all || o.cmd == "math") bench_math(o, dir);
    if (all || o.cmd == "ring") bench_ring(o, dir);
    if (all || o.cmd == "mc") bench_mc(o, dir);
    if (all || o.cmd == "rt") bench_rt(o, dir);
    std::printf("%s\n", dir.c_str());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "aero_bench: %s\n", e.what());
    return 2;
  }
  return 0;
}
