// Monte Carlo batch engine, levels L1-L6 of the benchmark ladder (L0, the naive baseline,
// lives in baseline/naive_engine.hpp):
//   L1 scalar SimCore<double>, preallocated per worker, mutex-guarded queue and result vector
//   L2 L1 + atomic group counter and per-slot result writes
//   L3 L2 + structured covariance propagation
//   L4/L5/L6 L3 + lane engine SimCore<Pack<W>> with W = 1 / 4 / 8
// Each scenario is a pure function of (master seed, index, config) and writes only its own
// result slot, so results do not depend on thread count, lane width or group order.
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <vector>

#include "aero/core/simd.hpp"
#include "aero/mc/results.hpp"
#include "aero/mc/thread_pool.hpp"
#include "aero/sim/sim_core.hpp"
#include "aero/sim/trim.hpp"

namespace aero {

struct McSetup {
  SimParams p;
  ScenarioConfig sc;
  int force_cohort = -1;
  TrimResult trim;
  std::uint64_t master_seed = 20261211;
};

struct McRunOptions {
  std::size_t first = 0;  // scenario indices [first, first + n)
  std::size_t n = 0;
  int level = 6;
  int group_order = 0;  // 0 ascending; 1 descending (tests: results must not depend on it)
  int prop = -1;        // -1: by level (dense below L3); 0 dense; 1 structured
};

struct McRun {
  std::vector<ScenarioResult> results;  // index order
  double wall_s = 0;
  std::uint64_t hash = 0;
};

// Shared progress counter (scenarios finished), read by a monitor thread for display only.
inline std::atomic<std::uint64_t>& mc_progress() {
  static std::atomic<std::uint64_t> p{0};
  return p;
}

inline long mc_ticks(const McSetup& s) { return std::lround(s.p.horizon_s / s.p.sched.dt); }

inline bool level_uses_structured(int level) { return level >= 3; }

namespace mc_detail {

// Runs the scenarios in `idx[0..W)` as one lane group; `valid` lanes are written to out.
template <class S>
void run_group(SimCore<S>& core, const McSetup& s, const std::size_t* idx, int n_valid, long n_ticks,
               ScenarioResult* const* out) {
  constexpr int W = lanes_v<S>;
  ScenarioParams sp[W];
  for (int l = 0; l < W; ++l) {
    sp[l] = make_scenario(s.master_seed, idx[l < n_valid ? l : 0], s.sc, s.p.horizon_s, s.force_cohort);
    core.set_lane(l, sp[l]);
  }
  core.start();
  for (long k = 0; k < n_ticks; ++k) {
    core.tick(k);
    if (all(core.metrics().terminated)) break;  // frozen lanes accumulate nothing more
  }
  for (int l = 0; l < n_valid; ++l) {
    ScenarioResult r = metrics_result(core.metrics(), l);
    stamp_scenario(r, sp[l]);
    *out[l] = r;
  }
}

// Lane engine with atomic group distribution (L2-L6).
template <class S>
void run_atomic(const McSetup& s, const McRunOptions& o, ThreadPool& pool, std::vector<ScenarioResult>& res) {
  constexpr int W = lanes_v<S>;
  const long n_ticks = mc_ticks(s);
  const std::size_t n_groups = (o.n + W - 1) / W;
  std::vector<std::unique_ptr<SimCore<S>>> cores(static_cast<std::size_t>(pool.size()));
  for (auto& c : cores) {
    c = std::make_unique<SimCore<S>>();
    c->setup(s.p, s.trim, s.sc);
  }
  struct alignas(64) Counter {
    std::atomic<std::size_t> next{0};
  };
  Counter ctr;
  pool.run([&](int w) {
    SimCore<S>& core = *cores[static_cast<std::size_t>(w)];
    for (;;) {
      const std::size_t g0 = ctr.next.fetch_add(1, std::memory_order_relaxed);
      if (g0 >= n_groups) break;
      const std::size_t g = o.group_order == 0 ? g0 : n_groups - 1 - g0;
      std::size_t idx[W];
      ScenarioResult* out[W];
      int n_valid = 0;
      for (int l = 0; l < W; ++l) {
        const std::size_t j = g * W + static_cast<std::size_t>(l);
        if (j < o.n) {
          idx[l] = o.first + j;
          out[l] = &res[j];
          ++n_valid;
        } else {
          idx[l] = o.first;  // padding lane: a copy of the first scenario, discarded
        }
      }
      run_group(core, s, idx, n_valid, n_ticks, out);
      mc_progress().fetch_add(static_cast<std::uint64_t>(n_valid), std::memory_order_relaxed);
    }
  });
}

// L1: scalar engine with a mutex-guarded queue of scenario ids and a mutex-guarded result
// vector (push_back), sorted into index order at the end.
inline void run_mutex(const McSetup& s, const McRunOptions& o, ThreadPool& pool, std::vector<ScenarioResult>& res) {
  const long n_ticks = mc_ticks(s);
  std::vector<std::unique_ptr<SimCore<double>>> cores(static_cast<std::size_t>(pool.size()));
  for (auto& c : cores) {
    c = std::make_unique<SimCore<double>>();
    c->setup(s.p, s.trim, s.sc);
  }
  std::queue<std::size_t> q;
  for (std::size_t j = 0; j < o.n; ++j) q.push(o.group_order == 0 ? j : o.n - 1 - j);
  std::mutex qm, rm;
  std::vector<ScenarioResult> out;
  pool.run([&](int w) {
    SimCore<double>& core = *cores[static_cast<std::size_t>(w)];
    for (;;) {
      std::size_t j;
      {
        std::lock_guard<std::mutex> lk(qm);
        if (q.empty()) break;
        j = q.front();
        q.pop();
      }
      ScenarioResult r;
      ScenarioResult* slot = &r;
      const std::size_t idx = o.first + j;
      run_group(core, s, &idx, 1, n_ticks, &slot);
      {
        std::lock_guard<std::mutex> lk(rm);
        out.push_back(r);
      }
      mc_progress().fetch_add(1, std::memory_order_relaxed);
    }
  });
  std::sort(out.begin(), out.end(),
            [](const ScenarioResult& a, const ScenarioResult& b) { return a.scenario_id < b.scenario_id; });
  res = std::move(out);
}

}  // namespace mc_detail

// L1-L6. The covariance propagation follows the level (dense below L3, structured from L3).
inline McRun run_mc(McSetup s, const McRunOptions& o, ThreadPool& pool) {
  if (o.level < 1 || o.level > 6) throw std::runtime_error("run_mc: level must be 1..6 (L0 is the naive engine)");
  const bool structured = o.prop < 0 ? level_uses_structured(o.level) : o.prop == 1;
  s.p.ekf.prop = structured ? EkfProp::Structured : EkfProp::Dense;
  McRun r;
  r.results.assign(o.n, ScenarioResult{});
  mc_progress().store(0);
  const auto t0 = std::chrono::steady_clock::now();
  switch (o.level) {
    case 1: mc_detail::run_mutex(s, o, pool, r.results); break;
    case 2:
    case 3: mc_detail::run_atomic<double>(s, o, pool, r.results); break;
    case 4: mc_detail::run_atomic<Pack<1>>(s, o, pool, r.results); break;
    case 5: mc_detail::run_atomic<Pack<4>>(s, o, pool, r.results); break;
    default: mc_detail::run_atomic<Pack<8>>(s, o, pool, r.results); break;
  }
  r.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  r.hash = result_hash(r.results);
  return r;
}

}  // namespace aero
