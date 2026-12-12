// Aggregate statistics of a Monte Carlo run: quantiles with distribution-free CIs, Wilson
// failure rates, EKF consistency on the nominal cohort, lockouts, and the paired gate
// ablation. Produces mc_summary.json and mc_summary.md text. Offline code.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

#include "aero/mc/results.hpp"
#include "aero/mc/stats.hpp"

namespace aero {

inline const char* fail_name(int b) {
  static const char* n[kNumFail] = {"stall", "overspeed", "bank", "pitch", "ground", "ekf_diverged", "ctrl_loss", "nan"};
  return n[b];
}
inline const char* sensor_name(int s) {
  static const char* n[kNumSensors] = {"gps_pos", "gps_vel", "baro", "airspeed", "compass"};
  return n[s];
}
inline constexpr int kSensorDim[kNumSensors] = {3, 3, 1, 1, 1};

struct QuantMetric {
  const char* name;
  double ScenarioResult::*field;
};
inline const std::vector<QuantMetric>& quant_metrics() {
  static const std::vector<QuantMetric> m = {{"max_abs_e_h", &ScenarioResult::max_abs_e_h},
                                             {"rms_e_h", &ScenarioResult::rms_e_h},
                                             {"max_abs_e_psi", &ScenarioResult::max_abs_e_psi},
                                             {"max_att_err", &ScenarioResult::max_att_err},
                                             {"max_pos_err", &ScenarioResult::max_pos_err}};
  return m;
}
inline constexpr double kQuantPs[5] = {0.50, 0.95, 0.99, 0.999, 1.0};
inline constexpr const char* kQuantNames[5] = {"p50", "p95", "p99", "p99_9", "max"};

namespace report_detail {

inline std::string num(double v) {
  if (std::isnan(v)) return "null";
  if (std::isinf(v)) return v > 0 ? "\"+inf\"" : "\"-inf\"";
  char b[40];
  std::snprintf(b, sizeof b, "%.10g", v);
  return b;
}
inline std::string fmt(double v, int prec = 4) {
  if (std::isnan(v)) return "n/a";
  if (std::isinf(v)) return v > 0 ? "+inf" : "-inf";
  char b[40];
  std::snprintf(b, sizeof b, "%.*g", prec, v);
  return b;
}
inline std::string interval_json(const stats::Interval& i) {
  return "{\"est\":" + num(i.est) + ",\"lo\":" + num(i.lo) + ",\"hi\":" + num(i.hi) + "}";
}

template <class Pred>
std::vector<const ScenarioResult*> select(const std::vector<ScenarioResult>& rs, Pred p) {
  std::vector<const ScenarioResult*> o;
  for (const auto& r : rs)
    if (p(r)) o.push_back(&r);
  return o;
}

inline std::vector<double> column(const std::vector<const ScenarioResult*>& rs, double ScenarioResult::*f) {
  std::vector<double> v;
  v.reserve(rs.size());
  for (const auto* r : rs) v.push_back(r->*f);
  std::sort(v.begin(), v.end());
  return v;
}

// One group (overall or a cohort): counts, failure rates, quantiles.
inline std::string group_json(const std::vector<const ScenarioResult*>& rs, std::ostringstream& md, const char* label) {
  std::ostringstream j;
  std::uint64_t fails = 0, by_type[kNumFail]{};
  for (const auto* r : rs) {
    fails += r->failed() ? 1 : 0;
    for (int b = 0; b < kNumFail; ++b) by_type[b] += (r->fail_bits >> b) & 1u;
  }
  const auto fr = stats::wilson(fails, rs.size());
  j << "{\"n\":" << rs.size() << ",\"failures\":" << fails << ",\"failure_rate\":" << interval_json(fr)
    << ",\"failure_types\":{";
  for (int b = 0; b < kNumFail; ++b)
    j << (b ? "," : "") << "\"" << fail_name(b) << "\":{\"count\":" << by_type[b]
      << ",\"rate\":" << interval_json(stats::wilson(by_type[b], rs.size())) << "}";
  j << "},\"quantiles\":{";
  md << "| " << label << " | " << rs.size() << " | " << fails << " | " << fmt(100 * fr.est, 3) << "% ["
     << fmt(100 * fr.lo, 3) << ", " << fmt(100 * fr.hi, 3) << "] |";
  bool first = true;
  for (const auto& qm : quant_metrics()) {
    const auto col = column(rs, qm.field);
    j << (first ? "" : ",") << "\"" << qm.name << "\":{";
    first = false;
    for (int q = 0; q < 5; ++q) {
      const auto e = stats::quantile_with_ci(col, kQuantPs[q]);
      j << (q ? "," : "") << "\"" << kQuantNames[q] << "\":{\"value\":" << num(e.value) << ",\"ci_lo\":" << num(e.lo)
        << ",\"ci_hi\":" << num(e.hi) << "}";
      if (qm.field == &ScenarioResult::max_abs_e_h && (q == 2 || q == 3))
        md << " " << fmt(e.value) << " [" << fmt(e.lo) << ", " << fmt(e.hi) << "] |";
    }
    j << "}";
  }
  md << "\n";
  j << "}}";
  return j.str();
}

}  // namespace report_detail

struct ArmResults {
  std::string name;
  const std::vector<ScenarioResult>* results;
};

struct ReportOptions {
  int bootstrap_resamples = 2000;
  std::uint64_t bootstrap_seed = 7;
};

// Returns {json, markdown}.
inline std::pair<std::string, std::string> make_report(const std::vector<ScenarioResult>& rs,
                                                       const std::vector<ArmResults>& arms, const ReportOptions& ro,
                                                       const std::string& header_json) {
  using namespace report_detail;
  std::ostringstream j, md;
  j << "{" << header_json << ",\"note\":\"Failure rates are conditional on the scenario distribution in "
       "config/scenarios.cfg; they are not failure probabilities of a real aircraft.\"";
  md << "# Monte Carlo summary\n\nFailure rates below are conditional on the scenario distribution in "
        "`config/scenarios.cfg`; they are not failure probabilities of a real aircraft. Intervals are 95%: Wilson "
        "for rates, distribution-free order-statistic intervals for quantiles (`+inf` means the sample is too small "
        "to bound that quantile).\n\n";
  md << "| group | n | failures | failure rate [95% CI] | max_abs_e_h p99 (m) [CI] | max_abs_e_h p99.9 (m) [CI] |\n"
        "|---|---|---|---|---|---|\n";
  const auto all = select(rs, [](const ScenarioResult&) { return true; });
  j << ",\"overall\":" << group_json(all, md, "all");
  j << ",\"cohorts\":{";
  for (int c = 0; c < kNumCohorts; ++c) {
    const auto g = select(rs, [c](const ScenarioResult& r) { return r.cohort == c; });
    j << (c ? "," : "") << "\"" << cohort_name(c) << "\":" << group_json(g, md, cohort_name(c));
  }
  j << "}";

  // EKF consistency on the nominal cohort.
  const auto nom = select(rs, [](const ScenarioResult& r) { return r.cohort == kNominal; });
  std::vector<double> nees;
  for (const auto* r : nom)
    if (!std::isnan(r->mean_nees)) nees.push_back(r->mean_nees);
  const auto nees_ci = stats::mean_ci(nees);
  j << ",\"ekf_consistency_nominal\":{\"n\":" << nom.size() << ",\"mean_nees\":" << interval_json(nees_ci)
    << ",\"expected_nees\":9,\"sensors\":{";
  md << "\n## EKF consistency (nominal cohort, n = " << nom.size() << ")\n\nMean NEES " << fmt(nees_ci.est) << " ["
     << fmt(nees_ci.lo) << ", " << fmt(nees_ci.hi) << "], expected 9 (9-dimensional position/velocity/attitude "
     << "error).\n\n| sensor | mean NIS / dim [95% CI] | gate rejects | false-reject rate [95% CI] |\n|---|---|---|---|\n";
  for (int s = 0; s < kNumSensors; ++s) {
    std::vector<double> per;
    std::uint64_t rej = 0, cnt = 0;
    for (const auto* r : nom) {
      if (r->nis_count[s] > 0) per.push_back(r->nis_sum[s] / r->nis_count[s] / kSensorDim[s]);
      rej += static_cast<std::uint64_t>(r->gate_reject[s]);
      cnt += static_cast<std::uint64_t>(r->nis_count[s]);
    }
    const auto ci = stats::mean_ci(per);
    const auto w = stats::wilson(rej, cnt);
    j << (s ? "," : "") << "\"" << sensor_name(s) << "\":{\"nis_per_dim\":" << interval_json(ci)
      << ",\"updates\":" << cnt << ",\"rejects\":" << rej << ",\"false_reject_rate\":" << interval_json(w) << "}";
    md << "| " << sensor_name(s) << " | " << fmt(ci.est) << " [" << fmt(ci.lo) << ", " << fmt(ci.hi) << "] | " << rej
       << " / " << cnt << " | " << fmt(100 * w.est, 3) << "% [" << fmt(100 * w.lo, 3) << ", " << fmt(100 * w.hi, 3)
       << "] |\n";
  }
  j << "}}";

  // Lockouts.
  j << ",\"lockouts\":{";
  md << "\n## Sensor lockouts (rejected continuously for more than 5 s)\n\n| sensor | scenarios |\n|---|---|\n";
  for (int s = 0; s < kNumSensors; ++s) {
    std::uint64_t n = 0;
    for (const auto& r : rs) n += (r.lockout_bits >> s) & 1u;
    j << (s ? "," : "") << "\"" << sensor_name(s) << "\":" << n;
    md << "| " << sensor_name(s) << " | " << n << " |\n";
  }
  j << "}";

  // Paired ablation across arms (same scenarios).
  if (arms.size() >= 2) {
    j << ",\"ablation\":{\"arms\":[";
    md << "\n## Gate ablation (paired, same scenarios)\n\n| arm | failures | failure rate [95% CI] | max_abs_e_h p99 (m) |\n"
          "|---|---|---|---|\n";
    for (std::size_t a = 0; a < arms.size(); ++a) {
      const auto& v = *arms[a].results;
      std::uint64_t f = 0;
      for (const auto& r : v) f += r.failed() ? 1 : 0;
      std::vector<double> e;
      for (const auto& r : v) e.push_back(r.max_abs_e_h);
      std::sort(e.begin(), e.end());
      const auto w = stats::wilson(f, v.size());
      j << (a ? "," : "") << "{\"name\":\"" << arms[a].name << "\",\"failures\":" << f
        << ",\"failure_rate\":" << interval_json(w) << ",\"p99_max_abs_e_h\":" << num(stats::quantile_sorted(e, 0.99))
        << "}";
      md << "| " << arms[a].name << " | " << f << " | " << fmt(100 * w.est, 3) << "% [" << fmt(100 * w.lo, 3) << ", "
         << fmt(100 * w.hi, 3) << "] | " << fmt(stats::quantile_sorted(e, 0.99)) << " |\n";
    }
    j << "],\"pairs\":[";
    md << "\n| comparison (first vs second) | b: fail only in first | c: fail only in second | McNemar exact p | "
          "change in p99 max_abs_e_h (m) [bootstrap 95% CI] |\n|---|---|---|---|---|\n";
    bool firstp = true;
    for (std::size_t a = 0; a < arms.size(); ++a)
      for (std::size_t b = a + 1; b < arms.size(); ++b) {
        const auto& A = *arms[a].results;
        const auto& B = *arms[b].results;
        std::uint64_t nb = 0, nc = 0;
        std::vector<double> ea, eb;
        for (std::size_t i = 0; i < A.size() && i < B.size(); ++i) {
          nb += (A[i].failed() && !B[i].failed()) ? 1 : 0;
          nc += (!A[i].failed() && B[i].failed()) ? 1 : 0;
          ea.push_back(A[i].max_abs_e_h);
          eb.push_back(B[i].max_abs_e_h);
        }
        const double p = stats::mcnemar_exact(nb, nc);
        const auto bs = stats::paired_bootstrap_quantile_diff(ea, eb, 0.99, ro.bootstrap_resamples, ro.bootstrap_seed);
        j << (firstp ? "" : ",") << "{\"first\":\"" << arms[a].name << "\",\"second\":\"" << arms[b].name
          << "\",\"b\":" << nb << ",\"c\":" << nc << ",\"mcnemar_p\":" << num(p)
          << ",\"delta_p99_max_abs_e_h\":" << interval_json(bs) << "}";
        firstp = false;
        md << "| " << arms[a].name << " vs " << arms[b].name << " | " << nb << " | " << nc << " | " << fmt(p, 3) << " | "
           << fmt(bs.est) << " [" << fmt(bs.lo) << ", " << fmt(bs.hi) << "] |\n";
      }
    j << "]}";
  }
  j << "}\n";
  return {j.str(), md.str()};
}

inline std::string results_csv(const std::vector<ScenarioResult>& rs) {
  std::ostringstream o;
  bool first = true;
  ScenarioResult dummy{};
  for_each_field(dummy, [&](const char* n, std::uint64_t, bool) {
    o << (first ? "" : ",") << n;
    first = false;
  });
  o << ",cohort_name,failed\n";
  char buf[48];
  for (const auto& r : rs) {
    first = true;
    for_each_field(r, [&](const char*, std::uint64_t w, bool is_d) {
      if (is_d) {
        std::snprintf(buf, sizeof buf, "%.17g", std::bit_cast<double>(w));
      } else {
        std::snprintf(buf, sizeof buf, "%llu", static_cast<unsigned long long>(w));
      }
      o << (first ? "" : ",") << buf;
      first = false;
    });
    o << "," << cohort_name(r.cohort) << "," << (r.failed() ? 1 : 0) << "\n";
  }
  return o.str();
}

}  // namespace aero
