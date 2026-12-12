// Offline replay of a telemetry log (aero_replay): resim (estimator + controller from the
// logged sensor stream), resim-full (whole closed loop from seed/id/config), A/B of
// estimator/controller variants, and CSV export. Setup-only code; allocates freely.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "aero/core/config.hpp"
#include "aero/io/frame.hpp"
#include "aero/io/log_reader.hpp"
#include "aero/sim/config_load.hpp"

namespace aero {

// ---- frame field table (byte offsets of every scalar) -----------------------------------
struct FrameField {
  std::string name;  // e.g. "ekf[4]"
  std::size_t offset;
  bool is_double;    // else uint32 (tick, flags, crc) or uint64 (hash, fault_mask)
  int int_bytes;
};

inline const std::vector<FrameField>& frame_fields() {
  static const std::vector<FrameField> t = [] {
    std::vector<FrameField> v;
    auto ints = [&](const char* n, std::size_t off, int bytes) { v.push_back({n, off, false, bytes}); };
    auto dbl = [&](const char* n, std::size_t off, int count) {
      for (int i = 0; i < count; ++i)
        v.push_back({count == 1 ? std::string(n) : std::string(n) + "[" + std::to_string(i) + "]",
                     off + static_cast<std::size_t>(8 * i), true, 8});
    };
    ints("tag", offsetof(TickFrame, tag), 4);
    ints("tick", offsetof(TickFrame, tick), 4);
    ints("crc32c", offsetof(TickFrame, crc32c), 4);
    ints("flags", offsetof(TickFrame, flags), 4);
    ints("state_hash", offsetof(TickFrame, state_hash), 8);
    ints("fault_mask", offsetof(TickFrame, fault_mask), 8);
    dbl("imu_accel", offsetof(TickFrame, imu_accel), 3);
    dbl("imu_gyro", offsetof(TickFrame, imu_gyro), 3);
    dbl("gps_pos", offsetof(TickFrame, gps_pos), 3);
    dbl("gps_vel", offsetof(TickFrame, gps_vel), 3);
    dbl("baro_alt", offsetof(TickFrame, baro_alt), 1);
    dbl("airspeed", offsetof(TickFrame, airspeed), 1);
    dbl("compass_yaw", offsetof(TickFrame, compass_yaw), 1);
    dbl("reserved_d", offsetof(TickFrame, reserved_d), 1);
    dbl("ekf", offsetof(TickFrame, ekf), 18);
    dbl("P_diag", offsetof(TickFrame, P_diag), 17);
    dbl("cmd", offsetof(TickFrame, cmd), 4);
    dbl("act", offsetof(TickFrame, act), 4);
    dbl("t_q", offsetof(TickFrame, t_q), 4);
    dbl("t_p", offsetof(TickFrame, t_p), 3);
    dbl("t_v_body", offsetof(TickFrame, t_v_body), 3);
    dbl("t_omega", offsetof(TickFrame, t_omega), 3);
    dbl("nis", offsetof(TickFrame, nis), 5);
    for (std::size_t off = offsetof(TickFrame, reserved); off < kFrameSize; off += 8)
      v.push_back({"reserved+" + std::to_string(off - offsetof(TickFrame, reserved)), off, false, 8});
    return v;
  }();
  return t;
}

inline const FrameField& field_at(std::size_t byte) {
  const auto& t = frame_fields();
  for (std::size_t i = t.size(); i-- > 0;)
    if (t[i].offset <= byte) return t[i];
  return t.front();
}

inline std::string field_value(const TickFrame& f, const FrameField& fd) {
  const auto* b = reinterpret_cast<const unsigned char*>(&f) + fd.offset;
  char buf[64];
  if (fd.is_double) {
    double d;
    std::memcpy(&d, b, 8);
    std::snprintf(buf, sizeof buf, "%.17g", d);
  } else if (fd.int_bytes == 4) {
    std::uint32_t u;
    std::memcpy(&u, b, 4);
    std::snprintf(buf, sizeof buf, "%u", u);
  } else {
    std::uint64_t u;
    std::memcpy(&u, b, 8);
    std::snprintf(buf, sizeof buf, "0x%016llx", static_cast<unsigned long long>(u));
  }
  return buf;
}

// ---- common -----------------------------------------------------------------------------
struct ReplayError {
  bool ok = true;
  std::string message;
};

// Frames must start at tick 0 and be contiguous (no dropped frames).
inline ReplayError require_contiguous(const LogData& d) {
  if (std::string e = check_header(d); !e.empty()) return {false, e};
  if (d.n_frames == 0) return {false, "log has no frames"};
  for (std::size_t i = 0; i < d.n_frames; ++i)
    if (d.frame(i).tick != i)
      return {false, "log is not contiguous from tick 0 (frame " + std::to_string(i) + " has tick " +
                         std::to_string(d.frame(i).tick) + "); replay needs a log without dropped frames"};
  return {};
}

inline std::string config_hash_note(const LogData& d, std::uint64_t h) {
  if (h == d.header.config_hash) return {};
  char buf[160];
  std::snprintf(buf, sizeof buf, "warning: config hash %016llx differs from the log header's %016llx",
                static_cast<unsigned long long>(h), static_cast<unsigned long long>(d.header.config_hash));
  return buf;
}

// ---- resim -------------------------------------------------------------------------------
struct ResimReport {
  bool ok = true;
  std::string message;  // first mismatch or refusal
  long tick = -1;
  std::string field, logged, recomputed;
  std::size_t frames_checked = 0;
  std::string note;  // e.g. config hash warning
};

inline ResimReport resim(const LogData& d, const Config& cfg) {
  ResimReport r;
  if (auto e = require_contiguous(d); !e.ok) {
    r.ok = false;
    r.message = e.message;
    return r;
  }
  const SimSetup s = make_setup(cfg, d.header.scenario_seed, d.header.scenario_id);
  r.note = config_hash_note(d, s.config_hash);
  auto core = std::make_unique<SimCore<double>>();
  start_core(*core, s);
  bool was_term = false;
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    const TickFrame f = d.frame(i);
    core->resim_tick(static_cast<long>(i), frame_sensors(f), was_term);
    const TickOut<double>& o = core->out();
    auto cmp = [&](const char* name, const double* got, const double* logged, int n) {
      if (std::memcmp(got, logged, sizeof(double) * static_cast<std::size_t>(n)) == 0) return true;
      for (int j = 0; j < n; ++j)
        if (std::memcmp(&got[j], &logged[j], 8) != 0) {
          char a[40], b[40];
          std::snprintf(a, sizeof a, "%.17g", logged[j]);
          std::snprintf(b, sizeof b, "%.17g", got[j]);
          r.ok = false;
          r.tick = static_cast<long>(f.tick);
          r.field = std::string(name) + "[" + std::to_string(j) + "]";
          r.logged = a;
          r.recomputed = b;
          r.message = "mismatch at tick " + std::to_string(f.tick) + " in " + r.field + ": logged " + a +
                      ", recomputed " + b;
          break;
        }
      return false;
    };
    if (!cmp("ekf", o.ekf18, f.ekf, 18) || !cmp("P_diag", o.P_diag, f.P_diag, 17) || !cmp("cmd", o.cmd, f.cmd, 4))
      return r;
    was_term = (f.flags & kFrTerminated) != 0;
    ++r.frames_checked;
  }
  return r;
}

// ---- resim-full ----------------------------------------------------------------------------
// Re-runs the whole closed loop and builds each frame exactly as aero_rt does.
inline TickFrame build_frame(SimCore<double>& core, StateHash& hash, long k) {
  core.tick(k);
  const TickOut<double>& o = core.out();
  hash.fold_tick(static_cast<std::uint64_t>(k), o.ekf18, o.cmd);
  TickFrame f;
  fill_frame(f, k, o, hash.h, core.faults().mask_lane(0, k));
  return f;
}

inline ResimReport resim_full(const LogData& d, const Config& cfg) {
  ResimReport r;
  if (auto e = require_contiguous(d); !e.ok) {
    r.ok = false;
    r.message = e.message;
    return r;
  }
  const SimSetup s = make_setup(cfg, d.header.scenario_seed, d.header.scenario_id);
  r.note = config_hash_note(d, s.config_hash);
  auto core = std::make_unique<SimCore<double>>();
  start_core(*core, s);
  StateHash hash;
  hash.init(d.header.scenario_seed, d.header.scenario_id);
  const auto* raw = d.bytes.data();
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    const TickFrame got = build_frame(*core, hash, static_cast<long>(i));
    const auto* a = reinterpret_cast<const unsigned char*>(&got);
    const auto* b = raw + d.frame_offset(i);
    for (std::size_t byte = 0; byte < kFrameSize; ++byte) {
      if (byte >= 8 && byte < 12) continue;  // crc32c is written by the writer
      if (a[byte] != b[byte]) {
        const FrameField& fd = field_at(byte);
        const TickFrame logged = d.frame(i);
        r.ok = false;
        r.tick = static_cast<long>(i);
        r.field = fd.name;
        r.logged = field_value(logged, fd);
        r.recomputed = field_value(got, fd);
        r.message = "mismatch at tick " + std::to_string(i) + " in " + fd.name + ": logged " + r.logged +
                    ", recomputed " + r.recomputed;
        return r;
      }
    }
    ++r.frames_checked;
  }
  return r;
}

// Re-simulates the log and prints the controller references (not logged in frames),
// one row per `decimate` ticks: tick,h_ref,psi_ref,V_ref. Used for trajectory plots.
inline bool write_refs(const LogData& d, const Config& cfg, std::size_t decimate, std::FILE* out) {
  if (!require_contiguous(d).ok) return false;
  if (decimate == 0) decimate = 1;
  const SimSetup s = make_setup(cfg, d.header.scenario_seed, d.header.scenario_id);
  auto core = std::make_unique<SimCore<double>>();
  start_core(*core, s);
  StateHash hash;
  hash.init(d.header.scenario_seed, d.header.scenario_id);
  std::fprintf(out, "tick,h_ref,psi_ref,V_ref\n");
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    (void)build_frame(*core, hash, static_cast<long>(i));
    if (i % decimate == 0)
      std::fprintf(out, "%zu,%.17g,%.17g,%.17g\n", i, core->ctrl().h_ref, core->ctrl().psi_ref, core->ctrl().V_ref);
  }
  return true;
}

// ---- A/B ---------------------------------------------------------------------------------
struct AbSide {
  double pos_sq = 0, pos_max = 0, vel_sq = 0, vel_max = 0, att_sq = 0, att_max = 0;
  double nis_sum[kNumSensors]{};
  long nis_n[kNumSensors]{};
  long gated[kNumSensors]{};
  std::size_t n = 0;
};

struct AbReport {
  bool ok = true;
  std::string message, note;
  AbSide base, var;
  double cmd_max_diff[4]{}, cmd_sq_diff[4]{};
  double est_max_diff = 0;  // max |difference| over the 18 estimator outputs
  std::size_t n = 0;
};

inline AbReport ab_compare(const LogData& d, const Config& base_cfg, const Config& var_cfg) {
  AbReport r;
  if (auto e = require_contiguous(d); !e.ok) {
    r.ok = false;
    r.message = e.message;
    return r;
  }
  const SimSetup sb = make_setup(base_cfg, d.header.scenario_seed, d.header.scenario_id);
  const SimSetup sv = make_setup(var_cfg, d.header.scenario_seed, d.header.scenario_id);
  r.note = config_hash_note(d, sb.config_hash);
  auto cb = std::make_unique<SimCore<double>>();
  auto cv = std::make_unique<SimCore<double>>();
  start_core(*cb, sb);
  start_core(*cv, sv);
  bool was_term = false;
  auto accumulate = [](AbSide& a, const SimCore<double>& c, const TickFrame& f) {
    const EkfState<double>& e = c.ekf();
    const Quat<double> qt{f.t_q[0], f.t_q[1], f.t_q[2], f.t_q[3]};
    const Vec3<double> pt = vec3(f.t_p[0], f.t_p[1], f.t_p[2]);
    const Vec3<double> vt = rotate(qt, vec3(f.t_v_body[0], f.t_v_body[1], f.t_v_body[2]));
    const double ep = norm(e.p - pt), ev = norm(e.v - vt), ea = norm(ekf_att_error(e.q, qt));
    a.pos_sq += ep * ep;
    a.vel_sq += ev * ev;
    a.att_sq += ea * ea;
    a.pos_max = std::max(a.pos_max, ep);
    a.vel_max = std::max(a.vel_max, ev);
    a.att_max = std::max(a.att_max, ea);
    for (int s = 0; s < kNumSensors; ++s) {
      if (e.nis[s] >= 0) {
        if (e.gated[s]) {
          ++a.gated[s];
        } else {
          a.nis_sum[s] += e.nis[s];
          ++a.nis_n[s];
        }
      }
    }
    ++a.n;
  };
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    const TickFrame f = d.frame(i);
    const SensorSample<double> z = frame_sensors(f);
    cb->resim_tick(static_cast<long>(i), z, was_term);
    cv->resim_tick(static_cast<long>(i), z, was_term);
    accumulate(r.base, *cb, f);
    accumulate(r.var, *cv, f);
    for (int c = 0; c < 4; ++c) {
      const double dc = cv->out().cmd[c] - cb->out().cmd[c];
      r.cmd_max_diff[c] = std::max(r.cmd_max_diff[c], std::abs(dc));
      r.cmd_sq_diff[c] += dc * dc;
    }
    for (int j = 0; j < 18; ++j)
      r.est_max_diff = std::max(r.est_max_diff, std::abs(cv->out().ekf18[j] - cb->out().ekf18[j]));
    was_term = (f.flags & kFrTerminated) != 0;
    ++r.n;
  }
  return r;
}

inline std::string ab_text(const AbReport& r) {
  static const char* sn[kNumSensors] = {"gps_pos", "gps_vel", "baro", "airspeed", "compass"};
  std::ostringstream o;
  char buf[256];
  const double n = static_cast<double>(r.n > 0 ? r.n : 1);
  o << "A/B over " << r.n << " ticks (baseline | variant)\n";
  auto row = [&](const char* name, double b, double v) {
    std::snprintf(buf, sizeof buf, "  %-22s %12.6g | %12.6g\n", name, b, v);
    o << buf;
  };
  row("pos err rms [m]", std::sqrt(r.base.pos_sq / n), std::sqrt(r.var.pos_sq / n));
  row("pos err max [m]", r.base.pos_max, r.var.pos_max);
  row("vel err rms [m/s]", std::sqrt(r.base.vel_sq / n), std::sqrt(r.var.vel_sq / n));
  row("vel err max [m/s]", r.base.vel_max, r.var.vel_max);
  row("att err rms [deg]", std::sqrt(r.base.att_sq / n) * 180 / M_PI, std::sqrt(r.var.att_sq / n) * 180 / M_PI);
  row("att err max [deg]", r.base.att_max * 180 / M_PI, r.var.att_max * 180 / M_PI);
  for (int s = 0; s < kNumSensors; ++s) {
    const double mb = r.base.nis_n[s] ? r.base.nis_sum[s] / static_cast<double>(r.base.nis_n[s]) : 0;
    const double mv = r.var.nis_n[s] ? r.var.nis_sum[s] / static_cast<double>(r.var.nis_n[s]) : 0;
    std::snprintf(buf, sizeof buf, "  %-22s %12.6g | %12.6g   gated %ld | %ld\n", (std::string("mean NIS ") + sn[s]).c_str(),
                  mb, mv, r.base.gated[s], r.var.gated[s]);
    o << buf;
  }
  static const char* cn[4] = {"elevator", "aileron", "rudder", "throttle"};
  o << "command difference (variant - baseline)\n";
  for (int c = 0; c < 4; ++c) {
    std::snprintf(buf, sizeof buf, "  %-10s max %.6g  rms %.6g\n", cn[c], r.cmd_max_diff[c], std::sqrt(r.cmd_sq_diff[c] / n));
    o << buf;
  }
  std::snprintf(buf, sizeof buf, "max estimator output difference: %.6g\n", r.est_max_diff);
  o << buf;
  o << "note: the sensor stream came from a closed loop flown by the original controller. Estimator A/B is\n"
       "      exact (sensors do not depend on the estimator); controller A/B is open-loop (commands are\n"
       "      compared, but the aircraft would have responded differently to the variant's commands).\n";
  return o.str();
}

// ---- CSV ---------------------------------------------------------------------------------
// `spec`: comma-separated names; a group name ("ekf") expands to all its elements.
inline std::vector<const FrameField*> select_fields(const std::string& spec, std::string& err) {
  std::vector<const FrameField*> out;
  std::stringstream ss(spec);
  std::string name;
  while (std::getline(ss, name, ',')) {
    if (name.empty()) continue;
    bool found = false;
    for (const auto& f : frame_fields())
      if (f.name == name || f.name.rfind(name + "[", 0) == 0) {
        out.push_back(&f);
        found = true;
      }
    if (!found) {
      err = "unknown field '" + name + "'";
      return {};
    }
  }
  return out;
}

inline void write_csv(const LogData& d, const std::vector<const FrameField*>& fields, std::size_t decimate,
                      std::FILE* out) {
  for (std::size_t j = 0; j < fields.size(); ++j) std::fprintf(out, "%s%s", j ? "," : "", fields[j]->name.c_str());
  std::fprintf(out, "\n");
  if (decimate == 0) decimate = 1;
  for (std::size_t i = 0; i < d.n_frames; i += decimate) {
    const TickFrame f = d.frame(i);
    for (std::size_t j = 0; j < fields.size(); ++j) {
      const FrameField& fd = *fields[j];
      std::string v = field_value(f, fd);
      std::fprintf(out, "%s%s", j ? "," : "", v.c_str());
    }
    std::fprintf(out, "\n");
  }
}

}  // namespace aero
