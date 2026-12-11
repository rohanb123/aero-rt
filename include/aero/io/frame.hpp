// Binary log and wire format: FileHeader (128 B) | TickFrame * n (704 B) | FileFooter (128 B).
// Little-endian, standard-layout, explicit padding only. docs/WIRE_FORMAT.md mirrors this file.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "aero/core/crc32c.hpp"
#include "aero/core/hash.hpp"
#include "aero/sim/sim_core.hpp"

namespace aero {

static_assert(std::endian::native == std::endian::little, "big-endian hosts are unsupported");

inline constexpr std::uint32_t kLogVersion = 1;
inline constexpr std::uint32_t kFrameSize = 704;
inline constexpr std::uint32_t kTickHz = 1000;
inline constexpr std::uint32_t kEndianMarker = 0x01020304u;
inline constexpr std::uint32_t kFrameTag = 0x52464B54u;  // "TKFR" little-endian
inline constexpr char kHeaderMagic[8] = {'A', 'E', 'R', 'O', 'L', 'O', 'G', '1'};
inline constexpr char kFooterMagic[8] = {'A', 'E', 'R', 'O', 'E', 'N', 'D', '1'};

// FileHeader.flags
enum HeaderFlag : std::uint32_t {
  kHdrFtz = 1u << 0,
  kHdrLossless = 1u << 1,
  kHdrGatingOff = 1u << 2,
  kHdrStructuredCov = 1u << 3,
  kHdrRecovery = 1u << 4,
};

// TickFrame.flags
enum FrameFlag : std::uint32_t {
  kFrGpsValid = 1u << 0,
  kFrBaroValid = 1u << 1,
  kFrAirspeedValid = 1u << 2,
  kFrCompassValid = 1u << 3,
  kFrGatedShift = 4,  // bits 4..8: gps_pos, gps_vel, baro, airspeed, compass gated
  kFrStall = 1u << 9,
  kFrViolation = 1u << 10,
  kFrTerminated = 1u << 11,
};

struct FileHeader {
  char magic[8];
  std::uint32_t version;
  std::uint32_t frame_size;
  std::uint32_t tick_hz;
  std::uint32_t endian_marker;
  std::uint64_t scenario_seed;
  std::uint64_t scenario_id;
  std::uint64_t config_hash;
  std::uint32_t flags;
  std::uint32_t n_ekf_states;
  std::uint64_t expected_frames;
  char build_id[32];
  std::uint8_t reserved[24];
  std::uint32_t reserved_u32;
  std::uint32_t header_crc32c;
};

struct alignas(64) TickFrame {
  std::uint32_t tag;
  std::uint32_t tick;
  std::uint32_t crc32c;  // over bytes [12, 704), written by the writer thread
  std::uint32_t flags;
  std::uint64_t state_hash;
  std::uint64_t fault_mask;
  double imu_accel[3];
  double imu_gyro[3];
  double gps_pos[3];
  double gps_vel[3];
  double baro_alt;
  double airspeed;
  double compass_yaw;
  double reserved_d;
  double ekf[18];  // q[4], p[3], v[3], bg[3], ba[3], wind[2]
  double P_diag[17];
  double cmd[4];  // elevator, aileron, rudder, throttle
  double act[4];
  double t_q[4];
  double t_p[3];
  double t_v_body[3];
  double t_omega[3];
  double nis[5];  // GPS pos, GPS vel, baro, airspeed, compass; -1 if no update this tick
  std::uint8_t reserved[56];
};

struct FileFooter {
  char magic[8];
  std::uint64_t frames_written;
  std::uint64_t frames_dropped;
  std::uint32_t first_tick;
  std::uint32_t last_tick;
  std::uint64_t final_state_hash;
  std::uint32_t file_crc32c;
  std::uint8_t reserved[80];
  std::uint32_t footer_crc32c;
};

#define AERO_CHECK_OFF(T, f, o) static_assert(offsetof(T, f) == (o), #T "::" #f)
static_assert(std::is_standard_layout_v<FileHeader> && std::is_trivially_copyable_v<FileHeader>);
static_assert(sizeof(FileHeader) == 128);
AERO_CHECK_OFF(FileHeader, version, 8);
AERO_CHECK_OFF(FileHeader, frame_size, 12);
AERO_CHECK_OFF(FileHeader, tick_hz, 16);
AERO_CHECK_OFF(FileHeader, endian_marker, 20);
AERO_CHECK_OFF(FileHeader, scenario_seed, 24);
AERO_CHECK_OFF(FileHeader, scenario_id, 32);
AERO_CHECK_OFF(FileHeader, config_hash, 40);
AERO_CHECK_OFF(FileHeader, flags, 48);
AERO_CHECK_OFF(FileHeader, n_ekf_states, 52);
AERO_CHECK_OFF(FileHeader, expected_frames, 56);
AERO_CHECK_OFF(FileHeader, build_id, 64);
AERO_CHECK_OFF(FileHeader, reserved, 96);
AERO_CHECK_OFF(FileHeader, reserved_u32, 120);
AERO_CHECK_OFF(FileHeader, header_crc32c, 124);

static_assert(std::is_standard_layout_v<TickFrame> && std::is_trivially_copyable_v<TickFrame>);
static_assert(sizeof(TickFrame) == kFrameSize && alignof(TickFrame) == 64);
AERO_CHECK_OFF(TickFrame, tick, 4);
AERO_CHECK_OFF(TickFrame, crc32c, 8);
AERO_CHECK_OFF(TickFrame, flags, 12);
AERO_CHECK_OFF(TickFrame, state_hash, 16);
AERO_CHECK_OFF(TickFrame, fault_mask, 24);
AERO_CHECK_OFF(TickFrame, imu_accel, 32);
AERO_CHECK_OFF(TickFrame, imu_gyro, 56);
AERO_CHECK_OFF(TickFrame, gps_pos, 80);
AERO_CHECK_OFF(TickFrame, gps_vel, 104);
AERO_CHECK_OFF(TickFrame, baro_alt, 128);
AERO_CHECK_OFF(TickFrame, airspeed, 136);
AERO_CHECK_OFF(TickFrame, compass_yaw, 144);
AERO_CHECK_OFF(TickFrame, reserved_d, 152);
AERO_CHECK_OFF(TickFrame, ekf, 160);
AERO_CHECK_OFF(TickFrame, P_diag, 304);
AERO_CHECK_OFF(TickFrame, cmd, 440);
AERO_CHECK_OFF(TickFrame, act, 472);
AERO_CHECK_OFF(TickFrame, t_q, 504);
AERO_CHECK_OFF(TickFrame, t_p, 536);
AERO_CHECK_OFF(TickFrame, t_v_body, 560);
AERO_CHECK_OFF(TickFrame, t_omega, 584);
AERO_CHECK_OFF(TickFrame, nis, 608);
AERO_CHECK_OFF(TickFrame, reserved, 648);

static_assert(std::is_standard_layout_v<FileFooter> && std::is_trivially_copyable_v<FileFooter>);
static_assert(sizeof(FileFooter) == 128);
AERO_CHECK_OFF(FileFooter, frames_written, 8);
AERO_CHECK_OFF(FileFooter, frames_dropped, 16);
AERO_CHECK_OFF(FileFooter, first_tick, 24);
AERO_CHECK_OFF(FileFooter, last_tick, 28);
AERO_CHECK_OFF(FileFooter, final_state_hash, 32);
AERO_CHECK_OFF(FileFooter, file_crc32c, 40);
AERO_CHECK_OFF(FileFooter, reserved, 44);
AERO_CHECK_OFF(FileFooter, footer_crc32c, 124);
#undef AERO_CHECK_OFF

inline constexpr std::size_t kFrameCrcOffset = 12;

inline std::uint32_t frame_crc(const TickFrame& f) noexcept {
  return crc32c(reinterpret_cast<const unsigned char*>(&f) + kFrameCrcOffset, kFrameSize - kFrameCrcOffset);
}
inline std::uint32_t header_crc(const FileHeader& h) noexcept { return crc32c(&h, 124); }
inline std::uint32_t footer_crc(const FileFooter& f) noexcept { return crc32c(&f, 124); }

inline FileHeader make_header(std::uint64_t seed, std::uint64_t id, std::uint64_t config_hash, std::uint32_t flags,
                              std::uint64_t expected_frames, const char* build_id) noexcept {
  FileHeader h;
  std::memset(&h, 0, sizeof h);
  std::memcpy(h.magic, kHeaderMagic, 8);
  h.version = kLogVersion;
  h.frame_size = kFrameSize;
  h.tick_hz = kTickHz;
  h.endian_marker = kEndianMarker;
  h.scenario_seed = seed;
  h.scenario_id = id;
  h.config_hash = config_hash;
  h.flags = flags;
  h.n_ekf_states = kNx;
  h.expected_frames = expected_frames;
  if (build_id) std::strncpy(h.build_id, build_id, sizeof h.build_id);
  h.header_crc32c = header_crc(h);
  return h;
}

// Fills every byte of `f` (slots are reused) except crc32c, which is left zero for the
// writer thread. Hot path: no allocation, no branches on data beyond validity selects.
inline void fill_frame(TickFrame& f, long k, const TickOut<double>& o, std::uint64_t state_hash,
                       std::uint64_t fault_mask) noexcept {
  const SensorSample<double>& z = o.sens;
  std::uint32_t flags = 0;
  flags |= z.gps_valid ? kFrGpsValid : 0u;
  flags |= z.baro_valid ? kFrBaroValid : 0u;
  flags |= z.airspeed_valid ? kFrAirspeedValid : 0u;
  flags |= z.compass_valid ? kFrCompassValid : 0u;
  for (int s = 0; s < kNumSensors; ++s) flags |= (o.gated[s] ? 1u : 0u) << (kFrGatedShift + s);
  flags |= o.stall ? kFrStall : 0u;
  flags |= o.violation ? kFrViolation : 0u;
  flags |= o.terminated ? kFrTerminated : 0u;

  f.tag = kFrameTag;
  f.tick = static_cast<std::uint32_t>(k);
  f.crc32c = 0;
  f.flags = flags;
  f.state_hash = state_hash;
  f.fault_mask = fault_mask;
  for (int i = 0; i < 3; ++i) {
    f.imu_accel[i] = z.accel[i];
    f.imu_gyro[i] = z.gyro[i];
    f.gps_pos[i] = z.gps_valid ? z.gps_pos[i] : 0.0;
    f.gps_vel[i] = z.gps_valid ? z.gps_vel[i] : 0.0;
  }
  f.baro_alt = z.baro;
  f.airspeed = z.airspeed;
  f.compass_yaw = z.compass;
  f.reserved_d = 0.0;
  std::memcpy(f.ekf, o.ekf18, sizeof f.ekf);
  std::memcpy(f.P_diag, o.P_diag, sizeof f.P_diag);
  std::memcpy(f.cmd, o.cmd, sizeof f.cmd);
  std::memcpy(f.act, o.act, sizeof f.act);
  const PlantState<double>& x = o.truth;
  f.t_q[0] = x.q.w;
  f.t_q[1] = x.q.x;
  f.t_q[2] = x.q.y;
  f.t_q[3] = x.q.z;
  for (int i = 0; i < 3; ++i) {
    f.t_p[i] = x.p[i];
    f.t_v_body[i] = x.vb[i];
    f.t_omega[i] = x.om[i];
  }
  std::memcpy(f.nis, o.nis, sizeof f.nis);
  std::memset(f.reserved, 0, sizeof f.reserved);
}

// Sensor sample as the estimator consumed it, reconstructed from a frame (for resim).
inline SensorSample<double> frame_sensors(const TickFrame& f) noexcept {
  SensorSample<double> z;
  for (int i = 0; i < 3; ++i) {
    z.accel[i] = f.imu_accel[i];
    z.gyro[i] = f.imu_gyro[i];
    z.gps_pos[i] = f.gps_pos[i];
    z.gps_vel[i] = f.gps_vel[i];
  }
  z.baro = f.baro_alt;
  z.airspeed = f.airspeed;
  z.compass = f.compass_yaw;
  z.gps_valid = (f.flags & kFrGpsValid) != 0;
  z.baro_valid = (f.flags & kFrBaroValid) != 0;
  z.airspeed_valid = (f.flags & kFrAirspeedValid) != 0;
  z.compass_valid = (f.flags & kFrCompassValid) != 0;
  return z;
}

}  // namespace aero
