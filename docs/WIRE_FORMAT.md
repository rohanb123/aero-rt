# Telemetry wire format (AEROLOG1, version 1)

A log file is `FileHeader (128 B) | TickFrame x n (704 B each) | FileFooter (128 B)`. The
UDP stream carries the same 704-byte frames, one per datagram. Every multi-byte value is
little-endian; big-endian hosts are unsupported. All structs have explicit padding only;
`include/aero/io/frame.hpp` checks every offset with `static_assert`, and
`tools/aero_log.py` generates its `struct` formats from tables that mirror this file.

CRC32C is Castagnoli (polynomial 0x1EDC6F41, reflected 0x82F63B78, init and xorout
0xFFFFFFFF); `CRC32C("123456789") = 0xE3069283`.

## FileHeader (128 bytes)

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 8 | `magic` | ASCII `AEROLOG1` |
| 8 | 4 | `version` | 1 |
| 12 | 4 | `frame_size` | 704 |
| 16 | 4 | `tick_hz` | 1000 |
| 20 | 4 | `endian_marker` | 0x01020304 |
| 24 | 8 | `scenario_seed` | master seed |
| 32 | 8 | `scenario_id` | scenario index |
| 40 | 8 | `config_hash` | FNV-1a 64 over the canonical config (sorted `key=value` lines of every value read) |
| 48 | 4 | `flags` | bit0 FTZ/DAZ, bit1 lossless, bit2 gating disabled, bit3 structured covariance propagation, bit4 lockout recovery |
| 52 | 4 | `n_ekf_states` | 17 |
| 56 | 8 | `expected_frames` | requested tick count |
| 64 | 32 | `build_id` | NUL-padded: git short hash + compiler id. Excluded from golden comparisons |
| 96 | 24 | reserved | zero |
| 120 | 4 | `reserved_u32` | zero |
| 124 | 4 | `header_crc32c` | CRC32C of bytes [0, 124) |

## TickFrame (704 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | `tag` = 0x52464B54 ("TKFR") |
| 4 | 4 | `tick` (t = tick x 1 ms) |
| 8 | 4 | `crc32c` of bytes [12, 704), written by the writer thread |
| 12 | 4 | `flags`: bit0 gps_valid, bit1 baro_valid, bit2 airspeed_valid, bit3 compass_valid, bits 4-8 gated (gps_pos, gps_vel, baro, airspeed, compass), bit9 stall, bit10 failure condition this tick, bit11 terminated |
| 16 | 8 | `state_hash`: rolling hash through this tick |
| 24 | 8 | `fault_mask`: active injected faults (FaultBit order) |
| 32 | 48 | `imu_accel[3]`, `imu_gyro[3]` |
| 80 | 48 | `gps_pos[3]`, `gps_vel[3]` (zero when not valid) |
| 128 | 32 | `baro_alt`, `airspeed`, `compass_yaw`, `reserved_d` |
| 160 | 144 | EKF output: `q[4]`, `p[3]`, `v[3]`, `bg[3]`, `ba[3]`, `wind[2]` |
| 304 | 136 | `P_diag[17]` |
| 440 | 32 | `cmd[4]`: elevator, aileron, rudder (rad), throttle (0..1) |
| 472 | 32 | `act[4]`: actuator state applied to the plant this tick |
| 504 | 104 | truth at the start of the tick: `t_q[4]`, `t_p[3]`, `t_v_body[3]`, `t_omega[3]` |
| 608 | 40 | `nis[5]`: GPS pos, GPS vel, baro, airspeed, compass; -1 if no update this tick |
| 648 | 56 | reserved (zero) |

Doubles are IEEE-754 binary64. The frame for tick k holds the sensor sample the estimator
consumed at tick k, the estimator output after it, the command issued at tick k, the
actuator state that acted on the plant, and the truth state at the start of the tick.

## FileFooter (128 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | `magic` = `AEROEND1` |
| 8 | 8 | `frames_written` |
| 16 | 8 | `frames_dropped` (ring full; never blocks the hot thread) |
| 24 | 4 | `first_tick` |
| 28 | 4 | `last_tick` |
| 32 | 8 | `final_state_hash` (from the hot thread) |
| 40 | 4 | `file_crc32c`: CRC32C of every byte before the footer |
| 44 | 80 | reserved (zero) |
| 124 | 4 | `footer_crc32c` of bytes [0, 124) |

A file without a valid footer is truncated; `aero_replay verify` reports it and still
checks the frames that are present.

## Rolling state hash

64-bit FNV-1a style over 8-byte words, `h = (h ^ w) * 0x100000001b3 (mod 2^64)`. Before
tick 0: `h = 0xcbf29ce484222325`, then fold `scenario_seed`, then `scenario_id`. Each tick
folds `tick`, the 18 EKF-output doubles and the 4 `cmd` doubles as raw bit patterns (so
-0.0 and +0.0 differ).

## Versioning

Readers reject an unknown `version` and any `frame_size` other than 704 for version 1.
Any layout change increments `version`.
