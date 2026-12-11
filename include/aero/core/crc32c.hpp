// CRC32C (Castagnoli, reflected poly 0x82F63B78, init/xorout 0xFFFFFFFF).
// Portable slice-by-8 implementation plus an optional hardware path
// (SSE4.2 crc32 on x86-64, ARMv8 CRC32C on aarch64), chosen at runtime.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(__x86_64__)
#include <cpuid.h>
#elif defined(__aarch64__)
#include <arm_acle.h>
#if defined(__linux__)
#include <sys/auxv.h>
#ifndef HWCAP_CRC32
#define HWCAP_CRC32 (1 << 7)
#endif
#endif
#if defined(__clang__)
#define AERO_CRC_TARGET __attribute__((target("crc")))
#else
#define AERO_CRC_TARGET __attribute__((target("+crc")))
#endif
#endif

namespace aero {
namespace crc_detail {

constexpr std::uint32_t kPoly = 0x82F63B78u;

constexpr std::array<std::array<std::uint32_t, 256>, 8> make_tables() {
  std::array<std::array<std::uint32_t, 256>, 8> t{};
  for (std::uint32_t i = 0; i < 256; ++i) {
    std::uint32_t c = i;
    for (int k = 0; k < 8; ++k) c = (c & 1u) ? (c >> 1) ^ kPoly : (c >> 1);
    t[0][i] = c;
  }
  for (std::uint32_t i = 0; i < 256; ++i)
    for (int s = 1; s < 8; ++s) t[s][i] = (t[s - 1][i] >> 8) ^ t[0][t[s - 1][i] & 0xFFu];
  return t;
}
inline constexpr auto kTables = make_tables();

inline std::uint64_t load_le64(const unsigned char* p) noexcept {
  std::uint64_t v;
  std::memcpy(&v, p, 8);  // little-endian host asserted in frame.hpp
  return v;
}

}  // namespace crc_detail

// Raw state update (no pre/post inversion).
inline std::uint32_t crc32c_update_sw(std::uint32_t crc, const void* data, std::size_t n) noexcept {
  const auto& t = crc_detail::kTables;
  const auto* p = static_cast<const unsigned char*>(data);
  while (n >= 8) {
    const std::uint64_t w = crc_detail::load_le64(p) ^ crc;
    crc = t[7][w & 0xFF] ^ t[6][(w >> 8) & 0xFF] ^ t[5][(w >> 16) & 0xFF] ^ t[4][(w >> 24) & 0xFF] ^
          t[3][(w >> 32) & 0xFF] ^ t[2][(w >> 40) & 0xFF] ^ t[1][(w >> 48) & 0xFF] ^ t[0][w >> 56];
    p += 8;
    n -= 8;
  }
  while (n--) crc = (crc >> 8) ^ t[0][(crc ^ *p++) & 0xFFu];
  return crc;
}

#if defined(__x86_64__)
__attribute__((target("sse4.2"))) inline std::uint32_t crc32c_update_hw_impl(std::uint32_t crc, const void* data,
                                                                              std::size_t n) noexcept {
  const auto* p = static_cast<const unsigned char*>(data);
  std::uint64_t c = crc;
  while (n >= 8) {
    c = __builtin_ia32_crc32di(c, crc_detail::load_le64(p));
    p += 8;
    n -= 8;
  }
  auto c32 = static_cast<std::uint32_t>(c);
  while (n--) c32 = __builtin_ia32_crc32qi(c32, *p++);
  return c32;
}
inline bool crc32c_hw_available() noexcept {
  unsigned a, b, c, d;
  if (!__get_cpuid(1, &a, &b, &c, &d)) return false;
  return (c & bit_SSE4_2) != 0;
}
#elif defined(__aarch64__)
AERO_CRC_TARGET inline std::uint32_t crc32c_update_hw_impl(std::uint32_t crc, const void* data,
                                                                            std::size_t n) noexcept {
  const auto* p = static_cast<const unsigned char*>(data);
  while (n >= 8) {
    crc = __crc32cd(crc, crc_detail::load_le64(p));
    p += 8;
    n -= 8;
  }
  while (n--) crc = __crc32cb(crc, *p++);
  return crc;
}
inline bool crc32c_hw_available() noexcept {
#if defined(__APPLE__)
  return true;  // all Apple Silicon implements ARMv8 CRC32
#elif defined(__linux__)
  return (getauxval(AT_HWCAP) & HWCAP_CRC32) != 0;
#else
  return false;
#endif
}
#else
inline bool crc32c_hw_available() noexcept { return false; }
inline std::uint32_t crc32c_update_hw_impl(std::uint32_t crc, const void* d, std::size_t n) noexcept {
  return crc32c_update_sw(crc, d, n);
}
#endif

inline std::uint32_t crc32c_update_hw(std::uint32_t crc, const void* data, std::size_t n) noexcept {
  return crc32c_update_hw_impl(crc, data, n);
}

inline bool crc32c_use_hw() noexcept {
  static const bool use = crc32c_hw_available();
  return use;
}

inline std::uint32_t crc32c_update(std::uint32_t crc, const void* data, std::size_t n) noexcept {
  return crc32c_use_hw() ? crc32c_update_hw(crc, data, n) : crc32c_update_sw(crc, data, n);
}

// One-shot CRC32C with standard init/xorout.
inline std::uint32_t crc32c(const void* data, std::size_t n) noexcept {
  return ~crc32c_update(0xFFFFFFFFu, data, n);
}
inline std::uint32_t crc32c_sw(const void* data, std::size_t n) noexcept {
  return ~crc32c_update_sw(0xFFFFFFFFu, data, n);
}

}  // namespace aero
