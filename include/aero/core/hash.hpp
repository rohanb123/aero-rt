// Rolling state hash: FNV-1a-style fold over 8-byte words.
#pragma once

#include <bit>
#include <cstdint>

namespace aero {

inline constexpr std::uint64_t kFnvOffset = 0xcbf29ce484222325ull;
inline constexpr std::uint64_t kFnvPrime = 0x100000001b3ull;

constexpr std::uint64_t fold_word(std::uint64_t h, std::uint64_t w) noexcept { return (h ^ w) * kFnvPrime; }

struct StateHash {
  std::uint64_t h = kFnvOffset;

  // Once per run before tick 0: offset basis, then scenario_seed, then scenario_id.
  constexpr void init(std::uint64_t scenario_seed, std::uint64_t scenario_id) noexcept {
    h = kFnvOffset;
    h = fold_word(h, scenario_seed);
    h = fold_word(h, scenario_id);
  }
  // Per tick: tick, 18 EKF-output doubles, 4 cmd doubles (raw bit patterns).
  constexpr void fold_tick(std::uint64_t tick, const double* ekf18, const double* cmd4) noexcept {
    h = fold_word(h, tick);
    for (int i = 0; i < 18; ++i) h = fold_word(h, std::bit_cast<std::uint64_t>(ekf18[i]));
    for (int i = 0; i < 4; ++i) h = fold_word(h, std::bit_cast<std::uint64_t>(cmd4[i]));
  }
};

}  // namespace aero
