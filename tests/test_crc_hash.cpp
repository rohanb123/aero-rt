#include <catch2/catch_test_macros.hpp>
#include <bit>
#include <cstring>
#include <random>
#include <vector>

#include "aero/core/crc32c.hpp"
#include "aero/core/hash.hpp"

using namespace aero;

TEST_CASE("CRC32C test vector", "[crc]") {
  const char* s = "123456789";
  REQUIRE(crc32c_sw(s, 9) == 0xE3069283u);
  REQUIRE(crc32c(s, 9) == 0xE3069283u);
  REQUIRE(crc32c_sw("", 0) == 0u);
}

TEST_CASE("CRC32C hardware and software agree on every length 0..300 and misaligned offsets", "[crc]") {
  if (!crc32c_hw_available()) SKIP("no hardware CRC32C on this CPU");
  std::mt19937_64 rng(5);
  std::vector<unsigned char> buf(400);
  for (auto& c : buf) c = static_cast<unsigned char>(rng());
  for (std::size_t off = 0; off < 8; ++off)
    for (std::size_t n = 0; n <= 300; ++n) {
      const auto sw = ~crc32c_update_sw(0xFFFFFFFFu, buf.data() + off, n);
      const auto hw = ~crc32c_update_hw(0xFFFFFFFFu, buf.data() + off, n);
      REQUIRE(sw == hw);
    }
}

TEST_CASE("CRC32C incremental update equals one-shot", "[crc]") {
  std::vector<unsigned char> buf(1000);
  for (std::size_t i = 0; i < buf.size(); ++i) buf[i] = static_cast<unsigned char>(i * 7 + 3);
  std::uint32_t c = 0xFFFFFFFFu;
  c = crc32c_update(c, buf.data(), 123);
  c = crc32c_update(c, buf.data() + 123, 877);
  REQUIRE(~c == crc32c(buf.data(), buf.size()));
}

TEST_CASE("State hash fold matches a straightforward reference", "[hash]") {
  double ekf[18], cmd[4];
  for (int i = 0; i < 18; ++i) ekf[i] = 0.1 * i - 0.7;
  for (int i = 0; i < 4; ++i) cmd[i] = -0.25 * i;
  cmd[0] = -0.0;  // sign of zero matters
  StateHash h;
  h.init(123, 4);
  h.fold_tick(0, ekf, cmd);
  h.fold_tick(1, ekf, cmd);

  // Reference: byte-free, explicit loop over a flat word list.
  std::vector<std::uint64_t> words = {123, 4};
  for (std::uint64_t t = 0; t < 2; ++t) {
    words.push_back(t);
    for (double v : ekf) words.push_back(std::bit_cast<std::uint64_t>(v));
    for (double v : cmd) words.push_back(std::bit_cast<std::uint64_t>(v));
  }
  std::uint64_t r = 0xcbf29ce484222325ull;
  for (auto w : words) {
    r ^= w;
    r *= 0x100000001b3ull;
  }
  REQUIRE(h.h == r);

  StateHash h2;
  h2.init(123, 4);
  cmd[0] = +0.0;
  h2.fold_tick(0, ekf, cmd);
  StateHash h3;
  h3.init(123, 4);
  cmd[0] = -0.0;
  h3.fold_tick(0, ekf, cmd);
  REQUIRE(h2.h != h3.h);
}
