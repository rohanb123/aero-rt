#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>

#include <sys/utsname.h>

#include "aero/io/replay.hpp"
#include "sha256.hpp"

using namespace aero;

namespace {

std::string platform_tag() {
  utsname u{};
  ::uname(&u);
  std::string os = u.sysname;
  for (auto& c : os) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return os + "-" + u.machine;
}

// SHA-256 over frame bytes only, excluding each frame's crc32c (header and footer excluded).
std::string frames_sha256(const LogData& d) {
  test::Sha256 h;
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    TickFrame f = d.frame(i);
    f.crc32c = 0;
    h.update(&f, sizeof f);
  }
  return h.hex();
}

}  // namespace

TEST_CASE("SHA-256 test vectors", "[golden]") {
  test::Sha256 a;
  a.update("abc", 3);
  REQUIRE(a.hex() == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  test::Sha256 e;
  REQUIRE(e.hex() == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

TEST_CASE("Golden log: verify, resim-full and the per-platform frame hash", "[golden]") {
  const std::string dir = AERO_SOURCE_DIR "/tests/golden/";
  const LogData d = read_log(dir + "golden_0p5s.alog");
  REQUIRE(verify_log(d).ok);
  REQUIRE(d.n_frames == 500);
  const ResimReport r = resim_full(d, Config{});
  INFO(r.message);
  const std::string hash_file = dir + "golden_0p5s." + platform_tag() + ".frames.sha256";
  if (!std::filesystem::exists(hash_file)) {
    WARN("no golden hash for this platform (" << platform_tag() << "); resim-full: " << (r.ok ? "OK" : r.message));
    return;
  }
  REQUIRE(r.ok);
  std::ifstream in(hash_file);
  std::string want;
  in >> want;
  REQUIRE(frames_sha256(d) == want);
}
