#include <catch2/catch_test_macros.hpp>
#include <cstring>
#include <random>

#include "aero/io/replay.hpp"
#include "log_fixture.hpp"

using namespace aero;
using namespace aero::test;

namespace {

// One 10 s lossless log shared by several tests.
const std::string& log10() {
  static const std::string path = [] {
    const std::string p = temp_path("ten.alog");
    SessionResult r;
    run_session(quiet_asap(42, 7, 10.0, p), r);
    return p;
  }();
  return path;
}

}  // namespace

TEST_CASE("Frame round trip: writer output read back by the reader matches the hot thread", "[log]") {
  const std::string p = temp_path("rt.alog");
  SessionResult r;
  REQUIRE(run_session(quiet_asap(3, 2, 1.0, p), r) == 0);
  const LogData d = read_log(p);
  REQUIRE(check_header(d).empty());
  REQUIRE(d.n_frames == 1000);
  REQUIRE(d.has_footer);
  REQUIRE(d.footer.final_state_hash == r.loop->final_state_hash);
  REQUIRE(d.frame(999).state_hash == r.loop->final_state_hash);
  REQUIRE(d.header.config_hash == r.config_hash);
  // Rebuild every frame independently and compare all bytes but the CRC.
  Config cfg;
  const SimSetup s = make_setup(cfg, 3, 2);
  SimCore<double> core;
  start_core(core, s);
  StateHash h;
  h.init(3, 2);
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    TickFrame want = build_frame(core, h, static_cast<long>(i));
    TickFrame got = d.frame(i);
    REQUIRE(got.crc32c == frame_crc(got));
    want.crc32c = got.crc32c;
    REQUIRE(std::memcmp(&want, &got, sizeof want) == 0);
  }
}

TEST_CASE("Byte-identical logs from repeated lossless runs, with and without UDP", "[log][determinism]") {
  const std::string a = temp_path("rep_a.alog"), b = temp_path("rep_b.alog"), c = temp_path("rep_c.alog");
  SessionResult ra, rb, rc;
  run_session(quiet_asap(5, 9, 10.0, a), ra);
  run_session(quiet_asap(5, 9, 10.0, b), rb);
  auto oc = quiet_asap(5, 9, 10.0, c);
  oc.udp_target = "127.0.0.1:9";  // discard port; the file must not change
  run_session(oc, rc);
  const auto A = slurp(a), B = slurp(b), C = slurp(c);
  REQUIRE(A.size() == 128 + 10000 * 704 + 128);
  REQUIRE(A == B);
  REQUIRE(A == C);
  REQUIRE(rc.writer.udp_sent + rc.writer.udp_dropped == 10000);
}

TEST_CASE("verify passes a clean log and locates single-byte corruption", "[log][verify]") {
  const LogData clean = read_log(log10());
  REQUIRE(verify_log(clean).ok);
  std::mt19937_64 g(17);
  for (int trial = 0; trial < 200; ++trial) {
    const std::size_t frame = g() % clean.n_frames;
    const std::size_t byte = g() % kFrameSize;
    std::vector<unsigned char> b = clean.bytes;
    b[clean.frame_offset(frame) + byte] ^= static_cast<unsigned char>(1u << (g() % 8));
    const VerifyReport r = verify_log(parse_log(std::move(b)));
    INFO("frame " << frame << " byte " << byte);
    REQUIRE_FALSE(r.ok);
    REQUIRE(r.first_error_frame == static_cast<long>(frame));
  }
}

TEST_CASE("verify reports truncation, bad magic/version/frame_size and tick gaps", "[log][verify]") {
  const LogData clean = read_log(log10());
  auto mutate = [&](auto f) {
    std::vector<unsigned char> b = clean.bytes;
    f(b);
    return verify_log(parse_log(std::move(b)));
  };
  // Missing footer.
  auto r = mutate([](auto& b) { b.resize(b.size() - 128); });
  REQUIRE_FALSE(r.ok);
  REQUIRE(r.truncated);
  // Cut mid-frame.
  r = mutate([](auto& b) { b.resize(128 + 704 * 50 + 300); });
  REQUIRE(r.truncated);
  REQUIRE(r.frames == 50);
  REQUIRE(r.first_error.find("incomplete frame") != std::string::npos);
  // Header problems; the CRC is fixed up so the specific check is what fails.
  auto header = [&](auto f) {
    return mutate([&](auto& b) {
      FileHeader h;
      std::memcpy(&h, b.data(), sizeof h);
      f(h);
      h.header_crc32c = header_crc(h);
      std::memcpy(b.data(), &h, sizeof h);
    });
  };
  r = header([](FileHeader& h) { h.magic[0] = 'X'; });
  REQUIRE(r.first_error.find("magic") != std::string::npos);
  r = header([](FileHeader& h) { h.version = 2; });
  REQUIRE(r.first_error.find("version") != std::string::npos);
  r = header([](FileHeader& h) { h.frame_size = 768; });
  REQUIRE(r.first_error.find("frame_size") != std::string::npos);
  // Remove frames 100..109: a gap with no drops recorded.
  r = mutate([](auto& b) {
    b.erase(b.begin() + 128 + 704 * 100, b.begin() + 128 + 704 * 110);
  });
  REQUIRE_FALSE(r.ok);
  REQUIRE(r.gaps == 1);
  REQUIRE(r.missing_ticks == 10);
  REQUIRE(r.first_error_frame == 100);
}

TEST_CASE("resim is bit-exact; a changed gain fails at the first affected tick", "[replay]") {
  const LogData d = read_log(log10());
  const ResimReport ok = resim(d, Config{});
  INFO(ok.message);
  REQUIRE(ok.ok);
  REQUIRE(ok.frames_checked == 10000);
  REQUIRE(ok.note.empty());
  Config changed;
  changed.set("ctrl_Kq", "0.36");
  const ResimReport bad = resim(d, changed);
  REQUIRE_FALSE(bad.ok);
  REQUIRE_FALSE(bad.note.empty());  // config hash warning
  REQUIRE(bad.field.rfind("cmd", 0) == 0);
  REQUIRE(bad.tick == 0);  // the inner loop runs at tick 0
}

TEST_CASE("resim-full reproduces every logged byte", "[replay]") {
  const ResimReport r = resim_full(read_log(log10()), Config{});
  INFO(r.message);
  REQUIRE(r.ok);
  REQUIRE(r.frames_checked == 10000);
}

TEST_CASE("Replay refuses logs with gaps", "[replay]") {
  const LogData clean = read_log(log10());
  std::vector<unsigned char> b = clean.bytes;
  b.erase(b.begin() + 128 + 704 * 10, b.begin() + 128 + 704 * 11);
  const ResimReport r = resim(parse_log(std::move(b)), Config{});
  REQUIRE_FALSE(r.ok);
  REQUIRE(r.message.find("contiguous") != std::string::npos);
}

TEST_CASE("ab: baseline vs itself is zero; an f_a variant differs", "[replay]") {
  const LogData d = read_log(log10());
  const AbReport same = ab_compare(d, Config{}, Config{});
  REQUIRE(same.ok);
  REQUIRE(same.est_max_diff == 0.0);
  for (double c : same.cmd_max_diff) REQUIRE(c == 0.0);
  Config var;
  var.set("ekf_f_a", "3.0");
  const AbReport diff = ab_compare(d, Config{}, var);
  REQUIRE(diff.est_max_diff > 0.0);
  bool nis_differs = false;
  for (int s = 0; s < kNumSensors; ++s) nis_differs |= same.base.nis_sum[s] != diff.var.nis_sum[s];
  REQUIRE(nis_differs);
  REQUIRE(ab_text(diff).find("open-loop") != std::string::npos);
}

TEST_CASE("csv export selects fields and decimates", "[replay]") {
  std::string err;
  const auto f = select_fields("tick,ekf,cmd[3]", err);
  REQUIRE(err.empty());
  REQUIRE(f.size() == 1 + 18 + 1);
  select_fields("nope", err);
  REQUIRE_FALSE(err.empty());
}
