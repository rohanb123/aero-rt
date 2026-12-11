#include <catch2/catch_test_macros.hpp>
#include <atomic>
#include <cstring>
#include <thread>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "aero/io/frame.hpp"
#include "log_fixture.hpp"

using namespace aero;

TEST_CASE("UDP loopback: every datagram has a valid CRC and nothing goes unaccounted", "[udp][slow]") {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  REQUIRE(fd >= 0);
  int rcvbuf = 8 << 20;
  ::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
  timeval tv{0, 100000};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = 0;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  REQUIRE(::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0);
  socklen_t len = sizeof a;
  ::getsockname(fd, reinterpret_cast<sockaddr*>(&a), &len);
  const int port = ntohs(a.sin_port);

  std::atomic<bool> stop{false};
  std::uint64_t received = 0, bad = 0;
  std::thread rx([&] {
    alignas(64) TickFrame f;
    while (!stop.load()) {
      const ssize_t n = ::recv(fd, &f, sizeof f, 0);
      if (n < 0) continue;
      if (n != static_cast<ssize_t>(sizeof f) || f.tag != kFrameTag || frame_crc(f) != f.crc32c) ++bad;
      ++received;
    }
  });

  auto o = test::quiet_asap(8, 1, 10.0, "");
  o.realtime = true;  // 1 kHz, as in a real run
  o.lossless = false;
  o.udp_target = "127.0.0.1:" + std::to_string(port);
  SessionResult r;
  run_session(o, r);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  stop.store(true);
  rx.join();
  ::close(fd);
  INFO("received " << received << " udp_dropped " << r.writer.udp_dropped << " ring_dropped " << r.ring_dropped);
  REQUIRE(bad == 0);
  REQUIRE(received + r.writer.udp_dropped + r.ring_dropped == 10000);
}
