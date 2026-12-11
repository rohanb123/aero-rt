// Best-effort UDP sink used by the writer thread: one datagram per frame on a
// non-blocking socket. Never used on the hot thread.
#pragma once

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <string>

#if defined(__unix__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#define AERO_HAVE_UDP 1
#else
#define AERO_HAVE_UDP 0
#endif

namespace aero {

class UdpSink {
 public:
  UdpSink() = default;
  UdpSink(const UdpSink&) = delete;
  UdpSink& operator=(const UdpSink&) = delete;
  ~UdpSink() { close(); }

  // `target` is "a.b.c.d:port". Returns false (with `err`) on a bad address or socket error.
  bool open(const std::string& target, std::string& err) {
#if AERO_HAVE_UDP
    const auto colon = target.rfind(':');
    if (colon == std::string::npos) {
      err = "expected HOST:PORT, got '" + target + "'";
      return false;
    }
    const std::string host = target.substr(0, colon);
    const long port = std::strtol(target.c_str() + colon + 1, nullptr, 10);
    if (port <= 0 || port > 65535) {
      err = "bad port in '" + target + "'";
      return false;
    }
    addr_ = sockaddr_in{};
    addr_.sin_family = AF_INET;
    addr_.sin_port = htons(static_cast<std::uint16_t>(port));
    if (inet_pton(AF_INET, host.c_str(), &addr_.sin_addr) != 1) {
      err = "bad IPv4 address '" + host + "'";
      return false;
    }
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      err = "socket() failed";
      return false;
    }
    const int fl = ::fcntl(fd_, F_GETFL, 0);
    ::fcntl(fd_, F_SETFL, fl | O_NONBLOCK);
    return true;
#else
    (void)target;
    err = "UDP is not supported on this platform";
    return false;
#endif
  }

  bool is_open() const noexcept { return fd_ >= 0; }

  // Sends one datagram; on EAGAIN/ENOBUFS (or any other error) it is dropped and counted.
  void send(const void* data, std::size_t n) noexcept {
#if AERO_HAVE_UDP
    const ssize_t rc = ::sendto(fd_, data, n, 0, reinterpret_cast<const sockaddr*>(&addr_), sizeof addr_);
    if (rc == static_cast<ssize_t>(n)) {
      ++sent_;
    } else {
      ++dropped_;
      if (!(rc < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS))) ++errors_;
    }
#else
    (void)data;
    (void)n;
#endif
  }

  void close() noexcept {
#if AERO_HAVE_UDP
    if (fd_ >= 0) ::close(fd_);
#endif
    fd_ = -1;
  }

  std::uint64_t sent() const noexcept { return sent_; }
  std::uint64_t dropped() const noexcept { return dropped_; }
  std::uint64_t errors() const noexcept { return errors_; }

 private:
  int fd_ = -1;
#if AERO_HAVE_UDP
  sockaddr_in addr_{};
#endif
  std::uint64_t sent_ = 0, dropped_ = 0, errors_ = 0;
};

}  // namespace aero
