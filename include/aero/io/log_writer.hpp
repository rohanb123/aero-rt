// Writer thread: drains the telemetry ring in batches, stamps each frame's CRC32C, appends
// to the log file (keeping a running CRC of every byte written), optionally forwards each
// frame over UDP, and writes the footer on finish(). The hot thread never blocks on it.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "aero/core/crc32c.hpp"
#include "aero/core/platform.hpp"
#include "aero/io/frame.hpp"
#include "aero/io/udp_sink.hpp"

namespace aero {

struct LogWriterStats {
  std::uint64_t frames_written = 0;  // to the file (or consumed, when there is no file)
  std::uint64_t udp_sent = 0, udp_dropped = 0;
  std::uint64_t high_water = 0;
  bool io_error = false;
};

template <class Ring>
class LogWriter {
 public:
  static constexpr std::size_t kBatch = 256;

  // `path` empty: consume without writing a file (UDP only). `udp` may be null.
  LogWriter(Ring& ring, const std::string& path, const FileHeader& header, UdpSink* udp, int cpu = -1)
      : ring_(ring), udp_(udp), buf_(kBatch), iobuf_(1 << 20) {
    if (!path.empty()) {
      file_ = std::fopen(path.c_str(), "wb");
      if (!file_) throw std::runtime_error("cannot open log for writing: " + path);
      std::setvbuf(file_, iobuf_.data(), _IOFBF, iobuf_.size());
      write_bytes(&header, sizeof header);
    }
    thread_ = std::thread([this, cpu] {
      if (cpu >= 0) platform::pin_current_thread(cpu);
      run();
    });
  }
  LogWriter(const LogWriter&) = delete;
  LogWriter& operator=(const LogWriter&) = delete;
  ~LogWriter() {
    if (thread_.joinable()) finish(0, 0);
  }

  // Call after the producer has stopped. Drains the ring, writes the footer, joins.
  LogWriterStats finish(std::uint64_t frames_dropped, std::uint64_t final_state_hash) {
    stop_.store(true, std::memory_order_release);
    thread_.join();
    if (file_) {
      FileFooter ft;
      std::memset(&ft, 0, sizeof ft);
      std::memcpy(ft.magic, kFooterMagic, 8);
      ft.frames_written = stats_.frames_written;
      ft.frames_dropped = frames_dropped;
      ft.first_tick = first_tick_;
      ft.last_tick = last_tick_;
      ft.final_state_hash = final_state_hash;
      ft.file_crc32c = ~file_crc_;
      ft.footer_crc32c = footer_crc(ft);
      if (std::fwrite(&ft, sizeof ft, 1, file_) != 1) stats_.io_error = true;
      if (std::fclose(file_) != 0) stats_.io_error = true;
      file_ = nullptr;
    }
    if (udp_) {
      stats_.udp_sent = udp_->sent();
      stats_.udp_dropped = udp_->dropped();
    }
    stats_.high_water = ring_.high_water_mark();
    return stats_;
  }

 private:
  void run() {
    for (;;) {
      const std::size_t n = ring_.pop_batch(buf_.data(), kBatch);
      if (n == 0) {
        // acquire: pairs with finish(); the producer is done, so one last drain suffices
        if (stop_.load(std::memory_order_acquire)) {
          while (const std::size_t m = ring_.pop_batch(buf_.data(), kBatch)) consume(m);
          return;
        }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        continue;
      }
      consume(n);
    }
  }

  void consume(std::size_t n) {
    for (std::size_t i = 0; i < n; ++i) {
      TickFrame& f = buf_[i];
      f.crc32c = frame_crc(f);
      if (stats_.frames_written == 0) first_tick_ = f.tick;
      last_tick_ = f.tick;
      ++stats_.frames_written;
      if (udp_) udp_->send(&f, sizeof f);
    }
    if (file_) write_bytes(buf_.data(), n * sizeof(TickFrame));
  }

  void write_bytes(const void* p, std::size_t n) {
    file_crc_ = crc32c_update(file_crc_, p, n);
    if (std::fwrite(p, 1, n, file_) != n) stats_.io_error = true;
  }

  Ring& ring_;
  UdpSink* udp_;
  std::FILE* file_ = nullptr;
  std::vector<TickFrame> buf_;
  std::vector<char> iobuf_;
  std::uint32_t file_crc_ = 0xFFFFFFFFu;
  std::uint32_t first_tick_ = 0, last_tick_ = 0;
  LogWriterStats stats_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace aero
