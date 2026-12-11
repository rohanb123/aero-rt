// Log reader and verifier (setup/offline only; allocates freely).
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "aero/core/crc32c.hpp"
#include "aero/core/hash.hpp"
#include "aero/io/frame.hpp"

namespace aero {

// Raw bytes of a log plus the parsed layout. Frames are read by copy (the file buffer is
// not 64-byte aligned).
struct LogData {
  std::vector<unsigned char> bytes;
  FileHeader header{};
  std::size_t n_frames = 0;        // complete frames present
  std::size_t partial_bytes = 0;   // bytes of a trailing incomplete frame
  bool has_footer = false;
  FileFooter footer{};

  static constexpr std::size_t kHeaderSize = sizeof(FileHeader);
  static constexpr std::size_t kFooterSize = sizeof(FileFooter);

  std::size_t frame_offset(std::size_t i) const noexcept { return kHeaderSize + i * kFrameSize; }
  TickFrame frame(std::size_t i) const noexcept {
    TickFrame f;
    std::memcpy(&f, bytes.data() + frame_offset(i), kFrameSize);
    return f;
  }
  std::size_t footer_offset() const noexcept { return frame_offset(n_frames); }
};

// Splits `bytes` into header, frames and optional footer. Does not validate CRCs.
inline LogData parse_log(std::vector<unsigned char> bytes) {
  LogData d;
  d.bytes = std::move(bytes);
  const std::size_t size = d.bytes.size();
  if (size >= LogData::kHeaderSize) std::memcpy(&d.header, d.bytes.data(), LogData::kHeaderSize);
  if (size < LogData::kHeaderSize) return d;
  const std::size_t body = size - LogData::kHeaderSize;
  // A footer is present when the tail is exactly frames + 128 bytes and starts with its magic.
  if (body >= LogData::kFooterSize && (body - LogData::kFooterSize) % kFrameSize == 0 &&
      std::memcmp(d.bytes.data() + size - LogData::kFooterSize, kFooterMagic, 8) == 0) {
    d.has_footer = true;
    d.n_frames = (body - LogData::kFooterSize) / kFrameSize;
    std::memcpy(&d.footer, d.bytes.data() + size - LogData::kFooterSize, LogData::kFooterSize);
  } else {
    d.n_frames = body / kFrameSize;
    d.partial_bytes = body % kFrameSize;
  }
  return d;
}

inline LogData read_log(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open log: " + path);
  std::vector<unsigned char> b((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return parse_log(std::move(b));
}

// Header problems that make the file unreadable; empty string if the header is usable.
inline std::string check_header(const LogData& d) {
  if (d.bytes.size() < LogData::kHeaderSize) return "file shorter than the 128-byte header";
  const FileHeader& h = d.header;
  if (std::memcmp(h.magic, kHeaderMagic, 8) != 0) return "bad header magic (not an AEROLOG1 file)";
  if (header_crc(h) != h.header_crc32c) return "header CRC32C mismatch";
  if (h.endian_marker != kEndianMarker) return "bad endian marker";
  if (h.version != kLogVersion) return "unsupported version " + std::to_string(h.version);
  if (h.frame_size != kFrameSize) return "unsupported frame_size " + std::to_string(h.frame_size);
  return {};
}

struct VerifyReport {
  bool ok = true;
  std::string first_error;
  long first_error_frame = -1;   // -1: header/footer/file level
  long first_error_offset = -1;  // byte offset in the file
  std::size_t frames = 0;
  std::size_t bad_tag = 0, bad_crc = 0, bad_hash = 0;
  std::size_t gaps = 0;
  std::uint64_t missing_ticks = 0;
  std::size_t hash_resyncs = 0;
  bool truncated = false;
  std::vector<std::string> notes;

  void fail(const std::string& msg, long frame, long offset) {
    if (ok) {
      first_error = msg;
      first_error_frame = frame;
      first_error_offset = offset;
    }
    ok = false;
  }
};

inline VerifyReport verify_log(const LogData& d) {
  VerifyReport r;
  if (std::string e = check_header(d); !e.empty()) {
    r.fail(e, -1, 0);
    return r;
  }
  r.frames = d.n_frames;
  StateHash chain;
  chain.init(d.header.scenario_seed, d.header.scenario_id);
  bool chain_valid = true;  // false after a gap until resynchronized
  long prev_tick = -1;
  for (std::size_t i = 0; i < d.n_frames; ++i) {
    const TickFrame f = d.frame(i);
    const long off = static_cast<long>(d.frame_offset(i));
    const long fi = static_cast<long>(i);
    if (f.tag != kFrameTag) {
      ++r.bad_tag;
      r.fail("bad frame tag", fi, off);
    }
    if (frame_crc(f) != f.crc32c) {
      ++r.bad_crc;
      r.fail("frame CRC32C mismatch", fi, off + 8);
    }
    const long expect = prev_tick + 1;
    if (static_cast<long>(f.tick) != expect) {
      if (static_cast<long>(f.tick) > expect) {
        ++r.gaps;
        r.missing_ticks += static_cast<std::uint64_t>(static_cast<long>(f.tick) - expect);
        r.notes.push_back("gap of " + std::to_string(static_cast<long>(f.tick) - expect) + " ticks before frame " +
                          std::to_string(i) + " (tick " + std::to_string(f.tick) + ")");
        const bool dropped_ok = d.has_footer && d.footer.frames_dropped > 0;
        if (!dropped_ok) r.fail("tick gap (expected tick " + std::to_string(expect) + ", got " +
                                    std::to_string(f.tick) + ") with no dropped frames recorded",
                                fi, off + 4);
        chain_valid = false;
      } else {
        r.fail("tick went backwards (expected " + std::to_string(expect) + ", got " + std::to_string(f.tick) + ")", fi,
               off + 4);
        chain_valid = false;
      }
    }
    if (chain_valid) {
      StateHash h = chain;
      h.fold_tick(f.tick, f.ekf, f.cmd);
      if (h.h != f.state_hash) {
        ++r.bad_hash;
        r.fail("state hash chain mismatch", fi, off + 16);
      }
    } else {
      ++r.hash_resyncs;  // cannot recompute across a gap: continue from the logged value
    }
    // Continue from the logged value so one bad frame is reported once.
    chain.h = f.state_hash;
    chain_valid = true;
    prev_tick = static_cast<long>(f.tick);
  }

  if (!d.has_footer) {
    r.truncated = true;
    r.fail(d.partial_bytes ? "truncated: " + std::to_string(d.partial_bytes) + " bytes of an incomplete frame and no footer"
                           : "truncated: no footer",
           -1, static_cast<long>(d.footer_offset()));
    return r;
  }
  const FileFooter& ft = d.footer;
  const long foff = static_cast<long>(d.footer_offset());
  if (footer_crc(ft) != ft.footer_crc32c) r.fail("footer CRC32C mismatch", -1, foff + 124);
  if (ft.frames_written != d.n_frames)
    r.fail("footer frames_written " + std::to_string(ft.frames_written) + " != frames present " +
               std::to_string(d.n_frames),
           -1, foff + 8);
  if (d.n_frames > 0) {
    if (ft.first_tick != d.frame(0).tick) r.fail("footer first_tick mismatch", -1, foff + 24);
    const TickFrame last = d.frame(d.n_frames - 1);
    if (ft.last_tick != last.tick) r.fail("footer last_tick mismatch", -1, foff + 28);
    if (ft.frames_dropped == 0 && ft.final_state_hash != last.state_hash)
      r.fail("footer final_state_hash does not match the last frame", -1, foff + 32);
  }
  const std::uint32_t file_crc = crc32c(d.bytes.data(), d.footer_offset());
  if (file_crc != ft.file_crc32c) r.fail("file CRC32C mismatch", -1, foff + 40);
  if (ft.frames_dropped > 0) r.notes.push_back(std::to_string(ft.frames_dropped) + " frames dropped by the ring");
  return r;
}

}  // namespace aero
