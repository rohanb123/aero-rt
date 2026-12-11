#!/usr/bin/env python3
"""Reference reader for aero-rt telemetry logs (AEROLOG1, version 1).

Layout (little-endian): FileHeader (128 B) | TickFrame * n (704 B) | FileFooter (128 B).
The tables below mirror include/aero/io/frame.hpp and docs/WIRE_FORMAT.md; the struct
format strings are generated from them.

Usage:
  aero_log.py verify LOG          CRCs, tick continuity, hash chain, footer
  aero_log.py final-hash LOG      recomputed final state hash (hex)
  aero_log.py header LOG          print the header fields
  aero_log.py csv LOG FIELD,...   CSV of selected fields (group names expand)
"""
import struct
import sys

# (name, struct code, count)
HEADER_FIELDS = [
    ("magic", "8s", 1), ("version", "I", 1), ("frame_size", "I", 1), ("tick_hz", "I", 1),
    ("endian_marker", "I", 1), ("scenario_seed", "Q", 1), ("scenario_id", "Q", 1),
    ("config_hash", "Q", 1), ("flags", "I", 1), ("n_ekf_states", "I", 1),
    ("expected_frames", "Q", 1), ("build_id", "32s", 1), ("reserved", "24s", 1),
    ("reserved_u32", "I", 1), ("header_crc32c", "I", 1),
]
FRAME_FIELDS = [
    ("tag", "I", 1), ("tick", "I", 1), ("crc32c", "I", 1), ("flags", "I", 1),
    ("state_hash", "Q", 1), ("fault_mask", "Q", 1),
    ("imu_accel", "d", 3), ("imu_gyro", "d", 3), ("gps_pos", "d", 3), ("gps_vel", "d", 3),
    ("baro_alt", "d", 1), ("airspeed", "d", 1), ("compass_yaw", "d", 1), ("reserved_d", "d", 1),
    ("ekf", "d", 18), ("P_diag", "d", 17), ("cmd", "d", 4), ("act", "d", 4),
    ("t_q", "d", 4), ("t_p", "d", 3), ("t_v_body", "d", 3), ("t_omega", "d", 3),
    ("nis", "d", 5), ("reserved", "56s", 1),
]
FOOTER_FIELDS = [
    ("magic", "8s", 1), ("frames_written", "Q", 1), ("frames_dropped", "Q", 1),
    ("first_tick", "I", 1), ("last_tick", "I", 1), ("final_state_hash", "Q", 1),
    ("file_crc32c", "I", 1), ("reserved", "80s", 1), ("footer_crc32c", "I", 1),
]

HEADER_SIZE, FRAME_SIZE, FOOTER_SIZE = 128, 704, 128
FRAME_TAG = 0x52464B54
FNV_OFFSET, FNV_PRIME, MASK64 = 0xCBF29CE484222325, 0x100000001B3, (1 << 64) - 1


def _fmt(fields):
    return "<" + "".join(code if n == 1 else f"{n}{code}" for _, code, n in fields)


HEADER_FMT, FRAME_FMT, FOOTER_FMT = _fmt(HEADER_FIELDS), _fmt(FRAME_FIELDS), _fmt(FOOTER_FIELDS)
assert struct.calcsize(HEADER_FMT) == HEADER_SIZE
assert struct.calcsize(FRAME_FMT) == FRAME_SIZE
assert struct.calcsize(FOOTER_FMT) == FOOTER_SIZE


def _unpack(fields, fmt, buf, offset=0):
    vals = struct.unpack_from(fmt, buf, offset)
    out, i = {}, 0
    for name, _, n in fields:
        out[name] = vals[i] if n == 1 else list(vals[i:i + n])
        i += n
    return out


# ---- CRC32C (Castagnoli, reflected 0x82F63B78) --------------------------------------------
def _crc_table():
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0x82F63B78 if c & 1 else c >> 1
        t.append(c)
    return t


_CRC = _crc_table()


def crc32c(data, crc=0):
    c = crc ^ 0xFFFFFFFF
    t = _CRC
    for b in data:
        c = t[(c ^ b) & 0xFF] ^ (c >> 8)
    return c ^ 0xFFFFFFFF


assert crc32c(b"123456789") == 0xE3069283


# ---- reading ---------------------------------------------------------------------------
def read_header(buf):
    h = _unpack(HEADER_FIELDS, HEADER_FMT, buf)
    h["crc_ok"] = crc32c(memoryview(buf)[:124]) == h["header_crc32c"]
    return h


def layout(buf):
    """(n_frames, footer dict or None, partial bytes)."""
    body = len(buf) - HEADER_SIZE
    if body >= FOOTER_SIZE and (body - FOOTER_SIZE) % FRAME_SIZE == 0 and \
            bytes(buf[-FOOTER_SIZE:-FOOTER_SIZE + 8]) == b"AEROEND1":
        return (body - FOOTER_SIZE) // FRAME_SIZE, _unpack(FOOTER_FIELDS, FOOTER_FMT, buf, len(buf) - FOOTER_SIZE), 0
    return body // FRAME_SIZE, None, body % FRAME_SIZE


def iter_frames(buf):
    n, _, _ = layout(buf)
    for i in range(n):
        yield _unpack(FRAME_FIELDS, FRAME_FMT, buf, HEADER_SIZE + i * FRAME_SIZE)


def fold(h, w):
    return ((h ^ w) * FNV_PRIME) & MASK64


def fold_tick(h, tick, ekf, cmd):
    h = fold(h, tick)
    for v in list(ekf) + list(cmd):
        h = fold(h, struct.unpack("<Q", struct.pack("<d", v))[0])
    return h


def verify(buf):
    """Returns (ok, list of messages, recomputed final hash)."""
    msgs = []
    if len(buf) < HEADER_SIZE:
        return False, ["file shorter than the header"], None
    h = read_header(buf)
    if h["magic"] != b"AEROLOG1":
        return False, ["bad header magic"], None
    if not h["crc_ok"]:
        return False, ["header CRC32C mismatch"], None
    if h["version"] != 1 or h["frame_size"] != FRAME_SIZE:
        return False, ["unsupported version or frame_size"], None
    n, footer, partial = layout(buf)
    mv = memoryview(buf)
    chain = fold(fold(FNV_OFFSET, h["scenario_seed"]), h["scenario_id"])
    prev, ok = -1, True
    for i, f in enumerate(iter_frames(buf)):
        off = HEADER_SIZE + i * FRAME_SIZE
        if f["tag"] != FRAME_TAG:
            ok = False
            msgs.append(f"frame {i}: bad tag")
        if crc32c(mv[off + 12:off + FRAME_SIZE]) != f["crc32c"]:
            ok = False
            msgs.append(f"frame {i}: CRC32C mismatch")
        if f["tick"] != prev + 1:
            msgs.append(f"frame {i}: tick gap ({prev} -> {f['tick']})")
            if not (footer and footer["frames_dropped"] > 0):
                ok = False
            chain = f["state_hash"]
        else:
            chain = fold_tick(chain, f["tick"], f["ekf"], f["cmd"])
            if chain != f["state_hash"]:
                ok = False
                msgs.append(f"frame {i}: state hash mismatch")
                chain = f["state_hash"]
        prev = f["tick"]
    if footer is None:
        return False, msgs + [f"truncated: no footer ({partial} trailing bytes)"], chain
    if crc32c(mv[len(buf) - FOOTER_SIZE:len(buf) - 4]) != footer["footer_crc32c"]:
        ok = False
        msgs.append("footer CRC32C mismatch")
    if footer["frames_written"] != n:
        ok = False
        msgs.append("footer frames_written mismatch")
    if crc32c(mv[:len(buf) - FOOTER_SIZE]) != footer["file_crc32c"]:
        ok = False
        msgs.append("file CRC32C mismatch")
    if footer["frames_dropped"] == 0 and footer["final_state_hash"] != chain:
        ok = False
        msgs.append("footer final_state_hash does not match the recomputed chain")
    return ok, msgs, chain


def to_numpy(buf, field):
    """Column of one field (numpy array if numpy is installed, else a list)."""
    col = [f[field] for f in iter_frames(buf)]
    try:
        import numpy as np
        return np.asarray(col)
    except ImportError:
        return col


def _load(path):
    with open(path, "rb") as fh:
        return fh.read()


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    cmd, buf = argv[1], _load(argv[2])
    if cmd == "verify":
        ok, msgs, _ = verify(buf)
        for m in msgs:
            print(m)
        print("verify: OK" if ok else "verify: FAIL")
        return 0 if ok else 1
    if cmd == "final-hash":
        ok, _, chain = verify(buf)
        print(f"{chain:016x}" if chain is not None else "none")
        return 0 if ok else 1
    if cmd == "header":
        for k, v in read_header(buf).items():
            print(f"{k} = {v}")
        return 0
    if cmd == "csv" and len(argv) > 3:
        names = argv[3].split(",")
        rows = []
        for f in iter_frames(buf):
            row = []
            for nm in names:
                v = f[nm]
                row.extend(v if isinstance(v, list) else [v])
            rows.append(row)
        print(",".join(names))
        for r in rows:
            print(",".join(repr(x) for x in r))
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
