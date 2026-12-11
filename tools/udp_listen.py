#!/usr/bin/env python3
"""Receive aero_rt UDP telemetry (one 704-byte TickFrame per datagram).

Validates each datagram's CRC32C, prints the receive rate and a drop estimate from tick
gaps once per second, and can write the frames to a log body.

  udp_listen.py [--port 9000] [--seconds N] [--out frames.bin]
"""
import argparse
import os
import socket
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aero_log  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = forever)")
    ap.add_argument("--out", help="append raw frames to this file")
    a = ap.parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
    s.bind((a.host, a.port))
    s.settimeout(0.2)
    out = open(a.out, "ab") if a.out else None
    t_start = t_last = time.monotonic()
    n = bad = missing = 0
    n_last = 0
    prev_tick = None
    while True:
        now = time.monotonic()
        if a.seconds and now - t_start > a.seconds:
            break
        if now - t_last >= 1.0:
            print(f"{(n - n_last) / (now - t_last):8.1f} frames/s  total {n}  bad {bad}  missing ticks {missing}")
            t_last, n_last = now, n
        try:
            d = s.recv(2048)
        except socket.timeout:
            continue
        n += 1
        if len(d) != aero_log.FRAME_SIZE or aero_log.crc32c(d[12:]) != struct.unpack_from("<I", d, 8)[0]:
            bad += 1
            continue
        tick = struct.unpack_from("<I", d, 4)[0]
        if prev_tick is not None and tick > prev_tick + 1:
            missing += tick - prev_tick - 1
        prev_tick = tick
        if out:
            out.write(d)
    print(f"done: {n} datagrams, {bad} bad, {missing} missing ticks")
    if out:
        out.close()
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
