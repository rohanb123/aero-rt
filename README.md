# aero-rt

A deterministic, allocation-free C++20 fixed-wing flight simulator with a 1 kHz control loop, lock-free telemetry, bit-exact replay, and a Monte Carlo tail-risk engine. Design decisions and measured thresholds are logged in [DECISIONS.md](DECISIONS.md).

**Status:** Phases 1-3 complete: the numerical core (6-DOF plant, Dryden turbulence, sensors with faults, 17-state error-state EKF, cascaded autopilot, lane-generic tick), and the real-time runner with a lock-free telemetry ring, binary log, UDP stream, zero-allocation gate and bit-exact replay. The Monte Carlo engine is in progress.

## Build and test

Requires CMake >= 3.20 and GCC >= 11 or Clang >= 14. Catch2 v3 is used if installed, otherwise fetched.

```sh
make test                  # release preset, quick tests
make asan                  # AddressSanitizer + UBSan
make native                # -march=native (lane-equivalence must still hold)
make test-all              # include slow statistical tests (~1.5 min)
```

## Real-time loop and replay

```sh
./build/release/aero_rt --duration-s 60 --log run.alog --json run.json   # 1 kHz, prints latency percentiles
./build/release/aero_rt --pace asap --cohort gps_fault --seed 7 --log f.alog
./build/release/aero_replay verify run.alog       # CRCs, tick continuity, hash chain, footer
./build/release/aero_replay resim run.alog        # estimator + controller from logged sensors, bit-exact
./build/release/aero_replay resim-full run.alog   # whole closed loop from seed/config, bit-exact
./build/release/aero_replay ab run.alog --variant ekf_f_a=3   # estimator/controller A/B on the same sensor stream
./build/release/aero_replay csv run.alog --fields tick,ekf,cmd --decimate 10
python3 tools/aero_log.py verify run.alog          # independent Python reader
```

The log format is specified in [docs/WIRE_FORMAT.md](docs/WIRE_FORMAT.md). `aero_rt --help` lists pacing, pinning, SCHED_FIFO, UDP and output options; it exits with code 3 if the hot loop allocates.

The aircraft is Cessna-172-class (approximate stability derivatives), not a validated C172 model.
