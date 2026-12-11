# aero-rt

A deterministic, allocation-free C++20 fixed-wing flight simulator with a 1 kHz control loop, lock-free telemetry, bit-exact replay, and a Monte Carlo tail-risk engine. Design decisions and measured thresholds are logged in [DECISIONS.md](DECISIONS.md).

**Status:** Phase 1 (math, 6-DOF plant, trim) complete. Later phases are in progress.

## Build and test

Requires CMake >= 3.20 and GCC >= 11 or Clang >= 14. Catch2 v3 is used if installed, otherwise fetched.

```sh
make test                  # release preset, quick tests
make asan                  # AddressSanitizer + UBSan
make native                # -march=native (lane-equivalence must still hold)
```

The aircraft is Cessna-172-class (approximate stability derivatives), not a validated C172 model.
