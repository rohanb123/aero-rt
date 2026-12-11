# aero-rt

A deterministic, allocation-free C++20 fixed-wing flight simulator with a 1 kHz control loop, lock-free telemetry, bit-exact replay, and a Monte Carlo tail-risk engine. Design decisions and measured thresholds are logged in [DECISIONS.md](DECISIONS.md).

**Status:** Phases 1-2 complete: math, 6-DOF plant and trim; Dryden turbulence, shear and gusts; sensors with faults; a 17-state error-state EKF; a cascaded PID autopilot; and a lane-generic tick that runs bit-identically for 1, 4 or 8 scenarios per SIMD pack. The real-time runner, telemetry log and Monte Carlo engine are in progress.

## Build and test

Requires CMake >= 3.20 and GCC >= 11 or Clang >= 14. Catch2 v3 is used if installed, otherwise fetched.

```sh
make test                  # release preset, quick tests
make asan                  # AddressSanitizer + UBSan
make native                # -march=native (lane-equivalence must still hold)
make test-all              # include slow statistical tests (~1.5 min)
```

## Run one closed-loop scenario

```sh
./build/release/aero_rt --no-log --pace asap --seed 7 --scenario-id 3 --cohort gps_fault
```

This prints tracking and estimator error, NEES and failure flags for one 60 s scenario.

The aircraft is Cessna-172-class (approximate stability derivatives), not a validated C172 model.
