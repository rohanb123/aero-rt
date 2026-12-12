# aero-rt

A deterministic C++20 fixed-wing flight simulator with a 1 kHz allocation-free control loop, a lock-free telemetry ring, a CRC-checked binary log with bit-exact replay, and a lane-batched Monte Carlo engine that measures tail risk across thousands of randomized scenarios.

One templated tick (`SimCore<S>`) drives both modes: with `S = double` it runs paced in real time and streams 704-byte frames through a single-producer, single-consumer ring to a writer thread; with `S = Pack<W>` it runs `W` scenarios in lock-step (structure of arrays) on a thread pool. The physics is a 6-DOF Cessna-172-class plant with Dryden turbulence, faulty sensors, a 17-state error-state EKF with chi-square gating, and a cascaded PID autopilot that sees only estimates.

Every number in this README is generated from saved JSON by `tools/make_summary.py`. Design decisions and measured thresholds are in [DECISIONS.md](DECISIONS.md); the architecture in [docs/DESIGN.md](docs/DESIGN.md); the model and its simplifications in [docs/MODEL.md](docs/MODEL.md); the log format in [docs/WIRE_FORMAT.md](docs/WIRE_FORMAT.md).

## Architecture

```
   config + (seed, scenario id)
               |
               v
   SimCore<S>: wind -> plant -> sensors(+faults) -> EKF -> controller -> actuators -> RK4 -> metrics
               |                                                         |
     S = double, 1 kHz paced                                  S = Pack<W>, thread pool
               |                                                         |
   TickFrame -> SPSC ring -> writer thread -> .alog (+ UDP)    ScenarioResult slots -> stats
               |                                                         |
   aero_replay verify | resim | resim-full | ab | csv          mc_summary.json / .md
```

## Build, test, run

Requires CMake >= 3.20 and GCC >= 11 or Clang >= 14 on Linux (x86-64 or aarch64). Catch2 v3 is used if installed, otherwise fetched. Python 3 is needed for the log reader test; matplotlib and numpy only for figures.

```sh
make test         # release preset, quick tests
make test-all     # plus slow statistical tests
make asan         # AddressSanitizer + UBSan
make tsan         # ThreadSanitizer
make native       # -march=native (lane equivalence must still hold)
make verify       # the acceptance checklist (builds, tests, sanitizers, replay, golden log)
make mc           # 10,000 scenarios x 60 s statistics run + gate ablation -> mc_out/, mc_ablation/
make bench        # aero_bench rt/ring/mc/math -> bench/results/<host>_<date>_<hash>/
make figures      # docs/figures/*.png from the saved results
```

Real-time loop and replay:

```sh
./build/release/aero_rt --duration-s 60 --log run.alog --json run.json     # 1 kHz, prints latency percentiles
./build/release/aero_rt --pin-cpu 3 --fifo 80 --spin-us 50 --log run.alog  # pinned, SCHED_FIFO if permitted
./build/release/aero_replay verify run.alog       # CRCs, tick continuity, hash chain, footer
./build/release/aero_replay resim run.alog        # estimator + controller from logged sensors, bit-exact
./build/release/aero_replay resim-full run.alog   # the whole closed loop from (seed, config), bit-exact
./build/release/aero_replay ab run.alog --variant ekf_f_a=3   # A/B an estimator change on the same sensor stream
python3 tools/aero_log.py verify run.alog          # independent Python reader
```

Monte Carlo:

```sh
./build/release/aero_mc --scenarios 10000 --horizon-s 60 --out mc_out             # L6 lanes, all threads
./build/release/aero_mc --scenarios 10000 --ablate-gate --out mc_ablation          # gate off / on / on + recovery
./build/release/aero_mc --scenarios 2000 --level 0 --threads 1 --out naive         # the naive baseline
```

## Results

<!-- BEGIN:machine -->
<!-- END:machine -->

All latency numbers come from a virtualized, shared 4-vCPU host without a `performance` governor. They show what the loop does on such a machine and are not comparable to bare-metal or isolated-core numbers.

### Real-time loop

![latency](docs/figures/fig1_latency_ccdf.png)

<!-- BEGIN:bench-rt -->
<!-- END:bench-rt -->

![trace](docs/figures/fig2_latency_trace.png)

### Lock-free ring

![ring](docs/figures/fig3_ring_throughput.png)

<!-- BEGIN:bench-ring -->
<!-- END:bench-ring -->

### Monte Carlo ladder

Each level adds one change, so the speedup can be attributed (L0 naive heap + mutex queue, L1 fixed-size matrices, L2 atomic work distribution, L3 structured covariance propagation, L4-L6 SoA lanes of width 1, 4, 8; see [docs/DESIGN.md](docs/DESIGN.md#7-monte-carlo-engine-batch_enginehpp-naive_engine)).

![ladder](docs/figures/fig4_mc_ladder.png)

<!-- BEGIN:bench-mc -->
<!-- END:bench-mc -->

![scaling](docs/figures/fig5_thread_scaling.png)

Why the SIMD lanes add little here: the per-stage breakdown below shows the estimator gaining from width 4, but transcendental functions run per lane through scalar libm (required for bit equality with the scalar engine), the scalar build already auto-vectorizes the covariance loops across columns, and at `W = 8` the EKF working set no longer fits in L1.

<!-- BEGIN:bench-math -->
<!-- END:bench-math -->

<!-- BEGIN:bench-perf -->
<!-- END:bench-perf -->

### Tail risk and estimator consistency (10,000 scenarios x 60 s)

![tail](docs/figures/fig6_tail_max_abs_e_h.png)

<!-- BEGIN:mc-stats -->
<!-- END:mc-stats -->

![nees](docs/figures/fig7_nees.png)

### Gate ablation

![ablation](docs/figures/fig8_gate_ablation.png)

<!-- BEGIN:mc-ablation -->
<!-- END:mc-ablation -->

### Example run

![trajectory](docs/figures/fig9_trajectory.png)

## What is checked

- Byte-identical logs from repeated runs; `resim` and `resim-full` bit-exact on every cohort; a golden log whose frame hash matches on linux-x86_64 (GCC 13, Clang 18, `-march=native`) and linux-aarch64 (GCC 11).
- Zero heap allocations in the hot loop, enforced by an `operator new` hook test with a negative control; `aero_rt` exits with code 3 if the loop allocates.
- The ring under ThreadSanitizer and AddressSanitizer stress tests, and a deliberately broken ring that TSan must flag.
- Monte Carlo results bit-identical across lane widths 1, 4, 8, thread counts, group order, and `-march=native`; the naive L0 baseline bit-identical to L2.
- Jacobians against finite differences, EKF consistency (NEES/NIS) bands, gating negative controls, controller step-response acceptance on 20 seeds, RK4/Euler convergence orders, statistics against brute-force enumeration.

## Limitations

- Cessna-172-class approximate derivatives, `Ixz = 0`, crude stall model, constant Dryden parameters, body-axis gusts without gust rates, white GPS noise, no air-density model in the estimator, scalar compass instead of a magnetometer. Not validated against a real aircraft.
- Failure rates are conditional on the scenario mix in `config/scenarios.cfg` (a design choice), not probabilities of failure of a real aircraft. Ticks within a scenario are correlated; scenarios are the independent unit, and p99.9 intervals are given only where n is large enough.
- The EKF is mildly overconfident (mean NEES about 11.3 vs 9). A compass bias beyond the gate causes a sensor lockout and heading drift; lockout recovery exists but is off by default and evaluated as an ablation arm. GPS latency is not compensated.
- Bit equality is promised across lane widths, thread counts and `-march=native` with the same compiler and libm, not across compilers, CPU architectures, or glibc versions (libm `sin`/`cos`/`log` may differ). The golden hash is stored per platform.
- Timing pitfalls: timestamps never enter simulation state; `-ffp-contract=off` is required (Clang contracts by default); `sched_to_cmd` is reported to avoid coordinated omission; the ring is finite, so a stalled disk drops frames (`claim_fail`, 0 in the reported runs unless the table says otherwise); denormals can slow the loop (`--ftz` exists, off by default); allocations can hide in `std::function`, `std::string`, `std::vector` growth and `iostream`, and the hook misses direct `malloc` (also checked with `mallinfo2`); memory is prefaulted and locked before the loop.
- Benchmarks ran on a virtualized container host: no `perf` access, no governor control, noisy neighbors. macOS has no `SCHED_FIFO`, `clock_nanosleep` or `perf`; timing from macOS is for development only.

## Deviations

See [DECISIONS.md](DECISIONS.md) for every threshold change and platform limit. In short: benchmark sizes were reduced to fit the machine (ladder 200 scenarios x 20 s instead of 2000 x 60 s; real-time configurations 30 s instead of 120 s; ring 3 s per repetition instead of 10 s); `perf stat` counters were unavailable; two controller acceptance bands were relaxed with measured values.

## My design notes

> _Reserved for Rohan to write in his own words._

## Repository layout

`include/aero/{core,sim,io,rt,mc,baseline}` header-only library, `src/` executables and the hot-loop translation unit, `tests/` Catch2 tests and the golden log, `config/` aircraft, controller, estimator and scenario parameters, `tools/` Python reader, plots and summary generator, `scripts/` benchmark helpers, `bench/results/` saved benchmark JSON.
