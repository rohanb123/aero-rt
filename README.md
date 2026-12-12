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
Measured on: Intel(R) Xeon(R) Processor @ 2.10GHz, 4 logical CPUs, Linux 6.18.44-fc-v1607 x86_64, compiler 13.3.0, flags `-O3 -DNDEBUG -ffp-contract=off -march=native`, governor unknown, virtualized: docker. Results directory: `bench/results/vm_20261212_d045bf9`.
<!-- END:machine -->

All latency numbers come from a virtualized, shared 4-vCPU host without a `performance` governor. They show what the loop does on such a machine and are not comparable to bare-metal or isolated-core numbers.

### Real-time loop

![latency](docs/figures/fig1_latency_ccdf.png)

<!-- BEGIN:bench-rt -->
30 s measured per run after a 2 s warm-up, pinned CPU 3 where pinning applies; medians over repetitions (warm-up repetition dropped). Latencies in microseconds.

**wake_jitter** (us)

| config | p50 | p90 | p99 | p99_9 | p99_99 | max |
|---|---|---|---|---|---|---|
| (a) default: no pin, no FIFO, no spin, no log | 45.2 | 102 | 152 | 678 | 1,720 | 2,246 |
| (b) spin 50 us | 0.889 | 53.8 | 98.6 | 578 | 1,839 | 2,460 |
| (c) pinned + spin 50 us | 1.7 | 51.8 | 114 | 793 | 1,851 | 3,041 |
| (d) pinned + spin + SCHED_FIFO 80 (if permitted) | 0.194 | 46.3 | 102 | 829 | 2,204 | 3,481 |
| (e) (d) + binary log through the ring | 1.41 | 59 | 108 | 803 | 1,839 | 2,600 |
| (f) (e) + UDP to 127.0.0.1 | 0.913 | 52.5 | 101 | 586 | 2,085 | 3,338 |

**tick_to_cmd** (us)

| config | p50 | p90 | p99 | p99_9 | p99_99 | max |
|---|---|---|---|---|---|---|
| (a) default: no pin, no FIFO, no spin, no log | 7.79 | 11.4 | 21.1 | 51.6 | 411 | 1,426 |
| (b) spin 50 us | 7.84 | 11.5 | 20.7 | 38.8 | 208 | 364 |
| (c) pinned + spin 50 us | 7.44 | 11.1 | 20.9 | 55.8 | 346 | 868 |
| (d) pinned + spin + SCHED_FIFO 80 (if permitted) | 7.46 | 11 | 19.5 | 38 | 262 | 1,224 |
| (e) (d) + binary log through the ring | 7.49 | 11.4 | 28 | 57 | 350 | 1,113 |
| (f) (e) + UDP to 127.0.0.1 | 7.63 | 11 | 19.4 | 37.6 | 183 | 856 |

**tick_total** (us)

| config | p50 | p90 | p99 | p99_9 | p99_99 | max |
|---|---|---|---|---|---|---|
| (a) default: no pin, no FIFO, no spin, no log | 9.31 | 13.4 | 23.8 | 62.1 | 434 | 1,429 |
| (b) spin 50 us | 9.38 | 13.6 | 22.8 | 45.8 | 378 | 1,213 |
| (c) pinned + spin 50 us | 8.89 | 12.9 | 23.6 | 82.7 | 435 | 1,008 |
| (d) pinned + spin + SCHED_FIFO 80 (if permitted) | 8.96 | 12.9 | 21.3 | 43.4 | 357 | 1,783 |
| (e) (d) + binary log through the ring | 9.31 | 13.5 | 30.8 | 66.2 | 379 | 1,479 |
| (f) (e) + UDP to 127.0.0.1 | 9.12 | 13 | 21.8 | 55.3 | 210 | 859 |

**sched_to_cmd** (us)

| config | p50 | p90 | p99 | p99_9 | p99_99 | max |
|---|---|---|---|---|---|---|
| (a) default: no pin, no FIFO, no spin, no log | 53.4 | 112 | 166 | 709 | 1,999 | 2,264 |
| (b) spin 50 us | 10.2 | 64.1 | 112 | 594 | 1,855 | 2,470 |
| (c) pinned + spin 50 us | 10.2 | 61.7 | 135 | 823 | 1,860 | 3,050 |
| (d) pinned + spin + SCHED_FIFO 80 (if permitted) | 9.09 | 56.3 | 114 | 854 | 2,212 | 3,509 |
| (e) (d) + binary log through the ring | 9.34 | 69.1 | 122 | 858 | 1,864 | 2,612 |
| (f) (e) + UDP to 127.0.0.1 | 9.86 | 62.7 | 113 | 611 | 2,097 | 3,348 |

Counters per kept repetition:

| config | ticks/run | deadline_miss | claim_fail | hot_path_allocs | SCHED_FIFO | pinned CPU | timer overhead ns |
|---|---|---|---|---|---|---|---|
| a | 30000 | 4,20,14,57 | 0,0,0,0 | 0,0,0,0 | no | -1 | 19 |
| b | 30000 | 13,28,21,17 | 0,0,0,0 | 0,0,0,0 | no | -1 | 16.2 |
| c | 30000 | 7,50,24,22 | 0,0,0,0 | 0,0,0,0 | no | 3 | 19 |
| d | 30000 | 13,21,28,27 | 0,0,0,0 | 0,0,0,0 | yes | 3 | 18.1 |
| e | 30000 | 3,23,22,33 | 0,0,0,0 | 0,0,0,0 | yes | 3 | 18.1 |
| f | 30000 | 12,7,23,24 | 0,0,0,0 | 0,0,0,0 | yes | 3 | 21.9 |

Per-stage time, config (c) (us):

| stage | p50 | p99 | p99.9 | max |
|---|---|---|---|---|
| wind | 1.09 | 2.62 | 8.29 | 252 |
| plant_eval | 1.14 | 2.81 | 8.29 | 389 |
| sensors | 0.811 | 2.25 | 6.89 | 192 |
| ekf | 3.53 | 14.8 | 26.1 | 531 |
| controller | 0.318 | 0.757 | 3.72 | 46.3 |
| act_rk4_emit | 1.34 | 3.46 | 9.25 | 496 |

`--pace asap` throughput (one core):

| run | sim s / wall s (median) | range | ticks/s |
|---|---|---|---|
| asap_nolog | 405 | 399 - 423 | 405,220 |
| asap_log | 418 | 391 - 437 | 418,346 |
<!-- END:bench-rt -->

![trace](docs/figures/fig2_latency_trace.png)

### Lock-free ring

![ring](docs/figures/fig3_ring_throughput.png)

<!-- BEGIN:bench-ring -->
3 s per throughput repetition, capacity 4096, producer CPU 2, consumer CPU 3 (pinned: True; SMT: unknown (VM: smt=0 reported)). Latency phase: one item every 2000 ns, one-way TSC timestamp in the item.

| variant | payload B | M items/s | range | GB/s | vs default | lat p50 ns | lat p99 ns | lat p99.9 ns |
|---|---|---|---|---|---|---|---|---|
| default | 64 | 14.1 | 13.5 - 15.3 | 0.903 | 1.00x | 492 | 2,467 | 286,207 |
| mutex_deque | 64 | 5.02 | 4.73 - 5.2 | 0.321 | 0.36x | 3,559 | 27,007 | 55,423 |
| no_cached_index | 64 | 16.9 | 16.5 - 17.6 | 1.08 | 1.20x | 514 | 2,351 | 300,543 |
| seq_cst | 64 | 4.87 | 4.77 - 5.59 | 0.311 | 0.34x | 595 | 931 | 13,567 |
| unpadded | 64 | 13.5 | 12.4 - 13.7 | 0.864 | 0.96x | 603 | 1,459 | 130,047 |
| default | 704 | 23.5 | 23 - 24.2 | 16.5 | 1.00x | 699 | 1,895 | 66,687 |
| mutex_deque | 704 | 1.7 | 1.6 - 1.8 | 1.2 | 0.07x | 11,295 | 56,447 | 392,191 |
| no_cached_index | 704 | 12.5 | 11.9 - 14.5 | 8.78 | 0.53x | 703 | 2,783 | 83,071 |
| seq_cst | 704 | 7.43 | 6.3 - 7.74 | 5.23 | 0.32x | 731 | 2,363 | 86,015 |
| unpadded | 704 | 15.5 | 14.5 - 16 | 10.9 | 0.66x | 709 | 1,859 | 28,287 |
<!-- END:bench-ring -->

### Monte Carlo ladder

Each level adds one change, so the speedup can be attributed (L0 naive heap + mutex queue, L1 fixed-size matrices, L2 atomic work distribution, L3 structured covariance propagation, L4-L6 SoA lanes of width 1, 4, 8; see [docs/DESIGN.md](docs/DESIGN.md#7-monte-carlo-engine-batch_enginehpp-naive_engine)).

![ladder](docs/figures/fig4_mc_ladder.png)

<!-- BEGIN:bench-mc -->
200 scenarios x 20 s (20000 ticks each), 4 hardware threads. Each run is a separate process (peak RSS per run). Throughput from the median wall time.

| level | threads | wall s | range | scenarios/s | sim s / wall s | ticks/s/core | vs L0 | vs prev | result_hash | peak RSS MB | heap allocs (1 thread) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L0 | 1 | 59.1 | 58.9 - 60.1 | 3.38 | 67.7 | 67,694 | 1x |  | e48f3978 | 3.7 | 798,838,636 |
| L1 | 1 | 8.46 | 7.91 - 8.75 | 23.6 | 473 | 472,888 | 6.99x | 6.99x | e48f3978 | 3.8 | 20 |
| L2 | 1 | 8.48 | 8.37 - 8.53 | 23.6 | 472 | 471,815 | 6.97x | 0.998x | e48f3978 | 3.7 | 6 |
| L3 | 1 | 5.44 | 5.33 - 5.49 | 36.8 | 736 | 735,545 | 10.9x | 1.56x | 939e1053 | 3.5 | 6 |
| L4 | 1 | 5.71 | 5.6 - 5.81 | 35 | 701 | 700,526 | 10.3x | 0.952x | 939e1053 | 3.7 | 6 |
| L5 | 1 | 4.58 | 4.54 - 4.77 | 43.7 | 874 | 873,632 | 12.9x | 1.25x | 939e1053 | 3.7 | 6 |
| L6 | 1 | 5.08 | 4.83 - 5.14 | 39.4 | 787 | 787,336 | 11.6x | 0.901x | 939e1053 | 3.8 | 6 |
| L0 | 4 | 15 | 14.8 - 15.3 | 13.3 | 266 | 66,588 | 1x |  | e48f3978 | 3.7 | 798,838,636 |
| L1 | 4 | 2.29 | 2.26 - 2.33 | 87.4 | 1,748 | 436,902 | 6.56x | 6.56x | e48f3978 | 3.8 | 20 |
| L2 | 4 | 2.31 | 2.24 - 2.41 | 86.4 | 1,729 | 432,224 | 6.49x | 0.989x | e48f3978 | 3.5 | 6 |
| L3 | 4 | 1.55 | 1.53 - 1.6 | 129 | 2,587 | 646,800 | 9.71x | 1.5x | 939e1053 | 3.7 | 6 |
| L4 | 4 | 1.57 | 1.55 - 1.63 | 127 | 2,544 | 635,982 | 9.55x | 0.983x | 939e1053 | 3.5 | 6 |
| L5 | 4 | 1.17 | 1.13 - 1.21 | 170 | 3,406 | 851,469 | 12.8x | 1.34x | 939e1053 | 4.0 | 6 |
| L6 | 4 | 1.42 | 1.4 - 1.44 | 141 | 2,826 | 706,529 | 10.6x | 0.83x | 939e1053 | 4.2 | 6 |

Result hashes over every repetition and thread count: L0-L2 1 distinct (e48f39789679dd8a), L3-L6 1 distinct (939e10531698ce38). L0-L2 run the same dense algorithm; L3-L6 use structured propagation, which changes rounding only.

Thread scaling, L5:

| threads | wall s | scenarios/s | speedup | efficiency |
|---|---|---|---|---|
| 1 | 4.67 | 42.9 | 1.00x | 100% |
| 2 | 2.39 | 83.8 | 1.96x | 98% |
| 4 | 1.21 | 166 | 3.87x | 97% |
<!-- END:bench-mc -->

![scaling](docs/figures/fig5_thread_scaling.png)

Why the SIMD lanes add little here: the per-stage breakdown below shows the estimator gaining from width 4, but transcendental functions run per lane through scalar libm (required for bit equality with the scalar engine), the scalar build already auto-vectorizes the covariance loops across columns, and at `W = 8` the EKF working set no longer fits in L1.

<!-- BEGIN:bench-math -->
Nanoseconds per lane (per scenario) per call; medians over repetitions.

| type | propagate dense | propagate structured | update (M=1) | whole tick | wind_plant_eval | sensors | estimator | controller | actuators_rk4_metrics |
|---|---|---|---|---|---|---|---|---|---|
| double | 1,203 | 406 | 511 | 1,687 | 119 | 289 | 594 | 88.6 | 421 |
| Pack<1> | 1,157 | 368 | 491 | 1,699 | 117 | 283 | 582 | 85.6 | 441 |
| Pack<4> | 1,140 | 235 | 322 | 1,257 | 82.2 | 249 | 341 | 62.2 | 377 |
| Pack<8> | 1,222 | 204 | 505 | 1,373 | 99.9 | 246 | 380 | 64.7 | 442 |
<!-- END:bench-math -->

<!-- BEGIN:bench-perf -->
Unavailable: perf binary not installed. No counters are reported or estimated.
<!-- END:bench-perf -->

### Tail risk and estimator consistency (10,000 scenarios x 60 s)

![tail](docs/figures/fig6_tail_max_abs_e_h.png)

A scenario terminates at its first failure, and altitude tracking error above 150 m after 20 s is itself a failure, so the all-scenario p99 and p99.9 of `max_abs_e_h` sit at about 150 m: they describe the failure threshold, not tracking quality. The per-cohort curves and the nominal-cohort quantiles are the informative numbers.

<!-- BEGIN:mc-stats -->
10000 scenarios x 60 s, level L6, 4 threads, result_hash `7774cf2cbdd7d115`. Failure rates are conditional on the scenario distribution in config/scenarios.cfg; they are not failure probabilities of a real aircraft.

Failure rate (Wilson 95% CI) and altitude-error tail (distribution-free 95% CI, m) by cohort:

| cohort | n | failures | failure rate | max_abs_e_h p99 | max_abs_e_h p99.9 |
|---|---|---|---|---|---|
| all | 10000 | 480 | 4.8% [4.4, 5.24] | 150 [150, 150] | 150 [150, 150] |
| nominal | 1536 | 0 | 0% [0, 0.249] | 2.7 [2.66, 2.82] | 3.23 [2.92, +inf] |
| turb_only | 1463 | 17 | 1.16% [0.727, 1.85] | 26.9 [20.5, 45.3] | 77.7 [65, +inf] |
| shear_gust | 1511 | 8 | 0.529% [0.269, 1.04] | 85.3 [62.7, 114] | 150 [127, +inf] |
| gps_fault | 1204 | 17 | 1.41% [0.883, 2.25] | 32.5 [21, 41.9] | 83.9 [44.9, +inf] |
| baro_airspeed_fault | 991 | 17 | 1.72% [1.07, 2.73] | 30.4 [22.1, 55.9] | n < 1000 |
| compass_fault | 504 | 8 | 1.59% [0.806, 3.1] | 19.3 [14.8, 57.3] | n < 1000 |
| imu_fault | 493 | 227 | 46% [41.7, 50.5] | 150 [150, 150] | n < 1000 |
| actuator_fault | 1326 | 47 | 3.54% [2.68, 4.68] | 150 [150, 150] | 150 [150, +inf] |
| multi_fault | 972 | 139 | 14.3% [12.2, 16.6] | 150 [150, 150] | n < 1000 |

EKF consistency on the nominal cohort (n = 1536): mean NEES 11.3 [11.2, 11.4] vs expected 9.

| sensor | NIS per dim | 95% CI | updates | gate rejects | false-reject rate |
|---|---|---|---|---|---|
| gps_pos | 1 | [0.999, 1] | 921600 | 972 | 0.105% [0.099, 0.112] |
| gps_vel | 1 | [1, 1.01] | 921600 | 935 | 0.101% [0.0952, 0.108] |
| baro | 1 | [0.999, 1] | 9216000 | 9252 | 0.1% [0.0984, 0.102] |
| airspeed | 0.812 | [0.811, 0.814] | 9216000 | 2434 | 0.0264% [0.0254, 0.0275] |
| compass | 1 | [0.999, 1] | 4608000 | 4661 | 0.101% [0.0983, 0.104] |
<!-- END:mc-stats -->

![nees](docs/figures/fig7_nees.png)

### Gate ablation

![ablation](docs/figures/fig8_gate_ablation.png)

<!-- BEGIN:mc-ablation -->
Same 10,000 scenarios in every arm. Failure rate with Wilson 95% CI:

| arm | failures | failure rate | max_abs_e_h p99 (m) |
|---|---|---|---|
| gate_off | 528 | 5.28% [4.86, 5.74] | 113 |
| gate_on | 480 | 4.8% [4.4, 5.24] | 150 |
| gate_on_recovery | 516 | 5.16% [4.74, 5.61] | 114 |

Paired comparisons (exact McNemar on discordant scenarios; paired bootstrap 95% CI for the p99 difference, second minus first):

| comparison | fail only in first | fail only in second | McNemar p | delta p99 max_abs_e_h (m) |
|---|---|---|---|---|
| gate_off vs gate_on | 424 | 376 | 0.0965 | 36.7 [22.9, 48.1] |
| gate_off vs gate_on_recovery | 159 | 147 | 0.53 | 0.605 [-4.52, 6.25] |
| gate_on vs gate_on_recovery | 263 | 299 | 0.14 | -36.1 [-47.7, -23] |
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
