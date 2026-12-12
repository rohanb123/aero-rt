# Design

This document describes how aero-rt is put together: the two run modes, the tick, the memory layout of the lane engine, the telemetry path, and the determinism rules that every part of the code follows. The physics, estimator and controller are described in [MODEL.md](MODEL.md); the log format in [WIRE_FORMAT.md](WIRE_FORMAT.md).

## 1. Two modes, one core

```
                      +--------------------------------------------+
  config/*.cfg  --->  |  SimCore<S>   (include/aero/sim/sim_core.hpp)  |
  (seed, id)          |  wind -> plant eval -> sensors -> EKF ->       |
                      |  controller -> actuators -> RK4 -> metrics     |
                      +--------------------+-----------------------+
                                           |
            S = double                     |                 S = Pack<W>  (W = 1, 4, 8)
   +---------------------------+           |        +------------------------------------+
   | Mode 1: aero_rt           |           |        | Mode 2: aero_mc                    |
   | 1 kHz paced loop          |           |        | thread pool, atomic group counter  |
   | (src/rt_loop.cpp, no      |           |        | (include/aero/mc/batch_engine.hpp) |
   |  exceptions / RTTI)       |           |        | W scenarios per SimCore, SoA lanes |
   |   | TickFrame (704 B)     |           |        |   | ScenarioResult slots           |
   |   v                       |           |        |   v                                |
   | SpscRing -> writer thread |           |        | stats.hpp / report.hpp ->          |
   |   -> .alog file, UDP      |           |        | mc_summary.json / .md              |
   +---------------------------+           |        +------------------------------------+
            |                              |
            v                              |
   aero_replay verify / resim / resim-full / ab / csv / refs
```

All simulation code is written once as `template <class S>` (lane type). `S = double` is the real-time runner and the scalar Monte Carlo levels; `S = Pack<W>` runs `W` independent scenarios in lock-step. The real-time loop and the Monte Carlo engine therefore cannot drift apart: they execute the same tick.

## 2. The tick (`SimCore<S>::tick`)

Fixed order, `dt = 1 ms`:

1. Wind: mean wind with shear ramp and discrete gust, plus Dryden turbulence (5 normals per tick, always drawn).
2. Plant evaluation at the start of the tick (aerodynamic forces, `AeroAux`: true airspeed, alpha, beta, specific force).
3. Sensors: IMU every tick; baro and airspeed at 100 Hz, compass at 50 Hz, GPS at 10 Hz; faults applied with masks.
4. Estimator: EKF propagation with the IMU sample, then aiding updates in a fixed order.
5. Controller: cascaded PID on **estimates only** (never truth).
6. Actuators: first-order lag, rate and position limits, actuator faults.
7. Plant: RK4 step with controls and wind held over the step; quaternion renormalized once.
8. Metrics on the truth at the start of the tick; termination and freeze of finished lanes.

A stage probe (`probe.mark(i)`) is a template parameter; `NoProbe` compiles away. The real-time loop passes a probe that timestamps each stage into log-linear histograms.

`resim_tick(k, z, was_term)` replays steps 4-5 only, from a logged sensor sample. That is what makes `aero_replay resim` possible: estimator and controller outputs are bit-identical when fed the logged sensor stream.

## 3. Lane-generic code (`simd.hpp`, `fixed_math.hpp`)

`Pack<W>` is `W` doubles with elementwise operators; `Mask<W>` is its comparison result. Code never branches on lane data: it computes both sides and uses `select(mask, a, b)`. Branches are allowed only on lane-uniform values (tick counters, config flags) or on `any(mask)` / `all(mask)` when skipping work cannot change any lane's result (for example, skipping an update when no lane has a valid measurement).

`Mat<S, R, C>` is a fixed-size row-major matrix with no heap and no Eigen. Its storage is left uninitialized by default (`Mat m;`), and `Mat m{}` zero-fills. Zero-filling every temporary turned out to dominate the lane engine (a 17x17 `Mat<Pack<4>>` is 9 KB), so only the places that need zeros ask for them.

### Structure-of-arrays layout

For `S = Pack<W>` each matrix entry holds that entry for all `W` scenarios, contiguously:

```
AoS (one scenario per object)            SoA lanes, W = 4  (Cov<Pack<4>> = 17 x 17 x 4 doubles)

scenario 0: P00 P01 P02 ... P16,16       P[0][0] = | s0 | s1 | s2 | s3 |   <- one 32-byte vector
scenario 1: P00 P01 P02 ... P16,16       P[0][1] = | s0 | s1 | s2 | s3 |
scenario 2: ...                          P[0][2] = | s0 | s1 | s2 | s3 |
scenario 3: ...                          ...
                                         P[16][16]= | s0 | s1 | s2 | s3 |
```

One AVX2 instruction advances one covariance entry for four scenarios, and every lane executes the same instruction stream. The cost: a `W = 8` covariance is 18.5 KB, so the EKF temporaries (gain, Joseph intermediates, the structured-propagation blocks) push the working set past L1. The `aero_bench math` stage breakdown shows where the lanes gain and where they do not (see the README).

Transcendentals (`sin`, `cos`, `atan2`, `asin`, `exp`, `log`) are applied **per lane with the scalar libm function**. A vectorized libm would give different bits from the scalar engine and break lane equivalence. `sqrt` and division are correctly rounded and vectorize freely.

## 4. Determinism rules

- Every scenario is a pure function of `(master_seed, index, config)`. A scenario's parameters and its three noise streams (initial conditions, turbulence, sensors) come from SplitMix64-seeded xoshiro256++ generators keyed by the scenario index, so scenario `i` does not depend on how many scenarios run, on group order, or on thread count.
- Draw counts are lane-uniform: noise is drawn whether or not a fault is active, a sensor is valid, or a lane has terminated. Box-Muller pairs are generated for the whole pack at once.
- `-ffp-contract=off` everywhere and never `-ffast-math`, so `a * b + c` is not silently fused into an FMA in one build and not in another.
- No wall-clock value enters the simulation state or the frame payload; timestamps exist only in the latency histograms and the JSON summary.
- Results are written to preallocated per-scenario slots (`std::vector<ScenarioResult>` sized up front), so the output order does not depend on which worker finished first.
- Equality checks compare fields with `bit_cast`, not `memcmp` (struct padding is indeterminate).

What is checked: L0 = L1 = L2 bit-identical per scenario (same dense algorithm), L3 = L4 = L5 = L6 bit-identical per scenario (structured propagation; only the rounding differs from L2), identical result hashes for 1, 3 and all threads and for forward and reverse group order, with `-march=native` on and off. Cross-compiler and cross-libm equality are **not** promised, although the golden log's frames happen to match between GCC 13 / Clang 18 on x86-64 and GCC 11 on aarch64.

## 5. Real-time loop (`src/rt_loop.cpp`, `src/rt_session.cpp`)

- Pacing: absolute deadlines on `CLOCK_MONOTONIC`; sleep with `clock_nanosleep` until `deadline - spin_us`, then spin on the fast counter. All latency timestamps are fast-counter (`rdtsc` / `cntvct_el0`) reads mapped onto the deadline clock by a calibrated linear map, so sleep deadlines and measurements share one time base.
- Metrics: `wake_jitter` (wake time minus deadline), `tick_to_cmd` (tick start to command ready), `tick_total`, and `sched_to_cmd` (scheduled deadline to command ready, which includes scheduling delay and therefore does not suffer from coordinated omission), plus per-stage times. Histograms are log-linear (`lat_hist.hpp`, 128 sub-buckets per power of two, at most 0.8% relative error).
- Allocation gate: a replacement `operator new` counts allocations on armed threads only. The hot loop runs armed; `aero_rt` exits with code 3 if it allocates. The hot-loop translation unit is compiled with `-fno-exceptions -fno-rtti`, and a header allowlist test keeps `<string>`, `<vector>`, `<iostream>` and friends out of hot-path headers.
- Setup: everything is allocated and prefaulted before the loop; memory is then locked with `mlockall(MCL_CURRENT)` where permitted; optional CPU pinning and `SCHED_FIFO`.

## 6. Telemetry path (`spsc_ring.hpp`, `log_writer.hpp`, `udp_sink.hpp`)

The tick builds a 704-byte `TickFrame` in place inside a slot of a single-producer, single-consumer ring (16384 slots):

- `claim()` returns the next slot or `nullptr` when full (the frame is dropped and counted as `claim_fail`; a lossless mode spins instead). `publish()` stores `tail + 1` with release; the consumer loads `tail` with acquire, which makes the slot contents visible. Each side reads its own index relaxed.
- Producer and consumer indices sit on separate cache lines; each side keeps a cached copy of the other side's index and reloads it only when the ring looks full or empty.
- `Opts` template parameters switch padding, cached indices, and seq_cst ordering off for the ablation benchmark.

A writer thread drains the ring in batches, computes CRC32C per frame, writes the file, and optionally sends each frame as a UDP datagram. The footer carries frame counts, the drop count, a whole-file CRC, and the final rolling state hash. UDP is lossy by design; the file is the system of record.

## 7. Monte Carlo engine (`batch_engine.hpp`, `naive_engine.*`)

Scenarios are grouped `W` at a time. Workers of a persistent thread pool take group indices from one cache-line-aligned atomic counter (`fetch_add`), set up their own `SimCore<Pack<W>>` for the group (padding lanes beyond `n` with a copy of the first scenario, discarded), run until the horizon or until every lane has terminated, and write each lane's `ScenarioResult` into its slot.

The benchmark ladder adds one change per level so the speedup can be attributed:

| level | what changes |
|---|---|
| L0 | naive baseline: heap-allocated dynamic matrices, `std::queue` + mutex work queue, `push_back` results, then sort |
| L1 | fixed-size matrices, no heap in the tick; still a mutex queue |
| L2 | atomic group counter and preallocated result slots |
| L3 | structured (block-sparse) covariance propagation instead of dense `F P F^T` |
| L4 | lane-generic code with `W = 1` (cost of the branch-free style alone) |
| L5 | `W = 4` |
| L6 | `W = 8` |

Statistics (`stats.hpp`) treat scenarios, not ticks, as the independent unit: order-statistic quantiles with distribution-free binomial confidence intervals, Wilson intervals for failure rates, an exact McNemar test for paired ablation arms, a Student-t interval for mean NEES, and a paired bootstrap for differences in p99.

## 8. Source map

| path | contents |
|---|---|
| `include/aero/core/` | `Pack`/`Mask`, fixed-size matrices and quaternions, PRNG, CRC32C, FNV hash, config parser, platform layer, latency histogram, allocation guard |
| `include/aero/sim/` | aircraft data, atmosphere, plant and RK4, actuators, trim, Dryden and wind, sensors and faults, EKF, controller, scenario generator, metrics, `SimCore` |
| `include/aero/io/` | ring, frame layout, log writer and reader, UDP sink, replay |
| `include/aero/rt/` | real-time loop and session interfaces |
| `include/aero/mc/` | batch engine, thread pool, results, statistics, report, CLI |
| `include/aero/baseline/`, `src/naive_engine.cpp` | L0 baseline |
| `src/` | executables (`aero_rt`, `aero_replay`, `aero_mc`, `aero_bench`), the hot-loop TU, allocation hook |
| `tools/` | Python log reader, UDP listener, summary generator, plots |
| `scripts/` | benchmark environment check, `perf stat` wrapper |
