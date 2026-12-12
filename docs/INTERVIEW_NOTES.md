# Interview study sheet

## Practice plan (do this before any interview)

1. Rebuild the SPSC ring (`claim`, `publish`, `peek`, `pop`) and one EKF measurement update (`chol_solve<M>` plus the Joseph update) by hand, twice, on paper or in a blank file, without looking.
2. Read every file in `include/` and `src/` once and write two sentences per file in your own words.
3. Run each benchmark yourself (`make bench`, `make mc`) and be ready to explain every number in the README, including the ones that came out worse than expected (the `W = 8` lane level, the ring latency tail on a VM).

Each topic below has a short explanation pointing at the code, likely follow-ups, and one exercise.

---

## 1. SPSC ring buffer (`include/aero/io/spsc_ring.hpp`)

The producer owns `tail_`, the consumer owns `head_`; both are free-running 64-bit counters and the slot is `index & (Capacity - 1)`, so capacity must be a power of two and the counters never wrap in practice. `claim()` checks `tail - head < Capacity` (full otherwise), `publish()` stores `tail + 1` with **release**, and `peek()` loads `tail` with **acquire**: the release/acquire pair creates the happens-before edge that makes the slot bytes written before `publish()` visible to the consumer. `pop()` stores `head + 1` with release so the producer cannot overwrite a slot the consumer is still reading. Each side reads its own index relaxed because only it writes that index. With one producer and one consumer no compare-and-swap is needed: every index has exactly one writer. The cached opposing index (`head_view()`, `tail_view()`) is reloaded only when the ring looks full or empty, which removes most cross-core cache-line traffic.

Follow-ups: Why not `seq_cst`? What breaks if `publish()` uses relaxed (see `tests/broken_ring_tsan.cpp`)? Where would ABA appear and why can it not here (monotonic counters, single writer)? What changes for MPSC (CAS on tail or per-slot sequence numbers) and MPMC? How do you detect drops (`dropped()`, `claim_fail`)?

Exercise: write `pop_batch(T* out, size_t max)` that frees `n` slots with one store, and argue its memory ordering.

## 2. False sharing and `alignas(64)` (`ring_detail::Indices<true>`, `aero_bench ring`)

A cache line (64 bytes on x86 and most ARM cores, 128 on Apple Silicon and for Intel's adjacent-line prefetcher) is the unit of coherence. If `head_` and `tail_` share a line, every producer store invalidates the consumer's copy and vice versa (MESI ping-pong), even though they never touch the same variable. The `unpadded` variant in the ring benchmark measures exactly this cost; `perf c2c` would show it as HITM events. `std::hardware_destructive_interference_size` exists but its value can differ between translation units and compilers, so the code uses a constant.

Follow-ups: Why can padding hurt (more lines touched, bigger working set)? What is true sharing? Why did the measured penalty differ between 64-byte and 704-byte items?

Exercise: predict, then measure, the ring throughput with producer and consumer on SMT siblings vs separate cores.

## 3. `seq_cst` vs acquire/release

On x86 (TSO) acquire loads and release stores are plain `mov`s; a `seq_cst` store becomes `xchg` (or `mov` + `mfence`), which drains the store buffer, so the cost shows up on the producer's publish. On ARM, acquire/release map to `ldar`/`stlr` and `seq_cst` adds ordering between them. `volatile` gives neither atomicity nor inter-thread ordering; it only stops the compiler from eliding accesses.

Follow-ups: What reordering does `seq_cst` forbid that acq/rel allows (store-load)? Does this ring need it? Why was the measured `seq_cst` slowdown what it was?

Exercise: write the litmus test (store buffering) that distinguishes acq/rel from seq_cst.

## 4. AoS vs SoA (`include/aero/core/simd.hpp`, `fixed_math.hpp`, `batch_engine.hpp`)

AoS keeps one scenario's state together; SoA (`Mat<Pack<W>, 17, 17>`) stores entry `(i, j)` of `W` scenarios contiguously, so one vector instruction advances that entry for all lanes. It only works when every lane runs the same instruction stream, which is why the code uses masks and `select` instead of branches and keeps draw counts lane-uniform. It loses when the working set outgrows L1 (`W = 8` covariance plus EKF temporaries is several times L1), when per-lane scalar work dominates (libm `sin`, `atan2`, `exp` run lane by lane), and when the scalar build already auto-vectorizes the same loops across matrix columns. The ladder separates effects: L0 to L2 is allocation and queue removal, L3 is the algorithm, L4 is the branch-free style, L5/L6 are vector width alone.

Follow-ups: Draw `P[i][j][lane]`. Why does `W = 1` cost anything over plain `double`? Why did L6 come out slower than L5 here? What would you change to make lanes win (vectorized deterministic transcendentals used by the scalar path too, fused kernels, smaller temporaries)?

Exercise: compute the bytes touched by one structured propagation for `W = 1, 4, 8` and compare with a 48 KB L1D.

## 5. Determinism

`-ffp-contract=off` stops the compiler from fusing `a * b + c` into an FMA in some builds and not others; `-ffast-math` permits reassociation and breaks bit equality outright. Transcendentals are called per lane with scalar libm so `Pack<W>` and `double` produce the same bits; a vectorized libm would not. Draws must be lane-uniform: a fault, a terminated lane, or an invalid sensor never changes how many numbers a stream produces (`rng.hpp`, `sensors.hpp`). Structured and dense propagation differ by rounding, which is why L3-L6 have a different result hash from L0-L2, and why the L3 vs L2 test checks central quantiles tightly but only reports tail differences. Cross-compiler equality is not promised because libm and code generation differ; the golden log hash is stored per platform for that reason.

Follow-ups: How did the Box-Muller cache bug break lane equivalence (`LaneNormalRng::seed_lane` did not clear the cached value when a group was reused)? Why compare results field by field with `bit_cast` rather than `memcmp`?

Exercise: introduce `-ffp-contract=fast` in a scratch build and find the first test that fails.

## 6. RK4, quaternions (`include/aero/sim/plant.hpp`)

RK4 evaluates the derivative at `k1 = f(x)`, `k2 = f(x + h/2 k1)`, `k3 = f(x + h/2 k2)`, `k4 = f(x + h k3)` and combines them with weights 1/6, 1/3, 1/3, 1/6; local error is `O(h^5)`, global `O(h^4)`. The convergence test halves `dt` and checks the error ratio is about 16 (Euler: about 2). Quaternions avoid gimbal lock, use four numbers, and need one renormalization per step; kinematics are `qdot = 0.5 q (x) [0, omega]`. The `omega x (I omega)` term appears because Euler's equations are written in the rotating body frame.

Follow-ups: Why renormalize after the step and not inside the stages? Why does the RK4 error floor appear at small `dt`? Why `Ixz = 0`, and what coupling does that remove?

Exercise: derive `qdot` from the small-rotation quaternion.

## 7. EKF (`include/aero/sim/ekf.hpp`)

Predict: propagate the nominal state with the IMU sample, then `P <- F P F^T + Q` with `F = I + A dt`. Update: innovation `y = z - h(x)`, `S = H P H^T + R`, `K = P H^T S^-1` (via `chol_solve`, no inverse), NIS `= y^T S^-1 y` compared with a 99.9% chi-square gate, then inject `dx = K y`, reset the attitude error, and update `P` in Joseph form `(I - KH) P (I - KH)^T + K R K^T`, which stays symmetric positive definite under rounding. The error-state form keeps the attitude error small and three-dimensional, so the quaternion constraint is never violated by the update. NEES uses truth and checks the whole error against `P`; NIS needs no truth and checks each sensor's innovations. Wind is weakly observable (only through airspeed vs GPS velocity), and yaw needs the compass in steady flight.

Follow-ups: What does a mean NEES of 11.3 vs 9 tell you? What does the 0.1% false-reject rate cost (a lost update) and what happens at lockout? What does inflating `Q` trade?

Exercise: write the scalar baro update (M = 1) with Joseph form by hand.

## 8. Statistics (`include/aero/mc/stats.hpp`)

The Wilson interval inverts the score test, so it stays inside [0, 1] and is sensible at 0 failures, where the normal approximation collapses to zero width. A distribution-free quantile CI uses order statistics: the interval `[x_(l), x_(u)]` covers the true p-quantile with binomial probability, with no distributional assumption; for p99.9 at n = 1000 the upper bound is often +inf, which is why tails need thousands of scenarios. McNemar's exact test compares paired outcomes (same scenarios, gate on vs off) using only the discordant pairs. A failure rate under this scenario distribution is not a real-world probability.

Follow-ups: Why are scenarios, not ticks, the independent unit? Why a paired bootstrap for the p99 difference?

Exercise: compute the 95% CI ranks for the median at n = 20 by hand.

## 9. Latency measurement (`src/rt_loop.cpp`, `include/aero/core/lat_hist.hpp`)

Coordinated omission: if you only time "tick start to command", a tick that started late hides the delay that caused it; `sched_to_cmd` measures from the scheduled deadline and is the honest headline. The histogram is log-linear: the bucket is the power of two of the value plus its next 7 bits, so relative error is at most 1/128. `rdtsc` is not serializing and needs an invariant TSC; the code calibrates a linear map onto `CLOCK_MONOTONIC`. Report percentiles and max, not the mean, because the tail is the point. Pinning removes migration, `SCHED_FIFO` removes most preemption by normal tasks, `isolcpus` removes the rest, and spinning trades a core for lower wake jitter.

Follow-ups: Why did the VM show millisecond outliers even with FIFO and pinning? What is `deadline_miss` exactly?

Exercise: derive the bucket index formula for a value `v`.

## 10. Zero-allocation techniques (`src/alloc_hook.cpp`, `tests/test_alloc.cpp`)

Allocations hide in `std::function`, `std::string` growth, `vector::push_back`, exceptions, `iostream`, and `unordered_map`. The hook replaces every `operator new`/`delete` overload and counts on armed threads only (thread-local flag), so the writer thread does not pollute the count. It misses direct `malloc`, so the 10 s test also compares `mallinfo2()`. Everything is allocated and touched before the loop (prefault), then locked with `mlockall`, so the loop takes no page faults. A negative control proves the hook sees an allocation.

Follow-ups: Why does `aero_bench mc` count allocations process-wide instead? Why can't the hot TU use exceptions?

Exercise: find one hidden allocation that `std::function` would introduce in the tick.

## 11. Binary formats (`include/aero/io/frame.hpp`, `docs/WIRE_FORMAT.md`)

Fixed-size, trivially copyable structs with explicit padding and `static_assert`s on `sizeof` and every `offsetof` make the format the code. A version and an endian marker in the header let a reader reject what it cannot parse. CRC32C (hardware-accelerated, detects bursts) protects each frame and the file; the FNV state hash is for equality checks, not error detection. UDP is lossy and unordered, so the file is the system of record and the stream is best-effort.

Follow-ups: How would you evolve the frame without breaking old readers? Why is `crc32c` excluded from the golden hash?

Exercise: parse one frame with Python's `struct` from the offsets alone.
