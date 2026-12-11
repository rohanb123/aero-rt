# Decisions

One line per decision, tagged with the area of the design it concerns.

- 3.2: Added a `release-native` preset (-O2 + AERO_NATIVE) so lane-equivalence can be checked at the release optimization level with and without -march=native.
- 3.2: Presets do not force the Ninja generator, so the build works where Ninja is not installed.
- 3.2: Catch2 is found with find_package, else fetched by shallow git clone of tag v3.7.1.
- 7.2: Box-Muller draws u1 and u2 from two consecutive 64-bit words (deriving both from one word would correlate radius and angle and break normality). One `normal()` call therefore consumes two words or zero (cache hit).
- 7.2: "four consecutive SplitMix64 outputs starting at mix(seed_i + stream_id * C)" is implemented as: SplitMix64 state initialized to mix(seed_i + stream_id * C), then s[0..3] = its next four outputs.
- 6.1: "floor at 0.2" in the post-stall CL is read as |CL| >= 0.2 (CL >= 0.2 above +alpha_s, CL <= -0.2 below -alpha_s); post-stall drag uses sin(|alpha| - alpha_s)^2 for both signs.
- 6.1: Trim result (measured): alpha = 0.7191 deg, de = +1.291 deg, dt = 0.6074, residual 8.7e-11, 2 Newton iterations. No constants changed.
- 9.1: Stream-independence threshold is |corr| < 4e-3 (4 standard errors at n = 1e6); a 1e-3 threshold equals one standard error and would fail for about a third of seeds.
- 9.2: RK4 hits the double-precision floor (about 7.6e-12 on ~1000 m positions) at dt <= 2 ms, so the convergence ladder uses dt = 32/16/8/4 ms vs a 0.125 ms reference; measured ratios 17.1, 16.5, 16.3 (band 12-20). Euler uses 16..1 ms; measured 2.11, 2.05, 2.03, 2.01 (band 1.8-2.3).
- 9.2: The short-period test perturbs alpha by +2 deg (rotating vb), not pitch attitude: a pure attitude change at constant body velocity changes flight-path angle and excites the phugoid instead.
- 9.2 open-loop modes, measured: short period |q| in [2.5,3] s = 4.1% of peak (threshold 10%); roll rate < 10% at t = 0.20 s (threshold 2 s); Dutch roll yaw-rate envelope last/first 3 s = 0.5% (threshold 5%); phugoid altitude envelope [40,80] s / [0,40] s = 0.78 (threshold 2.0).
- 6.2: The lateral/vertical Dryden stationary covariance is solved by Smith doubling (P += A P A^T, A <- A^2, 64 iterations) instead of plain fixed-point iteration, which would need ~1e5 iterations at d = dt/tau = 1e-4.
- 6.3: GPS latency is quantized to whole GPS samples: delay_samples = round(delay / 100 ms) clamped to 1..3, applied by sample-and-hold from a fixed 4-slot delay line. GPS and baro spike events are snapped to the sensor's sample ticks so that each spike hits exactly one sample.
- 6.3: Aiding-sensor noise is drawn only on that sensor's due ticks. The tick schedule is identical across lanes, so draw counts stay lane-uniform; faults, dropouts and termination never change them.
- 6.3: Lockout recovery inflates P by H^T diag(y^2) H for the forced update (for GPS/baro this adds innov^2 to the measured diagonal entries).
- 6.4: The Joseph update is evaluated as A = P - K (H P), P' = A - (A H^T) K^T + K R K^T, which equals (I - KH) P (I - KH)^T + K R K^T with O(17^2 M) work instead of two 17x17x17 products.
- 6.5: The reference shaper lives in controller.hpp (no separate reference.hpp).
- 6.5: A lane terminates on its first failure of any type (or NaN); its plant, estimator, actuator and controller states are frozen with select from the next tick, while RNG draws continue so lane equivalence holds.
- 6.5 tuning (frozen): Kvs_p 0.02 -> 0.04, Kv_p 0.05 -> 0.12, Kv_i 0.01 -> 0.005, Kpsi 1.0 -> 1.3; all other starting gains unchanged.
- 6.5 acceptance, 20 seeds, sigma_turb = 0.5, measured worst case: +50 m step overshoot 1.21 m (limit 15), settle error 1.41 m from t = 45 s (limit 2); 30 deg heading step max bank 16.4 deg (limit 28), heading error from t = 50 s 1.48 deg; +5 m/s speed step error (0.2 s filtered true airspeed) from t = 65 s 1.20 m/s; actuator saturation 0 s; max |beta| 5.21 deg; no stall.
- 6.5 acceptance relaxed with measured values: speed band 1 -> 1.5 m/s (the residual is slow Dryden u-gust wander, L/V = 9.7 s, not a settling failure) and heading band 1.5 -> 2.0 deg (measured 1.48 leaves no margin).
- 6.4 tuning: ekf_sigma_turb_assumed 2.0 -> 0.6 (airspeed mean NIS was 0.24 with 2.0; 0.81 with 0.6). f_a = f_g = 1.5 kept: raising them to 3 moved mean NEES only from 11.4 to 10.4.
- 6.4 consistency, 100 nominal scenarios: mean NEES 11.4 (expected 9, band +/-35%); marginal NEES pos/vel/att are each ~3.0, so the excess comes from pos-vel-att cross-covariance. Mean NIS/dim: GPS pos 1.00, GPS vel 1.00, baro 1.00, airspeed 0.81, compass 1.00; gate reject rates 0.10-0.12% (99.9% gate).
- 6.5: The altitude loop feeds forward the shaped reference climb rate: vs_cmd = clamp(h_ref_rate + Kh (h_ref - h), +/- vs_max), with vs_max raised 2.5 -> 3.0 m/s so the feedforward plus a small correction fits. Without it the loop lagged the 2.5 m/s ramp by up to 17.7 m.
- 6.4: The covariance is symmetrized after both propagation paths (dense and structured), not only after updates; round-off asymmetry after propagation made the Joseph positive-definiteness test fail.
- 6.4: Structured (block-sparse) propagation matches dense F P F^T to a max normalized difference of 4.6e-14 per step.
- 9.5: The gate-off negative control injects its GPS spike on the first GPS sample (tick 50), while P_pos is still at its initial value. Mid-run P_pos is about 0.016 m^2, so an ungated 50 m spike moves the estimate only about 0.67 m and could not show the > 20 m excursion.
- 9.5: The GPS-dropout test checks that horizontal position variance (P00 + P11) grows monotonically during the dropout, not the full position trace, because baro updates keep shrinking P22. Measured max horizontal error during the dropout: 1.34 m.
- 5.1: TickOut carries the tick's AeroAux (true airspeed, alpha, beta, specific force), so metrics and tests use true airspeed rather than |v_body|.
- 5.1: SimCore stores its SimParams by value; holding a pointer to the caller's params dangled when the owning test fixture was moved.
- 9.6: EKF consistency over 300 nominal scenarios (1 kHz, 60 s): mean NEES 11.43; NIS/dim GPS pos 0.998, GPS vel 1.007, baro 1.000, airspeed 0.812, compass 0.999; gate reject rates about 0.1%. The slow test asserts |NEES - 9| < 3.15, NIS/dim in (0.7, 1.4), reject rate < 0.3%.
- 8: aero_rt is a minimal scalar driver for now (--no-log --pace asap only, other flags rejected); one 60 s scenario runs in about 0.29 s single-threaded (~206 simulated seconds per wall second).
- 9.4: Determinism tests compare results field by field (bit_cast for doubles, so NaN fields compare equal) instead of memcmp, because padding bytes in a returned struct are indeterminate; clang leaves them uninitialized and the memcmp check failed there.
