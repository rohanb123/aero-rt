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
