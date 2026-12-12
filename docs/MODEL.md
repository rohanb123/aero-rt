# Model

What is simulated, with the simplifications stated. The aircraft is **Cessna-172-class**: approximate textbook-style stability derivatives, not a validated model of any real aircraft. All values live in `config/default.cfg` and `config/scenarios.cfg`; decisions and measured tuning results are in [DECISIONS.md](../DECISIONS.md).

## Plant (`plant.hpp`, `aircraft.hpp`, `atmosphere.hpp`)

13 states: NED position `p`, body velocity `vb`, attitude quaternion `q` (body to NED, Hamilton, scalar first), body rates `omega`.

```
pdot     = R(q) vb
vbdot    = F_b / m + R^T [0, 0, g] - omega x vb
omegadot = I^-1 (M_b - omega x (I omega))
qdot     = 0.5 q (x) [0, omega]
```

- Mass 1043 kg, `I = diag(1285, 1825, 2667)` kg m^2, **`Ixz = 0`** (simplification), wing area 16.2 m^2, span 11.0 m, chord 1.49 m.
- ISA troposphere density, used by the plant only.
- Air-relative velocity `va_b = vb - wind_b`; airspeed floored at 1 m/s; alpha, beta, dynamic pressure and nondimensional rates from it.
- Linear aerodynamic derivatives for lift, drag polar, side force and the three moments. Above the stall angle (16 deg) lift falls off linearly with a floor and a crude post-stall drag term is added. The stall model exists only to make "stall" an envelope event, not to model post-stall flight.
- Thrust `T = dt * min(eta * Pmax / max(Va, 12), T0)` along body x, no moment arm.
- Classical RK4 with `dt = 1 ms`, controls and wind held over the step, quaternion renormalized once per step. Euler exists only for the convergence test (measured global order 4.0 and 1.0).
- Trim at 55 m/s, 1000 m, wings level, zero flight-path angle by damped Newton with a finite-difference Jacobian.

Actuators: first-order lag (50 ms surfaces, 300 ms throttle), rate limit 1 rad/s on surfaces, position limits (elevator 28 deg up / 23 deg down, aileron 20 deg, rudder 16 deg, throttle 0..1). Actuator faults change the limits, rate, effectiveness gain, or freeze the surface.

## Wind and turbulence (`dryden.hpp`, `wind.hpp`)

- Dryden turbulence with one intensity for all axes and `L = 533 m`. The longitudinal component is an exact AR(1) (Ornstein-Uhlenbeck); lateral and vertical use the `(1 + sqrt(3) tau s) / (1 + tau s)^2` shape as two cascaded lags, discretized exactly (process-noise covariance from Van Loan's method, stationary initial covariance from Smith doubling).
- **Simplifications:** time constant from the trim speed, constant per scenario; gust components are applied as body-axis velocities; gust-induced angular rates are ignored.
- Deterministic mean wind with an optional shear/downdraft ramp and a 1-cosine discrete gust.

## Sensors and faults (`sensors.hpp`, `faults.hpp`)

| sensor | rate | noise | notes |
|---|---|---|---|
| IMU accel / gyro | 1 kHz | 0.03 m/s^2, 0.002 rad/s | bias random walks, random initial bias |
| baro altitude | 100 Hz | 0.5 m | |
| airspeed (true) | 100 Hz | 0.5 m/s | includes turbulence |
| compass heading | 50 Hz | 0.02 rad | scalar heading, not a magnetometer vector |
| GPS position / velocity | 10 Hz | 1.5 m horizontal, 2.5 m vertical; 0.1 m/s | **white noise (optimistic)** |

Thirteen fault types: GPS dropout, spikes and latency (sample-and-hold delay line, not compensated by the filter); baro step bias and spikes; airspeed bias or stuck; compass bias step; IMU bias step; elevator stuck; aileron/elevator effectiveness loss; actuator limit reduction; wind shear with downdraft; discrete gust. Noise is drawn whether or not a fault is active.

## Estimator: 17-state error-state EKF (`ekf.hpp`)

- Nominal state: position, velocity (NED), attitude quaternion, gyro bias, accel bias, horizontal wind. Error state: `[dp, dv, dtheta, dbg, dba, dw]` (17), local attitude error `q_true = q_hat (x) Exp(dtheta)`.
- Propagation with each IMU sample; `F = I + A dt`. Two implementations: dense `F P F^T` (reference, used by L0-L2) and structured block-sparse `P + A P + (A P)^T + A (A P)^T + Q` (L3-L6). They differ by rounding only (max normalized difference about 5e-14 per step).
- Updates in a fixed order: GPS position (M = 3), GPS velocity (3), baro (1), airspeed (1, with wind columns), compass (1, skipped near +/-80 deg pitch). Cholesky solve of the innovation covariance, chi-square NIS gate at 99.9% (10.83 for M = 1, 16.27 for M = 3), Joseph-form covariance update, injection, ESKF reset `P <- G P G^T`, symmetrize, diagonal floor.
- Optional lockout recovery (off by default): after 5 s of continuous rejection the next update is forced through with `P` inflated along `H`.
- **Simplifications:** no air density or aerodynamic model in the filter; turbulence enters only as extra airspeed measurement noise; GPS latency is not compensated; without the compass, yaw is weakly observable in steady flight, so a compass bias that exceeds the gate causes a lockout and heading drift. That last effect is a reported finding, not hidden.
- Consistency (nominal cohort): mean NEES is about 11.3 against an expected 9, so the filter is mildly overconfident in the position-velocity-attitude cross-covariance; NIS per dimension is about 1.0 for GPS, baro and compass and about 0.8 for airspeed.

## Controller (`controller.hpp`)

Cascaded PID on **estimates only**. Reference shaper at 50 Hz (2.5 m/s climb, 3 deg/s heading, 1 m/s^2 speed). Altitude -> vertical speed (with reference-rate feedforward) -> pitch -> elevator with pitch-rate damping; airspeed -> throttle; heading -> bank -> aileron with roll-rate damping; washed-out yaw damper on the rudder. Conditional-integration anti-windup. Gains are in `config/default.cfg`.

Each scenario flies: random initial heading; altitude step of -100..+100 m at 5 s, heading step of -60..+60 deg at 20 s, airspeed step of -5..+5 m/s at 40 s; 60 s horizon.

## Scenarios and metrics (`scenario.hpp`, `metrics.hpp`)

Nine cohorts with the probabilities in `config/scenarios.cfg`: nominal 15%, turbulence only 15%, shear/gust 15%, GPS fault 12%, baro/airspeed fault 10%, compass fault 5%, IMU fault 5%, actuator fault 13%, multiple faults 10%. **These proportions and the fault ranges are design choices; they set the headline failure rate.**

Failure, checked every tick: stall longer than 0.2 s cumulative, overspeed above 90 m/s, bank above 75 deg, pitch above 45 deg, altitude below 50 m, estimator attitude error above 20 deg or NaN, or altitude tracking error above 150 m after 20 s. A lane stops (freezes) at its first failure.

Per-scenario results include max and RMS altitude, heading and speed tracking error, attitude extremes, estimation errors, mean NEES (at 10 Hz), NIS sums and counts per sensor, gate rejects and lockouts. **Failure rates are conditional on this scenario distribution; they are not failure probabilities of a real aircraft.** Ticks within a scenario are correlated, so the scenario is the independent unit for every interval.
