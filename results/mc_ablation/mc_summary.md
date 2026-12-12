# Monte Carlo summary

Failure rates below are conditional on the scenario distribution in `config/scenarios.cfg`; they are not failure probabilities of a real aircraft. Intervals are 95%: Wilson for rates, distribution-free order-statistic intervals for quantiles (`+inf` means the sample is too small to bound that quantile).

| group | n | failures | failure rate [95% CI] | max_abs_e_h p99 (m) [CI] | max_abs_e_h p99.9 (m) [CI] |
|---|---|---|---|---|---|
| all | 10000 | 480 | 4.8% [4.4, 5.24] | 150 [150, 150] | 150 [150, 150] |
| nominal | 1536 | 0 | 0% [0, 0.249] | 2.704 [2.656, 2.816] | 3.232 [2.922, +inf] |
| turb_only | 1463 | 17 | 1.16% [0.727, 1.85] | 26.89 [20.46, 45.26] | 77.65 [64.98, +inf] |
| shear_gust | 1511 | 8 | 0.529% [0.269, 1.04] | 85.31 [62.73, 113.7] | 150 [127.4, +inf] |
| gps_fault | 1204 | 17 | 1.41% [0.883, 2.25] | 32.48 [20.96, 41.92] | 83.92 [44.93, +inf] |
| baro_airspeed_fault | 991 | 17 | 1.72% [1.07, 2.73] | 30.39 [22.1, 55.87] | 110.8 [55.87, +inf] |
| compass_fault | 504 | 8 | 1.59% [0.806, 3.1] | 19.27 [14.82, 57.27] | 57.27 [41.6, +inf] |
| imu_fault | 493 | 227 | 46% [41.7, 50.5] | 150 [150, 150] | 150 [150, +inf] |
| actuator_fault | 1326 | 47 | 3.54% [2.68, 4.68] | 150 [150, 150] | 150 [150, +inf] |
| multi_fault | 972 | 139 | 14.3% [12.2, 16.6] | 150 [150, 150] | 150 [150, +inf] |

## EKF consistency (nominal cohort, n = 1536)

Mean NEES 11.31 [11.17, 11.44], expected 9 (9-dimensional position/velocity/attitude error).

| sensor | mean NIS / dim [95% CI] | gate rejects | false-reject rate [95% CI] |
|---|---|---|---|
| gps_pos | 1 [0.9986, 1.002] | 972 / 921600 | 0.105% [0.099, 0.112] |
| gps_vel | 1.005 [1.003, 1.007] | 935 / 921600 | 0.101% [0.0952, 0.108] |
| baro | 0.9998 [0.9989, 1.001] | 9252 / 9216000 | 0.1% [0.0984, 0.102] |
| airspeed | 0.8123 [0.8112, 0.8135] | 2434 / 9216000 | 0.0264% [0.0254, 0.0275] |
| compass | 1 [0.9989, 1.001] | 4661 / 4608000 | 0.101% [0.0983, 0.104] |

## Sensor lockouts (rejected continuously for more than 5 s)

| sensor | scenarios |
|---|---|
| gps_pos | 1287 |
| gps_vel | 1107 |
| baro | 796 |
| airspeed | 2069 |
| compass | 830 |

## Gate ablation (paired, same scenarios)

| arm | failures | failure rate [95% CI] | max_abs_e_h p99 (m) |
|---|---|---|---|
| gate_off | 528 | 5.28% [4.86, 5.74] | 113.3 |
| gate_on | 480 | 4.8% [4.4, 5.24] | 150 |
| gate_on_recovery | 516 | 5.16% [4.74, 5.61] | 113.9 |

| comparison (first vs second) | b: fail only in first | c: fail only in second | McNemar exact p | change in p99 max_abs_e_h (m) [bootstrap 95% CI] |
|---|---|---|---|---|
| gate_off vs gate_on | 424 | 376 | 0.0965 | 36.71 [22.94, 48.14] |
| gate_off vs gate_on_recovery | 159 | 147 | 0.53 | 0.6054 [-4.522, 6.253] |
| gate_on vs gate_on_recovery | 263 | 299 | 0.14 | -36.11 [-47.65, -23.01] |

---
10000 scenarios x 60 s, master seed 20261211, level L6 (structured covariance propagation), 4 threads, 480.389 s wall. result_hash 7774cf2cbdd7d115.
