# Vertical estimator benchmark (10 seeds per scenario)

Means over seeds; errors after a 30 s warm-up. h in m, v in m/s. NEES(h,v) consistent ~ 2, NIS ~ 1.

| scenario | config | h MAE | h RMSE | h P95 | h max | h bias | v MAE | v RMSE | v P95 | v max | v bias | NEES hv | w RMSE | NEES w | NIS baro | NIS pseudo |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| steady_glide | 3-state | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.145 | 0.261 | +0.001 | 76.97 | - | - | 0.15 | - |
| steady_glide | 4-state aero off | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.145 | 0.261 | +0.001 | 76.96 | 0.137 | 0.008 | 0.15 | - |
| steady_glide | 4-state aero on | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.059 | 0.074 | 0.144 | 0.259 | +0.001 | 77.13 | 0.082 | 0.025 | 0.15 | 0.015 |
| thermal | 3-state | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.080 | 0.101 | 0.203 | 0.379 | +0.001 | 77.21 | - | - | 0.15 | - |
| thermal | 4-state aero off | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.080 | 0.101 | 0.203 | 0.379 | +0.001 | 77.19 | 1.450 | 0.934 | 0.15 | - |
| thermal | 4-state aero on | 0.66 | 0.76 | 1.32 | 1.55 | +0.64 | 0.079 | 0.101 | 0.202 | 0.380 | -0.000 | 77.28 | 0.345 | 0.436 | 0.15 | 0.189 |
| downdraft | 3-state | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.146 | 0.261 | +0.001 | 76.90 | - | - | 0.15 | - |
| downdraft | 4-state aero off | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.145 | 0.261 | +0.001 | 76.76 | 1.500 | 1.000 | 0.15 | - |
| downdraft | 4-state aero on | 0.67 | 0.76 | 1.32 | 1.55 | +0.65 | 0.059 | 0.074 | 0.144 | 0.260 | +0.002 | 77.03 | 0.221 | 0.181 | 0.15 | 0.081 |
| turns | 3-state | 0.66 | 0.76 | 1.31 | 1.55 | +0.65 | 0.086 | 0.109 | 0.216 | 0.407 | -0.000 | 77.21 | - | - | 0.15 | - |
| turns | 4-state aero off | 0.66 | 0.76 | 1.31 | 1.55 | +0.65 | 0.086 | 0.109 | 0.216 | 0.407 | -0.000 | 77.13 | 0.137 | 0.008 | 0.15 | - |
| turns | 4-state aero on | 0.66 | 0.76 | 1.31 | 1.55 | +0.65 | 0.086 | 0.108 | 0.215 | 0.407 | -0.000 | 77.30 | 0.221 | 0.165 | 0.15 | 0.161 |
| brake_changes | 3-state | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.145 | 0.261 | +0.001 | 76.95 | - | - | 0.15 | - |
| brake_changes | 4-state aero off | 0.66 | 0.76 | 1.32 | 1.55 | +0.65 | 0.060 | 0.074 | 0.145 | 0.261 | +0.001 | 76.89 | 0.137 | 0.008 | 0.15 | - |
| brake_changes | 4-state aero on | 0.66 | 0.76 | 1.32 | 1.54 | +0.65 | 0.059 | 0.074 | 0.144 | 0.260 | +0.001 | 77.09 | 0.202 | 0.156 | 0.15 | 0.031 |
| imu_bias | 3-state | 0.66 | 0.76 | 1.31 | 1.55 | +0.65 | 0.087 | 0.110 | 0.219 | 0.415 | +0.001 | 77.23 | - | - | 0.15 | - |
| imu_bias | 4-state aero off | 0.66 | 0.76 | 1.31 | 1.55 | +0.65 | 0.087 | 0.110 | 0.219 | 0.416 | +0.001 | 77.15 | 0.137 | 0.008 | 0.15 | - |
| imu_bias | 4-state aero on | 0.67 | 0.76 | 1.31 | 1.55 | +0.65 | 0.086 | 0.109 | 0.219 | 0.414 | +0.001 | 77.31 | 0.221 | 0.165 | 0.15 | 0.162 |
| attitude_error | 3-state | 0.66 | 0.76 | 1.32 | 1.60 | +0.64 | 0.196 | 0.274 | 0.539 | 1.354 | -0.007 | 79.49 | - | - | 0.16 | - |
| attitude_error | 4-state aero off | 0.66 | 0.76 | 1.32 | 1.60 | +0.64 | 0.196 | 0.274 | 0.539 | 1.354 | -0.007 | 79.42 | 0.137 | 0.008 | 0.16 | - |
| attitude_error | 4-state aero on | 0.66 | 0.76 | 1.32 | 1.60 | +0.64 | 0.195 | 0.274 | 0.538 | 1.354 | -0.006 | 79.58 | 0.236 | 0.183 | 0.16 | 0.204 |
| baro_drift | 3-state | 6.61 | 7.31 | 11.58 | 12.66 | +6.61 | 0.107 | 0.135 | 0.270 | 0.490 | +0.017 | 7044.94 | - | - | 0.30 | - |
| baro_drift | 4-state aero off | 6.61 | 7.31 | 11.58 | 12.66 | +6.61 | 0.107 | 0.135 | 0.270 | 0.490 | +0.017 | 7043.87 | 1.450 | 0.934 | 0.30 | - |
| baro_drift | 4-state aero on | 6.61 | 7.31 | 11.58 | 12.66 | +6.61 | 0.106 | 0.134 | 0.268 | 0.490 | +0.016 | 7058.12 | 0.355 | 0.463 | 0.30 | 0.193 |
| gnss_noise | 3-state | 0.67 | 0.77 | 1.33 | 1.61 | +0.65 | 0.114 | 0.146 | 0.296 | 0.509 | +0.003 | 63.25 | - | - | 0.14 | - |
| gnss_noise | 4-state aero off | 0.67 | 0.77 | 1.33 | 1.61 | +0.65 | 0.114 | 0.146 | 0.296 | 0.509 | +0.003 | 63.22 | 1.450 | 0.934 | 0.14 | - |
| gnss_noise | 4-state aero on | 0.67 | 0.77 | 1.33 | 1.61 | +0.65 | 0.113 | 0.144 | 0.291 | 0.510 | +0.001 | 63.37 | 0.349 | 0.444 | 0.14 | 0.195 |
| outages | 3-state | 3.01 | 8.60 | 22.55 | 46.63 | -0.14 | 0.283 | 0.711 | 2.132 | 3.441 | -0.107 | 65.02 | - | - | 0.15 | - |
| outages | 4-state aero off | 3.01 | 8.60 | 22.55 | 46.63 | -0.14 | 0.283 | 0.711 | 2.132 | 3.441 | -0.107 | 65.02 | 1.220 | 0.662 | 0.15 | - |
| outages | 4-state aero on | 2.09 | 5.19 | 13.20 | 26.94 | -0.07 | 0.202 | 0.444 | 1.316 | 2.067 | -0.093 | 64.88 | 0.496 | 0.497 | 0.15 | 0.161 |
| outage_brake_release | 3-state | 0.91 | 1.32 | 2.91 | 5.80 | +0.71 | 0.079 | 0.109 | 0.261 | 0.394 | +0.009 | 69.69 | - | - | 0.15 | - |
| outage_brake_release | 4-state aero off | 0.91 | 1.32 | 2.91 | 5.80 | +0.71 | 0.079 | 0.109 | 0.261 | 0.394 | +0.009 | 69.65 | 0.137 | 0.008 | 0.15 | - |
| outage_brake_release | 4-state aero on | 0.80 | 1.02 | 2.15 | 3.30 | +0.64 | 0.071 | 0.094 | 0.196 | 0.364 | +0.002 | 69.82 | 0.174 | 0.098 | 0.15 | 0.030 |
| outage_airmass_change | 3-state | 0.80 | 1.02 | 1.97 | 3.53 | +0.59 | 0.068 | 0.089 | 0.188 | 0.311 | -0.003 | 72.53 | - | - | 0.15 | - |
| outage_airmass_change | 4-state aero off | 0.80 | 1.02 | 1.97 | 3.53 | +0.59 | 0.068 | 0.089 | 0.188 | 0.311 | -0.003 | 72.39 | 1.480 | 0.974 | 0.15 | - |
| outage_airmass_change | 4-state aero on | 2.14 | 5.64 | 14.91 | 31.38 | +2.13 | 0.187 | 0.451 | 1.479 | 1.832 | +0.135 | 72.80 | 0.507 | 0.331 | 0.15 | 0.068 |
| mixed | 3-state | 3.26 | 3.63 | 5.86 | 6.19 | +3.26 | 0.102 | 0.142 | 0.311 | 0.644 | +0.008 | 1717.49 | - | - | 0.15 | - |
| mixed | 4-state aero off | 3.26 | 3.63 | 5.86 | 6.19 | +3.26 | 0.102 | 0.142 | 0.311 | 0.644 | +0.008 | 1717.33 | 1.464 | 0.953 | 0.15 | - |
| mixed | 4-state aero on | 3.26 | 3.63 | 5.86 | 6.19 | +3.26 | 0.101 | 0.140 | 0.306 | 0.636 | +0.007 | 1721.18 | 0.357 | 0.455 | 0.15 | 0.211 |

## Paired comparison: 4-state aero ON minus 3-state (same data, per seed), 95 % CI

Practical thresholds: 0.05 m altitude RMSE, 0.01 m/s velocity RMSE.

| scenario | d h RMSE (m) [95% CI] | verdict h | d v RMSE (m/s) [95% CI] | verdict v |
|---|---|---|---|---|
| steady_glide | -0.000 [-0.000, +0.000] | no significant difference | -0.0006 [-0.0007, -0.0005] | aero slightly better (below practical threshold) |
| thermal | -0.001 [-0.001, -0.000] | aero slightly better (below practical threshold) | -0.0007 [-0.0009, -0.0005] | aero slightly better (below practical threshold) |
| downdraft | +0.000 [+0.000, +0.001] | aero slightly worse (below practical threshold) | -0.0006 [-0.0009, -0.0004] | aero slightly better (below practical threshold) |
| turns | +0.000 [+0.000, +0.000] | aero slightly worse (below practical threshold) | -0.0004 [-0.0006, -0.0003] | aero slightly better (below practical threshold) |
| brake_changes | +0.000 [-0.000, +0.000] | no significant difference | -0.0005 [-0.0006, -0.0004] | aero slightly better (below practical threshold) |
| imu_bias | +0.000 [+0.000, +0.000] | aero slightly worse (below practical threshold) | -0.0004 [-0.0006, -0.0003] | aero slightly better (below practical threshold) |
| attitude_error | +0.000 [+0.000, +0.000] | aero slightly worse (below practical threshold) | -0.0007 [-0.0010, -0.0005] | aero slightly better (below practical threshold) |
| baro_drift | -0.000 [-0.000, -0.000] | aero slightly better (below practical threshold) | -0.0008 [-0.0010, -0.0005] | aero slightly better (below practical threshold) |
| gnss_noise | -0.001 [-0.001, -0.001] | aero slightly better (below practical threshold) | -0.0020 [-0.0024, -0.0016] | aero slightly better (below practical threshold) |
| outages | -3.407 [-6.136, -0.677] | aero HELPS | -0.2672 [-0.4632, -0.0712] | aero HELPS |
| outage_brake_release | -0.296 [-0.536, -0.057] | aero HELPS | -0.0160 [-0.0338, +0.0019] | no significant difference |
| outage_airmass_change | +4.618 [+4.212, +5.023] | aero HURTS | +0.3623 [+0.3309, +0.3937] | aero HURTS |
| mixed | -0.000 [-0.000, -0.000] | aero slightly better (below practical threshold) | -0.0017 [-0.0022, -0.0013] | aero slightly better (below practical threshold) |

## Outages (barometer AND GNSS lost): mean over seeds

| scenario | outage | config | h error at end (m) | h max (m) | v error at end (m/s) | v max (m/s) |
|---|---|---|---|---|---|---|
| outages | 5 s (#1) | 3-state | 0.38 | 0.43 | 0.064 | 0.080 |
| outages | 5 s (#1) | 4-state aero off | 0.38 | 0.43 | 0.064 | 0.080 |
| outages | 5 s (#1) | 4-state aero on | 0.50 | 0.53 | 0.100 | 0.118 |
| outages | 10 s (#2) | 3-state | 1.11 | 1.11 | 0.136 | 0.150 |
| outages | 10 s (#2) | 4-state aero off | 1.11 | 1.11 | 0.136 | 0.150 |
| outages | 10 s (#2) | 4-state aero on | 0.87 | 0.90 | 0.100 | 0.123 |
| outages | 30 s (#3) | 3-state | 44.74 | 46.61 | 2.932 | 3.161 |
| outages | 30 s (#3) | 4-state aero off | 44.74 | 46.61 | 2.932 | 3.161 |
| outages | 30 s (#3) | 4-state aero on | 25.14 | 26.93 | 1.215 | 1.900 |
| outages | 10 s (#4) | 3-state | 2.32 | 2.49 | 0.314 | 0.326 |
| outages | 10 s (#4) | 4-state aero off | 2.32 | 2.49 | 0.314 | 0.326 |
| outages | 10 s (#4) | 4-state aero on | 2.16 | 2.32 | 0.240 | 0.258 |
| outages | 5 s (#1) | **paired d h-end (aero on - 3-state)** | +0.12 [-0.07, +0.31] | no significant difference | | |
| outages | 10 s (#2) | **paired d h-end (aero on - 3-state)** | -0.24 [-0.44, -0.03] | aero slightly better (below practical threshold) | | |
| outages | 30 s (#3) | **paired d h-end (aero on - 3-state)** | -19.61 [-38.67, -0.55] | aero HELPS | | |
| outages | 10 s (#4) | **paired d h-end (aero on - 3-state)** | -0.16 [-0.69, +0.37] | no significant difference | | |
| outage_brake_release | 30 s (#1) | 3-state | 5.71 | 5.73 | 0.355 | 0.371 |
| outage_brake_release | 30 s (#1) | 4-state aero off | 5.71 | 5.73 | 0.355 | 0.371 |
| outage_brake_release | 30 s (#1) | 4-state aero on | 2.64 | 3.30 | 0.141 | 0.363 |
| outage_brake_release | 30 s (#1) | **paired d h-end (aero on - 3-state)** | -3.06 [-5.24, -0.88] | aero HELPS | | |
| outage_airmass_change | 30 s (#1) | 3-state | 3.41 | 3.41 | 0.191 | 0.225 |
| outage_airmass_change | 30 s (#1) | 4-state aero off | 3.40 | 3.41 | 0.191 | 0.225 |
| outage_airmass_change | 30 s (#1) | 4-state aero on | 31.36 | 31.36 | 1.826 | 1.832 |
| outage_airmass_change | 30 s (#1) | **paired d h-end (aero on - 3-state)** | +27.96 [+25.44, +30.47] | aero HURTS | | |
