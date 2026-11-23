# Kinematic Vertical Estimator and Experimental Air-Mass Model (Milestone 9)

**Status:**
- Implemented, host-tested and benchmarked on **synthetic** flights only.
- **Not** wired into the firmware task. The Milestone 4 estimator (`VerticalNavigationEstimator`, state `[h, vz, az]`) still drives `NavigationEstimate`, so the safety, crash and BLE consumers are unchanged.
- The aerodynamic correction is behind a feature flag that is **off by default**.

**Data:** every result below comes from simulation. The earlier real-flight audit referred to in the request is not in this repository. Its conclusion — no statistically conclusive aerodynamic benefit on real flights — still stands; nothing here overturns it.

---

## 1. What was built

| Part | File |
|---|---|
| Process models (3- and 4-state), sink polar | `Components/Algorithms/Navigation/Kinematic/KinematicVerticalModel.hpp` |
| Estimator `KinematicVerticalEstimator<3|4>` on the existing `UnscentedKalmanFilter<N>` engine | `Components/Algorithms/Navigation/Kinematic/KinematicVerticalEstimator.hpp` |
| Independent double-precision linear KF (Van Loan discretisation) | `Tests/sim/LinearKalmanReferenceN.hpp` |
| Independent 3-DoF paraglider + sensor simulator | `Tests/sim/GliderFlightSimulator.hpp`, `Tests/sim/GliderScenarios.hpp` |
| Runner / metrics (truth used only after estimation) | `Tests/sim/KinematicRunner.hpp` |
| Unit tests (13) | `Tests/unit/test_kinematic_vertical.cpp` |
| Benchmark + SVG plots | `Tools/vertical_bench/` → `Docs/vertical_benchmark/` |

Reused, not duplicated:
- the UKF engine (the template is unchanged);
- `NavMath`, `TimeBase` and the test framework.

**Not changed:**
- the M4 estimator;
- the safety, crash and emergency modules;
- the sensor drivers;
- the board / PCB configuration;
- the CubeMX project.

## 2. Phase 1: kinematic baseline, x = [h, v, b]

- **h**: altitude in the barometric frame (relative to the take-off reference).
- **v**: vertical velocity (up).
- **b**: *effective* vertical accelerometer bias. This is the sensor bias plus the mean attitude-error leakage; it is what the estimator can actually observe.

**Input:** the gravity-corrected vertical acceleration `a_m` from Madgwick, held over each interval (zero-order hold). The true acceleration is `a = a_m − b − n_a`.

**Discrete transition** over a variable `dt`:

```
h⁺ = h + v·dt + (a_m − b)·dt²/2
v⁺ = v + (a_m − b)·dt
b⁺ = b
F = [1 dt −dt²/2; 0 1 −dt; 0 0 1],   G = [dt²/2, dt, 0]ᵀ
```

**Process noise** is the exact integral `Q = ∫₀^dt F(s) G_c Q_c G_cᵀ F(s)ᵀ ds`. It has two sources:

- **Accelerometer white noise**, PSD `q_a` (m²/s³). It enters like `a_m`, through the column `[s²/2, s, 0]`:
  `Q_a = q_a [dt³/3 dt²/2 0; dt²/2 dt 0; 0 0 0]`
- **Bias random walk**, PSD `q_b` (m²/s⁵). It enters through `−b`, via the column `[−s²/2, −s, 1]`:
  `Q_b = q_b [dt⁵/20 dt⁴/8 −dt³/6; dt⁴/8 dt³/3 −dt²/2; −dt³/6 −dt²/2 dt]`

**No valid accelerometer input** (gap or invalid sample): the model assumes zero true acceleration, so b no longer drives h or v. F then has no b column, `q_a` is replaced by the larger `q_noInput`, and Q keeps only `q_b` on b. The independent reference found that the first version still coupled `q_b` into h and v in this mode; that bug was fixed.

**Measurement noise R** (scalar updates, NIS-gated with a χ² 1-dof gate):

| Measurement | Model | R | Gate |
|---|---|---|---|
| Barometer | z = h | 0.7² m² | NIS 16 |
| GNSS height | z = h + c | max(vAcc, 2.5 m)² | NIS 16 |
| GNSS vertical velocity | z = v | max(sAcc, 0.15 m/s)² | NIS 16 |

After 25 consecutive barometer rejections, the h variance is inflated by ν² (re-anchoring, counted).

**Noise values used:** `q_a = 0.05`, `q_noInput = 2.0`, `q_b = 1e-4`. These are starting points chosen by reasoning, not tuned on flight data.

**Asynchrony and time:**
- Each sample is applied at its own timestamp, after predicting there in steps of at most 50 ms.
- A sample up to 30 ms older than the filter time is applied at the filter time. Older samples are rejected and counted.
- Times are wrap-safe uint32 milliseconds (tested across the 2³² wrap).

**Altitude references:**
- h stays in the barometric frame.
- The MSL offset `c = mean(GNSS − h)` is learned from the first 20 fixes while σ_h ≤ 2 m, then **frozen**. A frozen offset lets GNSS bound slow barometric weather drift; an adapting offset would absorb it.
- `rebaseBaro(Δ)` shifts h and c together when preprocessing re-zeroes the barometer.

**Validity:**
- Non-finite values, invalid flags and non-positive sigmas are rejected and counted.
- An invalid config disables the estimator.
- A numerical fault clears the filter, which re-initialises on the next valid barometer sample.

**UKF vs linear KF:**
- The reference shares no code: it discretises the continuous model numerically (Van Loan matrix exponential) in double precision and uses the Joseph-form update.
- Over 600 random variable steps, including no-input periods and barometer, GNSS-velocity and pseudo updates:
  - 3-state: maximum relative state difference 8.5e-5, maximum normalised covariance difference 2.4e-4;
  - 4-state: 3.1e-5 and 2.1e-4.
  These are float-rounding differences.
- The closed-form F, G and Q match Van Loan to < 1e-4 relative for every dt from 1 ms to 1 s.
- That check exposed float cancellation in `1 − φ²` at 1 ms, now computed as `−expm1(−2dt/τ)`.

## 3. Phase 2: experimental air-mass state, x = [h, v, b, w]

**w** is the vertical velocity of the air mass (thermal / sink). It follows a first-order Gauss–Markov process:

```
w⁺ = φ w,   φ = e^(−dt/τ_w),   Q_ww = σ_w² (1 − φ²)       σ_w = 1.5 m/s, τ_w = 30 s
```

**w is not observable on its own:**
- w appears in neither h⁺ nor v⁺, so the barometer, GNSS height and GNSS velocity cannot see it.
- The observability matrix (test `kin_observability_air_mass_needs_the_pseudo_measurement`) has rank 3 for barometer, and rank 3 for barometer + GNSS velocity. Only with the pseudo-measurement does it reach rank 4.
- With the flag off, w never leaves 0 (max |w| 5.6e-16), σ_w stays at its prior, and h, v and b reproduce the 3-state filter to < 1e-4.

**Aerodynamic pseudo-measurement** (`aeroPseudoEnabled`, default **false**):

```
z = −sink(φ) = −s₀ / cos(φ)^1.5,   h(x) = v − w   (air-relative vertical speed),   R = 0.7² (m/s)²
```

`s₀ = 1.1 m/s` is a placeholder for a typical trim sink. It is **not** the actual wing's polar.

**Gating:** the pseudo-measurement is used only when
- the glider is airborne;
- the attitude is valid and recent (≤ 200 ms);
- |bank| ≤ 40°;
- |a_m − b| ≤ 1.5 m/s² (quasi-steady flight);
- at most once per second;
- and it passes NIS ≤ 9.

**Correlation:** the polar error is **not white**. In the brake-change flight it has a lag-1 (1 s) autocorrelation of 0.77, against a white-noise 95% band of ±0.14, and a mean of +0.14 m/s. This is why the pseudo-measurement is weak (large R, low rate) and NIS-gated, and why it is not trusted as an independent observation.

**The original constant-CL 2D aerodynamic model was not restored.** The polar exists only as this weak, gated pseudo-measurement.

## 4. Phase 3: desktop verification

**Simulator (independent of the estimator):**
- 3-DoF point-mass glider with lift and drag. CL depends on the brake (`CL_trim + 0.36·brake`, extra brake drag), with a 1 s CL lag and a 1.5 s roll response.
- Spatial Gaussian thermals placed under the actual turn circle, with an 8 s entry.
- Downdrafts, and second-order smooth turbulence.
- RK4 at 1 ms in double precision.

**Sensors:**
- **Accelerometer:** truth + bias (constant + random walk) + 0.15 m/s² noise + attitude-error leakage of the turn centripetal acceleration (`g·tanφ·δ`, δ Gauss–Markov 0.7° straight, 2° in turns) − g·δ²/2.
- **Barometer:** weather drift 0.005 m/s + correlated airflow error σ 0.3 m + 0.25 m noise.
- **GNSS:** correlated height error + noise, vertical velocity noise.
- **Bank estimate:** truth + attitude error + noise.
- **Dropouts.**

**Configurations:** three, on **identical** sensor data. 13 scenarios × 10 seeds. Statistics start after a 30 s warm-up.

**No ground-truth leakage:**
- The estimator receives only sensor events and sample times.
- Truth is read only in `metrics()`.
- A test destroys the truth, re-runs on a deep copy of the events, and gets bit-identical output.

**Full tables:** `Docs/vertical_benchmark/summary.md` (means, paired CIs, outages), `metrics.csv` (per seed), `outages.csv`. The plots are `plot_*.svg`.

### 4.1 With sensors available (mean over 10 seeds, 3-state)

| Scenario | h RMSE (m) | h P95 | h bias | v RMSE (m/s) | v P95 | NEES(h,v) |
|---|---|---|---|---|---|---|
| steady_glide | 0.76 | 1.32 | +0.65 | 0.074 | 0.145 | 77 |
| thermal | 0.76 | 1.32 | +0.65 | 0.101 | 0.203 | 77 |
| turns | 0.76 | 1.31 | +0.65 | 0.109 | 0.216 | 77 |
| attitude_error (2° / 6°) | 0.76 | 1.32 | +0.64 | 0.274 | 0.539 | 79 |
| baro_drift (3 m/min) | 7.31 | 11.58 | +6.61 | 0.135 | 0.270 | 7045 |
| mixed | 3.63 | 5.86 | +3.26 | 0.142 | 0.311 | 1717 |

The 4-state filter with the aero correction off gives identical h and v.

**Aero on vs 3-state** (paired 95% CI): every difference is below 0.002 m in h RMSE and 0.002 m/s in v RMSE, which is far below any practical threshold. **No measurable benefit while barometer or GNSS data are available.**

**Altitude bias and NEES:**
- The ≈ +0.65 m altitude bias, and NEES ≈ 77 instead of 2, come from barometer errors that are **correlated in time** (weather drift, airflow error) but modelled as white. The filter is over-confident in altitude.
- Under matched conditions (white barometer noise only), NEES(h,v) = 1.23 and NIS(baro) = 0.74, so the filter mathematics are consistent. **The inconsistency is a model gap: there is no barometer-bias state.**
- The frozen GNSS offset only partly corrects fast drift: 7.3 m RMSE in the 3 m/min case.

**Bias convergence:** with a 0.20 m/s² bias, the worst |b error| over 3 seeds was 0.006 m/s² at 60 s and 0.002 at 240 s.

### 4.2 Outages: barometer AND GNSS lost (mean over 10 seeds)

| Scenario / outage | 3-state h-end (m) | aero on h-end (m) | 3-state v-end (m/s) | aero on v-end | Paired Δh-end [95% CI] |
|---|---|---|---|---|---|
| outages, 5 s | 0.38 | 0.50 | 0.064 | 0.100 | +0.12 [−0.07, +0.31]: n.s. |
| outages, 10 s | 1.11 | 0.87 | 0.136 | 0.100 | −0.24 [−0.44, −0.03] |
| outages, 30 s (in a 35° thermal turn) | 44.7 | 25.1 | 2.93 | 1.22 | −19.6 [−38.7, −0.6]: helps |
| outages, 10 s (brakes on) | 2.32 | 2.16 | 0.314 | 0.240 | −0.16 [−0.69, +0.37]: n.s. |
| outage_brake_release, 30 s | 5.71 | 2.64 | 0.355 | 0.141 | −3.06 [−5.24, −0.88]: helps |
| **outage_airmass_change, 30 s** | **3.41** | **31.4** | **0.191** | **1.83** | **+28.0 [+25.4, +30.5]: HURTS** |

The 4-state filter with the aero correction off equals the 3-state filter in every outage.

## 5. Phase 4: where the aerodynamic model helps, hurts, or does nothing

**Mechanism.** The pseudo-measurement does not observe the air mass. It ties `v − w` to the polar.
- With the barometer present, h and v are already well determined. The pseudo then only estimates w (w RMSE 0.35 vs 1.46 m/s in the thermal) and leaves h and v practically unchanged.
- During an outage, w keeps its last value (τ_w = 30 s), so the pseudo becomes a **velocity anchor**: `v ≈ w_last − sink(φ)`.

**Helps (synthetic):**
- Long outages while the air mass stays the same, especially in turns. There, dead reckoning suffers from attitude-error leakage (g·tan35° × 2° ≈ 0.24 m/s²).
- A 30 s outage in a steady thermal: 44.7 → 25.1 m.

**Hurts (synthetic):**
- An outage during which the air mass changes, here a downdraft entering. The anchor holds the old w, so the velocity error is the full change in w.
- 3.4 → 31.4 m in 30 s: about 9× worse than pure inertial propagation in straight flight.
- An outage is exactly when nothing can detect this.

**No measurable benefit:** every scenario where the barometer or GNSS is available, which is ordinary flight.

**Recommendation:**
1. **Use the 3-state kinematic baseline** as the candidate replacement for the M4 `[h, vz, az]` model. It treats the accelerometer correctly as an input with an estimated bias, matches its linear reference exactly, and converges the bias quickly. Before switching production, run it against the M4 estimator on **real flight logs**, and add a barometer-bias (or correlated barometer error) state to fix the altitude over-confidence (NEES ≈ 77).
2. **Keep the aerodynamic correction disabled.** Its only benefit appears in long sensor outages under constant air mass, and the same mechanism can be dangerously wrong when the air mass changes. That trade-off cannot be judged from synthetic data, the polar is a placeholder, and the earlier real-flight audit found no conclusive benefit.
3. If it is ever revisited:
   - fit the polar to the actual wing;
   - add brake / speed-bar inputs;
   - limit how long w may anchor v after the last barometer or GNSS update (or inflate σ_w during outages);
   - re-evaluate on real flights with paired statistics.

**Not claimed:** that the aerodynamic model works, that any number here transfers to real flight, or that the simulator's attitude-error and air-mass models are realistic beyond "plausible and independent".

## 6. Firmware compatibility
- Header-only, float, no heap, no exceptions. Its only dependencies are the existing `UnscentedKalmanFilter<N>`, `NavMath` and `TimeBase`.
- Strict `arm-none-eabi-g++` (Cortex-M7, hard float, `-Wall -Wextra -Wshadow -Wpedantic -Wdouble-promotion`): 0 warnings.
- Object size: 1.0 KB static RAM for one 3-state plus one 4-state instance (480 B + 536 B).
- Largest stack frame: `UKF<4>::predict` at 648 B, measured with `-fstack-usage`.
- Not yet instantiated in any task. Production use would mean wiring it in `SensorProcessingTask` behind a configuration switch, and an output adapter to `NavigationEstimate` that keeps its fields and meanings.

## 7. How to reproduce
```sh
sh Tests/run_host_tests.sh                               # includes the 13 kin_* tests
sh Tools/vertical_bench/run.sh Docs/vertical_benchmark 10 # benchmark + SVG plots (≈ 15 s)
```

## 8. What remains unvalidated
- Any real-flight performance, the sensor-noise values, and the Q/R tuning.
- The attitude-error model (Madgwick behaviour in turns), the air-mass and turbulence models, and the sink polar.
- GNSS latency (samples are time-stamped at measurement time in the simulation), and barometer-reference changes during flight.
- On-target CPU time: not measured. Estimated at a few μs per prediction step at 480 MHz.
- Integration into the firmware task and `NavigationEstimate`.
