# Milestone 10: Estimator validation report

Branch `research/m10-estimator-comparison`. Research only: the production estimator, the production
warning thresholds, Android, BLE and the backend are unchanged. **All evidence in this report is from a
host PC and synthetic data. Nothing here is a hardware or flight validation, and no timing in this report
was measured on the STM32H743.**

Companion documents: `M10_ESTIMATOR_MATHEMATICS.md` (derivations), `M10_ESTIMATOR_RESEARCH_REPORT.md`
(findings and decision), `estimator_benchmark/README.md` (data files and reproduction).

## 1. What was validated

| Layer | Evidence | Result |
|---|---|---|
| Mathematics | 21 host unit tests (`Tests/unit/test_m10_estimators.cpp`), ASan/UBSan, `-Werror` | all pass |
| Independent implementation | NumPy/SciPy reference (`Tools/m10_bench/reference/m10_reference.py`) | all checks pass |
| Simulator | specific-force identity and truth independence tests | pass |
| Estimator performance | held-out Monte Carlo, 40 scenarios x 100 seeds, 10 candidates | §6 |
| Delayed measurements | timing set, 5 scenarios x 50 seeds, 4 front-end policies | §7 |
| Redundant sensors | production preprocessing + voter, 8 scenarios x 50 seeds | §8 |
| Sensitivity | bank-angle, noise-level and accelerometer-bias sweeps, 50 seeds each | §9 |
| Safety replay | production thresholds, unchanged, vs a truth-driven oracle | §10 |
| Computation | host timing, arm-none-eabi build (size, stack), analytical counts | §11 |
| Regression | full host suite (`sh Tests/run_host_tests.sh`) | §12 |

## 2. Fairness rules

1. **Identical inputs.** One simulated sensor stream per (scenario, seed) is turned into one sequence of
   production `SensorFrame`s. Every candidate consumes the same frames in the same order (`Tests/sim/M10Evaluate.hpp`).
2. **No truth leakage.** Estimators see only sensor frames. Truth is used only for scoring and for the
   safety oracle. Initial states come from the estimators' own initialisation (stationary averaging, first
   GNSS fixes), never from truth.
3. **Independent simulator.** `Tests/sim/M10Simulator.hpp` integrates a 3D trajectory (bank, pitch, yaw,
   wind, turbulence, pendulum, terrain) and produces accelerometer output as f_body = Rᵀ(a_w − g), with
   R = R_ENU←FRD, plus gyro, barometer, magnetometer, GNSS and LiDAR models with biases, drifts, correlated
   errors, saturations, delays and dropouts. The estimators share no code with it; test
   `m10_simulator_truth_is_independent_of_sensor_error_settings` checks that sensor error settings leave
   the truth unchanged bit for bit.
4. **Seed separation.** Development seeds 1–99, tuning seeds 1000–1009, held-out seeds 5000–5099.
   Parameters were frozen (`estimator_benchmark/tuning/frozen_parameters.json`) before any held-out seed
   was run. No parameter was changed after the held-out results were seen.
5. **Unchanged baselines.** A is the production code compiled from `Components/`; B is the Milestone 9
   estimator with the aero pseudo-measurement off. Neither was retuned.
6. **Main comparison policy.** In the main set every candidate stamps a sample at delivery
   (`TagAtDelivery`), which is how the production firmware behaves today. Acquisition-time handling is
   studied separately in the timing set (§7) so that it does not mix into the estimator comparison.

## 3. Tuning protocol

Tuning used scenarios S02, S05, S11, S18, S19 and S24 on seeds 1000–1009 only, in two rounds:

* Round 1 (one-at-a-time grids): C qba; C/E barometer-bias walk qbp; D/E accelerometer noise qAcc,
  accelerometer-bias walk qBa, magnetometer sigma.
* Round 2: joint grid of qbp × GNSS-height sigma floor for C and E, because round 1 showed the two interact.

Selection rules: minimum mean h_rmse for qbp and the GNSS-height floor, minimum mean v_rmse for qAcc,
qBa and qba, minimum mean yaw RMSE for the magnetometer sigma. Frozen values:

| Parameter | C | D | E |
|---|---|---|---|
| accel-bias walk | qba 1e-5 | qBa 1e-6 | qBa 1e-6 |
| baro-bias walk | qbp 2.5e-5 | – | qBp 2.5e-5 |
| GNSS height sigma floor | 20 m | – | 20 m |
| accel noise qAcc | – | 0.08 | 0.08 |
| magnetometer sigma | – | 0.2 rad | 0.2 rad |

The GNSS-height floor (20 m) and qbp (2.5e-5) sit at or near the edge of the grid. The top of the round-2
table differs by less than 0.01 m, which is noise level, so the edge position is not hiding a better value
inside the tested range. It does mean C and E were tuned towards trusting the barometer for short-term
altitude and using GNSS only as a slow datum. Raw tables: `estimator_benchmark/tuning/`.

## 4. Mathematical verification (unit tests)

All 21 tests pass in the host suite with AddressSanitizer and UndefinedBehaviorSanitizer.

| Test | What it proves |
|---|---|
| `m10_lkf_exact_discretisation_matches_van_loan_double` | C's closed-form Φ and Qd (with bias cross terms) equal the Van Loan matrix exponential |
| `m10_lkf_observability_ranks_match_theory` | rank 3 with baro only, 4 with baro + GNSS height, 3 with baro + GNSS velocity, 2 with GNSS velocity only |
| `m10_joseph_scalar_update_equals_standard_form_when_well_conditioned` | Joseph update equals (I−KH)P when conditioning is good |
| `m10_lkf_long_random_run_keeps_covariance_symmetric_psd_finite` | covariance stays symmetric, PSD and finite over a long random run |
| `m10_lkf_estimates_accel_and_baro_bias_and_aligns_datum` | biases converge and the MSL datum aligns |
| `m10_lkf_initialisation_sensitivity_converges_from_different_starts` | converges from wrong initial states |
| `m10_lkf_float_and_double_agree` | float build tracks the double build |
| `m10_enu_frd_conventions_and_euler_round_trip` | frame conventions, Euler and quaternion round trips |
| `m10_coordinated_turn_specific_force_and_strapdown` | strapdown integrates a coordinated turn correctly |
| `m10_eskf_analytic_jacobian_matches_numerical` | D/E error-state Jacobian equals finite differences of the nominal model |
| `m10_eskf_discrete_qd_close_to_van_loan` | D/E second-order Φ and trapezoidal Qd agree with Van Loan within 20·dt³ |
| `m10_eskf_stationary_gravity_holds_level_and_zero_velocity` | static gravity alone keeps the filter level and still |
| `m10_eskf_injection_and_reset_jacobian` | error injection and covariance reset Jacobian G = I − ½[δθ×] |
| `m10_eskf_heading_only_magnetometer_cannot_change_roll_or_pitch` | the heading-only magnetometer update does not touch roll or pitch |
| `m10_eskf_float_and_double_agree_on_stationary_run` | float ESKF tracks the double ESKF |
| `m10_frontend_rejects_duplicates_out_of_order_and_future_stamps` | front-end input hygiene |
| `m10_frontend_clock_wraparound_is_transparent` | 32-bit millisecond wrap is handled |
| `m10_frontend_replay_reproduces_in_order_processing_exactly` | replay of a late sample gives the same result as in-order processing |
| `m10_frontend_replay_window_is_bounded` | replay work is bounded (at most 3 replays per frame) |
| `m10_simulator_specific_force_is_rotated_kinematic_acceleration_minus_gravity` | simulator obeys f_body = Rᵀ(a_w − g) |
| `m10_simulator_truth_is_independent_of_sensor_error_settings` | sensor errors cannot change the truth |

## 5. Independent NumPy/SciPy reference

`Tools/m10_bench/reference/m10_reference.py` re-implements C and the ESKF linearisation from the
mathematics document, without reading the C++ code. Output: `estimator_benchmark/reference_check.json`.

| Check | Result |
|---|---|
| C: closed-form Φ/Qd vs `scipy.linalg.expm` Van Loan | Φ exact, Qd relative error 2.2e-16 |
| C: replay of a 32 963-event C++ trace (S02, seed 1, double precision) | state error 3.8e-13, covariance error 6.5e-15, 0 accept/reject mismatches |
| ESKF: analytic Jacobian vs numerical | max relative error 7.1e-5 |
| ESKF: Qd vs Van Loan, dt = 1/5/10/50 ms | Qd relative error 1.7e-7 / 4.2e-6 / 1.7e-5 / 4.2e-4 |
| LKF observability ranks | baro 3, baro+GNSS height 4, baro+GNSS velocity 3, GNSS velocity 2 |
| ESKF-15 observability (20 s, linearised) | straight 11 (13 with magnetometer), turning 12 (13 with magnetometer) of 15 |

Without manoeuvres the yaw angle and the horizontal accelerometer biases cannot be separated from tilt;
a turn adds one direction and the magnetometer two (mathematics document §4.9). The body-axis
accelerometer bias of D/E is therefore only weakly observable in straight flight, which shows in the
`ba_body_rmse` results.

## 6. Held-out results: main set (40 scenarios x 100 seeds x 10 candidates)

4 000 held-out trials, 3.53 million metric rows. Each candidate is scored against the simulator truth.
"Pooled" numbers are the mean over the category's scenarios of the per-scenario mean. Paired differences
are computed per seed (same scenario, same seed, same sensor stream) and carry 95 % Student-t intervals;
all are in `estimator_benchmark/paired_differences_pooled.csv` and `..._by_scenario.csv`.

Definitions: `h_rmse` is relative altitude (height above the take-off point, the quantity the warnings
use); `hmsl_rmse` is absolute (MSL) altitude, which A does not estimate; `v_rmse` is vertical velocity;
`rot_rmse_deg` is the full 3D attitude error angle; `v_p99` is the 99th percentile of |vertical velocity
error|; `nees_hv` is the normalised estimation error squared of [h, vz] (ideal value 2).

### 6.1 Pooled means

| Metric | A | B | C | D | E |
|---|---|---|---|---|---|
| h_rmse, all (m) | 0.972 | 0.989 | 1.480 | **0.958** | 1.453 |
| h_rmse, nominal (m) | 0.395 | 0.372 | 1.198 | **0.372** | 1.201 |
| hmsl_rmse, all (m) | – | 3.188 | 2.238 | 3.164 | **2.214** |
| v_rmse, all (m/s) | 0.229 | 0.135 | 0.136 | **0.116** | **0.116** |
| v_rmse in turns, all (m/s) | 0.288 | 0.181 | 0.183 | **0.142** | **0.142** |
| v_p99, all (m/s) | 0.680 | 0.386 | 0.389 | **0.324** | **0.324** |
| attitude rot_rmse, nominal (deg) | 4.38 | 4.38 | 4.38 | **2.20** | **2.20** |
| attitude rot_rmse, sensor (deg) | 6.70* | 6.70* | 6.70* | 9.25 | 9.25 |
| attitude rot_rmse, outage (deg) | **8.09** | 8.11 | 8.12 | 10.39 | 10.39 |
| nees_hv, nominal (ideal 2) | 14.5 | 14.4 | 7.9 | 1 259 | **7.4** |
| nees_hv, sensor | 1 508 | 1 486 | 21.7 | 2 911 | **21.4** |
| availability, outage | 0.955 | 0.986 | **0.990** | 0.984 | 0.984 |
| numerical faults | 0 | 0 | 0 | 0 | 0 |

\* A, B and C share the production Madgwick filter, so their attitude is identical. In S15 (correlated
vibration) and S40 (mixed worst case) Madgwick declares itself invalid for the whole flight on every seed
(`att_valid_frac` = 0) and outputs no attitude, so those two scenarios are missing from the A–C attitude
means; D/E produce attitude there (about 3°). Comparing only scenarios where both have an output, D/E
are better in 31 of 38 scenarios.

### 6.2 Paired differences (all 40 scenarios, 100 seeds)

| Comparison | h_rmse (m) | hmsl_rmse (m) | v_rmse (m/s) | v_rmse turns (m/s) | rot_rmse (deg) |
|---|---|---|---|---|---|
| B − A | +0.017 [+0.012, +0.023] | – | −0.095 [−0.098, −0.092] | −0.108 [−0.112, −0.103] | +0.004 |
| C − A | +0.508 [+0.411, +0.605] | – | −0.094 [−0.097, −0.091] | −0.106 [−0.111, −0.101] | +0.005 |
| D − A | −0.013 [−0.017, −0.010] | – | −0.113 [−0.116, −0.110] | −0.147 [−0.151, −0.143] | +0.56 [+0.43, +0.70] |
| E − A | +0.482 [+0.384, +0.579] | – | −0.113 [−0.116, −0.110] | −0.147 [−0.151, −0.143] | +0.56 [+0.43, +0.70] |
| C − B | +0.491 [+0.395, +0.586] | −0.950 [−1.279, −0.620] | +0.001 [+0.001, +0.002] | +0.002 | +0.001 |
| D − B | −0.031 [−0.034, −0.027] | −0.024 [−0.073, +0.026] | −0.018 [−0.019, −0.017] | −0.039 [−0.042, −0.036] | +0.56 |
| D − C | −0.521 [−0.618, −0.425] | +0.926 [+0.586, +1.266] | −0.019 [−0.021, −0.018] | −0.041 [−0.045, −0.038] | +0.56 |
| E − D | +0.495 [+0.398, +0.592] | −0.950 [−1.292, −0.609] | 0.000 | 0.000 | 0.000 |
| E − C | −0.026 [−0.031, −0.021] | −0.025 [−0.030, −0.019] | −0.019 [−0.021, −0.018] | −0.041 [−0.045, −0.038] | +0.56 |

Negative is better for the first candidate. Intervals are 95 % paired t intervals over 100 seeds.

### 6.3 What drives the differences

* **Vertical velocity.** Every experimental candidate beats production A, most in manoeuvres (nominal
  category: B −0.224, D/E −0.246 m/s). The largest single gap is S08 rapid roll/pitch transitions
  (A 1.93 m/s vs D/E 0.31) and S07 pendulum oscillation (A 0.56 vs D/E 0.13). D/E beat B/C by a further
  0.019 m/s overall and 0.041 m/s in turns, because they use full 3D specific force with their own
  attitude instead of Madgwick-gravity-compensated vertical acceleration.
* **Relative altitude.** A, B and D are within 0.03 m of each other. C and E are 0.5 m worse overall and
  0.8 m worse in nominal flight. The cause is the barometer-bias state: with the frozen tuning it lets the
  correlated GNSS height error (σ ≈ 6 m, τ ≈ 20 s in the simulator) leak into the short-term altitude. The
  ablation C_noBp removes the state and returns to B's relative altitude (C − C_noBp = +0.49 m).
  The same state is what makes C/E better when the barometer itself is wrong: S20 common-mode +15 m step
  (8.8 vs 11.7 m), S19 pressure drift (1.72 vs 2.83 m), S32 interference + drift (2.29 vs 3.99 m), S40
  (2.75 vs 3.15 m).
* **Absolute altitude.** C/E are about 0.95 m better than B/D in MSL altitude, in every category.
* **Attitude.** D/E are better in nominal (−2.17°), timing (−1.36°) and safety (−0.47°) scenarios and
  much better in turns (bank sweep: 1.4–3.0° vs 4.4–6.3°). They are worse in three sensor/outage
  scenarios that dominate the category means: S16 accelerometer/gyro saturation (81° vs 15.9°), S27
  IMU data loss (42.6° vs 24.5°) and S23 magnetometer disturbance (11.8° vs 8.9°). Without those three,
  D/E are better in every category (sensor 2.39° vs 5.56°, outage 3.95° vs 4.80°). D/E do flag the
  saturation periods as invalid (`att_valid_frac` 0.60 in S16), but the attitude they carry through
  saturation is badly wrong and takes long to recover.
* **Horizontal GNSS matters for D/E.** D_vert/E_vert (GNSS height and vertical velocity only) lose
  attitude: rot_rmse 13.3° pooled vs 5.85°, 29.8° in the outage category. Without horizontal aiding the
  yaw and tilt are only weakly observable.
* **Consistency.** C and E have the most consistent vertical covariance (NEES 7–22 against an ideal of 2,
  so still somewhat over-confident). D is badly over-confident (NEES ≈ 1 260 nominal) because without a
  barometer-bias state it treats the barometer-to-GNSS datum offset as known; C_noBp shows the same
  (≈ 1 350). A and B are reasonable in nominal flight (≈ 14) but over-confident by two to three orders of
  magnitude when the barometer is biased (sensor category ≈ 1 500).
* **Ablations.** Accelerometer-bias estimation matters in outages: C_noBa is 0.44 m worse in relative
  altitude and 0.05 m/s worse in velocity in the outage category, and degrades sharply with large biases
  (§9). B's GNSS-height input has a negligible effect (≤ 0.06 m).

### 6.4 Outages and recovery (from `summary_main.csv`, `out*` metrics)

| Event | A h error at end (m) | B | C | D | E |
|---|---|---|---|---|---|
| S24 GNSS 30 s | 1.27 | 1.28 | 1.44 | 1.27 | 1.44 |
| S24 GNSS 60 s | 2.39 | 2.39 | 2.09 | 2.39 | 2.09 |
| S25 baro 10 s | 0.43 | 0.97 | 1.12 | **0.40** | 1.12 |
| S25 baro 30 s | no output | 2.61 | 1.52 | **0.72** | 1.53 |
| S26 GNSS + baro 10 s | 3.77 | 0.92 | 1.21 | **0.84** | 1.21 |

A becomes unavailable during the 30 s barometer outage; D coasts best through barometer loss because
its 3D GNSS velocity keeps the vertical channel aided. C/E take 5–9 s to re-meet the recovery criterion
(|h error| < 2 m and |v error| < 0.3 m/s for 2 s) after a 10–30 s GNSS gap, because the datum re-aligns
after GNSS returns; the others recover in under 0.5 s. In S40 after a 30 s GNSS gap, D recovers in 6.4 s,
E 12.8 s, A 16.1 s, B 16.6 s, C 24.6 s.

## 7. Delayed measurements (timing set: S02, S24, S28, S29, S30 x 50 seeds)

| Policy | C v_rmse S29 (GNSS delay) | E v_rmse S29 | E rot_rmse S29 (deg) | E v_rmse S28 (async) |
|---|---|---|---|---|
| deliv (tag at delivery, main comparison) | 0.102 | 0.094 | 3.58 | 0.089 |
| atTf (acquisition stamp, applied at filter time) | 0.101 | 0.093 | 3.52 | 0.089 |
| extrap (late sample extrapolated) | 0.104 | **0.088** | **2.17** | **0.088** |
| replay (bounded state replay) | 0.113 | 0.105 | **2.17** | 0.091 |

* For C (vertical only) the policy makes no material difference: GNSS delays of 50–250 ms are small
  against a vertical channel driven by the barometer.
* For E, handling the GNSS delay matters for attitude: extrapolation and replay both cut the S29 attitude
  error from 3.6° to 2.2°. Extrapolation also gives the best velocity; replay is slightly worse in
  velocity (0.105 vs 0.088 m/s) while costing 22 KB of RAM. The replay implementation reproduces
  in-order processing exactly in the unit test, so this is not a bookkeeping error; the cause of the
  velocity gap was not isolated, and nothing was re-tuned because tuning against held-out results is not
  allowed.
* B's own acquisition tagging (`B_m9_acq300`) changes nothing measurable.
* No candidate lost availability in S30 (jitter, drops, duplicates, out-of-order, clock wrap).

## 8. Redundant sensors through the production voter (50 seeds)

Three simulated IMUs and two barometers go through the production `PreprocessingPipeline`
(validation, calibration, alignment, `RedundancyVoter`), driven by the same M10 truth. Faults are injected
60 s into S05 (turning flight).

| Scenario | A h / v / rot | B | C | D | E |
|---|---|---|---|---|---|
| R01_S05 no fault | 6.75 / 0.121 / 4.1 | 6.75 / 0.102 / 4.1 | 3.87 / 0.102 / 4.1 | 6.75 / **0.066** / **1.6** | **3.86** / **0.066** / **1.6** |
| RF1 IMU1 accel +3 m/s² | 6.75 / 0.121 / 4.1 | 6.75 / 0.103 / 4.1 | 3.87 / 0.103 / 4.1 | 6.75 / **0.066** / **1.6** | **3.86** / **0.066** / **1.6** |
| RF2 IMU2 gyro +0.05 rad/s | 6.75 / 0.123 / 59.9 | 6.75 / 0.310 / 59.9 | 3.88 / 0.314 / 59.9 | 6.75 / **0.081** / **5.4** | **3.86** / **0.081** / **5.4** |
| RF3 baro0 +300 Pa | 1.01† / 0.115 / 4.0 | 3.30 / 0.115 / 4.1 | 2.09 / 0.114 / 4.1 | **2.02** / **0.078** / **1.6** | 2.09 / **0.078** / **1.6** |
| RF4 IMU0 NaN | 6.75 / 0.122 / 4.1 | 6.75 / 0.101 / 4.1 | 3.87 / 0.101 / 4.1 | 6.75 / **0.066** / **1.6** | **3.86** / **0.066** / **1.6** |

(h_rmse m / v_rmse m/s / rot_rmse deg.) † A is available only 22 % of the time in RF3, and the error is
scored only while it is available.

* The fault-free relative altitude is worse than in the single-sensor set (3.7–6.8 m for A/B/D) because the
  production pipeline converts pressure to altitude with the standard-atmosphere scale, which is 3.5 % off
  at the simulated 1 500 m site. C/E absorb part of this through the barometer-bias state. This is a
  pre-existing production modelling error that the redundant path exposes, not an estimator defect.
* RF2 is the important case: a gyro bias step on one of three IMUs is not rejected by the voter and
  drives Madgwick to a 60° attitude error, which also ruins B/C vertical velocity (0.31 m/s). D/E
  estimate the gyro bias and stay at 5.4°. A's vertical velocity is not affected (0.123 m/s); why A is
  less sensitive to the Madgwick error than B/C was not investigated.
* RF3: A drops to 22 % availability; the other candidates stay available.
* RF1 and RF4 are handled by the voter for every candidate.

## 9. Sensitivity sweeps (50 seeds each)

* **Bank angle (SB10–SB60, one sustained turn).** D/E attitude stays 1.4–3.0° across all bank angles; the
  Madgwick candidates are 4.4–6.3°. D/E vertical velocity grows from 0.084 to 0.126 m/s at 60°; B/C grow
  from 0.092 to 0.193 and A from 0.146 to 0.243. Relative altitude is flat for every candidate.
* **Noise level (0.5x / 1x / 2.5x on S02, S05, S10).** All candidates scale roughly linearly; rankings do
  not change. C/E relative altitude scales fastest (3.2–4.0 m at 2.5x), consistent with the GNSS-height
  leakage in §6.3.
* **Accelerometer bias (0, 0.1, 0.2, 0.4, 0.8 m/s² on the vertical body axis, S11 manoeuvres).** D/E are
  flat (v_rmse 0.086–0.087). B and C hold up to 0.4 m/s² and then fail at 0.8: Madgwick's attitude
  collapses (33° rot error) and their velocity error reaches 0.9 m/s. A survives in velocity (0.19 m/s)
  but shares the 33° attitude failure. Without its bias state, C_noBa degrades from 0.2 m/s² upwards.

## 10. Safety replay with unchanged production thresholds

Each candidate's estimate is fed to the unchanged production safety layer (flight state, landing safety,
safety monitor). The same layer driven by the simulator truth is the oracle. An oracle episode with no
candidate warning starting within −3 s / +5 s is "missed"; a candidate warning that overlaps no oracle
episode is "false". Counts are summed over the runs (mean per run x 100 seeds, summed over scenarios).

| Warning | | A | B | C | D | E |
|---|---|---|---|---|---|---|
| High descent rate, all 4 000 runs (3 125 oracle episodes) | missed | **31** | 190 | 183 | 130 | 130 |
| | false | 291 | **24** | 25 | 44 | 44 |
| | latency (s) | **1.29** | 2.39 | 2.31 | 1.68 | 1.68 |
| High descent rate, safety scenarios only (184 oracle) | missed | **9** | 18 | 19 | 26 | 26 |
| | false | 81 | 19 | **17** | 26 | 26 |
| Low clearance (989 oracle) | missed / false | 0 / 1 | 0 / 1 | 0 / 1 | 0 / 0 | 0 / 0 |
| Closure (1 505 oracle) | missed / false | 79 / 73 | 79 / 73 | 79 / 73 | **0 / 14** | **0 / 14** |
| Hazard (505 oracle) | missed / false | 4 / 1 | 4 / 1 | 4 / 1 | **0 / 0** | **0 / 0** |
| Navigation degraded | false | 6 361 | 200 | 200 | 600 | 600 |

* The descent-rate warning is a threshold on vertical speed. A's noisier vertical velocity (v_p99 0.68
  vs 0.32 m/s) crosses the threshold more often in both directions: it catches almost every true
  episode but raises ten times more false warnings. The smoother candidates miss marginal episodes in
  which the true descent rate only just exceeds the threshold. Over all runs D/E miss fewer than B/C;
  in the eight safety scenarios D/E miss 26 of 184, mostly in S40 (mixed worst case), with S07 and S16
  contributing in the other categories.
* D/E remove all missed closure and hazard warnings. The closure warning itself uses LiDAR only, so the
  difference must come through the parts of the safety layer that take navigation input (flight-state
  and landing-phase gating, tilt validity of the LiDAR range); which of these is responsible was not
  isolated in this milestone.
* Navigation-degraded warnings: the oracle never raises one, so every one counts as false. A raises one
  to four per flight in almost every scenario, nominal ones included. B/C raise them only in the combined-outage scenarios S26 and S31; D/E in S26, S31 and in
  the IMU saturation/loss scenarios S16 and S27, where they correctly report degraded attitude.
* The thresholds were not changed for any candidate. A switch would need the descent threshold and
  hysteresis re-validated against the new velocity noise; that is outside this milestone.

## 11. Computational analysis

**Host timing (x86 host, -O2, NOT target timing).** Mean filter time per 10 ms frame inside the
benchmark: A 0.44 µs, B 0.34 µs, C 0.22 µs, D 23.8 µs, E 13.7 µs; Madgwick adds 0.26 µs. Micro-benchmarks
(`host_perf.csv`): C predict 0.06 µs, D predict 6.2 µs, E predict 3.4 µs, ESKF 3D GNSS velocity update
2.2–2.4 µs. These numbers were taken while four Monte Carlo jobs shared the CPU and carry at least ±2x
noise (D measuring slower than the larger E is an example). They rank the candidates; they say nothing
about the STM32H743.

**Cortex-M7 build probe** (`arm_build.json`, arm-none-eabi-g++ 13.2.1, -O2, FPv5-D16 hard float). The
estimators were compiled for the target, not run on it:

| | C float | D float | E float | E double | Replay front end (E) |
|---|---|---|---|---|---|
| Code (bytes) | 2 540 | 13 904 | 14 132 | 14 168 | 2 552 |
| Object RAM (bytes) | 464 | 1 592 | 1 712 | 2 912 | 24 368 (incl. filter) |
| Worst static stack frame (bytes) | 336 | 3 856 | 4 344 | 8 616 | 3 600 |

**Analytical load (estimates only, not measured WCET).** Dense multiply-accumulate counts as coded:
C 148 MAC per prediction, D 17 075, E 20 680. At 64 MHz with caches off, assuming 3–6 cycles per MAC,
the 100 Hz prediction plus measurement updates would cost about 0.1–0.2 % CPU for C, 8.5–17 % for D and
10–20 % for E. E's propagation alone has a 4 344 B static frame (D 3 856 B), which is larger than the
whole 4 096 B SensorProc task stack in `Docs/RTOS_TIMING_ANALYSIS.md`; integration would need a bigger
stack or a sparse, in-place propagation. Both would have to be
measured on the board (DWT cycle counter) before any claim is made.

## 12. Regression

`sh Tests/run_host_tests.sh` (g++, `-Werror`, AddressSanitizer + UndefinedBehaviorSanitizer):
**549 tests, 549 passed, 0 failed** (528 existing + 21 new M10 tests). No production source file was
modified, so the 528 existing results are unchanged by construction; the run confirms the new tests and
simulator headers build and pass inside the same binary.

One issue was found and fixed during the regression run: `std::stable_sort` in the M10 simulator and test
stream builder allocates its buffer with the nothrow `operator new`, which does not pair with the
allocation-counting `operator delete` defined in `test_crash_emergency_integration.cpp` (ASan
alloc-dealloc-mismatch). Both call sites now use `std::sort` on a (delivery time, index) key, which gives
the identical order; re-running S29 and S30 (seed 5000) before and after the change gave identical metric
output apart from host-timing rows, so the held-out results were not affected.

## 13. Limitations

* **Synthetic only.** The simulator is independent of the estimators, but it is still a model. Real
  paraglider dynamics, real sensor error spectra, real magnetic environments and real GNSS behaviour may
  differ. None of these results is a flight or hardware validation.
* **One tuning.** Parameters were tuned on six scenarios and ten tuning seeds. A different tuning of C/E's
  barometer-bias walk or GNSS-height floor trades relative altitude against MSL altitude and robustness to
  barometer faults; the held-out results show one point on that trade-off.
* **Timing.** No timing in this report was measured on the target.
* **Safety replay** uses the production thresholds as they are, which were tuned for A. It measures how
  each estimator would behave with today's safety layer, not how a re-tuned safety layer would perform.
* **Saturation handling of D/E** (S16, S27) is the weakest point found. A production ESKF would need an
  explicit saturation/IMU-loss mode (for example, freezing attitude propagation and inflating covariance)
  before it could replace Madgwick.
* **Redundant path** uses `sim::SensorSimulator` noise levels lowered to pass the production stationary
  check; its absolute numbers are less representative than the single-sensor set.

## 14. Figures (`estimator_benchmark/plots/`)

| Required view | Figure(s) |
|---|---|
| 1. True vs estimated altitude | 18 (S09), 13 (S20 error) |
| 2. True vs estimated vertical velocity | 18 (S09), 14 (S05 error) |
| 3. True vs estimated roll in sustained turns | 19 (S05), 17 (RF2 failure) |
| 4. Gravity-compensated vertical acceleration error | 20 |
| 5. Accelerometer-bias convergence | 21, 07 (bias sweep) |
| 6. Barometer-bias convergence | 22 |
| 7. Altitude error during GNSS outages | 08, 23 |
| 8. Uncertainty envelopes vs actual errors | 23, 09 (NEES) |
| 9. Innovation and NIS behaviour | 24, 09 |
| 10. RMSE by scenario | 01, 02, 04 |
| 11. P99 and maximum error | 25 |
| 12. Availability vs accuracy | 26 |
| 13. Computation and memory | 15 |
| 14. Performance vs bank angle | 05 |
| 15. Sensitivity to noise and bias magnitude | 06, 07 |
| Paired differences vs production | 03 |
| Delayed-measurement policies | 10 |
| Redundant sensors | 11 |
| Safety replay | 12 |
| Failure cases | 16 (S39 synthetic disturbance), 17 (RF2 gyro fault), 13 (S20), 23 (S24 over-confidence) |

Traces are single seeds (5000) chosen before the results were seen; the statistics are in the CSV files.

## 15. Reproduction

See `estimator_benchmark/README.md`. In short:

```sh
sh Tests/run_host_tests.sh                                     # unit + regression suite
sh Tools/m10_bench/run_all.sh /tmp/m10_raw 4                   # held-out Monte Carlo
python3 Tools/m10_bench/analyze.py /tmp/m10_raw Docs/estimator_benchmark
python3 Tools/m10_bench/arm/arm_report.py Docs/estimator_benchmark/arm_build.json
```
