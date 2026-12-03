# Milestone 10: Comparative estimator research report

Branch `research/m10-estimator-comparison`. Experimental research only: the production estimator, the
production safety thresholds and every production file are unchanged. **All results are from a host PC
and synthetic data. Nothing in this report is a hardware or flight validation, and no timing figure is a
measured STM32H743 WCET.**

Details: `M10_ESTIMATOR_MATHEMATICS.md` (derivations), `M10_ESTIMATOR_VALIDATION_REPORT.md` (tests, every
result table, reproduction), `estimator_benchmark/` (data, 26 plots, manifests).

## 1. Executive summary

* **Vertical velocity is where the existing architecture is weakest, and every alternative fixes most of
  it.** Over 4 000 held-out trials the production estimator A has 0.229 m/s vertical-velocity RMSE. The
  Milestone 9 estimator B (same Madgwick attitude) reaches 0.135 (−41 %), the 4-state LKF C 0.136, and
  the 15/16-state ESKF D/E 0.116 (−49 % vs A, −14 % vs B/C). The 99th-percentile error drops from 0.68 to
  0.39 (B/C) and 0.32 m/s (D/E).
* **The ESKF's extra gain over B/C comes from turning flight and from its own attitude.** In turns D/E
  are 0.039–0.041 m/s better than B/C (−22 %), rising to −35 % at 60° bank. Roll error in sustained
  turns falls from 1.0–1.5° (Madgwick) to 0.2–0.4°. Attitude is better in nominal flight (2.2° vs 4.4°).
* **The ESKF has a serious weakness: IMU saturation and IMU data loss.** In S16 (saturation) its attitude
  error is 81° against Madgwick's 16°, in S27 (IMU loss) 43° against 25°, and with magnetic disturbance
  (S23) 11.8° against 8.9°. It also depends on horizontal GNSS: without it attitude error more than
  doubles.
* **The barometer-bias state is a trade, not a free win.** C and E (with bp) are 0.95 m better in MSL
  altitude, much better when the barometer itself is wrong (S19 drift, S20 step, S32, S40), and have the
  only reasonably consistent vertical covariance. With the frozen tuning they are 0.5 m worse in relative
  altitude (height above take-off, which the warnings use), because correlated GNSS height error leaks
  into it.
* **Production safety thresholds, unchanged:** smoother velocity means fewer false descent warnings
  (A 291, B 24, C 25, D/E 44 over 4 000 runs) but more missed marginal ones (A 31, B 190, C 183, D/E 130).
  D/E remove all missed closure and hazard warnings.
* **Cost.** C costs almost nothing (2.5 KB code, 464 B RAM, ~0.1–0.2 % CPU at 64 MHz by analysis). D/E
  need ~14 KB code, 1.6–1.7 KB state and a 3.9–4.3 KB stack frame (above the current 4 KB SensorProc
  stack), and are estimated at 8–20 % CPU at 64 MHz with caches off. That estimate is analytical, not
  measured.
* **Recommendation.** Make the **4-state LKF (C), with a re-tuned or optional barometer-bias state, the
  next candidate production vertical estimator**, alongside Madgwick. Keep the **16-state ESKF (E) as the
  research track**: it is the better estimator when the IMU is healthy, but it is not ready to replace
  Madgwick until it has a saturation/IMU-loss mode, a hardware timing measurement and a stack budget. The
  simpler architecture captures most of the velocity improvement; the ESKF's remaining advantage is
  concentrated in turns and in attitude.

## 2. Verified architecture audit (what the repository actually does)

| Claim from the research brief | Verified in the repository |
|---|---|
| Madgwick attitude uncertainty is not propagated into the vertical estimator | True. `VerticalNavigationEstimator` takes gravity-compensated vertical acceleration with a fixed noise; no attitude covariance exists. |
| Turns may corrupt Madgwick's gravity reference | Partly mitigated already. `AttitudeConfig` has an angle gate (10°), a magnitude gate (1 m/s²) and a turn-rate gate (0.10 rad/s), documented as leaking for slow turns. Measured here: 1.0–1.5° roll RMSE in 25–60° turns, 2.6° at 10° bank (slowest turn rate). |
| The constant-acceleration UKF does not estimate accelerometer bias | True. A's state is [h, vz, az]. B (M9) and C do. |
| Correlated barometer errors make altitude covariance inconsistent | True for A, B and D: vertical NEES ≈ 1 500 (A/B) and ≈ 2 900 (D) in the sensor-error scenarios. C/E: ≈ 21. |
| GNSS and barometric altitude need a consistent reference | True. C/D/E align the barometer to GNSS MSL with a median of the first 10 fixes; the GNSS driver already provides MSL (`NeoM9n.hpp` `hMSL_mm`), so no second geoid correction is applied. |
| Delayed measurements need better alignment | Tested in the timing set. It matters for ESKF attitude under GNSS delay (3.6° → 2.2°), not for the vertical-only filters. |
| Pre-filter voting cannot catch every slow fault | Confirmed: a 0.05 rad/s gyro bias step on one of three IMUs passes the production voter and drives Madgwick to 60° error (RF2). |
| Ground clearance is separate from the vertical UKF | True (`GroundClearanceEstimator`); all candidates feed the same unchanged safety layer. |
| The production estimator already has recovery and reinitialisation | True (`VerticalNavigationEstimator` recovery state machine); A was run unmodified. |
| M9 already has a bias-aware estimator and a linear reference | True (`Algorithms/Navigation/Kinematic/`); reused unchanged as B. |

## 3. Candidates

| | State | Attitude | Aiding | Source |
|---|---|---|---|---|
| A | [h, vz, az], UKF | Madgwick | baro, GNSS height/velocity as in production | production, unchanged |
| B | [h, vz, ba], M9 | Madgwick | baro, GNSS height, GNSS vz | M9, unchanged, aero off |
| C | [h, vz, ba, bp], LKF | Madgwick | baro, GNSS height, GNSS vz | `Experimental/BiasAwareVerticalLkf.hpp` |
| D | 15-state multiplicative ESKF | own | GNSS 3D position and velocity, baro, heading-only magnetometer | `Experimental/ErrorStateKf.hpp` |
| E | D + barometer bias | own | as D | same template, `kBaroBias=true` |

Key engineering decisions (full derivations in the mathematics document): ENU world, FRD body,
q = q_ENU←FRD with local error q⊗Exp(δθ); C uses an exact closed-form Φ/Qd including the integrated
bias cross terms (verified against Van Loan to 2e-16); D/E use second-order Φ and trapezoidal Qd
(verified against Van Loan, error ∝ dt³); Joseph updates everywhere; heading-only magnetometer update with
disturbance rejection (field-norm and dip checks plus innovation gating) so it cannot tilt roll/pitch;
bounded initialisation and reset; static allocation only. A shared front end (`M10Fusion.hpp`) handles
acquisition vs delivery time, duplicates, out-of-order samples, clock wrap and four late-sample policies.

## 4. Method (summary)

* Independent 3D simulator (`Tests/sim/M10Simulator.hpp`): truth from kinematics, accelerometer output
  f_body = Rᵀ(a_w − g) plus independent errors. 40 scenarios S01–S40 as specified, plus bank, noise and
  bias sweeps and a redundant-sensor set through the production voter.
* Identical frame streams for all candidates; no truth access; production thresholds unchanged.
* Tuning on seeds 1000–1009 only, frozen before held-out seeds 5000–5099 were run (100 seeds per
  scenario in the main set, 50 in the other sets).
* Paired statistics: per (scenario, seed) differences with 95 % Student-t intervals.
* Ablations: B without GNSS height, C without ba, C without bp, D/E without horizontal GNSS, and four
  delayed-measurement policies.

## 5. Results

### 5.1 Pooled accuracy (40 scenarios, 100 held-out seeds)

| | A | B | C | D | E |
|---|---|---|---|---|---|
| Relative altitude RMSE (m) | 0.97 | 0.99 | 1.48 | **0.96** | 1.45 |
| MSL altitude RMSE (m) | – | 3.19 | 2.24 | 3.16 | **2.21** |
| Vertical velocity RMSE (m/s) | 0.229 | 0.135 | 0.136 | **0.116** | **0.116** |
| Vertical velocity RMSE in turns (m/s) | 0.288 | 0.181 | 0.183 | **0.142** | **0.142** |
| Vertical velocity P99 (m/s) | 0.68 | 0.39 | 0.39 | **0.32** | **0.32** |
| Attitude RMSE, nominal (deg) | 4.38 | 4.38 | 4.38 | **2.20** | **2.20** |
| Attitude RMSE, sensor/outage scenarios (deg) | **6.7 / 8.1** | 6.7 / 8.1 | 6.7 / 8.1 | 9.2 / 10.4 | 9.2 / 10.4 |
| Vertical NEES, nominal (ideal 2) | 14 | 14 | 7.9 | 1 259 | **7.4** |

Paired differences with confidence intervals (selected; full set in the validation report §6.2):

| | Δ relative altitude (m) | Δ MSL altitude (m) | Δ vertical velocity (m/s) |
|---|---|---|---|
| B − A | +0.017 [+0.012, +0.023] | – | −0.095 [−0.098, −0.092] |
| C − B | +0.491 [+0.395, +0.586] | −0.950 [−1.279, −0.620] | +0.001 [+0.001, +0.002] |
| D − B | −0.031 [−0.034, −0.027] | −0.024 [−0.073, +0.026] | −0.018 [−0.019, −0.017] |
| D − C | −0.521 [−0.618, −0.425] | +0.926 [+0.586, +1.266] | −0.019 [−0.021, −0.018] |
| E − D | +0.495 [+0.398, +0.592] | −0.950 [−1.292, −0.609] | 0.000 |

### 5.2 Targeted scenarios

| Scenario | Metric | A | B | C | D | E |
|---|---|---|---|---|---|---|
| S05 25/30/40° turns | v_rmse in turns (m/s) | 0.149 | 0.122 | 0.122 | **0.086** | **0.086** |
| S05 | roll RMSE in turns (deg) | 1.33 | 1.33 | 1.33 | **0.21** | **0.21** |
| S06 45/60° descending turns | v_rmse in turns | 0.197 | 0.183 | 0.183 | **0.103** | **0.103** |
| S07 pendulum | v_rmse | 0.56 | 0.21 | 0.22 | **0.13** | **0.13** |
| S08 rapid roll/pitch | v_rmse | 1.93 | 0.33 | 0.35 | **0.31** | **0.31** |
| S11 accel bias | v_rmse | 0.19 | 0.11 | 0.11 | **0.09** | **0.09** |
| S19 pressure drift | relative altitude (m) | 2.83 | 2.83 | **1.72** | 2.84 | **1.72** |
| S20 +15 m baro step | relative altitude (m) | 11.6 | 11.7 | **8.8** | 11.7 | **8.8** |
| S21 GNSS multipath | relative altitude (m) | **0.38** | 0.37 | 2.40 | 0.37 | 2.40 |
| S16 saturation | attitude (deg) | **15.9** | 15.9 | 15.9 | 81.4 | 81.4 |
| S27 IMU loss | attitude (deg) | **24.5** | 24.5 | 24.5 | 42.6 | 42.6 |
| Bias sweep 0.8 m/s² | v_rmse | 0.19 | 0.90 | 0.89 | **0.087** | **0.087** |
| RF2 gyro fault (3 IMUs) | attitude (deg) | 59.9 | 59.9 | 59.9 | **5.4** | **5.4** |

### 5.3 Failure cases (not only favourable examples)

1. **ESKF under IMU saturation and loss (S16, S27).** The ESKF trusts the IMU in propagation; when the
   accelerometer or gyro clips, the attitude error grows to tens of degrees and recovers slowly. It does
   flag itself degraded (attitude valid 60 % of S16), but the safety layer receives a wrong attitude when
   it is flagged valid. Madgwick, which re-levels from gravity when motion is quiet, recovers faster.
2. **ESKF without horizontal GNSS (D_vert/E_vert).** Attitude error 13° pooled, 30° in outage scenarios.
   The ESKF's attitude advantage is conditional on 3D GNSS.
3. **Barometer-bias state imports GNSS height error (C/E).** S21 multipath: 2.4 m vs 0.37 m relative
   altitude. The barometer-bias estimate also absorbs a real barometer step only slowly (plot 22: about
   5 m of a 15 m step after 90 s), so its benefit in S20 is partial.
4. **Covariance consistency.** Only C/E are within an order of magnitude of a consistent vertical NEES;
   D is over-confident by about 600x because it treats the barometer datum as exact. Plot 23 shows B and
   D reporting ±0.2 m while their altitude error drifts to 3.5 m in S24.
5. **Madgwick failure cases** that the ESKF avoids: no attitude at all under strong vibration (S15, S40,
   Madgwick declares itself invalid for the whole flight), collapse at 0.8 m/s² accelerometer bias (33°),
   and the redundant gyro fault RF2 (60°).
6. **Descent warnings missed by smoother estimators.** Marginal descent episodes just above the threshold
   are missed more often by B–E than by the noisier A. In safety scenarios D/E miss 26 of 184 oracle
   episodes vs A's 9, mostly in S40.
7. **S39 synthetic disturbance** (not a canopy-collapse model): all candidates keep availability;
   plot 16 shows the vertical-velocity error trace.

### 5.4 Observability

* C: baro only → rank 3 of 4 (h and bp not separable); baro + GNSS height → 4; baro + GNSS velocity → 3.
  During a GNSS outage the barometer bias is unobservable and its variance grows by its random walk;
  freezing it does not make it observable, it only stops the covariance from saying so.
* D (15 states, 20 s linearised): straight flight 11 of 15 without magnetometer, 13 with; turning 12 / 13.
  Yaw and horizontal accelerometer biases need manoeuvres or a magnetometer. The vertical accelerometer
  bias is observable whenever height or vertical velocity is aided.
* E adds bp, observable only with GNSS height (the GNSS-height-to-barometer difference). Without GNSS it
  is a pure random walk.

### 5.5 Computational feasibility

| | C | D | E |
|---|---|---|---|
| Code, Cortex-M7 -O2 (bytes, compiler) | 2 540 | 13 904 | 14 132 |
| Filter object RAM (bytes) | 464 | 1 592 | 1 712 |
| Worst static stack frame (bytes) | 336 | 3 856 | 4 344 |
| MAC per prediction (analytical) | 148 | 17 075 | 20 680 |
| CPU at 64 MHz, caches off (analytical estimate) | 0.1–0.2 % | 8.5–17 % | 10–20 % |
| Host time per 10 ms frame, x86 (not target) | 0.22 µs | 24 µs | 14 µs |

The replay front end adds 22 KB of RAM for E and is not justified by the results (extrapolation does as
well, §7 of the validation report). The ESKF stack frame exceeds the 4 096 B SensorProc stack; a sparse
in-place propagation would cut both stack and MACs, but that was not built here.

## 6. Decision matrix

Practical-significance thresholds from the brief: 10 % for nominal accuracy, 30 % targeted.

| Candidate | Nominal accuracy | Turning accuracy | Bias resilience | Outage resilience | Consistency | CPU/memory | Recommendation |
|---|---|---|---|---|---|---|---|
| A production | Poorest velocity (0.36 m/s nominal); good relative altitude | Poorest (0.29 m/s in turns) | Survives large accel bias in velocity; no baro-bias handling; NEES ≈ 1 500 with baro errors | Unavailable in 30 s baro outage; 22 % availability in RF3 | Over-confident under baro errors | Lowest risk (in service) | Keep until replaced |
| B M9 kinematic | Velocity −41 % vs A; relative altitude = A | −37 % vs A | Good to 0.4 m/s² accel bias, fails at 0.8; no baro bias | Good | Over-confident under baro errors | Tiny | Superseded by C (same velocity, adds bp option and consistency) |
| C 4-state LKF | Velocity = B; relative altitude +0.8 m nominal with current bp tuning; MSL −0.95 m | = B | Best of the Madgwick group: S19/S20 altitude better by 1.1–2.9 m; accel bias like B | Good; slower datum recovery after GNSS gaps (5–9 s) | Best (NEES 8–22) | 2.5 KB code, 464 B RAM, ~0.2 % CPU | **Candidate production vertical estimator**, with bp tuning revisited for relative altitude |
| D 15-state ESKF | Velocity −14 % vs B/C; attitude −50 % | −22 % vs B/C, −35 % at 60° bank; roll −80 % | Flat to 0.8 m/s² accel bias; no baro bias | Best baro-outage coasting; poor under IMU saturation/loss | Badly over-confident (NEES ≈ 1 260) | ~14 KB code, 3.9 KB stack, ~8–17 % CPU (analytical) | Not recommended: E dominates it whenever bp is wanted, C whenever it is not |
| E 16-state ESKF | As D for velocity/attitude; altitude as C | As D | Best overall (accel and baro bias) | As D | Good (NEES 7–21) | ~14 KB code, 4.3 KB stack, ~10–20 % CPU (analytical) | **Research track**: needs saturation/IMU-loss handling, target timing, stack budget before any production decision |

## 7. Answers to the ten questions

1. **Does the actual Madgwick implementation suffer from significant coordinated-turn attitude
   corruption?** Not severe. The production gates hold roll RMSE at 1.0–1.5° in 25–60° turns (max ≈ 4°),
   worst at slow turn rates (2.6° at 10° bank), as its own documentation predicts. The ESKF is 5–7x more
   accurate (0.2–0.4°), but Madgwick is not "pulled to wings-level". Its real failure modes are elsewhere:
   strong vibration (no output), large accelerometer bias (≥ 0.8 m/s²) and an unvoted gyro fault.
2. **How much does it affect current-state altitude and vertical velocity?** Altitude: not measurably
   (relative altitude of B and D differs by 0.03 m). Vertical velocity: about 0.04 m/s RMSE in turns
   (B 0.181 vs D 0.142, −22 %), up to 0.09 m/s at 60° bank. Most of A's velocity error is not attitude:
   B with the same Madgwick input already removes 41 % of it.
3. **Does the four-state LKF resolve the existing bias-related weaknesses?** Mostly. It matches B's
   accelerometer-bias handling (both fail only at 0.8 m/s², where Madgwick itself fails), fixes the
   barometer-bias weakness (S19 −39 %, S20 −25 %, MSL −30 %) and fixes the covariance inconsistency
   (NEES 1 500 → 22 in sensor scenarios). The cost, with the current tuning, is +0.5 m relative-altitude
   RMSE from GNSS-height leakage, which needs re-tuning or a switchable bp before production.
4. **Does a single ESKF provide a statistically and practically significant improvement?** Statistically
   yes for velocity (CI excludes zero everywhere). Practically: over B/C it clears the 10 % nominal bar
   for velocity (−14 % overall, −16 % nominal) and the 30 % targeted bar only in steep turns (−35 % at
   60° bank, −44 % in S06) and in attitude (−50 % nominal). Over A it clears both by a wide margin, but so
   does C. It does not improve relative altitude and it regresses badly under IMU saturation/loss.
5. **Does the sixteenth (barometer-bias) state justify its inclusion?** Yes, if an ESKF is used: E equals
   D in velocity and attitude, is 0.95 m better in MSL altitude, much better under barometer drift/steps,
   and turns D's NEES of ≈ 1 260 into ≈ 7. The price is the same relative-altitude trade as C.
6. **Which improvements come from joint attitude estimation rather than extra GNSS measurements?** The
   measurement-matched ablation D_vert/E_vert (GNSS height and vertical velocity only, the same aiding as
   C) still beats C in velocity by 0.004 m/s overall and 0.015 m/s in turns, and in large accelerometer
   bias; that part is the joint attitude/strapdown model. The attitude gain itself needs horizontal GNSS:
   without it D_vert's attitude is worse than Madgwick (13° vs 5.4°). So the velocity gain is mostly
   joint estimation; the attitude gain is joint estimation plus horizontal GNSS.
7. **What remains fundamentally unobservable during sensor outages?** Without GNSS: the barometer bias
   (C/E) and therefore absolute altitude; the vertical accelerometer bias is only weakly observable from
   the barometer; yaw without magnetometer; horizontal accelerometer biases in straight flight. Without
   the barometer: relative altitude depends on GNSS height (σ ≈ 6 m correlated). Without the IMU: nothing
   propagates; all candidates coast or go unavailable.
8. **Which architecture should become the candidate production estimator?** C (4-state LKF) with
   Madgwick, after re-tuning the barometer-bias walk and GNSS-height floor for relative altitude (or
   making bp switchable by flight phase), and after re-validating the descent-warning threshold against
   the lower velocity noise. E stays in research until the conditions in §6 are met.
9. **Is there justification to investigate triple-lane ESKF redundancy next?** Not yet. The single ESKF
   still has an unsolved single-IMU failure mode (saturation/loss) and an unmeasured CPU cost of up to
   ~20 % per lane by analysis; three lanes would not fit at 64 MHz with caches off on current evidence.
   RF2 does show that an estimator-level check would catch a gyro fault the voter misses, so a cheaper
   step (an ESKF or gyro-bias innovation monitor alongside the voter) is the better next investigation.
10. **What must still be validated on physical hardware?** Real sensor noise and bias spectra
    (LSM6DSRX, BMP585, MMC5983MA, NEO-M9N) to replace the provisional simulator values; real GNSS
    multipath/height error correlation (drives the bp trade); vibration and saturation behaviour in
    flight; DWT-measured cycle counts and stack high-water marks for C and E on the STM32H743 at 64 MHz;
    the standard-atmosphere scale error seen in the redundant path; and the descent-warning threshold
    with the new velocity noise.

## 8. Presentation summary

* Production vertical velocity error: **0.23 m/s → 0.14 m/s** with a 4-state LKF (−41 %), **→ 0.12 m/s**
  with a 16-state ESKF (−49 %). 4 000 held-out simulated flights, 95 % CIs exclude zero.
* The ESKF's extra gain is in turns (−22 % vs LKF, −35 % at 60° bank) and attitude (2.2° vs 4.4°).
* The ESKF fails badly under IMU saturation (81° vs 16°) and needs horizontal GNSS.
* The barometer-bias state cuts MSL error by ~1 m and fixes covariance consistency, but costs 0.5 m
  relative altitude with today's tuning.
* Cost on the STM32H743 (compiled, not run): LKF 2.5 KB / 0.2 % CPU; ESKF 14 KB / 4.3 KB stack /
  ~10–20 % CPU by analysis.
* Recommendation: LKF next for production; ESKF stays research. Synthetic data only; hardware validation
  still required.

## 9. Limitations

Synthetic data only (independent simulator, provisional sensor models); one tuning point on the
relative/MSL altitude trade-off; analytical CPU figures only; safety thresholds tuned for A; the
redundant-path noise was lowered to satisfy the production stationary check. See validation report §13.
