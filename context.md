# ParaGuardian working context

Short, current notes for whoever picks up the repository next. Detailed design and validation documents
live in `Docs/`.

## Milestone 10: comparative estimator research (branch `research/m10-estimator-comparison`)

Status: experiment complete on synthetic data. Research only. **The production estimator, safety
thresholds, Android, BLE and backend were not changed.** Nothing here is hardware- or flight-validated.

### What was built (all new files)

* `Components/Algorithms/Navigation/Experimental/`
  * `BiasAwareVerticalLkf.hpp`: candidate C, 4-state LKF [h, vz, ba, bp], exact discretisation, Joseph
    update, median datum alignment, gating, static allocation.
  * `ErrorStateKf.hpp`: candidates D (15-state) and E (16-state, `kBaroBias=true`) multiplicative ESKF,
    ENU/FRD, GNSS 3D position/velocity, baro, heading-only magnetometer with disturbance rejection.
  * `M10Fusion.hpp`: shared front end (acquisition vs delivery time, duplicates, out-of-order, clock wrap,
    late policies deliv/atTf/extrap/replay). `M10Math.hpp`: small fixed-size matrix helpers.
* `Tests/sim/M10Simulator.hpp`, `M10Scenarios.hpp`, `M10Runner.hpp`, `M10Evaluate.hpp`: independent 3D
  simulator (f_body = Rᵀ(a_w − g)), scenarios S01–S40 + sweeps + redundant set, evaluation and safety
  replay through the unchanged production safety layer.
* `Tests/unit/test_m10_estimators.cpp`: 21 tests (run by `Tests/run_host_tests.sh`).
* `Tools/m10_bench/`: benchmark runner, `run_all.sh`, `analyze.py`, NumPy reference, ARM build probe.
* Docs: `M10_ESTIMATOR_RESEARCH_REPORT.md`, `M10_ESTIMATOR_MATHEMATICS.md`,
  `M10_ESTIMATOR_VALIDATION_REPORT.md`, `estimator_benchmark/`.

### Decisions

* Conventions: ENU world, FRD body, q = q_ENU←FRD, local attitude error.
* Main comparison stamps samples at delivery (as production does); late-sample policies are a separate set.
* Barometer-to-GNSS datum: median of the first 10 GNSS residuals; GNSS already reports MSL, no geoid step.
* Tuning on seeds 1000–1009 only, frozen in `Docs/estimator_benchmark/tuning/frozen_parameters.json`
  before held-out seeds 5000–5099 were run. Do not retune against held-out results.

### Results (held-out, 4 000 main-set trials)

* Vertical velocity RMSE: A 0.229, B 0.135, C 0.136, D/E 0.116 m/s.
* Relative altitude: A/B/D ≈ 0.96–0.99 m; C/E ≈ 1.45–1.48 m (bp state imports GNSS-height error).
  MSL altitude: C/E 0.95 m better than B/D.
* Attitude: ESKF 2.2° vs Madgwick 4.4° nominal; ESKF much worse under IMU saturation (S16 81°) and IMU
  loss (S27 43°), and needs horizontal GNSS.
* Only C/E have a roughly consistent vertical covariance (NEES 7–22; D ≈ 1 260; A/B ≈ 1 500 with baro
  errors).
* Cortex-M7 (compiled, not run): C 2.5 KB code / 464 B; E 14 KB code / 1.7 KB / 4.3 KB stack frame;
  analytical CPU at 64 MHz C ~0.2 %, E ~10–20 %.

### Recommendation

C (4-state LKF + Madgwick) as the next candidate production vertical estimator, after re-tuning the
barometer-bias walk / GNSS-height floor for relative altitude and re-validating the descent-warning
threshold. E stays research until it has a saturation/IMU-loss mode, a measured target timing and a
stack budget (its 4.3 KB frame exceeds the 4 KB SensorProc stack).

### Known issues found along the way (not fixed, outside scope)

* Production `PreprocessingPipeline` converts pressure with the standard-atmosphere scale: about 3.5 %
  altitude-scale error at 1 500 m (visible in the redundant-sensor set).
* A single-IMU gyro bias step passes the production `RedundancyVoter` (RF2).
* Production Madgwick declares attitude invalid for the whole flight under strong vibration (S15, S40).

### Remaining work

* Hardware: real sensor noise/bias spectra, GNSS height error correlation, DWT cycle counts and stack
  high-water marks for C and E on the STM32H743.
* C: revisit bp tuning or make it phase-switchable; integration design behind a feature flag.
* E: saturation/IMU-loss handling, sparse propagation to cut stack and CPU.
* Safety: descent-warning threshold/hysteresis against the lower velocity noise.

### Reproduce

`sh Tests/run_host_tests.sh`; `sh Tools/m10_bench/run_all.sh /tmp/m10_raw 4`;
`python3 Tools/m10_bench/analyze.py /tmp/m10_raw Docs/estimator_benchmark`.
