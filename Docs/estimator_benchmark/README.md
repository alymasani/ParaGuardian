# Milestone 10 estimator benchmark: data and reproduction

Everything in this folder was produced on a host PC from **synthetic data**. Nothing here was measured on
the STM32H743 or in flight. See `../M10_ESTIMATOR_VALIDATION_REPORT.md` for the method and
`../M10_ESTIMATOR_RESEARCH_REPORT.md` for the findings.

## Candidates

| Id | What it is | Source |
|---|---|---|
| `A_prod` | Production Madgwick + 3-state constant-acceleration vertical UKF, unchanged | `Components/Algorithms/Navigation/VerticalNavigationEstimator.*` |
| `B_m9` | Madgwick + Milestone 9 kinematic estimator, aero pseudo-measurement off | `Components/Algorithms/Navigation/Kinematic/` |
| `C_lkf4` | Madgwick + 4-state bias-aware vertical LKF [h, vz, ba, bp] | `.../Experimental/BiasAwareVerticalLkf.hpp` |
| `D_eskf15` | 15-state multiplicative ESKF (own attitude, no Madgwick) | `.../Experimental/ErrorStateKf.hpp` (`kBaroBias=false`) |
| `E_eskf16` | D plus barometer bias | `.../Experimental/ErrorStateKf.hpp` (`kBaroBias=true`) |

Ablations (same event stream): `B_noGnssH` (B without GNSS height), `C_noBa` (C without accel bias),
`C_noBp` (C without baro bias), `D_vert` / `E_vert` (D/E with GNSS height and vertical velocity only, no
horizontal GNSS). Front-end policy variants for the delayed-measurement study (timing set only), applied to C and E:
`*_deliv` (stamped at delivery, the main-comparison policy), `*_atTf` (acquisition stamp, sample applied
at filter time), `*_extrap` (late-sample extrapolation), `*_replay` (bounded state replay); plus
`B_m9_acq300` (M9 estimator with its own acquisition-time tagging, 300 ms late limit).

## Seeds

| Use | Seeds | Where |
|---|---|---|
| Development | 1–99 | used while writing code; not stored |
| Tuning | 1000–1009 | `tuning/` |
| Held-out (main) | 5000–5099 (100 per scenario) | `per_seed_main.csv.gz` |
| Held-out (other sets) | 5000–5049 (50 per scenario) | `per_seed_<set>.csv.gz` |

Parameters were frozen in `tuning/frozen_parameters.json` before any held-out seed was run, and were not
changed afterwards.

## Files

| File | Content |
|---|---|
| `summary_<set>.csv` | Per scenario, candidate and metric: n, mean, std, median, p05, p95, max |
| `per_seed_<set>.csv.gz` | Every run: scenario, seed, candidate, metric, value |
| `paired_differences_by_scenario.csv` | Paired (same scenario and seed) differences with 95 % t intervals |
| `paired_differences_pooled.csv` | Same, pooled per category (mean of per-seed category means) |
| `paired_differences_<set>.csv` | Paired differences for the timing, redundant, bank, noise and bias sets |
| `headline_pooled.json` | The pooled numbers quoted in the reports |
| `host_perf.csv` | Host CPU time per call (x86 host, NOT target timing) |
| `arm_build.json` | arm-none-eabi-g++ code size, static stack, and analytical operation counts |
| `reference_check.json` | Independent NumPy/SciPy reference results (all_passed) |
| `plots/*.png` | Figures 01–26 (list in `manifest.json`; mapping to the 15 required views in the validation report §14) |
| `traces/*.csv.gz` | Time-series traces (seed 5000) for S05, S09, S20, S24, S37, S39 and RF2 |
| `tuning/` | Tuning grids, per-seed tuning results, frozen parameters |
| `manifest.json` | Git commit, compiler, seeds, row counts, file hashes |

## Reproduce

From the repository root, with g++ (C++17), Python 3, NumPy, SciPy, pandas and matplotlib:

```sh
# 1. unit and mathematical tests (21 M10 tests run inside the normal host suite)
sh Tests/run_host_tests.sh

# 2. independent NumPy reference (writes reference_check.json)
sh Tools/m10_bench/build.sh /tmp/m10_bench
/tmp/m10_bench reftrace /tmp/m10_reftrace.csv
python3 Tools/m10_bench/reference/m10_reference.py /tmp/m10_reftrace.csv Docs/estimator_benchmark/reference_check.json

# 3. held-out Monte Carlo (about 1.5 h on 4 cores), then aggregation and plots
sh Tools/m10_bench/run_all.sh /tmp/m10_raw 4
python3 Tools/m10_bench/analyze.py /tmp/m10_raw Docs/estimator_benchmark

# 4. Cortex-M7 build probe (needs arm-none-eabi-gcc)
python3 Tools/m10_bench/arm/arm_report.py Docs/estimator_benchmark/arm_build.json
```

Tuning is reproduced with `/tmp/m10_bench tune ...` and `tune2 ...` (see `Tools/m10_bench/m10_bench.cpp`,
function `usage()`); its seeds never overlap the held-out seeds.

The simulator and every estimator are deterministic for a given seed, so the same commit and compiler
reproduce the per-seed values exactly. A different compiler or `-O` level can change float rounding and
therefore the last digits.
