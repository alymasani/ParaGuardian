#!/bin/sh
# Builds the Milestone 10 benchmark runner (host, optimised). Usage: sh Tools/m10_bench/build.sh [out_binary]
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:-${TMPDIR:-/tmp}/m10_bench}"
CXX="${CXX:-c++}"
SOURCES="
  $ROOT/Components/Common/Status.cpp
  $ROOT/Components/Processing/SampleValidator.cpp
  $ROOT/Components/Processing/StationaryDetector.cpp
  $ROOT/Components/Processing/Calibration.cpp
  $ROOT/Components/Processing/CalibrationController.cpp
  $ROOT/Components/Processing/AxisAlignment.cpp
  $ROOT/Components/Processing/RedundancyVoter.cpp
  $ROOT/Components/Processing/PreprocessingPipeline.cpp
  $ROOT/Components/Algorithms/Attitude/MadgwickFilter.cpp
  $ROOT/Components/Algorithms/Attitude/GravityCompensator.cpp
  $ROOT/Components/Algorithms/Attitude/AttitudeEstimator.cpp
  $ROOT/Components/Algorithms/Navigation/ConstantAccelerationModel.cpp
  $ROOT/Components/Algorithms/Navigation/VerticalNavigationEstimator.cpp
  $ROOT/Components/Algorithms/Landing/GroundClearanceEstimator.cpp
  $ROOT/Components/Algorithms/Landing/LandingSafetyAnalyzer.cpp
  $ROOT/Components/Algorithms/Flight/FlightStateDetector.cpp
  $ROOT/Components/Algorithms/Safety/SafetyMonitor.cpp
"
# shellcheck disable=SC2086
$CXX -std=c++17 -O2 -g0 -Wall -Wextra -Wshadow -I"$ROOT/Components" -I"$ROOT/Tests" $SOURCES "$ROOT/Tools/m10_bench/m10_bench.cpp" -o "$OUT"
echo "$OUT"
