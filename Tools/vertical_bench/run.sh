#!/bin/sh
# Builds and runs the vertical-estimator benchmark, then renders SVG plots (no Python packages needed).
#   sh Tools/vertical_bench/run.sh [out_dir] [seeds]
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:-$ROOT/Docs/vertical_benchmark}"
SEEDS="${2:-10}"
CXX="${CXX:-c++}"
mkdir -p "$OUT"
BIN="${TMPDIR:-/tmp}/pg_vertical_bench"
$CXX -std=c++17 -O2 -Wall -Wextra -I"$ROOT/Components" -I"$ROOT/Tests" "$ROOT/Tools/vertical_bench/vertical_bench.cpp" -o "$BIN"
"$BIN" "$OUT" "$SEEDS"
python3 "$ROOT/Tools/vertical_bench/plot.py" "$OUT"
