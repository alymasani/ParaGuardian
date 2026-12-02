#!/bin/sh
# Milestone 10 held-out benchmark: builds the runner and executes every Monte Carlo set on HELD-OUT seeds.
# Usage: sh Tools/m10_bench/run_all.sh <raw_out_dir> [jobs]
# Raw long-format CSVs land in <raw_out_dir>; Tools/m10_bench/analyze.py aggregates them into
# Docs/estimator_benchmark/. Parameters were frozen from the tuning seeds BEFORE this script was first run.
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="${1:?raw output dir}"
J="${2:-4}"
mkdir -p "$OUT"
BIN="$(sh "$ROOT/Tools/m10_bench/build.sh" "$OUT/m10_bench")"

run_set() {   # name set seed0 seed1 [filter]
  name="$1"; set="$2"; s0="$3"; s1="$4"; filt="${5:-}"
  i=0
  while [ "$i" -lt "$J" ]; do
    "$BIN" mc "$set" "$s0" "$s1" "$i" "$J" "$OUT/${name}_$i.csv" $filt &
    i=$((i + 1))
  done
  wait
  cat "$OUT/${name}"_*.csv > "$OUT/${name}.csv"
  rm -f "$OUT/${name}"_[0-9]*.csv
  echo "done $name $(wc -l < "$OUT/${name}.csv") rows"
}

run_set main      main      5000 5099
run_set timing    timing    5000 5049 ",S02,S24,S28,S29,S30,"
run_set redundant redundant 5000 5049
run_set bank      bank      5000 5049
run_set noise     noise     5000 5049
run_set bias      bias      5000 5049
"$BIN" perf "$OUT/perf.csv"
"$BIN" reftrace "$OUT/reftrace.csv"
for s in S05 S09 S20 S24 S37 S39 RF2; do "$BIN" traces "$s" 5000 "$OUT/trace_${s}.csv"; done
echo "all done"
