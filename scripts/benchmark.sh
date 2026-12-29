#!/usr/bin/env bash
# Runs one controller on many courses, with several simulators side by side.
# Finished courses are skipped, so it can be stopped and started again.
# Usage: bash scripts/benchmark.sh <custom|nav2> <first seed> <last seed> <folder>
# Example: bash scripts/benchmark.sh custom 0 99 results
set -eo pipefail
cd "$(dirname "$0")/.."
controller=$1 first=$2 last=$3
mkdir -p "$4"
folder=$(realpath "$4")
workers=${WORKERS:-3}

pids=()
trap 'kill -INT "${pids[@]}" 2>/dev/null; wait' INT TERM
for ((worker = 0; worker < workers; worker++)); do
  seeds=$(seq -s, $((first + worker)) "$workers" "$last")
  [ -n "$seeds" ] || continue
  bash scripts/run_bench.sh $((${BASE:-1} + worker)) "$controller" benchmark \
    --seeds "$seeds" --out "$folder/${controller}_$worker.jsonl" &
  pids+=($!)
  sleep 4  # starting them all at once makes each one slow to load
done
failed=0
for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
exit "$failed"
