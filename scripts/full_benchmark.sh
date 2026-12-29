#!/usr/bin/env bash
# The full comparison: 300 busy rooms and 100 normal rooms. Takes several hours,
# and can be stopped and started again. Results go into the folder you name.
# Usage: bash scripts/full_benchmark.sh results
set -o pipefail
cd "$(dirname "$0")/.."
folder=${1:-results}
export MAX_PACE=1  # real-time speed, so no controller is short of thinking time
mkdir -p "$folder"

ours() { MARGINS=$1 WORKERS=4 bash scripts/benchmark.sh custom "$2" "$3" "$folder" "$4"; }
# Nav2 needs more computing power, so fewer run side by side.
nav2() { WORKERS=3 bash scripts/benchmark.sh nav2 "$1" "$2" "$folder" "$3"; }

# Seeds 0 to 299 were never used while building or tuning anything.
ours learned 0 99 busy
nav2 0 99 busy
ours learned 0 99 normal
nav2 0 99 normal
ours none 0 99 busy
ours fixed 0 99 busy
ours learned 100 299 busy
nav2 100 299 busy
ours none 100 299 busy
ours fixed 100 299 busy
echo "All done"
