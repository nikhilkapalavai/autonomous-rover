#!/usr/bin/env bash
# Runs the automated tests. No simulator needed. Usage: bash scripts/test.sh
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/src/rover_sim:$PWD/src/rover_nav:$PWD/src/rover_bench:$PYTHONPATH" OMP_NUM_THREADS=1
python3 -m pytest -q -p no:cacheprovider src/rover_sim/test src/rover_nav/test src/rover_bench/test "$@"
