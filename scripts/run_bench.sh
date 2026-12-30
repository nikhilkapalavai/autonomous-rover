#!/usr/bin/env bash
# Starts the simulator and navigation, runs one program from rover_bench, then
# closes everything. Several can run at once if each has its own number.
# Webots runs hidden. Set WINDOW=true to watch, MAX_PACE to change the
# speed, and MARGINS to none, fixed or learned.
# Usage: bash scripts/run_bench.sh <number> <custom|nav2> <program> [options]
# Example: bash scripts/run_bench.sh 1 custom map_and_drive --seed 1002
set -eo pipefail
cd "$(dirname "$0")/.."
number=$1 controller=$2 program=$3
shift 3
source "$HOME/rover_ws/install/setup.bash"
export ROS_DOMAIN_ID=$((20 + number)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OMP_NUM_THREADS=2
# The benchmark tests avoidance by itself, so the simulator supplies the position.
# Set MAPPING=true to test the whole system, finding its own position as it goes.
mapping=true
[ "$program" = benchmark ] && mapping=${MAPPING:-false}
true_position=true
[ "$mapping" = true ] && true_position=false
logs="$HOME/rover_ws/run_logs/$number"
mkdir -p "$logs"

port=$((1240 + number))

# On WSL, Webots runs on the Windows side and can outlive this script. A leftover
# one would keep its port, and the next run would connect to it by mistake.
close_webots() {
  [ "${WINDOW:-false}" = true ] && command -v powershell.exe > /dev/null || return 0
  powershell.exe -NoProfile -Command "Get-NetTCPConnection -State Listen -LocalPort $port \
    -ErrorAction SilentlyContinue | ForEach-Object { Get-Process -Id \$_.OwningProcess } | \
    Where-Object ProcessName -eq 'webots-bin' | Stop-Process -Force" > /dev/null 2>&1 || true
}
close_webots

# Webots needs a screen even when hidden. Each run gets its own virtual one,
# because several starting at once can otherwise pick the same screen and hang.
screen_pid=
if [ "${WINDOW:-false}" != true ]; then
  export ROVER_VIRTUAL_SCREEN=":$((100 + number))"
  Xvfb "$ROVER_VIRTUAL_SCREEN" -screen 0 640x480x24 > /dev/null 2>&1 &
  screen_pid=$!
fi

setsid ros2 launch rover_sim sim.launch.py port:="$port" \
  true_position:="$true_position" window:="${WINDOW:-false}" max_pace:="${MAX_PACE:-3}" > "$logs/sim.log" 2>&1 &
sim=$!
setsid ros2 launch rover_nav nav.launch.py controller:="$controller" mapping:="$mapping" \
  margins:="${MARGINS:-learned}" \
  decision_log:="$logs/decisions.jsonl" > "$logs/nav.log" 2>&1 &
nav=$!
cleanup() {
  trap '' INT TERM
  close_webots
  kill -INT -- "-$sim" "-$nav" 2>/dev/null || true
  for _ in 1 2 3 4 5 6; do
    kill -0 -- "-$sim" 2>/dev/null || kill -0 -- "-$nav" 2>/dev/null || return 0
    sleep 1
  done
  kill -KILL -- "-$sim" "-$nav" 2>/dev/null || true
}
stop_screen() { [ -z "$screen_pid" ] || kill "$screen_pid" 2>/dev/null || true; }
trap "cleanup; stop_screen" EXIT
trap "exit 130" INT TERM

ros2 run rover_bench "$program" --controller "$controller" \
  $([ "$program" = benchmark ] && echo "--margins ${MARGINS:-learned}" \
    && [ "$mapping" = true ] && echo "--mapping") "$@"
