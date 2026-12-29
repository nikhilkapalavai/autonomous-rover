#!/usr/bin/env bash
# Opens the rover in Webots and lets you type commands to it.
# Usage: bash scripts/demo.sh [seed] [normal|busy|follow]
# "follow" puts a person in the room, so you can say "follow me".
set -eo pipefail
cd "$(dirname "$0")/.."
seed=${1:-1002} kind=${2:-normal}
source "$HOME/rover_ws/install/setup.bash" 2>/dev/null || {
  bash scripts/build.sh
  source "$HOME/rover_ws/install/setup.bash"
}
export ROS_DOMAIN_ID=19 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
logs="$HOME/rover_ws/run_logs/demo"
mkdir -p "$logs"
setsid ros2 launch rover_sim sim.launch.py seed:="$seed" kind:="$kind" window:="${WINDOW:-true}" \
  port:=1239 > "$logs/sim.log" 2>&1 &
sim=$!
setsid ros2 launch rover_nav nav.launch.py > "$logs/nav.log" 2>&1 &
nav=$!
trap 'kill -INT -- "-$sim" "-$nav" 2>/dev/null; sleep 3; kill -KILL -- "-$sim" "-$nav" 2>/dev/null; true' EXIT
echo "Starting Webots and the rover. This takes about 20 seconds."
timeout 60 ros2 topic echo --once /map nav_msgs/msg/OccupancyGrid --field info.resolution > /dev/null || {
  echo "The rover did not start. The logs are in $logs."
  exit 1
}
ros2 run rover_nav talk
