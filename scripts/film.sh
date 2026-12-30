#!/usr/bin/env bash
# Films the rover doing one job in Webots. Needs Webots on Windows, through WSL.
# Usage: bash scripts/film.sh <seed> <normal|busy|follow> <seconds> <file.mp4> "<command>"
# Example: bash scripts/film.sh 1003 follow 60 docs/media/follow.mp4 "follow me"
# Use "goal" as the command to drive to the room's goal.
set -eo pipefail
cd "$(dirname "$0")/.."
seed=$1 kind=$2 seconds=$3 file=$4 command=$5
mkdir -p "$(dirname "$file")"
target=$(wslpath -m "$(realpath "$(dirname "$file")")")/$(basename "$file")
source "$HOME/rover_ws/install/setup.bash"
export ROS_DOMAIN_ID=18 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
logs="$HOME/rover_ws/run_logs/film"
mkdir -p "$logs"
setsid ros2 launch rover_sim sim.launch.py seed:="$seed" kind:="$kind" window:=true \
  port:=1238 movie:="$target" > "$logs/sim.log" 2>&1 &
sim=$!
setsid ros2 launch rover_nav nav.launch.py > "$logs/nav.log" 2>&1 &
nav=$!
trap 'kill -INT -- "-$sim" "-$nav" 2>/dev/null; sleep 4; kill -KILL -- "-$sim" "-$nav" 2>/dev/null; true' EXIT
python3 -m rover_bench.film --seed "$seed" --kind "$kind" --seconds "$seconds" --command "$command"
# Webots turns the pictures into a video after filming stops, which can take a while.
echo "Saving the video..."
for _ in $(seq 180); do
  grep -qE "Film saved|Could not film" "$logs/sim.log" && break
  sleep 1
done
grep -oE "Film saved.*|Could not film.*" "$logs/sim.log" || { echo "The video was never saved."; exit 1; }
