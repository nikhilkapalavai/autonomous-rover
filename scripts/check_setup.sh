#!/usr/bin/env bash
# Checks the whole setup: starts the sample robot in Webots, drives it forward
# from ROS 2 and confirms that it moved. Takes about a minute.
# Usage: bash scripts/check_setup.sh
set -eo pipefail
cd "$(dirname "$0")/.."
bash scripts/build.sh > /dev/null
source "$HOME/rover_ws/install/setup.bash"

log=$(mktemp)
setsid ros2 launch rover_sim sample_robot.launch.py > "$log" 2>&1 &
launch_pid=$!
cleanup() {
  kill -INT -- "-$launch_pid" 2>/dev/null || true
  for _ in 1 2 3 4 5 6; do
    kill -0 -- "-$launch_pid" 2>/dev/null || return 0
    sleep 1
  done
  kill -KILL -- "-$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT

read_x() {
  timeout 4 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose.position.x \
    2>/dev/null | head -n 1
}

start=""
deadline=$((SECONDS + 40))
while [ -z "$start" ] && [ "$SECONDS" -lt "$deadline" ]; do
  start=$(read_x || true)
done
if [ -z "$start" ]; then
  echo "FAIL: no position data from the robot. Last lines of the launch log:"
  tail -n 15 "$log"
  exit 1
fi

timeout 5 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {stamp: now, frame_id: base_link}, twist: {linear: {x: 0.1}}}' > /dev/null 2>&1 || true

end=$(read_x || true)
scan=$(timeout 5 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field range_max 2>/dev/null \
  | head -n 1 || true)

echo "Position before: $start m, after: ${end:-unknown} m"
echo "Lidar data: ${scan:+received, range up to $scan m}"
if awk -v a="$start" -v b="${end:-$start}" 'BEGIN { exit !(b - a > 0.1) }' && [ -n "$scan" ]; then
  echo "PASS: ROS 2 can drive the robot and read its lidar."
else
  echo "FAIL: the robot did not move far enough, or there was no lidar data."
  tail -n 15 "$log"
  exit 1
fi
