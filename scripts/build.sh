#!/usr/bin/env bash
# Builds the ROS 2 packages into ~/rover_ws, outside the slower Windows folder.
# Usage: bash scripts/build.sh
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
workspace="$HOME/rover_ws"
mkdir -p "$workspace"
colcon --log-base "$workspace/log" build --symlink-install \
  --base-paths src --build-base "$workspace/build" --install-base "$workspace/install"
