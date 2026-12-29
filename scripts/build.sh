#!/usr/bin/env bash
# Builds the ROS 2 packages in ~/rover_ws. The code is copied there first,
# because building inside the Windows folder is very slow from WSL.
# Usage: bash scripts/build.sh
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
workspace="$HOME/rover_ws"
mkdir -p "$workspace/src"
rsync -a --delete --exclude __pycache__ src/ "$workspace/src/"
cd "$workspace"
colcon build --symlink-install
