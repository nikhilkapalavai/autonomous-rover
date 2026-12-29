#!/usr/bin/env bash
# Installs ROS 2 Jazzy and the packages this project uses on Ubuntu 24.04.
# Usage: sudo bash scripts/setup_ros.sh
# Safe to run more than once.
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "Run this with sudo." >&2
  exit 1
fi

. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "noble" ]; then
  echo "This script needs Ubuntu 24.04 (noble); found ${PRETTY_NAME:-unknown}." >&2
  exit 1
fi

export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y locales curl ca-certificates software-properties-common
locale-gen en_US.UTF-8
add-apt-repository -y universe

# ros2-apt-source adds the ROS repository and keeps its signing key up to date.
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  latest_url=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
    https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
  version="${latest_url##*/}"
  deb=$(mktemp --suffix=.deb)
  curl -fsSL -o "$deb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb"
  dpkg -i "$deb"
  rm -f "$deb"
fi

apt-get update
apt-get install -y \
  ros-jazzy-desktop \
  ros-jazzy-webots-ros2 \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-robot-localization \
  ros-dev-tools \
  python3-pytest \
  rsync \
  xvfb

# A Linux copy of Webots, for running tests without a window.
if [ ! -d /usr/local/webots ]; then
  deb=$(mktemp --suffix=.deb)
  curl -fsSL -o "$deb" \
    https://github.com/cyberbotics/webots/releases/download/R2025a/webots_2025a_amd64.deb
  chmod 644 "$deb"
  apt-get install -y "$deb"
  rm -f "$deb"
fi

echo
echo "Installed:"
dpkg-query -W -f='  ${Package} ${Version}\n' \
  ros-jazzy-desktop ros-jazzy-webots-ros2 ros-jazzy-navigation2 ros-jazzy-slam-toolbox
