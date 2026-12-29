# Autonomous Rover

A small indoor robot that maps a room with lidar and drives itself to a goal
without hitting anything. It is built in simulation first, then as real hardware.

## Status

Phase 0 is done: ROS 2 drives a sample robot in Webots and reads its lidar.
Next is phase 1, the rover's own model and a first version that stops before obstacles.

## Setup

This runs on Windows 11, with ROS 2 inside WSL.

1. Install [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a) on Windows.
2. Install Ubuntu 24.04 from PowerShell: `wsl --install -d Ubuntu-24.04`
3. In Ubuntu, from this folder, install ROS 2: `sudo bash scripts/setup_ros.sh`
4. Check that everything works: `bash scripts/check_setup.sh`

The check opens Webots, drives the sample robot forward and confirms that its
wheels turned and its lidar works. It takes about a minute.

## Plan

| Phase | Finish line |
| --- | --- |
| 0. Setup | A sample Webots robot moves on a ROS 2 command |
| 1. Drive and stop | Wanders a room for 10 minutes without a collision |
| 2. Map and navigate | Maps a new room, then reaches 5 chosen points in a row |
| 3. Own avoidance and benchmark | Results from 100 randomized courses, reproducible with one command |
| 4. Build | The real rover drives a 2 m straight line, ending within 10 cm of the target |
| 5. Real-world test | 20 recorded runs compared with simulation |

## Tools

- Webots R2025a (simulation, on Windows)
- ROS 2 Jazzy on Ubuntu 24.04, through WSL
- SLAM Toolbox (mapping) and Nav2 (navigation, and the baseline to compare against)
- Python
