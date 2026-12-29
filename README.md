# Autonomous Rover

A small indoor robot that maps a room with lidar and drives itself to a goal
without hitting anything. It is built in simulation first, then as real hardware.

## Status

Phase 0: setting up the tools. Nothing here drives yet.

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
