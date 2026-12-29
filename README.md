# Autonomous Rover

A small indoor robot that maps a room with lidar and drives itself to a goal
without hitting anything. It is built in simulation first, then as real hardware.

## Status

Everything below works in simulation. The real rover has not been built yet.

- **Goes where you tell it:** "go to the desk, wait 5 seconds, then come back"
- **Explores and maps** a room it has never seen
- **Follows a person** using only the lidar
- **Avoids obstacles**, including ones that turn, stop and start

[How it works](docs/WALKTHROUGH.md) explains every part.

## Results so far

Rooms where the rover reached the goal without hitting anything, on rooms never used
while building it:

| | 300 busy rooms | 100 normal rooms |
| --- | --- | --- |
| My planner, with learned margins | 98.0% | 97% |
| Nav2 (its MPPI controller) | 92.7% | 98% |

My planner estimates how obstacles are moving and this Nav2 setup does not, which is
probably most of the difference in busy rooms. The learned margins did not measurably
help. These are from round 1. A second round, on 300 new rooms, gave a similar picture, but
some of its runs are being repeated because the laptop was running slowly.
[Full results and what went wrong](docs/results/README.md).

## Try it

    bash scripts/demo.sh                 # type commands to the rover
    bash scripts/demo.sh 1002 follow     # a room with a person to follow

## Setup

This runs on Windows 11, with ROS 2 inside WSL.

1. Install [Webots R2025a](https://github.com/cyberbotics/webots/releases/tag/R2025a) on Windows.
2. Install Ubuntu 24.04 from PowerShell: `wsl --install -d Ubuntu-24.04`
3. In Ubuntu, from this folder, install ROS 2: `sudo bash scripts/setup_ros.sh`
4. Run the automated tests, which need no simulator: `bash scripts/test.sh`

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
