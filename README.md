# Autonomous Rover

A small indoor robot that maps a room with lidar and drives itself to a goal
without hitting anything. It is built in simulation first, then as real hardware.

| Crossing a busy room | Following a person |
| --- | --- |
| ![The rover crosses a room while orange obstacles move around](docs/media/avoid.gif) | ![The rover follows two orange posts, the legs of a walking person](docs/media/follow.gif) |

Both are Webots recordings, shown at twice real speed. The rover is blue, moving obstacles and
the person's legs are orange, and the goal is green. There is also a clip of it
[exploring a room by itself](docs/media/explore.mp4).

## Status

Everything below works in simulation. The real rover has not been built yet.

- **Goes where you tell it:** "go to the desk, wait 5 seconds, then come back"
- **Explores and maps** a room it has never seen
- **Follows a person** walking slowly, using only the lidar. It kept up in 51 of 56 new rooms
  in a quick simulator, and in 3 of 4 rooms in Webots.
- **Avoids obstacles**, including ones that turn, stop and start

[How it works](docs/WALKTHROUGH.md) explains every part.

## Results so far

Rooms where the rover reached the goal without hitting anything, on rooms never used
while building it:

| | 300 busy rooms | 100 normal rooms |
| --- | --- | --- |
| My planner, with learned margins | 99.3% | 98% |
| Nav2 (its MPPI controller) | 92.0% | 97% |

My planner estimates how obstacles are moving and this Nav2 setup does not, which is
probably most of the difference in busy rooms. The learned margins did no better than fixed
ones, even with faster obstacles. These numbers are from the second of two rounds, and the first gave the same picture.
[Full results and what went wrong](docs/results/README.md).

## Try it

    bash scripts/demo.sh                 # type commands to the rover
    bash scripts/demo.sh 1002 follow     # a room with a person to follow

## Add-on: road damage

[`road_damage`](road_damage) looks for cracks and potholes in street photos with GPS and ranks
stretches of road by repair priority. On 961 photos of streets it had never seen, the detector scored
F1 0.68. It is good at cracks and weak on potholes. How well it does on the map's own phone photos has
not been measured yet.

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
