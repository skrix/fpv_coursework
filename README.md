# FPV coursework: ArduPilot + ROS 2 + Gazebo

## Курсова робота: Програмно-апаратне забезпечення систем рухомих об’єктів
## Виконав: Шийка Андрій ІР-34 В-52

Variant 52: Weighted A* path planning (w = 1.5, octile heuristic, 8-connected grid) for an
ArduPilot quadcopter flying through the Gazebo maze on a map that slam_toolbox builds live.

## How it works

| Node | What it does |
|---|---|
| `planner_node` | Inflates `/map` by the 0.7 m safety margin, plans with Weighted A*, smooths the path until it is stable and replans when a map update blocks it. Publishes `/planner/path` and `/planner/stats`. |
| `mission_node` | Takes off, builds the five-waypoint route from the start pose (`config/settings.json`), follows each path with slowdown near its end, stops for obstacles seen by the LiDAR and lands. Any failure in the air lands the drone. |
| `metrics_node` | Records one run from `/mission/events`, `/planner/stats` and `/odometry` and writes `~/fpv_runs/<run_tag>_summary.json`. |

The variant values (route offsets, algorithm and weight, safety margin, speed, waypoint tolerance,
smoothing mode) live in `src/fpv_coursework/config/settings.json`.

## Prerequisites

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
- ArduPilot SITL with the ROS 2 and Gazebo integration (`ardupilot_gz`), built in `~/ardu_ws`:
  - https://ardupilot.org/dev/docs/SITL-setup-landingpage.html
  - https://ardupilot.org/dev/docs/ros2-install.html
  - https://ardupilot.org/dev/docs/ros2-gazebo.html
- SLAM and Python packages:

```bash
sudo apt install ros-humble-slam-toolbox python3-numpy python3-pytest
```

## Setup

`WORKSPACE_FOLDER` is the folder that contains `fpv_coursework`:

```bash
export WORKSPACE_FOLDER=$HOME/Labs
source $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework/setup.sh
```

`setup.sh` sources ROS 2, the ArduPilot workspace (`~/ardu_ws`, override with `ARDU_WS`) and this
workspace, and sets the Gazebo version and resource paths. Source it in every new terminal.
