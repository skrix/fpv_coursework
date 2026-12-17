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
smoothing mode) live in `src/fpv_coursework/config/settings.json`. Each route point follows the
methodology formula `x = x0 − Δx`, `y = y0 − Δy` from the start pose `(x0, y0)`, and the drone
visits the points in order.

By the formula, point 5 is (−4.00, −0.80), which lies on a maze wall
(`docs/checkpoints/p5.png`). As the teacher allows for points on walls, only its x is changed:
point 5 is (−4.90, −0.80) (`dx` 4.9 instead of 4.0), 0.9 m from the wall centre and clear of the
0.7 m safety margin from its surface, on the side of point 4
(`docs/checkpoints/p5_moved.png`).

## Prerequisites

- Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic
- ArduPilot SITL with the ROS 2 and Gazebo integration (`ardupilot_gz`), built in `~/ardu_ws`:
  - https://ardupilot.org/dev/docs/SITL-setup-landingpage.html
  - https://ardupilot.org/dev/docs/ros2-install.html
  - https://ardupilot.org/dev/docs/ros2-gazebo.html
- SLAM and Python packages:

```bash
sudo apt install ros-humble-slam-toolbox python3-numpy python3-pytest python3-coverage
```

## Setup

`WORKSPACE_FOLDER` is the folder that contains `fpv_coursework`:

```bash
export WORKSPACE_FOLDER=$HOME/Labs
source $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework/setup.sh
```

`setup.sh` sources ROS 2, the ArduPilot workspace (`~/ardu_ws`, override with `ARDU_WS`) and this
workspace, and sets the Gazebo version and resource paths. Source it in every new terminal.

## Build

```bash
cd $WORKSPACE_FOLDER/fpv_coursework
colcon build --packages-select fpv_coursework --symlink-install
source src/fpv_coursework/setup.sh
```

## Run the mission

```bash
ros2 launch fpv_coursework coursework.launch.py
```

This starts Gazebo with the maze, ArduPilot SITL, RViz, slam_toolbox, `planner_node` and
`metrics_node`; `mission_node` starts 20 s later, once the simulation and the first map are up.
The drone takes off to 2 m, flies the five waypoints and lands, and `metrics_node` prints where it
saved the run summary.

| Argument | Default | Meaning |
|---|---|---|
| `sim` | `true` | start Gazebo, ArduPilot SITL and the ROS bridge |
| `view` | `true` | start RViz with the coursework view (map, LiDAR, route, planned path, goal) |
| `mission` | `true` | start `mission_node` after the delay |
| `tolerance` | from `settings.json` (0.2) | waypoint tolerance in m |
| `run_tag` | start time | name of the run summary file |

`ros2 launch fpv_coursework coursework.launch.py --show-args` lists them. To follow a run:

```bash
ros2 topic echo /mission/events
ros2 topic echo /planner/stats
```

### Node parameters

| Node | Parameter | Default |
|---|---|---|
| `mission_node` | `takeoff_altitude_m` | 2.0 |
| | `lookahead_m`, `slowdown_gain` | 0.5, 0.8 |
| | `waypoint_tolerance_m` | from `settings.json` |
| | `critical_distance_m`, `corridor_half_width_m`, `obstacle_hold_s` | 0.7, 0.4, 2.0 |
| | `timeout_system_s`, `timeout_prearm_s`, `timeout_takeoff_s` | 120, 120, 40 |
| | `timeout_no_path_s`, `timeout_segment_s`, `timeout_landing_s` | 15, 120, 60 |
| | `timeout_mission_s`, `timeout_data_s` | 900, 2 |
| `planner_node` | `start_snap_m`, `goal_snap_m`, `blockage_margin_m` | 1.0, 0.5, 0.5 |
| | `unknown_cost`, `unknown_margin_m` | 2.0, 3.0 |
| `metrics_node` | `run_tag`, `results_dir` | start time, `~/fpv_runs` |
| `obstacle_node` | `name`, `x`, `y`, `z`, `seed` | `obstacle`, random, random, 1.5, random |
| | `min_ahead_m`, `max_ahead_m`, `step_m`, `wall_clearance_m`, `radius_m` | 2.0, 4.0, 0.25, 0.5, 0.22 |

## Tolerance study

The variant studies `waypoint_tolerance_m` at 0.10, 0.20 and 0.40 m. Run the mission once per
value, each from a fresh simulation:

```bash
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.10 run_tag:=tol_0.10
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.20 run_tag:=tol_0.20
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.40 run_tag:=tol_0.40
```

After each run, wait for `Saved run metrics to ...`, stop the launch with Ctrl+C and make sure
nothing is left running (see [Stopping](#stopping)). A run stopped with Ctrl+C before it ends is
still saved, with `failure` set to `interrupted`. Each `~/fpv_runs/tol_*_summary.json` holds
the tolerance and planner weight, success or failure, mission time, travelled distance, planned
length, planning time, expanded cells, straight and diagonal moves, turns, replans, the minimum
obstacle distance and the error at every waypoint with its mean and maximum. The report's tables
and charts are built from these files.

## Obstacles

Obstacles go on the drone's planned path (the blue line in RViz), never on a wall, the drone or a
waypoint. The map frame is the Gazebo world frame, so a point picked in RViz with the
`Publish Point` tool is also its Gazebo position:

```bash
ros2 topic echo /clicked_point --once
```

Spawn a 0.3 × 0.3 × 3 m column (`config/obstacle.sdf`, tall enough to cross the 2 m flight
altitude) at that point; give each obstacle its own name:

```bash
ros2 run fpv_coursework obstacle_node --ros-args -p name:=box1 -p x:=<x> -p y:=<y>
```

Without `x` and `y`, `obstacle_node` waits for the next planned path during the flight and puts the
column at a random point on it, 2–4 m ahead of the drone, at least 0.5 m from walls, and only
where the planner still finds a way around it. Set `seed` to repeat the same choice:

```bash
ros2 run fpv_coursework obstacle_node --ros-args -p name:=box2
```

For the static obstacle, launch without the mission and spawn the column in the open, already
mapped corridor ahead of the drone, towards the first route point (orange in RViz). The straight
line to that point can cross walls, so never place the column on it blindly. Then start the
mission in a second terminal:

```bash
ros2 launch fpv_coursework coursework.launch.py mission:=false
ros2 run fpv_coursework mission_node --ros-args -p use_sim_time:=true
```

Leave room beside the column: the planner keeps the 0.7 m safety margin from it, so a column in
the middle of a narrow corridor can leave no path. A box from the shapes toolbar at the top of
the Gazebo window works too, but the default 1 m cube stays below the flight altitude.

Expect one of:

- `Obstacle ahead, stopping` when the LiDAR sees it first: the drone hovers for 2 s, then asks for a
  new path around it;
- `Path blocked by a map update, replanning` when SLAM maps it first: the planner sends a new path
  and the drone switches to it.

## Tests

```bash
cd $WORKSPACE_FOLDER/fpv_coursework/src/fpv_coursework
python3 -m pytest test -q -m "not linter"   # unit tests
python3 -m pytest test -q -m linter         # flake8, pep257 and copyright checks
```

CI runs the unit tests and the linters on every pull request.

Coverage of the ROS-free core:

```bash
python3 -m coverage run --source=fpv_coursework/core -m pytest test -q -m "not linter"
python3 -m coverage report
```

## Stopping

Press Ctrl+C in the launch terminal. If Gazebo or SITL keep running:

```bash
pkill -f gz; pkill -f arducopter; pkill -f mavproxy
```
