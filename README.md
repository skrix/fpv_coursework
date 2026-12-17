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
| | `critical_distance_m`, `corridor_half_width_m`, `obstacle_hold_s` | 1.0, 0.4, 2.0 |
| | `timeout_system_s`, `timeout_prearm_s`, `timeout_takeoff_s` | 120, 120, 40 |
| | `timeout_no_path_s`, `timeout_segment_s`, `timeout_landing_s` | 15, 120, 60 |
| | `timeout_mission_s`, `timeout_data_s` | 900, 2 |
| `planner_node` | `start_snap_m`, `goal_snap_m`, `blockage_margin_m` | 1.0, 0.5, 0.5 |
| | `unknown_cost`, `unknown_margin_m` | 2.0, 3.0 |
| `metrics_node` | `run_tag`, `results_dir` | start time, `~/fpv_runs` |

## Tolerance study

The variant studies `waypoint_tolerance_m` at 0.10, 0.20 and 0.40 m. Run the mission once per
value, each from a fresh simulation:

```bash
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.10 run_tag:=tol_0.10
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.20 run_tag:=tol_0.20
ros2 launch fpv_coursework coursework.launch.py tolerance:=0.40 run_tag:=tol_0.40
```

After each run, wait for `Saved run metrics to ...`, stop the launch with Ctrl+C and make sure
nothing is left running (see [Stopping](#stopping)). Each `~/fpv_runs/tol_*_summary.json` holds
the tolerance and planner weight, success or failure, mission time, travelled distance, planned
length, planning time, expanded cells, replans and the error at every waypoint. The report's
tables and charts are built from these files.

## Obstacles

Obstacles go on the drone's planned path (the blue line in RViz), never on a wall, the drone or a
waypoint. The map frame is the Gazebo world frame, so a point picked in RViz with the
`Publish Point` tool is also its Gazebo position:

```bash
ros2 topic echo /clicked_point --once
```

Spawn a static 0.3 × 0.3 × 3 m column at that point (tall enough to cross the 2 m flight altitude):

```bash
WORLD=$(gz service -l | sed -n 's|^/world/\([^/]*\)/create$|\1|p' | head -1)
box() {
  gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 2000 \
    --req "name: \"$1\" allow_renaming: true pose: {position: {x: $2, y: $3, z: 1.5}} \
sdf: '<sdf version=\"1.9\"><model name=\"box\"><static>true</static><link name=\"link\">\
<collision name=\"c\"><geometry><box><size>0.3 0.3 3</size></box></geometry></collision>\
<visual name=\"v\"><geometry><box><size>0.3 0.3 3</size></box></geometry></visual>\
</link></model></sdf>'"
}
box static_box <x> <y>    # before the flight
box dynamic_box <x> <y>   # during the flight, on the path ahead of the drone
```

For the static obstacle, launch without the mission, spawn the column between the drone and the
first route point (orange in RViz), then start the mission in a second terminal:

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

Coverage of the ROS-free core:

```bash
python3 -m coverage run --source=fpv_coursework/core -m pytest test -q -m "not linter"
python3 -m coverage report
```

CI runs both on every pull request.

## Stopping

Press Ctrl+C in the launch terminal. If Gazebo or SITL keep running:

```bash
pkill -f gz; pkill -f arducopter; pkill -f mavproxy
```

## Sources

1. Hart P. E., Nilsson N. J., Raphael B. A Formal Basis for the Heuristic Determination of Minimum
   Cost Paths. IEEE Transactions on Systems Science and Cybernetics. 1968. Vol. 4, no. 2.
   P. 100–107.
2. Pohl I. Heuristic search viewed as path finding in a graph. Artificial Intelligence. 1970.
   Vol. 1, no. 3–4. P. 193–204.
3. Macenski S., Jambrecic I. SLAM Toolbox: SLAM for the dynamic world. Journal of Open Source
   Software. 2021. Vol. 6, no. 61. 2783.
4. Macenski S., Foote T., Gerkey B., Lalancette C., Woodall W. Robot Operating System 2: Design,
   architecture, and uses in the wild. Science Robotics. 2022. Vol. 7, no. 66.
5. ArduPilot Dev Team. ROS 2 with Gazebo. URL: https://ardupilot.org/dev/docs/ros2-gazebo.html
6. Open Robotics. Gazebo Harmonic documentation. URL: https://gazebosim.org/docs/harmonic
7. Open Robotics. ROS 2 Humble documentation. URL: https://docs.ros.org/en/humble/
