# multi_robot_ros

ROS 2 Humble packages for decentralised multi-robot navigation on a TurtleBot3 fleet.

The algorithms were first tested in a 2D Python simulator. They now move to ROS 2 with Gazebo, and then to real TurtleBot3 robots. Everything here is written to run unchanged on the real fleet:
- Each robot runs in its own namespace (`tb3_1`, `tb3_2`...), with its planners on board (Raspberry Pi).
- Each robot gets the other robots on `/<robot>/neighbors` and never knows where they come from. Sources: simulator ground truth (reference, simulation only, available now), the robot's own lidar (next step), or poses shared between robots (later).
- Ground truth from the simulator is used only to evaluate runs and as that reference neighbour source, never by planners or controllers.

## Packages

| Package | Role |
|---|---|
| `mr_core` | The algorithms (MPC, ORCA, neighbour prediction, path following, lidar points), in plain Python with no ROS dependency, so they can be unit tested on their own |
| `mr_msgs` | Messages: `Neighbor`, `NeighborArray` (the other robots seen by a robot) |
| `mr_perception` | Neighbour sources: `ground_truth_neighbors` (simulation only); the lidar tracker comes next |
| `mr_control` | The controller node, one per robot: goal → path from Nav2 → MPC or ORCA → `cmd_vel` |
| `mr_bringup` | Launch files, scenarios, Nav2 and controller settings, maps, tools (`save_map`, `send_goals`) |
| `mr_evaluation` | Checks and metrics: `localization_check`, `path_check`; run metrics to come |

## Requirements

- Ubuntu 22.04 and ROS 2 Humble.
- Gazebo Classic, the TurtleBot3 packages and the Nav2 parts used here:
  ```bash
  sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-teleop \
      ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-nav2-amcl ros-humble-nav2-planner \
      ros-humble-nav2-theta-star-planner ros-humble-nav2-lifecycle-manager ros-humble-nav2-rviz-plugins
  ```
- Python packages not available through apt or rosdep, installed for the system Python (ROS does not run from a virtual environment):
  ```bash
  pip3 install --user casadi        # MPC
  ```
  `rvo2` (ORCA) is compiled from source. Build it in a throwaway virtual environment, so the build cannot pick up apt's `pythran`/`scipy` (they break when numpy 2 is installed with pip), then install the result for the system Python:
  ```bash
  python3 -m venv /tmp/rvo2build && /tmp/rvo2build/bin/pip install -U pip setuptools wheel Cython
  /tmp/rvo2build/bin/pip wheel --no-build-isolation --no-deps -w /tmp/rvo2wheel \
      "pyrvo2 @ git+https://github.com/sybrenstuvel/Python-RVO2.git"
  pip3 install --user --no-deps /tmp/rvo2wheel/pyrvo2-*.whl
  ```
- Do not install a newer `setuptools` with pip: with it, `colcon build --symlink-install` silently copies files instead of linking them.

## Build

```bash
cd ~/m2_robotics_ws
colcon build --symlink-install
source install/setup.bash
```

With `--symlink-install`, edits to Python, launch and YAML files apply without rebuilding; rebuild after adding a file.

Run the tests:

```bash
colcon test && colcon test-result --verbose
```

## Running a scenario

```bash
ros2 launch mr_bringup sim_scenario.launch.py scenario:=scenario_02_cross   # Gazebo + RViz, robots wait
ros2 run mr_bringup send_goals scenario_02_cross                            # all robots start together
```

All robots are TurtleBot3 burgers. For each robot this runs its Gazebo model, localisation on the scenario's map (map_server + AMCL), its global planner (Nav2 planner_server, Theta*) and its controller (MPC or ORCA, chosen per robot in the scenario). The scenario's map must exist in `mr_bringup/maps` (see below).

Useful checks while a scenario runs:

```bash
ros2 run mr_evaluation localization_check            # AMCL pose vs Gazebo truth
ros2 run mr_evaluation path_check scenario_02_cross  # global path to each goal, with clearance
```

Making a map for a scenario (one robot, driven by hand):

```bash
ros2 launch mr_bringup slam_mapping.launch.py scenario:=scenario_02_cross
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
ros2 run mr_bringup save_map scenario_02_cross       # writes mr_bringup/maps/scenario_02_cross.*
```

## Real robots

Each robot runs everything for itself on its Raspberry Pi (`robot.launch.py`: drivers, localisation, planning, control, shared poses); the PC only shows RViz and sends goals. Network, clocks, robot set-up, mapping the room and the first tests: see [docs/real_robots.md](docs/real_robots.md).

```bash
ros2 launch mr_bringup robot.launch.py scenario:=real_one robot:=tb3_1   # on robot tb3_1
ros2 launch mr_bringup real_rviz.launch.py scenario:=real_one            # on the PC
ros2 run mr_bringup send_goals real_one                                  # on the PC
```

## Layout of `mr_bringup`

Each folder below is installed to `share/mr_bringup/`, keeping its sub-folders.

```
launch/            sim_scenario.launch.py, slam_mapping.launch.py (simulation)
                   robot.launch.py (on each robot), real_rviz.launch.py, real_mapping.launch.py (PC)
config/            amcl.yaml, planner.yaml, controller.yaml, slam_toolbox_mapping.yaml
config/scenarios/  Scenarios: room, map, neighbour source, robots (controller, start, goal)
maps/              Maps used for localisation and global planning (made with SLAM)
mr_bringup/        Python helpers: scenario loading, launch building blocks, RViz config, tools
```
