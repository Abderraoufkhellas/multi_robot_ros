# multi_robot_ros

ROS 2 Humble packages for decentralised multi-robot navigation on a TurtleBot3 fleet.

The algorithms were first tested in a 2D Python simulator. They now move to ROS 2 with Gazebo, and then to real TurtleBot3 robots. Everything here is written to run unchanged on the real fleet:
- Robots do not communicate with each other.
- Each robot estimates the positions and speeds of the others from its own lidar.
- Each robot runs in its own namespace, with its planners running on board (Raspberry Pi).
- Ground truth from the simulator is used only to evaluate runs.

## Packages

| Package | Role |
|---|---|
| `mr_core` | The algorithms (MPC, ORCA, neighbour prediction, tracking), in plain Python with no ROS dependency, so they can be unit tested on their own |
| `mr_perception` | Finds and tracks the other robots in the lidar scan |
| `mr_control` | The local planner node (MPC or ORCA, publishes `cmd_vel`) and the mission node (gets the global path from Nav2) |
| `mr_bringup` | Launch files, scenarios, Nav2 settings, Gazebo worlds, maps and RViz configs |
| `mr_evaluation` | Records metrics for each run (time to goal, path length, smallest distance between robots) |

The packages are empty for now. Each one is filled in when its step of the port is reached.

## Requirements

- Ubuntu 22.04 and ROS 2 Humble
- Gazebo Classic and the TurtleBot3 packages: install commands to be added
- Python packages that are not available through rosdep: `casadi`, and `rvo2` (built from source): install commands to be added

## Build

```bash
cd ~/m2_robotics_ws
colcon build --symlink-install
source install/setup.bash
```

Run the tests:

```bash
colcon test && colcon test-result --verbose
```

## Layout of `mr_bringup`

Each folder below is installed to `share/mr_bringup/`, keeping its sub-folders.

```
launch/            Launch files
config/scenarios/  Scenarios: robots, start poses, goals, planner choice
config/nav2/       Nav2 settings for each TurtleBot3 model
worlds/            Gazebo worlds
maps/              Maps used for localisation and global planning
rviz/              RViz configs
```
