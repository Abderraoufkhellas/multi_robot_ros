# Real robots: setup and first tests

Each robot runs **everything for itself on its Raspberry Pi**: its drivers and its
algorithms (localisation, planning, control, shared poses). The robots exchange only
their poses, over Wi-Fi. The PC only watches (RViz) and sends the goals.

```
 Robot tb3_1 (Raspberry Pi)                               Robot tb3_2 (Raspberry Pi)
 ┌────────────────────────────────────┐                  ┌────────────────────────────────────┐
 │ robot.launch.py robot:=tb3_1        │                  │ robot.launch.py robot:=tb3_2        │
 │  drivers: lidar, motors, frames     │                  │  drivers: lidar, motors, frames     │
 │  map_server + amcl                  │   /fleet/states  │  map_server + amcl                  │
 │  planner_server                     │◄───── Wi-Fi ────►│  planner_server                     │
 │  controller (MPC / ORCA)            │   (poses only)   │  controller (MPC / ORCA)            │
 │  shared_neighbors                   │                  │  shared_neighbors                   │
 └────────────────────────────────────┘                  └────────────────────────────────────┘
                     ▲ goals, display                                ▲
                     └──────────────── PC: real_rviz.launch.py, send_goals ┘
```

Because the scans, odometry and commands never leave the robot, Wi-Fi only carries the
shared poses (10 small messages per second per robot), the goals, and what RViz displays.

## 1. Network

- **All machines on the same network.** A dedicated Wi-Fi router is best. University
  and office networks often block multicast, which ROS 2 needs to discover the other
  machines, or isolate clients from each other.
- **The same `ROS_DOMAIN_ID=42`** on the PC (already in `~/.bashrc`) and on every robot.
- **Same ROS middleware everywhere:** the Humble default (Fast DDS). Do not set
  `RMW_IMPLEMENTATION` on one machine only.
- `ROS_LOCALHOST_ONLY` must be unset or `0` everywhere.
- The PC firewall must let ROS traffic through. Check with `sudo ufw status`; if it says
  `active`, turn it off for the tests: `sudo ufw disable`.
- Give each robot a fixed IP address (a DHCP reservation in the router), and write
  down which robot is which. Put a `tb3_1` / `tb3_2` label on each robot.

Check that discovery works between two machines:
```bash
ros2 multicast receive        # on the robot
ros2 multicast send           # on the PC: the robot must print "Hello World!"
```

## 2. Clocks: chrony

Shared poses and TF carry each machine's time. If two robots' clocks differ by 0.5 s,
each places the other 11 cm wrong (at 0.22 m/s), and a robot more than 1 s off is
ignored as "silent". The PC is the time server, and the robots follow it.

On the PC:
```bash
sudo apt install chrony
sudo nano /etc/chrony/chrony.conf     # add these two lines at the end:
#   allow 192.168.0.0/16              (your router's network, e.g. 192.168.1.0/24)
#   local stratum 10
sudo systemctl restart chrony
```
On each robot:
```bash
sudo nano /etc/chrony/chrony.conf     # comment out the "pool ..." lines, add:
#   server <PC_IP> iburst
sudo systemctl restart chrony
chronyc tracking                      # "System time" must be a few ms or less
```

## 3. Each robot (Raspberry Pi): install once

Assumes the ROBOTIS e-Manual "SBC setup" (Ubuntu 22.04 + ROS 2 Humble) and
"OpenCR setup" (Humble firmware) are done.

**ROS packages:**
```bash
sudo apt update
sudo apt install ros-humble-turtlebot3-bringup ros-humble-hls-lfcd-lds-driver ros-humble-xacro \
    ros-humble-nav2-map-server ros-humble-nav2-amcl ros-humble-nav2-planner \
    ros-humble-nav2-theta-star-planner ros-humble-nav2-costmap-2d \
    ros-humble-nav2-lifecycle-manager ros-humble-nav2-msgs \
    python3-colcon-common-extensions python3-pip chrony
# LDS-02 lidar only: install ld08_driver as the e-Manual explains.
```

**Python packages for the controllers:**
```bash
pip3 install --user casadi            # MPC
```
For ORCA, also `rvo2`, built from source exactly as in the main README (needs
`sudo apt install cmake build-essential python3-dev python3-venv`).

**Our code**, copied from the PC (the repository has no remote yet), then built on the robot:
```bash
# on the PC, for each robot:
rsync -av --exclude .git ~/m2_robotics_ws/src/multi_robot_ros/ \
      ubuntu@<ROBOT_IP>:~/m2_robotics_ws/src/multi_robot_ros/
# on the robot:
cd ~/m2_robotics_ws
colcon build --symlink-install --packages-select mr_msgs mr_core mr_perception mr_control mr_bringup
```
The first build takes several minutes on a Pi (mr_msgs generates C++ code).
Run the same `rsync` + `colcon build` again whenever the code, a scenario or a map changes.

**At the end of `~/.bashrc` on the robot:**
```bash
source /opt/ros/humble/setup.bash
source ~/m2_robotics_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-01          # or LDS-02: it is written on the lidar
```

## 4. First checks (robot drivers running)

On the robot:
```bash
ros2 launch mr_bringup robot.launch.py robot:=tb3_1 drivers_only:=true
```
On the PC:
```bash
ros2 topic list | grep tb3_1                    # /tb3_1/scan, /tb3_1/odom, /tb3_1/cmd_vel …
ros2 topic hz /tb3_1/scan                       # about 5 Hz
ros2 run tf2_ros tf2_echo tb3_1/odom tb3_1/base_scan     # must print a transform
ros2 run tf2_tools view_frames                  # frames.pdf: all names start with tb3_1/
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel   # it moves
```
In `view_frames`, the tree must be `tb3_1/odom → tb3_1/base_footprint → tb3_1/base_link →
tb3_1/base_scan`. If `odom` and `base_footprint` have no prefix, the robot's
`turtlebot3_node` is too old: `sudo apt update && sudo apt upgrade` on the robot.

## 5. Map the room (once)

Mapping is a one-time preparation, so slam_toolbox runs on the PC; the result is then
copied to every robot.

1. Choose the room's origin: a free spot, and a direction that will be +x. Mark both on
   the floor with tape. All real scenarios use this spot as (0, 0).
2. Put tb3_1 on the mark, facing +x, with its drivers running
   (`robot.launch.py robot:=tb3_1 drivers_only:=true`).
3. On the PC:
   ```bash
   ros2 launch mr_bringup real_mapping.launch.py
   ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
   ```
   Drive slowly through the whole area until RViz shows closed walls. Come back to the start.
4. Save the map:
   ```bash
   ros2 run mr_bringup save_map real_one          # writes mr_bringup/maps/real_room.yaml + .pgm
   ```
5. Edit the goals in `config/scenarios/real_one.yaml` and `real_two.yaml` to free spots of
   your map. Positions are metres from the origin mark: x along the +x tape.
6. Copy the map and scenarios to every robot, and rebuild there (step 3: `rsync` +
   `colcon build`). New files need a rebuild to be installed.

## 6. One robot drives itself

1. tb3_1 on the origin mark, facing +x (its start pose in `real_one.yaml`). Stop the
   drivers-only launch if it is still running.
2. On the robot:
   ```bash
   ros2 launch mr_bringup robot.launch.py scenario:=real_one robot:=tb3_1
   ```
   Wait for "Managed nodes are active" twice (localisation, then planning).
3. On the PC:
   ```bash
   ros2 launch mr_bringup real_rviz.launch.py scenario:=real_one
   ```
   The red scan points must lie on the map's walls. If they don't, AMCL starts in the wrong
   place: put the robot on its mark and restart its launch, or set its pose with RViz's
   "2D Pose Estimate" after changing that tool's topic to `/tb3_1/initialpose`.
4. Start it, from the PC:
   ```bash
   ros2 run mr_bringup send_goals real_one
   ```
5. **To stop: Ctrl+C in the robot's launch terminal** (its controller sends a last zero
   command). Keep a hand near the power switch anyway.

## 7. Two robots

1. Both robots on their marks from `real_two.yaml`: tb3_1 at (0, 0) facing +x, tb3_2 at
   (2, 0.3) facing −x.
2. On each robot:
   ```bash
   ros2 launch mr_bringup robot.launch.py scenario:=real_two robot:=tb3_1     # on tb3_1
   ros2 launch mr_bringup robot.launch.py scenario:=real_two robot:=tb3_2     # on tb3_2
   ```
3. On the PC:
   ```bash
   ros2 launch mr_bringup real_rviz.launch.py scenario:=real_two
   ros2 topic echo /tb3_1/neighbors --once     # must list tb3_2 (shared poses)
   ros2 run mr_bringup send_goals real_two
   ```

## Computing power on the Pi

The MPC was never timed on a Pi. Each robot logs its solve time every 10 s
(`mpc solve time … median … ms, max … ms`). It must stay well below 100 ms. If it doesn't,
switch the robot to ORCA (`controller: orca` in the scenario, then copy and rebuild):
ORCA takes under 2 ms on the PC.

## When something is wrong

| Symptom | Likely cause |
|---|---|
| PC does not see `/tb3_1/...` topics | different `ROS_DOMAIN_ID`, network blocks multicast, PC firewall, `ROS_LOCALHOST_ONLY=1` |
| `package 'mr_bringup' not found` on the robot | workspace not built, or `install/setup.bash` not sourced in that terminal |
| `No module named 'casadi'` and the launch stops | `pip3 install --user casadi` on the robot |
| `Timed out waiting for transform from tb3_1/base_footprint to map`, repeating | drivers not running, or AMCL has no scan yet (check `ros2 topic hz /tb3_1/scan`) |
| AMCL: `Message Filter dropping message: frame 'base_scan'` | the official turtlebot3_bringup launch was used instead of `robot.launch.py` |
| TF errors about "extrapolation into the future/past" | clocks not synchronised: check `chronyc tracking` on each robot |
| Robot does not move | `ros2 topic info /tb3_1/cmd_vel` must show 1 subscription (turtlebot3_node); check the motor switch and battery |
| `/tb3_1/neighbors` empty with two robots | the other robot is not localised yet, or clocks differ by more than 1 s |
