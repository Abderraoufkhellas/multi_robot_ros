# Real robots

Each robot runs everything on its Pi (`robot.launch.py`). The PC runs RViz and sends goals.

## Network

- PC and robots on the same router (campus Wi-Fi often blocks multicast).
- `ROS_DOMAIN_ID=42` everywhere. PC firewall off: `sudo ufw disable`.
- Test: `ros2 multicast receive` on a robot, `ros2 multicast send` on the PC.

## Clocks (chrony)

```bash
sudo apt install chrony
# PC, /etc/chrony/chrony.conf, add:   allow 192.168.0.0/16   and   local stratum 10
# Robot, same file: comment the "pool" lines, add:   server <PC_IP> iburst
sudo systemctl restart chrony
chronyc tracking          # on robots: offset of a few ms
```

## Robot install (once)

Ubuntu 22.04 + Humble + OpenCR firmware from the ROBOTIS e-Manual, then:

```bash
sudo apt install ros-humble-turtlebot3-bringup ros-humble-hls-lfcd-lds-driver ros-humble-xacro \
    ros-humble-nav2-map-server ros-humble-nav2-amcl ros-humble-nav2-planner \
    ros-humble-nav2-theta-star-planner ros-humble-nav2-costmap-2d \
    ros-humble-nav2-lifecycle-manager ros-humble-nav2-msgs \
    python3-colcon-common-extensions python3-pip git chrony
pip3 install --user casadi

mkdir -p ~/m2_robotics_ws/src && cd ~/m2_robotics_ws/src
git clone https://github.com/Abderraoufkhellas/multi_robot_ros.git
cd ~/m2_robotics_ws && colcon build --symlink-install \
    --packages-select mr_msgs mr_core mr_perception mr_control mr_bringup
```

`~/.bashrc` on the robot:

```bash
source /opt/ros/humble/setup.bash
source ~/m2_robotics_ws/install/setup.bash
export ROS_DOMAIN_ID=42
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-01          # or LDS-02
```

Update a robot (after `git push` on the PC):

```bash
cd ~/m2_robotics_ws/src/multi_robot_ros && git pull
cd ~/m2_robotics_ws && colcon build --symlink-install \
    --packages-select mr_msgs mr_core mr_perception mr_control mr_bringup
```

## Check a robot

```bash
ros2 launch mr_bringup robot.launch.py robot:=tb3_1 drivers_only:=true   # robot
ros2 topic hz /tb3_1/scan                                                 # PC: ~5 Hz
ros2 run tf2_tools view_frames                                            # PC: all frames start with tb3_1/
ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
```

## Map the room (once)

Tape an origin mark and a +x arrow on the floor. tb3_1 on the mark, facing +x, drivers running.

```bash
ros2 launch mr_bringup real_mapping.launch.py      # PC
# drive with teleop until the map is complete, then:
ros2 run mr_bringup save_map real_one              # PC → maps/real_room.*
git add -A && git commit -m "Real room map" && git push
```

Set the goals in `real_one.yaml` / `real_two.yaml` (metres from the mark), push, then update the robots.

## Run

```bash
# one robot (tb3_1 on the mark, facing +x)
ros2 launch mr_bringup robot.launch.py scenario:=real_one robot:=tb3_1    # robot
ros2 launch mr_bringup real_rviz.launch.py scenario:=real_one             # PC
ros2 run mr_bringup send_goals real_one                                   # PC

# two robots (start poses in real_two.yaml)
ros2 launch mr_bringup robot.launch.py scenario:=real_two robot:=tb3_1    # robot tb3_1
ros2 launch mr_bringup robot.launch.py scenario:=real_two robot:=tb3_2    # robot tb3_2
ros2 launch mr_bringup real_rviz.launch.py scenario:=real_two             # PC
ros2 run mr_bringup send_goals real_two                                   # PC
```

Before `send_goals`: the scan must lie on the map's walls in RViz.
Stop: Ctrl+C in the robot's terminal. Keep a hand near the power switch.
If the MPC solve time (logged every 10 s) exceeds 100 ms, use `controller: orca` (needs rvo2 on the robot, see README).

## Problems

| Symptom | Cause |
|---|---|
| PC doesn't see `/tb3_1/...` | domain ID, multicast blocked, firewall |
| `Timed out waiting for transform ... to map` | drivers not running, or no scan |
| AMCL drops frame `base_scan` | official bringup used instead of `robot.launch.py` |
| TF "extrapolation" errors | clocks not synced |
| `/tb3_1/neighbors` empty | other robot not localised, or clocks off by > 1 s |
