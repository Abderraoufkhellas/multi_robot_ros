"""
Map the real room with SLAM, with one real robot driven by hand.

slam_toolbox runs on the PC here: mapping is done once, before the tests, and
the saved map is then copied to every robot (see docs/real_robots.md).

Usage, on the PC, once the robot runs its drivers only:
    ros2 launch mr_bringup robot.launch.py robot:=tb3_1 drivers_only:=true   (on the robot)
and is standing on the room's origin mark, facing the room's +x direction:
    ros2 launch mr_bringup real_mapping.launch.py
drive it (second terminal):
    ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
and once the whole room is drawn, save the map (third terminal):
    ros2 run mr_bringup save_map real_one

slam_toolbox puts the map's (0, 0) where the robot starts, facing +x. That
spot is the origin of the real scenarios (real_one.yaml: tb3_1 starts at
0, 0, 0), so save_map shifts nothing and the map uses the scenario's
coordinates. Mark the spot and the +x direction on the floor.
"""

import os
import shutil
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

from mr_bringup.rviz_config import rviz_config
from mr_bringup.sim import BRINGUP


def launch_setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    tmp = tempfile.mkdtemp(prefix='mr_real_slam_')
    rviz_path = os.path.join(tmp, 'slam.rviz')
    with open(rviz_path, 'w') as f:
        f.write(rviz_config([robot], map_topic='/map'))
    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, ctx: shutil.rmtree(tmp, ignore_errors=True))),
        Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[os.path.join(BRINGUP, 'config', 'slam_toolbox_mapping.yaml'),
                        {'odom_frame': f'{robot}/odom',
                         'base_frame': f'{robot}/base_footprint',
                         'scan_topic': f'/{robot}/scan'}]),
        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='log',
            arguments=['-d', rviz_path], condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tb3_1',
                              description='The robot that maps'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        SetParameter(name='use_sim_time', value=False),   # real robot: real clock
        OpaqueFunction(function=launch_setup),
    ])
