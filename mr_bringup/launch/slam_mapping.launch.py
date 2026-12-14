"""
Map a scenario's room with SLAM: one robot, driven by hand, draws the map.

Usage:
    ros2 launch mr_bringup slam_mapping.launch.py scenario:=scenario_02_cross
then, in a second terminal, drive the robot:
    ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/tb3_1/cmd_vel
and, once the whole room is drawn, save the map (in a third terminal):
    ros2 run mr_bringup save_map scenario_02_cross

What runs:
- Gazebo with the scenario's world and only ONE robot (the first of the
  scenario, or the one named by robot:=). Other robots would be drawn into the
  map as walls, and the map must hold only what never moves.
- slam_toolbox: reads /tb3_1/scan and /tb3_1/odom, builds the map on /map, and
  publishes map -> tb3_1/odom (where the robot is in the map being built).
- RViz showing the map as it grows.

The robot starts at its scenario start position but facing +x (yaw 0).
slam_toolbox puts the map's origin where the robot starts, so the map is the
room shifted by the start position, without rotation; save_map undoes that
shift, so the saved map uses the scenario's coordinates.
"""

import dataclasses
import os
import shutil
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario, mapping_robot
from mr_bringup.sim import BRINGUP, find_scenario, gazebo_actions, robot_actions, world_path


def launch_setup(context):
    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))
    robot = mapping_robot(scenario, LaunchConfiguration('robot').perform(context))

    tmp = tempfile.mkdtemp(prefix=f'mr_slam_{scenario.name}_')
    actions = [RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, ctx: shutil.rmtree(tmp, ignore_errors=True)))]
    actions += gazebo_actions(world_path(scenario, tmp))
    # slam_toolbox publishes map -> odom, so no fixed transform here.
    actions += robot_actions(robot, tmp, map_to_odom=False)

    actions.append(Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[
            os.path.join(BRINGUP, 'config', 'slam_toolbox_mapping.yaml'),
            {'use_sim_time': True,
             'odom_frame': f'{robot.name}/odom',
             'base_frame': f'{robot.name}/base_footprint',
             'scan_topic': f'/{robot.name}/scan'},
        ]))

    rviz_path = os.path.join(tmp, 'slam.rviz')
    with open(rviz_path, 'w') as f:
        f.write(rviz_config(dataclasses.replace(scenario, robots=[robot]), map_topic='/map'))
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', rviz_path], parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz'))))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='scenario_02_cross',
            description='Scenario name (in config/scenarios) or path to a .yaml'),
        DeclareLaunchArgument(
            'robot', default_value='',
            description='Name of the robot that maps (default: the first of the scenario)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        OpaqueFunction(function=launch_setup),
    ])
