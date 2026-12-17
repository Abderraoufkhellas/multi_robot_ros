"""
Watch the real robots from the PC: RViz only. All algorithms run on the robots.

Usage, on the PC, once every robot runs robot.launch.py:
    ros2 launch mr_bringup real_rviz.launch.py scenario:=real_two
then start all robots together:
    ros2 run mr_bringup send_goals real_two

RViz shows, for each robot of the scenario, what its own nodes publish over
Wi-Fi: map, scan, AMCL particles, global path and the MPC's predicted path.
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario
from mr_bringup.sim import find_scenario


def launch_setup(context):
    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))
    names = [r.name for r in scenario.robots]
    path = os.path.join(tempfile.mkdtemp(prefix='mr_rviz_'), 'real.rviz')
    with open(path, 'w') as f:
        f.write(rviz_config(names, map_topic=f'/{names[0]}/map', navigation=True))
    return [Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                 arguments=['-d', path])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='real_one',
                              description='Scenario name (in config/scenarios) or path'),
        OpaqueFunction(function=launch_setup),
    ])
