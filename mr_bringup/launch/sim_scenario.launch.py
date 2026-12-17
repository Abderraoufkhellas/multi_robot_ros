"""
Run a scenario in Gazebo: the world, then everything for each robot (a burger).

Usage:
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=scenario_02_cross
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=/path/to/file.yaml gui:=false
    ros2 launch mr_bringup sim_scenario.launch.py neighbor_source:=shared
then, in a second terminal, start all robots together:
    ros2 run mr_bringup send_goals scenario_02_cross

For each robot (e.g. tb3_1), in its namespace (see mr_bringup/sim.py):
its Gazebo model and robot_state_publisher, its localisation on the
scenario's map (map_server + AMCL), its global planner (Theta*) and its local
controller (MPC or ORCA). Plus the scenario's neighbour source. The scenario
needs its map in mr_bringup/maps: make it with slam_mapping.launch.py.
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
from mr_bringup.scenario import load_scenario
from mr_bringup.sim import (control_actions, find_map, find_scenario, gazebo_actions,
                            localization_actions, neighbor_source_actions, planning_actions,
                            robot_actions, world_path)


def launch_setup(context):
    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))
    scenario.neighbor_source = (LaunchConfiguration('neighbor_source').perform(context)
                                or scenario.neighbor_source)
    map_yaml = find_map(scenario)

    # Generated files (world, robot models, RViz config) go to a temporary
    # folder, deleted when the launch stops.
    tmp = tempfile.mkdtemp(prefix=f'mr_{scenario.name}_')
    actions = [RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, ctx: shutil.rmtree(tmp, ignore_errors=True)))]
    actions += gazebo_actions(world_path(scenario, tmp))
    actions += neighbor_source_actions(scenario)
    for robot in scenario.robots:
        actions += robot_actions(robot, tmp)
        actions += localization_actions(robot, map_yaml)
        actions += planning_actions(robot, tmp)
        actions += control_actions(robot)

    names = [r.name for r in scenario.robots]
    rviz_path = os.path.join(tmp, 'scenario.rviz')
    with open(rviz_path, 'w') as f:
        f.write(rviz_config(names, map_topic=f'/{names[0]}/map', navigation=True))
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', rviz_path],
        condition=IfCondition(LaunchConfiguration('rviz'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='scenario_02_cross',
            description='Scenario name (in config/scenarios) or path to a .yaml'),
        DeclareLaunchArgument(
            'neighbor_source', default_value='',
            description='ground_truth or shared; empty: the scenario\'s choice'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        SetParameter(name='use_sim_time', value=True),   # every node follows Gazebo's clock
        OpaqueFunction(function=launch_setup),
    ])
