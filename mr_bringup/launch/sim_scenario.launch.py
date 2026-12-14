"""
Start a scenario in Gazebo: the world, then each robot in its own namespace.

Usage:
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=scenario_02_cross
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=/path/to/file.yaml gui:=false

For each robot of the scenario (e.g. tb3_1) this starts its Gazebo model and
its robot_state_publisher (see mr_bringup/sim.py, robot_actions), then its
localisation on the shared map:
- if the scenario has a map (mr_bringup/maps): map_server + AMCL per robot,
  which publish map -> tb3_1/odom (sim.py, localization_actions);
- otherwise: a fixed map -> tb3_1/odom at the start pose, and a warning.
  The robot's drift is then never corrected.
and, with a map, its global planner (sim.py, planning_actions) and its local
controller (control_actions), plus the scenario's neighbour source
(neighbor_source_actions). The robots then wait for their goals:
    ros2 run mr_bringup send_goals scenario_02_cross
Check the global paths alone with: ros2 run mr_evaluation path_check <scenario>
"""

import os
import shutil
import tempfile

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario
from mr_bringup.sim import (control_actions, find_map, find_scenario, gazebo_actions,
                            localization_actions, neighbor_source_actions, planning_actions,
                            robot_actions, world_path)


def launch_setup(context):
    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))

    # Generated files (world, per-robot models, RViz config) go to a temporary
    # folder, deleted when the launch stops.
    tmp = tempfile.mkdtemp(prefix=f'mr_{scenario.name}_')

    actions = [RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, ctx: shutil.rmtree(tmp, ignore_errors=True)))]
    actions += gazebo_actions(world_path(scenario, tmp))

    map_yaml = find_map(scenario)
    if map_yaml:
        actions.append(LogInfo(msg=f'Localisation: AMCL on {map_yaml}'))
        actions += neighbor_source_actions(scenario)
    else:
        actions.append(LogInfo(msg=f'WARNING: no map for {scenario.name}, so no AMCL, planner '
                                   'or controller: fixed map -> odom at the start poses, '
                                   'robots only move by hand (teleop)'))
    for robot in scenario.robots:
        actions += robot_actions(robot, tmp, map_to_odom=not map_yaml)
        if map_yaml:
            actions += localization_actions(robot, map_yaml)
            actions += planning_actions(robot, tmp)
            actions += control_actions(robot)

    rviz_path = os.path.join(tmp, 'scenario.rviz')
    with open(rviz_path, 'w') as f:
        map_topic = f'/{scenario.robots[0].name}/map' if map_yaml else None
        f.write(rviz_config(scenario, map_topic=map_topic, particles=bool(map_yaml),
                            planning=bool(map_yaml)))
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
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        OpaqueFunction(function=launch_setup),
    ])
