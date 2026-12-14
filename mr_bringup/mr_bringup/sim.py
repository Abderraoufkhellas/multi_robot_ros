"""
Launch building blocks for Gazebo, shared by the launch files of mr_bringup.

- gazebo_actions: start Gazebo with a world file.
- robot_actions: spawn one TurtleBot3 of a scenario in its namespace.

The launch files only choose which blocks to use: sim_scenario.launch.py
spawns every robot of a scenario, slam_mapping.launch.py only one.
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.scenario import Robot, Scenario, robot_sdf, world_sdf

BRINGUP = get_package_share_directory('mr_bringup')
TB3_GAZEBO = get_package_share_directory('turtlebot3_gazebo')
GAZEBO_ROS = get_package_share_directory('gazebo_ros')


def find_scenario(value: str) -> str:
    """Accept a file path, or the name of a file in mr_bringup/config/scenarios."""
    value = os.path.expanduser(value)
    if os.path.isfile(value):
        return value
    name = value if value.endswith('.yaml') else value + '.yaml'
    path = os.path.join(BRINGUP, 'config', 'scenarios', name)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'scenario "{value}" not found (looked for {path})')
    return path


def find_world(file_name: str) -> str:
    """Find a .world file in mr_bringup/worlds or turtlebot3_gazebo/worlds."""
    for folder in (os.path.join(BRINGUP, 'worlds'), os.path.join(TB3_GAZEBO, 'worlds')):
        path = os.path.join(folder, file_name)
        if os.path.isfile(path):
            return path
    raise FileNotFoundError(f'world "{file_name}" not found')


def world_path(scenario: Scenario, tmp: str) -> str:
    """The scenario's .world file, or a world generated from it into tmp."""
    if scenario.world_file:
        return find_world(scenario.world_file)
    path = os.path.join(tmp, 'world.sdf')
    with open(path, 'w') as f:
        f.write(world_sdf(scenario))
    return path


def gazebo_actions(world: str) -> list:
    """Gazebo server (physics and sensors), and its window if the 'gui' argument is true."""
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(GAZEBO_ROS, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(GAZEBO_ROS, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),
    ]


def robot_actions(robot: Robot, tmp: str, map_to_odom: bool = True) -> List[Node]:
    """
    Spawn one robot at its start pose, in its own namespace (e.g. tb3_1).

    - spawn_entity puts the TurtleBot3 model in Gazebo. Its sensor and wheel
      plugins then publish /tb3_1/scan, /tb3_1/odom, /tb3_1/imu and listen on
      /tb3_1/cmd_vel, the same topics as the real robot's bringup.
    - robot_state_publisher publishes the robot's fixed frames on TF
      (tb3_1/base_footprint -> tb3_1/base_link -> tb3_1/base_scan ...).
    - map_to_odom: a fixed map -> tb3_1/odom transform at the start pose.
      TEMPORARY, until localisation (AMCL) provides it. Must be False when
      something else publishes it, e.g. slam_toolbox while mapping.
    """
    model = f'turtlebot3_{robot.model}'
    sdf_path = os.path.join(tmp, f'{robot.name}.sdf')
    with open(sdf_path, 'w') as f:
        f.write(robot_sdf(os.path.join(TB3_GAZEBO, 'models', model, 'model.sdf'), robot.name))
    with open(os.path.join(TB3_GAZEBO, 'urdf', f'{model}.urdf')) as f:
        urdf = f.read()

    actions = [
        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            name=f'spawn_{robot.name}', output='screen',
            arguments=['-entity', robot.name, '-file', sdf_path,
                       '-robot_namespace', robot.name,
                       '-x', str(robot.x), '-y', str(robot.y), '-z', '0.01',
                       '-Y', str(robot.yaw)]),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=robot.name, output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': urdf,
                         'frame_prefix': f'{robot.name}/'}]),
    ]
    if map_to_odom:
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{robot.name}_map_to_odom',
            arguments=['--x', str(robot.x), '--y', str(robot.y), '--yaw', str(robot.yaw),
                       '--frame-id', 'map', '--child-frame-id', f'{robot.name}/odom'],
            parameters=[{'use_sim_time': True}]))
    return actions
