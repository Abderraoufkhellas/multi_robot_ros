"""
Start a scenario in Gazebo: the world, then each robot in its own namespace.

Usage:
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=scenario_02_cross
    ros2 launch mr_bringup sim_scenario.launch.py scenario:=/path/to/file.yaml gui:=false

For each robot of the scenario (e.g. tb3_1) this starts:
- spawn_entity: puts the TurtleBot3 model in Gazebo. Its sensor and wheel
  plugins then publish /tb3_1/scan, /tb3_1/odom, /tb3_1/imu and listen on
  /tb3_1/cmd_vel, the same topics as the real robot's bringup.
- robot_state_publisher: publishes the robot's fixed frames on TF
  (tb3_1/base_footprint -> tb3_1/base_link -> tb3_1/base_scan ...).
- a static transform map -> tb3_1/odom at the start pose. TEMPORARY, until
  localisation (AMCL) is added: it tells where each robot's odometry started,
  so all robots can be shown in one shared frame.
"""

import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario, robot_sdf, world_sdf

BRINGUP = get_package_share_directory('mr_bringup')
TB3_GAZEBO = get_package_share_directory('turtlebot3_gazebo')
GAZEBO_ROS = get_package_share_directory('gazebo_ros')


def find_scenario(value: str) -> str:
    """Accept a file path, or the name of a file in mr_bringup/config/scenarios."""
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


def launch_setup(context):
    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))

    # Generated files (world, per-robot models, RViz config) go to a temporary
    # folder, deleted when the launch stops.
    tmp = tempfile.mkdtemp(prefix=f'mr_{scenario.name}_')

    if scenario.world_file:
        world_path = find_world(scenario.world_file)
    else:
        world_path = os.path.join(tmp, 'world.sdf')
        with open(world_path, 'w') as f:
            f.write(world_sdf(scenario))

    actions = [
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, ctx: shutil.rmtree(tmp, ignore_errors=True))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(GAZEBO_ROS, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world_path}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(GAZEBO_ROS, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),
    ]

    for robot in scenario.robots:
        model = f'turtlebot3_{robot.model}'
        sdf_path = os.path.join(tmp, f'{robot.name}.sdf')
        with open(sdf_path, 'w') as f:
            f.write(robot_sdf(os.path.join(TB3_GAZEBO, 'models', model, 'model.sdf'), robot.name))
        with open(os.path.join(TB3_GAZEBO, 'urdf', f'{model}.urdf')) as f:
            urdf = f.read()

        actions += [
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
            # TEMPORARY until AMCL: where this robot's odometry frame starts in the map.
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f'{robot.name}_map_to_odom',
                arguments=['--x', str(robot.x), '--y', str(robot.y), '--yaw', str(robot.yaw),
                           '--frame-id', 'map', '--child-frame-id', f'{robot.name}/odom'],
                parameters=[{'use_sim_time': True}]),
        ]

    rviz_path = os.path.join(tmp, 'scenario.rviz')
    with open(rviz_path, 'w') as f:
        f.write(rviz_config(scenario))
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
