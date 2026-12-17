"""
Launch building blocks for Gazebo, shared by the launch files of mr_bringup.

- gazebo_actions: start Gazebo with a world file.
- robot_actions: spawn one burger of a scenario in its namespace.
- localization_actions: map_server + AMCL for one robot, on the shared map.
- planning_actions: planner_server (global costmap + Theta*) for one robot.
- neighbor_source_actions: what fills /<robot>/neighbors (scenario's neighbor_source).
- control_actions: the local controller (MPC or ORCA) for one robot.

The launch files only choose which blocks to use: sim_scenario.launch.py
runs everything for every robot, slam_mapping.launch.py spawns one robot,
robot.launch.py runs one real robot's nodes on its Raspberry Pi. The Gazebo
packages are only looked up by the Gazebo blocks: the robots don't have them.
"""

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, LogInfo, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import yaml

from mr_bringup.scenario import Robot, robot_sdf, Scenario, world_sdf

BRINGUP = get_package_share_directory('mr_bringup')


def find_scenario(value: str) -> str:
    """A .yaml path as given, or the name of a file in mr_bringup/config/scenarios."""
    value = os.path.expanduser(value)
    if os.path.isfile(value):
        return value
    return os.path.join(BRINGUP, 'config', 'scenarios', value.removesuffix('.yaml') + '.yaml')


def find_map(scenario: Scenario) -> str:
    """The map .yaml in mr_bringup/maps: the scenario's "map:", or <scenario name>.yaml."""
    path = os.path.join(BRINGUP, 'maps', scenario.map_file or scenario.name + '.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'no map {path}: make it with slam_mapping.launch.py')
    return path


def world_path(scenario: Scenario, tmp: str) -> str:
    """The Gazebo world generated from the scenario, written into tmp."""
    path = os.path.join(tmp, 'world.sdf')
    with open(path, 'w') as f:
        f.write(world_sdf(scenario))
    return path


def gazebo_actions(world: str) -> list:
    """Gazebo server (physics and sensors), and its window if the 'gui' argument is true."""
    gazebo_ros = get_package_share_directory('gazebo_ros')   # looked up here: not on the robots
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),
    ]


def robot_actions(robot: Robot, tmp: str) -> List[Node]:
    """
    Spawn one burger at its start pose, in its own namespace (e.g. tb3_1).

    - spawn_entity puts the burger model in Gazebo. Its sensor and wheel
      plugins then publish /tb3_1/scan, /tb3_1/odom, /tb3_1/imu and listen on
      /tb3_1/cmd_vel, the same topics as the real robot's bringup.
    - robot_state_publisher publishes the robot's fixed frames on TF
      (tb3_1/base_footprint -> tb3_1/base_link -> tb3_1/base_scan ...).
    The map -> tb3_1/odom link comes from AMCL (or slam_toolbox while mapping).
    """
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')   # simulation only
    sdf_path = os.path.join(tmp, f'{robot.name}.sdf')
    with open(sdf_path, 'w') as f:
        f.write(robot_sdf(os.path.join(tb3_gazebo, 'models', 'turtlebot3_burger', 'model.sdf'),
                          robot.name))
    with open(os.path.join(tb3_gazebo, 'urdf', 'turtlebot3_burger.urdf')) as f:
        urdf = f.read()
    return [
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
            parameters=[{'robot_description': urdf, 'frame_prefix': f'{robot.name}/'}]),
    ]


def localization_actions(robot: Robot, map_yaml: str) -> List[Node]:
    """
    Localisation of one robot on the shared map, in its namespace (e.g. tb3_1).

    - map_server loads the map file and publishes it on /tb3_1/map, in the
      shared "map" frame. One per robot, as each real robot will carry its own
      copy of the map instead of depending on Wi-Fi to get it.
    - amcl reads /tb3_1/map, /tb3_1/scan and the odometry (through TF), and
      publishes map -> tb3_1/odom: the correction of the wheel drift. It starts
      from the scenario start pose. Also publishes /tb3_1/amcl_pose and
      /tb3_1/particle_cloud.
    - lifecycle_manager starts both. Nav2 nodes are "lifecycle" nodes: they
      start idle, then are told to configure (load parameters, the map...) and
      to activate. The manager does this in order (map first, then AMCL).
    """
    return [
        Node(
            package='nav2_map_server', executable='map_server',
            name='map_server', namespace=robot.name, output='screen',
            parameters=[{'yaml_filename': map_yaml, 'frame_id': 'map'}]),
        Node(
            package='nav2_amcl', executable='amcl',
            name='amcl', namespace=robot.name, output='screen',
            parameters=[
                os.path.join(BRINGUP, 'config', 'amcl.yaml'),
                {'base_frame_id': f'{robot.name}/base_footprint',
                 'odom_frame_id': f'{robot.name}/odom',
                 'initial_pose.x': robot.x,
                 'initial_pose.y': robot.y,
                 'initial_pose.z': 0.0,
                 'initial_pose.yaw': robot.yaw},
            ]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', namespace=robot.name, output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
    ]


def planning_actions(robot: Robot, tmp: str) -> List[Node]:
    """
    Global path planning for one robot, in its namespace (e.g. tb3_1).

    - planner_server: holds the global costmap (map + inflation, see
      config/planner.yaml) and answers the action /tb3_1/compute_path_to_pose
      ("path from where I am to this goal") with Theta*. Publishes the last
      path on /tb3_1/plan and the costmap on /tb3_1/global_costmap/costmap.
    - lifecycle_manager: starts it.

    The costmap's two robot-specific settings (its frame, its map topic) go in
    a small parameter file: the costmap is a second node inside the
    planner_server process, which parameters given to planner_server itself
    would not reach.
    """
    robot_file = os.path.join(tmp, f'{robot.name}_planner.yaml')
    with open(robot_file, 'w') as f:
        yaml.safe_dump({f'/{robot.name}/**/global_costmap': {'ros__parameters': {
            'robot_base_frame': f'{robot.name}/base_footprint',
            'static_layer': {'map_topic': f'/{robot.name}/map'}}}}, f)
    return [
        Node(
            package='nav2_planner', executable='planner_server',
            name='planner_server', namespace=robot.name, output='screen',
            parameters=[os.path.join(BRINGUP, 'config', 'planner.yaml'), robot_file]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_planning', namespace=robot.name, output='screen',
            parameters=[{'autostart': True, 'node_names': ['planner_server']}]),
    ]


def stop_if_dies(what: str) -> list:
    """
    Stop the whole launch when this node dies, instead of running half-broken
    (e.g. robots that never move because their controller crashed at start).
    """
    reason = (f'STOPPING: {what} died, see its error above. A crash at start-up after a '
              'package was added usually means this terminal was sourced before it: '
              'open a new terminal and launch again.')
    return [LogInfo(msg=reason), Shutdown(reason=reason)]


def neighbor_source_actions(scenario: Scenario) -> List[Node]:
    """
    The nodes that fill /<robot>/neighbors, chosen by the scenario's
    neighbor_source. The controllers only read that topic, so a source can be
    swapped without touching them.
    - ground_truth: one node, Gazebo's true states (simulation only).
    - shared: one node per robot; the robots tell each other their poses.
    - lidar: not written yet.
    """
    if scenario.neighbor_source == 'shared':
        return [Node(
            package='mr_perception', executable='shared_neighbors',
            name='shared_neighbors', namespace=r.name, output='screen',
            on_exit=stop_if_dies(f'the shared-pose node of {r.name}'))
            for r in scenario.robots]
    if scenario.neighbor_source != 'ground_truth':
        raise NotImplementedError(f'neighbor_source "{scenario.neighbor_source}" '
                                  'is not written yet; use ground_truth or shared')
    return [Node(
        package='mr_perception', executable='ground_truth_neighbors',
        name='ground_truth_neighbors', output='screen',
        on_exit=stop_if_dies('the neighbour source'),
        parameters=[{'robots': [r.name for r in scenario.robots]}])]


def control_actions(robot: Robot) -> List[Node]:
    """
    The local controller of one robot, in its namespace (e.g. tb3_1): waits
    for a goal on /tb3_1/goal_pose, gets a path from the planner, and drives
    with the scenario's controller (mpc or orca). See mr_control.
    """
    return [Node(
        package='mr_control', executable='controller',
        name='controller', namespace=robot.name, output='screen',
        on_exit=stop_if_dies(f'the controller of {robot.name}'),
        parameters=[os.path.join(BRINGUP, 'config', 'controller.yaml'),
                    {'controller': robot.controller}])]
