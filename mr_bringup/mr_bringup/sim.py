"""
Launch building blocks for Gazebo, shared by the launch files of mr_bringup.

- gazebo_actions: start Gazebo with a world file.
- robot_actions: spawn one TurtleBot3 of a scenario in its namespace.
- localization_actions: map_server + AMCL for one robot, on the shared map.
- planning_actions: planner_server (global costmap + Theta*) for one robot.
- neighbor_source_actions: what fills /<robot>/neighbors (scenario's neighbor_source).
- control_actions: the local controller (MPC or ORCA) for one robot.

The launch files only choose which blocks to use: sim_scenario.launch.py
spawns every robot of a scenario, slam_mapping.launch.py only one.
"""

import os
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, LogInfo, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import yaml

from mr_bringup.scenario import Robot, SAFETY_MARGIN, Scenario, robot_sdf, world_sdf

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


def find_map(scenario: Scenario) -> Optional[str]:
    """
    The map .yaml used for localisation, or None if the scenario has none.

    The scenario's "map:" key (a file in mr_bringup/maps, or a path) wins;
    without it, mr_bringup/maps/<scenario name>.yaml is used if it exists.
    """
    maps = os.path.join(BRINGUP, 'maps')
    if scenario.map_file:
        path = os.path.expanduser(scenario.map_file)
        if not os.path.isabs(path):
            path = os.path.join(maps, path)
        if not os.path.isfile(path):
            raise FileNotFoundError(f'map "{scenario.map_file}" not found (looked for {path}); '
                                    'make it with slam_mapping.launch.py, then rebuild')
        return path
    path = os.path.join(maps, scenario.name + '.yaml')
    return path if os.path.isfile(path) else None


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
      to activate. The manager does this in order (map first, then AMCL) and
      restarts nothing silently: if one fails, it reports it.
    """
    return [
        Node(
            package='nav2_map_server', executable='map_server',
            name='map_server', namespace=robot.name, output='screen',
            parameters=[{'use_sim_time': True, 'yaml_filename': map_yaml,
                         'frame_id': 'map'}]),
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
            parameters=[{'use_sim_time': True, 'autostart': True,
                         'node_names': ['map_server', 'amcl']}]),
    ]


def planner_robot_params(robot: Robot) -> dict:
    """
    The planner settings that depend on the robot, as a parameter file.

    They must reach the global costmap, which is a second node inside the
    planner_server process (/tb3_1/global_costmap/global_costmap). Parameters
    given to the planner_server node directly would not reach it; a parameter
    file passed to the process does, as its keys name each node.
    """
    costmap = {
        'robot_base_frame': f'{robot.name}/base_footprint',
        'robot_radius': robot.radius,
        'static_layer': {'map_topic': f'/{robot.name}/map'},
        'inflation_layer': {'inflation_radius': round(robot.radius + SAFETY_MARGIN, 3)},
    }
    return {f'/{robot.name}/**/global_costmap': {'ros__parameters': costmap}}


def planning_actions(robot: Robot, tmp: str) -> List[Node]:
    """
    Global path planning for one robot, in its namespace (e.g. tb3_1).

    - planner_server: holds the global costmap (map + inflation, see
      config/planner.yaml) and answers the action /tb3_1/compute_path_to_pose
      ("path from where I am to this goal") with Theta*. Publishes the last
      path on /tb3_1/plan and the costmap on /tb3_1/global_costmap/costmap.
    - lifecycle_manager: starts it once localisation gives map -> base_footprint.
    """
    robot_file = os.path.join(tmp, f'{robot.name}_planner.yaml')
    with open(robot_file, 'w') as f:
        yaml.safe_dump(planner_robot_params(robot), f)
    return [
        Node(
            package='nav2_planner', executable='planner_server',
            name='planner_server', namespace=robot.name, output='screen',
            parameters=[os.path.join(BRINGUP, 'config', 'planner.yaml'), robot_file]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_planning', namespace=robot.name, output='screen',
            parameters=[{'use_sim_time': True, 'autostart': True,
                         'node_names': ['planner_server']}]),
    ]


def stop_if_dies(what: str) -> list:
    """
    Stop the whole launch when this node dies, instead of running half-broken
    (e.g. robots that never move because their controller crashed at start).
    The node's own error is printed just above in the terminal.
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

    - ground_truth: Gazebo's true states (simulation only, the reference).
    - lidar: the lidar tracker (step 6), not written yet.
    - shared: poses shared between robots (later), not written yet.
    """
    source = scenario.neighbor_source
    if source == 'ground_truth':
        return [Node(
            package='mr_perception', executable='ground_truth_neighbors',
            name='ground_truth_neighbors', output='screen',
            on_exit=stop_if_dies('the neighbour source'),
            parameters=[{'use_sim_time': True,
                         'robots': [r.name for r in scenario.robots],
                         'radii': [r.radius for r in scenario.robots]}])]
    raise NotImplementedError(
        f'neighbor_source "{source}" is not implemented yet; '
        'set "neighbor_source: ground_truth" in the scenario')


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
                    {'controller': robot.controller, 'model': robot.model}])]
