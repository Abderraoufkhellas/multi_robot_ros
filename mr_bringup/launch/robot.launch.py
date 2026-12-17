"""
Run one real TurtleBot3 burger, ON ITS RASPBERRY PI: drivers and algorithms.

Usage, on robot tb3_1 (its workspace built, see docs/real_robots.md):
    ros2 launch mr_bringup robot.launch.py scenario:=real_one robot:=tb3_1
Leave out the algorithms (drivers only, e.g. to map the room or drive by hand):
    ros2 launch mr_bringup robot.launch.py robot:=tb3_1 drivers_only:=true

Everything runs on the robot, in its namespace (tb3_1):
- drivers, as the official turtlebot3_bringup robot.launch.py (Humble), with
  one fix: the lidar's frame gets the robot's prefix (tb3_1/base_scan). The
  official file always names it "base_scan", which does not exist in a
  namespaced TF tree, so AMCL and the controller could not place the scan.
    robot_state_publisher  the burger's frames, prefixed by xacro
    lidar driver           /tb3_1/scan
    turtlebot3_node        OpenCR board: /tb3_1/cmd_vel in, /tb3_1/odom and
                           TF tb3_1/odom -> tb3_1/base_footprint out
- algorithms, the same nodes as in simulation (mr_bringup/sim.py), for this
  robot only, with its start pose, map and controller from the scenario:
    map_server + amcl, planner_server, controller, shared_neighbors
  The robots share their poses over Wi-Fi (/fleet/states); nothing runs on a
  central computer. The PC only shows RViz and sends the goals.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter

from mr_bringup.scenario import load_scenario
from mr_bringup.sim import (control_actions, find_map, find_scenario, localization_actions,
                            planning_actions, stop_if_dies)


def driver_actions(ns: str) -> list:
    """The robot's own drivers: frames, lidar, motors. All in namespace ns (one group)."""
    if os.environ.get('LDS_MODEL', 'LDS-01') == 'LDS-02':
        lidar_launch = os.path.join(get_package_share_directory('ld08_driver'),
                                    'launch', 'ld08.launch.py')
    else:
        lidar_launch = os.path.join(get_package_share_directory('hls_lfcd_lds_driver'),
                                    'launch', 'hlds_laser.launch.py')
    urdf = os.path.join(get_package_share_directory('turtlebot3_description'),
                        'urdf', 'turtlebot3_burger.urdf')
    params = os.path.join(get_package_share_directory('turtlebot3_bringup'),
                          'param', 'humble', 'burger.yaml')
    # GroupAction: the namespace pushed here applies to these drivers only.
    return [GroupAction([
        PushRosNamespace(ns),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': Command(['xacro ', urdf, f' namespace:={ns}/'])}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),
            launch_arguments={'port': '/dev/ttyUSB0', 'frame_id': f'{ns}/base_scan'}.items()),
        Node(
            package='turtlebot3_node', executable='turtlebot3_ros', output='screen',
            parameters=[params, {'namespace': ns}],      # 'namespace' prefixes its frames
            arguments=['-i', '/dev/ttyACM0']),
    ])]


def launch_setup(context):
    name = LaunchConfiguration('robot').perform(context)
    actions = driver_actions(name)
    if LaunchConfiguration('drivers_only').perform(context) == 'true':
        return actions

    scenario = load_scenario(find_scenario(LaunchConfiguration('scenario').perform(context)))
    robot = [r for r in scenario.robots if r.name == name][0]   # this robot's entry
    tmp = tempfile.mkdtemp(prefix=f'mr_{name}_')
    actions += localization_actions(robot, find_map(scenario))
    actions += planning_actions(robot, tmp)
    actions += control_actions(robot)
    actions.append(Node(
        package='mr_perception', executable='shared_neighbors',
        name='shared_neighbors', namespace=name, output='screen',
        on_exit=stop_if_dies(f'the shared-pose node of {name}')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tb3_1',
                              description='This robot\'s name, e.g. tb3_1'),
        DeclareLaunchArgument('scenario', default_value='real_one',
                              description='Scenario: start pose, map, controller of each robot'),
        DeclareLaunchArgument('drivers_only', default_value='false',
                              description='true: drivers only, no algorithms'),
        SetParameter(name='use_sim_time', value=False),   # real robot: real clock
        OpaqueFunction(function=launch_setup),
    ])
