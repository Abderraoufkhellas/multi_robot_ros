"""
Scenario files: load them and turn them into Gazebo inputs.

A scenario (config/scenarios/*.yaml) describes one experiment: a room with
cylinder obstacles, its map, the neighbour source, and the robots (all
TurtleBot3 burgers): name, controller, start pose, goal.

Plain Python on purpose (no rclpy), so it can be unit tested without ROS.
"""

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace
from typing import List, Optional

import yaml

# Extra clearance (m) the global planner tries to keep from obstacles, on top
# of the burger's radius (same rule as the old sim: radius + safety_margin).
SAFETY_MARGIN = 0.15


@dataclass
class Obstacle:
    x: float
    y: float
    radius: float
    height: float = 0.5


@dataclass
class Room:
    width: float = 6.0
    height: float = 6.0
    wall_height: float = 0.5
    wall_thickness: float = 0.05


@dataclass
class Robot:
    name: str
    x: float
    y: float
    yaw: float
    goal_x: float
    goal_y: float
    controller: str = 'mpc'     # local controller: mpc or orca


@dataclass
class Scenario:
    name: str
    robots: List[Robot]
    room: Room = field(default_factory=Room)
    obstacles: List[Obstacle] = field(default_factory=list)
    neighbor_source: str = 'ground_truth'
    map_file: Optional[str] = None       # file in mr_bringup/maps (default: <name>.yaml)


def load_scenario(path: str) -> Scenario:
    with open(path) as f:
        s = yaml.safe_load(f)['scenario']
    world = s.get('world', {})
    robots = [Robot(name=r['name'],
                    x=float(r['start']['x']), y=float(r['start']['y']),
                    yaw=float(r['start'].get('yaw', 0.0)),
                    goal_x=float(r['goal']['x']), goal_y=float(r['goal']['y']),
                    controller=r.get('controller', 'mpc'))
              for r in s['robots']]
    return Scenario(name=s['name'], robots=robots, room=Room(**world.get('room', {})),
                    obstacles=[Obstacle(**o) for o in world.get('obstacles', [])],
                    neighbor_source=s.get('neighbor_source', 'ground_truth'),
                    map_file=s.get('map'))


def mapping_robot(s: Scenario) -> Robot:
    """
    The robot that draws the map with SLAM: the first robot of the scenario.
    It starts at its start position but facing +x (yaw 0), so the SLAM map is
    only shifted from the scenario's coordinates, not rotated (see
    maps.shift_origin).
    """
    return replace(s.robots[0], yaw=0.0)


def world_sdf(s: Scenario) -> str:
    """SDF world: ground, light, physics, true-pose publisher, room walls and obstacles."""
    models = []
    w, h = s.room.width, s.room.height
    t, wh = s.room.wall_thickness, s.room.wall_height
    walls = [  # name, x, y, size_x, size_y
        ('wall_north', 0.0, h / 2 + t / 2, w + 2 * t, t),
        ('wall_south', 0.0, -h / 2 - t / 2, w + 2 * t, t),
        ('wall_east', w / 2 + t / 2, 0.0, t, h),
        ('wall_west', -w / 2 - t / 2, 0.0, t, h),
    ]
    for name, x, y, sx, sy in walls:
        geometry = f'<box><size>{sx} {sy} {wh}</size></box>'
        models.append(_static_model(name, x, y, wh / 2, geometry))
    for i, o in enumerate(s.obstacles):
        geometry = f'<cylinder><radius>{o.radius}</radius><length>{o.height}</length></cylinder>'
        models.append(_static_model(f'obstacle_{i}', o.x, o.y, o.height / 2, geometry))

    # Physics copied from turtlebot3_gazebo's empty_world.world.
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <scene><shadows>false</shadows></scene>
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0 0 9 0 1.5707 0</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <ode>
        <solver><type>quick</type><iters>150</iters><precon_iters>0</precon_iters>
          <sor>1.4</sor><use_dynamic_moi_rescaling>1</use_dynamic_moi_rescaling></solver>
        <constraints><cfm>0.00001</cfm><erp>0.2</erp>
          <contact_max_correcting_vel>2000</contact_max_correcting_vel>
          <contact_surface_layer>0.01</contact_surface_layer></constraints>
      </ode>
    </physics>
    <!-- Publishes every model's TRUE pose on /gazebo/model_states. For
         evaluation only (mr_evaluation): controllers must never use it. -->
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20.0</update_rate>
    </plugin>
{''.join(models)}  </world>
</sdf>
"""


def _static_model(name: str, x: float, y: float, z: float, geometry: str) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geometry}</geometry></collision>
        <visual name="visual"><geometry>{geometry}</geometry>
          <material><ambient>0.5 0.5 0.5 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def robot_sdf(model_sdf_path: str, frame_prefix: str) -> str:
    """
    Copy the TurtleBot3 burger's model.sdf, adapted for one robot of the fleet.

    - Frame names get the robot's prefix (tb3_1/odom, tb3_1/base_footprint,
      tb3_1/base_scan), so the TF frames of different robots do not clash.
    - Odometry is integrated from the wheel encoders, like on the real robot.
      The plugin default would publish Gazebo's true pose as odometry, which
      never drifts and starts at the world position instead of zero.
    """
    tree = ET.parse(model_sdf_path)
    root = tree.getroot()
    for tag in root.iter('odometry_frame'):
        tag.text = f'{frame_prefix}/odom'
    for tag in root.iter('robot_base_frame'):
        tag.text = f'{frame_prefix}/base_footprint'
    for tag in root.iter('frame_name'):
        tag.text = f'{frame_prefix}/base_scan'

    for plugin in root.iter('plugin'):
        if plugin.get('filename') == 'libgazebo_ros_diff_drive.so':
            source = plugin.find('odometry_source')
            if source is None:
                source = ET.SubElement(plugin, 'odometry_source')
            source.text = '0'   # 0 = encoder, 1 = world (ground truth)

    return '<?xml version="1.0" ?>\n' + ET.tostring(root, encoding='unicode')
