"""
RViz configuration generated from a scenario.

RViz displays must name each topic explicitly (/tb3_1/scan, /tb3_2/scan...),
so a fixed .rviz file cannot follow the number of robots in a scenario. This
module writes one with, for each robot, its 3D model and its lidar scan in its
own colour, seen from above in the shared "map" frame. With map_topic, it
also shows that occupancy grid map (e.g. the map growing during SLAM). With
particles, each robot's AMCL particle cloud (its guesses of its own pose).
With planning, each robot's global path and local plan (the MPC's predicted
trajectory), and the first robot's global costmap.
"""

from typing import List, Optional

import yaml

from mr_bringup.scenario import Scenario

# One colour per robot (R; G; B), cycled when there are more robots.
COLOURS = ['230; 25; 75', '60; 180; 75', '0; 130; 200', '245; 130; 48',
           '145; 30; 180', '70; 240; 240', '240; 50; 230', '210; 245; 60']


def _robot_displays(name: str, colour: str) -> List[dict]:
    return [
        {
            'Class': 'rviz_default_plugins/RobotModel',
            'Name': f'{name} model',
            'Enabled': True,
            'Description Source': 'Topic',
            'Description Topic': {
                'Value': f'/{name}/robot_description',
                'Depth': 1,
                'History Policy': 'Keep Last',
                'Reliability Policy': 'Reliable',
                'Durability Policy': 'Transient Local',
            },
            'TF Prefix': name,
        },
        {
            'Class': 'rviz_default_plugins/LaserScan',
            'Name': f'{name} scan',
            'Enabled': True,
            'Topic': {
                'Value': f'/{name}/scan',
                'Depth': 5,
                'History Policy': 'Keep Last',
                # Gazebo and the real lidar publish scans as "best effort".
                'Reliability Policy': 'Best Effort',
                'Durability Policy': 'Volatile',
            },
            'Style': 'Flat Squares',
            'Size (m)': 0.03,
            'Color Transformer': 'FlatColor',
            'Color': colour,
        },
    ]


def _particles_display(name: str, colour: str) -> dict:
    return {
        'Class': 'nav2_rviz_plugins/ParticleCloud',
        'Name': f'{name} AMCL particles',
        'Enabled': True,
        'Topic': {
            'Value': f'/{name}/particle_cloud',
            'Depth': 5,
            'History Policy': 'Keep Last',
            'Reliability Policy': 'Best Effort',
            'Durability Policy': 'Volatile',
        },
        'Color': colour,
    }


def _path_display(name: str, colour: str, topic: str = 'plan', width: float = 0.03) -> dict:
    return {
        'Class': 'rviz_default_plugins/Path',
        'Name': f'{name} {topic}',
        'Enabled': True,
        'Topic': {
            'Value': f'/{name}/{topic}',
            'Depth': 1,
            'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable',
            'Durability Policy': 'Volatile',
        },
        'Line Style': 'Billboards',
        'Line Width': width,
        'Color': colour,
    }


def _map_display(topic: str, name: str = 'Map', scheme: str = 'map',
                 alpha: float = 0.7) -> dict:
    return {
        'Class': 'rviz_default_plugins/Map',
        'Name': name,
        'Enabled': True,
        'Topic': {
            'Value': topic,
            'Depth': 1,
            'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable',
            # Map publishers keep the last map for late subscribers ("latched").
            'Durability Policy': 'Transient Local',
        },
        'Color Scheme': scheme,
        'Alpha': alpha,
    }


def rviz_config(s: Scenario, map_topic: Optional[str] = None, particles: bool = False,
                planning: bool = False) -> str:
    displays = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True,
         'Cell Size': 1, 'Plane Cell Count': 10, 'Reference Frame': '<Fixed Frame>'},
        {'Class': 'rviz_default_plugins/TF', 'Name': 'TF', 'Enabled': False,
         'Show Names': True, 'Marker Scale': 0.3},
    ]
    if map_topic:
        displays.append(_map_display(map_topic))
    if planning:
        # Cost colours: purple/blue bands = inflation, cyan = lethal (robot centre forbidden).
        displays.append(_map_display(f'/{s.robots[0].name}/global_costmap/costmap',
                                     name=f'{s.robots[0].name} global costmap',
                                     scheme='costmap', alpha=0.4))
    for i, robot in enumerate(s.robots):
        colour = COLOURS[i % len(COLOURS)]
        displays += _robot_displays(robot.name, colour)
        if particles:
            displays.append(_particles_display(robot.name, colour))
        if planning:
            displays.append(_path_display(robot.name, colour))
            # The MPC's predicted trajectory (empty for ORCA).
            displays.append(_path_display(robot.name, colour, 'local_plan', 0.06))

    config = {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
        'Visualization Manager': {
            'Class': '',
            'Displays': displays,
            'Global Options': {'Fixed Frame': 'map', 'Background Color': '48; 48; 48',
                               'Frame Rate': 30},
            'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'},
                      {'Class': 'rviz_default_plugins/Select'},
                      {'Class': 'rviz_default_plugins/Measure'}],
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho',
                                  'Name': 'Current View', 'Target Frame': '<Fixed Frame>',
                                  'Scale': 100, 'X': 0, 'Y': 0}},
        },
        'Window Geometry': {'Width': 1200, 'Height': 800},
    }
    return yaml.safe_dump(config, sort_keys=False)
