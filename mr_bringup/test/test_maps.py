"""Tests for mapping and display helpers: mapping robot, map origin shift, RViz config."""

import yaml

from mr_bringup.maps import shift_origin
from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario, mapping_robot

TWO_ROBOTS = """
scenario:
  name: two
  robots:
    - {name: tb3_1, start: {x: -1.0, y: 0.5, yaw: 3.0}, goal: {x: 1.0, y: 0.0}}
    - {name: tb3_2, controller: orca, start: {x: 1.0, y: -0.5}, goal: {x: -1.0, y: 0.0}}
"""


def test_scenario_defaults_and_mapping_robot(tmp_path):
    path = tmp_path / 'two.yaml'
    path.write_text(TWO_ROBOTS)
    s = load_scenario(str(path))
    assert [r.controller for r in s.robots] == ['mpc', 'orca']
    assert (s.room.width, s.neighbor_source, s.map_file) == (6.0, 'ground_truth', None)
    robot = mapping_robot(s)
    assert (robot.name, robot.x, robot.y, robot.yaw) == ('tb3_1', -1.0, 0.5, 0.0)
    assert s.robots[0].yaw == 3.0          # the scenario itself is unchanged


def test_shift_origin_moves_map_into_scenario_coordinates():
    # The robot started at (-1.0, 0.5): a wall at x = -0.95 in the SLAM map is
    # at x = -1.95 in the scenario, so every map point moves by the start.
    info = {'image': 'room.pgm', 'resolution': 0.05, 'origin': [-1.2, -2.7, 0.0]}
    assert shift_origin(info, -1.0, 0.5)['origin'] == [-2.2, -2.2, 0.0]
    assert info['origin'] == [-1.2, -2.7, 0.0]     # input not modified


def test_rviz_navigation_displays():
    def topics(text):
        return [d['Topic']['Value'] for d in yaml.safe_load(text)['Visualization Manager']
                ['Displays'] if 'Topic' in d]
    slam = topics(rviz_config(['tb3_1'], map_topic='/map'))
    assert slam == ['/map', '/tb3_1/scan']
    nav = topics(rviz_config(['tb3_1', 'tb3_2'], map_topic='/tb3_1/map', navigation=True))
    for expected in ['/tb3_1/global_costmap/costmap', '/tb3_2/particle_cloud', '/tb3_2/plan',
                     '/tb3_2/local_plan']:
        assert expected in nav
