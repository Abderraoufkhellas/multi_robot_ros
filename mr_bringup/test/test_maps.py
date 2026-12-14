"""Tests for SLAM mapping helpers: the mapping robot and the map origin shift."""

import pytest
import yaml

from mr_bringup.maps import shift_origin
from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario, mapping_robot, ScenarioError

TWO_ROBOTS = """
scenario:
  world:
    room: {width: 4.0, height: 4.0}
  robots:
    - {name: tb3_1, start: {x: -1.0, y: 0.5, yaw: 3.0}, goal: {x: 1.0, y: 0.0}}
    - {name: tb3_2, start: {x: 1.0, y: -0.5, yaw: 1.0}, goal: {x: -1.0, y: 0.0}}
"""


@pytest.fixture
def scenario(tmp_path):
    path = tmp_path / 'two.yaml'
    path.write_text(TWO_ROBOTS)
    return load_scenario(str(path))


def test_mapping_robot_is_first_by_default_and_faces_x(scenario):
    robot = mapping_robot(scenario)
    assert (robot.name, robot.x, robot.y, robot.yaw) == ('tb3_1', -1.0, 0.5, 0.0)
    assert scenario.robots[0].yaw == 3.0          # the scenario itself is unchanged


def test_mapping_robot_by_name(scenario):
    assert mapping_robot(scenario, 'tb3_2').name == 'tb3_2'
    with pytest.raises(ScenarioError, match='no robot named'):
        mapping_robot(scenario, 'tb3_9')


def test_shift_origin_moves_map_into_scenario_coordinates():
    # The robot started at (-1.0, 0.5): a wall at x = -0.95 in the SLAM map is
    # at x = -1.95 in the scenario, so every map point moves by the start.
    info = {'image': 'room.pgm', 'resolution': 0.05, 'origin': [-1.2, -2.7, 0.0]}
    shifted = shift_origin(info, -1.0, 0.5)
    assert shifted['origin'] == [-2.2, -2.2, 0.0]
    assert shifted['image'] == 'room.pgm'
    assert info['origin'] == [-1.2, -2.7, 0.0]     # input not modified


def test_shift_origin_refuses_rotated_map():
    with pytest.raises(ValueError):
        shift_origin({'origin': [0.0, 0.0, 0.5]}, 1.0, 1.0)


def test_rviz_shows_map_only_when_asked(scenario):
    def classes(text):
        return [d['Class'] for d in yaml.safe_load(text)['Visualization Manager']['Displays']]
    assert 'rviz_default_plugins/Map' not in classes(rviz_config(scenario))
    assert 'rviz_default_plugins/Map' in classes(rviz_config(scenario, map_topic='/map'))


def test_map_key_is_read(tmp_path):
    path = tmp_path / 'with_map.yaml'
    path.write_text(TWO_ROBOTS.replace('scenario:\n', 'scenario:\n  map: room.yaml\n'))
    assert load_scenario(str(path)).map_file == 'room.yaml'


def test_rviz_shows_particles_per_robot_only_when_asked(scenario):
    def particle_topics(text):
        return [d['Topic']['Value'] for d in yaml.safe_load(text)['Visualization Manager']
                ['Displays'] if d['Class'] == 'nav2_rviz_plugins/ParticleCloud']
    assert particle_topics(rviz_config(scenario)) == []
    assert particle_topics(rviz_config(scenario, particles=True)) == [
        '/tb3_1/particle_cloud', '/tb3_2/particle_cloud']
