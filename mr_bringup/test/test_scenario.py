"""Tests for mr_bringup.scenario: every shipped scenario loads, bad ones are refused."""

import glob
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from mr_bringup.rviz_config import rviz_config
from mr_bringup.scenario import load_scenario, robot_sdf, ScenarioError, world_sdf

HERE = os.path.dirname(__file__)
SCENARIOS = sorted(glob.glob(os.path.join(HERE, '..', 'config', 'scenarios', '*.yaml')))
TB3_MODELS = '/opt/ros/humble/share/turtlebot3_gazebo/models'


def write(tmp_path, text):
    path = tmp_path / 'scenario.yaml'
    path.write_text(text)
    return str(path)


ONE_ROBOT = """
scenario:
  world:
    room: {width: 4.0, height: 4.0}
    obstacles: [{x: 0.0, y: 0.0, radius: 0.2}]
  robots:
    - {name: tb3_1, model: burger, start: {x: X, y: 0.0}, goal: {x: 1.5, y: 0.0}}
"""


@pytest.mark.parametrize('path', SCENARIOS, ids=os.path.basename)
def test_shipped_scenarios_load_and_build(path):
    s = load_scenario(path)
    assert s.robots
    ET.fromstring(world_sdf(s).split('\n', 1)[1])        # well-formed XML
    displays = yaml.safe_load(rviz_config(s))['Visualization Manager']['Displays']
    assert len(displays) == 2 + 2 * len(s.robots)         # grid, TF, model + scan each


def test_world_has_walls_and_obstacles(tmp_path):
    s = load_scenario(write(tmp_path, ONE_ROBOT.replace('X', '-1.5')))
    names = [m.get('name') for m in ET.fromstring(world_sdf(s).split('\n', 1)[1]).iter('model')]
    assert names == ['wall_north', 'wall_south', 'wall_east', 'wall_west', 'obstacle_0']
    world = ET.fromstring(world_sdf(s).split('\n', 1)[1])
    plugins = [p.get('filename') for p in world.iter('plugin')]
    assert plugins == ['libgazebo_ros_state.so']        # true poses, for evaluation only


def test_robot_inside_obstacle_is_refused(tmp_path):
    with pytest.raises(ScenarioError, match='inside the obstacle'):
        load_scenario(write(tmp_path, ONE_ROBOT.replace('X', '0.1')))


def test_robot_outside_room_is_refused(tmp_path):
    with pytest.raises(ScenarioError, match='outside the room'):
        load_scenario(write(tmp_path, ONE_ROBOT.replace('X', '-1.95')))


def test_overlapping_robots_are_refused(tmp_path):
    text = ONE_ROBOT.replace('X', '-1.5') + \
        '    - {name: tb3_2, model: burger, start: {x: -1.4, y: 0.0}, goal: {x: 1.0, y: 1.0}}\n'
    with pytest.raises(ScenarioError, match='overlapping'):
        load_scenario(write(tmp_path, text))


def test_unknown_model_is_refused(tmp_path):
    with pytest.raises(ScenarioError, match='unknown model'):
        load_scenario(write(tmp_path, ONE_ROBOT.replace('X', '-1.5').replace('burger', 'kobuki')))


@pytest.mark.skipif(not os.path.isdir(TB3_MODELS), reason='turtlebot3_gazebo not installed')
@pytest.mark.parametrize('model', ['burger', 'waffle_pi'])
def test_robot_sdf_is_prefixed_and_uses_encoder_odometry(model):
    sdf = robot_sdf(os.path.join(TB3_MODELS, f'turtlebot3_{model}', 'model.sdf'), 'tb3_7')
    root = ET.fromstring(sdf.split('\n', 1)[1])
    assert [t.text for t in root.iter('odometry_frame')] == ['tb3_7/odom']
    assert [t.text for t in root.iter('robot_base_frame')] == ['tb3_7/base_footprint']
    assert [t.text for t in root.iter('odometry_source')] == ['0']
    assert not [s for s in root.iter('sensor') if s.get('type') == 'camera']
