"""Tests for mr_bringup.scenario: scenarios load and turn into valid Gazebo inputs."""

import glob
import os
import xml.etree.ElementTree as ET

import pytest

from mr_bringup.scenario import load_scenario, robot_sdf, world_sdf

HERE = os.path.dirname(__file__)
SCENARIOS = sorted(glob.glob(os.path.join(HERE, '..', 'config', 'scenarios', '*.yaml')))
BURGER_SDF = '/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf'


def parse(sdf: str):
    return ET.fromstring(sdf.split('\n', 1)[1])        # skip the <?xml ?> line


@pytest.mark.parametrize('path', SCENARIOS, ids=os.path.basename)
def test_shipped_scenarios_load(path):
    s = load_scenario(path)
    assert s.robots
    models = [m.get('name') for m in parse(world_sdf(s)).iter('model')]
    assert models[:4] == ['wall_north', 'wall_south', 'wall_east', 'wall_west']
    assert len(models) == 4 + len(s.obstacles)
    plugins = [p.get('filename') for p in parse(world_sdf(s)).iter('plugin')]
    assert plugins == ['libgazebo_ros_state.so']        # true poses, for evaluation only


@pytest.mark.skipif(not os.path.isfile(BURGER_SDF), reason='turtlebot3_gazebo not installed')
def test_robot_sdf_is_prefixed_and_uses_encoder_odometry():
    root = parse(robot_sdf(BURGER_SDF, 'tb3_7'))
    assert [t.text for t in root.iter('odometry_frame')] == ['tb3_7/odom']
    assert [t.text for t in root.iter('robot_base_frame')] == ['tb3_7/base_footprint']
    assert [t.text for t in root.iter('frame_name')] == ['tb3_7/base_scan']
    assert [t.text for t in root.iter('odometry_source')] == ['0']
