"""Tests for mr_perception.visibility."""

from mr_perception.visibility import TrueState, visible_neighbors


def state(x, y):
    return TrueState(x, y, 0.0, 0.0, 0.0)


def test_visible_neighbors_by_range_nearest_first():
    states = {'tb3_1': state(0, 0), 'tb3_2': state(3, 0), 'tb3_3': state(1, 0),
              'tb3_4': state(4, 0)}
    assert visible_neighbors('tb3_1', states, 3.5) == ['tb3_3', 'tb3_2']


def test_unknown_robot_sees_nothing():
    assert visible_neighbors('tb3_9', {'tb3_1': state(0, 0)}, 3.5) == []
