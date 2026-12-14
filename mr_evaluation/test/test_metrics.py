"""Tests for mr_evaluation.metrics."""

import math

import pytest

from mr_evaluation.metrics import (ErrorStats, min_clearance, path_length, pose_error,
                                   wrap_angle, yaw_from_quaternion)


def test_wrap_angle():
    assert wrap_angle(0.0) == 0.0
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)


def test_yaw_from_quaternion():
    half = math.radians(30) / 2
    assert yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)) == pytest.approx(
        math.radians(30))


def test_pose_error_wraps_heading_across_pi():
    # 179 deg vs -179 deg are 2 deg apart, not 358.
    d_pos, d_yaw = pose_error((1.0, 2.0, math.radians(179)), (1.03, 2.04, math.radians(-179)))
    assert d_pos == pytest.approx(0.05)
    assert d_yaw == pytest.approx(math.radians(2))


def test_error_stats():
    stats = ErrorStats()
    assert all(math.isnan(v) for v in stats.summary())
    stats.add(0.02, 0.1)
    stats.add(0.04, 0.3)
    assert stats.summary() == pytest.approx((0.03, 0.04, 0.2, 0.3))


def test_path_length():
    assert path_length([]) == 0.0
    assert path_length([(0.0, 0.0), (3.0, 4.0), (3.0, 5.0)]) == pytest.approx(6.0)


def test_min_clearance():
    path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    assert min_clearance(path, [(1.0, 0.5), (5.0, 5.0)]) == pytest.approx(0.5)
    assert min_clearance(path, []) == math.inf
