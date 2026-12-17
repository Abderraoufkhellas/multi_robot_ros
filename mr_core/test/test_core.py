"""Tests for mr_core: helpers, then MPC and ORCA in closed loop (no ROS)."""

import math

import numpy as np
import pytest

from mr_core.burger import RADIUS, saturate
from mr_core.controller import make_controller
from mr_core.path import lookahead_point
from mr_core.prediction import predict
from mr_core.scan import (closest_points, one_point_per_direction, remove_neighbor_points,
                          scan_to_points)
from mr_core.types import Neighbor, RobotState, Twist

DT = 0.1


# --- helpers ---------------------------------------------------------------

def test_saturate_keeps_turning_arc():
    cmd = saturate(Twist(0.22, 2.0))                 # right wheel would be too fast
    assert max(abs(cmd.v + cmd.w * 0.08), abs(cmd.v - cmd.w * 0.08)) == pytest.approx(0.22)
    assert cmd.v / cmd.w == pytest.approx(0.22 / 2.0)   # same arc radius
    assert saturate(Twist(-0.1, 0.0)).v == 0.0       # no reverse


def test_lookahead_walks_along_the_path():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    assert lookahead_point(RobotState(0.5, 0.1), path, 0.3) == pytest.approx((0.8, 0.0))
    assert lookahead_point(RobotState(0.9, 0.0), path, 0.5) == pytest.approx((1.0, 0.4))
    assert lookahead_point(RobotState(1.0, 0.9), path, 0.5) == (1.0, 1.0)   # end: the goal


def test_lookahead_never_points_back_on_sparse_paths():
    # Old bug: 0.5 m past the start, the start point was chosen as the carrot.
    carrot = lookahead_point(RobotState(0.497, 0.058), [(0.0, 0.0), (1.5, 0.5)], 0.5)
    assert carrot[0] > 0.497


def test_prediction_straight_and_arc():
    straight = predict([Neighbor('a', 0.0, 0.0, vx=0.2)], 3, DT)[0]
    np.testing.assert_allclose(straight, [[0.02, 0.04, 0.06], [0.0, 0.0, 0.0]], atol=1e-9)
    # Quarter circle of radius 1 in pi/2 s, turning left from (0, 0) heading +x.
    arc = predict([Neighbor('b', 0.0, 0.0, vx=1.0, w=1.0)], 1, math.pi / 2)[0]
    np.testing.assert_allclose(arc[:, 0], [1.0, 1.0], atol=1e-9)


def test_scan_points_and_filters():
    # Lidar at (1, 0) facing +y: readings at -90, 0, +90 deg; one invalid.
    pts = scan_to_points([2.0, 1.0, float('inf')], -math.pi / 2, math.pi / 2, 0.12, 3.5,
                         1.0, 0.0, math.pi / 2, max_distance=3.0)
    np.testing.assert_allclose(pts, [(3.0, 0.0), (1.0, 1.0)], atol=1e-9)
    assert remove_neighbor_points(pts, [Neighbor('n', 1.0, 1.05)]) == [pts[0]]
    assert closest_points(pts, 1.0, 0.0, 1) == [pts[1]]
    wall = [(2.0, y / 100) for y in range(-50, 51)]       # 101 points on a wall
    assert 3 <= len(one_point_per_direction(wall, 0.0, 0.0, math.radians(10))) <= 4


# --- closed loop -------------------------------------------------------------

def step(state: RobotState, cmd: Twist) -> RobotState:
    """Unicycle model, as the old sim's DifferentialRobot.step."""
    return RobotState(state.x + cmd.v * math.cos(state.theta) * DT,
                      state.y + cmd.v * math.sin(state.theta) * DT,
                      state.theta + cmd.w * DT, cmd.v, cmd.w)


def as_neighbor(name: str, s: RobotState) -> Neighbor:
    return Neighbor(name, s.x, s.y, s.v * math.cos(s.theta), s.v * math.sin(s.theta), s.w)


def run(controllers, starts, goals, obstacles=(), seconds=40.0, tolerance=0.10):
    """Drive robots to their goals; return final states, min robot gap, max solve time."""
    states = list(starts)
    paths = [[(s.x, s.y), g] for s, g in zip(starts, goals)]
    min_gap, slowest = math.inf, 0.0
    for _ in range(int(seconds / DT)):
        cmds = []
        for i, ctrl in enumerate(controllers):
            if math.dist((states[i].x, states[i].y), goals[i]) < tolerance:
                cmds.append(Twist())
                continue
            others = [as_neighbor(str(j), s) for j, s in enumerate(states) if j != i]
            res = ctrl.compute(states[i], paths[i], others, list(obstacles))
            slowest = max(slowest, res.solve_time)
            cmds.append(res.cmd)
        states = [step(s, c) for s, c in zip(states, cmds)]
        for i in range(len(states)):
            for j in range(i + 1, len(states)):
                min_gap = min(min_gap, math.dist((states[i].x, states[i].y),
                                                 (states[j].x, states[j].y)))
        if all(math.dist((s.x, s.y), g) < tolerance for s, g in zip(states, goals)):
            break
    return states, min_gap, slowest


@pytest.mark.parametrize('name', ['mpc', 'orca'])
def test_single_robot_reaches_goal(name):
    ctrl = make_controller(name, DT, {})
    (final,), _, slowest = run([ctrl], [RobotState(0.0, 0.0, math.pi / 2)], [(1.5, 0.5)])
    assert math.dist((final.x, final.y), (1.5, 0.5)) < 0.10
    assert slowest < 0.5           # loose: CI machines are slow; see the ROS logs for real times


@pytest.mark.parametrize('name', ['mpc', 'orca'])
def test_two_robots_swap_without_collision(name):
    ctrls = [make_controller(name, DT, {}) for _ in range(2)]
    starts = [RobotState(-1.5, 0.0, 0.0), RobotState(1.5, 0.02, math.pi)]
    goals = [(1.5, 0.0), (-1.5, 0.0)]
    finals, min_gap, _ = run(ctrls, starts, goals, seconds=60.0)
    assert min_gap > 2 * RADIUS                   # never touched
    for s, g in zip(finals, goals):
        assert math.dist((s.x, s.y), g) < 0.10


def test_mpc_keeps_clear_of_obstacle_points():
    ctrl = make_controller('mpc', DT, {})
    # A post of obstacle points right on the straight line to the goal.
    post = [(0.75 + 0.05 * math.cos(a), 0.05 * math.sin(a))
            for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)]
    state, closest = RobotState(0.0, 0.0, 0.0), math.inf
    for _ in range(200):
        state = step(state, ctrl.compute(state, [(0.0, 0.0), (1.5, 0.0)], [], post).cmd)
        closest = min(closest, min(math.dist((state.x, state.y), p) for p in post))
    assert closest > RADIUS
    assert math.dist((state.x, state.y), (1.5, 0.0)) < 0.15


def test_extrapolate_moves_along_velocity():
    from mr_core.prediction import extrapolate
    n = extrapolate(Neighbor('a', 1.0, 2.0, vx=0.2, vy=-0.1, w=0.5), 0.5)
    assert (n.x, n.y, n.vx, n.vy, n.w) == pytest.approx((1.1, 1.95, 0.2, -0.1, 0.5))
