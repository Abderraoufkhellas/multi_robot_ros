"""
MPC local controller, ported from the old sim's MpcPlanner (CasADi + IPOPT).

At each step it plans the next N commands (v, w) over N * dt seconds, using
the unicycle model, so that the robot gets close to the carrot (a point of
the global path `lookahead` metres ahead) while staying clear of:
- the neighbours' predicted positions (CTRV prediction), at each future step;
- the closest obstacle points of the lidar scan.
It applies only the first command, and solves again at the next step.
Clearance constraints are "soft" (slack variables with a huge cost), so the
problem always has a solution, even when a constraint cannot be met.

Changes from the old sim (see the plan's list of old bugs):
- dt, N, speed limits and radius come from the robot model and parameters
  (it ignored dt, used v_max 0.6 m/s and radius 0.17 m);
- the safe distance to each neighbour uses that neighbour's own radius;
- neighbour predictions are aligned in time with the states (prediction.py);
- the goal check moved to the ROS node, with the one shared goal tolerance;
- "stuck" is measured in seconds, not simulation steps.
"""

import math
import time
from dataclasses import dataclass
from typing import List

import casadi as ca
import numpy as np

from mr_core.controller import ControlResult, Controller
from mr_core.path import lookahead_point
from mr_core.prediction import predict
from mr_core.robot_models import RobotModel
from mr_core.scan import closest_points
from mr_core.types import Neighbor, Path, Point, RobotState, Twist

FAR = 1.0e4     # m, where unused obstacle slots are put so they have no effect


@dataclass
class MpcParams:
    horizon: int = 15               # N: steps planned ahead (N * dt = 1.5 s at dt 0.1)
    lookahead: float = 0.8          # m, carrot distance along the global path
    margin_dynamic: float = 0.10    # m, kept between robots, on top of both radii
    margin_static: float = 0.10     # m, kept from obstacle points, on top of the radius
    max_neighbors: int = 6          # neighbours taken into account (nearest first)
    max_static_points: int = 5      # obstacle points taken into account (closest)
    q_xy: float = 5.0               # weight: distance to the carrot
    r_v: float = 0.1                # weight: speed
    r_w: float = 0.1                # weight: turn rate
    s_v: float = 0.1                # weight: change of speed between steps
    s_w: float = 0.1                # weight: change of turn rate between steps
    slack_weight: float = 1.0e6     # weight: violating a clearance constraint
    stuck_time: float = 1.0         # s without moving before the stuck recovery
    stuck_turn_rate: float = 0.3    # rad/s, recovery: turn right slowly
    max_iter: int = 500             # IPOPT iteration limit


class MpcController(Controller):

    def __init__(self, model: RobotModel, dt: float, params: MpcParams = MpcParams()):
        super().__init__(model, dt)
        self.p = params
        self.stuck_for = 0.0                      # s the MPC has asked to stay still
        self.u_prev = np.zeros((2, params.horizon))
        self._build()

    def _build(self) -> None:
        p, n = self.p, self.p.horizon
        opti = ca.Opti()
        self.opti = opti
        self.X = opti.variable(3, n + 1)          # states x, y, theta at steps 0..N
        self.U = opti.variable(2, n)              # commands v, w at steps 0..N-1
        self.slack_dyn = opti.variable(p.max_neighbors, n)
        self.slack_static = opti.variable(p.max_static_points, n)

        self.P_start = opti.parameter(3)
        self.P_ref = opti.parameter(2)
        self.P_dyn = opti.parameter(2 * p.max_neighbors, n)    # predicted neighbour x, y
        self.P_dyn_safe = opti.parameter(p.max_neighbors)      # safe distance per neighbour
        self.P_static = opti.parameter(2, p.max_static_points)

        d_static = self.model.radius + p.margin_static
        opti.subject_to(self.X[:, 0] == self.P_start)
        cost = 0
        for k in range(n):
            x, y, th = self.X[0, k], self.X[1, k], self.X[2, k]
            v, w = self.U[0, k], self.U[1, k]
            opti.subject_to(self.X[0, k + 1] == x + v * ca.cos(th) * self.dt)
            opti.subject_to(self.X[1, k + 1] == y + v * ca.sin(th) * self.dt)
            opti.subject_to(self.X[2, k + 1] == th + w * self.dt)
            opti.subject_to(opti.bounded(0.0, v, self.model.v_max))
            opti.subject_to(opti.bounded(-self.model.w_max, w, self.model.w_max))

            xn, yn = self.X[0, k + 1], self.X[1, k + 1]
            for i in range(p.max_neighbors):
                d2 = (xn - self.P_dyn[2 * i, k]) ** 2 + (yn - self.P_dyn[2 * i + 1, k]) ** 2
                opti.subject_to(self.slack_dyn[i, k] >= 0)
                opti.subject_to(d2 + self.slack_dyn[i, k] >= self.P_dyn_safe[i] ** 2)
                cost += p.slack_weight * self.slack_dyn[i, k] ** 2
            for i in range(p.max_static_points):
                d2 = (xn - self.P_static[0, i]) ** 2 + (yn - self.P_static[1, i]) ** 2
                opti.subject_to(self.slack_static[i, k] >= 0)
                opti.subject_to(d2 + self.slack_static[i, k] >= d_static ** 2)
                cost += p.slack_weight * self.slack_static[i, k] ** 2

            cost += p.q_xy * ((xn - self.P_ref[0]) ** 2 + (yn - self.P_ref[1]) ** 2)
            cost += p.r_v * v ** 2 + p.r_w * w ** 2
            if k < n - 1:
                cost += p.s_v * (self.U[0, k + 1] - v) ** 2
                cost += p.s_w * (self.U[1, k + 1] - w) ** 2
        opti.minimize(cost)
        opti.solver('ipopt', {'expand': True, 'print_time': False},
                    {'max_iter': p.max_iter, 'print_level': 0, 'sb': 'yes',
                     'acceptable_tol': 1e-2, 'acceptable_obj_change_tol': 1e-3})

    def reset(self) -> None:
        self.stuck_for = 0.0
        self.u_prev[:] = 0.0

    def _unstick(self, cmd: Twist) -> Twist:
        """Keep the command, unless the MPC has asked to stay still too long: then turn."""
        still = abs(cmd.v) < 0.02 and abs(cmd.w) < 0.1
        self.stuck_for = self.stuck_for + self.dt if still else 0.0
        if self.stuck_for > self.p.stuck_time:
            return Twist(0.0, -self.p.stuck_turn_rate)
        return cmd

    def compute(self, state: RobotState, path: Path, neighbors: List[Neighbor],
                static_points: List[Point]) -> ControlResult:
        start = time.perf_counter()
        p, n = self.p, self.p.horizon
        opti = self.opti

        carrot = lookahead_point(state, path, p.lookahead)
        opti.set_value(self.P_start, [state.x, state.y, state.theta])
        opti.set_value(self.P_ref, carrot)

        nearest = sorted(neighbors, key=lambda nb: math.hypot(nb.x - state.x, nb.y - state.y))
        nearest = nearest[:p.max_neighbors]
        dyn = np.full((2 * p.max_neighbors, n), FAR)
        safe = np.zeros(p.max_neighbors)
        for i, (nb, traj) in enumerate(zip(nearest, predict(nearest, n, self.dt))):
            dyn[2 * i:2 * i + 2, :] = traj
            safe[i] = self.model.radius + nb.radius + p.margin_dynamic
        opti.set_value(self.P_dyn, dyn)
        opti.set_value(self.P_dyn_safe, safe)

        static = np.full((2, p.max_static_points), FAR)
        for i, pt in enumerate(closest_points(static_points, state.x, state.y,
                                              p.max_static_points)):
            static[:, i] = pt
        opti.set_value(self.P_static, static)

        # Warm start: the previous solution shifted by one step; states at the current pose.
        opti.set_initial(self.U, self.u_prev)
        opti.set_initial(self.X, np.tile([[state.x], [state.y], [state.theta]], (1, n + 1)))
        opti.set_initial(self.slack_dyn, 0.0)
        opti.set_initial(self.slack_static, 0.0)

        try:
            sol = opti.solve()
            u = np.atleast_2d(sol.value(self.U))
            xs = sol.value(self.X)
            self.u_prev[:, :-1] = u[:, 1:]
            self.u_prev[:, -1] = u[:, -1]
            cmd = Twist(float(u[0, 0]), float(u[1, 0]))
            predicted = [(float(xs[0, k]), float(xs[1, k])) for k in range(n + 1)]
            ok = True
        except RuntimeError:
            # Solver failed: use the next command of the previous plan.
            cmd = Twist(float(self.u_prev[0, 0]), float(self.u_prev[1, 0]))
            self.u_prev[:, :-1] = self.u_prev[:, 1:]
            predicted, ok = [], False

        cmd = self.model.saturate(self._unstick(cmd))
        return ControlResult(cmd, predicted, ok, time.perf_counter() - start)
