"""
ORCA local controller, ported from the old sim's OrcaPlanner (RVO2 library).

ORCA (Optimal Reciprocal Collision Avoidance) picks the velocity closest to a
preferred one (full speed towards the carrot) among the velocities that
cannot collide with any neighbour within time_horizon seconds, assuming the
neighbours also do half of the avoiding ("reciprocal"). ORCA thinks of the
robot as able to move in any direction; a differential robot cannot move
sideways, so the chosen (vx, vy) is turned into (v, w): turn towards it, and
drive forward only as much as the robot already faces it.

Changes from the old sim:
- max speed and radius come from the robot model (it used 1.0 m/s and 0.2 m),
  plus a margin, and each neighbour keeps its own radius;
- lidar points are thinned to one per direction (it used every point);
- the goal check moved to the ROS node, with the one shared goal tolerance.
"""

import math
import time
from dataclasses import dataclass
from typing import List

import rvo2

from mr_core.controller import ControlResult, Controller
from mr_core.path import lookahead_point
from mr_core.robot_models import RobotModel
from mr_core.scan import one_point_per_direction
from mr_core.types import Neighbor, Path, Point, RobotState, Twist


@dataclass
class OrcaParams:
    lookahead: float = 0.5          # m, carrot distance along the global path
    margin: float = 0.05            # m, added to this robot's radius
    neighbor_dist: float = 3.5      # m, neighbours farther than this are ignored
    max_neighbors: int = 10
    time_horizon: float = 5.0       # s, safe from neighbours for this long
    time_horizon_obst: float = 2.0  # s, safe from obstacle points for this long
    point_angle_step: float = 0.1745   # rad (10 deg): one obstacle point per sector
    point_size: float = 0.02        # m, each obstacle point becomes a square this wide
    k_w: float = 4.0                # turn rate per radian of heading error


class OrcaController(Controller):

    def __init__(self, model: RobotModel, dt: float, params: OrcaParams = OrcaParams()):
        super().__init__(model, dt)
        self.p = params

    def _add_agent(self, sim, x: float, y: float, vx: float, vy: float, radius: float) -> int:
        return sim.addAgent((x, y), self.p.neighbor_dist, self.p.max_neighbors,
                            self.p.time_horizon, self.p.time_horizon_obst, radius,
                            self.model.v_max, (vx, vy))

    def compute(self, state: RobotState, path: Path, neighbors: List[Neighbor],
                static_points: List[Point]) -> ControlResult:
        start = time.perf_counter()
        p, v_max = self.p, self.model.v_max

        # 1. Preferred velocity: full speed towards the carrot.
        cx, cy = lookahead_point(state, path, p.lookahead)
        dx, dy = cx - state.x, cy - state.y
        dist = math.hypot(dx, dy)
        pref = (dx / dist * v_max, dy / dist * v_max) if dist > 0.01 else (0.0, 0.0)

        # 2. A fresh ORCA scene: this robot is agent 0, then the neighbours.
        radius = self.model.radius + p.margin
        sim = rvo2.PyRVOSimulator(self.dt, p.neighbor_dist, p.max_neighbors, p.time_horizon,
                                  p.time_horizon_obst, radius, v_max)
        me = self._add_agent(sim, state.x, state.y, state.v * math.cos(state.theta),
                             state.v * math.sin(state.theta), radius)
        for nb in neighbors:
            self._add_agent(sim, nb.x, nb.y, nb.vx, nb.vy, nb.radius)

        # 3. Each kept obstacle point becomes a tiny square obstacle.
        e = p.point_size / 2
        for x, y in one_point_per_direction(static_points, state.x, state.y,
                                            p.point_angle_step):
            sim.addObstacle([(x - e, y - e), (x + e, y - e), (x + e, y + e), (x - e, y + e)])
        sim.processObstacles()

        # 4. The safe velocity closest to the preferred one.
        sim.setAgentPrefVelocity(me, pref)
        sim.doStep()
        vx, vy = sim.getAgentVelocity(me)

        # 5. (vx, vy) -> (v, w) for a robot that cannot move sideways.
        speed = math.hypot(vx, vy)
        if speed < 0.01:
            cmd = Twist(0.0, 0.0)
        else:
            error = (math.atan2(vy, vx) - state.theta + math.pi) % (2 * math.pi) - math.pi
            cmd = Twist(max(0.0, speed * math.cos(error)), p.k_w * error)

        return ControlResult(self.model.saturate(cmd), [], True, time.perf_counter() - start)
