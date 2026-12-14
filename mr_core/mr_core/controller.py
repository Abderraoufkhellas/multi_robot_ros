"""
The interface every local controller follows (MPC, ORCA, later others).

Same role as the old sim's BasePlanner.compute_safe_velocity: given where the
robot is, the global path, the neighbours and nearby obstacle points, return
the velocity command for this control step. The ROS node (mr_control) only
calls compute(), so a new controller is a new subclass and one name in
make_controller(); nothing else changes.
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List

from mr_core.robot_models import RobotModel
from mr_core.types import Neighbor, Path, Point, RobotState, Twist


@dataclass
class ControlResult:
    cmd: Twist                                       # already within the robot's limits
    predicted_path: Path = field(default_factory=list)   # for display; empty if none
    ok: bool = True                                  # False: fallback command (e.g. solver failed)
    solve_time: float = 0.0                          # s spent in compute()


class Controller(ABC):

    def __init__(self, model: RobotModel, dt: float):
        self.model = model
        self.dt = dt        # s, the control period: compute() is called every dt

    @abstractmethod
    def compute(self, state: RobotState, path: Path, neighbors: List[Neighbor],
                static_points: List[Point]) -> ControlResult:
        """One control step. path: global path in the map frame, ends at the goal."""

    def reset(self) -> None:
        """Forget the past (warm starts, stuck counters), e.g. for a new goal."""


def make_controller(name: str, model: RobotModel, dt: float, params: dict) -> Controller:
    """The controller called `name`, with its parameters (dict of field: value)."""
    if name == 'mpc':
        from mr_core.mpc import MpcController, MpcParams
        return MpcController(model, dt, MpcParams(**params))
    if name == 'orca':
        from mr_core.orca import OrcaController, OrcaParams
        return OrcaController(model, dt, OrcaParams(**params))
    raise ValueError(f'unknown controller "{name}", use mpc or orca')
