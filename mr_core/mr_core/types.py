"""
Data types shared by the algorithms (ROS-free equivalents of ROS messages).
"""

import math
from dataclasses import dataclass
from typing import List, Tuple

Point = Tuple[float, float]
Path = List[Point]


@dataclass
class RobotState:
    """The robot's own state: pose in the map frame, and current speeds."""

    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0   # heading (rad)
    v: float = 0.0       # forward speed (m/s)
    w: float = 0.0       # turn rate (rad/s)


@dataclass
class Twist:
    """A velocity command, like geometry_msgs/Twist for a differential robot."""

    v: float = 0.0       # forward speed (m/s)
    w: float = 0.0       # turn rate (rad/s)


@dataclass
class Neighbor:
    """Another robot, as mr_msgs/Neighbor: position and velocity in the map frame."""

    id: str
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    w: float = 0.0       # turn rate; 0 if unknown
    radius: float = 0.105

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    @property
    def heading(self) -> float:
        """Direction of motion (rad). Meaningless when the neighbour is still."""
        return math.atan2(self.vy, self.vx)
