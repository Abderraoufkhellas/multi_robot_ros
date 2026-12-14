"""
Error measures for evaluation. Plain Python (no ROS), so it can be unit tested.
"""

import math
from dataclasses import dataclass, field
from typing import List, Tuple

Pose2D = Tuple[float, float, float]      # x (m), y (m), yaw (rad)


def wrap_angle(a: float) -> float:
    """Angle brought into [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Heading (rotation about the vertical axis) of a 3D orientation."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_error(truth: Pose2D, estimate: Pose2D) -> Tuple[float, float]:
    """Position error (m) and absolute heading error (rad) of an estimate."""
    return (math.hypot(estimate[0] - truth[0], estimate[1] - truth[1]),
            abs(wrap_angle(estimate[2] - truth[2])))


@dataclass
class ErrorStats:
    """Running statistics of one robot's localisation error."""

    position: List[float] = field(default_factory=list)
    heading: List[float] = field(default_factory=list)

    def add(self, position_error: float, heading_error: float) -> None:
        self.position.append(position_error)
        self.heading.append(heading_error)

    def summary(self) -> Tuple[float, float, float, float]:
        """Mean and max position error (m), mean and max heading error (rad)."""
        if not self.position:
            return (math.nan,) * 4
        n = len(self.position)
        return (sum(self.position) / n, max(self.position),
                sum(self.heading) / n, max(self.heading))


Point = Tuple[float, float]


def path_length(points: List[Point]) -> float:
    """Total length (m) of a path given as a list of (x, y)."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def min_clearance(points: List[Point], obstacles: List[Point]) -> float:
    """
    Smallest distance (m) from any path point to any obstacle point.

    With obstacles given as occupied map cell centres, the result is within
    half a cell of the distance to the obstacle's surface.
    """
    if not points or not obstacles:
        return math.inf
    return min(math.dist(p, o) for p in points for o in obstacles)
