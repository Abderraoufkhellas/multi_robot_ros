"""
Which robots a robot can see. Plain Python (no ROS), so it can be unit tested.
"""

import math
from dataclasses import dataclass
from typing import Dict, List


@dataclass
class TrueState:
    """A robot's true state in the map frame (from the simulator)."""

    x: float
    y: float
    vx: float
    vy: float
    w: float


def visible_neighbors(robot: str, states: Dict[str, TrueState],
                      max_range: float) -> List[str]:
    """
    Names of the other robots within max_range (m) of robot, nearest first.

    A first approximation of what the lidar would see: range only, no
    occlusion (a robot hidden behind a pillar is still "seen").
    """
    if robot not in states:
        return []
    me = states[robot]
    others = [(math.hypot(s.x - me.x, s.y - me.y), name)
              for name, s in states.items() if name != robot]
    return [name for d, name in sorted(others) if d <= max_range]
