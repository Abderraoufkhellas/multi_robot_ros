"""
Following the global path: which point of it to head for now.
"""

import math

from mr_core.types import Path, Point, RobotState


def _project(px: float, py: float, a: Point, b: Point):
    """Closest point to (px, py) on segment a-b: (fraction along it in [0, 1], distance)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy)
                                              / length2))
    return t, math.hypot(a[0] + t * dx - px, a[1] + t * dy - py)


def lookahead_point(state: RobotState, path: Path, distance: float) -> Point:
    """
    The "carrot": the point `distance` metres further along the path than the robot.

    The robot is first projected onto the path (the closest point of its
    segments), then the carrot is found by walking `distance` metres along the
    path from there. Near the end of the path, it is the goal itself.

    Change from the old sim's BasePlanner.get_lookahead_point, which took the
    first path POINT farther than `distance`, starting from the closest path
    POINT: with sparse points, that closest point could be behind the robot
    and become the carrot, sending the robot backwards.
    """
    if not path:
        raise ValueError('path must contain at least one point')
    if len(path) == 1:
        return path[0]

    # 1. Where the robot is along the path: segment index and fraction.
    best = min(range(len(path) - 1),
               key=lambda i: _project(state.x, state.y, path[i], path[i + 1])[1])
    t, _ = _project(state.x, state.y, path[best], path[best + 1])

    # 2. Walk `distance` metres forward from there.
    a, b = path[best], path[best + 1]
    seg = math.dist(a, b)
    remaining = distance + t * seg          # measured from the start of segment `best`
    for i in range(best, len(path) - 1):
        a, b = path[i], path[i + 1]
        seg = math.dist(a, b)
        if remaining <= seg and seg > 0:
            f = remaining / seg
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        remaining -= seg
    return path[-1]
