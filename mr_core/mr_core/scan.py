"""
Turning a lidar scan into obstacle points for the controllers.

In the old sim, World.get_lidar_scan gave exact points on obstacle surfaces.
Here they come from the real scan: each valid reading becomes a point in the
map frame; points that belong to a known neighbour are removed (the
controller already avoids it as a moving robot), and the controllers keep
the few they need (MPC: the closest ones, ORCA: one per direction).
"""

import math
from typing import List, Sequence

from mr_core.burger import RADIUS
from mr_core.types import Neighbor, Point


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float,
                   sensor_x: float, sensor_y: float, sensor_yaw: float,
                   max_distance: float) -> List[Point]:
    """
    Map-frame points of the valid readings closer than max_distance.

    sensor_x, sensor_y, sensor_yaw: the lidar's pose in the map frame.
    Readings outside [range_min, range_max], inf or nan are skipped.
    """
    points = []
    for i, r in enumerate(ranges):
        if not (range_min <= r <= range_max) or r > max_distance:
            continue      # also false for nan
        a = sensor_yaw + angle_min + i * angle_increment
        points.append((sensor_x + r * math.cos(a), sensor_y + r * math.sin(a)))
    return points


def remove_neighbor_points(points: List[Point], neighbors: List[Neighbor],
                           margin: float = 0.1) -> List[Point]:
    """Points farther than the burger's radius + margin from every neighbour."""
    return [p for p in points
            if all(math.hypot(p[0] - n.x, p[1] - n.y) > RADIUS + margin for n in neighbors)]


def closest_points(points: List[Point], x: float, y: float, count: int) -> List[Point]:
    """The `count` points closest to (x, y), nearest first."""
    return sorted(points, key=lambda p: math.hypot(p[0] - x, p[1] - y))[:count]


def one_point_per_direction(points: List[Point], x: float, y: float,
                            angle_step: float) -> List[Point]:
    """
    Thin points out: around (x, y), keep only the closest point in each
    angular sector of angle_step radians. A wall then gives one point every
    few degrees instead of hundreds.
    """
    best = {}
    for p in points:
        sector = int(math.floor(math.atan2(p[1] - y, p[0] - x) / angle_step))
        d = math.hypot(p[0] - x, p[1] - y)
        if sector not in best or d < best[sector][0]:
            best[sector] = (d, p)
    return [p for _, p in sorted(best.values())]
