"""
Predicting where the neighbours will be (ported from the old sim's NeighborPredictor).
"""

from dataclasses import replace
from typing import List

import numpy as np

from mr_core.types import Neighbor


def extrapolate(n: Neighbor, dt: float) -> Neighbor:
    """
    Where neighbour n is dt seconds after it was measured, if it kept its
    velocity (straight line). Used to bring delayed data (network, lidar) up
    to "now" before the controllers use it.
    """
    return replace(n, x=n.x + n.vx * dt, y=n.y + n.vy * dt)


def predict(neighbors: List[Neighbor], steps: int, dt: float) -> List[np.ndarray]:
    """
    Future positions of each neighbour, as arrays of shape (2, steps): row 0
    is x, row 1 is y, column k is the position at time (k + 1) * dt.

    Model: CTRV (Constant Turn Rate and Velocity): the neighbour keeps its
    speed and turn rate, so it drives along an arc; when it does not turn
    (|w| tiny), a straight line (constant velocity).

    Change from the old sim: column k is now at time (k + 1) * dt, the time of
    the MPC's state X[k + 1] that it is compared with. It was at k * dt, one
    step too early.
    """
    t = np.arange(1, steps + 1) * dt
    predictions = []
    for n in neighbors:
        v, w, theta0 = n.speed, n.w, n.heading
        if abs(w) < 1e-4 or v < 1e-3:
            x = n.x + n.vx * t
            y = n.y + n.vy * t
        else:
            theta = theta0 + w * t
            x = n.x + (v / w) * (np.sin(theta) - np.sin(theta0))
            y = n.y - (v / w) * (np.cos(theta) - np.cos(theta0))
        predictions.append(np.vstack((x, y)))
    return predictions
