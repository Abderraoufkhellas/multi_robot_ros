"""
The TurtleBot3 burger, the only robot of the fleet: size and speed limits.
"""

from mr_core.types import Twist

RADIUS = 0.105       # m, circle around the footprint
V_MAX = 0.22         # m/s, top forward speed
W_MAX = 2.84         # rad/s, top turn rate
TRACK_WIDTH = 0.160  # m, distance between the two wheels


def saturate(cmd: Twist) -> Twist:
    """
    A command the burger can really execute (no reverse).

    As in the old sim's DifferentialRobot.step: if one wheel would exceed the
    top speed, both are scaled down by the same ratio, which keeps the arc.
    """
    v = max(0.0, cmd.v)
    w = max(-W_MAX, min(W_MAX, cmd.w))
    right = v + w * TRACK_WIDTH / 2
    left = v - w * TRACK_WIDTH / 2
    fastest = max(abs(right), abs(left))
    if fastest > V_MAX:
        right, left = right * V_MAX / fastest, left * V_MAX / fastest
    return Twist(v=(right + left) / 2, w=(right - left) / TRACK_WIDTH)
