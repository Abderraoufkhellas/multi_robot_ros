"""
TurtleBot3 models: size and speed limits (ROBOTIS e-Manual / turtlebot3 code).

The single place these numbers live; the launch files, the scenario checks and
the controllers all read them from here.
"""

from dataclasses import dataclass

from mr_core.types import Twist


@dataclass(frozen=True)
class RobotModel:
    name: str
    radius: float        # m, circle around the footprint
    v_max: float         # m/s, top forward speed
    w_max: float         # rad/s, top turn rate
    track_width: float   # m, distance between the two wheels

    def saturate(self, cmd: Twist, allow_reverse: bool = False) -> Twist:
        """
        A command the robot can really execute.

        As in the old sim's DifferentialRobot.step: the command is turned into
        wheel speeds, and if one wheel would exceed the top speed, both are
        scaled down by the same ratio, which keeps the turning arc.
        """
        v = cmd.v if allow_reverse else max(0.0, cmd.v)
        w = max(-self.w_max, min(self.w_max, cmd.w))
        right = v + w * self.track_width / 2
        left = v - w * self.track_width / 2
        fastest = max(abs(right), abs(left))
        if fastest > self.v_max:
            scale = self.v_max / fastest
            right, left = right * scale, left * scale
        return Twist(v=(right + left) / 2, w=(right - left) / self.track_width)


MODELS = {
    'burger': RobotModel('burger', radius=0.105, v_max=0.22, w_max=2.84, track_width=0.160),
    'waffle': RobotModel('waffle', radius=0.21, v_max=0.26, w_max=1.82, track_width=0.287),
    'waffle_pi': RobotModel('waffle_pi', radius=0.21, v_max=0.26, w_max=1.82, track_width=0.287),
}
