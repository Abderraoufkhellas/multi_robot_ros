"""
Compare each robot's localisation with Gazebo's true pose (simulation only).

    ros2 run mr_evaluation localization_check
    ros2 run mr_evaluation localization_check --ros-args -p robots:="['tb3_1', 'tb3_2']"

Every second, for each robot, it compares:
- the ESTIMATE: where the robot thinks it is, i.e. TF map -> <robot>/base_footprint.
  That is AMCL's correction (map -> odom) followed by the wheel odometry
  (odom -> base_footprint): exactly the pose the planners and controllers
  will use;
- the TRUTH: the robot's pose in Gazebo, from /gazebo/model_states.
It prints the position and heading errors, and a summary when stopped (Ctrl+C).

Ground truth is allowed here because this node only grades the robots; no
controller may ever read /gazebo/model_states.
"""

import math

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from mr_evaluation.metrics import ErrorStats, pose_error, yaw_from_quaternion


class LocalizationCheck(Node):

    def __init__(self):
        super().__init__('localization_check')
        self.declare_parameter('robots', [''])           # empty: every model named tb3_*
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('period', 1.0)            # s between checks
        robots = [r for r in self.get_parameter('robots').value if r]
        self.robots = robots or None
        self.map_frame = self.get_parameter('map_frame').value

        self.truth = {}                                  # robot -> (x, y, yaw)
        self.stats = {}                                  # robot -> ErrorStats
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states,
                                 qos_profile_sensor_data)
        self.create_timer(self.get_parameter('period').value, self.check)

    def on_states(self, msg: ModelStates) -> None:
        for name, pose in zip(msg.name, msg.pose):
            if (self.robots and name in self.robots) or (not self.robots
                                                         and name.startswith('tb3_')):
                q = pose.orientation
                self.truth[name] = (pose.position.x, pose.position.y,
                                    yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def estimate(self, robot: str):
        """Where the robot thinks it is, or None if TF cannot tell yet."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, f'{robot}/base_footprint',
                                                Time())   # Time() = latest available
        except TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def check(self) -> None:
        if not self.truth:
            self.get_logger().info('waiting for /gazebo/model_states ...')
            return
        lines = []
        for robot in sorted(self.truth):
            est = self.estimate(robot)
            if est is None:
                lines.append(f'{robot}: no estimate yet (TF {self.map_frame} -> '
                             f'{robot}/base_footprint missing)')
                continue
            d_pos, d_yaw = pose_error(self.truth[robot], est)
            self.stats.setdefault(robot, ErrorStats()).add(d_pos, d_yaw)
            lines.append(f'{robot}: error {100 * d_pos:5.1f} cm  {math.degrees(d_yaw):5.1f} deg')
        self.get_logger().info(' | '.join(lines))

    def print_summary(self) -> None:
        print('\nLocalisation error (estimate vs Gazebo truth)')
        print(f'{"robot":8} {"checks":>6} {"mean cm":>8} {"max cm":>7} '
              f'{"mean deg":>9} {"max deg":>8}')
        for robot in sorted(self.stats):
            mean_p, max_p, mean_y, max_y = self.stats[robot].summary()
            print(f'{robot:8} {len(self.stats[robot].position):6d} {100 * mean_p:8.1f} '
                  f'{100 * max_p:7.1f} {math.degrees(mean_y):9.1f} {math.degrees(max_y):8.1f}')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
