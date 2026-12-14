"""
The controller node: one per robot, in its namespace (e.g. /tb3_1).

It is the ROS adapter around mr_core: it gathers the inputs from topics and
TF, calls the controller (MPC or ORCA) every 1 / rate seconds, and publishes
the command. The algorithms themselves know nothing about ROS.

States:
  IDLE      no goal yet; publishes nothing
  PLANNING  goal received; asks the planner for a path (compute_path_to_pose)
  DRIVING   follows the path with the controller, avoiding neighbours/obstacles;
            asks for a new path if pushed off it by more than replan_distance
  ARRIVED   within goal_tolerance of the goal: stopped, until a new goal

Topics (relative, so /tb3_1/... in namespace tb3_1):
  in   goal_pose (geometry_msgs/PoseStamped, map frame; RViz "2D Goal Pose" works)
       odom (current speeds), scan (obstacle points), neighbors (mr_msgs/NeighborArray)
       TF map -> <robot>/base_footprint (where the robot is: AMCL + odometry)
  out  cmd_vel, local_plan (MPC's predicted path), controller_status (std_msgs/String)
"""

import dataclasses
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist as TwistMsg
from mr_msgs.msg import NeighborArray
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from mr_core.controller import make_controller
from mr_core.mpc import MpcParams
from mr_core.orca import OrcaParams
from mr_core.robot_models import MODELS
from mr_core.scan import remove_neighbor_points, scan_to_points
from mr_core.types import Neighbor, RobotState

PARAMS = {'mpc': MpcParams, 'orca': OrcaParams}


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def distance_to_path(x: float, y: float, path) -> float:
    """Distance from (x, y) to the nearest point of the path's points."""
    return min(math.hypot(px - x, py - y) for px, py in path)


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller')
        robot = self.get_namespace().strip('/')
        decl = self.declare_parameter
        self.kind = decl('controller', 'mpc').value
        self.model = MODELS[decl('model', 'burger').value]
        self.rate = decl('rate', 10.0).value
        self.goal_tolerance = decl('goal_tolerance', 0.10).value
        self.replan_distance = decl('replan_distance', 0.5).value
        self.static_range = decl('static_range', 1.5).value      # m, obstacle points kept
        self.input_timeout = decl('input_timeout', 0.5).value    # s, older inputs ignored
        self.map_frame = decl('map_frame', 'map').value
        self.base_frame = decl('base_frame', f'{robot}/base_footprint').value

        # Controller parameters: "mpc.horizon", "orca.k_w"... default to mr_core's values.
        params = {}
        for f in dataclasses.fields(PARAMS[self.kind]):
            params[f.name] = decl(f'{self.kind}.{f.name}', f.default).value
        self.controller = make_controller(self.kind, self.model, 1.0 / self.rate, params)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(NeighborArray, 'neighbors', self.on_neighbors, 10)
        self.cmd_pub = self.create_publisher(TwistMsg, 'cmd_vel', 10)
        self.local_plan_pub = self.create_publisher(PathMsg, 'local_plan', 10)
        self.status_pub = self.create_publisher(String, 'controller_status', 10)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        self.state = 'IDLE'
        self.goal = None              # (x, y)
        self.path = []                # [(x, y)], map frame
        self.planning = False         # a path request is in flight
        self.speeds = (0.0, 0.0)      # (v, w) from odometry
        self.scan = None              # (receive time, LaserScan)
        self.neighbors = None         # (receive time, [Neighbor])
        self.solve_times, self.failures, self.last_report = [], 0, time.monotonic()
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(f'{self.kind.upper()} controller for a {self.model.name}, '
                               f'{self.rate:.0f} Hz, goal tolerance {self.goal_tolerance} m')

    # --- inputs ------------------------------------------------------------

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_goal(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ('', self.map_frame):
            self.get_logger().error(f'goal in frame "{msg.header.frame_id}", '
                                    f'expected "{self.map_frame}": ignored')
            return
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.path = []
        self.controller.reset()
        self.set_state('PLANNING')
        self.request_path()

    def on_odom(self, msg: Odometry) -> None:
        self.speeds = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = (self.now(), msg)

    def on_neighbors(self, msg: NeighborArray) -> None:
        self.neighbors = (self.now(), [Neighbor(n.id, n.x, n.y, n.vx, n.vy, n.w, n.radius)
                                       for n in msg.neighbors])

    def fresh(self, item):
        """The data of a (time, data) input, or None if missing or too old."""
        if item is None or self.now() - item[0] > self.input_timeout:
            return None
        return item[1]

    def pose(self, frame: str):
        """(x, y, yaw) of `frame` in the map frame, or None if TF cannot tell yet."""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    # --- planning ----------------------------------------------------------

    def request_path(self) -> None:
        if self.planning or self.goal is None:
            return
        if not self.planner.server_is_ready():
            self.get_logger().warn('planner not ready yet, will retry', throttle_duration_sec=2.0)
            return
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = self.map_frame
        goal.goal.pose.position.x, goal.goal.pose.position.y = self.goal
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = False        # from where localisation says the robot is
        goal.planner_id = 'GridBased'
        self.planning = True
        self.planner.send_goal_async(goal).add_done_callback(self.on_path_accepted)

    def on_path_accepted(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self.planning = False
            self.get_logger().error('planner refused the request')
            return
        handle.get_result_async().add_done_callback(self.on_path)

    def on_path(self, future) -> None:
        self.planning = False
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            self.get_logger().error('no path to the goal, will retry',
                                    throttle_duration_sec=2.0)
            return
        self.path = [(p.pose.position.x, p.pose.position.y) for p in result.result.path.poses]
        self.path[-1] = self.goal
        if self.state == 'PLANNING':
            self.solve_times, self.failures, self.last_report = [], 0, time.monotonic()
            self.set_state('DRIVING')

    # --- control loop ------------------------------------------------------

    def set_state(self, state: str) -> None:
        if state != self.state:
            self.get_logger().info(f'{self.state} -> {state}')
        self.state = state
        self.status_pub.publish(String(data=state))

    def stop(self) -> None:
        self.cmd_pub.publish(TwistMsg())

    def step(self) -> None:
        if self.state == 'PLANNING' and not self.path:
            self.request_path()      # retry until the planner answers with a path
            return
        if self.state != 'DRIVING':
            return

        pose = self.pose(self.base_frame)
        if pose is None:
            self.get_logger().warn('no pose (TF map -> base) yet: stopped',
                                   throttle_duration_sec=2.0)
            self.stop()
            return
        x, y, theta = pose
        if math.hypot(self.goal[0] - x, self.goal[1] - y) < self.goal_tolerance:
            self.stop()
            self.set_state('ARRIVED')
            return
        if distance_to_path(x, y, self.path) > self.replan_distance:
            self.request_path()      # pushed off the path: new path from here

        neighbors = self.fresh(self.neighbors) or []
        static_points = []
        scan = self.fresh(self.scan)
        sensor = self.pose(scan.header.frame_id) if scan else None
        if sensor:
            static_points = scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                           scan.range_min, scan.range_max, *sensor,
                                           max_distance=self.static_range)
            static_points = remove_neighbor_points(static_points, neighbors)

        state = RobotState(x, y, theta, *self.speeds)
        result = self.controller.compute(state, self.path, neighbors, static_points)
        msg = TwistMsg()
        msg.linear.x, msg.angular.z = result.cmd.v, result.cmd.w
        self.cmd_pub.publish(msg)
        self.publish_local_plan(result.predicted_path)
        self.report(result)

    def publish_local_plan(self, points) -> None:
        msg = PathMsg()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in points:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = px, py
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.local_plan_pub.publish(msg)

    def report(self, result) -> None:
        """Every 10 s: how long the controller takes (it must stay below 1 / rate)."""
        self.solve_times.append(result.solve_time)
        self.failures += not result.ok
        if time.monotonic() - self.last_report < 10.0:
            return
        t = sorted(self.solve_times)
        self.get_logger().info(
            f'{self.kind} solve time over {len(t)} steps: median {1000 * t[len(t) // 2]:.1f} '
            f'ms, max {1000 * t[-1]:.1f} ms (budget {1000 / self.rate:.0f} ms); '
            f'failed solves: {self.failures}')
        self.solve_times, self.failures, self.last_report = [], 0, time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
