"""
The controller node: one per robot (a burger), in its namespace (e.g. /tb3_1).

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
from mr_core.prediction import extrapolate
from mr_core.scan import remove_neighbor_points, scan_to_points
from mr_core.types import Neighbor, RobotState

PARAMS = {'mpc': MpcParams, 'orca': OrcaParams}


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller')
        robot = self.get_namespace().strip('/')
        decl = self.declare_parameter
        self.kind = decl('controller', 'mpc').value
        rate = decl('rate', 10.0).value
        self.goal_tolerance = decl('goal_tolerance', 0.10).value
        self.replan_distance = decl('replan_distance', 0.5).value
        self.static_range = decl('static_range', 1.5).value      # m, obstacle points kept
        self.base_frame = f'{robot}/base_footprint'

        # Controller parameters: "mpc.horizon", "orca.k_w"... default to mr_core's values.
        params = {f.name: decl(f'{self.kind}.{f.name}', f.default).value
                  for f in dataclasses.fields(PARAMS[self.kind])}
        self.controller = make_controller(self.kind, 1.0 / rate, params)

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
        self.scan = None              # last LaserScan
        self.neighbors = (0.0, [])    # (stamp in s, [Neighbor]) of the last message
        self.solve_times, self.last_report = [], time.monotonic()
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(f'{self.kind.upper()} controller, {rate:.0f} Hz')

    # --- inputs ------------------------------------------------------------

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.path = []
        self.controller.reset()
        self.set_state('PLANNING')

    def on_odom(self, msg: Odometry) -> None:
        self.speeds = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def on_neighbors(self, msg: NeighborArray) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.neighbors = (stamp, [Neighbor(n.id, n.x, n.y, n.vx, n.vy, n.w)
                                  for n in msg.neighbors])

    def pose(self, frame: str):
        """(x, y, yaw) of `frame` in the map frame, or None if TF cannot tell yet."""
        try:
            t = self.tf_buffer.lookup_transform('map', frame, Time())
        except TransformException:
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    # --- planning ----------------------------------------------------------

    def request_path(self) -> None:
        # A request sent before the planner is reachable would be lost: wait for it.
        if self.planning or not self.planner.server_is_ready():
            return
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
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
            return
        handle.get_result_async().add_done_callback(self.on_path)

    def on_path(self, future) -> None:
        self.planning = False
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            return                    # no path: asked again at the next step
        self.path = [(p.pose.position.x, p.pose.position.y) for p in result.result.path.poses]
        self.path[-1] = self.goal
        if self.state == 'PLANNING':
            self.solve_times, self.last_report = [], time.monotonic()
            self.set_state('DRIVING')

    # --- control loop ------------------------------------------------------

    def set_state(self, state: str) -> None:
        self.get_logger().info(f'{self.state} -> {state}')
        self.state = state
        self.status_pub.publish(String(data=state))

    def step(self) -> None:
        if self.state == 'PLANNING':
            self.request_path()       # until the planner answers with a path
            return
        if self.state != 'DRIVING':
            return

        pose = self.pose(self.base_frame)
        if pose is None:
            self.cmd_pub.publish(TwistMsg())
            return
        x, y, theta = pose
        if math.hypot(self.goal[0] - x, self.goal[1] - y) < self.goal_tolerance:
            self.cmd_pub.publish(TwistMsg())
            self.set_state('ARRIVED')
            return
        if min(math.hypot(px - x, py - y) for px, py in self.path) > self.replan_distance:
            self.request_path()       # pushed off the path: new path from here

        # Neighbours as they are now: moved forward by the age of their message.
        stamp, latest = self.neighbors
        age = max(0.0, self.get_clock().now().nanoseconds * 1e-9 - stamp)
        neighbors = [extrapolate(n, age) for n in latest]

        static_points = []
        sensor = self.pose(self.scan.header.frame_id) if self.scan else None
        if sensor:
            s = self.scan
            static_points = remove_neighbor_points(
                scan_to_points(s.ranges, s.angle_min, s.angle_increment, s.range_min,
                               s.range_max, *sensor, max_distance=self.static_range),
                neighbors)

        state = RobotState(x, y, theta, *self.speeds)
        result = self.controller.compute(state, self.path, neighbors, static_points)
        msg = TwistMsg()
        msg.linear.x, msg.angular.z = result.cmd.v, result.cmd.w
        self.cmd_pub.publish(msg)
        self.publish_local_plan(result.predicted_path)
        self.report(result.solve_time)

    def publish_local_plan(self, points) -> None:
        msg = PathMsg()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for px, py in points:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = px, py
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.local_plan_pub.publish(msg)

    def report(self, solve_time: float) -> None:
        """Every 10 s: how long the controller takes (it must stay below 1 / rate)."""
        self.solve_times.append(solve_time)
        if time.monotonic() - self.last_report < 10.0:
            return
        t = sorted(self.solve_times)
        self.get_logger().info(f'{self.kind} solve time over {len(t)} steps: '
                               f'median {1000 * t[len(t) // 2]:.1f} ms, max {1000 * t[-1]:.1f} ms')
        self.solve_times, self.last_report = [], time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(TwistMsg())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
