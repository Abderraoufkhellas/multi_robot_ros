"""
Ask every robot's global planner for a path to its scenario goal, and grade it.

    ros2 run mr_evaluation path_check scenario_02_cross

Run it while sim_scenario.launch.py runs. For each robot of the scenario it
sends the action /<robot>/compute_path_to_pose (start: where the robot's
localisation says it is; goal: the scenario goal) and prints:
- whether a path was found, and the planning time;
- its length, compared with the straight line start -> goal;
- its clearance: the smallest distance from the path to an obstacle of the
  robot's map, compared with the robot's radius (closer = collision) and with
  radius + safety margin (what the inflation tries to keep).
The paths also appear in RViz (/<robot>/plan). Nothing moves: this only plans.
"""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from mr_bringup.scenario import load_scenario, SAFETY_MARGIN
from mr_bringup.sim import find_scenario
from mr_evaluation.metrics import min_clearance, path_length

TIMEOUT = 20.0     # s to wait for a map, a planner or a result


def occupied_cells(grid: OccupancyGrid):
    """Centres (x, y) of the occupied cells of a map (value >= 65, as map_saver)."""
    info = grid.info
    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
    return [(ox + (i % info.width + 0.5) * res, oy + (i // info.width + 0.5) * res)
            for i, v in enumerate(grid.data) if v >= 65]


class PathCheck(Node):

    def __init__(self):
        super().__init__('path_check')

    def wait_for(self, future) -> bool:
        rclpy.spin_until_future_complete(self, future, timeout_sec=TIMEOUT)
        return future.done()

    def get_map(self, robot: str):
        """The robot's map, as map_server latches it (transient local)."""
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        future = rclpy.task.Future()
        sub = self.create_subscription(OccupancyGrid, f'/{robot}/map',
                                       lambda msg: future.done() or future.set_result(msg), qos)
        self.wait_for(future)
        self.destroy_subscription(sub)
        return future.result() if future.done() else None

    def plan(self, robot: str, goal_x: float, goal_y: float):
        """(path as [(x, y)], planning time in s), or (None, reason)."""
        client = ActionClient(self, ComputePathToPose, f'/{robot}/compute_path_to_pose')
        if not client.wait_for_server(timeout_sec=TIMEOUT):
            return None, 'planner not available'
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x = goal_x
        goal.goal.pose.position.y = goal_y
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = False           # start from the robot's localised pose
        goal.planner_id = 'GridBased'

        sent = client.send_goal_async(goal)
        if not self.wait_for(sent) or not sent.result().accepted:
            return None, 'goal refused'
        done = sent.result().get_result_async()
        if not self.wait_for(done):
            return None, 'no answer'
        if done.result().status != GoalStatus.STATUS_SUCCEEDED:
            return None, 'no path found (goal unreachable, or start/goal inside an obstacle)'
        result = done.result().result
        points = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses]
        time = result.planning_time.sec + result.planning_time.nanosec * 1e-9
        return points, time


def main(args=None):
    rclpy.init(args=args)
    argv = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    if len(argv) != 1:
        sys.exit('usage: ros2 run mr_evaluation path_check <scenario name or .yaml>')
    scenario = load_scenario(find_scenario(argv[0]))
    node = PathCheck()

    print(f'Global paths for {scenario.name} (radius + margin {SAFETY_MARGIN} m)')
    print(f'{"robot":7} {"result":7} {"ms":>5} {"points":>6} {"length":>7} {"straight":>8} '
          f'{"clearance":>9} {"radius":>6} {"r+margin":>8}')
    try:
        for robot in scenario.robots:
            grid = node.get_map(robot.name)
            obstacles = occupied_cells(grid) if grid else []
            points, info = node.plan(robot.name, robot.goal_x, robot.goal_y)
            if points is None:
                print(f'{robot.name:7} FAILED  {info}')
                continue
            straight = math.dist(points[0], points[-1]) if points else 0.0
            clearance = min_clearance(points, obstacles)
            verdict = ('COLLIDES' if clearance < robot.radius
                       else 'tight' if clearance < robot.radius + SAFETY_MARGIN else 'ok')
            ms = f'{1000 * info:.0f}' if info >= 0.001 else '<1'
            print(f'{robot.name:7} {verdict:7} {ms:>5} {len(points):6d} '
                  f'{path_length(points):7.2f} {straight:8.2f} {clearance:9.3f} '
                  f'{robot.radius:6.3f} {robot.radius + SAFETY_MARGIN:8.3f}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
