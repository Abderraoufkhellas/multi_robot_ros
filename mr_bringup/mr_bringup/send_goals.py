"""
Send every robot of a scenario its goal, all at the same moment.

    ros2 run mr_bringup send_goals scenario_02_cross

Run it once sim_scenario.launch.py is up. It waits until every robot's
controller listens on /<robot>/goal_pose, then publishes all the goals
together, so all robots start at the same time (a fair experiment).

The controllers never read the scenario file: they take goals from this
topic, so on real robots goals can come from RViz ("2D Goal Pose", with the
topic set to /tb3_1/goal_pose) or from a fleet manager instead.
"""

import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped

from mr_bringup.scenario import load_scenario
from mr_bringup.sim import find_scenario

WAIT = 120.0     # s to wait for all controllers


def main(args=None):
    rclpy.init(args=args)
    argv = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    if len(argv) != 1:
        sys.exit('usage: ros2 run mr_bringup send_goals <scenario name or .yaml>')
    scenario = load_scenario(find_scenario(argv[0]))
    node = rclpy.create_node('send_goals')
    pubs = {r.name: node.create_publisher(PoseStamped, f'/{r.name}/goal_pose', 10)
            for r in scenario.robots}
    try:
        deadline = time.monotonic() + WAIT
        while any(p.get_subscription_count() == 0 for p in pubs.values()):
            if time.monotonic() > deadline:
                missing = [n for n, p in pubs.items() if p.get_subscription_count() == 0]
                sys.exit(f'no controller listening for {missing}: is the scenario running?')
            rclpy.spin_once(node, timeout_sec=0.2)
        time.sleep(0.5)     # let the new connections settle
        for r in scenario.robots:
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = r.goal_x, r.goal_y
            msg.pose.orientation.w = 1.0
            pubs[r.name].publish(msg)
            print(f'{r.name} ({r.controller}): goal ({r.goal_x}, {r.goal_y})')
        time.sleep(0.5)     # let the messages go out before closing
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
