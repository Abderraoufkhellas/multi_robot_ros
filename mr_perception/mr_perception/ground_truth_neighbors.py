"""
Neighbour source from SIMULATION GROUND TRUTH (Gazebo only, never on robots).

One node for the whole simulated fleet: it reads every model's true state
on /gazebo/model_states and publishes, for each robot, the other robots
within lidar range on /<robot>/neighbors (mr_msgs/NeighborArray).

It is one of the interchangeable neighbour sources: the lidar tracker
(neighbor_source: lidar) and shared poses (neighbor_source: shared) will
publish the same topic and message, so the controllers do not change.
This one is the reference: perfect positions and velocities, no delay,
no occlusion. It gives the best result the controllers can reach.

Parameters:
  robots      names of the fleet's robots (= Gazebo model names)
  radii       their radii (m), same order
  max_range   m, only robots this close are published (lidar range)
  rate        Hz, publishing rate (the lidar scans at 5 Hz)
"""

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from mr_msgs.msg import Neighbor, NeighborArray
from mr_perception.visibility import TrueState, visible_neighbors


class GroundTruthNeighbors(Node):

    def __init__(self):
        super().__init__('ground_truth_neighbors')
        self.declare_parameter('robots', [''])
        self.declare_parameter('radii', [0.0])
        self.declare_parameter('max_range', 3.5)
        self.declare_parameter('rate', 10.0)
        robots = [r for r in self.get_parameter('robots').value if r]
        radii = list(self.get_parameter('radii').value)
        if not robots or len(radii) != len(robots):
            raise ValueError('give the robots and one radius per robot')
        self.radius = dict(zip(robots, radii))
        self.max_range = self.get_parameter('max_range').value

        self.states = {}
        self.pubs = {r: self.create_publisher(NeighborArray, f'/{r}/neighbors', 10)
                     for r in robots}
        self.create_subscription(ModelStates, '/gazebo/model_states', self.on_states,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish)
        self.get_logger().info(f'GROUND TRUTH neighbours for {robots} (simulation only)')

    def on_states(self, msg: ModelStates) -> None:
        for name, pose, twist in zip(msg.name, msg.pose, msg.twist):
            if name in self.radius:
                self.states[name] = TrueState(pose.position.x, pose.position.y,
                                              twist.linear.x, twist.linear.y, twist.angular.z)

    def publish(self) -> None:
        if not self.states:
            return
        stamp = self.get_clock().now().to_msg()
        for robot, pub in self.pubs.items():
            out = NeighborArray()
            out.header.stamp = stamp
            out.header.frame_id = 'map'
            for name in visible_neighbors(robot, self.states, self.max_range):
                s = self.states[name]
                out.neighbors.append(Neighbor(id=name, x=s.x, y=s.y, vx=s.vx, vy=s.vy,
                                              w=s.w, radius=self.radius[name]))
            pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthNeighbors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
