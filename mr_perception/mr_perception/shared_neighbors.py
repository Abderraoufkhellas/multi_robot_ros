"""
Neighbour source from SHARED POSES: the robots tell each other where they are.

One node per robot, in its namespace (e.g. /tb3_1). Every 0.1 s it:
1. TELLS: publishes this robot's pose (TF map -> base_footprint, from AMCL)
   and velocity (from the wheel odometry) on /fleet/states.
2. LISTENS: publishes the other robots it heard from on /<robot>/neighbors,
   each moved forward to now along its velocity (it was sent a bit earlier).

/fleet/states is one topic shared by all robots. On the real robots it goes
over Wi-Fi: every machine needs the same ROS_DOMAIN_ID, and synchronised
clocks (chrony), since each state carries the time of its robot's clock.
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from mr_msgs.msg import Neighbor, NeighborArray

MAX_RANGE = 3.5     # m, only robots this close are published as neighbours
TIMEOUT = 1.0       # s, a robot not heard from for longer is dropped (gone, Wi-Fi lost)


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class SharedNeighbors(Node):

    def __init__(self):
        super().__init__('shared_neighbors')
        self.robot = self.get_namespace().strip('/')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(NeighborArray, '/fleet/states', self.on_state,
                                 qos_profile_sensor_data)
        self.fleet_pub = self.create_publisher(NeighborArray, '/fleet/states',
                                               qos_profile_sensor_data)
        self.neighbors_pub = self.create_publisher(NeighborArray, 'neighbors', 10)

        self.v = 0.0            # this robot's speeds, from odometry
        self.w = 0.0
        self.others = {}        # other robot's name -> (time of its state, Neighbor)
        self.create_timer(0.1, self.step)

    def on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def on_state(self, msg):
        n = msg.neighbors[0]
        if n.id != self.robot:              # our own state comes back too
            self.others[n.id] = (seconds(msg.header.stamp), n)

    def step(self):
        # Where am I? (no answer while localisation is starting)
        try:
            t = self.tf_buffer.lookup_transform('map', f'{self.robot}/base_footprint', Time())
        except TransformException:
            return
        x = t.transform.translation.x
        y = t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # 1. TELL: my state, stamped with the time of my pose.
        me = Neighbor()
        me.id = self.robot
        me.x = x
        me.y = y
        me.vx = self.v * math.cos(yaw)      # forward speed turned into map directions
        me.vy = self.v * math.sin(yaw)
        me.w = self.w
        tell = NeighborArray()
        tell.header.stamp = t.header.stamp
        tell.header.frame_id = 'map'
        tell.neighbors.append(me)
        self.fleet_pub.publish(tell)

        # 2. LISTEN: the others, moved forward to now.
        now = self.get_clock().now()
        out = NeighborArray()
        out.header.stamp = now.to_msg()
        out.header.frame_id = 'map'
        for stamp, n in self.others.values():
            age = max(0.0, now.nanoseconds * 1e-9 - stamp)
            if age > TIMEOUT:
                continue
            moved = Neighbor()
            moved.id = n.id
            moved.x = n.x + n.vx * age
            moved.y = n.y + n.vy * age
            moved.vx = n.vx
            moved.vy = n.vy
            moved.w = n.w
            if math.hypot(moved.x - x, moved.y - y) <= MAX_RANGE:
                out.neighbors.append(moved)
        self.neighbors_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SharedNeighbors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
