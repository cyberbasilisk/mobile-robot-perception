#!/usr/bin/env python3
"""
target_follower_node

Turns detections into motion: search for the target, center it in the image,
drive toward it, and stop at a set distance (measured with the LIDAR).

  Subscribes:  /detections (vision_msgs/Detection2DArray)
               /scan       (sensor_msgs/LaserScan)
  Publishes:   /cmd_vel    (geometry_msgs/Twist)

States:
  SEARCH   target not seen recently  -> rotate in place until it appears
  TRACK    target seen, off-center   -> rotate to center it
  APPROACH target centered           -> drive forward
  ARRIVED  front range <= stop_dist  -> stop

Do not run this together with obstacle_avoider_node, teleop, or Nav2: they
all publish to /cmd_vel.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection2DArray


class TargetFollower(Node):

    def __init__(self):
        super().__init__('target_follower_node')

        self.declare_parameter('image_width', 640)
        self.declare_parameter('target_class', '')        # '' = any detection
        self.declare_parameter('stop_distance', 0.6)      # m, from LIDAR
        self.declare_parameter('approach_speed', 0.15)    # m/s
        self.declare_parameter('search_speed', 0.4)       # rad/s
        self.declare_parameter('turn_gain', 0.8)          # rad/s per unit error
        self.declare_parameter('center_tolerance', 0.12)  # fraction of half-width
        self.declare_parameter('lost_timeout', 1.0)       # s
        self.declare_parameter('front_arc_deg', 20.0)

        p = self.get_parameter
        self.image_width = p('image_width').value
        self.target_class = p('target_class').value
        self.stop_distance = p('stop_distance').value
        self.approach_speed = p('approach_speed').value
        self.search_speed = p('search_speed').value
        self.turn_gain = p('turn_gain').value
        self.center_tolerance = p('center_tolerance').value
        self.lost_timeout = p('lost_timeout').value
        self.front_arc_deg = p('front_arc_deg').value

        self.error = 0.0            # normalized horizontal offset, -1..1
        self.last_seen = None       # rclpy Time of last matching detection
        self.front_range = math.inf
        self.state = None

        scan_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(
            Detection2DArray, '/detections', self.detections_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, scan_qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(0.1, self.control_loop)   # 10 Hz
        self.get_logger().info('target_follower_node started')

    def detections_callback(self, msg: Detection2DArray):
        candidates = []
        for det in msg.detections:
            cls = det.results[0].hypothesis.class_id if det.results else ''
            if self.target_class and cls != self.target_class:
                continue
            candidates.append(det)
        if not candidates:
            return
        # If several match, follow the biggest (probably the closest).
        best = max(candidates, key=lambda d: d.bbox.size_x * d.bbox.size_y)
        half = self.image_width / 2.0
        self.error = (best.bbox.center.position.x - half) / half
        self.last_seen = self.get_clock().now()

    def scan_callback(self, msg: LaserScan):
        half_arc = math.radians(self.front_arc_deg / 2.0)
        vals = []
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if -half_arc <= angle <= half_arc and math.isfinite(r) and r > 0.01:
                vals.append(r)
        self.front_range = min(vals) if vals else math.inf

    def set_state(self, new_state):
        if new_state != self.state:
            self.state = new_state
            self.get_logger().info(f'State: {new_state}')

    def control_loop(self):
        cmd = Twist()

        seen_recently = (
            self.last_seen is not None and
            (self.get_clock().now() - self.last_seen).nanoseconds / 1e9
            < self.lost_timeout
        )

        if not seen_recently:
            self.set_state('SEARCH')
            cmd.angular.z = self.search_speed
        elif abs(self.error) > self.center_tolerance:
            self.set_state('TRACK')
            # Target to the right of center (error > 0) -> turn right (negative z)
            cmd.angular.z = max(-0.8, min(0.8, -self.turn_gain * self.error))
        elif self.front_range > self.stop_distance:
            self.set_state('APPROACH')
            cmd.linear.x = self.approach_speed
            cmd.angular.z = -self.turn_gain * self.error
        else:
            self.set_state('ARRIVED')

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TargetFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
