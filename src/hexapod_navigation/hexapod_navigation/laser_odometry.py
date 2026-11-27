#!/usr/bin/env python3
"""laser_odometry: odom -> base_link from cmd_vel dead reckoning corrected by
lidar scan matching (see scan_icp.py).

The hexapod has no wheel encoders, so a bare cmd_vel integral drifts as soon as
a foot slips. Each lidar scan is matched against a keyframe scan; the match
replaces the dead-reckoning guess, which only serves as the starting point.
If a match is poor (blank wall, corridor, people walking past) the node simply
keeps the cmd_vel estimate for that scan, so it is never worse than before.

Subscribes: scan (LaserScan), cmd_vel (Twist: what the gait actually receives)
Publishes:  odom (Odometry), TF odom -> base_link
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from hexapod_navigation.scan_icp import ScanMatchOdometry, scan_to_points


class LaserOdometryNode(Node):
    def __init__(self):
        super().__init__('laser_odometry')
        for name, default in (('odom_frame', 'odom'), ('base_frame', 'base_link'),
                              ('publish_rate_hz', 30.0), ('lidar_x', 0.0), ('lidar_y', 0.0),
                              ('lidar_yaw', -1.5708), ('range_min', 0.2), ('range_max', 8.0),
                              ('max_points', 270), ('cmd_timeout_s', 0.5),
                              ('use_scan_matching', True)):
            self.declare_parameter(name, default)
        g = lambda n: self.get_parameter(n).value
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        self.range_min, self.range_max = float(g('range_min')), float(g('range_max'))
        self.max_points = int(g('max_points'))
        self.cmd_timeout = float(g('cmd_timeout_s'))
        self.matching = bool(g('use_scan_matching'))
        self.core = ScanMatchOdometry((float(g('lidar_x')), float(g('lidar_y')), float(g('lidar_yaw'))))

        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = self.get_clock().now()
        self.last_update = self.get_clock().now()
        self.counts = {}
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(1.0 / float(g('publish_rate_hz')), self.tick)
        self.create_timer(10.0, self.report)
        self.get_logger().info('laser_odometry ready (scan matching %s)' % ('on' if self.matching else 'OFF'))

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd_time = self.get_clock().now()

    def _current_cmd(self, now):
        if (now - self.cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            return (0.0, 0.0, 0.0)
        return self.cmd

    def on_scan(self, msg):
        if not self.matching:
            return
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                             max(self.range_min, msg.range_min), min(self.range_max, msg.range_max),
                             self.max_points)
        status = self.core.update_scan(pts)
        self.counts[status] = self.counts.get(status, 0) + 1

    def tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_update).nanoseconds * 1e-9
        self.last_update = now
        if dt <= 0.0 or dt > 1.0:
            return
        vx, vy, wz = self._current_cmd(now)
        self.core.predict(vx, vy, wz, dt)
        x, y, th = self.core.pose
        stamp = now.to_msg()
        qz, qw = math.sin(th / 2.0), math.cos(th / 2.0)

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.05
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = vx, vy, wz
        self.pub.publish(odom)

        t = TransformStamped()
        t.header.stamp, t.header.frame_id = stamp, self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf.sendTransform(t)

    def report(self):
        if self.counts:
            self.get_logger().info('scan matching over last 10 s: %s' % self.counts)
            total = sum(self.counts.values())
            bad = self.counts.get('fallback', 0)
            if total >= 10 and bad / total > 0.5:
                self.get_logger().warn('most scans failed to match; odometry is mostly cmd_vel guesses '
                                       '(blank walls? wrong lidar_yaw?)')
        self.counts = {}


def main(args=None):
    rclpy.init(args=args)
    node = LaserOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
