#!/usr/bin/env python3
"""scan_filter: scan_raw -> scan with a clamped range window and the robot's
own legs/arm blanked out, so SLAM and the costmaps never see the body."""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from hexapod_navigation.scan_filter_core import filter_ranges


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.declare_parameter('range_min', 0.20)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('lidar_yaw', -1.5708)
        # comma-separated sectors "start0,end0,start1,end1" in degrees in the BASE
        # frame (0 = robot forward, + = counter-clockwise), e.g. "-30,30,150,-150"
        self.declare_parameter('mask_deg', '')
        g = lambda n: self.get_parameter(n).value
        self.rmin, self.rmax, self.yaw = float(g('range_min')), float(g('range_max')), float(g('lidar_yaw'))
        masks = [float(v) for v in str(g('mask_deg')).replace(' ', '').split(',') if v]
        self.masks = masks if len(masks) >= 2 else []
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_raw', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info('scan_filter: %.2f-%.2f m, %d masked sector(s)' %
                               (self.rmin, self.rmax, len(self.masks) // 2))

    def on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max = msg.angle_min, msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment, out.scan_time = msg.time_increment, msg.scan_time
        out.range_min = max(msg.range_min, self.rmin)
        out.range_max = min(msg.range_max, self.rmax)
        out.ranges = filter_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                                   out.range_min, out.range_max, self.masks, self.yaw).tolist()
        out.intensities = msg.intensities
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
