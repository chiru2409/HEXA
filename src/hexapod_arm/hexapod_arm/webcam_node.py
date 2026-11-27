#!/usr/bin/env python3
# encoding: utf-8
"""
webcam_node -- USB webcam (V4L2) publisher, no cv_bridge needed.

Publishes
    arm_camera/image_raw             sensor_msgs/Image (bgr8)
    arm_camera/image_raw/compressed  sensor_msgs/CompressedImage (jpeg)

Raw images are OFF by default (publish_raw:=true to enable; heavy on a Jetson).
Defaults to 640x480 @ 15 fps MJPG: MJPG keeps USB bandwidth low (important when
the CSI camera, lidar and two servo buses share the Jetson), and 15 fps is
plenty for a VLA loop that runs at a few Hz.
"""
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


class WebcamNode(Node):
    def __init__(self):
        super().__init__('webcam_node')
        self.declare_parameter('device', '/dev/video1')   # or an int index
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('fourcc', 'MJPG')
        self.declare_parameter('frame_id', 'arm_camera')
        self.declare_parameter('publish_raw', False)   # raw 640x480 is ~0.9 MB/frame; enable only for rviz/debug
        self.declare_parameter('jpeg_quality', 85)

        dev = self.get_parameter('device').value
        if isinstance(dev, str) and dev.isdigit():
            dev = int(dev)
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        fourcc = self.get_parameter('fourcc').value
        if fourcc:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter('width').value))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter('height').value))
        self.cap.set(cv2.CAP_PROP_FPS, float(self.get_parameter('fps').value))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f'could not open camera {dev}. Check `ls /dev/video*` and `v4l2-ctl --list-devices`.')

        self.frame_id = self.get_parameter('frame_id').value
        self.publish_raw = bool(self.get_parameter('publish_raw').value)
        self.quality = int(self.get_parameter('jpeg_quality').value)
        self.period = 1.0 / float(self.get_parameter('fps').value)
        self.raw_pub = self.create_publisher(Image, 'arm_camera/image_raw', 2)
        self.jpg_pub = self.create_publisher(CompressedImage, 'arm_camera/image_raw/compressed', 2)

        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f'webcam {dev}: {int(self.cap.get(3))}x{int(self.cap.get(4))} -> arm_camera/image_raw')

    def _loop(self):
        next_t = time.monotonic()
        fails = 0
        while self._run and rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                fails += 1
                if fails % 50 == 1:
                    self.get_logger().warn('camera read failed')
                time.sleep(0.05)
                continue
            fails = 0
            now = time.monotonic()
            if now < next_t - 0.3 * self.period:
                continue                       # drop frames above the target rate (with jitter tolerance)
            next_t = max(next_t + self.period, now - self.period)
            stamp = self.get_clock().now().to_msg()

            ok_j, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok_j:
                c = CompressedImage()
                c.header.stamp, c.header.frame_id = stamp, self.frame_id
                c.format = 'jpeg'
                c.data = buf.tobytes()
                self.jpg_pub.publish(c)
            if self.publish_raw:
                m = Image()
                m.header.stamp, m.header.frame_id = stamp, self.frame_id
                m.height, m.width = frame.shape[:2]
                m.encoding = 'bgr8'
                m.step = frame.shape[1] * 3
                m.data = frame.tobytes()
                self.raw_pub.publish(m)

    def destroy_node(self):
        self._run = False
        self._thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebcamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
