"""Publish only ArUco IDs decoded from the image currently being processed."""

import json

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from aruco_detector import MarkerDetector, image_gray


CAMERAS = ('/camera', '/camera_chin', '/camera_left', '/camera_right', '/camera_rearDown')


class ArucoNode(Node):
    def __init__(self):
        super().__init__('go1_aruco_observer')
        cv2.setNumThreads(1)
        self.detector = MarkerDetector()
        self.output = self.create_publisher(String, '/aruco/detections', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        for prefix in CAMERAS:
            self.create_subscription(Image, prefix + '/image_raw', self.on_image, qos)
        self.get_logger().info('ArUco observer ready: five RGB cameras, DICT_4X4_50')

    def on_image(self, message):
        now = self.get_clock().now().nanoseconds / 1e9
        acquired = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        if now > 0 and now - acquired > 0.35:
            return
        gray = image_gray(message)
        if gray is None:
            return
        identifiers = self.detector.detect(gray)
        output = String()
        output.data = json.dumps({'ids': identifiers}, separators=(',', ':'))
        self.output.publish(output)


def main():
    rclpy.init()
    node = ArucoNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
