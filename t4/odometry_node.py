"""Publish sensor-based odometry and its identical odom-to-trunk transform."""

from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster

from scan_odometry import Attitudes, ScanOdometry, rotation


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class OdometryNode(Node):
    def __init__(self):
        super().__init__('go1_sensor_odometry')
        self.attitudes = Attitudes()
        self.estimator = ScanOdometry()
        self.scans = deque(maxlen=4)
        self.gyroscope = np.zeros(3)
        self.previous_time = None
        self.output = self.create_publisher(Odometry, '/odom', 10)
        self.transforms = TransformBroadcaster(self)
        self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.02, self.tick)
        self.get_logger().info('T4 ready: IMU + robust lidar submap odometry, odom -> trunk at 50 Hz')

    def on_imu(self, message):
        quat = message.orientation
        if message.orientation_covariance[0] < 0:
            return
        accepted = self.attitudes.add(seconds(message.header.stamp), (quat.x, quat.y, quat.z, quat.w))
        gyro = message.angular_velocity
        values = np.array([gyro.x, gyro.y, gyro.z])
        if accepted and np.isfinite(values).all():
            self.gyroscope = values

    def on_scan(self, message):
        if np.isfinite([message.angle_min, message.angle_increment, message.range_min, message.range_max]).all():
            self.scans.append(message)

    def tick(self):
        now = self.get_clock().now()
        time = now.nanoseconds / 1e9
        if self.previous_time is not None and time < self.previous_time:
            self.attitudes = Attitudes()
            self.estimator = ScanOdometry()
            self.scans.clear()
        self.previous_time = time
        if not self.attitudes.samples or time <= 0:
            return
        while self.scans:
            message = self.scans[0]
            acquired = seconds(message.header.stamp)
            if acquired > self.attitudes.samples[-1][0] and time - acquired < 0.04:
                break
            self.scans.popleft()
            quaternion = self.attitudes.at(acquired)
            self.estimator.update(acquired, message.ranges, message.angle_min, message.angle_increment,
                                  message.range_min, message.range_max, quaternion)

        quaternion = self.attitudes.at(time)
        position = self.estimator.predict(time)
        if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
            return
        output = Odometry()
        output.header.stamp = now.to_msg()
        output.header.frame_id = 'odom'
        output.child_frame_id = 'trunk'
        output.pose.pose.position.x = float(position[0])
        output.pose.pose.position.y = float(position[1])
        # The flat-floor model estimates horizontal translation and IMU attitude.
        output.pose.pose.position.z = 0.0
        output.pose.pose.orientation.x = float(quaternion[0])
        output.pose.pose.orientation.y = float(quaternion[1])
        output.pose.pose.orientation.z = float(quaternion[2])
        output.pose.pose.orientation.w = float(quaternion[3])
        velocity = self.estimator.output_velocity(time)
        body_velocity = rotation(quaternion).T @ np.array([*velocity, 0.0])
        output.twist.twist.linear.x = float(body_velocity[0])
        output.twist.twist.linear.y = float(body_velocity[1])
        output.twist.twist.linear.z = float(body_velocity[2])
        output.twist.twist.angular.x = float(self.gyroscope[0])
        output.twist.twist.angular.y = float(self.gyroscope[1])
        output.twist.twist.angular.z = float(self.gyroscope[2])
        variance = max(0.0001, self.estimator.residual ** 2) if self.estimator.tree is not None else 1.0
        for index in (0, 7):
            output.pose.covariance[index] = variance
            output.twist.covariance[index] = max(0.001, 10 * variance)
        output.pose.covariance[14] = 0.01
        for index in (21, 28, 35):
            output.pose.covariance[index] = 0.0001
            output.twist.covariance[index] = 0.0001
        transform = TransformStamped()
        transform.header = output.header
        transform.child_frame_id = output.child_frame_id
        transform.transform.translation.x = output.pose.pose.position.x
        transform.transform.translation.y = output.pose.pose.position.y
        transform.transform.translation.z = output.pose.pose.position.z
        transform.transform.rotation = output.pose.pose.orientation
        self.output.publish(output)
        self.transforms.sendTransform(transform)


def main():
    rclpy.init()
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
