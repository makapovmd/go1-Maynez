"""Build an online occupancy grid from public lidar and estimated odometry."""

from array import array
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rotation(quaternion):
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def yaw(quaternion):
    x, y, z, w = quaternion
    return np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class OnlineMap(Node):
    def __init__(self):
        super().__init__('go1_online_map')
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('extent_m', 80.0)
        self.resolution = float(self.get_parameter('resolution').value)
        self.size = round(float(self.get_parameter('extent_m').value) / self.resolution)
        self.origin = -self.size * self.resolution / 2
        self.evidence = np.zeros((self.size, self.size), np.float32)
        self.observed = np.zeros((self.size, self.size), bool)
        self.poses = deque(maxlen=500)
        self.pending_scans = deque(maxlen=3)
        self.map_yaw = 0.0
        self.map_offset = np.zeros(2)
        self.last_scan = -1.0
        self.pending_initialpose = None
        self.transforms = TransformBroadcaster(self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(OccupancyGrid, '/map', qos)
        self.create_subscription(Odometry, '/odom', self.on_odometry, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.create_timer(0.05, self.tick)
        self.create_timer(0.7, self.publish_map)

    def on_odometry(self, message):
        position, q = message.pose.pose.position, message.pose.pose.orientation
        pose = np.array([position.x, position.y, position.z, q.x, q.y, q.z, q.w])
        if not np.isfinite(pose).all():
            return
        if self.poses and stamp_seconds(message.header.stamp) <= self.poses[-1][0]:
            return
        self.poses.append((stamp_seconds(message.header.stamp), pose))
        if self.pending_initialpose is not None:
            initial = self.pending_initialpose
            self.pending_initialpose = None
            self.on_initialpose(initial)

    def on_initialpose(self, message):
        if not self.poses:
            self.pending_initialpose = message
            return
        q = message.pose.pose.orientation
        wanted = np.array([q.x, q.y, q.z, q.w])
        position = message.pose.pose.position
        if not np.isfinite([position.x, position.y, *wanted]).all() or np.linalg.norm(wanted) < 1e-6:
            return
        wanted /= np.linalg.norm(wanted)
        current = self.poses[-1][1]
        self.map_yaw = float(yaw(wanted) - yaw(current[3:]))
        cosine, sine = np.cos(self.map_yaw), np.sin(self.map_yaw)
        turn = np.array([[cosine, -sine], [sine, cosine]])
        self.map_offset = np.array([position.x, position.y]) - turn @ current[:2]
        self.evidence.fill(0)
        self.observed.fill(False)
        self.pending_scans.clear()
        self.get_logger().info('Initial pose anchored map to the current odometry estimate')

    def on_scan(self, message):
        acquired = stamp_seconds(message.header.stamp)
        if acquired - self.last_scan >= 0.095:
            self.pending_scans.append(message)
            self.last_scan = acquired

    def pose_at(self, time):
        if time <= self.poses[0][0]:
            return self.poses[0][1].copy()
        previous = self.poses[0]
        for following in list(self.poses)[1:]:
            if previous[0] <= time <= following[0]:
                amount = (time - previous[0]) / (following[0] - previous[0])
                before, after = previous[1], following[1].copy()
                if before[3:] @ after[3:] < 0:
                    after[3:] *= -1
                result = before * (1 - amount) + after * amount
                result[3:] /= np.linalg.norm(result[3:])
                return result
            previous = following
        return self.poses[-1][1].copy()

    def pixels(self, points):
        return np.floor((points - self.origin) / self.resolution).astype(np.int32)

    def integrate(self, scan):
        pose = self.pose_at(stamp_seconds(scan.header.stamp))
        indices = np.arange(0, len(scan.ranges), 2)
        ranges = np.asarray(scan.ranges)[indices]
        angle = scan.angle_min + indices * scan.angle_increment
        maximum = min(scan.range_max, 18.0)
        hit = (np.isfinite(ranges) & (ranges >= max(scan.range_min, 0.18))
               & (ranges < scan.range_max - 0.03) & (ranges <= maximum))
        usable = (ranges >= max(scan.range_min, 0.18)) & ~np.isnan(ranges)
        distances = np.minimum(np.where(usable, ranges, 0.0), maximum)
        points = np.column_stack((distances * np.cos(angle), distances * np.sin(angle), np.zeros(len(angle))))
        points += [0.22, 0.0, 0.11]
        # Ignore returns on the robot itself without discarding nearby walls
        # measured beyond the forward-mounted lidar.
        hit &= ~((np.abs(points[:, 0]) <= 0.38) & (np.abs(points[:, 1]) <= 0.27))
        attitude = rotation(pose[3:])
        points = points @ attitude.T
        floor = points[:, 2] < -0.15
        hit &= ~floor
        points[floor] = np.array([0.22, 0.0, 0.11]) @ attitude.T
        cosine, sine = np.cos(self.map_yaw), np.sin(self.map_yaw)
        turn = np.array([[cosine, -sine], [sine, cosine]])
        position = turn @ pose[:2] + self.map_offset
        endpoints = self.pixels((points[:, :2] + pose[:2]) @ turn.T + self.map_offset)
        endpoints = np.clip(endpoints, 0, self.size - 1)
        visible = np.zeros_like(self.evidence, dtype=np.uint8)
        cv2.fillPoly(visible, [endpoints], 1)
        center = self.pixels(position)
        cv2.circle(visible, tuple(center), round(0.25 / self.resolution), 1, -1)
        seen = visible.astype(bool)
        self.evidence[seen] = np.maximum(-3.0, self.evidence[seen] - 0.15)
        self.observed[seen] = True
        occupied = endpoints[hit]
        self.evidence[occupied[:, 1], occupied[:, 0]] += 0.85
        self.observed[occupied[:, 1], occupied[:, 0]] = True
        np.minimum(self.evidence, 3.0, out=self.evidence)
        # Clear the padded footprint after marking, including old returns from
        # startup while the quadruped is standing up.
        footprint = np.array([[0.38, 0.27, 0.0], [0.38, -0.27, 0.0],
                              [-0.38, -0.27, 0.0], [-0.38, 0.27, 0.0]]) @ attitude.T
        footprint = self.pixels((footprint[:, :2] + pose[:2]) @ turn.T + self.map_offset)
        visible.fill(0)
        cv2.fillPoly(visible, [footprint], 1)
        body = visible.astype(bool)
        self.evidence[body] = -3.0
        self.observed[body] = True

    def tick(self):
        if not self.poses:
            return
        while self.pending_scans:
            message = self.pending_scans[0]
            if stamp_seconds(message.header.stamp) > self.poses[-1][0]:
                break
            self.pending_scans.popleft()
            self.integrate(message)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.translation.x = float(self.map_offset[0])
        transform.transform.translation.y = float(self.map_offset[1])
        transform.transform.rotation.z = float(np.sin(self.map_yaw / 2))
        transform.transform.rotation.w = float(np.cos(self.map_yaw / 2))
        self.transforms.sendTransform(transform)

    def publish_map(self):
        if not self.poses:
            return
        values = np.full(self.evidence.shape, -1, np.int8)
        values[self.observed] = 0
        values[self.evidence > 0.65] = 100
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.info.resolution = self.resolution
        message.info.width = self.size
        message.info.height = self.size
        message.info.origin.position.x = self.origin
        message.info.origin.position.y = self.origin
        message.info.origin.orientation.w = 1.0
        message.data = array('b', values.tobytes())
        self.output.publish(message)


def main():
    rclpy.init()
    node = OnlineMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
