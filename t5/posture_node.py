"""Prepare a walking body height through CHAMP's public body-pose command.

CHAMP interprets position.z as an offset from its nominal 0.28 m height.
Navigation becomes ready after the platform is ready, raised and settled.
"""

import math

import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class PostureNode(Node):
    def __init__(self):
        super().__init__('go1_walking_posture')
        self.declare_parameter('height_offset_m', 0.06)
        self.declare_parameter('ramp_duration_s', 3.0)
        self.declare_parameter('settle_duration_s', 0.75)
        self.offset = float(self.get_parameter('height_offset_m').value)
        self.ramp = float(self.get_parameter('ramp_duration_s').value)
        self.settle = float(self.get_parameter('settle_duration_s').value)
        if (not all(math.isfinite(v) for v in (self.offset, self.ramp, self.settle))
                or not 0.0 <= self.offset <= 0.10 or self.ramp <= 0.0 or self.settle < 0.0):
            raise ValueError('Finite values required: height offset 0..0.10 m, ramp positive, settle nonnegative')
        self.output = self.create_publisher(Pose, '/body_pose', 1)
        self.ready = False
        self.started = None
        self.holding = False
        self.hold_started = None
        self.navigation_ready = False
        ready_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.readiness_output = self.create_publisher(Bool, '/go1/navigation_ready', ready_qos)
        self.readiness_output.publish(Bool(data=False))
        self.create_subscription(Bool, '/go1_ready', self.on_ready, ready_qos)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'Waiting for /go1_ready; public body-pose height offset +{self.offset:.3f} m; '
            f'ramp {self.ramp:.1f} s, hold {self.settle:.2f} s before navigation')

    def on_ready(self, message):
        if message.data:
            self.ready = True

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0 or not self.ready:
            return
        if self.started is None or now < self.started:
            self.started = now
            self.holding = False
            self.hold_started = None
            if self.navigation_ready:
                self.navigation_ready = False
                self.readiness_output.publish(Bool(data=False))
        fraction = min(1.0, (now - self.started) / self.ramp)
        message = Pose()
        message.position.z = fraction * self.offset
        message.orientation.w = 1.0
        self.output.publish(message)
        if fraction >= 1.0 and not self.holding:
            self.holding = True
            self.hold_started = now
            self.get_logger().info(f'Holding body height offset +{self.offset:.3f} m')
        if (self.hold_started is not None and now - self.hold_started >= self.settle
                and not self.navigation_ready):
            self.navigation_ready = True
            self.readiness_output.publish(Bool(data=True))
            self.get_logger().info('Walking posture settled; navigation ready')


def main():
    rclpy.init()
    node = PostureNode()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
