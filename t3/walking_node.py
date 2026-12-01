from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import LowCmd, LowState

from policy import Policy
from safety_node import MOTORS, SERVO_MODE, SafetyNode


COMMAND_TIMEOUT_NS = 500_000_000
STATE_TIMEOUT_NS = 100_000_000


class WalkingNode(Node):
    def __init__(self):
        super().__init__('go1_walking_policy')
        self.policy = Policy(Path(__file__).with_name('weights.json'))
        self.command = None
        self.state = None
        self.last_inference = None
        self.goal = None
        self.output = self.create_publisher(LowCmd, '/lowcmd_bare', 5)
        self.create_subscription(Twist, '/cmd_vel', self._on_command, qos_profile_sensor_data)
        self.create_subscription(LowState, '/lowstate', self._on_state, qos_profile_sensor_data)
        self.create_timer(0.01, self._tick)
        self.get_logger().info('T3 policy ready: /cmd_vel, /lowstate -> /lowcmd_bare -> T2 safety block')

    def _on_command(self, message):
        command = np.array((message.linear.x, message.linear.y, message.angular.z))
        self.command = (self.get_clock().now().nanoseconds, command) if np.isfinite(command).all() else None

    def _on_state(self, message):
        motors = message.motor_state[:MOTORS]
        joint = np.array([(motor.q, motor.dq) for motor in motors])
        quat = np.array(message.imu_state.quaternion)
        gyro = np.array(message.imu_state.gyroscope)
        accel = np.array(message.imu_state.accelerometer)
        force = np.array(message.foot_force)
        if not all(np.isfinite(values).all() for values in (joint, quat, gyro, accel, force)):
            self.state = None
            return
        norm = np.linalg.norm(quat)
        if norm < 1e-6:
            self.state = None
            return
        self.state = self.get_clock().now().nanoseconds, (joint[:, 0], joint[:, 1], quat / norm, gyro, accel, force)

    def _stop(self):
        if self.last_inference is not None:
            self.policy.reset()
            self.last_inference = None
            self.goal = None

    def _tick(self):
        now = self.get_clock().now().nanoseconds
        if (self.command is None or self.state is None
                or not 0 <= now - self.command[0] < COMMAND_TIMEOUT_NS
                or not 0 <= now - self.state[0] < STATE_TIMEOUT_NS
                or not self.command[1].any()):
            self._stop()
            return
        dt = self.policy.period if self.last_inference is None else (now - self.last_inference) / 1e9
        if self.goal is None or dt >= self.policy.period - 0.001:
            command = np.clip(self.command[1], (-0.6, -0.3, -0.6), (0.6, 0.3, 0.6))
            self.goal = self.policy.step(*self.state[1], command, min(dt, 2 * self.policy.period))
            self.last_inference = now
            if np.shape(self.goal) != (MOTORS,) or not np.isfinite(self.goal).all():
                self._stop()
                return

        result = LowCmd()
        for index, angle in enumerate(self.goal):
            motor = result.motor_cmd[index]
            motor.mode = SERVO_MODE
            motor.q = float(angle)
            motor.kp = float(self.policy.kp)
            motor.kd = float(self.policy.kd)
        # Only SafetyNode can send actuator commands to /lowcmd.
        self.output.publish(result)


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    nodes = []
    try:
        nodes.append(SafetyNode())
        nodes.append(WalkingNode())
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
