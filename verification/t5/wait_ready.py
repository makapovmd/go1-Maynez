"""Wait for a standing robot before starting independent contact collection."""

import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool

rclpy.init()
node = rclpy.create_node('contact_monitor_start_gate')
state = {'ready': False, 'sim_s': 0.0}
node.create_subscription(Bool, '/go1_ready', lambda message: state.update(ready=message.data),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(Clock, '/clock', lambda message: state.update(
    sim_s=message.clock.sec + message.clock.nanosec * 1e-9), qos_profile_sensor_data)
deadline = time.monotonic() + 600
while not (state['ready'] and state['sim_s'] > 3.0):
    rclpy.spin_once(node, timeout_sec=0.1)
    if time.monotonic() > deadline:
        raise RuntimeError(f'Simulator contact gate timeout: {state}')
print(f'Contact monitor start gate passed: {state}', flush=True)
node.destroy_node()
rclpy.shutdown()
