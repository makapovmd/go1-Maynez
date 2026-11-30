"""Read-only diagnostic capture; runs in the independent judge container."""

import argparse
import json

import rclpy
from geometry_msgs.msg import Pose, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('t5_read_only_telemetry')
state = {'sim_s': 0.0, 'last_truth_s': -1.0}
output = open(args.output, 'w', buffering=1)


def emit(kind, **fields):
    output.write(json.dumps({'type': kind, 'sim_s': state['sim_s'], **fields}) + '\n')


def on_velocity(message):
    emit('cmd_vel', vx=message.linear.x, vy=message.linear.y, wz=message.angular.z)


def on_posture(message):
    emit('body_pose', x=message.position.x, y=message.position.y, z=message.position.z,
         q=[message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w])


def on_truth(message):
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    if stamp - state['last_truth_s'] < .099:
        return
    state['last_truth_s'] = stamp
    p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
    emit('truth', stamp=stamp, x=p.x, y=p.y, z=p.z, q=[q.x, q.y, q.z, q.w],
         vx=v.linear.x, vy=v.linear.y, wz=v.angular.z)


node.create_subscription(Clock, '/clock', lambda message: state.update(
    sim_s=message.clock.sec + message.clock.nanosec * 1e-9), qos_profile_sensor_data)
node.create_subscription(Twist, '/cmd_vel', on_velocity, qos_profile_sensor_data)
node.create_subscription(Pose, '/body_pose', on_posture, qos_profile_sensor_data)
node.create_subscription(Odometry, '/odom/ground_truth', on_truth, qos_profile_sensor_data)
try:
    rclpy.spin(node)
finally:
    output.close()
    node.destroy_node()
    rclpy.try_shutdown()
