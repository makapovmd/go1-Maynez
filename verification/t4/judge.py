"""Independent local T4 evaluator using simulator truth solely for measurement."""

import argparse
import json
import math
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


def stamp(message):
    return message.sec + message.nanosec * 1e-9


def quaternion(q):
    value = np.array([q.x, q.y, q.z, q.w])
    return value / np.linalg.norm(value)


def yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    return [stamp(message.header.stamp), p.x, p.y, p.z, *quaternion(q)]


def interpolate(samples, time):
    index = int(np.searchsorted(samples[:, 0], time))
    if index == 0:
        return samples[0, 1:]
    if index >= len(samples):
        return samples[-1, 1:]
    before, after = samples[index - 1], samples[index]
    after = after.copy()
    if np.dot(before[4:], after[4:]) < 0:
        after[4:] *= -1
    fraction = (time - before[0]) / max(1e-12, after[0] - before[0])
    value = before[1:] + fraction * (after[1:] - before[1:])
    value[3:] /= np.linalg.norm(value[3:])
    return value


def rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def metrics(truth, odometry, transforms, drift_start, motion_end, end_time, invalid):
    truth = np.array(truth)
    odometry = np.array(odometry)
    selected = odometry[(odometry[:, 0] >= truth[0, 0]) & (odometry[:, 0] <= end_time)]
    duration = end_time - truth[0, 0]
    first = interpolate(odometry, truth[0, 0])
    alignment = rotation(truth[0, 4:]) @ rotation(first[3:]).T
    errors, segments = [], []
    previous_index, accumulated = 0, 0.0
    for i in range(1, len(truth)):
        if truth[i, 0] > motion_end:
            break
        accumulated += np.linalg.norm(truth[i, 1:4] - truth[i - 1, 1:4])
        if accumulated < 1.0:
            continue
        before, after = truth[previous_index], truth[i]
        if before[0] >= odometry[0, 0] and after[0] <= odometry[-1, 0]:
            estimated_before = interpolate(odometry, before[0])
            estimated_after = interpolate(odometry, after[0])
            difference = alignment @ (estimated_after[:3] - estimated_before[:3]) - (after[1:4] - before[1:4])
            error = float(np.linalg.norm(difference) / accumulated)
            errors.append(error)
            segments.append({'from_s': float(before[0]), 'to_s': float(after[0]),
                             'path_m': float(accumulated), 'relative_error': error})
        previous_index, accumulated = i, 0.0
    before = interpolate(selected, drift_start)
    after = interpolate(selected, drift_start + 10.0)
    drift_position = float(np.linalg.norm(after[:3] - before[:3]))
    drift_angle = float(2 * math.acos(np.clip(abs(np.dot(before[3:], after[3:])), 0, 1)) * 180 / math.pi)
    truth_before = interpolate(truth, drift_start)
    truth_after = interpolate(truth, drift_start + 10.0)
    by_stamp = {round(row[0], 9): row for row in selected}
    matched, mismatched = 0, 0
    filtered_tf = []
    for row in transforms:
        if truth[0, 0] <= row[0] <= end_time:
            filtered_tf.append(row)
        matching = by_stamp.get(round(row[0], 9))
        if matching is not None:
            matched += 1
            if not np.allclose(row[1:], matching[1:], atol=1e-6, rtol=0):
                mismatched += 1
    odom_rate = max(0, len(selected) - 1) / duration
    tf_rate = max(0, len(filtered_tf) - 1) / duration
    mean_rpe = float(np.mean(errors)) if errors else None
    scores = {'publication': 3 if odom_rate >= 20 and tf_rate >= 20 and matched > 0 and mismatched == 0 and invalid == 0 else 0,
              'rpe_50': 5 if mean_rpe is not None and mean_rpe <= .5 else 0,
              'rpe_20': 6 if mean_rpe is not None and mean_rpe <= .2 else 0,
              'drift': 6 if drift_position <= .1 and drift_angle <= 5 else 0}
    return {'odom_rate_hz': odom_rate, 'tf_rate_hz': tf_rate, 'paired_odom_tf': matched,
            'pose_mismatches': mismatched, 'invalid_messages': invalid, 'mean_rpe': mean_rpe,
            'segments': segments, 'drift_position_m': drift_position, 'drift_angle_deg': drift_angle,
            'rpe_path_definition': '3D ground-truth accumulated arc length, approximately 1 meter per segment',
            'rpe_alignment': 'single initial 3D rotation, vector displacement error per actual path segment',
            'truth_drift_position_m': float(np.linalg.norm(truth_after[:3] - truth_before[:3])),
            'drift_seconds': 10, 'local_score': sum(scores.values()), 'score_components': scores}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--report', type=Path, default=Path('/eval/results/square.json'))
    parser.add_argument('--side', type=float, default=1.0)
    parser.add_argument('--sides', type=int, default=4)
    parser.add_argument('--speed', type=float, default=.2)
    parser.add_argument('--turn-speed', type=float, default=.3)
    parser.add_argument('--turn-angle', type=float, default=math.pi / 2)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('independent_t4_judge')
    command = node.create_publisher(Twist, '/cmd_vel', 10)
    truth, odometry, transforms = [], [], []
    state = {'ready': False, 'time': 0.0, 'invalid': 0}

    def on_odom(message):
        values = pose(message)
        norm = np.linalg.norm([message.pose.pose.orientation.x, message.pose.pose.orientation.y,
                               message.pose.pose.orientation.z, message.pose.pose.orientation.w])
        if message.header.frame_id != 'odom' or message.child_frame_id != 'trunk' or not np.isfinite(values).all() or abs(norm - 1) > 1e-3:
            state['invalid'] += 1
        odometry.append(values)

    def on_tf(message):
        for t in message.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'trunk':
                p, q = t.transform.translation, t.transform.rotation
                transforms.append([stamp(t.header.stamp), p.x, p.y, p.z, *quaternion(q)])

    node.create_subscription(Odometry, '/odom/ground_truth', lambda m: truth.append(pose(m)), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', on_tf, qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', lambda m: state.update(time=stamp(m.clock)), qos_profile_sensor_data)
    node.create_subscription(Bool, '/go1_ready', lambda m: state.update(ready=m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    last_progress, last_time, next_report = monotonic(), -1, 0.0

    def spin(linear=0.0, angular=0.0):
        nonlocal last_progress, last_time, next_report
        msg = Twist()
        msg.linear.x, msg.angular.z = float(linear), float(angular)
        command.publish(msg)
        rclpy.spin_once(node, timeout_sec=.02)
        if state['time'] > last_time:
            last_time, last_progress = state['time'], monotonic()
            if state['time'] >= next_report:
                print(json.dumps({'sim_time_s': state['time'], 'truth_samples': len(truth),
                                  'odom_samples': len(odometry), 'tf_samples': len(transforms),
                                  'ready': state['ready']}), flush=True)
                next_report = state['time'] + 5.0
        elif monotonic() - last_progress > 60:
            raise RuntimeError('Simulator clock has stopped for 60 wall seconds')

    def wait(seconds):
        target = state['time'] + seconds
        while state['time'] < target:
            spin()

    deadline = monotonic() + 180
    while not (state['ready'] and truth and odometry and state['time'] > 0 and command.get_subscription_count()):
        spin()
        if monotonic() > deadline:
            raise RuntimeError(f'Graph readiness timeout: truth={len(truth)} odom={len(odometry)} clock={state["time"]}')
    wait(3.0)
    truth.clear()
    while not truth:
        spin()
    phases = []
    for side in range(args.sides):
        origin = np.array(truth[-1][1:3])
        heading = yaw(truth[-1][4:])
        direction = np.array([math.cos(heading), math.sin(heading)])
        start = state['time']
        while np.dot(np.array(truth[-1][1:3]) - origin, direction) < args.side:
            current_yaw = yaw(truth[-1][4:])
            correction = float(np.clip(1.5 * wrap(heading - current_yaw), -.15, .15))
            spin(args.speed, correction)
            if state['time'] - start > max(20.0, 4 * args.side / args.speed):
                raise RuntimeError('Robot failed to finish a straight segment')
        phases.append({'phase': 'straight', 'side': side + 1, 'start_s': start, 'end_s': state['time']})
        print(json.dumps(phases[-1]), flush=True)
        heading = yaw(truth[-1][4:])
        turned, previous = 0., heading
        start = state['time']
        while turned < args.turn_angle:
            spin(0., args.turn_speed)
            current = yaw(truth[-1][4:])
            turned += wrap(current - previous)
            previous = current
            if state['time'] - start > max(20., 4 * args.turn_angle / args.turn_speed):
                raise RuntimeError('Robot failed to finish a turn')
        phases.append({'phase': 'turn', 'side': side + 1, 'start_s': start, 'end_s': state['time']})
        print(json.dumps(phases[-1]), flush=True)
    motion_end = state['time']
    wait(3.)
    drift_start = state['time']
    wait(10.1)
    result = metrics(truth, odometry, transforms, drift_start, motion_end, state['time'], state['invalid'])
    result.update(scenario='Gazebo Classic highlevel, lockstep, independent participant container',
                  side_m=args.side, sides=args.sides, phases=phases,
                  note='Local measurement, official grading remains with organizers')
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, indent=2) + '\n')
    args.report.with_suffix('.samples.json').write_text(json.dumps({'truth': truth, 'odom': odometry, 'tf': transforms}))
    print(json.dumps(result, indent=2), flush=True)
    spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
