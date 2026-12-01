"""Local T3 evaluator. Ground truth is available here, outside the participant.

Execute in the T3 image with the public simulator and this script mounted.
Each episode starts fresh ROS simulator and participant processes.
"""

import argparse
from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic


@dataclass(frozen=True)
class Criteria:
    warmup_s: float = 1.5
    limit_s: float = 90.0
    target_m: float = 3.0
    min_height_m: float = 0.16
    max_tilt_deg: float = 50.0
    sustained_fall_s: float = 0.5


@dataclass(frozen=True)
class Pose:
    time_s: float
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


class Judge:
    def __init__(self, criteria, initial):
        self.criteria = criteria
        self.initial = initial
        self.previous = None
        self.baseline = None
        self.violations = {name: None for name in ('height', 'roll', 'pitch')}
        self.max_forward = 0.0
        self.min_height = initial.z
        self.max_roll = abs(initial.roll)
        self.max_pitch = abs(initial.pitch)

    def displacement(self, pose):
        if self.baseline is None:
            return 0.0, 0.0
        dx = pose.x - self.baseline.x
        dy = pose.y - self.baseline.y
        heading = self.initial.yaw
        return (dx * math.cos(heading) + dy * math.sin(heading),
                -dx * math.sin(heading) + dy * math.cos(heading))

    def report(self, pose, status, fall_reason=None):
        x, y = self.displacement(pose)
        return {
            'status': status,
            'success': status == 'success',
            'fall_reason': fall_reason,
            'forward_m': round(x, 5),
            'lateral_m': round(y, 5),
            'peak_forward_m': round(self.max_forward, 5),
            'scored_sim_s': round(max(0.0, pose.time_s - self.initial.time_s - self.criteria.warmup_s), 4),
            'minimum_trunk_height_m': round(self.min_height, 5),
            'peak_abs_roll_deg': round(math.degrees(self.max_roll), 3),
            'peak_abs_pitch_deg': round(math.degrees(self.max_pitch), 3),
        }

    def observe(self, pose):
        config = self.criteria
        previous, self.previous = self.previous, pose
        self.min_height = min(self.min_height, pose.z)
        self.max_roll = max(self.max_roll, abs(pose.roll))
        self.max_pitch = max(self.max_pitch, abs(pose.pitch))
        tilt_limit = math.radians(config.max_tilt_deg)
        checks = {'height': pose.z < config.min_height_m,
                  'roll': abs(pose.roll) > tilt_limit,
                  'pitch': abs(pose.pitch) > tilt_limit}
        for name, violated in checks.items():
            if not violated:
                self.violations[name] = None
            elif self.violations[name] is None:
                self.violations[name] = pose.time_s
            elif pose.time_s - self.violations[name] > config.sustained_fall_s + 1e-9:
                return self.report(pose, 'fall', name)

        start = self.initial.time_s + config.warmup_s
        if pose.time_s < start:
            return None
        if self.baseline is None:
            if previous is not None and previous.time_s < start < pose.time_s:
                fraction = (start - previous.time_s) / (pose.time_s - previous.time_s)
                self.baseline = Pose(start, previous.x + fraction * (pose.x - previous.x),
                                     previous.y + fraction * (pose.y - previous.y),
                                     pose.z, pose.roll, pose.pitch, pose.yaw)
            else:
                self.baseline = pose
        self.max_forward = max(self.max_forward, self.displacement(pose)[0])
        if self.max_forward >= config.target_m and pose.time_s - start <= config.limit_s:
            return self.report(pose, 'success')
        if pose.time_s - start >= config.limit_s:
            return self.report(pose, 'timeout')
        return None


def decode_pose(message):
    position = message.pose.pose.position
    quaternion = message.pose.pose.orientation
    stamp = message.header.stamp
    w, x, y, z = quaternion.w, quaternion.x, quaternion.y, quaternion.z
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm <= 1e-6:
        raise ValueError('Invalid simulator orientation')
    w, x, y, z = (value / norm for value in (w, x, y, z))
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return Pose(stamp.sec + stamp.nanosec / 1e9, position.x, position.y, position.z, roll, pitch, yaw)


def stop_children(children):
    for child in children:
        try:
            os.killpg(child.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    for child in children:
        try:
            child.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait()
        else:
            # A launcher may have exited before its policy or safety subprocess.
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def run_episode(options):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from unitree_go.msg import LowCmd, LowState

    node = rclpy.create_node('t3_local_judge')
    controls = node.create_publisher(Twist, '/cmd_vel', 10)
    children = []
    received = {'state': 0, 'raw_targets': 0, 'safe_targets': 0}
    poses = []

    def count(topic):
        def callback(_):
            received[topic] += 1
        return callback

    node.create_subscription(LowState, '/lowstate', count('state'), qos_profile_sensor_data)
    node.create_subscription(LowCmd, '/lowcmd_bare', count('raw_targets'), qos_profile_sensor_data)
    node.create_subscription(LowCmd, '/lowcmd', count('safe_targets'), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom/ground_truth', lambda msg: poses.append(decode_pose(msg)), qos_profile_sensor_data)

    def spin():
        for child in children:
            if child.poll() is not None:
                raise RuntimeError(f'Process exited with code {child.returncode}: {child.args}')
        rclpy.spin_once(node, timeout_sec=0.01)

    try:
        children.append(subprocess.Popen([sys.executable, options.simulator, '--ros-args', '-p', 'headless:=true',
                                          '-p', 'box:=false', '-p', f'model_dir:={options.model_dir}'],
                                         start_new_session=True))
        children.append(subprocess.Popen(options.participant, start_new_session=True))
        ready_deadline = monotonic() + 30.0
        while not (poses and poses[-1].time_s > 0.0 and received['state'] and received['safe_targets'] and controls.get_subscription_count()):
            if monotonic() > ready_deadline:
                raise TimeoutError(f'ROS graph not ready: {received}, cmd_vel subscribers={controls.get_subscription_count()}')
            spin()

        initial = poses[-1]
        raw_targets_before_start = received['raw_targets']
        judge = Judge(Criteria(limit_s=options.scored_time_limit), initial)
        command = Twist()
        command.linear.x = options.speed
        controls.publish(command)
        last_publish = initial.time_s
        last_progress = monotonic()
        last_pose_time = initial.time_s
        poses.clear()
        while True:
            if monotonic() - last_progress > 10.0:
                raise TimeoutError('Simulator odometry stopped progressing')
            spin()
            pending = poses.copy()
            poses.clear()
            for pose in pending:
                if pose.time_s <= last_pose_time:
                    continue
                last_pose_time = pose.time_s
                last_progress = monotonic()
                if pose.time_s >= last_publish + 0.02 - 1e-9:
                    controls.publish(command)
                    last_publish = pose.time_s
                result = judge.observe(pose)
                if result is not None:
                    result.update(received)
                    if received['raw_targets'] == raw_targets_before_start:
                        result.update(status='no_policy_commands', success=False)
                    return result
    finally:
        stop_children(children)
        node.destroy_node()


def save_report(path, report):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, required=True)
    parser.add_argument('--episodes', type=int, default=10)
    parser.add_argument('--scored-time-limit', type=float, default=90.0)
    parser.add_argument('--simulator', default='/sim/go1_ws/src/go1_simulation/scripts/go1_mujoco.py')
    parser.add_argument('--model-dir', default='/opt/go1/model')
    parser.add_argument('--report', type=Path, default=Path('/report/local_t3.json'))
    parser.add_argument('--participant', nargs='+', default=['/entrypoint.sh', 'T3'])
    options = parser.parse_args()
    if not 0.1 <= options.speed <= 0.6:
        parser.error('speed must be in [0.1, 0.6] m/s')
    if not 1 <= options.episodes <= 10 or not 0.0 < options.scored_time_limit <= 90.0:
        parser.error('episodes must be in [1, 10] and scored-time-limit in (0, 90]')

    import rclpy

    report = {'scenario': 'public MuJoCo lowlevel on flat floor',
              'speed_mps': options.speed, 'episode_count_requested': options.episodes,
              'criteria': asdict(Criteria(limit_s=options.scored_time_limit)), 'episodes': []}
    rclpy.init(args=[])
    try:
        for index in range(1, options.episodes + 1):
            try:
                result = run_episode(options)
            except (TimeoutError, RuntimeError, ValueError) as exc:
                result = {'status': 'infrastructure_error', 'success': False, 'detail': str(exc)}
            result['episode'] = index
            report['episodes'].append(result)
            report['success_count'] = sum(episode['success'] for episode in report['episodes'])
            save_report(options.report, report)
            print(json.dumps(result), flush=True)
            if result['status'] == 'infrastructure_error':
                break
    finally:
        rclpy.try_shutdown()
    print(f"Completed {len(report['episodes'])}/{options.episodes}, successful {report['success_count']}. Report: {options.report}")
    return 0 if len(report['episodes']) == options.episodes and report['episodes'][-1]['status'] != 'infrastructure_error' else 2


if __name__ == '__main__':
    raise SystemExit(main())
