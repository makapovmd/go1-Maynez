"""Independent Course evaluator. This file runs outside the participant."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import signal
from time import monotonic
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.action.graph import get_action_server_names_and_types_by_node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String


def time_value(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def heading(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angular_distance(first, second):
    return abs(math.atan2(math.sin(first - second), math.cos(first - second)))


def atomic_json(path, data):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goal-x', type=float, default=22.7)
    parser.add_argument('--goal-y', type=float, default=0.)
    parser.add_argument('--goal-yaw', type=float, default=0.)
    parser.add_argument('--limit-sim', type=float, default=600.)
    parser.add_argument('--report', type=Path, default=Path('/eval/results/course.json'))
    parser.add_argument('--world', type=Path, default=Path('/eval/course_world.xml'))
    parser.add_argument('--expected-body-height', type=float)
    parser.add_argument('--body-height-tolerance', type=float, default=.03)
    parser.add_argument('--navigation-ready-topic')
    args = parser.parse_args()
    contact_log = args.report.with_suffix('.contacts.jsonl')
    known = sorted(int(m.attrib['name'].split('_')[1]) for m in ET.parse(args.world).findall('.//world/model')
                   if m.attrib.get('name', '').startswith('aruco_'))
    rclpy.init()
    cv2.setNumThreads(1)
    node = rclpy.create_node('independent_t5_judge')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    state = {'time': 0., 'ready': False, 'pose': None, 'odom_seen': False, 'stop_requested': False,
             'navigation_ready': not args.navigation_ready_topic}
    signal.signal(signal.SIGINT, lambda *_: state.update(stop_requested=True))
    signal.signal(signal.SIGTERM, lambda *_: state.update(stop_requested=True))
    poses, reports, visible, odometry, feedback = [], [], [], [], []
    latest_images = {}
    image_count = {}
    image_dimensions = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(dictionary, parameters) if hasattr(cv2.aruco, 'ArucoDetector') else None
    prefixes = ['/camera', '/camera_chin', '/camera_left', '/camera_right', '/camera_rearDown']
    evidence_saved = set()

    def on_pose(message):
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        pose = [time_value(message.header.stamp), p.x, p.y, p.z, heading(q)]
        state['pose'] = pose
        poses.append(pose)

    def on_detection(message):
        try:
            data = json.loads(message.data)
            ids = data['ids']
            if not isinstance(ids, list) or any(type(i) is not int for i in ids):
                raise ValueError('ids must be an integer array')
            reports.append({'time_s': state['time'], 'ids': ids})
        except (ValueError, KeyError, TypeError) as error:
            reports.append({'time_s': state['time'], 'invalid': str(error), 'message': message.data})

    def on_odom(message):
        state['odom_seen'] = True
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        odometry.append([time_value(message.header.stamp), p.x, p.y, p.z, heading(q)])

    for prefix in prefixes:
        node.create_subscription(Image, prefix + '/image_raw',
                                 lambda message, p=prefix: latest_images.update({p: message}), qos)
    node.create_subscription(Odometry, '/odom/ground_truth', on_pose, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', lambda message: state.update(time=time_value(message.clock)), qos_profile_sensor_data)
    node.create_subscription(Bool, '/go1_ready', lambda message: state.update(ready=message.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if args.navigation_ready_topic:
        node.create_subscription(Bool, args.navigation_ready_topic,
                                 lambda message: state.update(navigation_ready=message.data),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, '/aruco/detections', on_detection, qos)
    wall_started = monotonic()
    wall_progress = monotonic()
    previous_clock = -1.
    next_progress = 0.

    def samples():
        return {'truth': poses, 'odom': odometry, 'reported_detections': reports,
                'independently_visible': visible, 'action_feedback': feedback}

    def checkpoint(progress_row):
        # Survives abrupt Docker/tool termination. It is explicitly partial and
        # cannot award goal, marker or collision scores.
        atomic_json(args.report.with_suffix('.samples.partial.json'), samples())
        atomic_json(args.report.with_suffix('.checkpoint.json'), {
            **progress_row, 'partial': True, 'score_eligible': False, 'local_score': None,
            'elapsed_wall_s': monotonic() - wall_started,
            'goal': {'x': args.goal_x, 'y': args.goal_y, 'yaw_rad': args.goal_yaw},
            'image_frames_checked': image_count, 'camera_images': image_dimensions,
        })

    def process_image():
        if not latest_images:
            return
        prefix = next(iter(latest_images))
        message = latest_images.pop(prefix)
        stamp = time_value(message.header.stamp)
        if state['time'] - stamp > .4:
            return
        image_count[prefix] = image_count.get(prefix, 0) + 1
        image_dimensions[prefix] = {'width': message.width, 'height': message.height,
                                    'encoding': message.encoding, 'frame_id': message.header.frame_id}
        data = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
        rgb = data[:, :message.width * 3].reshape(message.height, message.width, 3)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        if detector is None:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
        else:
            corners, ids, _ = detector.detectMarkers(gray)
        ids = [] if ids is None else sorted(int(i) for i in ids.reshape(-1))
        visible.append({'time_s': stamp, 'camera': prefix, 'ids': ids})
        for marker in ids:
            if marker in known and marker not in evidence_saved:
                cv2.imwrite(str(args.report.parent / f'{args.report.stem}-visible-{marker}-{prefix.strip("/")}.png'),
                            cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                evidence_saved.add(marker)

    def progress():
        unique = sorted({i for entry in reports for i in entry.get('ids', [])})
        pose = state['pose']
        error = None if pose is None else math.hypot(pose[1] - args.goal_x, pose[2] - args.goal_y)
        row = {'sim_s': state['time'], 'goal_error_m': error,
                          'reported_unique': unique, 'independently_seen': sorted(evidence_saved),
                          'pose': pose,
                          'readiness': {'robot': state['ready'], 'navigation': state['navigation_ready'],
                                        'odom': state['odom_seen'], 'action': client.server_is_ready(),
                                        'height': height_ready, 'physics': contact_ready,
                                        'five_camera_publishers': camera_publishers_ready,
                                        'received_camera_frames': sorted(image_dimensions)}}
        print(json.dumps(row), flush=True)
        checkpoint(row)

    def spin():
        nonlocal wall_progress, previous_clock, next_progress
        rclpy.spin_once(node, timeout_sec=.01)
        process_image()
        if state['time'] > previous_clock:
            previous_clock, wall_progress = state['time'], monotonic()
        if monotonic() - wall_progress > 120:
            raise RuntimeError('Simulation time stopped progressing')
        if state['time'] >= next_progress:
            progress()
            next_progress = state['time'] + 10.

    def send_initial():
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = node.get_clock().now().to_msg()
        message.pose.pose.orientation.w = 1.
        for index in [0, 7, 35]:
            message.pose.covariance[index] = .01
        initial.publish(message)

    args.report.parent.mkdir(parents=True, exist_ok=True)
    deadline = monotonic() + 600
    sent_initial = -1.
    contact_ready = False
    contact_ready_s = None
    height_ready = args.expected_body_height is None
    cameras_ready = False
    camera_publishers_ready = False
    while not (state['ready'] and state['pose'] and state['odom_seen'] and client.server_is_ready()
               and contact_ready and height_ready and camera_publishers_ready and state['navigation_ready']):
        spin()
        if state['stop_requested']:
            raise RuntimeError('Evaluation interrupted before goal dispatch')
        if contact_ready_s is None and contact_log.exists():
            with contact_log.open() as contact_file:
                for line in contact_file:
                    try:
                        event = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if event.get('type') == 'ready':
                        contact_ready_s = event['time_s']
                        break
        contact_ready = contact_ready_s is not None and state['time'] >= contact_ready_s + .01
        height_ready = args.expected_body_height is None or (
            state['pose'] is not None
            and abs(state['pose'][3] - args.expected_body_height) <= args.body_height_tolerance
            and abs(state['time'] - state['pose'][0]) <= .1)
        cameras_ready = all(prefix in image_dimensions for prefix in prefixes)
        camera_publishers_ready = all(node.count_publishers(prefix + '/image_raw') > 0 for prefix in prefixes)
        if state['ready'] and state['pose'] and state['time'] - sent_initial > 1:
            send_initial()
            sent_initial = state['time']
        if monotonic() > deadline:
            raise RuntimeError(f'Navigation readiness timeout: {state}, contact_ready={contact_ready}')
    action_servers = []
    for name, namespace in sorted(set(node.get_node_names_and_namespaces())):
        try:
            for action, types in get_action_server_names_and_types_by_node(node, name, namespace):
                if action in ['/navigate_to_pose', '/nav2/navigate_to_pose']:
                    action_servers.append({'node': namespace.rstrip('/') + '/' + name,
                                           'action': action, 'types': types})
        except RuntimeError:
            pass
    print(json.dumps({'action_servers': action_servers}), flush=True)
    if sum(server['action'] == '/navigate_to_pose' for server in action_servers) != 1:
        raise RuntimeError('Exactly one public NavigateToPose action server is required')
    send_initial()
    started_sim = state['time']
    print(json.dumps({'goal_dispatch_sim_s': started_sim,
                      'contact_first_physics_s': contact_ready_s,
                      'truth_stamp_s': state['pose'][0], 'body_height_m': state['pose'][3],
                      'navigation_ready': state['navigation_ready'],
                      'all_five_camera_publishers_ready': camera_publishers_ready,
                      'all_five_camera_frames_received_before_goal': cameras_ready}), flush=True)
    preflight = {'expected_body_height_m': args.expected_body_height,
                 'actual_body_height_m': state['pose'][3], 'body_height_tolerance_m': args.body_height_tolerance,
                 'navigation_ready_topic': args.navigation_ready_topic,
                 'navigation_ready': state['navigation_ready'],
                 'all_five_camera_publishers_ready': camera_publishers_ready,
                 'all_five_camera_frames_received_before_goal': cameras_ready,
                 'contact_first_physics_s': contact_ready_s, 'goal_dispatch_sim_s': started_sim}
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = args.goal_x, args.goal_y
    goal.pose.pose.orientation.z = math.sin(args.goal_yaw / 2)
    goal.pose.pose.orientation.w = math.cos(args.goal_yaw / 2)
    future = client.send_goal_async(goal, feedback_callback=lambda f: feedback.append({
        'time_s': state['time'], 'distance_remaining': f.feedback.distance_remaining}))
    while not future.done():
        spin()
        if state['stop_requested']:
            raise RuntimeError('Evaluation interrupted before goal acceptance')
    handle = future.result()
    if not handle.accepted:
        raise RuntimeError('NavigateToPose rejected the submitted goal')
    result_future = handle.get_result_async()
    reached = False
    finished = 'sim_timeout'
    while state['time'] - started_sim < args.limit_sim and not state['stop_requested']:
        spin()
        pose = state['pose']
        position_error = math.hypot(pose[1] - args.goal_x, pose[2] - args.goal_y)
        yaw_error = angular_distance(pose[4], args.goal_yaw)
        if position_error <= .5 and yaw_error <= math.radians(30):
            reached = True
            finished = 'physically_reached'
            break
        if result_future.done():
            finished = f'action_status_{result_future.result().status}'
            break
    if state['stop_requested']:
        finished = 'interrupted_diagnostic'

    finished_sim = state['time']
    pose = state['pose']
    valid_ids = set()
    unverified = set()
    visibility_times = {marker: [] for marker in known}
    for image in visible:
        for marker in image['ids']:
            if marker in visibility_times:
                visibility_times[marker].append(image['time_s'])
    visibility_times = {marker: np.array(sorted(times)) for marker, times in visibility_times.items()}
    for entry in reports:
        for marker in entry.get('ids', []):
            times = visibility_times.get(marker, np.array([]))
            index = np.searchsorted(times, entry['time_s'])
            nearest = times[max(0, index - 1):index + 1]
            matched = len(nearest) > 0 and np.min(np.abs(nearest - entry['time_s'])) <= .4
            (valid_ids if matched else unverified).add(marker)
    report = {
        'scenario': 'Gazebo Classic Course 1m, CHAMP, lockstep, five RGB-D cameras',
        'goal': {'x': args.goal_x, 'y': args.goal_y, 'yaw_rad': args.goal_yaw},
        'started_sim_s': started_sim, 'finished_sim_s': finished_sim,
        'contact_first_physics_s': contact_ready_s,
        'preflight': preflight,
        'elapsed_sim_s': finished_sim - started_sim, 'elapsed_wall_s': monotonic() - wall_started,
        'action_accepted': handle.accepted,
        'action_servers': action_servers,
        'action_status': result_future.result().status if result_future.done() else None,
        'completion': finished, 'physically_reached': reached,
        'position_error_m': math.hypot(pose[1] - args.goal_x, pose[2] - args.goal_y),
        'yaw_error_deg': math.degrees(angular_distance(pose[4], args.goal_yaw)),
        'known_marker_ids': known, 'verified_detected_ids': sorted(valid_ids),
        'unverified_reported_ids': sorted(unverified - valid_ids),
        'marker_fraction': len(valid_ids) / len(known),
        'visibility_check': 'Independent decoding of real RGB camera frames, maximum timestamp difference 0.4 simulation seconds',
        'image_frames_checked': image_count, 'final_truth_pose': pose,
        'camera_images': image_dimensions,
        'contact_result_pending': True,
        'note': 'Local evaluation. Official score is determined by organizers.'
    }
    atomic_json(args.report, report)
    atomic_json(args.report.with_suffix('.samples.json'), samples())
    print(json.dumps(report, indent=2), flush=True)
    if not result_future.done():
        handle.cancel_goal_async()
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=.01)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
