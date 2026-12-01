"""Send sensor-selected exploration goals to the actual Nav2 navigation stack."""

import math
from threading import Lock
from time import monotonic, sleep

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


MISSION_TIME_LIMIT_S = 900.0


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class NavigationSupervisor(Node):
    def __init__(self):
        super().__init__('go1_navigation_supervisor')
        self.group = ReentrantCallbackGroup()
        self.map = None
        self.lock = Lock()
        self.busy = False
        self.navigation_ready = False
        self.server = None
        self.visited = []
        self.failed = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, '/nav2/navigate_to_pose', callback_group=self.group)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=self.group)
        self.create_subscription(Bool, '/go1/navigation_ready', self.on_navigation_ready,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=self.group)
        self.get_logger().info('Waiting for settled walking posture before accepting navigation goals')

    def on_navigation_ready(self, message):
        with self.lock:
            self.navigation_ready = bool(message.data)
            if not self.navigation_ready or self.server is not None:
                return
            self.server = ActionServer(self, NavigateToPose, '/navigate_to_pose',
                                       execute_callback=self.execute, goal_callback=self.on_goal,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT,
                                       callback_group=self.group)
        self.get_logger().info('Walking posture ready; public navigation action server started')

    def on_map(self, message):
        self.map = message

    def on_goal(self, goal):
        p, q = goal.pose.pose.position, goal.pose.pose.orientation
        valid = np.isfinite([p.x, p.y, p.z, q.x, q.y, q.z, q.w]).all()
        valid &= goal.pose.header.frame_id in ('map', '/map')
        valid &= q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w > 1e-6
        with self.lock:
            if self.busy or not valid or not self.navigation_ready:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def robot_pose(self):
        try:
            transform = self.buffer.lookup_transform('map', 'trunk', rclpy.time.Time())
        except TransformException:
            return None
        p, q = transform.transform.translation, transform.transform.rotation
        return np.array([p.x, p.y]), yaw(q)

    def select_target(self, goal, robot):
        message = self.map
        if message is None:
            return None
        now = self.get_clock().now().nanoseconds / 1e9
        self.failed = [(point, expires) for point, expires in self.failed if expires > now]
        grid = np.asarray(message.data, dtype=np.int8).reshape(message.info.height, message.info.width)
        observed = np.argwhere(grid >= 0)
        if not len(observed):
            return None
        low = np.maximum(observed.min(axis=0) - 2, 0)
        high = np.minimum(observed.max(axis=0) + 3, grid.shape)
        crop = grid[low[0]:high[0], low[1]:high[1]]
        resolution = message.info.resolution
        origin = np.array([message.info.origin.position.x, message.info.origin.position.y])
        clearance = ndimage.distance_transform_edt(crop < 50) * resolution
        # Connectivity uses the padded half-width (0.27 m) plus 3 cm.
        # Nav2 still checks the complete rectangular footprint along the path.
        free = (crop == 0) & (clearance >= 0.30)
        cell = np.floor((robot - origin) / resolution).astype(int)[::-1] - low
        if not (0 <= cell[0] < len(crop) and 0 <= cell[1] < crop.shape[1]):
            return None
        component, _ = ndimage.label(free, structure=np.ones((3, 3)))
        if not free[tuple(cell)]:
            possibilities = np.argwhere(free)
            if not len(possibilities):
                return None
            nearest = np.argmin(np.linalg.norm(possibilities - cell, axis=1))
            if np.linalg.norm(possibilities[nearest] - cell) * resolution > 0.4:
                return None
            cell = possibilities[nearest]
        reachable = component == component[tuple(cell)]
        final_cell = np.floor((goal - origin) / resolution).astype(int)[::-1] - low
        if (0 <= final_cell[0] < len(crop) and 0 <= final_cell[1] < crop.shape[1]
                and reachable[tuple(final_cell)]
                and not any(np.linalg.norm(goal - point) < 0.5 for point, _ in self.failed)):
            return goal.copy(), True

        frontier = reachable & ndimage.binary_dilation(crop < 0, iterations=2)
        candidates = np.argwhere(frontier)[::3]
        if not len(candidates):
            return None
        positions = (candidates[:, ::-1] + low[::-1] + 0.5) * resolution + origin
        distance = np.linalg.norm(positions - robot, axis=1)
        available = np.ones(len(distance), dtype=bool)
        for point, _ in self.failed:
            available &= np.linalg.norm(positions - point, axis=1) > 0.7
        valid = available & (distance > 0.65)
        if not np.any(valid):
            # A blind corner may expose only a short patch of safe free space.
            valid = available & (distance > 0.30)
        positions, distance = positions[valid], distance[valid]
        if not len(positions):
            return None
        scores = np.linalg.norm(positions - goal, axis=1) + 0.6 * distance
        for point in self.visited[-16:]:
            scores += 5.0 * np.exp(-np.sum((positions - point) ** 2, axis=1) / 0.5)
        chosen = int(np.argmin(scores))
        return positions[chosen], False

    def wait_future(self, future, handle, deadline):
        while rclpy.ok() and not handle.is_cancel_requested and self.sim_time() < deadline:
            if future.done():
                return True
            sleep(0.04)
        return False

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def mark_failed(self, point):
        self.failed.append((point, self.get_clock().now().nanoseconds / 1e9 + 45.0))

    @staticmethod
    def cancel_late_goal(future):
        if future.cancelled() or future.exception() is not None:
            return
        child = future.result()
        if child is not None and child.accepted:
            child.cancel_goal_async()

    @staticmethod
    def cancel_child(child, finished):
        child.cancel_goal_async()
        # Parent cancellation must not short-circuit Nav2's own stop/result.
        # Use wall time so cancellation also terminates if the simulator pauses.
        deadline = monotonic() + 5.0
        while rclpy.ok() and not finished.done() and monotonic() < deadline:
            sleep(0.04)
        return finished.done()

    def execute(self, handle):
        result = NavigateToPose.Result()
        self.visited, self.failed = [], []
        requested = handle.request.pose
        goal = np.array([requested.pose.position.x, requested.pose.position.y])
        deadline = self.sim_time() + MISSION_TIME_LIMIT_S
        child = finished = None
        try:
            while rclpy.ok() and self.sim_time() < deadline:
                if handle.is_cancel_requested:
                    handle.canceled()
                    return result
                robot = self.robot_pose()
                if robot is None or not self.client.server_is_ready():
                    sleep(0.1)
                    continue
                selected = self.select_target(goal, robot[0])
                if selected is None:
                    sleep(0.2)
                    continue
                target, final = selected
                request = NavigateToPose.Goal()
                request.pose.header.frame_id = 'map'
                request.pose.header.stamp = self.get_clock().now().to_msg()
                request.pose.pose.position.x = float(target[0])
                request.pose.pose.position.y = float(target[1])
                heading = yaw(requested.pose.orientation) if final else math.atan2(target[1] - robot[0][1], target[0] - robot[0][0])
                request.pose.pose.orientation.z = math.sin(heading / 2)
                request.pose.pose.orientation.w = math.cos(heading / 2)
                self.get_logger().info(f'Nav2 {"final" if final else "frontier"} target ({target[0]:.2f}, {target[1]:.2f})')

                def feedback(message):
                    handle.publish_feedback(message.feedback)

                now = self.sim_time()
                if now >= deadline:
                    break
                pending = self.client.send_goal_async(request, feedback_callback=feedback)
                if not self.wait_future(pending, handle, min(deadline, now + 30.0)):
                    pending.add_done_callback(self.cancel_late_goal)
                    continue
                child = pending.result()
                if not child.accepted:
                    # Discovery can finish before Nav2 lifecycle activation.
                    sleep(0.5)
                    continue
                finished = child.get_result_async()
                distance = np.linalg.norm(target - robot[0])
                target_deadline = min(deadline, self.sim_time() + max(35., distance / 0.07 + 20.))
                completed = self.wait_future(finished, handle, target_deadline)
                if not completed:
                    stopped = self.cancel_child(child, finished)
                    if handle.is_cancel_requested:
                        handle.canceled()
                        return result
                    if not stopped:
                        self.get_logger().error('Nav2 did not finish cancellation; stopping this navigation request')
                        handle.abort()
                        return result
                    self.mark_failed(target)
                    continue
                if finished.result().status == GoalStatus.STATUS_SUCCEEDED:
                    if final:
                        handle.succeed()
                        return result
                    self.visited.append(target)
                else:
                    self.mark_failed(target)
                if len(self.failed) > 12:
                    self.failed = self.failed[-8:]
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return result
        finally:
            if child is not None and child.accepted and finished is not None and not finished.done():
                child.cancel_goal_async()
            with self.lock:
                self.busy = False


def main():
    rclpy.init()
    node = NavigationSupervisor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
