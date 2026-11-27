"""IMU-levelled scan-to-submap odometry using public robot sensors."""

from collections import deque

import numpy as np
from scipy.spatial import cKDTree


LIDAR_OFFSET = np.array([0.22, 0.0, 0.11])


def rotation(quaternion):
    """Rotation from body to the IMU orientation reference, quaternion xyzw."""
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw(quaternion):
    x, y, z, w = quaternion
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def remove_initial_yaw(quaternion, initial_yaw):
    x, y, z, w = quaternion
    sine, cosine = np.sin(-initial_yaw / 2), np.cos(-initial_yaw / 2)
    return np.array([cosine * x - sine * y, cosine * y + sine * x,
                     cosine * z + sine * w, cosine * w - sine * z])


class Attitudes:
    """Interpolate sensor-stamped attitudes for each lidar acquisition."""

    def __init__(self):
        self.samples = deque(maxlen=800)
        self.initial_yaw = None

    def add(self, time, quaternion):
        quaternion = np.asarray(quaternion, dtype=float)
        norm = np.linalg.norm(quaternion)
        if quaternion.shape != (4,) or not np.isfinite(quaternion).all() or norm < 1e-6:
            return False
        quaternion /= norm
        if self.samples and time <= self.samples[-1][0]:
            return False
        if self.initial_yaw is None:
            self.initial_yaw = yaw(quaternion)
        self.samples.append((time, remove_initial_yaw(quaternion, self.initial_yaw)))
        return True

    def at(self, time):
        if not self.samples:
            return None
        if time >= self.samples[-1][0]:
            return self.samples[-1][1].copy()
        for previous, following in zip(self.samples, list(self.samples)[1:]):
            if previous[0] <= time <= following[0]:
                amount = (time - previous[0]) / (following[0] - previous[0])
                first, second = previous[1], following[1]
                if first @ second < 0:
                    second = -second
                result = first * (1 - amount) + second * amount
                return result / np.linalg.norm(result)
        return self.samples[0][1].copy()


class ScanOdometry:
    """Estimate translation from wall geometry, orientation from measured IMU.

    Short local keyframes keep the reference fixed during stops. Robust normal
    residuals and the information matrix reject poorly constrained corrections.
    The estimator has no access to robot commands, maps or simulator poses.
    """

    prediction_horizon = 0.10

    def __init__(self):
        self.position = np.zeros(2)
        self.velocity = np.zeros(2)
        self.last_time = None
        self.keyframes = deque(maxlen=6)
        self.tree = None
        self.map_points = None
        self.map_normals = None
        self.last_keyframe_position = np.zeros(2)
        self.last_keyframe_yaw = 0.0
        self.history = deque(maxlen=6)
        self.accepted = 0
        self.rejected = 0
        self.quality = 0.0
        self.residual = 0.0

    def points(self, ranges, angle_min, angle_increment, range_min, range_max, quaternion):
        indices = np.arange(0, len(ranges), 2)
        radii = np.asarray(ranges, dtype=float)[indices]
        angles = angle_min + indices * angle_increment
        valid = np.isfinite(radii) & (radii > max(0.40, range_min)) & (radii < min(18.0, range_max - 0.02))
        radii = np.where(valid, radii, 0.0)
        points = np.column_stack((radii * np.cos(angles), radii * np.sin(angles), np.zeros(len(radii))))
        points = (points + LIDAR_OFFSET) @ rotation(quaternion).T
        # The planar lidar can intersect the floor while the quadruped pitches.
        valid &= points[:, 2] > -0.15
        points = points[:, :2]
        tangent = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)
        length = np.linalg.norm(tangent, axis=1)
        normals = np.column_stack((-tangent[:, 1], tangent[:, 0])) / np.maximum(length[:, None], 1e-6)
        neighboring = valid & np.roll(valid, -1) & np.roll(valid, 1)
        neighboring &= (length > 0.02) & (length < 0.7)
        left = points - np.roll(points, 1, axis=0)
        right = np.roll(points, -1, axis=0) - points
        straight = np.sum(left * right, axis=1) / np.maximum(np.linalg.norm(left, axis=1) * np.linalg.norm(right, axis=1), 1e-6)
        neighboring &= straight > 0.85
        return points[valid], points[neighboring], normals[neighboring]

    def add_keyframe(self, points, normals, orientation):
        self.keyframes.append((points + self.position, normals))
        cloud = np.concatenate([frame[0] for frame in self.keyframes])
        normals = np.concatenate([frame[1] for frame in self.keyframes])
        cells = np.floor(cloud / 0.045).astype(np.int64)
        _, indices = np.unique(cells, axis=0, return_index=True)
        self.map_points = cloud[indices]
        self.map_normals = normals[indices]
        self.tree = cKDTree(self.map_points)
        self.last_keyframe_position = self.position.copy()
        self.last_keyframe_yaw = orientation

    def update(self, time, ranges, angle_min, angle_increment, range_min, range_max, quaternion):
        if self.last_time is not None and time <= self.last_time:
            return False
        points, reference, normals = self.points(ranges, angle_min, angle_increment, range_min, range_max, quaternion)
        if len(points) < 40 or len(reference) < 25:
            self.rejected += 1
            self.velocity *= 0.5
            return False
        orientation = yaw(quaternion)
        if self.tree is None:
            self.add_keyframe(reference, normals, orientation)
            self.last_time = time
            self.history.append((time, self.position.copy()))
            return True

        dt = min(time - self.last_time, 0.15)
        estimate = self.position + self.velocity * dt
        information = np.eye(2)
        final_count = 0
        final_error = 1.0
        solution_valid = False
        for _ in range(8):
            moved = points + estimate
            distance, nearest = self.tree.query(moved, workers=1)
            normal = self.map_normals[nearest]
            residual = np.sum(normal * (moved - self.map_points[nearest]), axis=1)
            valid = (distance < 0.35) & (np.abs(residual) < 0.15)
            if np.count_nonzero(valid) < 35:
                solution_valid = False
                break
            normal, residual = normal[valid], residual[valid]
            weight = 1 / (1 + (residual / 0.025) ** 2)
            information = normal.T @ (weight[:, None] * normal)
            eigenvalues = np.linalg.eigvalsh(information)
            if eigenvalues[0] < 2.0 or eigenvalues[0] / eigenvalues[-1] < 0.008:
                solution_valid = False
                break
            correction = np.linalg.solve(information, -(normal.T @ (weight * residual)))
            if not np.isfinite(correction).all():
                solution_valid = False
                break
            estimate += correction
            solution_valid = True
            final_count = len(residual)
            final_error = float(np.sqrt(np.average(residual ** 2, weights=weight)))
            if np.linalg.norm(correction) < 0.0002:
                break

        max_step = max(0.08, 1.5 * (time - self.last_time))
        if not solution_valid or final_count < 35 or final_error > 0.065 or np.linalg.norm(estimate - self.position) > max_step:
            self.rejected += 1
            self.velocity *= 0.5
            return False
        self.position = estimate
        self.last_time = time
        self.accepted += 1
        self.quality = float(np.linalg.eigvalsh(information)[0] / max(np.trace(information), 1e-6))
        self.residual = final_error
        self.history.append((time, self.position.copy()))
        if len(self.history) >= 3:
            times = np.array([sample[0] for sample in self.history])
            positions = np.array([sample[1] for sample in self.history])
            times -= np.mean(times)
            velocity = np.sum(times[:, None] * positions, axis=0) / max(times @ times, 1e-6)
            self.velocity = velocity if np.linalg.norm(velocity) > 0.018 else np.zeros(2)
        heading_change = (orientation - self.last_keyframe_yaw + np.pi) % (2 * np.pi) - np.pi
        if np.linalg.norm(self.position - self.last_keyframe_position) > 0.25 or abs(heading_change) > 0.25:
            self.add_keyframe(reference, normals, orientation)
        return True

    def predict(self, time):
        if self.last_time is None:
            return self.position.copy()
        return self.position + self.velocity * np.clip(time - self.last_time, 0.0, self.prediction_horizon)

    def output_velocity(self, time):
        if self.last_time is None or not 0 <= time - self.last_time < self.prediction_horizon:
            return np.zeros(2)
        return self.velocity.copy()
