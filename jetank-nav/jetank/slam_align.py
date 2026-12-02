"""Turns ORB-SLAM3 poses into map-frame poses.

Monocular SLAM has an arbitrary origin, orientation and scale. Measured points on
the floor fix all three: the trajectory's best-fit plane gives the floor, and the
measured points give the 2D rotation, scale and translation on it.

SlamToMap needs only the standard library, so the relay runs on the Jetson.
fit_transform needs numpy and runs on the PC.
"""
import json
import math

from .geometry import Pose


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def forward_from_quaternion(qx, qy, qz, qw):
    """The camera's optical axis (+z) of a camera-to-world rotation."""
    return (2.0 * (qx * qz + qw * qy), 2.0 * (qy * qz - qw * qx),
            1.0 - 2.0 * (qx * qx + qy * qy))


class SlamToMap(object):
    def __init__(self, data):
        self.data = data
        self._u, self._v = data["axis_u"], data["axis_v"]
        self._centre = data["centre"]
        self._scale = data["scale"]
        self._cos, self._sin = math.cos(data["rotation_rad"]), math.sin(data["rotation_rad"])
        self._tx, self._ty = data["translation"]
        self._camera_offset = data.get("camera_forward_offset_m", 0.0)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as handle:
            return cls(json.load(handle))

    def save(self, path):
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(self.data, handle, indent=2)

    def _rotate(self, a, b):
        return self._cos * a - self._sin * b, self._sin * a + self._cos * b

    def apply(self, position, forward):
        """Return the robot's Pose from the camera's SLAM position and optical axis."""
        offset = [position[i] - self._centre[i] for i in range(3)]
        a, b = self._rotate(_dot(offset, self._u), _dot(offset, self._v))
        x, y = self._scale * a + self._tx, self._scale * b + self._ty
        fa, fb = self._rotate(_dot(forward, self._u), _dot(forward, self._v))
        yaw = math.atan2(fb, fa)
        # The pose is the robot's turning centre, not the camera mounted ahead of it.
        return Pose(x - self._camera_offset * math.cos(yaw),
                    y - self._camera_offset * math.sin(yaw), yaw)


def load_tum_trajectory(path):
    """Read 't x y z qx qy qz qw' lines, as ORB-SLAM3 saves them."""
    samples = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            parts = line.split()
            if len(parts) != 8 or line.startswith("#"):
                continue
            values = [float(part) for part in parts]
            samples.append((values[0], values[1:4], forward_from_quaternion(*values[4:8])))
    samples.sort(key=lambda sample: sample[0])
    return samples


def nearest_sample(samples, t, max_gap_s=0.5):
    best = min(samples, key=lambda sample: abs(sample[0] - t))
    return best if abs(best[0] - t) <= max_gap_s else None


def fit_transform(trajectory_positions, slam_points, map_points, camera_forward_offset_m=0.0):
    """Fit SLAM -> map. Return (SlamToMap, rms error in metres at the given points)."""
    import numpy as np

    if len(slam_points) < 3:
        raise ValueError("need at least 3 measured points, got {}".format(len(slam_points)))
    trajectory = np.asarray(trajectory_positions, dtype=float)
    centre = trajectory.mean(axis=0)
    _, _, axes = np.linalg.svd(trajectory - centre, full_matrices=False)
    u, v = axes[0], axes[1]
    slam = np.asarray(slam_points, dtype=float) - centre
    target = np.asarray(map_points, dtype=float)
    target_mean = target.mean(axis=0)
    spread = np.linalg.svd(target - target_mean, compute_uv=False)
    if spread[1] < 0.05 * spread[0]:
        raise ValueError("the measured points are almost in a line; spread them out")
    best = None
    # The sign of the plane normal is unknown, so try both handednesses.
    for sign in (1.0, -1.0):
        axis_v = sign * v
        source = np.stack([slam.dot(u), slam.dot(axis_v)], axis=1)
        source_mean = source.mean(axis=0)
        a, b = source - source_mean, target - target_mean
        cross = float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]))
        direct = float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
        angle = math.atan2(cross, direct)
        scale = math.hypot(cross, direct) / float(np.sum(a * a))
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        rotation = np.array([[cos_a, -sin_a], [sin_a, cos_a]])
        translation = target_mean - scale * rotation.dot(source_mean)
        residual = target - (scale * source.dot(rotation.T) + translation)
        rms = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
        if best is None or rms < best[0]:
            best = (rms, axis_v, angle, scale, translation)
    rms, axis_v, angle, scale, translation = best
    transform = SlamToMap({
        "axis_u": u.tolist(), "axis_v": axis_v.tolist(), "centre": centre.tolist(),
        "scale": scale, "rotation_rad": angle, "translation": translation.tolist(),
        "camera_forward_offset_m": camera_forward_offset_m, "rms_error_m": rms})
    return transform, rms
