"""Analytic box/plane ray oracle, independent of MuJoCo's ray-casting engine."""
import math

import numpy as np

from .frames import rotate


def rotation_matrix(quaternion):
    return np.column_stack([rotate(quaternion, axis) for axis in np.eye(3)])


def box_distances(origin, directions, box):
    rotation = rotation_matrix(box["orientation_xyzw"])
    origin = (np.asarray(origin) - box["position_m"]) @ rotation
    directions = directions @ rotation
    half = np.asarray(box["size_m"]) / 2
    parallel = np.abs(directions) < 1e-12
    first, second = np.full_like(directions, -np.inf), np.full_like(directions, np.inf)
    np.divide(-half-origin, directions, out=first, where=~parallel)
    np.divide(half-origin, directions, out=second, where=~parallel)
    near = np.minimum(first, second).max(axis=1)
    far = np.maximum(first, second).min(axis=1)
    miss = (parallel & (np.abs(origin) > half)).any(axis=1) | (far < np.maximum(near, 0))
    return np.where(miss, np.inf, np.where(near >= 0, near, far))


def predict_ranges(sensor_pose, boxes, angles, range_min, range_max):
    angles = np.asarray(angles)
    directions = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
    directions = directions @ rotation_matrix(sensor_pose["orientation_xyzw"]).T
    origin = np.asarray(sensor_pose["position_m"])
    result = np.full(len(angles), np.inf)
    # The scene has an infinite z=0 floor, including when the scanner tilts.
    np.divide(-origin[2], directions[:, 2], out=result, where=directions[:, 2] < -1e-12)
    result[result < 0] = np.inf
    for box in boxes:
        result = np.minimum(result, box_distances(origin, directions, box))
    result[result > range_max] = math.inf
    result[result < range_min] = -math.inf
    return result
