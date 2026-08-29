import math

import numpy as np


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


def rotation_matrix_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return a 3x3 rotation matrix for roll, pitch, and yaw.

    The convention used is ZYX: yaw about the world z-axis, then pitch about the
    rotated y-axis, then roll about the rotated x-axis. This matches common aerospace
    body-to-world transforms used in flight control.
    """
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def rotate_local_to_world(vector: np.ndarray, roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotate a local body vector into world coordinates."""
    return rotation_matrix_from_rpy(roll, pitch, yaw) @ np.asarray(vector, dtype=float)

# Physics utilities follow aerospace conventions for coordinate transforms