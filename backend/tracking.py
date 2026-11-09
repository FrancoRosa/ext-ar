"""Orientation from the IMU, expressed as the pose of a Three.js camera.

Frames:
  I  IMU (BNO086 axes as reported by depthai)
  W  IMU world of the game rotation vector: +Z up (against gravity), yaw arbitrary
  C  OpenCV color camera: x right, y down, z forward
  G  Three.js camera: x right, y up, z backward (looks down -Z)
  T  Three.js world: +Y up
"""
import numpy as np

# How the game rotation vector maps onto the IMU axes, found with tools/imu_convention.py:
# vector part reordered by RV_ORDER, multiplied by RV_SIGN; RV_TRANSPOSE means the quaternion
# is world->IMU instead of IMU->world.
# On this OAK-D (BNO086) the quaternion's x/y axes are rotated 180° about z relative to the
# accelerometer/gyro axes, so x and y of the vector part are negated. It is IMU->world (not
# inverted). Verified with the guided run of tools/imu_convention.py: gravity error 2.3°,
# gyro error 2.8°/s; pan/tilt/roll move only yaw/pitch/roll, in the right direction.
RV_ORDER = (0, 1, 2)
RV_SIGN = (-1, -1, 1)
RV_TRANSPOSE = False

M_TW = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)  # W -> T
F_CG = np.diag([1.0, -1.0, -1.0])                                 # G -> C


def quat_to_mat(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat(R: np.ndarray) -> list[float]:
    """Rotation matrix -> [x, y, z, w]."""
    tr = np.trace(R)
    if tr > 0:
        s = 2 * np.sqrt(tr + 1)
        w, x, y, z = s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4
    return [float(x), float(y), float(z), float(w)]


def imu_rotation(x, y, z, w) -> np.ndarray:
    """Game rotation vector quaternion -> R_WI (IMU axes to world)."""
    v = np.array([x, y, z])[list(RV_ORDER)] * RV_SIGN
    R = quat_to_mat(*v, w)
    return R.T if RV_TRANSPOSE else R


class PoseTracker:
    """Turns the IMU's game rotation vector into the color camera's orientation in the Three.js world."""

    def __init__(self, imu_to_camera: np.ndarray):
        """imu_to_camera: 4x4 from calib.getImuToCameraExtrinsics(CAM_A) (cm)."""
        self.R_IC = np.asarray(imu_to_camera, float)[:3, :3].T

    def camera_quat(self, rv) -> list[float]:
        """Game rotation vector (x, y, z, w) -> Three.js camera orientation in world T, [x, y, z, w]."""
        return mat_to_quat(M_TW @ imu_rotation(*rv) @ self.R_IC @ F_CG)
