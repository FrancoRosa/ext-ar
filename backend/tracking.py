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
# BasaltVIO (depthai 3.11, src/basalt/BasaltVIO.cpp) outputs the pose of the LEFT stereo camera
# in FLU body axes (x forward, y left, z up), in a z-up world. A_FC maps OpenCV camera axes
# (x right, y down, z forward) to FLU: v_F = A_FC v_C.
A_FC = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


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


def slerp(q0, q1, u: float) -> np.ndarray:
    """Spherical interpolation between [x, y, z, w] quaternions."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = np.dot(q0, q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + u * (q1 - q0)
    else:
        th = np.arccos(d)
        q = (np.sin((1 - u) * th) * q0 + np.sin(u * th) * q1) / np.sin(th)
    return q / np.linalg.norm(q)


class PoseTracker:
    """Turns IMU orientation or VIO poses into the color camera's pose in the Three.js world."""

    def __init__(self, imu_to_camera: np.ndarray, color_to_left: np.ndarray | None = None):
        """imu_to_camera: 4x4 from calib.getImuToCameraExtrinsics(CAM_A) (cm).
        color_to_left: 4x4 from calib.getCameraExtrinsics(CAM_A, CAM_B), maps color camera points
        into the left camera (cm). Needed for VIO poses."""
        self.R_IC = np.asarray(imu_to_camera, float)[:3, :3].T
        if color_to_left is not None:
            T = np.asarray(color_to_left, float)
            self.R_LC, self.t_LC = T[:3, :3], T[:3, 3] / 100  # color camera in the left camera frame

    def camera_quat(self, rv) -> list[float]:
        """Game rotation vector (x, y, z, w) -> Three.js camera orientation in world T, [x, y, z, w]."""
        return mat_to_quat(M_TW @ imu_rotation(*rv) @ self.R_IC @ F_CG)

    def camera_pose_vio(self, p_WL, q_WL) -> tuple[list[float], list[float]]:
        """BasaltVIO pose (left camera, FLU axes, z-up world) -> Three.js color camera (position, quaternion)."""
        R_WL = quat_to_mat(*q_WL) @ A_FC  # left camera, OpenCV axes
        p = M_TW @ (np.asarray(p_WL) + R_WL @ self.t_LC)
        return [float(v) for v in p], mat_to_quat(M_TW @ R_WL @ self.R_LC @ F_CG)
