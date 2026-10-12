"""定向方框四角的相机位姿、坐标变换和滤波回环。"""

import math
from pathlib import Path
import random
import sys

import cv2
import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canmv"))

from marker_pose import (  # noqa: E402
    PoseFilter, build_T_marker_cube, build_transform,
    camera_cube_to_base, estimate_marker_pose, marker_points,
    marker_pose_to_cube_pose, matmul4, project_points,
    quaternion_to_rotation, rotation_matrix_to_rpy, rotation_to_quaternion,
    rodrigues, rpy_to_rotation,
)
from vision_geometry import (  # noqa: E402
    CAMERA_MATRIX, DIST_COEFFS, T_WRIST_CAMERA, _j5_camera_delta,
)
from dummy_kinematics import forward_kinematics  # noqa: E402


def _rotation_error_deg(estimated, actual):
    delta = np.asarray(estimated)[:3, :3].T @ np.asarray(actual)[:3, :3]
    cosine = np.clip((np.trace(delta) - 1.0) / 2.0, -1.0, 1.0)
    return math.degrees(math.acos(cosine))


def _pose(roll, pitch, yaw, x, y, z):
    # Marker +Y 向上、+Z 朝外；朝向相机时以绕 X 轴 180° 为零倾角。
    front = rpy_to_rotation(math.pi, 0.0, 0.0)
    local = rpy_to_rotation(roll, pitch, yaw)
    return build_transform(np.asarray(front) @ np.asarray(local), (x, y, z))


def test_pnp_200_synthetic_roundtrips():
    generator = random.Random(20261006)
    for _ in range(200):
        z = generator.uniform(150.0, 600.0)
        angle = math.radians(generator.uniform(0.0, 60.0))
        azimuth = generator.uniform(-math.pi, math.pi)
        roll = angle * math.cos(azimuth)
        pitch = angle * math.sin(azimuth)
        yaw = generator.uniform(-math.pi, math.pi)
        T_true = _pose(roll, pitch, yaw,
                       generator.uniform(-0.12 * z, 0.12 * z),
                       generator.uniform(-0.08 * z, 0.08 * z), z)
        pixels = project_points(T_true, marker_points(20.0))
        result = estimate_marker_pose(pixels, 20.0, max_iterations=10)
        T_est = result["T_camera_marker"]
        translation_error = np.linalg.norm(np.asarray(T_est)[:3, 3] -
                                           np.asarray(T_true)[:3, 3])
        assert translation_error < 0.01
        assert _rotation_error_deg(T_est, T_true) < 0.01
        assert result["reproj_err_px"] < 1e-5
        noisy = [(u + generator.gauss(0.0, 0.3),
                  v + generator.gauss(0.0, 0.3)) for u, v in pixels]
        noisy_result = estimate_marker_pose(noisy, 20.0, max_iterations=10)
        assert noisy_result["reproj_err_px"] < 1.5
        assert noisy_result["ambiguity_ratio"] >= 1.0


def test_noisy_pnp_keeps_reprojection_bounded():
    generator = random.Random(44)
    T_true = _pose(0.2, -0.3, 0.4, 10.0, -8.0, 300.0)
    clean = project_points(T_true, marker_points(20.0))
    noisy = [(u + generator.gauss(0, 0.3),
              v + generator.gauss(0, 0.3)) for u, v in clean]
    result = estimate_marker_pose(noisy, 20.0)
    assert result["reproj_err_px"] < 1.0
    assert result["reproj_err_max_px"] < 2.0
    assert result["ambiguity_ratio"] >= 1.0


def test_frontal_planar_pose_is_marked_ambiguous():
    T = _pose(0, 0, 0, 0, 0, 300)
    pixels = project_points(T, marker_points(20.0))
    result = estimate_marker_pose(pixels, 20.0)
    assert result["ambiguity_ratio"] < 1.5


@pytest.mark.parametrize("face", ("+X", "-X", "+Y", "-Y", "+Z", "-Z"))
@pytest.mark.parametrize("rotation_deg", (0, 90, 180, 270))
def test_marker_cube_all_faces_and_quarter_turns(face, rotation_deg):
    T_marker_cube = np.asarray(build_T_marker_cube(
        25.0, face, rotation_deg, (1.5, -2.0)))
    assert np.allclose(T_marker_cube[:3, 3], (-1.5, 2.0, -12.5), atol=1e-10)
    T_cube_marker = np.linalg.inv(T_marker_cube)
    normal = np.zeros(3)
    normal["XYZ".index(face[1])] = 1 if face[0] == "+" else -1
    assert np.allclose(T_cube_marker[:3, 2], normal, atol=1e-10)
    assert np.linalg.det(T_marker_cube[:3, :3]) == pytest.approx(1.0)


def test_zyx_rpy_roundtrip_and_gimbal():
    generator = random.Random(45)
    for _ in range(100):
        angles = (generator.uniform(-3, 3), generator.uniform(-1.4, 1.4),
                  generator.uniform(-3, 3))
        rotation = rpy_to_rotation(*angles)
        extracted, gimbal = rotation_matrix_to_rpy(rotation)
        assert not gimbal
        assert np.allclose(rpy_to_rotation(*extracted), rotation, atol=1e-12)
    rotation = rpy_to_rotation(0.5, math.pi / 2, 0.7)
    extracted, gimbal = rotation_matrix_to_rpy(rotation)
    assert gimbal
    assert np.allclose(rpy_to_rotation(*extracted), rotation, atol=1e-12)


def test_quaternion_roundtrip_and_filter_loss_jump():
    T0 = _pose(0.0, 0.0, math.radians(179), 0, 0, 300)
    T1 = _pose(0.0, 0.0, math.radians(-179), 1, 0, 300)
    q = rotation_to_quaternion([row[:3] for row in T0[:3]])
    assert np.allclose(quaternion_to_rotation(q), np.asarray(T0)[:3, :3])
    tracker = PoseFilter(alpha=0.25, max_lost_frames=3)
    tracker.update(T0)
    T_filtered = tracker.update(T1)
    assert _rotation_error_deg(T_filtered, T0) < 1.0
    assert tracker.valid and tracker.state == "FOUND"
    tracker.update(None)
    assert not tracker.valid and tracker.state == "HOLD"
    for _ in range(3):
        tracker.update(None)
    assert tracker.state == "LOST" and tracker.T_camera_cube is None
    tracker.update(T0)
    T_far = _pose(0, 0, 0, 100, 0, 300)
    assert tracker.update(T_far) == T_far  # 超过跳变门限，立即重置。


def test_opencv_ippe_square_crosscheck():
    T_true = _pose(0.25, -0.35, 0.4, 12, -14, 250)
    points = np.asarray(marker_points(20.0), dtype=np.float64)
    pixels = np.asarray(project_points(T_true, points), dtype=np.float64)
    result = estimate_marker_pose(pixels, 20.0)
    # IPPE_SQUARE 要求左上、右上、右下、左下顺序。
    ippe_points = points[[3, 2, 1, 0]]
    ippe_pixels = pixels[[3, 2, 1, 0]]
    ok, rvec, tvec = cv2.solvePnP(
        ippe_points, ippe_pixels, np.asarray(CAMERA_MATRIX),
        np.asarray(DIST_COEFFS), flags=cv2.SOLVEPNP_IPPE_SQUARE)
    assert ok
    rotation, _ = cv2.Rodrigues(rvec)
    T_opencv = build_transform(rotation, tvec.ravel())
    assert np.linalg.norm(np.asarray(result["T_camera_marker"])[:3, 3] -
                          tvec.ravel()) < 0.1
    assert _rotation_error_deg(result["T_camera_marker"], T_opencv) < 0.05


def test_camera_cube_to_base_reuses_existing_j5_chain():
    joints = (-14.20397, 30.31912, 57.08011,
              18.28041, 62.00521, -125.1773)
    T_camera_marker = _pose(0.1, -0.2, 0.4, 10, -8, 300)
    T_marker_cube = build_T_marker_cube(25.0)
    T_camera_cube = marker_pose_to_cube_pose(T_camera_marker, T_marker_cube)
    actual = camera_cube_to_base(T_camera_cube, joints)
    expected = matmul4(matmul4(matmul4(
        forward_kinematics(joints)["T_base_wrist_before_j6"],
        T_WRIST_CAMERA), _j5_camera_delta(joints[4])), T_camera_cube)
    assert np.allclose(actual, expected, atol=1e-10)


def test_analytic_jacobian_matches_finite_difference():
    from marker_pose import _residuals_jacobian
    T = _pose(0.3, -0.4, 0.7, 15, -10, 280)
    rotation = [row[:3] for row in T[:3]]
    translation = [T[i][3] for i in range(3)]
    points = marker_points(20.0)
    corners = project_points(T, points)
    # 含切向畸变，覆盖完整 k1,k2,p1,p2,k3 导数。
    dist = (0.11, -0.28, 0.002, -0.003, 0.05)
    residual, jacobian, _ = _residuals_jacobian(
        rotation, translation, corners, points, CAMERA_MATRIX, dist)
    for column in range(6):
        delta = [0.0] * 3
        h = 1e-6 if column < 3 else 1e-4
        if column < 3:
            delta[column] = h
            trial_R = (np.asarray(rodrigues(delta)) @ np.asarray(rotation)).tolist()
            trial_t = translation
        else:
            trial_R = rotation
            trial_t = translation[:]
            trial_t[column - 3] += h
        trial, _, _ = _residuals_jacobian(trial_R, trial_t, corners, points,
                                          CAMERA_MATRIX, dist)
        numeric = [(residual[k] - trial[k]) / h for k in range(8)]
        analytic = [jacobian[k][column] for k in range(8)]
        assert np.allclose(analytic, numeric, rtol=1e-4, atol=1e-3)
