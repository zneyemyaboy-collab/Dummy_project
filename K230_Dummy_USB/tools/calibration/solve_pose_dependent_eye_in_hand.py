"""Fit a J5-dependent effective camera pose with independent and temporal checks.

This is an offline vision candidate. It does not change robot joint calibration,
gripper TCP, collision limits, or K230 runtime geometry.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.board_model import load_board_manifest, make_board, make_dictionary
from tools.calibration.estimate_board_pose import solve_board_pose
from tools.calibration.solve_relative_eye_in_hand import encode, decode


ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / 'calibration_data/recalibration_20261005/resume_20261005'
BOARD = ROOT / 'calibration_data/board/apriltag_36h11_5x6_a4.json'
PIVOT_J5_DEG = 60.0
SCALE_J5_DEG = 50.0
BOARD_CORNERS = np.asarray([[0, 0, 0, 1], [182, 0, 0, 1],
                            [0, 220, 0, 1], [182, 220, 0, 1]]).T


def _hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _sample(record_path, intrinsic, role=None):
    record = json.loads(record_path.read_text(encoding='utf-8'))
    if not record['capture_accepted']:
        return None
    image = Path(record['image'])
    metadata = json.loads(Path(record['metadata']).read_text(encoding='utf-8'))
    cached = RUN / 'fresh_batch' / (image.stem + '_pose.json')
    if cached.exists() and record_path.parent == RUN / 'fresh_batch':
        pose = json.loads(cached.read_text(encoding='utf-8'))
    else:
        pose = solve_board_pose([image], intrinsic, BOARD, min_markers=6,
                                corner_refinement='apriltag')
    if not pose['quality']['accepted']:
        raise ValueError('Pose PnP quality failed: ' + str(image))
    return dict(name=image.stem, role=role or record['role'],
                joints_deg=np.asarray(metadata['joints_deg']),
                T_camera_board=np.asarray(pose['T_camera_board']),
                pnp_rms_px=pose['quality']['reprojection_rms_px'],
                image=str(image), image_sha256=_hash(image))


def camera_delta(slope, j5_deg):
    factor = (j5_deg - PIVOT_J5_DEG) / SCALE_J5_DEG
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(slope[:3] * factor / 100).as_matrix()
    result[:3, 3] = slope[3:] * factor
    return result


def predict(parameters, sample):
    X, B = decode(parameters[:6]), decode(parameters[6:12])
    q = sample['joints_deg']
    M = np.asarray(forward_kinematics(q)['T_base_wrist_before_j6'])
    P = M @ X @ camera_delta(parameters[12:], q[4]) @ sample['T_camera_board']
    return P, B


def residual(parameters, samples):
    result = []
    for sample in samples:
        P, B = predict(parameters, sample)
        result.extend(P[:3, 3] - B[:3, 3])
        result.extend(Rotation.from_matrix(B[:3, :3].T @ P[:3, :3]).as_rotvec() * 100)
    return np.asarray(result)


def evaluate(parameters, samples):
    rows = []
    for sample in samples:
        P, B = predict(parameters, sample)
        rotation = Rotation.from_matrix(B[:3, :3].T @ P[:3, :3])
        rows.append(dict(name=sample['name'], role=sample['role'],
                         j5_deg=float(sample['joints_deg'][4]),
                         translation_error_mm=float(np.linalg.norm(P[:3, 3] - B[:3, 3])),
                         rotation_error_deg=float(np.rad2deg(rotation.magnitude())),
                         board_corner_max_error_mm=float(np.max(np.linalg.norm(
                             (P @ BOARD_CORNERS - B @ BOARD_CORNERS)[:3], axis=0))),
                         pnp_rms_px=float(sample['pnp_rms_px']),
                         image_sha256=sample['image_sha256']))
    return rows


def check_sparse_cross_posture(parameters, run, intrinsic_path):
    """Validate a new grasp-hover posture even when only two tags are visible."""
    record = json.loads((run / 'hover_reference/fresh_batch/sample_01.json').read_text(encoding='utf-8'))
    image = Path(record['image'])
    metadata = json.loads(Path(record['metadata']).read_text(encoding='utf-8'))
    q = np.asarray(metadata['joints_deg'])
    sample = dict(joints_deg=q, T_camera_board=np.eye(4))
    _, B = predict(parameters, sample)
    X = decode(parameters[:6])
    mount = np.asarray(forward_kinematics(q)['T_base_wrist_before_j6'])
    T_board_camera = np.linalg.inv(B) @ mount @ X @ camera_delta(parameters[12:], q[4])
    intrinsic = json.loads(intrinsic_path.read_text(encoding='utf-8'))
    K = np.asarray(intrinsic['camera_matrix'])
    distortion = np.asarray(intrinsic['dist_coeffs'])
    manifest = load_board_manifest(BOARD)
    board = make_board(manifest['board'])
    points = {int(i): np.asarray(c) for i, c in
              zip(board.getIds().reshape(-1), board.getObjPoints())}
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    detector = cv2.aruco.ArucoDetector(
        make_dictionary(manifest['board']['dictionary']), params)
    frame = cv2.imread(str(image), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError('Cannot read sparse cross-posture image')
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None:
        raise ValueError('No cross-posture tags')
    errors = []
    matched = 0
    for measured, marker_id in zip(corners, ids.reshape(-1)):
        obj = points.get(int(marker_id))
        if obj is None:
            continue
        matched += 1
        rays = cv2.undistortPoints(measured.reshape(-1, 1, 2), K,
                                   distortion).reshape(-1, 2)
        for ray, expected in zip(rays, obj):
            direction = T_board_camera[:3, :3] @ np.r_[ray, 1.0]
            origin = T_board_camera[:3, 3]
            point = origin - origin[2] / direction[2] * direction
            errors.append(float(np.linalg.norm(point[:2] - expected[:2])))
    if matched < 2:
        raise ValueError('Cross-posture check requires two known tags')
    return dict(image=str(image), image_sha256=_hash(image), matched_tags=matched,
                board_xy_rms_mm=float(np.sqrt(np.mean(np.square(errors)))),
                board_xy_max_mm=max(errors))


def solve(run=RUN):
    intrinsics = run / 'camera_intrinsics_candidate.json'
    intrinsic_data = json.loads(intrinsics.read_text(encoding='utf-8'))
    rejected_images = {Path(item['file']).name
                       for item in intrinsic_data.get('rejected_frames', [])}
    existing = json.loads((run / 'eye_in_hand_candidate.json').read_text(encoding='utf-8'))
    main_paths = sorted((run / 'fresh_batch').glob('sample_*.json'))
    main = [_sample(p, intrinsics) for p in main_paths
            if Path(json.loads(p.read_text(encoding='utf-8'))['image']).name not in rejected_images]
    main = [s for s in main if s is not None]
    extra = []
    for dirname in ('midpoint_check', 'wrist_isolation'):
        for path in sorted((run / dirname / 'fresh_batch').glob('sample_*.json')):
            sample = _sample(path, intrinsics, role='check')
            if sample is not None:
                extra.append(sample)
    temporal = []
    for dirname in ('post_restart_anchor', 'post_restart_low_repeat'):
        path = run / dirname / 'fresh_batch/sample_01.json'
        sample = _sample(path, intrinsics, role='temporal_repeat')
        if sample is not None:
            temporal.append(sample)
    fit = [s for s in main if s['role'] == 'fit']
    check = [s for s in main if s['role'] == 'check'] + extra
    if len(fit) < 10 or len(check) < 6 or len(temporal) != 2:
        raise ValueError('Insufficient fit, independent check, or temporal repeat views')
    initial = np.r_[encode(np.asarray(existing['T_wrist_camera'])),
                    encode(np.asarray(existing['T_base_board'])), np.zeros(6)]
    bound = np.r_[np.full(12, np.inf),
                  np.full(3, np.deg2rad(10) * 100), np.full(3, 20)]
    solved = least_squares(lambda x: residual(x, fit), initial,
                           bounds=(-bound, bound), loss='linear', max_nfev=500)
    if not solved.success:
        raise ValueError('Pose-dependent fit did not converge')
    singular = np.linalg.svd(solved.jac, compute_uv=False)
    condition = float(singular[0] / singular[-1])
    fit_rows, check_rows, repeat_rows = (evaluate(solved.x, group)
                                         for group in (fit, check, temporal))
    quality = dict(fit_samples=len(fit), independent_check_samples=len(check),
                   temporal_repeat_samples=len(temporal),
                   fit_translation_max_mm=max(r['translation_error_mm'] for r in fit_rows),
                   fit_board_corner_max_error_mm=max(r['board_corner_max_error_mm'] for r in fit_rows),
                   check_translation_max_mm=max(r['translation_error_mm'] for r in check_rows),
                   check_board_corner_max_error_mm=max(r['board_corner_max_error_mm'] for r in check_rows),
                   check_rotation_max_deg=max(r['rotation_error_deg'] for r in check_rows),
                   check_pnp_max_rms_px=max(r['pnp_rms_px'] for r in check_rows),
                   temporal_translation_max_mm=max(r['translation_error_mm'] for r in repeat_rows),
                   scaled_jacobian_condition=condition)
    sparse = check_sparse_cross_posture(solved.x, run, intrinsics)
    quality['cross_posture_board_xy_max_mm'] = sparse['board_xy_max_mm']
    gates = dict(fit_translation_max_mm=5, fit_board_corner_max_error_mm=5,
                 check_translation_max_mm=5, check_board_corner_max_error_mm=5,
                 check_rotation_max_deg=1.5, check_pnp_max_rms_px=1.5,
                 temporal_translation_max_mm=5, scaled_jacobian_condition=100,
                 cross_posture_board_xy_max_mm=5)
    quality['candidate_gates_passed'] = all(quality[key] <= limit for key, limit in gates.items())
    X, B = decode(solved.x[:6]), decode(solved.x[6:12])
    slope = solved.x[12:]
    result = dict(schema_version=1, status='candidate_validated_offline' if quality['candidate_gates_passed'] else 'candidate_rejected',
                  model='effective_camera_mount_pose_linear_in_j5',
                  transform_convention='T_base_wrist_before_j6 @ T_wrist_camera_at_j5_60 @ Delta(j5) @ T_camera_board = T_base_board',
                  j5_pivot_deg=PIVOT_J5_DEG, j5_scale_deg=SCALE_J5_DEG,
                  T_wrist_camera_at_j5_60=X.tolist(), T_base_board=B.tolist(),
                  delta_rotation_slope_rotvec_deg=np.rad2deg(slope[:3] / 100).tolist(),
                  delta_translation_slope_mm=slope[3:].tolist(),
                  quality={**quality, 'thresholds':gates},
                  intrinsics_path=str(intrinsics), intrinsics_sha256=_hash(intrinsics),
                  fit=fit_rows, independent_checks=check_rows,
                  temporal_repeats=repeat_rows,
                  sparse_cross_posture_check=sparse,
                  activation='candidate_only_no_runtime_write',
                  limitation='Empirical vision geometry; does not validate robot/gripper physical TCP or descent clearance')
    destination = run / 'pose_dependent_eye_in_hand_candidate.json'
    destination.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps({'status':result['status'],'quality':quality,
                      'slope_rotation_deg':result['delta_rotation_slope_rotvec_deg'],
                      'slope_translation_mm':result['delta_translation_slope_mm']}, indent=2))
    return result


if __name__ == '__main__':
    solve()
