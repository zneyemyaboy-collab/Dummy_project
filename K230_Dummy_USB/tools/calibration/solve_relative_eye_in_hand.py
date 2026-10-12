"""Solve eye-in-hand and the stationary board pose without an old board anchor.

Only predeclared fit views estimate parameters. Check views remain excluded from
both camera intrinsics and hand-eye fitting. No hardware access or activation.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.calibration.calibrate_intrinsics import solve as solve_intrinsics
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.estimate_board_pose import solve_board_pose
from tools.calibration.solve_eye_in_hand import (
    _matrix4, _average_rigid_transforms, _pairwise_spans, _rotation_delta_deg,
    THRESHOLDS,
)


def encode(T):
    return np.r_[Rotation.from_matrix(T[:3, :3]).as_rotvec() * 100, T[:3, 3]]


def decode(v):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(v[:3] / 100).as_matrix()
    T[:3, 3] = v[3:6]
    return T


def fit_relative(samples):
    fit = [s for s in samples if s['role'] == 'fit']
    if len(fit) < 6:
        raise ValueError('At least six fit views required')
    mount = [_matrix4(s['T_base_mount'], 'mount') for s in fit]
    camera = [_matrix4(s['T_camera_board'], 'camera') for s in fit]
    span = _pairwise_spans(mount)
    if span[0] < THRESHOLDS['mount_translation_span_mm'] or span[1] < THRESHOLDS['mount_rotation_span_deg']:
        raise ValueError('Insufficient fit-view translation or rotation span')
    rotation_vectors = np.array([
        Rotation.from_matrix(mount[0][:3, :3].T @ T[:3, :3]).as_rotvec()
        for T in mount[1:]])
    sv = np.linalg.svd(rotation_vectors, compute_uv=False)
    if len(sv) < 2 or sv[1] < np.radians(3):
        raise ValueError('Motion rotation axes insufficiently independent')
    R, t = cv2.calibrateHandEye(
        [T[:3, :3] for T in mount], [T[:3, 3] for T in mount],
        [T[:3, :3] for T in camera], [T[:3, 3] for T in camera],
        method=cv2.CALIB_HAND_EYE_PARK)
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = R, t.ravel()
    _matrix4(X, 'initial_handeye')
    B = _average_rigid_transforms([M @ X @ C for M, C in zip(mount, camera)])

    def residual(v):
        X, B = decode(v[:6]), decode(v[6:])
        result = []
        for M, C in zip(mount, camera):
            P = M @ X @ C
            result.extend(P[:3, 3] - B[:3, 3])
            result.extend(Rotation.from_matrix(B[:3, :3].T @ P[:3, :3]).as_rotvec() * 100)
        return np.asarray(result)

    fit_result = least_squares(residual, np.r_[encode(X), encode(B)],
                               loss='soft_l1', f_scale=1, max_nfev=500,
                               xtol=1e-11, ftol=1e-11, gtol=1e-11)
    if not fit_result.success:
        raise ValueError('Hand-eye optimizer did not converge')
    X, B = decode(fit_result.x[:6]), decode(fit_result.x[6:])
    singular = np.linalg.svd(fit_result.jac, compute_uv=False)
    condition = float(singular[0] / singular[-1])
    if not np.isfinite(condition) or condition > 300:
        raise ValueError('Hand-eye fit is poorly conditioned')
    return X, B, dict(mount_translation_span_mm=span[0],
                      mount_rotation_span_deg=span[1],
                      rotation_axes_singular_values=sv.tolist(),
                      scaled_jacobian_condition=condition)


def evaluate(samples, X, B):
    rows = []
    corners = np.array([[0, 0, 0, 1], [182, 0, 0, 1],
                        [0, 220, 0, 1], [182, 220, 0, 1]]).T
    for sample in samples:
        predicted = sample['T_base_mount'] @ X @ sample['T_camera_board']
        rows.append(dict(name=sample['name'], role=sample['role'],
                         translation_error_mm=float(np.linalg.norm(predicted[:3, 3] - B[:3, 3])),
                         rotation_error_deg=_rotation_delta_deg(predicted[:3, :3], B[:3, :3]),
                         board_corner_max_error_mm=float(np.max(np.linalg.norm(
                             (predicted @ corners - B @ corners)[:3], axis=0)))))
    return rows


def solve(folder):
    records = [json.loads(p.read_text(encoding='utf-8'))
               for p in sorted((folder / 'fresh_batch').glob('sample_*.json'))]
    records = [r for r in records if r['capture_accepted']]
    if sum(r['role'] == 'fit' for r in records) < 10:
        raise ValueError('Need ten accepted training frames for intrinsics')
    if sum(r['role'] == 'check' for r in records) < 3:
        raise ValueError('Need three accepted independent check frames')
    train = folder / 'intrinsic_fit_frames'
    train.mkdir(exist_ok=True)
    for record in records:
        if record['role'] == 'fit':
            image = Path(record['image'])
            shutil.copy2(image, train / image.name)
    expected_names = {Path(r['image']).name for r in records if r['role'] == 'fit'}
    if {p.name for p in train.glob('*.jpg')} != expected_names:
        raise ValueError('Training image directory contains undeclared frames')
    intr_path = folder / 'camera_intrinsics_candidate.json'
    manifest = ROOT / 'calibration_data/board/apriltag_36h11_5x6_a4.json'
    intr = solve_intrinsics(train, manifest, intr_path, min_frames=10, min_markers=6,
                            corner_refinement='apriltag')
    if not intr['quality']['accepted']:
        raise ValueError('Intrinsics failed existing reprojection gates')
    samples = []
    rejected_names = {Path(r['file']).name for r in intr['rejected_frames']}
    for record in records:
        if Path(record['image']).name in rejected_names:
            continue
        metadata = json.loads(Path(record['metadata']).read_text(encoding='utf-8'))
        pose = solve_board_pose([Path(record['image'])], intr_path, manifest, min_markers=6,
                                corner_refinement='apriltag')
        pose_path = folder / 'fresh_batch' / (Path(record['image']).stem + '_pose.json')
        pose_path.write_text(json.dumps(pose, indent=2), encoding='utf-8')
        if not pose['quality']['accepted']:
            raise ValueError('Board PnP quality rejected for ' + record['image'])
        samples.append(dict(name=Path(record['image']).stem, role=record['role'],
                            joints_deg=metadata['joints_deg'],
                            T_base_mount=np.asarray(forward_kinematics(metadata['joints_deg'])['T_base_wrist_before_j6']),
                            T_camera_board=np.asarray(pose['T_camera_board']),
                            reprojection_rms_px=pose['quality']['reprojection_rms_px']))
    X, B, diversity = fit_relative(samples)
    rows = evaluate(samples, X, B)
    fits = [r for r in rows if r['role'] == 'fit']
    checks = [r for r in rows if r['role'] == 'check']
    metrics = dict(
        fit_translation_rms_mm=float(np.sqrt(np.mean([r['translation_error_mm'] ** 2 for r in fits]))),
        fit_translation_max_mm=max(r['translation_error_mm'] for r in fits),
        check_translation_median_mm=float(np.median([r['translation_error_mm'] for r in checks])),
        check_translation_max_mm=max(r['translation_error_mm'] for r in checks),
        fit_rotation_rms_deg=float(np.sqrt(np.mean([r['rotation_error_deg'] ** 2 for r in fits]))),
        check_rotation_max_deg=max(r['rotation_error_deg'] for r in checks),
        check_board_corner_max_error_mm=max(r['board_corner_max_error_mm'] for r in checks),
        check_reprojection_max_rms_px=max(s['reprojection_rms_px'] for s in samples if s['role'] == 'check'),
    )
    accepted = all(metrics[k] <= THRESHOLDS[k] for k in metrics if k in THRESHOLDS)
    precision = (accepted and metrics['check_translation_max_mm'] <= 5
                 and metrics['check_board_corner_max_error_mm'] <= 5
                 and metrics['check_reprojection_max_rms_px'] <= 1.5)
    result = dict(schema_version=3, status='accepted' if accepted else 'rejected',
                  calibration_type='eye_in_hand', camera_mount='robot_wrist_before_j6',
                  camera_mount_frame='wrist_before_j6_same_origin_as_tcp', length_unit='mm',
                  transform_convention='T_base_wrist_before_j6 @ T_wrist_camera @ T_camera_board = T_base_board',
                  solve_method='Park relative hand-eye initialization; robust SE(3) fit of X and B; independent checks excluded',
                  T_wrist_camera=X.tolist(), T_camera_wrist=np.linalg.inv(X).tolist(),
                  T_base_board=B.tolist(),
                  quality=dict(accepted=bool(accepted), precision_gate_passed=bool(precision),
                               fit_samples=len(fits), check_samples=len(checks),
                               **metrics, **diversity, thresholds=THRESHOLDS),
                  intrinsic_rms_px=intr['rms_px'], samples=rows,
                  activation='candidate_only_no_runtime_write')
    (folder / 'eye_in_hand_candidate.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps({k:result[k] for k in ['status','intrinsic_rms_px','quality','samples']}, indent=2))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    result = solve(args.folder)
    if not result['quality']['precision_gate_passed']:
        raise SystemExit(2)
