"""Offline, read-only grasp geometry from cube and paper in the same raw frame.

This module never authorizes motion or changes calibration. Base coordinates use
the existing T_base_board as an unvalidated candidate. Heights are never snapped
to the paper. Run: python -m tools.grasp.pose6d_board_preview --directory DIR
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from canmv import cube_pose_config as cfg
from tools.calibration.board_model import load_board_manifest, make_board
from tools.grasp import diagnose_pose6d_height as diagnosis
from tools.grasp.pose6d_preview import rigid, vector
from tools.grasp.tool_tcp import DEFAULT_CONFIG, load_active_gripper_tcp

ROOT = Path(__file__).resolve().parents[2]
MIN_FRAMES = 3
MIN_BOARD_MARKERS = 8
BOARD_METHOD = 'apriltag'  # Fixed before observing residuals; all methods retained.


def _hash(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _angle(left, right):
    return float(np.degrees(np.arccos(np.clip(
        (np.trace(left[:3, :3].T @ right[:3, :3]) - 1) / 2, -1, 1))))


def _span(transforms):
    return {'position_span_mm': max(float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
                                    for a in transforms for b in transforms),
            'rotation_span_deg': max(_angle(a, b) for a in transforms for b in transforms)}


# 板端内嵌常量的来源文件；测试固定到 10-05 摆放的副本（与 DUMMY_ACTIVE_CALIBRATION_DIR 同口径）
GEOMETRY_PATH = ROOT / 'canmv/vision_geometry.py'


def _configuration():
    """Read geometry constants without importing the embedded control stack."""
    geometry = GEOMETRY_PATH
    constants = {}
    for node in ast.parse(geometry.read_text(encoding='utf-8')).body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id in (
                        'CAMERA_MATRIX', 'DIST_COEFFS', 'IMAGE_SIZE', 'T_BASE_BOARD'):
                    constants[target.id] = ast.literal_eval(node.value)
    model = diagnosis.read_json(diagnosis.MODEL_PATH)
    intrinsics = diagnosis.read_json(diagnosis.INTRINSICS)
    if (model.get('status') != 'accepted_for_read_only_projection' or
            model.get('model') != 'effective_camera_mount_pose_linear_in_j5' or
            model.get('image') != intrinsics.get('image') or
            model['image'].get('width') != 400 or model['image'].get('height') != 240 or
            model['image'].get('rotate_180') is not True or
            tuple(constants['IMAGE_SIZE']) != (400, 240) or
            intrinsics.get('quality', {}).get('accepted') is not True):
        raise ValueError('相机模型或图像坐标约定不匹配')
    for key, constant in (('camera_matrix', 'CAMERA_MATRIX'), ('dist_coeffs', 'DIST_COEFFS')):
        for actual in (model[key], intrinsics[key]):
            if not np.allclose(actual, constants[constant], atol=1e-10, rtol=0):
                raise ValueError('内参与本地 vision_geometry 不一致')
    if not np.allclose(rigid(model['T_base_board']), rigid(constants['T_BASE_BOARD']), atol=1e-10, rtol=0):
        raise ValueError('本地板到基座变换不一致')
    if cfg.MARKER_FACE != '+Z' or cfg.TAG_FAMILY != 'TAG16H5' or not 0 < cfg.CUBE_SIZE_MM <= 200:
        raise ValueError('当前仅支持已确认尺寸及 +Z 贴码面的 TAG16H5 方块')
    paths = (diagnosis.MODEL_PATH, diagnosis.INTRINSICS, diagnosis.BOARD,
             Path(cfg.__file__), geometry, DEFAULT_CONFIG)
    return model, {str(Path(p).resolve()): _hash(p) for p in paths}


def _metadata(meta):
    pose = meta['pose']
    if (pose.get('state') != 'FOUND' or pose.get('valid') is not True or
            pose.get('coordinate_frame') != 'CAM' or pose.get('unit') != 'mm' or
            pose.get('tag_id') != cfg.TAG_ID or pose.get('actuation_enabled') is not False):
        raise ValueError('原帧的位姿状态、标签、单位或只读状态不合格')
    for key in ('frame_id', 'ticks_ms'):
        if type(meta.get(key)) is not int or meta[key] < 0 or pose.get(key) != meta[key]:
            raise ValueError('原图与位姿的帧号或时间戳不一致')
    error, ratio = vector([pose.get('reproj_err_px'), pose.get('ambiguity_ratio')], 2)
    if error < 0 or error >= cfg.MAX_REPROJ_ERR_PX or ratio < cfg.AMBIGUITY_RATIO_MIN:
        raise ValueError('原帧位姿质量不合格')
    for transform in (meta['raw_cube'], pose['T_camera_cube']):
        if rigid(transform)[2, 3] <= 0:
            raise ValueError('方块位于相机后方')


def _provenance(directory, report, model):
    """Old evidence remains useful offline; a manifest must verify completely."""
    path = directory / 'capture_manifest.json'
    if not path.exists():
        report.update(deployment_provenance='missing_offline_only', eligible_for_live_preview=False)
        return
    manifest = diagnosis.read_json(path)
    if manifest.get('schema_version') != 1 or manifest.get('status') != 'complete':
        raise ValueError('采集清单未完整结束')
    expected_files = {Path(p).name: digest for p, digest in report['input_sha256'].items()}
    if manifest.get('files') != expected_files:
        raise ValueError('采集清单中的原图、元数据或关节哈希不匹配')
    for name in ('cube_pose_config.py', 'vision_geometry.py', 'cube_pose_runtime.py', 'marker_pose.py'):
        local = GEOMETRY_PATH if name == 'vision_geometry.py' else ROOT / 'canmv' / name
        if manifest.get('deployment_sha256', {}).get(name) != _hash(local):
            raise ValueError('采集时板端代码与本地文件不一致：' + name)
    for source in (diagnosis.MODEL_PATH, diagnosis.INTRINSICS, diagnosis.BOARD):
        if manifest.get('calibration_sha256', {}).get(source.name) != _hash(source):
            raise ValueError('采集时标定配置与本地文件不一致：' + source.name)
    expected_runtime = {'marker_size_mm': cfg.MARKER_SIZE_MM, 'cube_size_mm': cfg.CUBE_SIZE_MM,
                        'tag_family': cfg.TAG_FAMILY, 'tag_id': cfg.TAG_ID, 'marker_face': cfg.MARKER_FACE,
                        'marker_offset_mm': list(cfg.MARKER_OFFSET_MM),
                        'marker_inplane_rot_deg': cfg.MARKER_INPLANE_ROT_DEG,
                        'corner_order': list(cfg.CORNER_ORDER), 'image': [400, 240, True],
                        'camera_matrix': model['camera_matrix'], 'dist_coeffs': model['dist_coeffs']}
    runtime = manifest.get('runtime_configuration', {})
    for key, expected in expected_runtime.items():
        actual = runtime.get(key)
        if key in ('camera_matrix', 'dist_coeffs'):
            # K230 stores the calibrated coefficients rounded for MicroPython.
            # The capture preflight uses the same bounded numerical comparison.
            if actual is None or not np.allclose(actual, expected, rtol=1e-6, atol=1e-7):
                raise ValueError('采集时运行内存中的相机内参与本地参数不一致')
        elif actual != expected:
            raise ValueError('采集时运行内存中的位姿配置与本地参数不一致：' + key)
    report.update(deployment_provenance='verified_capture_manifest', eligible_for_live_preview=True,
                  capture_manifest_sha256=_hash(path), capture_manifest=manifest)


def _corners(t_board_cube):
    half = cfg.CUBE_SIZE_MM / 2
    local = np.array([[x, y, z, 1] for x in (-half, half)
                      for y in (-half, half) for z in (-half, half)])
    return (t_board_cube @ local.T).T[:, :3]


def _spatial_holdout(found, points_by_id, camera_matrix, distortion, *, enforce=True):
    """Predict held-out printed tags using only the remaining visible tags."""
    ids = sorted(found)
    all_points = np.concatenate([points_by_id[i] for i in ids]).astype(float)
    evaluation = np.column_stack((all_points, np.ones(len(all_points))))

    def fit(selected):
        obj = np.concatenate([points_by_id[i] for i in selected]).astype(float)
        img = np.concatenate([found[i] for i in selected]).astype(float)
        ok, rvec, tvec = cv2.solvePnP(
            obj, img, camera_matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise ValueError('纸面留出拟合失败')
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, camera_matrix, distortion, rvec, tvec)
        pose = np.eye(4)
        pose[:3, :3] = cv2.Rodrigues(rvec)[0]
        pose[:3, 3] = tvec.ravel()
        return pose, rvec, tvec

    full, _, _ = fit(ids)
    splits = {
        'checkerboard_even': [i for i in ids if (i // 5 + i % 5) % 2 == 0],
        'checkerboard_odd': [i for i in ids if (i // 5 + i % 5) % 2 == 1],
        'left_columns': [i for i in ids if i % 5 <= 2],
        'right_columns': [i for i in ids if i % 5 >= 3],
        'upper_rows': [i for i in ids if i // 5 <= 2],
        'lower_rows': [i for i in ids if i // 5 >= 3],
    }
    splits.update({'leave_out_%02d' % i: [j for j in ids if j != i] for i in ids})
    results = []
    for name, train in splits.items():
        test = [i for i in ids if i not in train]
        if len(train) < 4 or not test:
            continue
        pose, rvec, tvec = fit(train)
        test_obj = np.concatenate([points_by_id[i] for i in test]).astype(float)
        test_img = np.concatenate([found[i] for i in test]).astype(float)
        predicted = cv2.projectPoints(test_obj, rvec, tvec, camera_matrix, distortion)[0].reshape(-1, 2)
        residual = np.linalg.norm(predicted - test_img, axis=1)
        relative = np.linalg.inv(full) @ pose
        plane_delta = (relative @ evaluation.T).T[:, 2]
        results.append({'split': name, 'train_count': len(train), 'test_count': len(test),
                        'heldout_rms_px': float(np.sqrt(np.mean(residual ** 2))),
                        'heldout_max_px': float(residual.max()),
                        'plane_disagreement_mm': float(np.max(np.abs(plane_delta)))})
    if not results:
        raise ValueError('纸面标记不足以进行空间留出验证')
    summary = {'split_count': len(results),
               'heldout_rms_max_px': max(r['heldout_rms_px'] for r in results),
               'heldout_point_max_px': max(r['heldout_max_px'] for r in results),
               'plane_disagreement_max_mm': max(r['plane_disagreement_mm'] for r in results),
               'splits': results}
    if enforce and (summary['heldout_rms_max_px'] > .75 or
            summary['heldout_point_max_px'] > 1.5 or
            summary['plane_disagreement_max_mm'] > 1.5):
        worst = max(results, key=lambda row: max(
            row['heldout_rms_px'] / .75,
            row['heldout_max_px'] / 1.5,
            row['plane_disagreement_mm'] / 1.5))
        raise ValueError(
            '纸面空间留出误差过大: %s RMS=%.3fpx 最大点=%.3fpx 平面差=%.3fmm '
            '(全局最大 RMS=%.3fpx/0.75 最大点=%.3fpx/1.5 平面差=%.3fmm/1.5)' % (
                worst['split'], worst['heldout_rms_px'], worst['heldout_max_px'],
                worst['plane_disagreement_mm'], summary['heldout_rms_max_px'],
                summary['heldout_point_max_px'], summary['plane_disagreement_max_mm']))
    return summary


def _image_coverage(path, meta, t_board_cube, camera_board, manifest):
    """Decode identity again and require local support around the entire cube."""
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None or image.shape != (240, 400) or image.std() < 5:
        raise ValueError('原图为空或尺寸不合格')
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_16h5))
    corners, ids, _ = detector.detectMarkers(image)
    matches = [] if ids is None else [c.reshape(4, 2) for c, i in zip(corners, ids.ravel()) if i == cfg.TAG_ID]
    if len(matches) != 1:
        raise ValueError('原图未独立识别出唯一的指定方块标签')
    # OpenCV TL,TR,BR,BL -> runtime BL,BR,TR,TL, in decoded tag orientation.
    expected = matches[0][[3, 2, 1, 0]]
    used = np.asarray(meta['corners'], float)
    if used.shape != (4, 2) or not np.isfinite(used).all() or np.max(np.linalg.norm(used - expected, axis=1)) > 2:
        raise ValueError('原图解码的角点或标签方向与采集元数据不一致')
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    board = make_board(manifest['board'])
    detector = cv2.aruco.ArucoDetector(board.getDictionary(), parameters)
    board_corners, ids, _ = detector.detectMarkers(image)
    points_by_id = dict(zip(map(int, board.getIds()), board.getObjPoints()))
    known = [] if ids is None else [int(i) for i in ids.ravel() if int(i) in points_by_id]
    if len(set(known)) < MIN_BOARD_MARKERS or len(set(known)) != len(known):
        raise ValueError('同帧标定板标签不足 8 个或存在重复编号')
    found = {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), board_corners)
             if int(i) in points_by_id}
    config = manifest['board']
    indexed = [i - config['first_id'] for i in known]
    rows = {i // config['columns'] for i in indexed}
    columns = {i % config['columns'] for i in indexed}
    points = np.concatenate([points_by_id[i][:, :2] for i in known]).astype(np.float32)
    hull = cv2.convexHull(points)
    area_ratio = cv2.contourArea(hull) / (config['board_width_mm'] * config['board_height_mm'])
    if len(rows) < 3 or len(columns) < 3 or area_ratio < .20:
        raise ValueError('板标签分布过窄，不能支撑局部平面估计')
    cube_corners = _corners(t_board_cube)
    inside_board = np.all(cube_corners[:, :2] >= 0) and np.all(
        cube_corners[:, :2] <= [config['board_width_mm'], config['board_height_mm']])
    if not inside_board:
        raise ValueError('方块包络超出标定板边界')
    margin = min(cv2.pointPolygonTest(hull, tuple(map(float, xy)), True) for xy in cube_corners[:, :2])
    if margin < 0:
        raise ValueError('方块超出可见板标签凸包，需要外推平面')
    intrinsics = diagnosis.read_json(diagnosis.INTRINSICS)
    camera_matrix = np.asarray(intrinsics['camera_matrix'], float)
    distortion = np.asarray(intrinsics['dist_coeffs'], float)
    diagnostic = _spatial_holdout(found, points_by_id, camera_matrix, distortion,
                                  enforce=False)
    holdout = diagnostic
    excluded = []
    pose_shift_mm = 0.
    pose_shift_deg = 0.
    if (diagnostic['heldout_rms_max_px'] > .75 or
            diagnostic['heldout_point_max_px'] > 1.5 or
            diagnostic['plane_disagreement_max_mm'] > 1.5):
        # A cube edge can hide part of one paper tag while AprilTag still
        # decodes its identity. Exclude only a unique, gross leave-one-out
        # outlier; every remaining spatial split must still pass unchanged.
        bad = [row for row in diagnostic['splits']
               if row['split'].startswith('leave_out_') and
               (row['heldout_rms_px'] > .75 or row['heldout_max_px'] > 1.5)]
        if len(bad) != 1 or bad[0]['heldout_rms_px'] < 1.0 or len(found) < MIN_BOARD_MARKERS + 1:
            _spatial_holdout(found, points_by_id, camera_matrix, distortion)
            raise ValueError('纸面有多个异常标签，无法安全排除')
        excluded = [int(bad[0]['split'].rsplit('_', 1)[1])]
        retained = {i: corners for i, corners in found.items() if i not in excluded}
        holdout = _spatial_holdout(retained, points_by_id, camera_matrix, distortion)
        obj = np.concatenate([points_by_id[i] for i in sorted(retained)]).astype(float)
        pix = np.concatenate([retained[i] for i in sorted(retained)]).astype(float)
        ok, rvec, tvec = cv2.solvePnP(obj, pix, camera_matrix, distortion,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise ValueError('剔除异常标签后纸面求解失败')
        rvec, tvec = cv2.solvePnPRefineLM(obj, pix, camera_matrix, distortion, rvec, tvec)
        corrected = np.eye(4)
        corrected[:3, :3] = cv2.Rodrigues(rvec)[0]
        corrected[:3, 3] = tvec.ravel()
        pose_shift_mm = float(np.linalg.norm(corrected[:3, 3] - camera_board[:3, 3]))
        pose_shift_deg = _angle(corrected, camera_board)
        if pose_shift_mm > .5 or pose_shift_deg > .25:
            raise ValueError('剔除异常标签后纸面位姿变化过大')
    return {'marker_ids': sorted(known), 'marker_count': len(known),
            'retained_marker_count': len(found) - len(excluded),
            'excluded_marker_ids': excluded,
            'full_vs_retained_pose_delta_mm': pose_shift_mm,
            'full_vs_retained_pose_delta_deg': pose_shift_deg,
            'rows': len(rows), 'columns': len(columns), 'board_area_fraction': area_ratio,
            'cube_hull_margin_mm': margin, 'cube_inside_board': bool(inside_board),
            'cube_tag_redecoded': True, 'spatial_holdout': holdout,
            'decoded_corner_max_delta_px': float(np.max(np.linalg.norm(used - expected, axis=1)))}


def _quality(row, meta, path):
    if (row['frame_id'] != meta['frame_id'] or row['ticks_ms'] != meta['ticks_ms'] or
            row['image_sha256'] != _hash(path)):
        raise ValueError('重算结果与原图帧号、时间或哈希不匹配')
    fresh = row['fresh_cube']
    error, ratio, delta = vector([fresh['reproj_err_px'], fresh['ambiguity_ratio'],
                                  row['same_corners_opencv_translation_delta_mm']], 3)
    if error < 0 or error >= cfg.MAX_REPROJ_ERR_PX or ratio < cfg.AMBIGUITY_RATIO_MIN or not 0 <= delta <= .1:
        raise ValueError('新角点位姿质量或独立 PnP 对照不合格')
    camera_cube = rigid(fresh['T_camera_cube'])
    for method in ('none', 'subpix', BOARD_METHOD):
        result = row['board_methods'][method]
        q = result['quality']
        rms, inlier, count = vector([q['reprojection_rms_px'], q['inlier_ratio'], q['unique_markers']], 3)
        allowed_rms = .6 if method == BOARD_METHOD else 1.5
        if (q.get('accepted') is not True or not 0 <= rms <= allowed_rms or not .8 <= inlier <= 1 or
                count < MIN_BOARD_MARKERS or q['total_points'] < count * 4):
            raise ValueError('板面数值质量门槛不合格：' + method)
        camera_board = rigid(result['T_camera_board'])
        expected = np.linalg.inv(camera_board) @ camera_cube
        if not np.allclose(rigid(result['T_board_cube']), expected, atol=1e-6, rtol=0):
            raise ValueError('同帧板到方块变换组合错误')
    return camera_cube


def _geometry(t_board_cube, base_board):
    base_cube = rigid(base_board @ t_board_cube)
    normal = base_cube[:3, 2]
    top = base_cube[:3, 3] + cfg.CUBE_SIZE_MM / 2 * normal
    grasp = top + normal
    pregrasp = top - 60 * base_board[:3, 2]
    candidates = []
    for axis in (0, 1):
        closing = base_cube[:3, axis]
        approach = -normal
        transform = np.eye(4)
        transform[:3, :3] = np.column_stack((closing, np.cross(approach, closing), approach))
        transform[:3, 3] = grasp
        direction = t_board_cube[:3, axis]
        candidates.append({'cube_axis': 'XY'[axis], 'closing_axis_base': closing.tolist(),
                           'closing_yaw_board_deg_mod180': float(np.degrees(np.arctan2(direction[1], direction[0])) % 180),
                           'T_base_grasp_frame': rigid(transform).tolist(),
                           'frame_definition': 'X=closing, Z=approach; NOT calibrated tool frame'})
    h = diagnosis.heights(t_board_cube, cfg.CUBE_SIZE_MM)
    return {'T_board_cube': t_board_cube.tolist(), 'T_base_cube': base_cube.tolist(),
            'cube_center_base_mm': base_cube[:3, 3].tolist(), 'top_base_mm': top.tolist(),
            'top_board_mm': (t_board_cube[:3, 3] + cfg.CUBE_SIZE_MM / 2 * t_board_cube[:3, 2]).tolist(),
            'top_height_mm': h['top_center_mm'], 'bottom_center_height_mm': h['bottom_center_mm'],
            'estimated_support_height_mm': h['lowest_corner_mm'], 'tilt_deg': h['tilt_deg'],
            'proposed_grasp_center_base_mm': grasp.tolist(), 'pregrasp_base_mm': pregrasp.tolist(),
            'grasp_offset_above_marked_face_mm': 1., 'pregrasp_above_top_mm': 60., 'candidates': candidates}


def build_board_preview(directory):
    """Recompute raw evidence; return a refusal report for any failed gate."""
    directory = Path(directory).resolve()
    report = {'schema_version': 1, 'mode': 'pose6d_board_geometry_preview_only',
              'preview_valid': False, 'execution_allowed': False, 'actuation_enabled': False,
              'calibration_changed': False, 'source_directory': str(directory),
              'base_coordinate_status': 'candidate_from_existing_T_base_board',
              'same_frame_reference': True, 'height_snapped_to_plane': False,
              'proposal_policy': 'diagnostic_top_plus_1mm_and_pregrasp_plus_60mm; not auto_grasp parameters',
              'board_corner_method': BOARD_METHOD, 'block_reasons': [],
              'execution_block_reasons': ['6D 到绝对基座坐标的精度尚未完成实物验收',
                                        '夹爪闭合轴到工具坐标系的映射未标定',
                                        '夹爪碰撞包络和碰撞路径未测量验收',
                                        '本入口只输出离线几何预览，不求解或执行运动']}
    try:
        model, hashes = _configuration()
        report['configuration_sha256'] = hashes
        images = sorted(directory.glob('heightrepeat_*.pgm'))
        if len(images) < MIN_FRAMES:
            raise ValueError('至少需要 3 个独立同帧原图样本')
        metadata = [diagnosis.read_json(path.with_suffix('.json')) for path in images]
        for meta in metadata:
            _metadata(meta)
        # ticks can wrap; uniqueness matters, not simple numeric ordering.
        for key in ('frame_id', 'ticks_ms'):
            if len({m[key] for m in metadata}) != len(metadata):
                raise ValueError('采样帧号或时间戳重复')
        report['input_sha256'] = {str(p): _hash(p) for p in [directory / 'joints.json'] +
                                  [p for image in images for p in (image, image.with_suffix('.json'))]}
        _provenance(directory, report, model)
        analyzed = diagnosis.analyze(directory, min_board_markers=MIN_BOARD_MARKERS)
        if len(analyzed['frames']) != len(images):
            raise ValueError('原图与重算结果数量不匹配')
        manifest = load_board_manifest(diagnosis.BOARD)
        frames = []
        board_poses, cube_poses = [], []
        for path, meta, row in zip(images, metadata, analyzed['frames']):
            if row['image'] != path.name:
                raise ValueError('重算结果的原图排序不一致')
            _quality(row, meta, path)
            board = row['board_methods'][BOARD_METHOD]
            cube = rigid(board['T_board_cube'])
            coverage = _image_coverage(path, meta, cube, rigid(board['T_camera_board']), manifest)
            if coverage['marker_count'] != board['quality']['unique_markers']:
                raise ValueError('原图重检的板标签数与平面求解不一致')
            board_poses.append(rigid(board['T_camera_board']))
            cube_poses.append(cube)
            frames.append({'image': path.name, 'frame_id': meta['frame_id'], 'ticks_ms': meta['ticks_ms'],
                           'coverage': coverage, 'heights': diagnosis.heights(cube, cfg.CUBE_SIZE_MM),
                           'old_chain_heights': row['fresh_chain'], 'board_quality': board['quality']})
        stability = {'cube_board': _span(cube_poses), 'board_camera': _span(board_poses),
                     'joint_span_deg': float(analyzed['joint_span_deg'])}
        report.update(stability=stability, frames=frames, sample_count=len(images))
        if stability['joint_span_deg'] > .15:
            raise ValueError('关节窗口跨度超过 0.15 度')
        for key, angle in (('cube_board', 3), ('board_camera', .5)):
            if stability[key]['position_span_mm'] > 2 or stability[key]['rotation_span_deg'] > angle:
                raise ValueError('跨帧稳定性未通过：' + key)
        if any(_hash(p) != digest for p, digest in {**hashes, **report['input_sha256']}.items()):
            raise ValueError('分析期间配置或证据文件发生变化')
        if report.get('capture_manifest_sha256') and _hash(directory / 'capture_manifest.json') != report['capture_manifest_sha256']:
            raise ValueError('分析期间采集清单发生变化')
        q = vector(analyzed['joints_deg'], 6)
        if np.any(q < [-170, -75, 35, -180, -120, -720]) or np.any(q > [170, 90, 180, 180, 120, 720]):
            report['execution_block_reasons'].append('当前关节反馈超出抓取软件限位')
        tcp = load_active_gripper_tcp(DEFAULT_CONFIG, allow_blocked=True)
        report['tcp_status'] = tcp['status']
        if tcp['status'] != 'active' or tcp.get('safety', {}).get('automatic_motion_forbidden') is not False:
            report['execution_block_reasons'].append('夹爪 TCP 仍为碰板后未重新验收状态')
        geometry = _geometry(cube_poses[-1], rigid(model['T_base_board']))
        report.update(geometry)
        report['geometry'] = geometry
        if report['estimated_support_height_mm'] < -2:
            report['execution_block_reasons'].append('估计方块包络穿过纸面超过 2 mm')
        if report['tilt_deg'] > 15:
            report['execution_block_reasons'].append('标记面倾角超过 15 度，需重新设计抓取姿态')
        report.update(preview_valid=True, tag_id=cfg.TAG_ID, cube_size_mm=cfg.CUBE_SIZE_MM,
                      measured_pose_source=images[-1].name, analysis=analyzed,
                      limitations=['静止重复帧不能替代多个位置的绝对精度验收',
                                   '板面与方块共用内参，不能排除共同尺度误差',
                                   '现有 T_base_board 仅用于显示候选基座坐标，未修正原标定'])
    except (ValueError, TypeError, KeyError, OSError, RuntimeError, cv2.error) as error:
        report['block_reasons'].append(str(error))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = build_board_preview(args.directory)
    output = args.output or args.directory / 'board_grasp_preview.json'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    if report['preview_valid']:
        print('纸面参考：顶面 %.2f mm；底面中心 %.2f mm；最低角 %.2f mm' %
              (report['top_height_mm'], report['bottom_center_height_mm'], report['estimated_support_height_mm']))
    else:
        print('预览拒绝：' + '；'.join(report['block_reasons']))
    print('execution_allowed=False；保存：' + str(output))
    return 0 if report['preview_valid'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
