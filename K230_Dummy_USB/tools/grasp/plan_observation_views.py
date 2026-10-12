"""Rank front-of-arm camera views using the calibrated projection, read-only.

The result is a proposal, not an active observation route. Image clarity,
lighting, actual occlusion, and the full tool envelope require live evidence.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

from tools.grasp import auto_grasp as grasp
from tools.grasp.cube_localization import _camera_transform


ROOT = Path(__file__).resolve().parents[2]
DETECTOR_CONFIG = ROOT.parent / 'K230/_Color_Blocks/config.py'
CORE = [(float(x), float(y)) for x in range(60, 121, 20)
        for y in range(90, 151, 20)]
WIDE = [(float(x), float(y)) for x in range(40, 141, 20)
        for y in range(70, 171, 20)]
OBSERVED = [(84.49, 113.06), (69.01, 121.57), (110.23, 119.17)]
EXTRA_MARGIN_PX = 8.0


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _project(points, transform, camera_matrix, distortion):
    camera = (transform @ np.column_stack((points, np.ones(len(points)))).T).T[:, :3]
    if np.any(camera[:, 2] <= 1):
        return None
    xy = camera[:, :2] / camera[:, 2, None]
    r2 = np.sum(xy * xy, axis=1)
    radial = 1 + distortion[0] * r2 + distortion[1] * r2 * r2
    return xy * radial[:, None] * np.diag(camera_matrix)[:2] + camera_matrix[:2, 2]


def _view_quality(joints, points, model, detector, color):
    q = np.asarray(joints, float)
    board_to_camera = np.linalg.inv(_camera_transform(q, model)) @ np.asarray(
        model['T_base_board'], float)
    k = np.asarray(model['camera_matrix'], float)
    dist = np.asarray(model['dist_coeffs'], float)
    skin = color == 'SKIN'
    region = detector['SKIN_DETECTION_ROI' if skin else 'DETECTION_ROI']
    border = detector['SKIN_ROI_BORDER_MARGIN' if skin else 'ROI_BORDER_MARGIN'] + 1
    left = region[0] + border + EXTRA_MARGIN_PX
    top = region[1] + border + EXTRA_MARGIN_PX
    right = region[0] + region[2] - border - EXTRA_MARGIN_PX
    bottom = region[1] + region[3] - border - EXTRA_MARGIN_PX
    masks = list(detector['ROBOT_EXCLUDE_REGIONS'])
    if skin:
        masks.extend(detector['SKIN_EXCLUDE_REGIONS'])
    visible = []
    margins = []
    tag_edges = []
    for x, y in points:
        corners = np.asarray([(x + dx, y + dy, z)
                              for dx in (-12.5, 12.5)
                              for dy in (-12.5, 12.5)
                              for z in (-25., 0.)])
        pixels = _project(corners, board_to_camera, k, dist)
        if pixels is None:
            visible.append(False)
            margins.append(float('-inf'))
            tag_edges.append(0.)
            continue
        low, high = pixels.min(axis=0), pixels.max(axis=0)
        margin = float(min(low[0] - left, right - high[0],
                           low[1] - top, bottom - high[1]))
        area = max(1., float(np.prod(high - low)))
        overlap = max((max(0., min(high[0], mx + mw) - max(low[0], mx)) *
                       max(0., min(high[1], my + mh) - max(low[1], my)) / area
                       for mx, my, mw, mh in masks), default=0.)
        tag = np.asarray([(x - 10, y - 10, -25.), (x + 10, y - 10, -25.),
                          (x + 10, y + 10, -25.), (x - 10, y + 10, -25.)])
        tag_pixels = _project(tag, board_to_camera, k, dist)
        edge = 0. if tag_pixels is None else min(
            float(np.linalg.norm(tag_pixels[(i + 1) % 4] - tag_pixels[i]))
            for i in range(4))
        visible.append(bool(margin > 0 and overlap < detector['EXCLUDE_OVERLAP_RATIO']))
        margins.append(margin)
        tag_edges.append(edge)
    return {'visible': visible, 'visible_count': int(sum(visible)),
            'total': len(points), 'minimum_margin_px': float(min(margins)),
            'minimum_tag_edge_px': float(min(tag_edges))}


def _candidate_grid():
    for j1 in range(-20, 21, 5):
        for j2 in range(-45, -14, 5):
            for j3 in range(125, 161, 5):
                yield (float(j1), float(j2), float(j3), 2.742609, 10., 0.)


def plan(color='YELLOW'):
    color = color.upper()
    if color not in ('YELLOW', 'SKIN'):
        raise ValueError('当前只比较 YELLOW 与 SKIN 的检测 ROI')
    model = json.loads(grasp.MODEL_PATH.read_text(encoding='utf-8'))
    detector = runpy.run_path(str(DETECTOR_CONFIG))
    profile = json.loads(grasp.OVERRIDE_PROFILE_PATH.read_text(encoding='utf-8'))
    board = np.asarray(model['T_base_board'], float)
    rows = []
    for q in _candidate_grid():
        core = _view_quality(q, CORE, model, detector, color)
        wide = _view_quality(q, WIDE, model, detector, color)
        observed = _view_quality(q, OBSERVED, model, detector, color)
        travel = float(np.abs(np.asarray(q) - grasp.RESTING_JOINTS_DEG).sum())
        score = (100 * core['visible_count'] + 10 * wide['visible_count'] +
                 40 * observed['visible_count'] +
                 max(-100., core['minimum_margin_px']) +
                 .5 * core['minimum_tag_edge_px'] - .15 * travel)
        rows.append({'joints_deg': q, 'core': core, 'wide': wide,
                     'observed': observed, 'resting_joint_travel_l1_deg': travel,
                     'score': float(score)})
    rows.sort(key=lambda row: row['score'], reverse=True)
    primary = None
    for row in rows[:30]:
        if color == 'YELLOW' and (
                row['core']['visible_count'] != len(CORE) or
                row['observed']['visible_count'] != len(OBSERVED) or
                row['core']['minimum_margin_px'] < 12 or
                row['observed']['minimum_margin_px'] < 20 or
                row['core']['minimum_tag_edge_px'] < 20):
            continue
        try:
            row['modeled_resting_path_clearance_mm'] = float(grasp._board_clear_path(
                grasp.RESTING_JOINTS_DEG, row['joints_deg'], profile, board, 50))
            primary = row
            break
        except grasp.GraspPreflightError:
            continue
    if primary is None:
        raise ValueError('候选观察位没有通过旧包络的数学路径检查')
    secondary = None
    best_gain = float('-inf')
    first = np.asarray(primary['wide']['visible'], bool)
    for row in rows:
        if row is primary:
            continue
        gain = int(np.sum(~first & np.asarray(row['wide']['visible'], bool)))
        if gain == 0:
            continue
        joint_change = float(np.abs(np.asarray(primary['joints_deg']) - row['joints_deg']).sum())
        objective = 1000 * gain + 10 * row['core']['visible_count'] - joint_change
        if objective <= best_gain:
            continue
        try:
            clearance = float(grasp._board_clear_path(
                primary['joints_deg'], row['joints_deg'], profile, board, 50))
        except grasp.GraspPreflightError:
            continue
        best_gain, secondary = objective, dict(row)
        secondary['modeled_primary_path_clearance_mm'] = clearance
        secondary['incremental_wide_cells'] = gain
    existing = []
    # Preserve the pre-deployment baseline for the comparison report, even
    # when the yellow primary has since been added to the active host route.
    baseline = (grasp.LEGACY_OBSERVATION_POSES if color == 'YELLOW'
                else grasp.LEGACY_SKIN_OBSERVATION_POSES)
    for q in baseline:
        existing.append({'joints_deg': list(q),
                         'core': _view_quality(q, CORE, model, detector, color),
                         'wide': _view_quality(q, WIDE, model, detector, color)})
    union = first.copy()
    if secondary is not None:
        union |= np.asarray(secondary['wide']['visible'], bool)
    return {'schema_version': 1, 'mode': 'front_camera_observation_proposal',
            'execution_allowed': False, 'actuation_enabled': False,
            'active_observation_route_changed': False,
            'color': color, 'front_core_board_xy_mm': CORE,
            'front_wide_board_xy_mm': WIDE,
            'real_sample_board_xy_mm': OBSERVED,
            'extra_roi_margin_px': EXTRA_MARGIN_PX,
            'yellow_primary_quality_gate': {
                'core_cells': len(CORE), 'real_samples': len(OBSERVED),
                'minimum_core_margin_after_extra_px': 12,
                'minimum_real_margin_after_extra_px': 20,
                'minimum_tag_edge_px': 20},
            'candidate_count': len(rows), 'primary': primary, 'secondary': secondary,
            'two_view_wide_coverage': int(np.sum(union)),
            'two_view_wide_total': len(WIDE),
            'existing_first_view': existing[0], 'existing_second_view': existing[1],
            'source_sha256': {str(path): _sha(path) for path in
                              (grasp.MODEL_PATH, DETECTOR_CONFIG, grasp.OVERRIDE_PROFILE_PATH)},
            'limitations': ['仅根据相机模型、检测 ROI 和旧包络近似计算；未实拍候选视角',
                            '旧包络未完成实物验收，数学净空不允许发送 MoveJ',
                            '当前关节反馈超限，不从当前姿态规划运动',
                            '未评估曝光、反光、实际夹爪遮挡和帧率']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--color', default='YELLOW', choices=['YELLOW', 'SKIN'])
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = plan(args.color)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('primary', result['primary']['joints_deg'],
          'core', result['primary']['core']['visible_count'], '/', len(CORE))
    print('two views wide', result['two_view_wide_coverage'], '/', len(WIDE))
    print('execution_allowed=False; saved=', args.output)


if __name__ == '__main__':
    main()
