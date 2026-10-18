"""Synthetic known geometry and rejection gates for the read-only preview."""
import copy
import json
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.grasp.pose6d_preview import build_preview, MODEL_PATH, _camera_transform
from tools.calibration.dummy_fk import forward_kinematics


def samples(height=50., yaw=30.):
    model = json.loads(MODEL_PATH.read_text(encoding='utf-8'))
    joints = np.array([-14.20397, 30.31912, 57.08011, 18.28041, 62.00521, -125.1773])
    board = np.array(model['T_base_board'])
    cube = np.eye(4)
    cube[:3, :3] = Rotation.from_euler('z', yaw, degrees=True).as_matrix() @ np.diag([1, -1, -1])
    cube[:3, 3] = [90, 110, -height - 12.5]
    camera = np.linalg.inv(_camera_transform(joints, model)) @ board @ cube
    result = []
    for frame in range(5):
        result.append({'vision_state': 'RUNNING', 'dummy_state': 'READY',
                       'pose_age_ms': 110, 'joint_window_ms': 20, 'joint_pose_skew_ms': 110,
                       'joints_deg': joints.tolist(),
                       'color_targets': [], 'pose': {'valid': True, 'state': 'FOUND',
                       'coordinate_frame': 'CAM', 'unit': 'mm', 'tag_id': 0,
                       'frame_id': frame + 1, 'ticks_ms': 1000 + frame*100,
                       'reproj_err_px': .2, 'ambiguity_ratio': 4., 'T_camera_cube': camera.tolist()}})
    return result, board, cube, joints


def test_known_height_rotation_and_single_tcp_offset():
    rows, board, cube, joints = samples()
    report = build_preview(rows)
    assert report['preview_valid'], report
    assert np.allclose(report['T_base_cube'], board @ cube)
    assert report['top_height_mm'] == pytest.approx(75)
    assert report['bottom_center_height_mm'] == pytest.approx(50)
    assert report['estimated_support_height_mm'] == pytest.approx(50)
    assert report['tilt_deg'] == pytest.approx(0, abs=1e-5)
    assert sorted(c['closing_yaw_board_deg_mod180'] for c in report['candidates']) == pytest.approx([30, 120])
    top = (board @ np.array([90, 110, -75, 1]))[:3]
    assert np.allclose(report['pregrasp_base_mm'], top - 60*board[:3, 2])
    tool = np.array(forward_kinematics(joints)['T_base_tcp'])[:3, :3]
    flange = report['tcp_reference']['firmware_origin_base_mm']
    assert np.allclose(flange + tool @ [0, 0, 125], report['proposed_grasp_center_base_mm'])
    assert report['execution_allowed'] is False
    assert report['legacy_comparison']['available'] is False
    for candidate in report['candidates']:
        assert np.linalg.det(np.array(candidate['T_base_grasp_frame'])[:3, :3]) == pytest.approx(1)


@pytest.mark.parametrize('field,value', [('pose_age_ms', 251), ('pose_age_ms', -1),
    ('joint_window_ms', 251), ('joint_pose_skew_ms', 251), ('pose_age_ms', float('nan'))])
def test_rejects_stale_or_invalid_timing(field, value):
    rows, *_ = samples()
    rows[0][field] = value
    assert build_preview(rows)['preview_valid'] is False


@pytest.mark.parametrize('field,value', [('state', 'HOLD'), ('valid', False),
    ('state', 'AMBIG'), ('ambiguity_ratio', 1.9), ('reproj_err_px', 2.1),
    ('tag_id', 1), ('unit', 'm'), ('coordinate_frame', 'BASE')])
def test_rejects_bad_pose(field, value):
    rows, *_ = samples()
    rows[2]['pose'][field] = value
    assert build_preview(rows)['preview_valid'] is False


def test_rejects_duplicate_frames_motion_and_reflection():
    rows, *_ = samples()
    rows[1]['pose']['frame_id'] = rows[0]['pose']['frame_id']
    assert not build_preview(rows)['preview_valid']
    rows, *_ = samples()
    rows[-1]['joints_deg'][0] += .2
    assert not build_preview(rows)['preview_valid']
    rows, *_ = samples()
    rows[-1]['pose']['T_camera_cube'][0][3] += 4
    assert not build_preview(rows)['preview_valid']
    rows, *_ = samples()
    for row in rows[-1]['pose']['T_camera_cube'][:3]:
        row[0] *= -1
    assert not build_preview(rows)['preview_valid']


def test_replay_does_not_mutate_input():
    rows, *_ = samples()
    before = copy.deepcopy(rows)
    build_preview(rows)
    assert rows == before
