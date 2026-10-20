"""Replay real same-frame evidence and verify failure gates stay closed."""
import hashlib
import json
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.grasp import pose6d_board_preview as preview
from tools.grasp.diagnose_pose6d_height import MODEL_PATH, INTRINSICS, BOARD
from cli.command import CommandParser, GRASP6D, INVALID

SOURCE = ROOT / 'calibration_data/cube_pose/height_diagnosis_clear_cube_20261009'
OCCLUDED_SOURCE = ROOT / 'calibration_data/grasp_runs/pose6d/20261010T180205Z_23a2113c'


@pytest.fixture
def evidence(tmp_path, monkeypatch):
    for path in SOURCE.glob('heightrepeat_*'):
        if path.suffix in ('.pgm', '.json'):
            shutil.copy2(path, tmp_path / path.name)
    shutil.copy2(SOURCE / 'joints.json', tmp_path / 'joints.json')
    # OpenCV's Windows imread does not always accept Unicode pytest temp paths.
    monkeypatch.setattr(cv2, 'imread', lambda path, flags=cv2.IMREAD_COLOR:
                        cv2.imdecode(np.frombuffer(Path(path).read_bytes(), dtype=np.uint8), flags))
    return tmp_path


def test_real_frames_generate_paper_relative_preview(evidence):
    report = preview.build_board_preview(evidence)
    assert report['preview_valid'], report['block_reasons']
    assert not report['execution_allowed'] and not report['actuation_enabled']
    assert report['deployment_provenance'] == 'missing_offline_only'
    assert report['eligible_for_live_preview'] is False
    assert -1.6 < report['bottom_center_height_mm'] < -.8
    assert all(row['coverage']['rows'] >= 3 and row['coverage']['columns'] >= 3
               and row['coverage']['spatial_holdout']['heldout_rms_max_px'] <= .75
               for row in report['frames'])
    assert len(report['geometry']['candidates']) == 2


def test_single_partially_occluded_paper_tag_is_bounded_and_reported():
    report = preview.build_board_preview(OCCLUDED_SOURCE)
    assert report['preview_valid'], report['block_reasons']
    assert report['deployment_provenance'] == 'verified_capture_manifest'
    assert not report['execution_allowed']
    assert all(row['coverage']['excluded_marker_ids'] == [13] and
               row['coverage']['retained_marker_count'] == 12 and
               row['coverage']['spatial_holdout']['heldout_rms_max_px'] <= .75 and
               row['coverage']['full_vs_retained_pose_delta_mm'] < .05
               for row in report['frames'])


def test_capture_manifest_binding_and_tamper_rejection(evidence):
    paths = [evidence / 'joints.json'] + [p for image in sorted(evidence.glob('*.pgm'))
                                         for p in (image, image.with_suffix('.json'))]
    manifest = {'schema_version': 1, 'status': 'complete',
                'files': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                'deployment_sha256': {name: hashlib.sha256((preview.GEOMETRY_PATH if name == 'vision_geometry.py'
                                                            else ROOT/'canmv'/name).read_bytes()).hexdigest()
                                      for name in ('cube_pose_config.py','vision_geometry.py',
                                                   'cube_pose_runtime.py','marker_pose.py')},
                'calibration_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                       for p in (MODEL_PATH, INTRINSICS, BOARD)},
                'runtime_configuration': {
                    'marker_size_mm': preview.cfg.MARKER_SIZE_MM,
                    'cube_size_mm': preview.cfg.CUBE_SIZE_MM,
                    'tag_family': preview.cfg.TAG_FAMILY, 'tag_id': preview.cfg.TAG_ID,
                    'marker_face': preview.cfg.MARKER_FACE,
                    'marker_offset_mm': list(preview.cfg.MARKER_OFFSET_MM),
                    'marker_inplane_rot_deg': preview.cfg.MARKER_INPLANE_ROT_DEG,
                    'corner_order': list(preview.cfg.CORNER_ORDER),
                    'image': [400, 240, True],
                    'camera_matrix': json.loads(MODEL_PATH.read_text())['camera_matrix'],
                    'dist_coeffs': json.loads(MODEL_PATH.read_text())['dist_coeffs']}}
    (evidence/'capture_manifest.json').write_text(json.dumps(manifest))
    ok = preview.build_board_preview(evidence)
    assert ok['preview_valid'] and ok['eligible_for_live_preview']
    assert not ok['execution_allowed']
    metadata = sorted(evidence.glob('heightrepeat_*.json'))[0]
    metadata.write_bytes(metadata.read_bytes() + b' ')
    refused = preview.build_board_preview(evidence)
    assert not refused['preview_valid']
    assert any('哈希不匹配' in x for x in refused['block_reasons'])
    assert not refused['execution_allowed']


def test_cross_frame_mismatch_and_motion_are_rejected(evidence):
    metadata = sorted(evidence.glob('heightrepeat_*.json'))[1]
    value = json.loads(metadata.read_text())
    value['pose']['frame_id'] = value['frame_id'] + 1
    metadata.write_text(json.dumps(value))
    rejected = preview.build_board_preview(evidence)
    assert not rejected['preview_valid'] and not rejected['execution_allowed']
    assert any('帧号' in x for x in rejected['block_reasons'])
    shutil.copy2(SOURCE / metadata.name, metadata)
    joints = evidence / 'joints.json'
    value = json.loads(joints.read_text())
    value['after'][0] += 1
    joints.write_text(json.dumps(value))
    rejected = preview.build_board_preview(evidence)
    assert not rejected['preview_valid'] and not rejected['execution_allowed']
    assert any('Joint feedback changed' in x for x in rejected['block_reasons'])


def test_cli_exposes_only_read_only_pose6d_commands():
    parser = CommandParser()
    assert parser.parse('grasp6d preview').action == GRASP6D
    assert parser.parse('grasp6d status').action == GRASP6D
    for command in ('grasp6d execute', 'grasp6d override', 'grasp6d', 'grasp6d preview yellow'):
        assert parser.parse(command).action == INVALID
