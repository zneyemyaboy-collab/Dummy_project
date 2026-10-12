"""Independent geometry and rejection checks for the read-only diagnostic."""
import itertools
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.grasp.diagnose_pose6d_height import analyze, heights


@pytest.mark.parametrize('support', [0, 25, 50, 100])
def test_known_level_cube_height(support):
    transform = np.diag([1., -1., -1., 1.])
    transform[:3, 3] = [50, 80, -support - 12.5]
    result = heights(transform)
    assert result['top_center_mm'] == pytest.approx(support + 25)
    assert result['bottom_center_mm'] == pytest.approx(support)
    assert result['lowest_corner_mm'] == pytest.approx(support)
    assert result['tilt_deg'] == pytest.approx(0)


def test_tilted_envelope_matches_explicit_eight_corners():
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler('xyz', [163, 12, 34], degrees=True).as_matrix()
    transform[:3, 3] = [20, 80, -30]
    corner_heights = [-(transform @ [x, y, z, 1])[2]
                      for x, y, z in itertools.product([-12.5, 12.5], repeat=3)]
    result = heights(transform)
    assert result['lowest_corner_mm'] == pytest.approx(min(corner_heights))
    assert result['lowest_corner_mm'] < result['bottom_center_mm']


def test_missing_cube_and_moving_arm_are_rejected(tmp_path, monkeypatch):
    joints = {'before': [0] * 6, 'after': [0] * 6}
    (tmp_path / 'joints.json').write_text(json.dumps(joints))
    frame = tmp_path / 'heightrepeat_test.pgm'
    # Isolate the pose/joint gates from OpenCV's Windows Unicode path support.
    frame.touch()
    monkeypatch.setattr(cv2, 'imread', lambda *args: np.tile(
        np.arange(400, dtype=np.uint8), (240, 1)))
    frame.with_suffix('.json').write_text(json.dumps({'pose': {'state': 'LOST', 'valid': False}}))
    with pytest.raises(ValueError, match='No valid same-frame cube pose'):
        analyze(tmp_path)
    joints['after'][0] = 1
    (tmp_path / 'joints.json').write_text(json.dumps(joints))
    with pytest.raises(ValueError, match='Joint feedback changed'):
        analyze(tmp_path)
