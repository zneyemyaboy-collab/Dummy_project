"""Verify three distinct real placements without enabling motion."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.grasp.validate_pose6d_positions import validate_positions
from tools.grasp.pose6d_ik_diagnostic import diagnose


FIRST = ROOT / 'calibration_data/cube_pose/height_diagnosis_clear_cube_20261009'
SECOND = ROOT / 'calibration_data/grasp_runs/pose6d/20261010T175744Z_711db076'
THIRD = ROOT / 'calibration_data/grasp_runs/pose6d/20261010T181021Z_e5e1f4ca'


def test_three_distinct_paper_positions_pass_relative_diagnostic():
    report = validate_positions([FIRST, SECOND, THIRD])
    assert report['physical_positions_verified'], report['block_reasons']
    assert report['largest_triangle_area_mm2'] > 100
    assert report['paper_relative_bottom_center_mm']['span'] < 2
    assert report['paper_camera_between_positions']['position_span_mm'] < 2
    assert report['execution_allowed'] is False


def test_repeated_exposure_is_not_a_new_physical_position():
    report = validate_positions([FIRST, SECOND, SECOND])
    assert report['physical_positions_verified'] is False
    assert report['execution_allowed'] is False
    assert any('三个相隔至少 10 mm' in reason for reason in report['block_reasons'])


def test_xyz_ik_diagnostic_never_approves_motion():
    preview = THIRD / 'board_preview.json'
    result = diagnose(preview)
    assert result['points']['grasp_center']['xyz_position_ik_found']
    assert result['points']['pregrasp']['xyz_position_ik_found']
    assert result['current_joint_out_of_range'] == [2, 3]
    assert result['tcp_status'] == 'blocked_after_second_table_contact'
    assert result['execution_allowed'] is False
    assert result['orientation_accepted'] is False
    assert result['collision_accepted'] is False
