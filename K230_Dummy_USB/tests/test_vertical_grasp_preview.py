"""The orientation preview must solve the tool-axis geometry and stay inert."""
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics
from tools.grasp.vertical_grasp_preview import preview, solve_min_tilt


def test_known_fk_pose_can_be_recovered_with_zero_tilt():
    seed = np.array([0., 50., 100., 0., 60.])
    fk = forward_kinematics([*seed, 0.])
    rotation = np.asarray(fk["rotation_matrix"])
    offset = np.array([0., 0., 125.])
    center = np.asarray(fk["position_mm"]) + rotation @ offset
    result = solve_min_tilt(center, rotation[:, 2], offset, seeds=[seed])
    assert result["xyz_reached_under_assumption"]
    assert result["position_error_mm"] < 1e-4
    assert result["tilt_from_paper_normal_deg"] < 1e-3


def test_front_vertical_grasp_preview_remains_read_only_and_geometric():
    report = preview()
    assert report["execution_allowed"] is False
    assert report["actuation_enabled"] is False
    assert report["active_grasp_or_observation_route_changed"] is False
    assert report["physical_motion_tested"] is False
    assert report["tcp_status"] == "blocked_after_second_table_contact"

    candidates = {tuple(item["board_xy_mm"]): item
                  for item in report["nominal_25mm_cube_candidate_positions"]}
    middle = candidates[(50., 120.)]
    assert middle["primary_observation_projected_visible"] is True
    assert middle["primary_observation_margin_px"] > 20
    assert middle["points"]["grasp_center_1mm_above_top"]["tilt_from_paper_normal_deg"] < 12
    assert (candidates[(40., 120.)]["points"]["grasp_center_1mm_above_top"]
            ["tilt_from_paper_normal_deg"] <
            middle["points"]["grasp_center_1mm_above_top"]["tilt_from_paper_normal_deg"])

    path = report["candidate_40_120_straight_descent_geometry"]
    assert path["movej_or_collision_path_accepted"] is False
    assert len(path["waypoints"]) == 13
    assert all(row["xyz_reached_under_assumption"] and
               row["position_error_mm"] <= 0.25 and
               row["minimum_joint_margin_deg"] >= 4.99
               for row in path["waypoints"])
    assert path["maximum_joint_interpolation_midpoint_deviation_mm"] < 0.1
