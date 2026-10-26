"""Offline workflow tests. Simulated geometry does not certify the real arm."""
import ast
import copy
import io
import json
import pathlib
import runpy
import sys
import tempfile
import time
import unittest
from unittest.mock import patch, MagicMock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from cli.command import CommandParser, GRASP, INVALID, help_text
from cli.main import DummyCli, SerialConnection
from tools.grasp import auto_grasp as ag
from tools.grasp.cube_localization import fit_cube, CubeLocalizationError, _camera_transform
from tools.calibration.dummy_fk import forward_kinematics

RUN = ROOT / "calibration_data/recalibration_20261005/resume_20261005/second_grasp"
REFERENCE = json.loads((RUN / "second_grasp_plan.json").read_text(encoding="utf-8"))
IMAGE_JOINTS = REFERENCE["image_joints_deg"]
NO_VERIFICATION_VIEWS = {"source_view": None, "source_unavailable_reasons": [],
                         "destination_view": None, "destination_baseline_view": None,
                         "destination_unavailable_reasons": []}


def target(color="YELLOW"):
    return {"color": color, "track_id": 1, "bounding_box": [198, 95, 47, 62],
            "scene_objects": [],
            "cx": 221, "cy": 124, "stable_state": "TRACK", "fresh": True,
            "eligible_for_selection": True, "is_partial": False, "quality_verified": True,
            "strict_window": {"accepted_frames": 6, "pixel_span": [1, 1],
                              "bbox_span": [1, 1, 1, 1], "joint_span_deg": .001},
            "geometry": {"joints_deg": IMAGE_JOINTS, "pose_quality_valid": True,
                         "inside_board": True, "surface_height_prior_mm": 25.0}}


class SimulatedRunner(ag.GraspRunner):
    def __init__(self):
        super().__init__(object(), emit=lambda _: None)
        self.q = np.array(IMAGE_JOINTS)
        self.calls = []

    def value(self, expression, timeout=20):
        self.calls.append(expression)
        if ".move_j(" in expression:
            self.q = np.array(ast.literal_eval("(" + expression.split(".move_j(")[1]))
            return True
        if ".state" in expression:
            return "READY"
        if "listdir" in expression:
            return []
        if "local_gripper" in expression:
            return {"last_cli_pulse_us": 1100 if "1100" in expression else 2000, "pwm_active": True}
        if ".resting()" in expression:
            return None  # Firmware endpoint is void after a successful ACK.
        return True

    def start_vision(self, color):
        self.calls.append("start_vision:" + color)


class AutoGraspTests(unittest.TestCase):
    def test_joint_preflight_reports_exact_axis_value_and_limit(self):
        feedback = [-3.538406, -78.08236, 180.68, 0.0, 0.0, 0.0]
        with patch.object(ag, "_value", return_value=feedback), \
                self.assertRaises(ag.GraspPreflightError) as caught:
            ag._joints(object())
        message = str(caught.exception)
        self.assertIn("J2=-78.082° < 下限 -75.000°", message)
        self.assertIn("J3=180.680° > 上限 180.000°", message)
        self.assertIn("六轴角度=[-3.538, -78.082, 180.680", message)

    def test_joint_preflight_distinguishes_shape_and_nonfinite_feedback(self):
        with patch.object(ag, "_value", return_value=[0.0] * 5), \
                self.assertRaisesRegex(ag.GraspPreflightError, "维度无效"):
            ag._joints(object())
        with patch.object(ag, "_value", return_value=[0.0, float("nan"), 35.0, 0.0, 0.0, 0.0]), \
                self.assertRaisesRegex(ag.GraspPreflightError, "J2=nan"):
            ag._joints(object())

    def test_resting_feedback_small_overshoot_is_clamped_only_at_rest(self):
        j5 = float(ag.RESTING_JOINTS_DEG[4])        # 固件 resting 的实际 J5（10-22 起 −7.2°）
        near_rest = [0.001, -75.13, 180.028, 0.002, j5, 0.07]
        with patch.object(ag, "_value", return_value=near_rest):
            accepted = ag._joints(object())
        self.assertEqual(accepted[1], -75.0)
        self.assertEqual(accepted[2], 180.0)
        # The J4 zero offset can be about 7 deg; the clamp ignores J4.
        with patch.object(ag, "_value", return_value=[0.001, -75.13, 180.028, 6.82, j5, 0.07]):
            self.assertEqual(ag._joints(object())[1], -75.0)
        with patch.object(ag, "_value", return_value=[0.145, -74.902, 180.002,
                                                   0, j5, 0.492]):
            accepted = ag._joints(object())
        self.assertEqual(accepted[2], 180.0)
        self.assertAlmostEqual(accepted[5], .492)
        with patch.object(ag, "_value", return_value=[0, -75.26, 180, 0, 0, 0]), \
                self.assertRaisesRegex(ag.GraspPreflightError, "J2=-75.260"):
            ag._joints(object())
        # J1 / J6 转开不影响 J2/J3 的限位越界量（10-24 20:00 实机：J1 点到 1.5° 停在休息位，读 J2 −75.13°）
        with patch.object(ag, "_value", return_value=[1.5, -75.126, 180.002, 0.003, j5 + .073, .028]):
            self.assertEqual(ag._joints(object())[1], -75.0)
        with patch.object(ag, "_value", return_value=[10, -75.13, 180.028, 0, j5, 30]):
            self.assertEqual(ag._joints(object())[2], 180.0)
        # J5 不在休息位（相机俯仰变了）：仍按超限中止
        with patch.object(ag, "_value", return_value=[0, -75.13, 180.028, 0, j5 + 10, 0]), \
                self.assertRaisesRegex(ag.GraspPreflightError, "J2=-75.130"):
            ag._joints(object())

    def test_grasp_resting_is_the_firmware_resting_pose(self):
        sys.path.insert(0, str(ROOT / "canmv"))
        from dummy_robot import JOINT_ZERO_OFFSETS_DEG, KINEMATIC_REST_OFFSETS_DEG
        firmware_rest = np.add(KINEMATIC_REST_OFFSETS_DEG, JOINT_ZERO_OFFSETS_DEG)
        self.assertTrue(np.allclose(ag.RESTING_JOINTS_DEG, firmware_rest))

    def test_parser_colors_help_completion_and_rejection(self):
        parser = CommandParser()
        for color in ag.COLORS:
            self.assertEqual(parser.parse("grasp " + color.lower()).payload, "execute " + color)
            self.assertEqual(parser.parse("grasp preview " + color.lower()).payload, "preview " + color)
        self.assertEqual(parser.parse("grasp 黄色").action, GRASP)
        self.assertEqual(parser.parse("grasp 黄色").payload, "execute YELLOW")
        placed = parser.parse("grasp override 黄色 -8 45 85 2.74 10 0")
        self.assertEqual(
            placed.payload,
            "override YELLOW -8.000000 45.000000 85.000000 2.740000 10.000000 0.000000")
        self.assertEqual(parser.parse("grasp override 黄色").action, INVALID)
        self.assertEqual(parser.parse("grasp status").payload, "status")
        for bad in ("grasp", "grasp any", "grasp yellow execute", "grasp preview",
                    "grasp override yellow", "grasp override yellow nan 10 80 0 0 0",
                    "grasp override yellow 0 -76 100 0 0 0",
                    "grasp __import__('os')"):
            self.assertEqual(parser.parse(bad).action, INVALID)
        self.assertIn("视觉伺服斜向接近", help_text("grasp yellow"))
        self.assertIn("yellow", parser.complete("grasp preview y", 15).options)
        self.assertIn("yellow", parser.complete("grasp override y", 16).options)

    def test_second_real_image_fit_matches_successful_manual_localization(self):
        fit = fit_cube(target(), IMAGE_JOINTS)
        error = np.linalg.norm(np.array(fit["board_top_center_mm"]) -
                               REFERENCE["cube_top_center_board_mm"])
        self.assertLess(error, 1.0)
        self.assertLess(fit["bbox_residual_px"], 2.0)
        self.assertLess(abs(fit["top_center_pixel"][1] - 115), 1.0)

    def test_yellow_color_silhouette_inset_recovers_stable_board_target(self):
        # Six identical live boxes failed the full 25 mm silhouette at 4.82 px.
        # The LAB-visible yellow footprint is about 24 mm, while the physical
        # cube and board containment remain 25 mm.
        item = dict(target(), bounding_box=[278, 90, 37, 50])
        joints = [0, -75, 180, 0, 0, 0]
        fit = fit_cube(item, joints)
        self.assertAlmostEqual(fit["nominal_bbox_residual_px"], 4.8247, places=2)
        self.assertLess(fit["bbox_residual_px"], 3.0)
        self.assertEqual(fit["visible_silhouette_side_mm"], 24.0)
        self.assertEqual(fit["cube_size_mm"], 25.0)
        self.assertLess(np.linalg.norm(np.asarray(fit["board_top_center_mm"][:2]) -
                                       [129.36, 202.08]), 1.0)
        with self.assertRaises(CubeLocalizationError):
            fit_cube(dict(item, color="BLUE"), joints)
        with self.assertRaises(CubeLocalizationError):
            fit_cube(dict(item, bounding_box=[279, 66, 39, 45]), joints)

    def test_three_stable_red_live_failures_fit_visible_inset_without_relaxing_limit(self):
        names = (
            "grasp_02d3c91689074ef4a1b11640a6a52527.json",
            "grasp_56a7eef372464b498788350fbd88f59b.json",
            "grasp_b7a88e7799d248b79a6907ad0fc3a59c.json",
        )
        for name in names:
            with self.subTest(name=name):
                record = json.loads((ROOT / "calibration_data/grasp_runs/cli" / name)
                                    .read_text(encoding="utf-8"))
                item = record["vision_target_at_failure"]
                joints = item["geometry"]["joints_deg"]
                fit = fit_cube(item, joints)
                self.assertEqual(fit["cube_size_mm"], 25.0)
                self.assertEqual(fit["visible_silhouette_side_mm"], 23.0)
                self.assertGreater(fit["nominal_bbox_residual_px"], 3.0)
                self.assertLessEqual(fit["bbox_residual_px"], 3.0)
                self.assertLess(np.linalg.norm(
                    np.asarray(fit["board_top_center_mm"][:2]) -
                    np.asarray(item["geometry"]["board_surface_mm"][:2])), 25.0)
                obstacle = {"color": "RED", "bounding_box": item["bounding_box"],
                            "strict": True}
                self.assertEqual(fit_cube(obstacle, joints)[
                    "visible_silhouette_side_mm"], 23.0)
                with self.assertRaises(CubeLocalizationError):
                    fit_cube(dict(obstacle, strict=False), joints)
                for bad in (dict(item, is_partial=True),
                            dict(item, strict_window={"accepted_frames": 2}),
                            dict(item, source="other")):
                    with self.assertRaises(CubeLocalizationError):
                        fit_cube(bad, joints)

    def test_red_nominal_fit_and_bad_shape_keep_their_original_decisions(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_e672547fc4834de2b64c43a6b05e8814.json")
                            .read_text(encoding="utf-8"))
        item = record["target"]
        fit = fit_cube(item, item["geometry"]["joints_deg"])
        self.assertEqual(fit["visible_silhouette_side_mm"], 25.0)
        bad = dict(item, bounding_box=[279, 66, 39, 45], strict=True)
        with self.assertRaises(CubeLocalizationError):
            fit_cube(bad, item["geometry"]["joints_deg"])

    def test_bad_and_clipped_silhouettes_rejected(self):
        for box in ([0, 50, 40, 40], [40, 40, 4, 6], [40, 40, float("nan"), 40],
                    [100, 40, 180, 160]):
            with self.subTest(box=box), self.assertRaises(CubeLocalizationError):
                fit_cube(dict(target(), bounding_box=box), IMAGE_JOINTS)

    def test_adjacent_tabletop_cube_is_located_but_requires_explicit_override(self):
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        q = next(pose for pose in ag.LEGACY_OBSERVATION_POSES
                 if pose[:3] == (0., -20., 150.))
        x, y = -10.0, 110.0
        corners = np.asarray([[x + dx, y + dy, z, 1.0]
                              for dx in (-12.5, 12.5)
                              for dy in (-12.5, 12.5)
                              for z in (-25.0, 0.0)]).T
        camera = (np.linalg.inv(_camera_transform(np.asarray(q), model)) @
                  np.asarray(model["T_base_board"]) @ corners).T[:, :3]
        normalized = camera[:, :2] / camera[:, 2, None]
        radius2 = np.sum(normalized ** 2, axis=1)
        k1, k2 = model["dist_coeffs"][:2]
        pixels = normalized * (1 + k1 * radius2 + k2 * radius2 ** 2)[:, None]
        intrinsics = np.asarray(model["camera_matrix"])
        pixels = pixels * np.diag(intrinsics)[:2] + [intrinsics[0, 2], intrinsics[1, 2]]
        low, high = pixels.min(axis=0), pixels.max(axis=0)
        item = target()
        item["bounding_box"] = [low[0], low[1], high[0] - low[0], high[1] - low[1]]
        item["geometry"] = dict(item["geometry"], joints_deg=q, inside_board=False)
        with patch.object(ag, "_value", return_value=item):
            self.assertIsNotNone(ag._collect(object(), "YELLOW"))
        fit = fit_cube(item, q)
        self.assertFalse(fit["footprint_inside_board"])
        self.assertLess(np.linalg.norm(np.asarray(fit["board_top_center_mm"][:2]) - [x, y]), .1)
        ag._require_outside_board_override(fit, False, None)
        with self.assertRaisesRegex(ag.GraspPreflightError, "显式 grasp override"):
            ag._require_outside_board_override(fit, True, {})
        profile = ag.require_operator_override_evidence()
        ag._require_outside_board_override(fit, True, profile)
        item["geometry"].update(board_surface_mm=fit["board_top_center_mm"],
                                base_mm=fit["base_top_center_mm"])
        targets, plan = ag.make_plan(item, np.asarray(q))
        self.assertGreater(ag.validate_collision_path(
            plan, targets, q, profile)["minimum_tool_board_clearance_mm"], 0)
        item["geometry"]["board_surface_mm"] = [-25.0, y, -25.0]
        with self.assertRaisesRegex(ag.GraspPreflightError, "桌面扩展工作区"):
            ag.build_grasp_targets(item)

    def test_cube_center_on_paper_with_footprint_over_edge_uses_tabletop_fit(self):
        record = json.loads((ROOT / "calibration_data/grasp_runs/cli" /
                             "grasp_3cf6595f69ef4e96884a3e71c6e7aa7a.json")
                            .read_text(encoding="utf-8"))
        item = record["vision_target_at_failure"]
        joints = item["geometry"]["joints_deg"]
        self.assertTrue(item["geometry"]["inside_board"])
        with self.assertRaises(CubeLocalizationError):
            fit_cube(item, joints)
        fit = fit_cube(item, joints, allow_adjacent_tabletop=True)
        self.assertLess(fit["bbox_residual_px"], 1.0)
        self.assertFalse(fit["footprint_inside_board"])
        self.assertGreater(fit["board_top_center_mm"][1], 207.5)
        with self.assertRaisesRegex(ag.GraspPreflightError, "显式 grasp override"):
            ag._require_outside_board_override(fit, True, {})
        ag._require_outside_board_override(fit, True,
                                            ag.require_operator_override_evidence())

    def test_front_tabletop_strip_uses_calibrated_plane_and_stays_bounded(self):
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        # A photographed view from the pre-2026-10-14 route; this test covers the
        # tabletop-strip fit and planning, not the active observation route.
        q = (-10., -35., 150., 2.742609, 10., 0.)
        center = [60.0, 245.0]
        corners = np.asarray([[center[0] + dx, center[1] + dy, z, 1.0]
                              for dx in (-12.5, 12.5)
                              for dy in (-12.5, 12.5)
                              for z in (-25.0, 0.0)]).T
        camera = (np.linalg.inv(_camera_transform(np.asarray(q), model)) @
                  np.asarray(model["T_base_board"]) @ corners).T[:, :3]
        normalized = camera[:, :2] / camera[:, 2, None]
        radius2 = np.sum(normalized ** 2, axis=1)
        k1, k2 = model["dist_coeffs"][:2]
        pixels = normalized * (1 + k1 * radius2 + k2 * radius2 ** 2)[:, None]
        intrinsics = np.asarray(model["camera_matrix"])
        pixels = pixels * np.diag(intrinsics)[:2] + [intrinsics[0, 2], intrinsics[1, 2]]
        low, high = pixels.min(axis=0), pixels.max(axis=0)
        item = target()
        item["bounding_box"] = [low[0], low[1], high[0] - low[0], high[1] - low[1]]
        item["geometry"] = dict(item["geometry"], joints_deg=q, inside_board=False)
        fit = fit_cube(item, q)
        self.assertFalse(fit["footprint_inside_board"])
        self.assertLess(np.linalg.norm(np.asarray(fit["board_top_center_mm"][:2]) - center), .1)
        self.assertEqual(fit["tabletop_bounds_board_mm"], [-30.0, 212.0, -30.0, 270.0])
        item["geometry"].update(board_surface_mm=fit["board_top_center_mm"],
                                base_mm=fit["base_top_center_mm"])
        targets, plan = ag.make_plan(item, np.asarray(q))
        clearance = ag.validate_collision_path(
            plan, targets, q, ag.require_operator_override_evidence())
        self.assertGreater(clearance["minimum_tool_board_clearance_mm"], 0)
        item["geometry"]["board_surface_mm"] = [60.0, 260.0, -25.0]
        with self.assertRaisesRegex(ag.GraspPreflightError, "桌面扩展工作区"):
            ag.build_grasp_targets(item)

    def test_wrong_color_stale_partial_and_unstable_targets_rejected(self):
        variants = [dict(target(), color="BLUE"), dict(target(), fresh=False),
                    dict(target(), is_partial=True), dict(target(), stable_state="RECOVER")]
        bad = target(); bad["strict_window"]["bbox_span"] = [0, 0, 5, 1]; variants.append(bad)
        for value in variants:
            with patch.object(ag, "_value", return_value=value), self.assertRaises(ag.GraspPreflightError):
                ag._collect(object(), "YELLOW")

    def test_short_observation_window_still_requires_six_strict_frames(self):
        with patch.object(ag, "_value", return_value=target()) as remote:
            self.assertIsNotNone(ag._collect(object(), "YELLOW", 2500))
        self.assertIn("collect(6,2500,color='YELLOW')", remote.call_args.args[1])
        incomplete = target()
        incomplete["strict_window"]["accepted_frames"] = 5
        with patch.object(ag, "_value", return_value=incomplete), \
                self.assertRaisesRegex(ag.GraspPreflightError, "多帧目标锁"):
            ag._collect(object(), "YELLOW", 2500)

    def test_blocked_evidence_prevents_even_opening_uart(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(ag, "BOARD_ALIGNMENT_HOLD_PATH",
                             pathlib.Path(directory) / "no_hold.json"):
            with patch("serial.Serial") as serial:
                with self.assertRaises(ag.GraspPreflightError):
                    ag.run("DO_NOT_OPEN", "YELLOW", execute=True)
                serial.assert_not_called()
            state = ag.execution_status()
            self.assertFalse(state["execution_allowed"])
            self.assertGreaterEqual(len(state["block_reasons"]), 2)
            self.assertTrue(state["operator_override_available"])

    def test_live_board_alignment_hold_blocks_override_before_uart(self):
        with tempfile.TemporaryDirectory() as directory:
            hold_path = pathlib.Path(directory) / "hold.json"
            hold_path.write_text(json.dumps({"active": True,
                                             "reason": "标签角点与活动标定不符"}),
                                 encoding="utf-8")
            with patch.object(ag, "BOARD_ALIGNMENT_HOLD_PATH", hold_path), \
                    patch("serial.Serial") as serial:
                with self.assertRaisesRegex(ag.GraspPreflightError,
                                            "纸面定位复核未通过"):
                    ag.run("DO_NOT_OPEN", "BLUE", execute=True,
                           operator_override=True,
                           place_joints_deg=[0, -75, 180, 0, 0, 0])
                serial.assert_not_called()
                state = ag.execution_status()
                self.assertFalse(state["operator_override_available"])

    def test_operator_override_is_explicit_and_does_not_change_saved_acceptance(self):
        profile = ag.require_operator_override_evidence()
        self.assertTrue(profile["_host_operator_override"])
        self.assertTrue(profile["measured"])  # Transient compatibility for geometry checks.
        saved = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        self.assertFalse(saved["measured"])
        self.assertEqual(saved["evidence_level"], "operator_override_unverified_full_envelope")
        with patch("serial.Serial") as serial:
            with self.assertRaises(ag.GraspPreflightError):
                ag.run("DO_NOT_OPEN", "YELLOW", execute=True)
            serial.assert_not_called()

    def test_validated_observation_to_pregrasp_uses_one_direct_move(self):
        runner = SimulatedRunner()
        runner.q = np.array(ag.OBSERVATION_POSES[0], dtype=float)
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli/"
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        pregrasp = observed["plan"]["pregrasp"]["joints_deg"]
        profile = ag.require_operator_override_evidence()
        checked = ag.validate_collision_path(observed["plan"], observed["targets"],
                                             runner.q, profile)
        self.assertGreater(checked["minimum_tool_board_clearance_mm"], 10.0)
        with patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            with self.assertRaisesRegex(ag.GraspPreflightError, "接近悬停位：J2.*超过 50.0"):
                runner.move(pregrasp, 4, "接近悬停位")
            self.assertEqual(runner.motion_count, 0)
            runner.move(pregrasp, 4, "接近悬停位", max_joint_delta_deg=110.0,
                        max_j2_delta_deg=140.0)
        self.assertEqual(runner.motion_count, 1)
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 1)

    def test_large_move_raises_j2_and_j3_thresholds_to_140(self):
        runner = SimulatedRunner()
        runner.q = np.array([-8, -50, 150, 1, 12, 0], dtype=float)
        with patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            runner.move([-8, 90, 150, 1, 12, 0], 4, "J2大角度测试",
                        max_joint_delta_deg=110.0, max_j2_delta_deg=140.0)
            runner.q = np.array([-8, -51, 150, 1, 12, 0], dtype=float)
            with self.assertRaisesRegex(ag.GraspPreflightError, "J2.*超过 140.0"):
                runner.move([-8, 90, 150, 1, 12, 0], 4, "J2超限测试",
                            max_joint_delta_deg=110.0, max_j2_delta_deg=140.0)
            with self.assertRaisesRegex(ag.GraspPreflightError, "J1.*超过 110.0"):
                runner.move([112, -51, 150, 1, 12, 0], 4, "其他轴阈值测试",
                            max_joint_delta_deg=110.0, max_j2_delta_deg=140.0)
            runner.q = np.array([-8, -50, 35, 1, 12, 0], dtype=float)
            runner.move([-8, -50, 175, 1, 12, 0], 4, "J3大角度测试",
                        max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                        max_j3_delta_deg=140.0)
            runner.q = np.array([-8, -50, 35, 1, 12, 0], dtype=float)
            with self.assertRaisesRegex(ag.GraspPreflightError, "J3.*超过 140.0"):
                runner.move([-8, -50, 176, 1, 12, 0], 4, "J3超限测试",
                            max_joint_delta_deg=110.0, max_j2_delta_deg=140.0,
                            max_j3_delta_deg=140.0)

    def test_preview_no_robot_or_gripper_writes_for_all_colors(self):
        for color in ag.COLORS:
            runner = SimulatedRunner()
            with patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                    patch.object(ag, "_collect", return_value=target(color)):
                result = runner.workflow(color, False, None)
            self.assertEqual(len(result["plan"]["descent"]), 1)
            self.assertFalse(any(token in call for call in runner.calls
                                 for token in ("move_j", "arm_motion", "local_gripper", "robot_enable")))
            board = np.array(json.loads(ag.BOARD_PATH.read_text())["T_base_board"])
            q = result["plan"]["descent"][0]["joints_deg"]
            point = np.linalg.inv(board) @ np.array(forward_kinematics(q)["T_base_tcp"]) @ [0, 0, 125, 1]
            self.assertAlmostEqual(point[2], -28, places=5)

    def test_simulated_execute_three_direct_moves_one_close(self):
        runner = SimulatedRunner()
        profile = json.loads(ag.PROFILE_PATH.read_text())
        # Simulation-only fixture; never write this acceptance to real files.
        profile.update(measured=True, measurement_source="offline_test_fixture")
        with patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]) as collect, \
                patch("tools.grasp.grasp_planner.load_active_gripper_tcp",
                      return_value={"gripper_tcp_offset_tool_mm": [0, 0, 125]}), \
                patch.object(ag, "_outcome_view_plan", return_value=NO_VERIFICATION_VIEWS), \
                patch.object(ag.time, "sleep"):
            result = runner.workflow("YELLOW", True, profile)
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 3)
        self.assertEqual(sum(".set_pulse_us(1100)" in call for call in runner.calls), 1)
        self.assertFalse(any(".open()" in call or ".close()" in call for call in runner.calls))
        self.assertFalse(runner.armed)
        self.assertFalse(result["physical_grasp_verified"])
        self.assertEqual(collect.call_count, 2)  # No visibility requirement after approach.

    def test_closed_or_uninitialized_gripper_is_opened_before_vision(self):
        runner = SimulatedRunner()
        base_value = runner.value

        def value(expression, timeout=20):
            if expression.endswith("local_gripper').status()"):
                runner.calls.append(expression)
                return {"state": "uninitialized", "last_cli_pulse_us": None, "pwm_active": False}
            return base_value(expression, timeout)

        runner.value = value
        with patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(runner, "find_target", return_value=None), \
                patch.object(ag.time, "sleep") as sleep:
            with self.assertRaises(ag.GraspPreflightError):
                runner.workflow("BLUE", True, None)
        calls = runner.calls
        arm = next(i for i, c in enumerate(calls) if "arm_motion" in c)
        opened = next(i for i, c in enumerate(calls) if ".set_pulse_us(2000)" in c)
        disarm = next(i for i, c in enumerate(calls) if ".disarm()" in c)
        vision = calls.index("start_vision:BLUE")
        self.assertLess(arm, opened)
        self.assertLess(opened, disarm)
        self.assertLess(disarm, vision)
        self.assertFalse(runner.armed)
        self.assertIn(ag.GRIP_OPEN_SETTLE_S, [call.args[0] for call in sleep.call_args_list])

    def test_override_without_grasp_evidence_stops_before_carry(self):
        runner = SimulatedRunner()
        profile = ag.require_operator_override_evidence()
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli/"
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        release_joints = ag.make_place_plan(
            (150, 180), observed["plan"], observed["targets"])["place"]["joints_deg"]
        with patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag, "_collect", side_effect=[target(), target()]), \
                patch.object(ag, "_outcome_view_plan", return_value=NO_VERIFICATION_VIEWS), \
                patch.object(ag.time, "sleep") as sleep:
            result = runner.workflow("YELLOW", True, profile, release_joints)
        self.assertEqual(result["result"], "grasp_unverified_carry_stopped")
        self.assertEqual(result["place_plan"]["release_joints_deg"], release_joints)
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 3)
        self.assertEqual(sum(".set_joint_speed(10.0)" in call for call in runner.calls), 1)
        self.assertEqual(sum(".set_joint_acc(3.0)" in call for call in runner.calls), 1)
        self.assertEqual(sum(".set_pulse_us(1100)" in call for call in runner.calls), 1)
        self.assertFalse(any(".set_pulse_us(2000)" in call for call in runner.calls))
        self.assertFalse(any(".resting()" in call for call in runner.calls))
        self.assertIn(ag.GRIP_CLOSE_SETTLE_S, [call.args[0] for call in sleep.call_args_list])
        self.assertFalse(runner.armed)

    def test_motion_feedback_trace_reuses_existing_joint_polls(self):
        runner = SimulatedRunner()
        traces = []
        runner.log.trace = traces.append
        goal = runner.q.copy()
        goal[0] += 1.0
        with patch.object(ag, "_joints", side_effect=lambda _, **_k: runner.q.copy()) as joints, \
                patch.object(ag.time, "sleep"):
            runner.move(goal, 20.0, "抓取后抬升")
        self.assertEqual(joints.call_count, 4)  # One start read, three arrival reads.
        self.assertEqual(len(traces), 3)
        self.assertTrue(all("MOTION_FEEDBACK | phase=抓取后抬升" in line
                            and "q_deg=[" in line for line in traces))

    def test_place_target_is_inside_board_and_path_checked(self):
        observed = json.loads((ROOT / "calibration_data/grasp_runs/cli/"
                               "grasp_5b10ed4b9e834e8abf832be019f0d528.json")
                              .read_text(encoding="utf-8"))
        profile = ag.require_operator_override_evidence()
        with self.assertRaises(ag.GraspPreflightError):
            ag.make_joint_place_plan(
                [0, -76, 140, 0, 0, 0], observed["plan"], observed["targets"],
                profile, {})
        release_joints = ag.make_place_plan(
            (150, 180), observed["plan"], observed["targets"])["place"]["joints_deg"]
        plan = ag.make_joint_place_plan(
            release_joints, observed["plan"], observed["targets"], profile, {})
        self.assertGreater(plan["validation"]["carry_to_release"]["samples"], 10)
        self.assertGreater(plan["validation"]["carry_to_release"]["minimum_clearance_mm"], 0.0)

    def test_place_joint_problems_name_the_joint_and_its_limits(self):
        # 10-21 安装版：[-16.6, 82, -38, 0, 0, 0] 只报“无效或超出关节限位”，看不出是 J3
        problems = ag.place_joint_problems([-16.6, 82.0, -38.0, 0, 0, 0])
        self.assertEqual(problems, ["J3=-38.00° 超出限位 35～180°"])
        self.assertEqual(ag.place_joint_problems([-17.2, 25.3, 114.2, 2.7, 10, 0]), [])
        self.assertTrue(ag.place_joint_problems([0, 0, 90]))
        with self.assertRaisesRegex(ag.GraspPreflightError, "J3=-38.00°"):
            ag.make_joint_place_plan([-16.6, 82.0, -38.0, 0, 0, 0], {}, {}, {}, {})

    def test_place_joints_from_board_position(self):
        board = np.asarray(json.loads(ag.BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        for xy in ((91.0, 91.0), (150.0, 180.0)):
            joints = ag.place_joints_for_board_xy(xy)
            self.assertEqual(ag.place_joint_problems(joints), [])
            tcp = np.linalg.inv(board) @ np.asarray(forward_kinematics(joints)["T_base_tcp"]) @ [0, 0, 125, 1]
            np.testing.assert_allclose(tcp[:3], [xy[0], xy[1], -ag.PLACE_TCP_HEIGHT_MM], atol=.5)
        with self.assertRaises(ag.GraspPreflightError):
            ag.place_joints_for_board_xy((5000.0, 0.0))

    def test_servo_grasp_pose_is_used_for_carried_cube(self):
        plan = {"descent": [{"joints_deg": [1, 2, 3, 4, 5, 6]}], "pregrasp": {"joints_deg": [0] * 6}}
        self.assertIs(ag._carry_grasp_plan(plan, None), plan)
        carry = ag._carry_grasp_plan(plan, {"steps": [{"q": [0] * 6}, {"q": [9, 8, 7, 6, 5, 4]}]})
        self.assertEqual(carry["descent"][-1]["joints_deg"], [9, 8, 7, 6, 5, 4])
        self.assertEqual(plan["descent"][-1]["joints_deg"], [1, 2, 3, 4, 5, 6])

    def test_outside_board_movej_destination_is_not_a_vision_rejection(self):
        previous = json.loads((ROOT / "calibration_data/grasp_runs/cli/"
                               "grasp_58e35c9059c3423b8702edefed16e968.json")
                              .read_text(encoding="utf-8"))
        self.assertTrue(previous["target"]["geometry"]["inside_board"])
        requested = [74.97717, -24.72699, 130.1421, 0.662344, 0.036984, 6.975]
        plan = ag.make_joint_place_plan(
            requested, previous["plan"], previous["targets"],
            ag.require_operator_override_evidence(), {})
        self.assertFalse(plan["destination_inside_board"])
        self.assertGreater(plan["predicted_cube_bottom_gap_mm"], 200)
        self.assertGreater(plan["validation"]["carry_to_release"]["minimum_clearance_mm"], 50)

    def test_no_target_preview_does_not_move_camera(self):
        runner = SimulatedRunner()
        with patch.object(ag, "_collect", return_value=None):
            self.assertIsNone(runner.find_target("BLUE", False, None))
        self.assertFalse(runner.calls)

    def test_non_strict_frame_of_other_cube_is_fitted_not_fatal(self):
        """2026-10-14 blue grasp (record e34dd2e7...): green missed the closing frame only."""
        scene = [{"color": "BLUE", "track_id": 2, "bounding_box": [34.0, 41.0, 43.0, 47.0], "strict": True},
                 {"color": "GREEN", "track_id": 3, "bounding_box": [276.0, 47.0, 44.0, 51.0], "strict": False}]
        joints = [0.0, -45.0, 150.0, 2.742609, 10.0, 0.0]
        chosen = {"color": "BLUE", "track_id": 2, "scene_objects": scene}
        notes = []
        obstacles = ag._scene_obstacles(chosen, joints, allow_adjacent_tabletop=True, notes=notes)
        self.assertEqual(set(obstacles), {("GREEN", 3)})
        self.assertTrue(notes and "GREEN" in notes[0])
        # Board-tag PnP put this green cube at about (164-169, 197-207) mm.
        self.assertLess(np.hypot(*(obstacles[("GREEN", 3)][:2] - [166, 202])), 12)
        # A clipped box (touching the image edge) still blocks the grasp.
        clipped = dict(chosen, scene_objects=[scene[0], dict(scene[1], bounding_box=[360.0, 47.0, 40.0, 51.0])])
        with self.assertRaisesRegex(ag.GraspPreflightError, "定位不可靠"):
            ag._scene_obstacles(clipped, joints, allow_adjacent_tabletop=True)

    def test_other_color_block_in_path_is_rejected(self):
        item = target()
        fit = fit_cube(item, IMAGE_JOINTS)
        item["geometry"].update(board_surface_mm=fit["board_top_center_mm"], base_mm=fit["base_top_center_mm"])
        _, plan = ag.make_plan(item, IMAGE_JOINTS)
        profile = json.loads(ag.PROFILE_PATH.read_text())
        board = np.array(json.loads(ag.BOARD_PATH.read_text())["T_base_board"])
        other = np.array(fit["board_top_center_mm"]) + [0, 0, 12.5]
        with self.assertRaisesRegex(ag.GraspPreflightError, "其他 BLUE"):
            ag._check_other_blocks(IMAGE_JOINTS, plan, profile, board, {("BLUE", 2): other})
        with self.assertRaises(ag.GraspPreflightError):
            ag._scene_obstacles(dict(item, scene_objects=[{"color": "RED", "track_id": 2, "strict": False}]), IMAGE_JOINTS)

    def test_execution_search_moves_camera_once_then_stops_search(self):
        runner = SimulatedRunner(); runner.q = np.array([0, -73, 180, 0, 0, 0], float)
        profile = json.loads(ag.PROFILE_PATH.read_text())
        # 起点不是标定观察位：不在原地锁定，第一次采集就发生在移到观察位之后。
        with patch.object(ag, "_collect", side_effect=[target()]) as collect, \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNotNone(runner.find_target("YELLOW", True, profile))
        self.assertEqual(collect.call_count, 1)
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 1)

    def test_direct_carry_from_recorded_source_view_passes_full_sweep(self):
        record = json.loads((ag.RUN_DIR /
            "grasp_c85240677f3a44e4a887e8b7d8d7f00c.json").read_text(encoding="utf-8"))
        profile = ag.require_operator_override_evidence()
        sweep = ag._validate_direct_carry_from_source_view(
            record["outcome_view_plan"]["source_view"], record["place_plan"],
            record["plan"], record["targets"], profile, {})
        self.assertGreater(sweep["samples"], 900)
        self.assertGreater(sweep["minimum_clearance_mm"], 0)

    def test_recent_stable_green_view_is_searched_first(self):
        pose = ag.BOARD_OBSERVATION_POSES[3]
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / ("grasp_" + "a" * 32 + ".json")
            path.write_text(json.dumps({
                "color": "GREEN", "status": "stopped_unverified",
                "grasp_verdict": "unknown", "physical_grasp_verified": False,
                "target": {"geometry": {"joints_deg": [*pose[:5], -.2]},
                           "quality_verified": True, "is_partial": False,
                           "strict_window": {"accepted_frames": 6}},
            }), encoding="utf-8")
            self.assertEqual(ag.recent_stable_observation_pose("GREEN", directory), pose)

        runner = SimulatedRunner()
        runner.q = ag.RESTING_JOINTS_DEG.copy()
        runner.preferred_observation_pose = pose
        profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        with patch.object(ag, "_collect", side_effect=[target()]) as collect, \
                patch.object(ag, "_observation_snapshot", return_value=[]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNotNone(runner.find_target("GREEN", True, profile))
        self.assertEqual(collect.call_count, 1)
        moves = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(moves), 1)
        self.assertIn(",".join("%.9f" % value for value in pose), moves[0])

    def test_visible_complete_target_retries_at_same_observation_pose(self):
        runner = SimulatedRunner()
        runner.q = np.array([0, -73, 180, 0, 0, 0], float)
        profile = json.loads(ag.PROFILE_PATH.read_text())
        visible = {"track_id": 3, "stable_state": "TRACK", "fresh": True,
                   "eligible_for_selection": True, "is_partial": False,
                   "quality_verified": True, "missed_frames": 0,
                   "confidence": .9, "bounding_box": [100, 80, 40, 45],
                   "frame_seq": 51}
        # 第一次快照是 resting 粗判（画面无目标，不改观察位顺序），第二次是观察位锁定失败后的诊断。
        with patch.object(ag, "_collect", side_effect=[None, target()]) as collect, \
                patch.object(ag, "_observation_snapshot", side_effect=[[], [visible]]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNotNone(runner.find_target("YELLOW", True, profile))
        self.assertEqual(collect.call_count, 2)
        self.assertEqual(collect.call_args_list[0].args[2], ag.EMPTY_OBSERVATION_TIMEOUT_MS)
        self.assertEqual(collect.call_args_list[1].args, (runner.port, "YELLOW", 8000))
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 1)
        self.assertEqual(len(runner.observation_diagnostics), 1)
        self.assertIn("连续六帧", runner.observation_diagnostics[-1]["reason"])

    def test_partial_visible_target_is_not_promoted_to_grasp_lock(self):
        reason, retry = ag._observation_failure_reason([{
            "track_id": 3, "stable_state": "TRACK", "fresh": True,
            "eligible_for_selection": False, "is_partial": True,
            "quality_verified": True, "missed_frames": 0}])
        self.assertIn("部分轮廓", reason)
        self.assertFalse(retry)

    def test_empty_green_scene_visits_each_observation_view_once(self):
        runner = SimulatedRunner()
        runner.q = ag.RESTING_JOINTS_DEG.copy()
        profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        with patch.object(ag, "_collect", return_value=None), \
                patch.object(ag, "_observation_snapshot", return_value=[]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNone(runner.find_target("GREEN", True, profile))
        moves = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(moves), len(ag.BOARD_OBSERVATION_POSES))
        for expression, pose in zip(moves, ag.BOARD_OBSERVATION_POSES):
            self.assertIn(",".join("%.9f" % value for value in pose), expression)

    def test_current_observation_pose_is_not_scheduled_twice(self):
        runner = SimulatedRunner()
        runner.q = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
        profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        with patch.object(ag, "_collect", return_value=None), \
                patch.object(ag, "_observation_snapshot", return_value=[]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNone(runner.find_target("GREEN", True, profile))
        moves = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(moves), len(ag.BOARD_OBSERVATION_POSES) - 1)
        self.assertTrue(all(",".join("%.9f" % value for value in ag.BOARD_OBSERVATION_POSES[0])
                            not in expression for expression in moves))

    def test_partial_fragment_selects_a_view_that_can_reveal_full_cube(self):
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        source = ag.OBSERVATION_POSES[0]
        box = ag._project_observation_box((-15.0, 150.0), source, model)
        fragment = {"track_id": 2, "stable_state": "OCCLUDED", "fresh": True,
                    "eligible_for_selection": False, "is_partial": True,
                    "quality_verified": True, "missed_frames": 0,
                    "confidence": .8, "full_center_known": False,
                    "visible_center_x": (box[0] + box[2]) / 2,
                    "visible_center_y": (box[1] + box[3]) / 2}
        remaining = list(ag.OBSERVATION_POSES[1:])
        profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        ranked = ag._rank_reveal_poses(
            remaining, [fragment], np.asarray(source), "GREEN", profile)
        self.assertEqual(set(ranked), set(remaining))
        self.assertEqual(len(ranked), len(ag.OBSERVATION_POSES) - 1)
        self.assertTrue(all(pose in ag.BOARD_OBSERVATION_POSES for pose in ranked))

    def test_partial_initial_view_moves_camera_before_accepting_full_target(self):
        runner = SimulatedRunner()
        # resting 视角不参与锁定，所以“初始视角只见部分轮廓”从观察位开始。
        runner.q = np.array(ag.OBSERVATION_POSES[0], float)
        profile = json.loads(ag.PROFILE_PATH.read_text())
        partial = {"track_id": 2, "stable_state": "OCCLUDED", "fresh": True,
                   "eligible_for_selection": False, "is_partial": True,
                   "quality_verified": True, "missed_frames": 0,
                   "confidence": .8}
        chosen = ag.OBSERVATION_POSES[1]
        with patch.object(ag, "_collect", side_effect=[None, target()]), \
                patch.object(ag, "_observation_snapshot", return_value=[partial]), \
                patch.object(ag, "_rank_reveal_poses", return_value=[chosen]), \
                patch.object(ag, "_stable_joints", side_effect=lambda p: runner.q.copy()), \
                patch.object(ag, "_joints", side_effect=lambda p, **_k: runner.q.copy()), \
                patch.object(ag.time, "sleep"):
            self.assertIsNotNone(runner.find_target("YELLOW", True, profile))
        sent = [call for call in runner.calls if ".move_j(" in call]
        self.assertEqual(len(sent), 1)
        self.assertIn(",".join("%.9f" % value for value in chosen), sent[0])

    def test_board_observation_poses_have_checked_transitions(self):
        """The board route is exact; cube ROI coverage is a known limitation."""
        for color in ag.COLORS:
            self.assertEqual(ag.observation_poses_for_color(color),
                             ag.BOARD_OBSERVATION_POSES)
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        board = np.asarray(model["T_base_board"], float)
        intrinsics = np.asarray(model["camera_matrix"], float)
        k1, k2 = model["dist_coeffs"][:2]
        points = np.asarray([(x, y) for x in range(-30, 213, 10)
                             for y in range(-30, 251, 10)])
        # The physical 25 mm cube, not merely its center, must remain within
        # the 30 mm extension around the 182 x 220 mm board.
        permitted = ((points[:, 0] >= -17.5) & (points[:, 0] <= 199.5) &
                     (points[:, 1] >= -17.5) & (points[:, 1] <= 237.5))
        corners = np.asarray([[x + dx, y + dy, z, 1.0]
                              for x, y in points
                              for dx in (-12.5, 12.5)
                              for dy in (-12.5, 12.5)
                              for z in (-25.0, 0.0)]).T
        profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
        detector = runpy.run_path(str(ROOT.parent / "K230/_Color_Blocks/config.py"))
        # Use the production detector ROI and keep one additional pixel clear.
        for color, roi_name, margin_name, minimum_coverage in (
                ("YELLOW", "DETECTION_ROI", "ROI_BORDER_MARGIN", .69),
                ("SKIN", "SKIN_DETECTION_ROI", "SKIN_ROI_BORDER_MARGIN", .44)):
            with self.subTest(color=color):
                rx, ry, rw, rh = detector[roi_name]
                border = detector[margin_name] + 1
                roi = (rx + border, rx + rw - border,
                       ry + border, ry + rh - border)
                visible = np.zeros(len(points), dtype=bool)
                previous = ag.RESTING_JOINTS_DEG
                poses = ag.observation_poses_for_color(color)
                self.assertEqual(len(poses), 4)
                for goal in poses:
                    self.assertGreaterEqual(
                        ag._board_clear_path(previous, goal, profile, board, 50), 100)
                    previous = goal
                    camera = (np.linalg.inv(_camera_transform(np.asarray(goal), model)) @
                              board @ corners).T[:, :3]
                    normalized = camera[:, :2] / camera[:, 2, None]
                    radius2 = np.sum(normalized ** 2, axis=1)
                    scale = 1 + k1 * radius2 + k2 * radius2 ** 2
                    pixels = normalized * scale[:, None] * np.diag(intrinsics)[:2]
                    pixels += [intrinsics[0, 2], intrinsics[1, 2]]
                    pixels = pixels.reshape(-1, 8, 2)
                    depth = camera[:, 2].reshape(-1, 8)
                    visible |= ((depth > 1).all(axis=1) &
                                (pixels[:, :, 0].min(axis=1) > roi[0]) &
                                (pixels[:, :, 0].max(axis=1) < roi[1]) &
                                (pixels[:, :, 1].min(axis=1) > roi[2]) &
                                (pixels[:, :, 1].max(axis=1) < roi[3]))
                self.assertGreaterEqual(np.mean(visible[permitted]), minimum_coverage)

    def test_observation_route_frames_corner_cubes_and_printed_tags(self):
        """2026-10-14: corner cubes tuned live; only IDs 5 and 20 are not framed."""
        from tools.grasp.plan_observation_views import DETECTOR_CONFIG, _view_quality
        model = json.loads(ag.MODEL_PATH.read_text(encoding="utf-8"))
        detector = runpy.run_path(str(DETECTOR_CONFIG))
        # 5 x 6 tags on a 38 mm pitch; ID 0 is centered at (15, 15) mm.
        centers = [(15.0 + 38 * (i % 5), 15.0 + 38 * (i // 5)) for i in range(30)]
        # Board-tag PnP positions of the four corner cubes locked 3/3 live.
        corners = [(14.0, 13.8), (168.5, 13.0), (12.1, 207.2), (164.1, 197.2)]
        seen = np.zeros(len(centers), dtype=bool)
        corner_seen = np.zeros(len(corners), dtype=bool)
        for pose in ag.BOARD_OBSERVATION_POSES:
            seen |= np.asarray(_view_quality(pose, centers, model, detector, "YELLOW")["visible"])
            corner_seen |= np.asarray(_view_quality(pose, corners, model, detector, "YELLOW")["visible"])
        self.assertTrue(corner_seen.all())
        self.assertEqual([i for i, ok in enumerate(seen) if not ok], [5, 20])

    def test_fault_recovery_holds_and_locks_without_releasing_gripper(self):
        runner = SimulatedRunner(); runner.armed = True; runner.motion_may_be_active = True
        with patch.object(ag, "enter_friendly_repl"), \
                patch.object(ag, "_joints", return_value=runner.q.copy()):
            runner.recover()
        self.assertEqual(sum(".move_j(" in call for call in runner.calls), 1)
        self.assertTrue(any(".disarm()" in call for call in runner.calls))
        self.assertFalse(any("local_gripper" in call or "robot_enable(False)" in call for call in runner.calls))

    def test_run_interrupt_calls_recovery_and_saves_aborted_record(self):
        def stopped(runner):
            runner.vision_stopped = True
            return True
        with tempfile.TemporaryDirectory() as directory, patch.object(ag, "enter_friendly_repl"), \
                patch.object(ag.GraspRunner, "workflow", side_effect=KeyboardInterrupt), \
                patch.object(ag.GraspRunner, "recover") as recovery, \
                patch.object(ag.GraspRunner, "stop_vision", autospec=True,
                             side_effect=stopped) as stop_vision:
            with self.assertRaises(KeyboardInterrupt):
                ag.run("unused", "BLUE", port=object(), output_dir=directory, emit=lambda _: None)
            recovery.assert_called_once()
            stop_vision.assert_called_once()
            record = json.loads(next(pathlib.Path(directory).glob("*.json")).read_text(
                encoding="utf-8"))
            self.assertEqual(record["status"], "aborted")
            self.assertEqual(record["motion_commands_sent"], 0)
            self.assertTrue(record["vision_stop_confirmed"])

    def test_failed_cube_fit_preserves_observed_box_in_abort_record(self):
        item = target()
        def fail_after_target(runner, *_args):
            runner.last_vision_target = item
            raise CubeLocalizationError("轮廓拟合失败")
        with tempfile.TemporaryDirectory() as directory, patch.object(ag, "enter_friendly_repl"), \
                patch.object(ag.GraspRunner, "workflow", autospec=True,
                             side_effect=fail_after_target), \
                patch.object(ag.GraspRunner, "recover"), \
                patch.object(ag.GraspRunner, "stop_vision", return_value=True):
            with self.assertRaises(CubeLocalizationError):
                ag.run("unused", "YELLOW", port=object(),
                       output_dir=directory, emit=lambda _: None)
            record = json.loads(next(pathlib.Path(directory).glob("*.json")).read_text(
                encoding="utf-8"))
        self.assertEqual(record["vision_target_at_failure"]["bounding_box"],
                         item["bounding_box"])

    def test_run_success_stops_vision_before_recording_completion(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(ag, "enter_friendly_repl"), \
                patch.object(ag.GraspRunner, "workflow", return_value={"result": "preview"}), \
                patch.object(ag, "_value", return_value=True) as remote_value:
            result = ag.run("unused", "YELLOW", port=object(),
                            output_dir=directory, emit=lambda _: None)
            self.assertEqual(remote_value.call_count, 1)
            self.assertIn("vision_service').stop()", remote_value.call_args.args[1])
            self.assertEqual(result["status"], "completed")
            record = json.loads(next(pathlib.Path(directory).glob("*.json")).read_text())
            self.assertTrue(record["vision_stop_confirmed"])

    def test_serial_exclusive_handoff_never_closes_or_reopens_port(self):
        class QuietSerial:
            is_open = True
            in_waiting = 0
            closes = 0
            def read(self, count):
                time.sleep(.01)
                return b""
            def close(self):
                self.closes += 1
                self.is_open = False
        serial = QuietSerial()
        link = SerialConnection("fake", 115200, lambda _: None, lambda _: None,
                                serial_factory=lambda **kw: serial)
        link.open()
        self.assertIs(link.take_exclusive(), serial)
        self.assertFalse(link.connected)
        self.assertEqual(serial.closes, 0)
        link.release_exclusive()
        self.assertTrue(link.connected)
        link.close()

    def test_default_cli_open_sets_control_lines_before_open(self):
        serial = MagicMock()
        def opened():
            self.assertIs(serial.dtr, False)
            self.assertIs(serial.rts, False)
            self.assertEqual(serial.port, "COM_TEST")
        serial.open.side_effect = opened
        with patch("serial.Serial", return_value=serial) as factory, \
                patch("cli.main.threading.Thread"):
            link = SerialConnection("COM_TEST", 115200, lambda _: None, lambda _: None)
            link.open()
            self.assertIsNone(factory.call_args.kwargs["port"])
            serial.open.assert_called_once()
            link.close()

    def test_cli_blocks_host_grasp_while_rpc_is_active(self):
        output = io.StringIO()
        cli = DummyCli("fake", 115200, color=False, stream=output, persist_history=False)
        cli.session.begin("movej test")
        with patch.object(cli.link, "take_exclusive") as take:
            cli._run_grasp("preview YELLOW")
            take.assert_not_called()
        self.assertIn("上一条请求尚未结束", output.getvalue())


if __name__ == "__main__":
    unittest.main(verbosity=2)
