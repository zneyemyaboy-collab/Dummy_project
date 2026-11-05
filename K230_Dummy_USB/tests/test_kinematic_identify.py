"""离线运动学辨识：运动链、投影、合成数据回解、落点与 J6 轴的计算、入库的输入文件。"""

import json
import types
import unittest
from pathlib import Path

import cv2
import numpy as np

from tools.calibration import kinematic_identify as ki
from tools.calibration.dummy_fk import forward_kinematics


ROOT = Path(__file__).resolve().parents[1]
CAMERA = ki.load_camera(ki.OLD_LAYOUT_MODEL)
BOARD = np.asarray(json.loads(ki.OLD_LAYOUT_MODEL.read_text(encoding="utf-8"))["T_base_board"], float)
GRASP = [0.03, 49.88, 80.04, 2.742609, 10.0, 0.0]
GRID = np.array([[x, y, 0.0] for x in range(0, 200, 20) for y in range(0, 240, 20)], float)


def clean_chain(name="clean", sessions=1):
    return ki.Chain(CAMERA, {0: BOARD}, np.zeros((sessions, 2)), np.zeros(6), np.zeros(6), {},
                    ki.MODELS["rigid"], name)


def camera_pose(joints, terms, mount):
    return ki.wrist_poses(joints, terms) @ (CAMERA["mount"] @ ki.pose_delta(mount))


def synthesize(terms, mount, zero, boards, seed=5, noise=0.3, count=48):
    """按已知误差生成照片：姿态随机取在实际拍纸的范围内，只留看得到足够多角点的。"""
    rng = np.random.default_rng(seed)
    low, high = (-15, -45, 60, -15, 5, 0), (15, 34, 155, 15, 50, 0)
    candidates = rng.uniform(low, high, (6000, 6))
    joints, session, board, of_point, objects, pixels = [], [], [], [], [], []
    for row in candidates:
        index = len(joints)
        q = row.copy()
        q[3:5] += zero[index % len(zero)]
        local = np.linalg.inv(camera_pose(q[None], terms, mount)[0]) @ boards[index % len(boards)]
        points = GRID @ local[:3, :3].T + local[:3, 3]
        if points[:, 2].min() < 50.0:
            continue
        pixel = ki.project(points, CAMERA)
        seen = (pixel[:, 0] > 0) & (pixel[:, 0] < 320) & (pixel[:, 1] > 0) & (pixel[:, 1] < 240)
        if seen.sum() < 25:
            continue
        joints.append(row)
        session.append(index % len(zero))
        board.append(index % len(boards))
        of_point.append(np.full(seen.sum(), index))
        objects.append(GRID[seen])
        pixels.append(pixel[seen] + rng.normal(0.0, noise, (seen.sum(), 2)))
        if len(joints) == count:
            break
    names = ["1005", "a", "b"][:len(zero)]
    return ki.Dataset(["%d.jpg" % i for i in range(len(joints))], np.array(joints), np.array(session),
                      np.array(board), names, ["old", "new"][:len(boards)], np.concatenate(of_point),
                      np.concatenate(objects), np.concatenate(pixels))


class ChainMathTests(unittest.TestCase):
    def test_nominal_wrist_matches_firmware_fk(self):
        joints = np.random.default_rng(1).uniform(-90, 90, (40, 6))
        poses = ki.wrist_poses(joints)
        for row, pose in zip(joints, poses):
            expected = np.asarray(forward_kinematics(row)["T_base_wrist_before_j6"], float)
            np.testing.assert_allclose(pose, expected, atol=1e-9)

    def test_projection_matches_opencv(self):
        points = np.random.default_rng(2).uniform((-80, -60, 150), (80, 60, 400), (50, 3))
        expected, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), CAMERA["k"], CAMERA["dist"])
        np.testing.assert_allclose(ki.project(points, CAMERA), expected.reshape(-1, 2), atol=1e-8)

    def test_sag_follows_gravity_torque(self):
        # 竖直向上没有力矩；J2=0、J3=90 时小臂水平，只有小臂的份额
        joints = np.array([[0, 0, 0, 0, 0, 0], [0, 0, 90, 0, 0, 0]], float)
        q = ki.effective_joints(joints, {"sag2": 1.0, "sag3": 1.0})
        np.testing.assert_allclose(q[0], joints[0], atol=1e-12)
        np.testing.assert_allclose(q[1, 1:3], [ki.SAG_FOREARM_SHARE, 91.0])

    def test_zero_and_ratio_terms(self):
        q = ki.effective_joints(np.array([[0, 50, 100, 2, 70, 0]], float),
                                {"zero2": 1.0, "zero3": -1.0, "zero4": -3.0, "ratio2": 2.0, "ratio3": 10.0,
                                 "ratio5": 10.0})
        np.testing.assert_allclose(q[0], [0, 52.0, 100.0, -1.0, 71.0, 0])

    def test_board_plane(self):
        flat = np.eye(4)
        flat[:3, 3] = (300.0, 50.0, -40.0)
        np.testing.assert_allclose(ki.board_plane(types.SimpleNamespace(boards={0: flat}), 0), (0.0, -40.0), atol=1e-9)
        tilted = flat.copy()
        tilted[:3, :3] = ki.pose_delta(np.array([0.0, 3.0, 0, 0, 0, 0]))[:3, :3]
        tilt, height = ki.board_plane(types.SimpleNamespace(boards={0: tilted}), 0)
        self.assertAlmostEqual(tilt, 3.0)
        self.assertLess(height, -40.0 + 300.0 * np.tan(np.radians(3.0)) * 1.01)


class SyntheticRecoveryTests(unittest.TestCase):
    TERMS = {"zero2": 2.5, "zero3": 1.0, "zero4": -3.2, "sag2": 0.7}
    MOUNT = np.array([0.3, -0.2, 0.4, 1.0, -1.0, 0.5])
    ZERO = np.array([[0.0, 0.0], [7.2, 0.0], [0.0, -7.2]])

    @classmethod
    def setUpClass(cls):
        moved = BOARD @ ki.pose_delta(np.array([0.5, -0.4, 4.0, 12.0, -8.0, 3.0]))
        cls.data = synthesize(cls.TERMS, cls.MOUNT, cls.ZERO, [BOARD])
        cls.two_boards = synthesize(cls.TERMS, cls.MOUNT, cls.ZERO, [BOARD, moved], seed=6, count=60)

    def test_recovers_what_was_put_in(self):
        model = ki.Model(self.data, CAMERA, "zeros_sag2")
        result = model.fit()
        _, zero, mount, _, terms = model.unpack(result.x)
        self.assertLess(ki.rms(result.fun), 0.5)
        for name, tolerance in (("zero4", 0.1), ("sag2", 0.15), ("zero2", 0.5), ("zero3", 0.5)):
            self.assertAlmostEqual(terms[name], self.TERMS[name], delta=tolerance, msg=name)
        np.testing.assert_allclose(zero, self.ZERO, atol=0.3)

    def test_uncertainty_covers_the_error(self):
        model = ki.Model(self.data, CAMERA, "zeros_sag2")
        result = model.fit()
        rows = {row["name"]: row for row in ki.describe(model, result)}
        self.assertLess(abs(rows["zero4"]["value"] - self.TERMS["zero4"]), 5.0 * rows["zero4"]["std"] + 0.02)

    def test_cross_validation_prefers_the_true_model(self):
        right = ki.cross_validate(self.data, CAMERA, "zeros_sag2", folds=4)
        wrong = ki.cross_validate(self.data, CAMERA, "rigid", folds=4)
        self.assertLess(np.sqrt(np.nanmean(right ** 2)), 0.5 * np.sqrt(np.nanmean(wrong ** 2)))

    def test_true_model_transfers_between_boards(self):
        rows = ki.transfer_rows(self.two_boards, CAMERA, ki.initial_boards(self.two_boards, CAMERA),
                                ("rigid", "zeros_sag2"))["old->new"]
        self.assertLess(rows["zeros_sag2"]["transfer_rms_px"], 0.8)
        self.assertLess(rows["zeros_sag2"]["transfer_rms_px"], 0.5 * rows["rigid"]["transfer_rms_px"])

    def test_resample_keeps_points_with_their_image(self):
        picks = np.array([3, 3, 7])
        data = self.data.resample(picks)
        self.assertEqual((data.image_of_point == 0).sum(), (self.data.image_of_point == 3).sum())
        np.testing.assert_array_equal(data.joints[2], self.data.joints[7])
        np.testing.assert_array_equal(data.image_points[data.image_of_point == 2],
                                      self.data.image_points[self.data.image_of_point == 7])


class PredictionTests(unittest.TestCase):
    def setUp(self):
        self.chain = clean_chain()

    def test_pixel_and_hit_are_inverse(self):
        xyz = np.array([129.0, 129.0, ki.CUBE_TOP_Z])
        pixel = self.chain.pixel(ki.OBSERVATION_DEG, 0, 0, xyz)
        np.testing.assert_allclose(self.chain.hit(ki.OBSERVATION_DEG, 0, 0, pixel, ki.CUBE_TOP_Z), xyz[:2], atol=1e-6)

    def test_read_back_with_the_same_chain_changes_nothing(self):
        xy = np.array([129.0, 129.0])
        np.testing.assert_allclose(ki.read_back(self.chain, self.chain, xy, 0, 0), xy, atol=1e-6)

    def test_gripped_cube_round_trip(self):
        xy, yaw = np.array([112.0, 121.0]), -3.0
        reference = {"joints": np.array(GRASP), "yaw_deg": yaw, "xy": xy + (3.0, -2.0),
                     "feature": self.chain.feature(GRASP, 0, 0, xy, yaw)}
        found, center = ki.gripped_cube(self.chain, reference, 0, 0)
        np.testing.assert_allclose(found, xy, atol=0.02)
        np.testing.assert_allclose(ki.landing(self.chain, center, GRASP, 0, 0), xy, atol=0.02)

    def test_landing_agrees_with_the_planner_tool_point(self):
        from tools.grasp.grasp_planner import solve_position_ik

        dest = np.array([129.0, 129.0])
        tool = np.array([0.0, 0.0, 125.0])
        target = (BOARD @ np.r_[dest, -27.0, 1.0])[:3]
        joints = solve_position_ik(target, GRASP, tool)["joints_deg"]
        center = np.linalg.inv(self.chain.wrist_camera(GRASP, 0)) @ np.r_[tool, 1.0]
        np.testing.assert_allclose(ki.landing(self.chain, center, joints, 0, 0), dest, atol=0.2)

    def test_perfect_placement_reads_only_the_compensation(self):
        reference = {"joints": np.array(GRASP), "yaw_deg": 0.0, "xy": np.array([112.0, 121.0]),
                     "feature": self.chain.feature(GRASP, 0, 0, (112.0, 121.0), 0.0)}
        _, center = ki.gripped_cube(self.chain, reference, 0, 0)
        dest = ki.landing(self.chain, center, GRASP, 0, 0)
        trials = {"compensation_mm": [1.0, -2.0], "trials": [{
            "label": "t", "q_place": GRASP, "dest_xy": dest.tolist(), "landing_minus_dest_mm": [[0.0, 0.0]]}]}
        data = types.SimpleNamespace(board_names=["old"], session_names=[ki.OLD_SESSION])
        rows = ki.predict_trials(self.chain, self.chain, data, reference, trials)
        np.testing.assert_allclose(rows[0]["predicted_mm"], (1.0, -2.0), atol=0.02)
        np.testing.assert_allclose(rows[0]["true_mm"], (0.0, 0.0), atol=0.02)

    def test_reading_bias_is_zero_for_the_chain_that_reads(self):
        data = types.SimpleNamespace(board_names=["old"], session_names=[ki.OLD_SESSION])
        np.testing.assert_allclose(ki.reading_bias(self.chain, self.chain, data), (0.0, 0.0), atol=1e-6)

    def test_cell_centers_match_the_recorded_targets(self):
        np.testing.assert_allclose(ki.cell_center(13), (129.0, 91.0))
        np.testing.assert_allclose(ki.cell_center(29), (167.0, 205.0))

    def test_servo_consistency_is_zero_for_a_perfect_chain(self):
        xy, yaw = np.array([112.0, 121.0]), 0.0
        feature = self.chain.feature(GRASP, 0, 0, xy, yaw)
        record = {"time": "2026-10-21 10:00:00", "q_obs": list(ki.OBSERVATION_DEG), "q_end": GRASP, "cube_yaw_deg": yaw,
                  "top_center_pixel": self.chain.pixel(ki.OBSERVATION_DEG, 0, 0, np.r_[xy, ki.CUBE_TOP_Z]).tolist(),
                  "box": [feature[0] - 20.0, feature[1], 40.0, 30.0]}
        data = types.SimpleNamespace(board_names=["new"], session_names=[ki.NEW_SESSION])
        np.testing.assert_allclose(ki.servo_consistency(self.chain, data, [record]), [[0.0, 0.0]], atol=0.02)

    def test_servo_consistency_skips_other_zero_states(self):
        record = {"time": "2026-10-24 10:00:00"}
        data = types.SimpleNamespace(board_names=["new"], session_names=[ki.NEW_SESSION])
        self.assertEqual(len(ki.servo_consistency(self.chain, data, [record])), 0)

    def _finger_pair(self, axis, noise=0.1, angle_deg=10.0, seed=4, count=40):
        rng = np.random.default_rng(seed)
        center = np.r_[axis, 0.0]
        side = rng.choice((-22.0, 22.0), count)
        wrist = np.c_[rng.uniform(-8, 8, count), side + rng.uniform(-3, 3, count), rng.uniform(95, 125, count)] + center
        angle = np.radians(angle_deg)
        turn = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        moved = (wrist - center) @ turn.T + center
        inverse = np.linalg.inv(CAMERA["mount"])
        return tuple(ki.project(points @ inverse[:3, :3].T + inverse[:3, 3], CAMERA) +
                     rng.normal(0.0, noise, (count, 2)) for points in (wrist, moved))

    def test_j6_axis_solver_recovers_y(self):
        start, end = self._finger_pair((0.0, -1.2))
        axis_y, depth, error = ki.solve_j6_axis(start, end, 10.0, CAMERA["mount"], CAMERA)
        self.assertAlmostEqual(axis_y, -1.2, delta=0.15)
        self.assertLess(error, 0.4)
        self.assertTrue(((depth > 80) & (depth < 160)).all())

    def test_j6_axis_y_barely_depends_on_the_unmeasurable_x(self):
        # 深度未知时解在过相机中心的一条线上：真实 x 差 3 mm，y 只该差约 0.15 mm
        start, end = self._finger_pair((3.0, -1.2), noise=0.0)
        axis_y, _, error = ki.solve_j6_axis(start, end, 10.0, CAMERA["mount"], CAMERA)
        self.assertAlmostEqual(axis_y, -1.2, delta=0.3)
        self.assertLess(error, 0.05)


class InputFileTests(unittest.TestCase):
    def test_manifest_lists_existing_photos_and_the_named_sessions(self):
        sessions = json.loads(ki.MANIFEST.read_text(encoding="utf-8"))["sessions"]
        names = [row["name"] for row in sessions]
        for name in (ki.REFERENCE_SESSION, ki.OLD_SESSION, ki.NEW_SESSION):
            self.assertIn(name, names)
        self.assertEqual({row["board"] for row in sessions}, {"old", "new"})
        images = [image for row in sessions for image in row["images"]]
        self.assertEqual(len(images), len(set(images)))
        self.assertEqual([image for image in images if not (ROOT / "calibration_data" / image).exists()], [])

    def test_recorded_measurements_have_what_the_checks_read(self):
        trials = json.loads((ki.INPUTS / "place_trials.json").read_text(encoding="utf-8"))
        self.assertTrue(all(row["compensated_reading"] for row in trials["trials"]))
        records = json.loads((ki.INPUTS / "servo_records.json").read_text(encoding="utf-8"))["records"]
        for record in records:
            self.assertLessEqual({"time", "q_obs", "q_end", "top_center_pixel", "cube_yaw_deg", "box"}, set(record))

    def test_models_only_use_known_terms(self):
        for spec in ki.MODELS.values():
            self.assertLessEqual(set(spec["terms"]), set(ki.GEOMETRY_TERMS))
        self.assertIn(ki.RECOMMENDED, ki.SPREAD_MODELS)
        self.assertLessEqual(set(ki.SPREAD_MODELS), set(ki.MODELS))


if __name__ == "__main__":
    unittest.main()
