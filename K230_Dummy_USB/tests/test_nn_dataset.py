"""NPU 方块检测数据采集与自动预标注（离线，不访问硬件）。"""

import ast
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.nn import autolabel, collect_dataset, dataset  # noqa: E402

BOARD_MODULE = ROOT / "canmv" / "nn_dataset_capture.py"
OBS = ag.BOARD_OBSERVATION_POSES[0]


class LayoutTests(unittest.TestCase):
    def test_tag_grid_matches_printed_board(self):
        self.assertEqual(dataset.tag_center_mm(0), (15.0, 15.0))
        self.assertEqual(dataset.tag_center_mm(4), (167.0, 15.0))     # 右上角
        self.assertEqual(dataset.tag_center_mm(25), (15.0, 205.0))    # 左下角
        self.assertEqual(dataset.tag_center_mm(29), (167.0, 205.0))
        board = json.loads((ROOT / "calibration_data/board/apriltag_36h11_5x6_a4.json")
                           .read_text(encoding="utf-8"))["board"]
        self.assertEqual(167.0 + 15.0, board["board_width_mm"])
        self.assertEqual(205.0 + 15.0, board["board_height_mm"])
        with self.assertRaises(ValueError):
            dataset.tag_center_mm(30)

    def test_parse_layout(self):
        items = dataset.parse_layout("r7, B12@30,G(120.5,80),Y3")
        self.assertEqual([i["color"] for i in items], ["RED", "BLUE", "GREEN", "YELLOW"])
        self.assertEqual(items[0]["board_xy_mm"], [91.0, 53.0])
        self.assertEqual(items[1]["yaw_deg"], 30.0)
        self.assertEqual(items[2]["board_xy_mm"], [120.5, 80.0])
        self.assertIsNone(items[2]["tag"])
        self.assertEqual(dataset.parse_layout("EMPTY"), [])
        for bad in ("X7", "R7,B7", "R", "R7;B8"):
            with self.assertRaises(ValueError):
                dataset.parse_layout(bad)

    def test_session_names_match_board_rules(self):
        self.assertEqual(dataset.safe_session("day1_lamp-2"), "day1_lamp-2")
        for bad in ("", "白天", "a/b", "x" * 41):
            with self.assertRaises(ValueError):
                dataset.safe_session(bad)


class PosePlanTests(unittest.TestCase):
    def test_every_variant_passes_the_grasp_clearance_check(self):
        profile = ag.require_operator_override_evidence()
        board = np.asarray(json.loads(ag.BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        for variant in range(4):
            plan = dataset.collection_poses(ag.BOARD_OBSERVATION_POSES, ag.RESTING_JOINTS_DEG,
                                            variant)
            self.assertEqual(plan[0][0], "resting")
            self.assertEqual(plan[-1][0], "resting_end")
            self.assertEqual(len(plan), 2 + 3 * len(ag.BOARD_OBSERVATION_POSES))
            for pose in (goal for _, goal in plan):
                self.assertTrue(np.all(np.asarray(pose) >= ag.JOINT_MIN))
                self.assertTrue(np.all(np.asarray(pose) <= ag.JOINT_MAX))
            checked = collect_dataset.check_plan(plan, ag.RESTING_JOINTS_DEG, profile, board)
            skipped = [(name, reason) for name, _, clearance, reason in checked if reason]
            self.assertEqual(skipped, [], "variant %d" % variant)
            self.assertGreater(min(c for _, _, c, _ in checked), 50.0)

    def test_sweep_refuses_without_motion_token_and_never_opens_port(self):
        with mock.patch("serial.Serial") as serial_port:
            self.assertEqual(collect_dataset.main(["--session", "t", "--layout", "R7"]), 2)
            serial_port.assert_not_called()


class AutoLabelTests(unittest.TestCase):
    def test_projection_reproduces_recorded_detector_boxes(self):
        # 自检投影链路：用抓取记录里拟合出的方块位置投影，应与当时检测框一致（非独立精度证明）。
        record = json.loads((ag.RUN_DIR / "grasp_6974ae966d5a47d29c884d770c4ae4f1.json")
                            .read_text(encoding="utf-8"))
        target = record["target"]
        fit = target["cube_fit"]
        item = {"color": target["color"], "board_xy_mm": fit["board_top_center_mm"][:2],
                "yaw_deg": fit.get("cube_yaw_deg", 0.0), "tag": None}
        (label,) = dataset.project_layout([item], target["geometry"]["joints_deg"])
        x, y, w, h = target["bounding_box"]
        self.assertLess(np.max(np.abs(np.subtract(label["xyxy"], [x, y, x + w, y + h]))), 2.0)
        self.assertEqual(label["class_id"], dataset.CLASSES.index("BLUE"))

    def test_off_screen_and_mostly_cut_boxes_are_dropped(self):
        layout = dataset.parse_layout(",".join("R%d" % tag for tag in (0, 4, 25, 29)) )
        labels = dataset.project_layout(layout, OBS)
        for label in labels:
            x0, y0, x1, y1 = label["xyxy"]
            self.assertTrue(0 <= x0 < x1 <= 400 and 0 <= y0 < y1 <= 240)
            self.assertGreaterEqual(label["visible_fraction"], dataset.MIN_VISIBLE_FRACTION)
        lines = dataset.yolo_lines(labels)
        self.assertEqual(len(lines), len(labels))
        for line in lines:
            values = [float(v) for v in line.split()[1:]]
            self.assertTrue(all(0 <= v <= 1 for v in values))

    def test_cube_hidden_behind_gripper_finger_is_not_labelled(self):
        # 10-16 试采 L003：obs2 视角下 ID0 的红块被张开的左指整个挡住，投影框落在手指上。
        red = dataset.parse_layout("R0")
        self.assertEqual(dataset.project_layout(red, ag.BOARD_OBSERVATION_POSES[2]), [])
        (visible,) = dataset.project_layout(red, ag.BOARD_OBSERVATION_POSES[3])
        self.assertLess(visible["finger_overlap"], dataset.FINGER_FLAG_FRACTION)
        self.assertFalse(visible["review"])
        self.assertEqual(dataset.finger_overlap([0, 150, 40, 240]), 1.0)
        self.assertEqual(dataset.finger_overlap([150, 50, 200, 100]), 0.0)

    def test_autolabel_writes_yolo_and_review_files_without_clobbering_edits(self):
        layout = dataset.parse_layout("B12,G17")
        with tempfile.TemporaryDirectory() as tmp, \
                mock.patch.object(dataset, "DATASET_DIR", pathlib.Path(tmp)):
            folder = pathlib.Path(tmp) / "s1"
            (folder / "images").mkdir(parents=True)
            (folder / "images" / "L001_obs0_00.jpg").write_bytes(b"jpg")
            rows = [{"image": "L001_obs0_00.jpg", "layout": layout, "joints_deg": list(OBS),
                     "joint_drift_deg": 0.0},
                    {"image": "L001_obs0_01.jpg", "layout": layout, "joints_deg": list(OBS)}]
            (folder / "manifest.jsonl").write_text(
                "\n".join(json.dumps(row) for row in rows), encoding="utf-8")
            report = autolabel.run("s1")
            self.assertEqual(report["missing_images"], ["L001_obs0_01.jpg"])
            txt = (folder / "labels" / "L001_obs0_00.txt").read_text(encoding="utf-8")
            self.assertEqual(len(txt.split("\n")) - 1, sum(report["instances"].values()))
            review = folder / "images" / "L001_obs0_00.json"
            doc = json.loads(review.read_text(encoding="utf-8"))
            self.assertEqual((doc["imageWidth"], doc["imageHeight"]), (400, 240))
            review.write_text('{"edited": true}', encoding="utf-8")
            report = autolabel.run("s1")
            self.assertEqual(report["existing_review_files_kept"], ["L001_obs0_00.json"])
            self.assertEqual(json.loads(review.read_text(encoding="utf-8")), {"edited": True})


class PerColorVerificationTests(unittest.TestCase):
    def test_every_b01_cube_becomes_checkable_somewhere_on_the_route(self):
        # 10-16 trainB B01：resting 只看得全蓝、黄；红在 obs1、绿在 obs3 才完整出现。
        layout = dataset.parse_layout("R15,B23,G1,Y8")
        pending = {"RED", "BLUE", "GREEN", "YELLOW"}
        first = {}
        for name, pose in dataset.collection_poses(ag.BOARD_OBSERVATION_POSES,
                                                   ag.RESTING_JOINTS_DEG, 1):
            for color in collect_dataset.checkable_colors(layout, pose, pending):
                first.setdefault(color, name)
            pending -= set(first)
        self.assertEqual(pending, set())
        self.assertEqual({first["BLUE"], first["YELLOW"]}, {"resting"})


class PresenceCheckTests(unittest.TestCase):
    """10-16 试采 A01 时纸面上实际没有方块，28 帧全按 A01 记了标注；采集时必须当场发现。"""

    TUNING = ROOT / "calibration_data/grasp_runs/cli/observation_tuning_20261014"

    def test_empty_tag_squares_are_reported_missing(self):
        import cv2

        image = cv2.imread(str(self.TUNING / "j4check_0001.jpg"))     # 只有标定纸的照片
        joints = json.loads((self.TUNING / "j4check_0001.json").read_text(encoding="utf-8"))["joints_deg"]
        labels = dataset.project_layout(dataset.parse_layout("R7,B12,G17,Y22"), joints)
        checked, missing = dataset.check_layout_present(image, labels)
        self.assertGreater(checked, 0)
        self.assertEqual(len(missing), checked)

    def test_real_cubes_pass(self):
        import cv2

        for letter in "abcd":
            locks = json.loads((self.TUNING / ("round2_%s_locks.json" % letter)).read_text(encoding="utf-8"))
            image = cv2.imread(str(self.TUNING / ("r2%s_0001.jpg" % letter)))
            for color, items in locks["colors"].items():
                for item in items:
                    if item.get("locked") and "bbox" in item:
                        x, y, w, h = item["bbox"]
                        label = {"color": color, "tag": None, "truncated": False,
                                 "xyxy": [x, y, x + w, y + h]}
                        self.assertEqual(dataset.check_layout_present(image, [label]), (1, []),
                                         "%s r2%s" % (color, letter))
                        break


    def test_wrong_colour_is_reported(self):
        import cv2

        locks = json.loads((self.TUNING / "round2_a_locks.json").read_text(encoding="utf-8"))
        image = cv2.imread(str(self.TUNING / "r2a_0001.jpg"))
        x, y, w, h = next(i for i in locks["colors"]["BLUE"] if i.get("locked"))["bbox"]
        label = {"color": "RED", "tag": 3, "truncated": False, "xyxy": [x, y, x + w, y + h]}
        checked, missing = dataset.check_layout_present(image, [label])
        self.assertEqual(checked, 1)
        self.assertIn("颜色不符", missing[0][2])
        self.assertTrue(dataset.hue_matches("BLUE", dataset.box_hue(image, label["xyxy"])))


class BoardModuleTests(unittest.TestCase):
    def test_board_capture_module_is_camera_only(self):
        source = BOARD_MODULE.read_text(encoding="utf-8")
        tree = ast.parse(source)
        imported = {alias.name.split(".")[0] for node in ast.walk(tree)
                    if isinstance(node, (ast.Import, ast.ImportFrom))
                    for alias in (node.names if isinstance(node, ast.Import) else
                                  [type("A", (), {"name": node.module or ""})])}
        self.assertFalse(imported & {"dummy_controller", "dummy_robot", "local_gripper",
                                     "pca9685", "gripper", "rgb_test"})
        for call in ("move_j", "set_pulse_us", "arm_motion", "robot_enable", "rgb_"):
            self.assertNotIn(call, source)

    def test_board_name_rules_match_host(self):
        namespace = {}
        exec(compile(BOARD_MODULE.read_text(encoding="utf-8"), str(BOARD_MODULE), "exec"),
             namespace)
        safe_name = namespace["safe_name"]
        self.assertEqual(safe_name("day1_lamp-2"), "day1_lamp-2")
        for bad in ("", "白天", "a/b", "x" * 41):
            with self.assertRaises(ValueError):
                safe_name(bad)

    def test_frames_are_jpeg_compressed_before_writing(self):
        # 本固件 Image.save 不支持 RGB888（10-16 实机）；必须先 compress 再写字节。
        namespace = {}
        exec(compile(BOARD_MODULE.read_text(encoding="utf-8"), str(BOARD_MODULE), "exec"),
             namespace)

        class Jpeg(bytes):
            def size(self):
                return len(self)

        class Frame:
            def save(self, *args, **kwargs):
                raise OSError("current format not support save function!")

            def compress(self, quality):
                return Jpeg(b"\xff\xd8jpeg\xff\xd9")

        with tempfile.TemporaryDirectory() as tmp:
            path = str(pathlib.Path(tmp) / "a.jpg")
            self.assertEqual(namespace["_write_jpeg"](Frame(), path, 95), 8)
            self.assertEqual(pathlib.Path(path).read_bytes(), b"\xff\xd8jpeg\xff\xd9")
        self.assertNotIn(".save(", BOARD_MODULE.read_text(encoding="utf-8"))

    def test_import_does_not_touch_hardware(self):
        namespace = {}
        exec(compile(BOARD_MODULE.read_text(encoding="utf-8"), str(BOARD_MODULE), "exec"),
             namespace)
        session = namespace["DatasetCaptureSession"]()
        self.assertEqual(session.state, "STOPPED")
        with self.assertRaises(RuntimeError):
            session.capture("x")


if __name__ == "__main__":
    unittest.main()


class ReviewSetTests(unittest.TestCase):
    def test_rectangles_with_two_or_four_points_convert_the_same(self):
        from tools.nn import review_set

        two = {"label": "GREEN", "shape_type": "rectangle", "points": [[100, 60], [140, 120]]}
        four = dict(two, points=[[100, 60], [140, 60], [140, 120], [100, 120]])
        hand = {"label": "HAND", "shape_type": "rectangle", "points": [[0, 0], [10, 10]]}
        for shape in (two, four):
            (line,) = review_set.doc_to_yolo({"imageWidth": 400, "imageHeight": 240,
                                              "shapes": [shape, hand]})
            self.assertEqual(line, "2 0.300000 0.375000 0.100000 0.250000")

    def test_import_propagates_pose_edits_and_rebuilds_labels(self):
        from tools.nn import review_set

        layout = dataset.parse_layout("R0")          # obs3 下红块完整、obs2 下被左指挡住
        pose = list(ag.BOARD_OBSERVATION_POSES[3])
        with tempfile.TemporaryDirectory() as tmp, \
                mock.patch.object(dataset, "DATASET_DIR", pathlib.Path(tmp)), \
                mock.patch.object(dataset, "FINGER_FLAG_FRACTION", 0.0):
            folder = pathlib.Path(tmp) / "s1"
            (folder / "images").mkdir(parents=True)
            rows = [{"image": "L001_obs3_%02d.jpg" % i, "layout_id": 1, "pose": "obs3",
                     "mode": "sweep", "layout": layout, "joints_deg": pose} for i in range(2)]
            (folder / "manifest.jsonl").write_text(
                "\n".join(json.dumps(row) for row in rows), encoding="utf-8")
            plan = review_set.export("s1")
            self.assertEqual([p[0] for p in plan], ["L001_obs3_00.jpg"])
            self.assertEqual(plan[0][2], ["L001_obs3_01.jpg"])
            edited = {"imageWidth": 400, "imageHeight": 240, "shapes": [
                {"label": "RED", "shape_type": "rectangle", "points": [[10, 20], [50, 70]]}]}
            (folder / "review" / "L001_obs3_00.json").write_text(json.dumps(edited), encoding="utf-8")
            updated, rebuilt = review_set.import_("s1")
            self.assertEqual((updated, rebuilt), (2, 2))
            for i in range(2):
                txt = (folder / "labels" / ("L001_obs3_%02d.txt" % i)).read_text(encoding="utf-8")
                self.assertTrue(txt.startswith("0 0.075000 0.187500"))
