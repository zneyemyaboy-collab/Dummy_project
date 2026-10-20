"""挪动后重新求纸面位姿：用 10-05 标定的真实照片验证求解（不连设备）。"""

import importlib.util
import json
import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PHOTOS = ROOT / "calibration_data" / "recalibration_20261005" / "resume_20261005" / "fresh_batch"
HAS_CV2 = importlib.util.find_spec("cv2") is not None


@unittest.skipUnless(HAS_CV2 and PHOTOS.is_dir(), "需要 OpenCV 与 10-05 标定照片")
class BoardRelocalizeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from tools.calibration import board_relocalize as reloc
        from tools.calibration.replay_board_alignment import Replay

        cls.reloc = reloc
        cls.folder = Path(tempfile.mkdtemp(prefix="reloc_test_"))
        for index, image in enumerate(sorted(PHOTOS.glob("batchR5_*.jpg")), 1):
            shutil.copyfile(image, cls.folder / ("reloc_%02d.jpg" % index))
            shutil.copyfile(image.with_suffix(".json"), cls.folder / ("reloc_%02d.json" % index))
        cls.replay = Replay()
        cls.samples, _ = reloc.session_samples(cls.replay, cls.folder)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.folder, ignore_errors=True)

    def test_unmoved_board_is_recovered_unchanged(self):
        # 当前活动模型就是用这批照片标定的：纸面不应移动、J4 不应偏
        self.assertGreaterEqual(len(self.samples), 8)
        report = self.reloc.fit_session(self.replay, self.samples)
        moved = report["board_moved"]
        self.assertLess(np.linalg.norm(moved["change"]["centre_shift_mm"]), 0.5)
        self.assertLess(moved["loo_worst_image_px"], self.reloc.ACCEPT_LOO_WORST_PX)
        self.assertLess(abs(report["board_moved_J4"]["dJ4_deg"]), 0.3)
        self.assertEqual(self.reloc.verdict(report)[0], "accept")

    def test_known_board_shift_is_recovered(self):
        from tools.calibration.replay_board_alignment import Replay, _pose_delta

        # 把“旧纸面”人为挪 (5, −3, 0) mm 并转 1°：拟合必须把它解回到照片里的真实位置
        replay = Replay()
        truth = replay.T_base_board.copy()
        replay.T_base_board = truth @ _pose_delta([0.0, 0.0, 1.0, 5.0, -3.0, 0.0])
        samples, _ = self.reloc.session_samples(replay, self.folder)
        report = self.reloc.fit_session(replay, samples)
        recovered = np.asarray(report["board_moved"]["T_base_board"])
        centre = np.array([95.0, 114.0, 0.0, 1.0])
        self.assertLess(np.linalg.norm((recovered @ centre)[:3] - (truth @ centre)[:3]), 0.6)
        # 报告的“纸面中部平移”应等于人为偏移在纸面中部造成的位移（平移 + 1° 转动的杠杆）
        expected = np.linalg.norm((truth @ centre)[:3] - (replay.T_base_board @ centre)[:3])
        self.assertAlmostEqual(np.linalg.norm(report["board_moved"]["change"]["centre_shift_mm"]),
                               expected, delta=0.6)
        self.assertEqual(self.reloc.verdict(report)[0], "accept")

    def test_board_rotated_90_degrees_converges_from_snapshot_estimate(self):
        from tools.calibration.replay_board_alignment import Replay, _pose_delta

        # 10-20 实机：纸被转了约 90°。“旧纸面”与照片相差 90° 时，从单帧粗估起步必须收敛到真实位置。
        replay = Replay()
        truth = replay.T_base_board.copy()
        replay.T_base_board = truth @ _pose_delta([0.0, 0.0, 90.0, 120.0, -40.0, 0.0])
        samples, _ = self.reloc.session_samples(replay, self.folder)
        rough = samples[0]["T_base_board_implied"]          # 单帧粗估（与快照同口径）
        report = self.reloc.fit_session(replay, samples, rough)
        recovered = np.asarray(report["board_moved"]["T_base_board"])
        centre = np.array([95.0, 114.0, 0.0, 1.0])
        self.assertLess(np.linalg.norm((recovered @ centre)[:3] - (truth @ centre)[:3]), 0.6)
        self.assertAlmostEqual(report["board_moved"]["change"]["rotation_deg"], 90.0, delta=0.5)
        self.assertEqual(self.reloc.verdict(report)[0], "accept")

    def test_j4_zero_jump_is_detected_and_rejected(self):
        # 模拟断电后 J4 零点跳 7°：关节记录比真实角大 7°
        jumped = Path(tempfile.mkdtemp(prefix="reloc_j4_"))
        try:
            for image in self.folder.glob("reloc_*.jpg"):
                shutil.copyfile(image, jumped / image.name)
                data = json.loads(image.with_suffix(".json").read_text(encoding="utf-8"))
                data["joints_deg"][3] += 7.0
                (jumped / image.with_suffix(".json").name).write_text(
                    json.dumps(data), encoding="utf-8")
            samples, _ = self.reloc.session_samples(self.replay, jumped)
            report = self.reloc.fit_session(self.replay, samples)
            self.assertAlmostEqual(report["board_moved_J4"]["dJ4_deg"], -7.0, delta=1.0)
            status, reasons = self.reloc.verdict(report)
            self.assertEqual(status, "reject")
            self.assertTrue(any("J4" in reason for reason in reasons))
        finally:
            shutil.rmtree(jumped, ignore_errors=True)

    def test_capture_plan_predicts_visible_tags_for_active_board(self):
        # 旧摆放下主观察位一直能看到整张纸，预测可见标签应足够
        plan = self.reloc.plan_poses(self.replay, self.replay.T_base_board)
        main = next(row for row in plan if row["label"].startswith("观察位1"))
        self.assertGreaterEqual(main["visible_tags"], self.reloc.MIN_VISIBLE_TAGS)


if __name__ == "__main__":
    unittest.main()
