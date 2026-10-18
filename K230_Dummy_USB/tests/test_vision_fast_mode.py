"""单目标快速模式（只供视觉伺服测试）的无硬件回归。"""
import sys
import types
import unittest
from unittest.mock import patch

import test_vision_pipeline as fixtures
from test_vision_pipeline import cfg, Image


class FastModeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.IntegrationTests.setUpClass()
        cls.Detector, cls.Main = fixtures.IntegrationTests.Detector, fixtures.IntegrationTests.Main

    def setUp(self):
        self.saved = (cfg.VISION_FAST_MODE, cfg.INTEGRATION_TARGET_COLOR)
        fake_bridge = types.ModuleType("vision_bridge")
        fake_bridge.normalize_target_color = lambda c: None if c in (None, "ANY") else str(c).upper()
        self.patch = patch.dict(sys.modules, {"vision_bridge": fake_bridge})
        self.patch.start()

    def tearDown(self):
        cfg.VISION_FAST_MODE, cfg.INTEGRATION_TARGET_COLOR = self.saved
        self.patch.stop()

    def detector(self):
        with patch.object(self.Detector, "_init_camera"):
            return self.Detector()

    def test_default_is_off(self):
        self.assertFalse(cfg.VISION_FAST_MODE)
        self.assertEqual((cfg.VISION_JOINT_WAIT_MS, cfg.VISION_FAST_JOINT_WAIT_MS), (30, 10))

    def test_fast_mode_scans_only_target_color(self):
        detector = self.detector()
        thresholds = []
        image = Image()
        original = image.find_blobs

        def find_blobs(values, **kwargs):
            thresholds.append(tuple(values[0]))
            return original(values, **kwargs)
        image.find_blobs = find_blobs
        cfg.INTEGRATION_TARGET_COLOR = "YELLOW"
        cfg.VISION_FAST_MODE = True
        out = []
        for i in range(6):
            out = detector.detect(image, i * 60)
        yellow = tuple(detector.color_model.threshold("YELLOW"))
        self.assertTrue(thresholds and all(t == yellow for t in thresholds))
        self.assertEqual(len(thresholds), 6)                  # 每帧一次 find_blobs
        self.assertEqual(out[0]["color"], "YELLOW")
        self.assertTrue(detector.diagnostics()["fast_mode"])

    def test_normal_mode_scans_every_color(self):
        detector = self.detector()
        image = Image()
        cfg.VISION_FAST_MODE = False
        detector.detect(image, 0)
        self.assertEqual(len(image.scan_calls), len(cfg.COLOR_ORDER))

    def test_enabling_requires_target_and_bool(self):
        cfg.INTEGRATION_TARGET_COLOR = None
        with self.assertRaises(ValueError):
            self.Main.set_fast_mode(True)
        with self.assertRaises(ValueError):
            self.Main.set_fast_mode("yes")
        self.assertFalse(self.Main.set_fast_mode(False))

    def test_any_target_switch_turns_fast_mode_off(self):
        # 抓取流程每次启动视觉都会 set_target_color → 抓取时其他物块必定参与避障
        self.Main.set_target_color("RED")
        self.assertTrue(self.Main.set_fast_mode(True))
        self.assertTrue(cfg.VISION_FAST_MODE)
        self.Main.set_target_color("RED")
        self.assertFalse(cfg.VISION_FAST_MODE)
        self.assertFalse(self.Main._runtime_status["fast_mode"])

    def test_grasp_flow_switches_target_after_starting_vision(self):
        source = (fixtures.ROOT / "tools/grasp/auto_grasp.py").read_text(encoding="utf-8")
        start = source.index("    def start_vision(self, color):")
        body = source[start:source.index("\n    def ", start + 10)]
        self.assertIn("set_target_color", body)


if __name__ == "__main__":
    unittest.main()
