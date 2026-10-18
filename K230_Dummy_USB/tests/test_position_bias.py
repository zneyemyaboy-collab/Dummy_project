"""主观察位定位常量补偿（离线，不访问硬件）。"""
import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp import position_bias as pb  # noqa: E402
from tools.grasp.grasp_planner import load_board_transform  # noqa: E402

BOARD = load_board_transform()
OBS = list(ag.BOARD_OBSERVATION_POSES[0])


def fit_at(xy=(127.0, 91.2)):
    top = [xy[0], xy[1], -25.0]
    return {"board_top_center_mm": top, "base_top_center_mm": (BOARD @ [*top, 1])[:3].tolist(),
            "camera_top_center_mm": [0, 0, 300], "bbox_residual_px": .8}


class BiasTests(unittest.TestCase):
    def config(self, **changes):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        data = dict(pb.DEFAULT, **changes)
        path = pathlib.Path(directory.name) / "bias.json"
        pb.save(data, path)
        return path

    def test_shipped_config_is_on_and_matches_measurement(self):
        # 10-18 抓取对比后开启；配置文件缺失时 DEFAULT 仍为关闭
        data = pb.load()
        self.assertTrue(data["enabled"])
        self.assertFalse(pb.DEFAULT["enabled"])
        np.testing.assert_allclose(data["correction_board_mm"], [1.93, -0.18])
        np.testing.assert_allclose(data["applies_to_joints_deg"][0], OBS, atol=1e-6)

    def test_disabled_returns_fit_unchanged(self):
        fit = fit_at()
        out, info = pb.apply(fit, OBS, BOARD, path=self.config(enabled=False))
        self.assertIs(out, fit)
        self.assertFalse(info["applied"])

    def test_enabled_shifts_board_xy_and_keeps_base_consistent(self):
        fit = fit_at((127.0, 91.2))
        out, info = pb.apply(fit, OBS, BOARD, path=self.config(enabled=True))
        self.assertTrue(info["applied"])
        np.testing.assert_allclose(out["board_top_center_mm"], [128.93, 91.02, -25.0])
        np.testing.assert_allclose(out["base_top_center_mm"], (BOARD @ [128.93, 91.02, -25.0, 1])[:3])
        self.assertEqual(fit["board_top_center_mm"], [127.0, 91.2, -25.0])   # 原 fit 不被改动
        self.assertEqual(out["uncorrected_board_top_center_mm"], [127.0, 91.2, -25.0])

    def test_measured_tag_errors_shrink(self):
        # 10-18 七格真值：估计 − 真值
        errors = np.array([[-2.00, .22], [-2.01, .07], [-2.57, .74], [-1.83, .36],
                           [-1.49, -.28], [-2.13, -.45], [-1.48, .58]])
        after = errors + pb.DEFAULT["correction_board_mm"]
        self.assertLess(np.linalg.norm(after, axis=1).mean(), .5)
        self.assertLess(np.linalg.norm(after, axis=1).max(), .9)
        self.assertGreater(np.linalg.norm(errors, axis=1).mean(), 1.9)

    def test_other_observation_poses_are_not_corrected(self):
        path = self.config(enabled=True)
        for pose in ag.BOARD_OBSERVATION_POSES[1:]:
            out, info = pb.apply(fit_at(), pose, BOARD, path=path)
            self.assertFalse(info["applied"], pose)
        near = np.asarray(OBS) + [0, 0, 0, 0, .3, 0]
        self.assertTrue(pb.apply(fit_at(), near, BOARD, path=path)[1]["applied"])

    def test_invalid_config_is_rejected(self):
        for bad in ({"correction_board_mm": [9.0, 0.0]}, {"correction_board_mm": [1.0]},
                    {"enabled": "yes"}, {"pose_tolerance_deg": 5}):
            with self.assertRaises(ValueError):
                pb.load(self.config(**bad))

    def test_toggle_command(self):
        path = self.config(enabled=False)
        original = pb.BIAS_PATH
        pb.BIAS_PATH = path
        try:
            pb.main(["on"])
            self.assertTrue(json.loads(path.read_text(encoding="utf-8"))["enabled"])
            pb.main(["off"])
            self.assertFalse(json.loads(path.read_text(encoding="utf-8"))["enabled"])
        finally:
            pb.BIAS_PATH = original

    def test_grasp_workflow_applies_same_correction_to_recheck(self):
        source = (ROOT / "tools/grasp/auto_grasp.py").read_text(encoding="utf-8")
        self.assertEqual(source.count("position_bias.apply("), 2)
        self.assertIn('"position_bias": bias', source)


if __name__ == "__main__":
    unittest.main()
