"""失能下垂 → 暂停抓取 → 零点核对通过才解除（不连设备）。"""
import json
import pathlib
import sys
import unittest
from unittest import mock

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration import zero_check  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402

SAG = [-1.088, -78.391, 182.459, 2.651, 3.062, 0.513]          # 10-22 20:25 实测


class SagGateTests(unittest.TestCase):
    def test_sag_feedback_raises_the_sag_error(self):
        with mock.patch.object(ag, "_value", return_value=SAG):
            with self.assertRaises(ag.JointSagError) as caught:
                ag._joints(object())
        self.assertIn("J2=-78.391°", str(caught.exception))
        self.assertEqual(caught.exception.joints_deg, SAG)
        other = list(SAG)
        other[2] = 150.0                                          # 只有 J2 越界不是下垂特征
        with mock.patch.object(ag, "_value", return_value=other):
            with self.assertRaises(ag.GraspPreflightError) as caught:
                ag._joints(object())
        self.assertNotIsInstance(caught.exception, ag.JointSagError)

    def test_hold_blocks_execution_until_cleared(self):
        hold = ag.hold_for_zero_check(SAG, when="2026-10-22T20:25:55")
        self.assertEqual(hold["kind"], "joint_zero_check")
        with self.assertRaisesRegex(ag.GraspPreflightError, "零点"):
            ag.require_no_board_alignment_hold()
        self.assertTrue(any("零点" in r for r in ag.execution_status()["block_reasons"]))

    def test_run_writes_the_hold_when_preflight_sees_a_sag(self):
        port = mock.Mock()

        def value(self, expression, timeout=20):
            if "get_controller().state" in expression:
                return "READY"
            if "listdir" in expression:
                return []
            if "local_gripper" in expression:
                return {"last_cli_pulse_us": 2000, "pwm_active": True}
            return None
        with mock.patch.object(ag, "_value", return_value=SAG), \
                mock.patch.object(ag, "enter_friendly_repl"), \
                mock.patch.object(ag.GraspRunner, "recover"), \
                mock.patch.object(ag.GraspRunner, "stop_vision"), \
                mock.patch.object(ag.GraspRunner, "value", value):
            with self.assertRaisesRegex(ag.GraspPreflightError, "关节反馈超限"):
                ag.run("SIM", "BLUE", execute=True, operator_override=True,
                       place_joints_deg=(-17.2, 25.3, 114.2, 2.7, 10, 0), port=port,
                       emit=lambda *a, **k: None, output_dir=ag.BOARD_ALIGNMENT_HOLD_PATH.parent)
        self.assertTrue(ag.BOARD_ALIGNMENT_HOLD_PATH.exists())
        self.assertEqual(json.loads(ag.BOARD_ALIGNMENT_HOLD_PATH.read_text(encoding="utf-8"))["kind"],
                         "joint_zero_check")


class ZeroCheckTests(unittest.TestCase):
    def test_clear_only_after_a_passing_check_and_only_zero_holds(self):
        path = ag.BOARD_ALIGNMENT_HOLD_PATH
        self.assertEqual(zero_check.clear_hold({"consistent": True}, path), "没有暂停记录")
        ag.hold_for_zero_check(SAG)
        self.assertEqual(zero_check.clear_hold({"consistent": False}, path), "核对未通过，不解除")
        self.assertTrue(path.exists())
        self.assertTrue(zero_check.clear_hold({"consistent": True}, path).startswith("已解除"))
        self.assertFalse(path.exists())
        self.assertEqual(len(list(path.parent.glob("board_alignment_hold.resolved_*.json"))), 1)
        path.write_text(json.dumps({"active": True, "reason": "标签复核不一致"}), encoding="utf-8")
        self.assertIn("不解除", zero_check.clear_hold({"consistent": True}, path))     # 其他原因的暂停不动
        self.assertTrue(path.exists())

    def test_analyse_flags_inconsistent_model_and_names_the_best_joint(self):
        sample = {"tags": 7, "pnp_rms_px": .26, "model_rms_px": 81.1, "joints": np.array(SAG)}
        fits = {0: (.1, 81.1), 1: (-9.3, 8.0), 2: (-6.0, 3.7), 3: (-3.1, 80.1), 4: (-7.15, 1.45)}
        with mock.patch("tools.calibration.replay_board_alignment.single_joint_fit",
                        side_effect=lambda replay, s, j: fits[j]):
            report = zero_check.analyse(None, sample)
        self.assertFalse(report["consistent"])
        self.assertEqual(report["best_single_joint"], {"joint": 5, "offset_deg": -7.15, "rms_px": 1.45})
        with mock.patch("tools.calibration.replay_board_alignment.single_joint_fit", return_value=(0.0, 1.2)):
            self.assertTrue(zero_check.analyse(None, dict(sample, model_rms_px=1.2))["consistent"])


if __name__ == "__main__":
    unittest.main()
