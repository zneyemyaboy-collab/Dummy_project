"""失能下垂 → 日志提示做零点核对（只提示、不拦截抓取；不连设备）。"""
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


class SagAdviceTests(unittest.TestCase):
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

    def test_run_advises_a_zero_check_without_blocking_later_grasps(self):
        def value(self, expression, timeout=20):
            if "get_controller().state" in expression:
                return "READY"
            if "listdir" in expression:
                return []
            if "local_gripper" in expression:
                return {"last_cli_pulse_us": 2000, "pwm_active": True}
            return None
        lines = []
        with mock.patch.object(ag, "_value", return_value=SAG), \
                mock.patch.object(ag, "enter_friendly_repl"), \
                mock.patch.object(ag.GraspRunner, "recover"), \
                mock.patch.object(ag.GraspRunner, "stop_vision"), \
                mock.patch.object(ag.GraspRunner, "value", value):
            with self.assertRaisesRegex(ag.GraspPreflightError, "关节反馈超限"):
                ag.run("SIM", "BLUE", execute=True, operator_override=True,
                       place_joints_deg=(-17.2, 25.3, 114.2, 2.7, 10, 0), port=mock.Mock(),
                       emit=lambda text, *a, **k: lines.append(str(text)),
                       output_dir=ag.BOARD_ALIGNMENT_HOLD_PATH.parent)
        self.assertTrue(any("zero_check.py" in line for line in lines), lines)
        self.assertFalse(ag.BOARD_ALIGNMENT_HOLD_PATH.exists())        # 不暂停后续抓取
        ag.require_no_board_alignment_hold()


class ZeroCheckTests(unittest.TestCase):
    def test_analyse_flags_inconsistent_model_and_names_the_best_joint(self):
        sample = {"tags": 7, "pnp_rms_px": .26, "model_rms_px": 81.1, "joints": np.array(SAG)}
        fits = {0: (.1, 81.1), 1: (-9.3, 8.0), 2: (-6.0, 3.7), 3: (-3.1, 80.1), 4: (-7.15, 1.45)}
        with mock.patch("tools.calibration.replay_board_alignment.single_joint_fit",
                        side_effect=lambda replay, s, j: fits[j]):
            report = zero_check.analyse(None, sample)
        self.assertFalse(report["consistent"])
        self.assertEqual(report["best_single_joint"], {"joint": 5, "offset_deg": -7.15, "rms_px": 1.45})

    def test_normal_model_error_is_consistent(self):
        # 10-20 重标定后正常姿态 1～3 px、个别约 6 px：都应报一致
        with mock.patch("tools.calibration.replay_board_alignment.single_joint_fit", return_value=(0.0, 1.2)):
            for rms in (1.3, 3.04, 5.71):
                sample = {"tags": 6, "pnp_rms_px": .3, "model_rms_px": rms, "joints": np.zeros(6)}
                self.assertTrue(zero_check.analyse(None, sample)["consistent"], rms)


if __name__ == "__main__":
    unittest.main()
