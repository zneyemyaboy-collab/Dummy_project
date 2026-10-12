"""J5=0 高位几何预览测试；不连接设备。"""

from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.preview_gripper_approach import preview_hover  # noqa: E402
from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402


JOINTS = [0., -72.99989, 177.7895, 0., 0., 0.0703125]
# 合成假设，用于数学单元测试，不是现场TCP验收。
OFFSET = [0., 0., 118.]


class GripperApproachPreviewTests(unittest.TestCase):
    def test_preview_fixes_j5_and_preserves_roll_without_enabling_motion(self):
        result = preview_hover(JOINTS, OFFSET)
        candidate = result["candidate_joints_deg"]
        self.assertTrue(result["ik_converged_under_assumption"])
        self.assertEqual(candidate[4], 0.)
        self.assertEqual(candidate[3], JOINTS[3])
        self.assertEqual(candidate[5], JOINTS[5])
        self.assertEqual(result["j5_in_all_preview_samples_deg"], 0.)
        self.assertFalse(result["execution_allowed"])
        self.assertFalse(result["tool_offset_is_calibrated"])
        self.assertFalse(result["full_path_collision_checked"])
        self.assertFalse(result["clearance_is_fingertip_or_body_clearance"])
        self.assertFalse(result["physical_board_command_correction_applied"])
        fk = forward_kinematics(candidate)
        point = np.asarray(fk["position_mm"]) + np.asarray(fk["rotation_matrix"]) @ OFFSET
        self.assertTrue(np.allclose(point, result["physical_target_base_mm"], atol=0.1))

    def test_feedback_tolerance_does_not_become_nonzero_target(self):
        current = JOINTS.copy()
        current[4] = 0.04
        self.assertEqual(preview_hover(current, OFFSET)["candidate_joints_deg"][4], 0.)

    def test_nonzero_j5_is_rejected_not_automatically_corrected(self):
        current = JOINTS.copy()
        current[4] = 1.
        with self.assertRaisesRegex(ValueError, "J5"):
            preview_hover(current, OFFSET)

    def test_first_preview_cannot_be_the_old_5mm_hover(self):
        with self.assertRaisesRegex(ValueError, "50 mm"):
            preview_hover(JOINTS, OFFSET, hover_above_top_mm=5.)

    def test_invalid_inputs_are_rejected(self):
        for offset in ([0., 118.], [0., 0., float("nan")]):
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                preview_hover(JOINTS, offset)
        for height in (-25., float("inf")):
            with self.subTest(height=height), self.assertRaises(ValueError):
                preview_hover(JOINTS, OFFSET, cube_height_mm=height)

    def test_unreachable_target_is_not_accepted_or_executable(self):
        result = preview_hover(JOINTS, OFFSET, board_xy_mm=(2000., 2000.))
        self.assertFalse(result["ik_converged_under_assumption"])
        self.assertFalse(result["execution_allowed"])

    def test_axial_fingertip_is_lower_than_grasp_center_but_not_full_body_check(self):
        result = preview_hover(JOINTS, OFFSET, fingertip_extension_mm=15.)
        self.assertLess(result["minimum_assumed_axial_fingertip_board_clearance_mm"],
                        result["minimum_assumed_grasp_center_board_clearance_mm"])
        self.assertFalse(result["axial_tip_clearance_includes_finger_width_and_body"])
        self.assertFalse(result["execution_allowed"])

    def test_invalid_fingertip_extension_is_rejected(self):
        for distance in (-15., float("nan")):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                preview_hover(JOINTS, OFFSET, fingertip_extension_mm=distance)


if __name__ == "__main__":
    unittest.main()
