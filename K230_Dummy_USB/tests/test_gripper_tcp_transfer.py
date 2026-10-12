import json
from pathlib import Path
import sys
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.grasp.tool_tcp import (  # noqa: E402
    firmware_origin_for_tcp_target,
    load_active_gripper_tcp,
    tcp_point_from_firmware_pose,
)
from tools.grasp.grasp_planner import (  # noqa: E402
    GraspPreflightError,
    require_measured_collision_profile,
)


class GripperTcpTransferTests(unittest.TestCase):
    def test_active_tcp_uses_direct_125mm_tool_axis_measurement(self):
        config = json.loads((ROOT / "calibration_data/results/gripper_tcp_active.json").read_text(encoding="utf-8"))
        self.assertEqual(config["status"], "blocked_after_second_table_contact")
        with self.assertRaisesRegex(ValueError, "不是 active"):
            load_active_gripper_tcp()
        gripper = np.asarray(config["gripper_tcp_offset_tool_mm"])
        np.testing.assert_allclose(gripper, [0.0, 0.0, 125.0], atol=1e-9)
        self.assertEqual(
            config["direct_measurement"]["axis_in_tool_frame"], "+Z")
        self.assertIs(config["direct_measurement"]["six_pose_tcp_fit_used"], False)

    def test_tcp_target_to_firmware_origin_round_trip(self):
        config = json.loads((ROOT / "calibration_data/results/gripper_tcp_active.json").read_text(encoding="utf-8"))
        offset = config["gripper_tcp_offset_tool_mm"]
        rotation = np.asarray([[0.0, -1.0, 0.0],
                               [1.0, 0.0, 0.0],
                               [0.0, 0.0, 1.0]])
        target = np.asarray([380.0, 10.0, -20.0])
        origin = firmware_origin_for_tcp_target(target, rotation, offset)
        np.testing.assert_allclose(
            tcp_point_from_firmware_pose(origin, rotation, offset), target, atol=1e-9)

    def test_no_visual_coordinate_compensation_is_encoded(self):
        path = ROOT / "calibration_data/results/gripper_tcp_active.json"
        config = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(
            config["transfer"]["visual_target_coordinate_compensation_mm"], 0.0)
        self.assertIs(config["usage"]["apply_offset_exactly_once"], True)

    def test_unmeasured_collision_template_fails_closed(self):
        template = ROOT / "calibration_data/gripper_tcp/retreat_collision_profile.template.json"
        with self.assertRaisesRegex(
                GraspPreflightError, "collision_envelope_not_measured_or_conservatively_verified"):
            require_measured_collision_profile(template)

    def test_historical_profile_is_blocked_after_table_contact(self):
        profile = json.loads((ROOT / "calibration_data/gripper_tcp/first_grasp_conservative_profile.json").read_text(encoding="utf-8"))
        self.assertIs(profile["measured"], False)
        self.assertEqual(profile["evidence_level"], "invalidated_after_second_table_contact")
        with self.assertRaisesRegex(
                GraspPreflightError, "collision_envelope_not_measured_or_conservatively_verified"):
            require_measured_collision_profile()


if __name__ == "__main__":
    unittest.main()
