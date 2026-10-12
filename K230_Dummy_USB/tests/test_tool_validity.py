"""工具已拆下时，历史拟合通过也不能继续生成当前工具目标。"""

import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.execute_joint_path import plan_path  # noqa: E402
from tools.calibration.preview_pointer_target import preview_pointer_hover  # noqa: E402


BOARD = ROOT / "calibration_data/results/board_in_base.json"
CORRECTION = ROOT / "calibration_data/results/board_command_physical_correction.json"
JOINTS = [0.0, 35.0, 90.0, 0.0, 0.0, 0.0]


class ToolValidityTests(unittest.TestCase):
    def test_old_quality_acceptance_does_not_override_current_tool_validity(self):
        for status in ("invalidated", "pending", None):
            with self.subTest(status=status), tempfile.TemporaryDirectory() as directory:
                tool = Path(directory) / "tool.json"
                data = {
                    "quality": {"accepted": True},
                    "tool_tip_offset_tool_mm": [0.0, 0.0, 100.0],
                }
                if status is not None:
                    data["status"] = status
                tool.write_text(json.dumps(data), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "当前无效"):
                    preview_pointer_hover(
                        [91.0, 129.0], JOINTS, BOARD, tool, CORRECTION)
                with self.assertRaisesRegex(ValueError, "当前无效"):
                    plan_path(JOINTS, [0.1, 35.0, 90.0, 0.0, 0.0, 0.0],
                              1, BOARD, tool)


if __name__ == "__main__":
    unittest.main()
