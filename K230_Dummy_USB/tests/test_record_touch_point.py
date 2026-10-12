#!/usr/bin/env python3
"""标定板 T_base_board 触碰点记录器离线测试。"""

from __future__ import annotations

import json
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.calibration.record_touch_point import (  # noqa: E402
    extract_joints,
    record_sample,
)


def test_extract_joints_ignores_interleaved_log():
    response = (
        "[STATUS] heartbeat\r\n"
        "__TOUCH_JOINTS__= (1.0, -2.0, 3.0, 4.0, 5.0, 6.0)\r\n>>> "
    )
    assert extract_joints(response) == [1.0, -2.0, 3.0, 4.0, 5.0, 6.0]


def test_record_sample_preserves_other_points(tmp_path):
    path = tmp_path / "touch.json"
    path.write_text(json.dumps({
        "tool_tip_offset_tool_mm": [0.0, 0.0, 0.0],
        "samples": [
        {"name": "a", "joints_deg": None},
        {"name": "b", "joints_deg": None},
    ]}), encoding="utf-8")
    result = record_sample(path, "a", [1, 2, 3, 4, 5, 6])
    data = json.loads(path.read_text(encoding="utf-8"))
    assert result["completed"] == 1
    assert data["samples"][0]["joints_deg"] == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    assert data["samples"][1]["joints_deg"] is None


def main():
    import tempfile
    test_extract_joints_ignores_interleaved_log()
    with tempfile.TemporaryDirectory() as directory:
        test_record_sample_preserves_other_points(Path(directory))
    print("PASS: T_base_board 触碰点记录器离线测试")


if __name__ == "__main__":
    main()
