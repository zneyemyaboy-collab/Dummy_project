"""随“机械臂与标定纸摆放”变化的现场标定文件路径（集中一处）。

挪动机械臂或标定纸后，只有这几份需要重做（见 tools/calibration/board_relocalize.py）：
纸面在 Base 下的位姿（两份文件，必须一致）、主观察位定位常量补偿，以及抓取观察位
（固定关节姿态，换一种摆放能看到的纸面范围就变了）。相机内参、相机安装外参、
夹爪 TCP 等属于机械臂本身的标定不在这里。

环境变量 ``DUMMY_ACTIVE_CALIBRATION_DIR`` 可指向另一份目录：测试用它固定到 10-05 摆放的快照
（历史照片、历史抓取记录都是在那次摆放下拍的），实际运行不设置，读 calibration_data/results。
"""

from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = Path(os.environ.get("DUMMY_ACTIVE_CALIBRATION_DIR") or
               ROOT / "calibration_data" / "results")
VISION_MODEL_PATH = RESULTS / "vision_calibration_active.json"
BOARD_IN_BASE_PATH = RESULTS / "board_in_base_vision_active.json"
POSITION_BIAS_PATH = RESULTS / "grasp_position_bias.json"
PLACE_CORRECTION_PATH = RESULTS / "place_correction.json"
OBSERVATION_POSES_PATH = RESULTS / "observation_poses.json"
