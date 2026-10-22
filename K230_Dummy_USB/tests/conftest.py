"""pytest 全局夹具。"""

import os
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

# 历史照片与抓取记录都是 10-05 摆放下产生的：测试固定读那次摆放的纸面位姿与定位补偿，
# 不随现场重标定（tools/calibration/board_relocalize.py）变化。必须在导入 tools.* 之前设置。
os.environ.setdefault("DUMMY_ACTIVE_CALIBRATION_DIR",
                      str(ROOT / "tests" / "fixtures" / "calibration_layout_20261005"))


@pytest.fixture(autouse=True)
def _no_real_event_log(monkeypatch):
    """测试构造的 DummyCli 不得写实机事件日志 calibration_data/cli_events.log。"""
    import cli.main
    monkeypatch.setattr(cli.main, "EVENT_LOG_PATH", None)


@pytest.fixture(autouse=True)
def _no_real_grasp_hold(monkeypatch, tmp_path):
    """测试里模拟的“失能下垂”会写暂停文件：一律写到临时目录，不能挡住真机抓取。"""
    from tools.grasp import auto_grasp
    monkeypatch.setattr(auto_grasp, "BOARD_ALIGNMENT_HOLD_PATH", tmp_path / "board_alignment_hold.json")


@pytest.fixture(autouse=True)
def _old_layout_board_geometry(monkeypatch):
    """与上面同口径：pose6d 复放核对“主机相机模型”与“板端内嵌常量”一致，两者都用 10-05 摆放。"""
    module = sys.modules.get("tools.grasp.pose6d_board_preview")
    if module is not None:
        monkeypatch.setattr(module, "GEOMETRY_PATH", ROOT / "tests" / "fixtures" /
                            "calibration_layout_20261005" / "vision_geometry.py")
