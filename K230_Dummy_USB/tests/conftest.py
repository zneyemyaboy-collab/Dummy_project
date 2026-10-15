"""pytest 全局夹具。"""

import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


@pytest.fixture(autouse=True)
def _no_real_event_log(monkeypatch):
    """测试构造的 DummyCli 不得写实机事件日志 calibration_data/cli_events.log。"""
    import cli.main
    monkeypatch.setattr(cli.main, "EVENT_LOG_PATH", None)
