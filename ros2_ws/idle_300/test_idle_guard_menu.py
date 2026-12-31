"""Offline display and action checks. No device access."""
import pytest
import idle_guard_menu as menu
from unittest.mock import Mock

@pytest.mark.parametrize("power,label", [(0,"正常模式"),(1,"低功耗模式"),(2,"切换中"),(255,"已拒绝"),(True,"未知")])
def test_standby_display(power,label):
    lines=menu._extract_low_power_lines({"last_switch_result":{"main":power}})
    assert lines[0].endswith(label)

def test_menu_reads_without_wake(monkeypatch):
    wake=Mock(return_value=0)
    monkeypatch.setattr(menu,"cmd_wake",wake)
    values=iter(["1","5"])
    monkeypatch.setattr("builtins.input",lambda *args:next(values))
    assert menu.main([])==0
    wake.assert_not_called()
    assert menu.main(["wake"])==0
    wake.assert_called_once()
