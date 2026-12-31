"""工作台“设备 → RGB 灯环”（10-24）：颜色 / 效果下拉 + 应用、打开、关闭；不连设备。"""
import pathlib
import socket
import sys
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))


class RgbPanelTests(unittest.TestCase):
    def setUp(self):
        from workbench.app import WorkbenchApp
        from workbench.link import RobotLink
        from workbench.simulator import SimulatedK230Serial

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True)
        self.app = WorkbenchApp(self.link, port=port)

    def tearDown(self):
        self.app.server.stop()

    def test_choices_match_the_firmware_modes_and_cli(self):
        from cli.command import CommandParser
        from workbench.app import RGB_CHOICES

        sys.path.insert(0, str(ROOT / "canmv"))
        from dummy_fibre import RGB_MODE_NAMES

        self.assertEqual(tuple(label for label, _ in RGB_CHOICES), tuple(RGB_MODE_NAMES))
        parser = CommandParser()
        for _, mode in RGB_CHOICES:
            self.assertIn("dc.rgb_mode(%d)" % mode, str(parser.parse("rgb mode %d" % mode)))

    def test_apply_turns_the_ring_on_then_sets_the_mode(self):
        sent = []
        with mock.patch.object(self.link, "submit_and_wait", side_effect=lambda s, *a, **k: sent.append(s) or (True, "ok")):
            self.app.rgb_choice.value = "绿色"
            self.app._on_rgb(type("E", (), {"client": None, "target": type("T", (), {"value": "应用颜色"})()})())
            for thread in [t for t in __import__("threading").enumerate() if t.name == "workbench-rgb"]:
                thread.join(2)
        self.assertEqual(sent, ["rgb on", "rgb mode 4"])

    def test_failed_enable_does_not_send_the_mode_and_is_reported(self):
        sent, notes = [], []
        with mock.patch.object(self.link, "submit_and_wait",
                               side_effect=lambda s, *a, **k: sent.append(s) or (False, "已有独占任务在运行")), \
                mock.patch.object(self.app, "_notify", side_effect=lambda *a, **k: notes.append(a)):
            self.app.apply_rgb(None, 3).join(2)
        self.assertEqual(sent, ["rgb on"])
        self.assertEqual(notes[0][1:3], ("RGB 灯环", "已有独占任务在运行"))

    def test_on_off_buttons_send_the_cli_commands(self):
        with mock.patch.object(self.app, "_send") as send:
            for label, command in (("打开", "rgb on"), ("关闭", "rgb off")):
                self.app._on_rgb(type("E", (), {"client": None, "target": type("T", (), {"value": label})()})())
                self.assertEqual(send.call_args[0][1], command)

    def test_white_off_and_brightness_do_not_issue_motion(self):
        with mock.patch.object(self.app, "_send") as send:
            self.app.rgb_level.value = 55
            for effect, button, expected in (
                ("白色常亮", "应用颜色", "rgb white"),
                ("关闭", "应用颜色", "rgb off"),
                ("关闭", "应用亮度", "rgb brightness 55"),
                ("关闭", "读取灯环", "rgb brightness"),
            ):
                self.app.rgb_choice.value = effect
                event = type("E", (), {"client": None, "target": type("T", (), {"value": button})()})()
                send.reset_mock()
                self.app._on_rgb(event)
                send.assert_called_once_with(None, expected)


if __name__ == "__main__":
    unittest.main()
