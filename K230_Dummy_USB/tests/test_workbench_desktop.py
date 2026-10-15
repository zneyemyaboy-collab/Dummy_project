"""桌面版：串口自动识别、设置保存、运行中切换串口。"""

import importlib.util
import tempfile
import threading
import time
import unittest
from pathlib import Path

from workbench import ports
from workbench.link import RobotLink
from workbench.simulator import SimulatedK230Serial

CH342_A = ("COM9", "USB-Enhanced-SERIAL-A CH342 (COM9)", 0x1A86, 0x55D2)
CH342_B = ("COM11", "USB-Enhanced-SERIAL-B CH342 (COM11)", 0x1A86, 0x55D2)
CH340 = ("COM5", "USB-SERIAL CH340 (COM5)", 0x1A86, 0x7523)


class PortSelectionTests(unittest.TestCase):
    def test_detects_channel_b_of_ch342(self):
        self.assertEqual(ports.detect_k230([CH340, CH342_A, CH342_B]), "COM11")
        self.assertEqual(ports.detect_k230([CH340, CH342_A]), "COM9")
        self.assertIsNone(ports.detect_k230([CH340]))

    def test_choose_port_prefers_saved_port_that_still_exists(self):
        available = [CH340, CH342_A, CH342_B]
        self.assertEqual(ports.choose_port("COM5", available), "COM5")
        self.assertEqual(ports.choose_port("COM30", available), "COM11")
        self.assertEqual(ports.choose_port("COM30", []), "COM30")
        self.assertEqual(ports.choose_port(None, []), ports.DEFAULT_PORT)

    def test_settings_round_trip_and_tolerate_corrupt_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "workbench" / "settings.json"
            self.assertEqual(ports.load_settings(path), {})
            self.assertTrue(ports.save_settings({"port": "COM7"}, path))
            self.assertTrue(ports.save_settings({"other": 1}, path))
            self.assertEqual(ports.load_settings(path), {"port": "COM7", "other": 1})
            path.write_text("{broken", encoding="utf-8")
            self.assertEqual(ports.load_settings(path), {})


class InstallerBundleTests(unittest.TestCase):
    """安装版没有源码树：运行时读取的文件必须都在 packaging/bundle_files.py 的清单里。"""

    @unittest.skipUnless(importlib.util.find_spec("viser") is not None,
                         "需要 viser（工作台虚拟环境）")
    def test_every_runtime_file_is_bundled(self):
        import re

        root = Path(__file__).resolve().parents[1]
        spec = importlib.util.spec_from_file_location(
            "bundle_files", root / "packaging" / "bundle_files.py")
        bundle = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bundle)
        bundled = bundle.bundled_relative_paths(root)

        from tools.grasp import auto_grasp, cube_localization, grasp_planner, tool_tcp
        from workbench import scene

        required = [auto_grasp.BOARD_PATH, auto_grasp.PROFILE_PATH,
                    auto_grasp.OVERRIDE_PROFILE_PATH, grasp_planner.BOARD_PATH,
                    grasp_planner.COLLISION_PROFILE_PATH, cube_localization.MODEL_PATH,
                    tool_tcp.DEFAULT_CONFIG, scene.VISION_MODEL_PATH, scene.GRIPPER_TCP_PATH,
                    scene.BOARD_CONFIG_PATH, scene.BOARD_IMAGE_PATH]
        # 抓取前核对哈希的板端源码（2026-10-15 安装版漏打包的就是它们）
        source = (root / "tools" / "grasp" / "auto_grasp.py").read_text(encoding="utf-8")
        board_files = {name for name in re.findall(r'"(\w+\.py)"', source)
                       if (root / "canmv" / name).is_file()}
        self.assertTrue({"grasp_observer.py", "vision_geometry.py"} <= board_files)
        required += [root / "canmv" / name for name in board_files]
        for path in required:
            if not Path(path).exists():
                continue   # 开发机上本来就没有的可选文件（例如未建立的放置位视角）
            relative = Path(path).resolve().relative_to(root).as_posix()
            self.assertIn(relative, bundled, "安装包缺少运行时文件")


class SwitchPortTests(unittest.TestCase):
    def setUp(self):
        self.opened = []

        def factory(**kwargs):
            self.opened.append(kwargs.get("port"))
            return SimulatedK230Serial(**kwargs)

        self.link = RobotLink("COM_A", serial_factory=factory, simulated=False)

    def tearDown(self):
        self.link.close()

    def _wait(self, predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.02)
        return False

    def test_switch_reconnects_on_new_port(self):
        self.assertTrue(self._wait(lambda: self.link.snapshot().feedback_fresh))
        ok, _ = self.link.switch_port("COM_B")
        self.assertTrue(ok)
        self.assertTrue(self._wait(lambda: self.link.snapshot().connected and
                                   self.link.snapshot().port == "COM_B"))
        self.assertEqual(self.link.cli.link.port, "COM_B")

    def test_switch_refused_while_task_owns_serial_and_for_empty_port(self):
        self.assertTrue(self._wait(lambda: self.link.snapshot().feedback_fresh))
        self.assertFalse(self.link.switch_port("  ")[0])
        release = threading.Event()
        self.assertTrue(self.link._start_task("占用串口", (),
                                              lambda port, emit, on_stage: release.wait(5))[0])
        try:
            self.assertTrue(self._wait(self.link._task_running))
            ok, message = self.link.switch_port("COM_B")
            self.assertFalse(ok)
            self.assertIn("独占任务", message)
            self.assertEqual(self.link.cli.port, "COM_A")
        finally:
            release.set()

    def test_simulated_link_has_no_port_to_switch(self):
        link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True)
        try:
            self.assertFalse(link.switch_port("COM3")[0])
        finally:
            link.close()


if __name__ == "__main__":
    unittest.main()
