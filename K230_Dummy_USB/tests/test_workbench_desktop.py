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
        import json
        import re
        import subprocess
        import sys

        root = Path(__file__).resolve().parents[1]
        spec = importlib.util.spec_from_file_location(
            "bundle_files", root / "packaging" / "bundle_files.py")
        bundle = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(bundle)
        bundled = bundle.bundled_relative_paths(root)
        external = {relative for _, relative in bundle.external_files(root)}

        # 导入工作台与抓取流程会用到的全部模块，再扫描它们源码里的 ROOT / "..." 路径常量。
        # 在独立子进程里导入：全量跑测试时 sys.modules 里还有其他测试导入的模块
        # （如 vertical_grasp_preview），它们不在安装版运行路径上，不应计入。
        probe = subprocess.run(
            [sys.executable, "-c",
             "import json, sys\n"
             "import workbench.app\n"
             "from tools.grasp import auto_grasp\n"
             "from tools.servo import servo_modes, track_servo, stream_approach\n"
             "print(json.dumps([m.__file__ for m in list(sys.modules.values())"
             " if getattr(m, '__file__', None)]))"],
            cwd=root, capture_output=True, text=True, timeout=120, check=True)
        modules = [Path(name).resolve() for name in json.loads(probe.stdout.splitlines()[-1])]
        modules = [module for module in modules if module.is_relative_to(root) and
                   "tests" not in module.relative_to(root).parts]
        pattern = re.compile(r"ROOT(\.parent)?((?:\s*/\s*['\"][^'\"\r\n]+['\"])+)")
        checked = 0
        for module in modules:
            if module.suffix != ".py":
                continue
            for parent, chain in pattern.findall(module.read_text(encoding="utf-8")):
                parts = re.findall(r"['\"]([^'\"\r\n]+)['\"]", chain)
                relative = Path(*parts).as_posix()
                base = root.parent if parent else root
                path = base / relative
                if not path.is_file() or "grasp_runs" in relative or relative.endswith(".log"):
                    continue   # 运行时才生成的输出、或开发机上本来就没有的可选文件
                checked += 1
                if parent:
                    self.assertIn(relative, external, "安装包缺少工程外文件（%s）" % module.name)
                else:
                    self.assertIn(relative, bundled, "安装包缺少运行时文件（%s）" % module.name)
        # 抓取前核对哈希的板端源码（循环里拼接文件名，正则扫不到，单独核对）
        for name in ("grasp_observer.py", "vision_geometry.py"):
            self.assertIn("canmv/" + name, bundled)
        self.assertIn("K230/_Color_Blocks/config.py", external)
        # 随摆放变化的现场标定集中在 tools/active_calibration（RESULTS / 文件名，正则扫不到）
        from tools import active_calibration
        for path in (active_calibration.VISION_MODEL_PATH, active_calibration.BOARD_IN_BASE_PATH,
                     active_calibration.POSITION_BIAS_PATH, active_calibration.PLACE_CORRECTION_PATH):
            self.assertIn("calibration_data/results/" + path.name, bundled)
        self.assertGreaterEqual(checked, 6)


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
