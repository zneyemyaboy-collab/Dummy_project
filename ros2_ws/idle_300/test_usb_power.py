"""双 USB CDC 纯相机模式与单 USB CDC 旧模式电源管理单元测试（纯 mock，无硬件访问）。"""
from __future__ import annotations

import ast
import builtins
import contextlib
import json
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest import mock

from tools.imitation import direct_boards
import idle_guard


def _port(device: str, vid: int, pid: int, serial_number: str = "", hwid: str = "") -> types.SimpleNamespace:
    return types.SimpleNamespace(
        device=device,
        vid=vid,
        pid=pid,
        serial_number=serial_number,
        hwid=hwid,
    )


def _make_rig_ports(
    cdc_devices: list[str],
    *,
    include_ref: bool = True,
    include_ch1: bool = True,
    include_ch2: bool = True,
) -> list[types.SimpleNamespace]:
    ports: list[types.SimpleNamespace] = []
    if include_ref:
        ports.append(_port("COM3", idle_guard.REF_VID, idle_guard.REF_PID, idle_guard.REF_SERIAL))
    if include_ch1:
        ports.append(_port("COM11", idle_guard.CH342_VID, idle_guard.CH342_PID, idle_guard.CH342_SERIALS[0]))
    if include_ch2:
        ports.append(_port("COM12", idle_guard.CH342_VID, idle_guard.CH342_PID, idle_guard.CH342_SERIALS[1]))
    for dev in cdc_devices:
        ports.append(_port(dev, idle_guard.AUX_VID, idle_guard.AUX_PID, ""))
    return ports


class _FakeSerial:
    def __init__(
        self,
        *,
        events: list[str],
        instances: list["_FakeSerial"],
        busy_ports: set[str] | None = None,
        fail_open_ports: set[str] | None = None,
        port=None,
        baudrate=115200,
        timeout=0.08,
        write_timeout=1.5,
    ) -> None:
        self._events = events
        self._busy_ports = busy_ports or set()
        self._fail_open_ports = fail_open_ports or set()
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.write_timeout = write_timeout
        self.dtr = True
        self.rts = True
        self.is_open = False
        self.closed = False
        self.close_count = 0
        instances.append(self)

    @property
    def in_waiting(self) -> int:
        return 4 if self.port in self._busy_ports else 0

    def open(self) -> None:
        if self.port in self._fail_open_ports:
            raise OSError(f"cannot open {self.port}")
        self.is_open = True
        self._events.append(f"open:{self.port}")

    def close(self) -> None:
        self.is_open = False
        self.closed = True
        self.close_count += 1
        self._events.append(f"close:{self.port}")


class _FakeProfiles:
    def __init__(self, confirmed: bool = True) -> None:
        self._confirmed = confirmed

    def confirmed(self) -> bool:
        return self._confirmed


class _FakePowerModule(types.ModuleType):
    def __init__(self, initially_low: bool = False, confirm: bool = True) -> None:
        super().__init__("standby_power")
        self._confirm = confirm
        self._profiles = _FakeProfiles(confirm) if initially_low else None
        self.calls: list[tuple[bool, bool]] = []

    def set_low_power(self, enable: bool, sync: bool) -> None:
        self.calls.append((enable, sync))
        self._profiles = _FakeProfiles(self._confirm) if enable else None


class _FakeDomain:
    def __init__(self, profile: int, governor: str, freq: int) -> None:
        self._profile = profile
        self._governor = governor
        self._freq = freq

    def get_profile(self) -> int:
        return self._profile

    def get_governor(self) -> str:
        return self._governor

    def get_freq(self) -> int:
        return self._freq


def _make_controller_module(motion_armed: object = False, maintenance_armed: object = False) -> types.ModuleType:
    mod = types.ModuleType("dummy_controller")

    class _Ctrl:
        def authorization_status(self, refresh: bool = False) -> dict:
            return {
                "motion_armed": motion_armed,
                "maintenance_armed": maintenance_armed,
            }

    mod.get_controller = lambda: _Ctrl()
    return mod


def _exec_board_code(
    *,
    wrist: bool,
    mode: str,
    camera_only: bool | None = None,
    sdcard_files: list[str] | None = None,
    board_globals: dict | None = None,
    extra_modules: dict[str, object] | None = None,
    initially_low: bool = False,
    confirm_low: bool = True,
) -> tuple[str, _FakePowerModule, dict]:
    """在纯内存 mock 环境中执行 direct_boards._CODE，禁止打开读取任何文件。"""
    ns: dict = {}
    if board_globals:
        ns.update(board_globals)

    power_mod = _FakePowerModule(initially_low=initially_low, confirm=confirm_low)
    mpp_mod = types.ModuleType("mpp")
    mpp_mod.pm = types.SimpleNamespace(
        cpu=_FakeDomain(0, "manual", 800_000_000),
        kpu=_FakeDomain(0, "manual", 400_000_000),
    )

    files = list(sdcard_files or [])

    def _fake_listdir(path: str) -> list[str]:
        if path != "/sdcard":
            raise FileNotFoundError(path)
        return list(files)

    with mock.patch.dict(sys.modules):
        for key in list(sys.modules):
            if (
                key in (
                    "standby_power",
                    "mpp",
                    "dummy_controller",
                    "vision_service",
                    "vision_main",
                    "calibration_capture",
                    "nn_dataset_capture",
                )
                or key.startswith("dummy_controller.")
            ):
                sys.modules.pop(key, None)
        sys.modules["standby_power"] = power_mod
        sys.modules["mpp"] = mpp_mod
        if extra_modules:
            for k, v in extra_modules.items():
                sys.modules[k] = v  # type: ignore[assignment]

        exec(direct_boards._CODE, ns)
        fn = ns["_direct_board_clock"]

        with mock.patch.object(os, "listdir", side_effect=_fake_listdir):
            with mock.patch.object(builtins, "open", side_effect=AssertionError("禁止读取板端文件内容")):
                if camera_only is None:
                    res = fn(wrist, mode)
                else:
                    res = fn(wrist, mode, camera_only)

    return res, power_mod, ns


class TestBoardCodeOnDevice(unittest.TestCase):
    """板端 _CODE 逻辑与安全门禁测试。"""

    def test_code_is_pure_ascii(self) -> None:
        self.assertTrue(direct_boards._CODE.isascii())

    def test_top_rejects_dual_usb_wrist_marker(self) -> None:
        res, power, _ = _exec_board_code(
            wrist=False,
            mode="sleep",
            sdcard_files=["boot.py", "main.py", "dual_usb_wrist.marker"],
            board_globals={"_LP_TOP_CLOSED": True},
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertIn("wrist marker", res)
        self.assertEqual(power.calls, [])

    def test_top_requires_lp_top_closed_true(self) -> None:
        for globs in ({}, {"_LP_TOP_CLOSED": False}):
            res, power, _ = _exec_board_code(
                wrist=False,
                mode="sleep",
                sdcard_files=["boot.py", "main.py"],
                board_globals=globs,
            )
            self.assertTrue(res.startswith("NOT_READY "))
            self.assertEqual(power.calls, [])

    def test_top_ok_without_wrist_marker(self) -> None:
        res, power, _ = _exec_board_code(
            wrist=False,
            mode="sleep",
            sdcard_files=["boot.py", "main.py"],
            board_globals={"_LP_TOP_CLOSED": True},
        )
        clocks, low, auth = ast.literal_eval(res)
        self.assertEqual(len(clocks), 2)
        self.assertTrue(low)
        self.assertIsNone(auth)
        self.assertEqual(power.calls, [(True, True)])

    def test_top_rejects_camera_only_flag(self) -> None:
        res, power, _ = _exec_board_code(
            wrist=False,
            mode="status",
            camera_only=True,
            sdcard_files=[],
            board_globals={"_LP_TOP_CLOSED": True},
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertEqual(power.calls, [])

    def test_legacy_single_cdc_wrist_two_arg_interface_enforces_locks(self) -> None:
        # 缺 dummy_controller 必须拒绝
        res, power, _ = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=None,
            sdcard_files=["dual_usb_wrist.marker"],
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertEqual(power.calls, [])

        # 任一把锁非 False 必须拒绝
        for locks in ((True, False), (False, True), (None, False)):
            res, power, _ = _exec_board_code(
                wrist=True,
                mode="sleep",
                camera_only=None,
                sdcard_files=[],
                extra_modules={"dummy_controller": _make_controller_module(*locks)},
            )
            self.assertTrue(res.startswith("NOT_READY "))
            self.assertEqual(power.calls, [])

        # 两把锁均为 False 时通过并返回 (False, False)
        res, power, _ = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=None,
            sdcard_files=[],
            extra_modules={"dummy_controller": _make_controller_module(False, False)},
        )
        _, low, auth = ast.literal_eval(res)
        self.assertTrue(low)
        self.assertEqual(auth, (False, False))
        self.assertEqual(power.calls, [(True, True)])

    def test_dual_usb_wrist_camera_only_allows_missing_lp_top_closed_and_system_boot_main(self) -> None:
        # 首次新板无 _LP_TOP_CLOSED，含系统 boot.py / main.py（绝不读取内容）
        res, power, ns = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=True,
            sdcard_files=["boot.py", "main.py", "dual_usb_wrist.marker"],
            board_globals={},
        )
        _, low, auth = ast.literal_eval(res)
        self.assertTrue(low)
        self.assertEqual(auth, "camera_only")
        self.assertNotEqual(auth, (False, False))
        self.assertEqual(power.calls, [(True, True)])
        self.assertNotIn("_LP_TOP_CLOSED", ns)

        # wake 同样有效
        res_wake, power_wake, _ = _exec_board_code(
            wrist=True,
            mode="wake",
            camera_only=True,
            sdcard_files=["boot.py", "main.py", "dual_usb_wrist.marker"],
            board_globals={"_LP_TOP_CLOSED": True},
            initially_low=True,
        )
        _, low_wake, auth_wake = ast.literal_eval(res_wake)
        self.assertFalse(low_wake)
        self.assertEqual(auth_wake, "camera_only")
        self.assertEqual(power_wake.calls, [(False, True)])

    def test_dual_usb_wrist_camera_only_rejects_lp_top_closed_false(self) -> None:
        res, power, ns = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=True,
            sdcard_files=["boot.py", "main.py", "dual_usb_wrist.marker"],
            board_globals={"_LP_TOP_CLOSED": False},
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertEqual(power.calls, [])
        # 不得自动关相机
        self.assertIs(ns["_LP_TOP_CLOSED"], False)

    def test_dual_usb_wrist_camera_only_requires_marker(self) -> None:
        res, power, _ = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=True,
            sdcard_files=["boot.py", "main.py"],
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertIn("marker", res)
        self.assertEqual(power.calls, [])

    def test_dual_usb_wrist_camera_only_rejects_dummy_controller_active_or_files(self) -> None:
        # 活动模块 dummy_controller
        res, power, _ = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            extra_modules={"dummy_controller": _make_controller_module(False, False)},
        )
        self.assertTrue(res.startswith("NOT_READY "))
        self.assertEqual(power.calls, [])

        # 子模块活动 dummy_controller.state
        res_sub, power_sub, _ = _exec_board_code(
            wrist=True,
            mode="sleep",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            extra_modules={"dummy_controller.state": types.ModuleType("dummy_controller.state")},
        )
        self.assertTrue(res_sub.startswith("NOT_READY "))
        self.assertEqual(power_sub.calls, [])

        # SD 卡含 dummy_controller.py 或 offline_motion_test 标志
        for bad_file in (
            "dummy_controller.py",
            "offline_motion_test.enable",
            "offline_motion_test.running",
            "offline_motion_test.flag",
        ):
            res_f, power_f, _ = _exec_board_code(
                wrist=True,
                mode="sleep",
                camera_only=True,
                sdcard_files=["boot.py", "main.py", "dual_usb_wrist.marker", bad_file],
            )
            self.assertTrue(res_f.startswith("NOT_READY "), msg=f"should reject {bad_file}")
            self.assertEqual(power_f.calls, [])

    def test_dual_usb_wrist_camera_only_keeps_common_safety_gates(self) -> None:
        # _CW_STATE 占用
        res, _, _ = _exec_board_code(
            wrist=True,
            mode="status",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            board_globals={"_CW_STATE": object()},
        )
        self.assertTrue(res.startswith("NOT_READY "))

        # LCD 占用
        res, _, _ = _exec_board_code(
            wrist=True,
            mode="status",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            board_globals={"_vs_lcd_on": True},
        )
        self.assertTrue(res.startswith("NOT_READY "))

        # vision_service 未停止
        vs_mod = types.ModuleType("vision_service")
        vs_mod.get_service = lambda: types.SimpleNamespace(
            status=lambda _r: {"state": "RUNNING", "thread_running": True}
        )
        res, _, _ = _exec_board_code(
            wrist=True,
            mode="status",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            extra_modules={"vision_service": vs_mod},
        )
        self.assertTrue(res.startswith("NOT_READY "))

        # vision_main.camera_lent() 为 True
        vm_mod = types.ModuleType("vision_main")
        vm_mod.camera_lent = lambda: True
        res, _, _ = _exec_board_code(
            wrist=True,
            mode="status",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            extra_modules={"vision_main": vm_mod},
        )
        self.assertTrue(res.startswith("NOT_READY "))

        # calibration_capture 占用
        cap_mod = types.ModuleType("calibration_capture")
        cap_mod._session = types.SimpleNamespace(state="RUNNING")
        res, _, _ = _exec_board_code(
            wrist=True,
            mode="status",
            camera_only=True,
            sdcard_files=["dual_usb_wrist.marker"],
            extra_modules={"calibration_capture": cap_mod},
        )
        self.assertTrue(res.startswith("NOT_READY "))


class TestDirectBoardsHost(unittest.TestCase):
    """direct_boards.Boards 单/双 CDC 识别、核验、读写与异常释放串口测试。"""

    def _patch_serial_and_ws(
        self,
        *,
        ports: list[types.SimpleNamespace],
        events: list[str],
        instances: list[_FakeSerial],
        call_handler,
        busy_ports: set[str] | None = None,
        fail_open_ports: set[str] | None = None,
    ) -> contextlib.ExitStack:
        stack = contextlib.ExitStack()
        stack.enter_context(mock.patch.object(direct_boards.time, "sleep", return_value=None))
        stack.enter_context(mock.patch.object(direct_boards.list_ports, "comports", return_value=ports))
        stack.enter_context(
            mock.patch.object(
                direct_boards.serial,
                "Serial",
                side_effect=lambda **kw: _FakeSerial(
                    events=events,
                    instances=instances,
                    busy_ports=busy_ports,
                    fail_open_ports=fail_open_ports,
                    **kw,
                ),
            )
        )

        @contextlib.contextmanager
        def _fake_borrowed(port, _tag):
            yield port

        stack.enter_context(mock.patch.object(direct_boards.ws, "_borrowed", side_effect=_fake_borrowed))
        stack.enter_context(mock.patch.object(direct_boards.ws, "_call", side_effect=call_handler))
        return stack

    def test_single_cdc_legacy_flow_unchanged(self) -> None:
        ports = _make_rig_ports(["COM14"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        calls: list[tuple[str, str]] = []

        hw = types.SimpleNamespace(
            cam_wrist_ctrl="COM10",
            cam_wrist_repl="COM11",
            cam_top_ctrl="COM12",
            cam_top_otg="COM14",
        )

        def _fake_call(repl, _code, expr):
            calls.append((repl.port, expr))
            clocks = ((0, "manual", 800_000_000), (0, "manual", 400_000_000))
            if repl.port == "COM14":
                return repr((clocks, False, None))
            return repr((clocks, False, (False, False)))

        with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=_fake_call):
            with mock.patch.object(direct_boards, "detect_hardware_ports", return_value=hw) as mock_hw:
                with mock.patch.object(direct_boards, "detect_dual_ports", side_effect=AssertionError("单CDC不应调用dual")) as mock_dual:
                    with mock.patch.object(direct_boards, "verify_open_port", side_effect=AssertionError("单CDC不应调用verify")) as mock_verify:
                        with direct_boards.Boards() as boards:
                            self.assertFalse(boards.dual_usb)
                            top_info = boards.read("top", "status")
                            wrist_info = boards.read("wrist", "status")

        mock_hw.assert_called_once()
        mock_dual.assert_not_called()
        mock_verify.assert_not_called()
        self.assertEqual(top_info["port"], "COM14")
        self.assertIsNone(top_info["auth"])
        self.assertFalse(top_info["camera_only"])
        self.assertEqual(wrist_info["port"], "COM11")
        self.assertEqual(wrist_info["auth"], (False, False))
        self.assertFalse(wrist_info["camera_only"])
        self.assertEqual(
            calls,
            [
                ("COM14", "_direct_board_clock(False, 'status')"),
                ("COM11", "_direct_board_clock(True, 'status')"),
            ],
        )
        self.assertTrue(all(s.closed for s in instances))

    def test_dual_cdc_verifies_after_opening_both_and_uses_camera_only(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        calls: list[tuple[str, str]] = []

        dual_obj = types.SimpleNamespace(cam_top_otg="COM14", cam_wrist_otg="COM15")

        def _fake_verify(ser, role):
            self.assertTrue(ser.is_open)
            events.append(f"verify:{role}:{ser.port}")

        def _fake_call(repl, _code, expr):
            events.append(f"call:{repl.port}:{expr}")
            calls.append((repl.port, expr))
            clocks = ((0, "manual", 400_000_000), (0, "manual", 200_000_000))
            if repl.port == "COM14":
                return repr((clocks, True, None))
            return repr((clocks, True, "camera_only"))

        fake_usb_roles = types.ModuleType("tools.imitation.usb_roles")
        fake_usb_roles.detect_dual_ports = mock.Mock(return_value=dual_obj)
        fake_usb_roles.verify_open_port = mock.Mock(side_effect=_fake_verify)

        with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=_fake_call):
            with mock.patch.dict(sys.modules, {"tools.imitation.usb_roles": fake_usb_roles}):
                with mock.patch.object(direct_boards, "detect_hardware_ports", side_effect=AssertionError("双CDC不应回退单CDC")):
                    with direct_boards.Boards() as boards:
                        self.assertTrue(boards.dual_usb)
                        top_res = boards.read("top", "sleep")
                        wrist_res = boards.read("wrist", "sleep")

        fake_usb_roles.detect_dual_ports.assert_called_once_with()
        self.assertEqual(fake_usb_roles.verify_open_port.call_count, 2)
        # 严格校验顺序：先打开两个串口，再分别 verify_open_port('top'/'wrist')，最后才读写
        self.assertEqual(
            events[:6],
            [
                "open:COM14",
                "open:COM15",
                "verify:top:COM14",
                "verify:wrist:COM15",
                "call:COM14:_direct_board_clock(False, 'sleep')",
                "call:COM15:_direct_board_clock(True, 'sleep', True)",
            ],
        )
        self.assertEqual(top_res["port"], "COM14")
        self.assertIsNone(top_res["auth"])
        self.assertFalse(top_res["camera_only"])
        self.assertEqual(wrist_res["port"], "COM15")
        self.assertEqual(wrist_res["auth"], "camera_only")
        self.assertTrue(wrist_res["camera_only"])
        self.assertNotIn("COM11", [s.port for s in instances])
        self.assertTrue(all(s.closed for s in instances))

    def test_dual_cdc_verify_failure_closes_all_ports_and_never_falls_back(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        dual_obj = types.SimpleNamespace(cam_top_otg="COM14", cam_wrist_otg="COM15")

        def _fail_on_wrist(ser, role):
            events.append(f"verify:{role}:{ser.port}")
            if role == "wrist":
                raise RuntimeError("chip id mismatch")

        with self._patch_serial_and_ws(
            ports=ports,
            events=events,
            instances=instances,
            call_handler=mock.Mock(side_effect=AssertionError("核验失败不得读写")),
        ):
            with mock.patch.object(direct_boards, "detect_dual_ports", return_value=dual_obj):
                with mock.patch.object(direct_boards, "verify_open_port", side_effect=_fail_on_wrist):
                    with mock.patch.object(direct_boards, "detect_hardware_ports", side_effect=AssertionError("禁止回退单CDC")):
                        b = direct_boards.Boards()
                        with self.assertRaisesRegex(RuntimeError, "chip id mismatch"):
                            with b:
                                pass
                        # 失败后不可读写
                        with self.assertRaises(RuntimeError):
                            b.read("wrist", "status")

        self.assertEqual(len(instances), 2)
        self.assertTrue(all(s.closed for s in instances))

    def test_dual_cdc_detect_failure_never_falls_back_to_single_cdc(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []

        with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=mock.Mock()):
            with mock.patch.object(direct_boards, "detect_dual_ports", side_effect=RuntimeError("dual detect failed")):
                with mock.patch.object(direct_boards, "detect_hardware_ports", side_effect=AssertionError("禁止回退单CDC")):
                    with self.assertRaisesRegex(RuntimeError, "dual detect failed"):
                        with direct_boards.Boards():
                            pass
        self.assertEqual(instances, [])

    def test_dual_cdc_rejects_com11_ch342_port(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        bad_dual = types.SimpleNamespace(cam_top_otg="COM14", cam_wrist_otg="COM11")

        with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=mock.Mock()):
            with mock.patch.object(direct_boards, "detect_dual_ports", return_value=bad_dual):
                with self.assertRaises(RuntimeError):
                    with direct_boards.Boards():
                        pass
        self.assertEqual(instances, [])

    def test_dual_cdc_second_port_busy_releases_first_port(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        dual_obj = types.SimpleNamespace(cam_top_otg="COM14", cam_wrist_otg="COM15")

        with self._patch_serial_and_ws(
            ports=ports,
            events=events,
            instances=instances,
            call_handler=mock.Mock(),
            busy_ports={"COM15"},
        ):
            with mock.patch.object(direct_boards, "detect_dual_ports", return_value=dual_obj):
                with mock.patch.object(direct_boards, "verify_open_port", side_effect=AssertionError("未全开不得核验")):
                    with self.assertRaisesRegex(RuntimeError, "有活动"):
                        with direct_boards.Boards():
                            pass

        self.assertEqual(len(instances), 2)
        self.assertTrue(all(s.closed for s in instances))

    def test_dual_cdc_wrist_rejects_forged_controller_auth(self) -> None:
        ports = _make_rig_ports(["COM14", "COM15"])
        events: list[str] = []
        instances: list[_FakeSerial] = []
        dual_obj = types.SimpleNamespace(cam_top_otg="COM14", cam_wrist_otg="COM15")

        def _forged_call(_repl, _code, _expr):
            clocks = ((0, "manual", 800_000_000), (0, "manual", 400_000_000))
            return repr((clocks, False, (False, False)))

        with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=_forged_call):
            with mock.patch.object(direct_boards, "detect_dual_ports", return_value=dual_obj):
                with mock.patch.object(direct_boards, "verify_open_port", return_value=None):
                    with self.assertRaisesRegex(RuntimeError, "纯相机腕部状态无效"):
                        with direct_boards.Boards() as boards:
                            boards.read("wrist", "status")

        self.assertTrue(all(s.closed for s in instances))

    def test_rejects_zero_or_three_cdc_ports(self) -> None:
        for cdc_list in ([], ["COM14", "COM15", "COM16"]):
            ports = _make_rig_ports(cdc_list)
            events: list[str] = []
            instances: list[_FakeSerial] = []
            with self._patch_serial_and_ws(ports=ports, events=events, instances=instances, call_handler=mock.Mock()):
                with self.assertRaises(RuntimeError):
                    with direct_boards.Boards():
                        pass
            self.assertEqual(instances, [])


class TestIdleGuardDualAndSingleCDC(unittest.TestCase):
    """idle_guard 设备计数、放行规则与忙碌/安全保护测试。"""

    def test_check_devices_allows_one_or_two_abd1_and_annotates_count(self) -> None:
        res1 = idle_guard.check_devices_present(comports_fn=lambda: _make_rig_ports(["COM14"]))
        self.assertTrue(res1["all_present"])
        self.assertEqual(res1["aux_abd1_count"], 1)
        self.assertEqual(res1["usb_cdc_count"], 1)
        self.assertTrue(res1["aux_abd1_unique"])
        self.assertTrue(res1["aux_abd1_valid"])
        self.assertEqual(res1["usb_mode"], "single_cdc")

        res2 = idle_guard.check_devices_present(comports_fn=lambda: _make_rig_ports(["COM14", "COM15"]))
        self.assertTrue(res2["all_present"])
        self.assertEqual(res2["aux_abd1_count"], 2)
        self.assertEqual(res2["usb_cdc_count"], 2)
        self.assertFalse(res2["aux_abd1_unique"])
        self.assertTrue(res2["aux_abd1_valid"])
        self.assertEqual(res2["usb_mode"], "dual_cdc")

    def test_check_devices_rejects_zero_or_three_abd1_and_missing_ref_or_ch342(self) -> None:
        for cdc_list in ([], ["COM14", "COM15", "COM16"]):
            res = idle_guard.check_devices_present(comports_fn=lambda c=cdc_list: _make_rig_ports(c))
            self.assertFalse(res["all_present"])
            self.assertEqual(res["aux_abd1_count"], len(cdc_list))
            self.assertEqual(res["usb_cdc_count"], len(cdc_list))
            self.assertFalse(res["aux_abd1_valid"])
            self.assertEqual(res["usb_mode"], "invalid")

        # 缺 REF 或任一 CH342 均不放行
        for kwargs in (
            {"include_ref": False},
            {"include_ch1": False},
            {"include_ch2": False},
        ):
            res = idle_guard.check_devices_present(
                comports_fn=lambda kw=kwargs: _make_rig_ports(["COM14", "COM15"], **kw)
            )
            self.assertFalse(res["all_present"])
            self.assertEqual(res["usb_cdc_count"], 2)

    def test_busy_protection_preserved(self) -> None:
        class _FakeProc:
            def __init__(self, pid: int, name: str, user: str, cmdline: list[str]) -> None:
                self.info = {"pid": pid, "name": name}
                self._user = user
                self._cmdline = cmdline

            def username(self) -> str:
                return self._user

            def cmdline(self) -> list[str]:
                return list(self._cmdline)

        fake_psutil = types.SimpleNamespace(
            NoSuchProcess=RuntimeError,
            AccessDenied=PermissionError,
            ZombieProcess=OSError,
            Process=lambda pid: _FakeProc(pid, "python.exe", "PC\\user", ["python.exe", "idle_guard.py"]),
            process_iter=lambda _attrs: [
                _FakeProc(100, "python.exe", "PC\\user", ["python.exe", "idle_guard.py", "status"]),
                _FakeProc(200, "python.exe", "PC\\user", ["python.exe", "-m", "tools.imitation.direct_boards"]),
            ],
        )
        busy, reason = idle_guard.detect_robot_activity(psutil_mod=fake_psutil, current_pid=1, current_user="user")
        self.assertTrue(busy)
        self.assertIn("K230", reason)

    def test_ref_unsafe_rejects_sleep_without_opening_boards(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = idle_guard.GuardPaths.from_state_dir(Path(tmp))

            @contextlib.contextmanager
            def _fake_usb_device(standby=True):
                yield types.SimpleNamespace(
                    power=lambda: {"low": False},
                    snapshot=lambda: {"flags": 1, "state": 0, "fault": 0},
                )

            boards_cls = mock.Mock(side_effect=AssertionError("REF不安全时不得打开Boards"))
            outcome, msg, result = idle_guard._perform_auto_sleep(
                paths,
                is_cancelled=lambda: False,
                usb_device_ctx=_fake_usb_device,
                boards_ctx=boards_cls,
                switch_fn=mock.Mock(),
            )
            self.assertEqual(outcome, "rejected")
            self.assertIsNone(result)
            self.assertIn("拒绝自动休眠", msg)
            boards_cls.assert_not_called()

    def test_daemon_runs_idle_timer_with_dual_cdc_and_annotates_status(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            paths = idle_guard.GuardPaths.from_state_dir(Path(tmp))
            now = [100.0]

            def _mono() -> float:
                return now[0]

            def _sleep(sec: float) -> None:
                now[0] += sec

            class _StubTimer:
                def reset(self, _t: float) -> None:
                    pass

                def tick(self, _t: float, _busy: bool) -> bool:
                    return False

            idle_psutil = types.SimpleNamespace(
                NoSuchProcess=RuntimeError,
                AccessDenied=PermissionError,
                ZombieProcess=OSError,
                Process=lambda pid: types.SimpleNamespace(username=lambda: "user"),
                process_iter=lambda _attrs: [],
            )

            rc = idle_guard.run_daemon(
                paths,
                poll_interval=3.0,
                max_ticks=2,
                sleep_fn=_sleep,
                monotonic_fn=_mono,
                comports_fn=lambda: _make_rig_ports(["COM14", "COM15"]),
                psutil_mod=idle_psutil,
                idle_timer_cls=_StubTimer,
                switch_fn=mock.Mock(),
            )
            self.assertEqual(rc, 0)
            status = json.loads(paths.status_file.read_text(encoding="utf-8"))
            self.assertEqual(status["state"], "空闲计时中")
            self.assertEqual(status["devices"]["aux_abd1_count"], 2)
            self.assertEqual(status["devices"]["usb_cdc_count"], 2)
            self.assertEqual(status["devices"]["usb_mode"], "dual_cdc")
            self.assertIn("USB_CDC=2", status["summary"])


if __name__ == "__main__":
    unittest.main()
