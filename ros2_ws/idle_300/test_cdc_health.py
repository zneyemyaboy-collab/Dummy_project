#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cdc_health.py 与 idle_guard.py CDC 健康探测离线单元测试（纯 mock，无硬件/无真实子进程）。"""

from __future__ import annotations

import contextlib
import ctypes
import io
import json
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
from typing import Any, Dict, List, Optional
from unittest import mock

import cdc_health
import idle_guard as ig


def _port(
    device: Any,
    vid: Optional[int] = None,
    pid: Optional[int] = None,
    serial_number: str = "",
    hwid: str = "",
) -> types.SimpleNamespace:
    return types.SimpleNamespace(
        device=device,
        vid=vid,
        pid=pid,
        serial_number=serial_number,
        hwid=hwid,
    )


def _rig_ports(cdc_devices: List[Any]) -> List[types.SimpleNamespace]:
    ports = [
        _port("COM3", ig.REF_VID, ig.REF_PID, ig.REF_SERIAL),
        _port("COM11", ig.CH342_VID, ig.CH342_PID, ig.CH342_SERIALS[0]),
        _port("COM12", ig.CH342_VID, ig.CH342_PID, ig.CH342_SERIALS[1]),
    ]
    for dev in cdc_devices:
        ports.append(_port(dev, cdc_health.AUX_VID, cdc_health.AUX_PID, ""))
    return ports


class _FakeIdleTimer:
    def __init__(self, threshold: float = 300.0, max_gap: float = 12.0) -> None:
        self.threshold = threshold
        self.max_gap = max_gap
        self.idle_start: Optional[float] = None
        self.last_now: Optional[float] = None
        self.fired = False

    def reset(self, now: float) -> None:
        self.idle_start = now
        self.last_now = now
        self.fired = False

    def tick(self, now: float, busy: bool) -> bool:
        if busy or self.last_now is None or (now - self.last_now) > self.max_gap:
            self.reset(now)
            return False
        self.last_now = now
        if self.idle_start is None:
            self.idle_start = now
        if not self.fired and (now - self.idle_start) >= self.threshold:
            self.fired = True
            return True
        return False


class _FakePsutil:
    class NoSuchProcess(Exception):
        pass

    class AccessDenied(Exception):
        pass

    class ZombieProcess(Exception):
        pass

    def Process(self, pid: int) -> Any:
        return types.SimpleNamespace(username=lambda: "WIN\\tester")

    def process_iter(self, attrs: List[str]) -> List[Any]:
        return []


class _FakeRef:
    def __init__(self, flags: int = 0, state: int = 0, fault: int = 0) -> None:
        self._frame = types.SimpleNamespace(flags=flags, state=state, fault=fault)

    def power(self) -> int:
        return 1

    def snapshot(self) -> Any:
        return self._frame


class _FakeBoards:
    def __init__(self, tracker: Optional[List[str]] = None) -> None:
        self._tracker = tracker

    def __enter__(self) -> "_FakeBoards":
        if self._tracker is not None:
            self._tracker.append("boards_open")
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._tracker is not None:
            self._tracker.append("boards_close")

    def read(self, which: str) -> Dict[str, Any]:
        return {"low": False, "board": which}


class _StrictKernel32:
    """只暴露 CreateFileW / GetCommState / CloseHandle，禁止访问任何其他 Win32 API。"""

    def __init__(
        self,
        *,
        open_handle: Any = 0x1234,
        open_err: int = 0,
        state_ok: int = 1,
        state_err: int = 0,
        close_ok: int = 1,
        close_err: int = 0,
    ) -> None:
        self._open_handle = open_handle
        self._open_err = open_err
        self._state_ok = state_ok
        self._state_err = state_err
        self._close_ok = close_ok
        self._close_err = close_err
        self.last_error = 0
        self.calls: List[tuple] = []

    def get_last_error(self) -> int:
        return self.last_error

    def set_last_error(self, val: int) -> None:
        self.last_error = val

    def CreateFileW(
        self,
        lpFileName: str,
        dwDesiredAccess: int,
        dwShareMode: int,
        lpSecurityAttributes: Any,
        dwCreationDisposition: int,
        dwFlagsAndAttributes: int,
        hTemplateFile: Any,
    ) -> Any:
        self.calls.append(
            (
                "CreateFileW",
                lpFileName,
                dwDesiredAccess,
                dwShareMode,
                lpSecurityAttributes,
                dwCreationDisposition,
                dwFlagsAndAttributes,
                hTemplateFile,
            )
        )
        self.last_error = self._open_err
        return self._open_handle

    def GetCommState(self, handle: Any, dcb_ptr: Any) -> int:
        dcb_obj = getattr(dcb_ptr, "_obj", None)
        dcb_len = getattr(dcb_obj, "DCBlength", None)
        self.calls.append(("GetCommState", handle, dcb_len))
        self.last_error = self._state_err
        return self._state_ok

    def CloseHandle(self, handle: Any) -> int:
        self.calls.append(("CloseHandle", handle))
        self.last_error = self._close_err
        return self._close_ok


class _FakePopenProc:
    """严格禁止 with 上下文退出、communicate() 和无超时 wait() 的模拟子进程。"""

    def __init__(
        self,
        cmd: List[str],
        kwargs: Dict[str, Any],
        *,
        rc: int = 0,
        timeout_on_wait: bool = False,
        timeout_on_term_wait: bool = False,
    ) -> None:
        self.cmd = list(cmd)
        self.kwargs = dict(kwargs)
        self._rc = rc
        self._timeout_on_wait = timeout_on_wait
        self._timeout_on_term_wait = timeout_on_term_wait
        self.wait_timeouts: List[Any] = []
        self.terminated = 0

    def __enter__(self) -> "_FakePopenProc":
        raise AssertionError("禁止使用 Popen 上下文管理器（__exit__ 会无限等待）")

    def __exit__(self, exc_type, exc, tb) -> None:
        raise AssertionError("禁止使用 Popen 上下文管理器")

    def communicate(self, *args: Any, **kwargs: Any) -> Any:
        raise AssertionError("禁止调用 communicate()")

    def terminate(self) -> None:
        self.terminated += 1

    def wait(self, timeout: Any = None) -> int:
        if timeout is None:
            raise AssertionError("禁止无超时 wait()")
        self.wait_timeouts.append(timeout)
        if len(self.wait_timeouts) == 1 and self._timeout_on_wait:
            raise subprocess.TimeoutExpired(self.cmd, timeout)
        if len(self.wait_timeouts) >= 2 and self._timeout_on_term_wait:
            raise subprocess.TimeoutExpired(self.cmd, timeout)
        return self._rc


class TestCdcHealthUnit(unittest.TestCase):
    def test_dcb_struct_size_is_28_bytes(self) -> None:
        self.assertEqual(ctypes.sizeof(cdc_health.DCB), 28)

    def test_valid_com_name_strict(self) -> None:
        for ok_name in ("COM1", "COM9", "COM14", "COM15", "COM256"):
            self.assertTrue(cdc_health.is_valid_com_name(ok_name), msg=ok_name)
        for bad_name in (
            "",
            None,
            15,
            "COM0",
            "COM01",
            "com15",
            "COM15 ",
            " COM15",
            "COM15\n",
            "\\\\.\\COM15",
            "COM15;whoami",
            "CON",
            "/dev/ttyACM0",
        ):
            self.assertFalse(cdc_health.is_valid_com_name(bad_name), msg=repr(bad_name))

    def test_enumerate_single_dual_and_invalid_cases(self) -> None:
        ports1, err1 = cdc_health.enumerate_cdc_ports(lambda: _rig_ports(["COM14"]))
        self.assertIsNone(err1)
        self.assertEqual(ports1, ("COM14",))

        ports2, err2 = cdc_health.enumerate_cdc_ports(lambda: _rig_ports(["COM15", "COM4"]))
        self.assertIsNone(err2)
        self.assertEqual(ports2, ("COM4", "COM15"))

        # 0 个或 3 个 1209:ABD1 均拒绝
        for bad_list in ([], ["COM14", "COM15", "COM16"]):
            ports_bad, err_bad = cdc_health.enumerate_cdc_ports(lambda b=bad_list: _rig_ports(b))
            self.assertIsNone(ports_bad)
            self.assertEqual(err_bad, ("count_invalid", cdc_health.EXIT_COUNT_INVALID))

        # 非精确 COM 名必须拒绝且不泄露原始字符串
        ports_inv, err_inv = cdc_health.enumerate_cdc_ports(lambda: _rig_ports(["COM15;SECRET_INJ"]))
        self.assertIsNone(ports_inv)
        self.assertEqual(err_inv, ("invalid_port", cdc_health.EXIT_INVALID_PORT))

        # 重复 COM 号拒绝
        ports_dup, err_dup = cdc_health.enumerate_cdc_ports(lambda: _rig_ports(["COM15", "COM15"]))
        self.assertIsNone(ports_dup)
        self.assertEqual(err_dup, ("identity_mismatch", cdc_health.EXIT_IDENTITY_MISMATCH))

        # hwid 兜底解析
        hwid_only = [_port("COM15", None, None, "", "USB VID:PID=1209:ABD1 SER=UNIT")]
        ports_hw, err_hw = cdc_health.enumerate_cdc_ports(lambda: hwid_only)
        self.assertIsNone(err_hw)
        self.assertEqual(ports_hw, ("COM15",))

        # comports 异常
        def _boom() -> List[Any]:
            raise RuntimeError("SECRET_ENUM_ERROR")

        ports_ex, err_ex = cdc_health.enumerate_cdc_ports(_boom)
        self.assertIsNone(ports_ex)
        self.assertEqual(err_ex, ("enum_failed", cdc_health.EXIT_ENUM_FAILED))

    def test_non_windows_skips_probe(self) -> None:
        report = cdc_health.probe_cdc_ports(
            platform="linux",
            comports_fn=mock.Mock(side_effect=AssertionError("非Windows不应枚举")),
            popen_fn=mock.Mock(side_effect=AssertionError("非Windows不应起子进程")),
        )
        self.assertTrue(report.ok)
        self.assertTrue(report.skipped)

        rc = cdc_health.run_single_port_probe(
            "COM15",
            platform="linux",
            comports_fn=mock.Mock(side_effect=AssertionError("非Windows不应枚举")),
            kernel32=mock.Mock(side_effect=AssertionError("非Windows不应调Win32")),
        )
        self.assertEqual(rc, cdc_health.EXIT_UNSUPPORTED_PLATFORM)

    def test_child_probe_healthy_only_calls_create_getcommstate_close(self) -> None:
        k32 = _StrictKernel32(open_handle=0x4242, state_ok=1, close_ok=1)
        rc = cdc_health.run_single_port_probe(
            "COM15",
            platform="win32",
            comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
            kernel32=k32,
            get_last_error=k32.get_last_error,
            set_last_error=k32.set_last_error,
        )
        self.assertEqual(rc, cdc_health.EXIT_OK)
        self.assertEqual(
            k32.calls,
            [
                (
                    "CreateFileW",
                    "\\\\.\\COM15",
                    cdc_health.GENERIC_READ,
                    0,
                    None,
                    cdc_health.OPEN_EXISTING,
                    cdc_health.FILE_ATTRIBUTE_NORMAL,
                    None,
                ),
                ("GetCommState", 0x4242, 28),
                ("CloseHandle", 0x4242),
            ],
        )

    def test_child_probe_re_enumerates_and_blocks_non_abd1_ports(self) -> None:
        k32 = _StrictKernel32()
        for target in ("COM3", "COM11", "COM12", "COM99"):
            rc = cdc_health.run_single_port_probe(
                target,
                platform="win32",
                comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
                kernel32=k32,
                get_last_error=k32.get_last_error,
                set_last_error=k32.set_last_error,
            )
            self.assertEqual(rc, cdc_health.EXIT_IDENTITY_MISMATCH, msg=target)
        self.assertEqual(k32.calls, [])

        # 非法端口参数直接拒绝，连枚举都不调用
        rc_bad = cdc_health.run_single_port_probe(
            "\\\\.\\COM15",
            platform="win32",
            comports_fn=mock.Mock(side_effect=AssertionError("非法参数不应枚举")),
            kernel32=k32,
        )
        self.assertEqual(rc_bad, cdc_health.EXIT_INVALID_PORT)

    def test_child_probe_win32_failure_classifications(self) -> None:
        # 1) 访问拒绝（ERROR_ACCESS_DENIED=5 / ERROR_SHARING_VIOLATION=32）
        for err_code in (5, 32):
            k32 = _StrictKernel32(open_handle=cdc_health.INVALID_HANDLE_VALUE, open_err=err_code)
            rc = cdc_health.run_single_port_probe(
                "COM15",
                platform="win32",
                comports_fn=lambda: _rig_ports(["COM15"]),
                kernel32=k32,
                get_last_error=k32.get_last_error,
                set_last_error=k32.set_last_error,
            )
            self.assertEqual(rc, cdc_health.EXIT_ACCESS_DENIED)
            self.assertEqual(len(k32.calls), 1)  # 未调用 GetCommState / CloseHandle

        # 2) 打开时设备断开（ERROR_FILE_NOT_FOUND=2 / ERROR_DEVICE_NOT_CONNECTED=1167）
        for err_code in (2, 1167):
            k32 = _StrictKernel32(open_handle=cdc_health.INVALID_HANDLE_VALUE, open_err=err_code)
            rc = cdc_health.run_single_port_probe(
                "COM15",
                platform="win32",
                comports_fn=lambda: _rig_ports(["COM15"]),
                kernel32=k32,
                get_last_error=k32.get_last_error,
                set_last_error=k32.set_last_error,
            )
            self.assertEqual(rc, cdc_health.EXIT_DEVICE_DISCONNECTED)

        # 3) GetCommState 失败仍必须 CloseHandle
        k32_state = _StrictKernel32(open_handle=0x100, state_ok=0, state_err=31, close_ok=1)
        rc_state = cdc_health.run_single_port_probe(
            "COM15",
            platform="win32",
            comports_fn=lambda: _rig_ports(["COM15"]),
            kernel32=k32_state,
            get_last_error=k32_state.get_last_error,
            set_last_error=k32_state.set_last_error,
        )
        self.assertEqual(rc_state, cdc_health.EXIT_STATE_DISCONNECTED)
        self.assertEqual([c[0] for c in k32_state.calls], ["CreateFileW", "GetCommState", "CloseHandle"])

        # 4) CloseHandle 失败
        k32_close = _StrictKernel32(open_handle=0x100, state_ok=1, close_ok=0)
        rc_close = cdc_health.run_single_port_probe(
            "COM15",
            platform="win32",
            comports_fn=lambda: _rig_ports(["COM15"]),
            kernel32=k32_close,
            get_last_error=k32_close.get_last_error,
            set_last_error=k32_close.set_last_error,
        )
        self.assertEqual(rc_close, cdc_health.EXIT_CLOSE_FAILED)

    def test_subprocess_healthy_dual_cdc_verifies_cmd_and_no_pipes(self) -> None:
        spawned: List[_FakePopenProc] = []

        def fake_popen(cmd: List[str], **kwargs: Any) -> _FakePopenProc:
            p = _FakePopenProc(cmd, kwargs, rc=0)
            spawned.append(p)
            return p

        report = cdc_health.probe_cdc_ports(
            platform="win32",
            comports_fn=lambda: _rig_ports(["COM15", "COM14"]),
            popen_fn=fake_popen,
            python_exe=sys.executable,
        )
        self.assertTrue(report.ok)
        self.assertFalse(report.skipped)
        self.assertEqual(report.ports, ("COM14", "COM15"))
        self.assertEqual(len(spawned), 2)

        for proc, expected_port in zip(spawned, ("COM14", "COM15")):
            self.assertEqual(
                proc.cmd,
                [sys.executable, "-B", "-X", "utf8", str(cdc_health.SCRIPT_PATH), expected_port],
            )
            self.assertIs(proc.kwargs["shell"], False)
            self.assertEqual(proc.kwargs["stdin"], subprocess.DEVNULL)
            self.assertEqual(proc.kwargs["stdout"], subprocess.DEVNULL)
            self.assertEqual(proc.kwargs["stderr"], subprocess.DEVNULL)
            self.assertEqual(proc.kwargs["creationflags"], cdc_health.CREATE_NO_WINDOW)
            self.assertEqual(proc.wait_timeouts, [5.0])
            self.assertEqual(proc.terminated, 0)

    def test_subprocess_timeout_terminates_only_hung_child_and_bounded_wait(self) -> None:
        spawned: List[_FakePopenProc] = []

        def fake_popen(cmd: List[str], **kwargs: Any) -> _FakePopenProc:
            port = cmd[-1]
            if port == "COM15":
                p = _FakePopenProc(cmd, kwargs, timeout_on_wait=True, timeout_on_term_wait=True)
            else:
                p = _FakePopenProc(cmd, kwargs, rc=0)
            spawned.append(p)
            return p

        report = cdc_health.probe_cdc_ports(
            platform="win32",
            comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
            popen_fn=fake_popen,
        )
        self.assertFalse(report.ok)
        self.assertEqual(report.failed_port, "COM15")
        self.assertEqual(report.error_category, "timeout")
        self.assertIsNone(report.error_code)
        self.assertEqual(report.safe_error_detail(), {"port": "COM15", "category": "timeout"})
        self.assertIn("COM15", report.safe_summary())
        self.assertIn("timeout", report.safe_summary())

        self.assertEqual(len(spawned), 2)
        self.assertEqual(spawned[0].terminated, 0)
        self.assertEqual(spawned[1].terminated, 1)
        self.assertEqual(spawned[1].wait_timeouts, [5.0, 0.25])

    def test_subprocess_denied_disconnected_and_nonzero_fail_fast(self) -> None:
        cases = [
            (cdc_health.EXIT_ACCESS_DENIED, "access_denied"),
            (cdc_health.EXIT_DEVICE_DISCONNECTED, "device_disconnected"),
            (cdc_health.EXIT_STATE_DISCONNECTED, "device_disconnected"),
            (99, "nonzero_exit"),
        ]
        for exit_code, expected_cat in cases:
            spawned: List[_FakePopenProc] = []

            def fake_popen(cmd: List[str], **kwargs: Any) -> _FakePopenProc:
                p = _FakePopenProc(cmd, kwargs, rc=exit_code)
                spawned.append(p)
                return p

            report = cdc_health.probe_cdc_ports(
                platform="win32",
                comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
                popen_fn=fake_popen,
            )
            self.assertFalse(report.ok)
            self.assertEqual(report.failed_port, "COM14")
            self.assertEqual(report.error_category, expected_cat)
            self.assertEqual(report.error_code, exit_code)
            self.assertEqual(
                report.safe_error_detail(),
                {"port": "COM14", "category": expected_cat, "code": exit_code},
            )
            # COM14 失败即快速中止，不继续探测 COM15
            self.assertEqual(len(spawned), 1)


class TestIdleGuardCdcIntegration(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.paths = ig.GuardPaths.from_state_dir(Path(self._tmp.name) / "idle_300")

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_auto_sleep_healthy_probe_runs_in_lock_before_ref_and_boards(self) -> None:
        order: List[str] = []

        def healthy_probe() -> cdc_health.CdcHealthReport:
            order.append("probe")
            if ig.msvcrt is not None:
                with self.assertRaises(ig.LockBusyError):
                    with ig.file_lock(self.paths.switch_lock, blocking=False):
                        pass
            return cdc_health.CdcHealthReport(ok=True, ports=("COM14", "COM15"))

        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            order.append("ref_open")
            yield _FakeRef(flags=0, state=0, fault=0)

        def fake_switch(ref, boards, asleep: bool, cancelled=None):
            order.append("switch")
            return {"main": 0, "top": {"low": True}, "wrist": {"low": True}}

        outcome, _, res = ig._perform_auto_sleep(
            self.paths,
            is_cancelled=lambda: False,
            usb_device_ctx=fake_usb,
            boards_ctx=lambda: _FakeBoards(order),
            switch_fn=fake_switch,
            cdc_probe_fn=healthy_probe,
        )
        self.assertEqual(outcome, "slept")
        self.assertIsNotNone(res)
        self.assertEqual(order[:4], ["probe", "ref_open", "boards_open", "switch"])

    def test_auto_sleep_timeout_and_denied_never_access_ref_or_boards(self) -> None:
        for report in (
            cdc_health.CdcHealthReport(ok=False, failed_port="COM15", error_category="timeout"),
            cdc_health.CdcHealthReport(
                ok=False,
                failed_port="COM15",
                error_category="access_denied",
                error_code=cdc_health.EXIT_ACCESS_DENIED,
            ),
        ):
            usb_mock = mock.Mock(side_effect=AssertionError("CDC探测失败时不得访问REF"))
            boards_mock = mock.Mock(side_effect=AssertionError("CDC探测失败时不得打开Boards"))
            switch_mock = mock.Mock(side_effect=AssertionError("CDC探测失败时不得切换"))

            with self.assertRaises(cdc_health.CdcHealthError) as ctx:
                ig._perform_auto_sleep(
                    self.paths,
                    is_cancelled=lambda: False,
                    usb_device_ctx=usb_mock,
                    boards_ctx=boards_mock,
                    switch_fn=switch_mock,
                    cdc_probe_fn=lambda r=report: r,
                )
            self.assertIn("COM15", str(ctx.exception))
            self.assertIn(report.error_category or "", str(ctx.exception))
            usb_mock.assert_not_called()
            boards_mock.assert_not_called()
            switch_mock.assert_not_called()

    def test_daemon_polling_skips_probe_and_trigger_timeout_enters_backoff_without_ref(self) -> None:
        now_box = [1000.0]
        probe_ticks: List[float] = []

        def monotonic_fn() -> float:
            return now_box[0]

        def sleep_fn(dt: float) -> None:
            now_box[0] += dt

        def timeout_probe() -> cdc_health.CdcHealthReport:
            probe_ticks.append(now_box[0])
            return cdc_health.CdcHealthReport(
                ok=False,
                ports=("COM14", "COM15"),
                failed_port="COM15",
                error_category="timeout",
            )

        usb_mock = mock.Mock(side_effect=AssertionError("CDC超时不得打开REF"))
        boards_mock = mock.Mock(side_effect=AssertionError("CDC超时不得打开Boards"))
        switch_mock = mock.Mock(side_effect=AssertionError("CDC超时不得执行切换"))

        rc = ig.run_daemon(
            self.paths,
            poll_interval=3.0,
            max_ticks=106,
            sleep_fn=sleep_fn,
            monotonic_fn=monotonic_fn,
            comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
            psutil_mod=_FakePsutil(),
            idle_timer_cls=_FakeIdleTimer,
            switch_fn=switch_mock,
            usb_device_ctx=usb_mock,
            boards_ctx=boards_mock,
            cdc_probe_fn=timeout_probe,
        )
        self.assertEqual(rc, 0)
        # 仅在满 300s 触发点探测 1 次，3 秒轮询期间从不探测，失败后进入冷却不快速重试
        self.assertEqual(len(probe_ticks), 1)
        self.assertGreaterEqual(probe_ticks[0] - 1000.0, 300.0)
        usb_mock.assert_not_called()
        boards_mock.assert_not_called()
        switch_mock.assert_not_called()

        status = ig.read_json_safe(self.paths.status_file)
        assert status is not None
        self.assertEqual(status["state"], "异常冷却中")
        self.assertIn("COM15", status["last_error"])
        self.assertIn("timeout", status["last_error"])

        events = [
            json.loads(line)
            for line in self.paths.events_file.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
        err_events = [e for e in events if e["event"] == "auto_sleep_error"]
        self.assertEqual(len(err_events), 1)
        self.assertEqual(err_events[0]["detail"], {"cdc_error": {"port": "COM15", "category": "timeout"}})

    def test_cmd_wake_failures_report_clear_error_and_never_touch_ref(self) -> None:
        cases = [
            cdc_health.CdcHealthReport(ok=False, failed_port="COM15", error_category="timeout"),
            cdc_health.CdcHealthReport(
                ok=False,
                failed_port="COM15",
                error_category="access_denied",
                error_code=cdc_health.EXIT_ACCESS_DENIED,
            ),
            cdc_health.CdcHealthReport(
                ok=False,
                failed_port="COM15",
                error_category="device_disconnected",
                error_code=cdc_health.EXIT_DEVICE_DISCONNECTED,
            ),
        ]
        for report in cases:
            usb_mock = mock.Mock(side_effect=AssertionError("wake CDC失败不得访问REF"))
            boards_mock = mock.Mock(side_effect=AssertionError("wake CDC失败不得打开Boards"))
            switch_mock = mock.Mock(side_effect=AssertionError("wake CDC失败不得切换"))

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = ig.cmd_wake(
                    self.paths,
                    usb_device_ctx=usb_mock,
                    boards_ctx=boards_mock,
                    switch_fn=switch_mock,
                    cdc_probe_fn=lambda r=report: r,
                )
            self.assertEqual(rc, 1)
            self.assertTrue(self.paths.cancel_signal.exists())
            self.assertTrue(self.paths.reset_signal.exists())
            usb_mock.assert_not_called()
            boards_mock.assert_not_called()
            switch_mock.assert_not_called()

            out = buf.getvalue()
            self.assertIn("手动唤醒失败", out)
            self.assertIn("COM15", out)
            self.assertIn(report.error_category or "", out)

            status = ig.read_json_safe(self.paths.status_file)
            assert status is not None
            self.assertEqual(status["state"], "手动唤醒异常")
            self.assertIn("COM15", status["last_error"])

    def test_cmd_check_failures_report_clear_json_and_never_touch_ref(self) -> None:
        report = cdc_health.CdcHealthReport(
            ok=False,
            failed_port="COM15",
            error_category="access_denied",
            error_code=cdc_health.EXIT_ACCESS_DENIED,
        )
        usb_mock = mock.Mock(side_effect=AssertionError("check CDC失败不得访问REF"))
        boards_mock = mock.Mock(side_effect=AssertionError("check CDC失败不得打开Boards"))

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = ig.cmd_check(
                self.paths,
                usb_device_ctx=usb_mock,
                boards_ctx=boards_mock,
                comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
                cdc_probe_fn=lambda: report,
            )
        self.assertEqual(rc, 1)
        usb_mock.assert_not_called()
        boards_mock.assert_not_called()

        parsed = json.loads(buf.getvalue())
        self.assertIn("COM15", parsed["error"])
        self.assertIn("access_denied", parsed["error"])
        self.assertEqual(
            parsed["cdc_error"],
            {"port": "COM15", "category": "access_denied", "code": cdc_health.EXIT_ACCESS_DENIED},
        )

        events = [
            json.loads(line)
            for line in self.paths.events_file.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
        self.assertEqual(events[-1]["event"], "manual_check_cdc_error")
        self.assertEqual(
            events[-1]["detail"],
            {"cdc_error": {"port": "COM15", "category": "access_denied", "code": cdc_health.EXIT_ACCESS_DENIED}},
        )

    def test_cmd_wake_and_check_healthy_probe_run_before_ref(self) -> None:
        order: List[str] = []

        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            order.append("ref")
            yield _FakeRef()

        def ok_probe() -> cdc_health.CdcHealthReport:
            order.append("probe")
            return cdc_health.CdcHealthReport(ok=True, ports=("COM14", "COM15"))

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_w = ig.cmd_wake(
                self.paths,
                usb_device_ctx=fake_usb,
                boards_ctx=lambda: _FakeBoards(order),
                switch_fn=lambda ref, boards, asleep, cancelled=None: {"main": 1},
                cdc_probe_fn=ok_probe,
            )
        self.assertEqual(rc_w, 0)
        self.assertEqual(order[:3], ["probe", "ref", "boards_open"])

        order.clear()
        buf2 = io.StringIO()
        with contextlib.redirect_stdout(buf2):
            rc_c = ig.cmd_check(
                self.paths,
                usb_device_ctx=fake_usb,
                boards_ctx=lambda: _FakeBoards(order),
                comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
                cdc_probe_fn=ok_probe,
            )
        self.assertEqual(rc_c, 0)
        self.assertEqual(order[:3], ["probe", "ref", "boards_open"])

    def test_injected_mocks_never_probe_real_hardware(self) -> None:
        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            yield _FakeRef()

        with mock.patch.object(
            cdc_health,
            "probe_cdc_ports",
            side_effect=AssertionError("传入模拟依赖时禁止探测真实硬件"),
        ):
            outcome, _, _ = ig._perform_auto_sleep(
                self.paths,
                is_cancelled=lambda: False,
                usb_device_ctx=fake_usb,
                boards_ctx=_FakeBoards,
                switch_fn=lambda *a, **kw: {"main": 0},
            )
            self.assertEqual(outcome, "slept")

            with contextlib.redirect_stdout(io.StringIO()):
                rc_w = ig.cmd_wake(
                    self.paths,
                    usb_device_ctx=fake_usb,
                    boards_ctx=_FakeBoards,
                    switch_fn=lambda *a, **kw: {"main": 1},
                )
                rc_c = ig.cmd_check(
                    self.paths,
                    usb_device_ctx=fake_usb,
                    boards_ctx=_FakeBoards,
                    comports_fn=lambda: _rig_ports(["COM14", "COM15"]),
                )
            self.assertEqual(rc_w, 0)
            self.assertEqual(rc_c, 0)

    def test_real_hardware_paths_call_probe_before_importing_or_opening_ref(self) -> None:
        fail_report = cdc_health.CdcHealthReport(
            ok=False,
            failed_port="COM15",
            error_category="timeout",
        )
        with mock.patch.object(cdc_health, "probe_cdc_ports", return_value=fail_report) as mock_probe:
            with mock.patch.object(
                ig, "_import_usb_device", side_effect=AssertionError("探测失败不应打开REF")
            ) as mock_usb:
                with mock.patch.object(
                    ig, "_import_boards", side_effect=AssertionError("探测失败不应打开Boards")
                ):
                    with mock.patch.object(ig, "_import_comports", return_value=lambda: _rig_ports(["COM14", "COM15"])):
                        with self.assertRaises(cdc_health.CdcHealthError):
                            ig._perform_auto_sleep(self.paths, is_cancelled=lambda: False)

                        with contextlib.redirect_stdout(io.StringIO()):
                            rc_w = ig.cmd_wake(self.paths)
                            rc_c = ig.cmd_check(self.paths)

                        self.assertEqual(rc_w, 1)
                        self.assertEqual(rc_c, 1)
                        self.assertEqual(mock_probe.call_count, 3)
                        mock_usb.assert_not_called()


if __name__ == "__main__":
    unittest.main()

def test_lingering_local_probe_is_not_operator_activity():
    command = [sys.executable, "-B", "-X", "utf8", str(cdc_health.SCRIPT_PATH), "COM15"]
    assert ig._is_self_or_guard_cmdline(command)
    command[4] = "elsewhere/cdc_health.py"
    assert not ig._is_self_or_guard_cmdline(command)
