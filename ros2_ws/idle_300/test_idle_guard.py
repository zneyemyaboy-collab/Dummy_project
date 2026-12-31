#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""idle_guard.py 离线单元测试（无真实硬件、无网络、无终端实体操作）。"""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import types
import unittest
from pathlib import Path
from typing import Any, Dict, List

import idle_guard as ig


class FakeIdleTimer:
    """与 idle_policy.IdleTimer 契约一致的纯状态测试替身。"""

    def __init__(self, threshold: float = 300.0, max_gap: float = 12.0) -> None:
        self.threshold = threshold
        self.max_gap = max_gap
        self.idle_start: float | None = None
        self.last_now: float | None = None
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


class FakePort:
    def __init__(
        self,
        vid: int | None = None,
        pid: int | None = None,
        serial_number: str | None = None,
        hwid: str = "",
    ) -> None:
        self.vid = vid
        self.pid = pid
        self.serial_number = serial_number
        self.hwid = hwid


def make_all_ports() -> List[FakePort]:
    return [
        FakePort(0x1209, 0x0D32, "315934803433"),
        FakePort(0x1A86, 0x55D2, "5C38089142"),
        FakePort(0x1A86, 0x55D2, "5C78108979"),
        FakePort(0x1209, 0xABD1, "AUX001"),
    ]


class FakeProc:
    def __init__(self, pid: int, name: str, cmdline: List[str], username: str = "WIN\\tester") -> None:
        self.info = {
            "pid": pid,
            "name": name,
            "cmdline": cmdline,
            "username": username,
        }


class FakePsutil:
    class NoSuchProcess(Exception):
        pass

    class AccessDenied(Exception):
        pass

    class ZombieProcess(Exception):
        pass

    def __init__(self, procs: List[FakeProc], raise_on_iter: bool = False) -> None:
        self._procs = procs
        self._raise_on_iter = raise_on_iter

    def Process(self, pid: int) -> Any:
        return types.SimpleNamespace(username=lambda: "WIN\\tester")

    def process_iter(self, attrs: List[str]) -> List[FakeProc]:
        if self._raise_on_iter:
            raise RuntimeError("psutil broken")
        return list(self._procs)


class FakeRef:
    def __init__(self, flags: int = 0, state: int = 0, fault: int = 0, power_val: int = 1) -> None:
        self._frame = types.SimpleNamespace(flags=flags, state=state, fault=fault)
        self._power = power_val

    def power(self) -> int:
        return self._power

    def snapshot(self) -> Any:
        return self._frame


class FakeBoards:
    def __init__(self, tracker: List[str] | None = None) -> None:
        self._tracker = tracker

    def __enter__(self) -> "FakeBoards":
        if self._tracker is not None:
            self._tracker.append("boards_open")
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._tracker is not None:
            self._tracker.append("boards_close")

    def read(self, which: str) -> Dict[str, Any]:
        return {"low": False, "cpu_hz": 1600000000, "kpu_hz": 800000000, "board": which}


class TestDeviceAndProcessDetection(unittest.TestCase):
    def test_devices_all_present_and_abd1_unique(self) -> None:
        res = ig.check_devices_present(comports_fn=make_all_ports)
        self.assertTrue(res["all_present"])
        self.assertTrue(res["ref"])
        self.assertTrue(res["aux_abd1_unique"])

        # 两个 1209:ABD1 不满足唯一条件
        dup_abd1 = make_all_ports() + [FakePort(0x1209, 0xABD1, "AUX002")]
        res_dup = ig.check_devices_present(comports_fn=lambda: dup_abd1)
        self.assertTrue(res_dup["all_present"])
        self.assertFalse(res_dup["aux_abd1_unique"])
        self.assertEqual(res_dup["usb_mode"], "dual_cdc")
        self.assertFalse(ig.check_devices_present(comports_fn=lambda: dup_abd1 + [FakePort(0x1209,0xABD1,"AUX003")])["all_present"])
        self.assertEqual(res_dup["aux_abd1_count"], 2)

        # 通过 hwid 兜底识别
        hwid_ports = [
            FakePort(hwid="USB VID:PID=1209:0D32 SER=315934803433"),
            FakePort(hwid="USB VID:PID=1A86:55D2 SER=5C38089142"),
            FakePort(hwid="USB VID:PID=1A86:55D2 SER=5C78108979"),
            FakePort(hwid="USB VID:PID=1209:ABD1 SER=ONLYONE"),
        ]
        res_hwid = ig.check_devices_present(comports_fn=lambda: hwid_ports)
        self.assertTrue(res_hwid["all_present"])

    def test_process_detection_ignores_vm_and_self_and_hides_cmdline(self) -> None:
        ps_idle = FakePsutil(
            [
                FakeProc(100, "pythonw.exe", ["pythonw.exe", "idle_guard.py", "run"]),
                FakeProc(101, "python.exe", ["python.exe", "idle_guard.py", "status"]),
                FakeProc(102, "vmware-vmx.exe", ["vmware-vmx.exe", "secret_vm.vmx"]),
                FakeProc(103, "vmmemwsl", []),
                FakeProc(104, "chrome.exe", ["chrome.exe", "https://example.com"]),
                FakeProc(105, "python.exe", ["python.exe", "-m", "http.server"]),
            ]
        )
        busy, reason = ig.detect_robot_activity(psutil_mod=ps_idle, current_pid=100, current_user="tester")
        self.assertFalse(busy)

        secret_token = "SUPER_SECRET_ARG_999"
        ps_busy = FakePsutil(
            [
                FakeProc(200, "python.exe", ["python.exe", "tools/imitation/k230_workbench.py", secret_token]),
            ]
        )
        busy2, reason2 = ig.detect_robot_activity(psutil_mod=ps_busy, current_pid=100, current_user="tester")
        self.assertTrue(busy2)
        self.assertNotIn(secret_token, reason2)

        ps_err = FakePsutil([], raise_on_iter=True)
        busy3, _ = ig.detect_robot_activity(psutil_mod=ps_err, current_pid=100, current_user="tester")
        self.assertTrue(busy3)


class TestSafetyAndCommands(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.paths = ig.GuardPaths.from_state_dir(Path(self._tmp.name) / "idle_300")

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def test_ref_unsafe_rejects_without_opening_boards(self) -> None:
        tracker: List[str] = []

        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            tracker.append(f"usb_open:{standby}")
            yield FakeRef(flags=1, state=0, fault=0)

        def fake_boards():
            return FakeBoards(tracker)

        outcome, msg, res = ig._perform_auto_sleep(
            self.paths,
            is_cancelled=lambda: False,
            usb_device_ctx=fake_usb,
            boards_ctx=fake_boards,
            switch_fn=lambda *a, **kw: {"main": 0},
        )
        self.assertEqual(outcome, "rejected")
        self.assertIsNone(res)
        self.assertIn("拒绝自动休眠", msg)
        self.assertNotIn("boards_open", tracker)

    def test_daemon_auto_sleep_once_and_no_repeated_writes(self) -> None:
        now_box = [1000.0]
        switch_calls: List[bool] = []
        usb_opens: List[int] = []

        def monotonic_fn() -> float:
            return now_box[0]

        def sleep_fn(dt: float) -> None:
            now_box[0] += dt

        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            usb_opens.append(1)
            yield FakeRef(flags=0, state=0, fault=0)

        def fake_switch(ref, boards, asleep: bool, cancelled=None):
            switch_calls.append(asleep)
            return {
                "main": 0,
                "top": {"low": True, "cpu_hz": 400000000, "kpu_hz": 200000000},
                "wrist": {"low": True, "cpu_hz": 400000000, "kpu_hz": 200000000},
            }

        ps_idle = FakePsutil([])
        # 105 ticks * 3s = 315s -> 第 101 tick 满 300s 触发一次，后续不再重复触发
        rc = ig.run_daemon(
            self.paths,
            poll_interval=3.0,
            max_ticks=105,
            sleep_fn=sleep_fn,
            monotonic_fn=monotonic_fn,
            comports_fn=make_all_ports,
            psutil_mod=ps_idle,
            idle_timer_cls=FakeIdleTimer,
            switch_fn=fake_switch,
            usb_device_ctx=fake_usb,
            boards_ctx=FakeBoards,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(switch_calls, [True])
        self.assertEqual(len(usb_opens), 1)
        status = ig.read_json_safe(self.paths.status_file)
        assert status is not None
        self.assertEqual(status["state"], "已自动休眠")
        self.assertTrue(status["auto_slept"])

    def test_daemon_error_backoff_no_fast_retry(self) -> None:
        now_box = [1000.0]
        attempts: List[int] = []

        def monotonic_fn() -> float:
            return now_box[0]

        def sleep_fn(dt: float) -> None:
            now_box[0] += dt

        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            yield FakeRef(flags=0, state=0, fault=0)

        def failing_switch(ref, boards, asleep: bool, cancelled=None):
            attempts.append(1)
            raise RuntimeError("hardware timeout")

        rc = ig.run_daemon(
            self.paths,
            poll_interval=3.0,
            max_ticks=110,
            sleep_fn=sleep_fn,
            monotonic_fn=monotonic_fn,
            comports_fn=make_all_ports,
            psutil_mod=FakePsutil([]),
            idle_timer_cls=FakeIdleTimer,
            switch_fn=failing_switch,
            usb_device_ctx=fake_usb,
            boards_ctx=FakeBoards,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(len(attempts), 1)
        status = ig.read_json_safe(self.paths.status_file)
        assert status is not None
        self.assertEqual(status["state"], "异常冷却中")
        self.assertIn("next_retry_time", status)

    def test_cli_pause_resume_status_wake_check(self) -> None:
        # pause / resume
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.assertEqual(ig.cmd_pause(self.paths), 0)
        self.assertTrue(self.paths.paused_flag.exists())

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.assertEqual(ig.cmd_status(self.paths), 0)
        self.assertIn("已暂停", buf.getvalue())

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            self.assertEqual(ig.cmd_resume(self.paths), 0)
        self.assertFalse(self.paths.paused_flag.exists())

        # wake
        @contextlib.contextmanager
        def fake_usb(standby: bool = True):
            yield FakeRef()

        called_asleep: List[bool] = []

        def fake_switch(ref, boards, asleep: bool, cancelled=None):
            called_asleep.append(asleep)
            return {"main": 1, "top": {"low": False}, "wrist": {"low": False}}

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_wake = ig.cmd_wake(
                self.paths,
                usb_device_ctx=fake_usb,
                boards_ctx=FakeBoards,
                switch_fn=fake_switch,
            )
        self.assertEqual(rc_wake, 0)
        self.assertEqual(called_asleep, [False])
        self.assertTrue(self.paths.reset_signal.exists())

        # check
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc_chk = ig.cmd_check(
                self.paths,
                usb_device_ctx=fake_usb,
                boards_ctx=FakeBoards,
                comports_fn=make_all_ports,
            )
        self.assertEqual(rc_chk, 0)
        parsed = json.loads(buf.getvalue())
        self.assertTrue(parsed["ref"]["safe_for_sleep"])
        self.assertIn("low", parsed["boards"]["top"])
        self.assertIn("low", parsed["boards"]["wrist"])


if __name__ == "__main__":
    unittest.main()
