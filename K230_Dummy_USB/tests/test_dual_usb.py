"""DualUsbHub 与 CamTopClient(usb_role=...) 离线单元测试（无硬件、无外部命令）。"""

from __future__ import annotations

import base64
import builtins
import sys
import threading
import time
import types
import unittest
from dataclasses import dataclass, field
from typing import Any, Callable, Optional
from unittest import mock

from tools.imitation import cameras, dual_usb, pairing
from tools.imitation.cameras import CamTopClient, DualCameraHub
from tools.imitation.dual_usb import DualUsbHub


def _make_valid_jpeg(tag: bytes) -> bytes:
    return b"\xff\xd8\xff\xe0\x00\x10JFIF\x00" + tag + b"\xff\xd9"


@dataclass
class FakeBoardState:
    port: str
    actual_role: str
    globals: dict[str, Any] = field(default_factory=dict)
    sys_modules: dict[str, Any] = field(default_factory=dict)
    files: set[str] = field(default_factory=set)
    preloaded_rx: bytes = b""
    repl_idle: bool = True
    verify_error: Optional[Exception] = None
    verify_return: Any = True
    ignore_q: bool = False
    script_fail_output: Optional[bytes] = None
    emit_frames: bool = True
    emit_interval_s: float = 0.015
    jpeg_tag: bytes = b"FRAME"
    soft_reset_ready: bool = True
    soft_reset_clear_globals: bool = True
    soft_reset_on_boot: Optional[Callable[[FakeBoardState], None]] = None

    # 观测记录
    open_count: int = 0
    open_dtr_rts: list[tuple[bool, bool]] = field(default_factory=list)
    all_writes: list[bytes] = field(default_factory=list)
    normal_writes: list[bytes] = field(default_factory=list)
    uploaded_scripts: list[bytes] = field(default_factory=list)
    soft_reset_count: int = 0
    max_repl_line_len: int = 0
    clean_stops: int = 0
    stopped_by: list[str] = field(default_factory=list)
    closed_count: int = 0
    clock_base_pc_ms: float = 0.0
    clock_base_tick: int = 1000
    last_tick: int = 1000

    def all_written_bytes(self) -> bytes:
        return b"".join(self.all_writes)

    def normal_written_bytes(self) -> bytes:
        return b"".join(self.normal_writes)


class FakeK230Serial:
    """模拟 CanMV K230 USB OTG CDC 串口（含真实预检脚本执行、Raw REPL 与帧流）。"""

    def __init__(
        self,
        boards: dict[str, FakeBoardState],
        port: Optional[str] = None,
        baudrate: int = 115200,
        timeout: float = 0.05,
        write_timeout: float = 0.8,
    ) -> None:
        self._boards = boards
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.write_timeout = write_timeout
        # 故意初始化为 True，验证打开前必须显式置 False
        self.dtr = True
        self.rts = True
        self.is_open = False

        self._board: Optional[FakeBoardState] = None
        self._cond = threading.Condition()
        self._rx = bytearray()
        self._mode = "normal"  # "normal" | "raw" | "running"
        self._line_buf = bytearray()
        self._raw_buf = bytearray()
        self._stream_stop = threading.Event()
        self._stream_thread: Optional[threading.Thread] = None
        self._stop_reason = ""
        if port is not None:
            self.open()

    @property
    def in_waiting(self) -> int:
        with self._cond:
            return len(self._rx)

    def open(self) -> None:
        if not self.port or self.port not in self._boards:
            raise OSError(f"port not found: {self.port}")
        board = self._boards[self.port]
        self._board = board
        board.open_count += 1
        board.open_dtr_rts.append((self.dtr, self.rts))
        self.is_open = True
        with self._cond:
            self._rx = bytearray(board.preloaded_rx)

    def close(self) -> None:
        if not self.is_open:
            return
        self._stream_stop.set()
        if self._stream_thread is not None:
            self._stream_thread.join(timeout=1.0)
            self._stream_thread = None
        self.is_open = False
        if self._board is not None:
            self._board.closed_count += 1
        with self._cond:
            self._cond.notify_all()

    def flush(self) -> None:
        return None

    def reset_input_buffer(self) -> None:
        with self._cond:
            self._rx.clear()

    def read(self, size: int = 1) -> bytes:
        deadline = time.monotonic() + (self.timeout or 0.05)
        with self._cond:
            while not self._rx and self.is_open:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cond.wait(timeout=remaining)
            if not self._rx:
                return b""
            n = min(size, len(self._rx))
            data = bytes(self._rx[:n])
            del self._rx[:n]
            return data

    def _push_rx(self, data: bytes) -> None:
        with self._cond:
            self._rx.extend(data)
            self._cond.notify_all()

    def _eval_board_line(self, line: bytes) -> None:
        assert self._board is not None
        board = self._board
        if not board.repl_idle:
            return
        stripped = line.strip()
        if not stripped:
            self._push_rx(b"\r\n>>> ")
            return
        captured: list[str] = []

        def fake_stat(path: str):
            if path in board.files:
                return (0,) * 10
            raise OSError(2, "No such file", path)

        fake_os = types.SimpleNamespace(stat=fake_stat)
        fake_sys = types.SimpleNamespace(modules=board.sys_modules)

        def fake_import(name: str, *args, **kwargs):
            if name == "os":
                return fake_os
            if name == "sys":
                return fake_sys
            raise ImportError(name)

        def fake_print(*args, **kwargs):
            sep = kwargs.get("sep", " ")
            end = kwargs.get("end", "\n")
            captured.append(sep.join(str(a) for a in args) + end)

        real_exec = builtins.exec
        fake_builtins = dict(vars(builtins))
        fake_builtins["__import__"] = fake_import
        fake_builtins["print"] = fake_print
        fake_builtins["globals"] = lambda: board.globals

        def fake_exec(src, glb=None, loc=None):
            if glb is None:
                glb = {}
            glb.setdefault("__builtins__", fake_builtins)
            if loc is None:
                return real_exec(src, glb)
            return real_exec(src, glb, loc)

        fake_builtins["exec"] = fake_exec

        cmd = stripped.decode("utf-8", "replace")
        try:
            fake_exec(cmd, {"__builtins__": fake_builtins})
        except Exception as exc:
            captured.append(f"Traceback: {exc!r}\n")
        out = "".join(captured).replace("\n", "\r\n").encode("utf-8")
        self._push_rx(line + b"\r\n" + out + b">>> ")

    def _start_stream(self, script: bytes) -> None:
        assert self._board is not None
        board = self._board
        board.uploaded_scripts.append(script)
        if board.script_fail_output is not None:
            self._push_rx(b"OK" + board.script_fail_output + b"\x04>")
            return

        board.globals["_LP_TOP_CLOSED"] = False
        self._mode = "running"
        self._stream_stop.clear()
        self._stop_reason = ""

        def _emit() -> None:
            self._push_rx(b"OK@@TOP_READY HW\n")
            frame_no = 0
            while not self._stream_stop.is_set() and self.is_open:
                time.sleep(board.emit_interval_s)
                if self._stream_stop.is_set() or not self.is_open:
                    break
                if not board.emit_frames:
                    continue
                frame_no += 1
                now_ms = time.perf_counter_ns() / 1e6
                elapsed_ms = max(1, int(now_ms - board.clock_base_pc_ms))
                tick = board.clock_base_tick + elapsed_ms
                if tick <= board.last_tick:
                    continue
                board.last_tick = tick
                jpg = _make_valid_jpeg(board.jpeg_tag + str(frame_no).encode("ascii"))
                b64 = base64.b64encode(jpg)
                pkt = (
                    b"@@FRM:" + str(len(b64)).encode("ascii") + b","
                    + str(tick).encode("ascii") + b"\n"
                    + b64 + b"\n@@END\n"
                )
                self._push_rx(pkt)
            if self._stop_reason:
                board.globals["_LP_TOP_CLOSED"] = True
                board.clean_stops += 1
                board.stopped_by.append(self._stop_reason)
                self._mode = "raw"
                self._push_rx(b"\x04>")

        self._stream_thread = threading.Thread(target=_emit, daemon=True)
        self._stream_thread.start()

    def write(self, data: bytes) -> int:
        if not self.is_open or self._board is None:
            raise OSError("port closed")
        raw = bytes(data)
        self._board.all_writes.append(raw)
        if self._mode == "normal":
            self._board.normal_writes.append(raw)

        for byte in raw:
            b = bytes([byte])
            if self._mode == "running":
                if b == b"Q" and not self._board.ignore_q:
                    self._stop_reason = "Q"
                    self._stream_stop.set()
                elif b == b"\x03":
                    self._stop_reason = "CTRL_C"
                    self._stream_stop.set()
            elif self._mode == "raw":
                if b == b"\x04":
                    script = bytes(self._raw_buf)
                    self._raw_buf.clear()
                    self._start_stream(script)
                elif b == b"\x02":
                    self._raw_buf.clear()
                    self._mode = "normal"
                    self._push_rx(b"\r\n>>> ")
                else:
                    self._raw_buf.extend(b)
            else:
                if b == b"\x01":
                    self._line_buf.clear()
                    self._raw_buf.clear()
                    self._mode = "raw"
                    self._push_rx(b"raw REPL; CTRL-B to exit\r\n>")
                elif b == b"\x04":
                    self._line_buf.clear()
                    self._board.soft_reset_count += 1
                    if self._board.soft_reset_clear_globals:
                        self._board.globals.clear()
                        self._board.sys_modules.clear()
                    if self._board.soft_reset_on_boot is not None:
                        self._board.soft_reset_on_boot(self._board)
                    if self._board.soft_reset_ready:
                        self._push_rx(b"MPY: soft reboot\r\n>>> ")
                elif b == b"\n":
                    line = bytes(self._line_buf).rstrip(b"\r")
                    self._line_buf.clear()
                    if len(line) > self._board.max_repl_line_len:
                        self._board.max_repl_line_len = len(line)
                    self._eval_board_line(line)
                else:
                    self._line_buf.extend(b)
        return len(raw)


class DualUsbTestCase(unittest.TestCase):
    def setUp(self) -> None:
        self.top_board = FakeBoardState(
            port="COM21",
            actual_role="top",
            jpeg_tag=b"TOP_",
        )
        self.wrist_board = FakeBoardState(
            port="COM22",
            actual_role="wrist",
            files={"/sdcard/dual_usb_wrist.marker"},
            jpeg_tag=b"WRIST_",
        )
        self.boards: dict[str, FakeBoardState] = {
            "COM21": self.top_board,
            "COM22": self.wrist_board,
        }
        self.verified_calls: list[tuple[str, str]] = []
        self.synced_ports: list[str] = []
        self.detect_result = types.SimpleNamespace(
            cam_top_otg="COM21",
            cam_wrist_otg="COM22",
        )
        self._orig_usb_roles = sys.modules.get("tools.imitation.usb_roles")
        self._fake_usb_roles = types.ModuleType("tools.imitation.usb_roles")
        self._fake_usb_roles.detect_dual_ports = self._fake_detect_dual_ports
        self._fake_usb_roles.verify_open_port = self._fake_verify_open_port
        sys.modules["tools.imitation.usb_roles"] = self._fake_usb_roles

        self._patchers = [
            mock.patch.object(cameras.serial, "Serial", side_effect=self._serial_factory),
            mock.patch.object(pairing, "sync_idle", side_effect=self._fake_sync_idle),
            mock.patch.object(cameras, "detect_hardware_ports", side_effect=AssertionError("不应调用旧单 OTG 检测")),
            mock.patch.object(cameras, "_reset_cam_top_via_ctrl", side_effect=AssertionError("不应调用控制口复位")),
        ]
        for p in self._patchers:
            p.start()

    def tearDown(self) -> None:
        for p in reversed(self._patchers):
            p.stop()
        if self._orig_usb_roles is None:
            sys.modules.pop("tools.imitation.usb_roles", None)
        else:
            sys.modules["tools.imitation.usb_roles"] = self._orig_usb_roles

    def _serial_factory(self, port=None, baudrate=115200, timeout=0.05, write_timeout=0.8):
        return FakeK230Serial(self.boards, port=port, baudrate=baudrate, timeout=timeout, write_timeout=write_timeout)

    def _fake_detect_dual_ports(self):
        return self.detect_result

    def _fake_verify_open_port(self, ser, role: str):
        self.assertTrue(ser.is_open, "verify_open_port 必须在串口已打开时调用")
        self.verified_calls.append((ser.port, role))
        board = self.boards[ser.port]
        if board.verify_error is not None:
            raise board.verify_error
        if board.actual_role != role:
            raise RuntimeError(f"chipid role mismatch: expected {role}, got {board.actual_role}")
        return board.verify_return

    def _fake_sync_idle(self, port, probes: int = 10) -> pairing.Clock:
        self.assertTrue(port.is_open)
        board = self.boards[port.port]
        self.synced_ports.append(port.port)
        board.clock_base_pc_ms = time.perf_counter_ns() / 1e6
        board.clock_base_tick = 1000
        board.last_tick = 1000
        return pairing.Clock(tick=board.clock_base_tick, pc_ms=board.clock_base_pc_ms, error_ms=2.0)

    def _assert_no_interrupt_or_reset(self, board: FakeBoardState) -> None:
        written = board.all_written_bytes()
        self.assertNotIn(b"Q", written, "失败路径不得发送 Q")
        self.assertNotIn(b"\x03", written, "失败路径不得发送 Ctrl-C")
        self.assertNotIn(b"\x04", written, "失败路径不得发送 Ctrl-D/复位")
        self.assertNotIn(b"\x01", written, "预检或身份失败前不得进入 Raw REPL")

    def test_dual_usb_hub_happy_path_and_clean_stop(self) -> None:
        self.assertFalse(issubclass(DualUsbHub, DualCameraHub))
        logs: list[str] = []
        hub = DualUsbHub(wrist_skip=1, log=logs.append)
        info = hub.start()
        try:
            self.assertEqual(info, {"cam_top": "COM21", "cam_wrist": "COM22"})
            self.assertIsNotNone(hub.top_client)
            self.assertIsNotNone(hub.wrist_client)

            for client, expected_role in ((hub.top_client, "top"), (hub.wrist_client, "wrist")):
                self.assertEqual(client.width, 640)
                self.assertEqual(client.height, 480)
                self.assertTrue(client.sync_clock)
                self.assertTrue(client.legacy_jpeg)
                self.assertTrue(client.preview_only)
                self.assertEqual(client.usb_role, expected_role)
                self.assertIsNone(client.ctrl_port)

            self.assertEqual(self.top_board.open_dtr_rts, [(True, False)])
            self.assertEqual(self.wrist_board.open_dtr_rts, [(True, False)])
            self.assertEqual(self.verified_calls, [("COM21", "top"), ("COM22", "wrist")])
            self.assertEqual(self.synced_ports, ["COM21", "COM22"])

            top_f, wrist_f = hub.fresh_pair(timeout_ms=50)
            self.assertIsNotNone(top_f)
            self.assertIsNotNone(wrist_f)
            self.assertEqual(top_f.name, "cam_top")
            self.assertEqual(wrist_f.name, "cam_wrist")
            self.assertIsNotNone(top_f.sent_ns)
            self.assertIsNotNone(wrist_f.sent_ns)
            skew = pairing.pair_skew_ms(top_f, wrist_f)
            self.assertIsNotNone(skew)
            self.assertLessEqual(skew, pairing.MAX_PAIR_SKEW_MS)

            st = hub.status()
            self.assertEqual(st["pair"]["basis"], "board_send")
            self.assertIsNone(st["cam_wrist"]["ip"])
            self.assertEqual(st["cam_top"]["port"], "COM21")
            self.assertEqual(st["cam_wrist"]["port"], "COM22")
        finally:
            hub.stop(stop_wrist_board=True)

        self.assertIsNone(hub.top_client)
        self.assertIsNone(hub.wrist_client)
        self.assertEqual(self.top_board.clean_stops, 1)
        self.assertEqual(self.wrist_board.clean_stops, 1)
        self.assertEqual(self.top_board.stopped_by, ["Q"])
        self.assertEqual(self.wrist_board.stopped_by, ["Q"])
        self.assertTrue(self.top_board.globals.get("_LP_TOP_CLOSED"))
        self.assertTrue(self.wrist_board.globals.get("_LP_TOP_CLOSED"))
        self.assertEqual(self.top_board.soft_reset_count, 0)
        self.assertEqual(self.wrist_board.soft_reset_count, 0)
        self.assertNotIn(b"\x04", self.top_board.normal_written_bytes())
        self.assertNotIn(b"\x04", self.wrist_board.normal_written_bytes())
        # CanMV REPL 单行查询应保持简洁，避免超过友好 REPL 缓冲。
        self.assertLess(self.top_board.max_repl_line_len, 1200)
        self.assertLess(self.wrist_board.max_repl_line_len, 1200)

    def test_second_start_soft_resets_top_once_and_never_wrist(self) -> None:
        hub = DualUsbHub(wrist_skip=1, log=lambda _msg: None)
        hub.start()
        hub.stop(stop_wrist_board=True)
        self.assertIs(self.top_board.globals.get("_LP_TOP_CLOSED"), True)
        self.assertIs(self.wrist_board.globals.get("_LP_TOP_CLOSED"), True)
        self.assertEqual(self.top_board.soft_reset_count, 0)
        self.assertEqual(self.wrist_board.soft_reset_count, 0)

        self.verified_calls.clear()

        # 第二次启动：
        # - 俯视 _LP_TOP_CLOSED 严格为 True 且全预检通过 -> 仅发一次 \x04，等待 >>> 后重新 verify_open_port 与完整预检
        # - 腕部即使 _LP_TOP_CLOSED 为 True 也绝对禁止软重启
        hub.start()
        try:
            top_f, wrist_f = hub.fresh_pair(timeout_ms=50)
            self.assertIsNotNone(top_f)
            self.assertIsNotNone(wrist_f)
            self.assertEqual(top_f.name, "cam_top")
            self.assertEqual(wrist_f.name, "cam_wrist")
        finally:
            hub.stop(stop_wrist_board=True)

        self.assertEqual(self.top_board.clean_stops, 2)
        self.assertEqual(self.wrist_board.clean_stops, 2)
        self.assertEqual(self.top_board.soft_reset_count, 1)
        self.assertEqual(self.top_board.normal_written_bytes().count(b"\x04"), 1)
        self.assertEqual(self.wrist_board.soft_reset_count, 0)
        self.assertNotIn(b"\x04", self.wrist_board.normal_written_bytes())
        # 第二次启动中，俯视在软刷新前后各 verify_open_port 一次，腕部仅一次。
        self.assertEqual(
            self.verified_calls,
            [("COM21", "top"), ("COM21", "top"), ("COM22", "wrist")],
        )

    def test_lp_top_closed_false_and_uncertain_states_rejected_without_soft_reset(self) -> None:
        for role, port in (("top", "COM21"), ("wrist", "COM22")):
            for bad_val in (False, 1, 0, "True", "", {}):
                with self.subTest(role=role, value=bad_val):
                    board = FakeBoardState(
                        port=port,
                        actual_role=role,
                        globals={"_LP_TOP_CLOSED": bad_val},
                        files={"/sdcard/dual_usb_wrist.marker"} if role == "wrist" else set(),
                    )
                    self.boards[port] = board
                    client = CamTopClient(
                        port, None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                        usb_role=role, log=lambda _msg: None,
                    )
                    with self.assertRaises(RuntimeError):
                        client.start(wait_ready_s=3.0)
                    self._assert_no_interrupt_or_reset(board)
                    self.assertEqual(board.soft_reset_count, 0)
                    self.assertEqual(board.uploaded_scripts, [])

    def test_top_true_blocks_soft_reset_when_any_guard_fails(self) -> None:
        guard_cases: list[tuple[str, Callable[[FakeBoardState], None]]] = [
            ("standby_profiles", lambda b: b.sys_modules.__setitem__(
                "standby_power", types.SimpleNamespace(_profiles={"cpu": 1})
            )),
            ("wrist_marker_on_top", lambda b: b.files.add("/sdcard/dual_usb_wrist.marker")),
            ("dummy_module", lambda b: b.sys_modules.__setitem__(
                "dummy_controller", types.SimpleNamespace(active=True)
            )),
            ("tele_stream_module", lambda b: b.sys_modules.__setitem__(
                "tele_stream", types.SimpleNamespace()
            )),
            ("dummy_running_global", lambda b: b.globals.__setitem__("_DUMMY_RUNNING", True)),
            ("offline_motion_enable", lambda b: b.files.add("/sdcard/offline_motion_test.enable")),
            ("offline_motion_running", lambda b: b.files.add("/sdcard/offline_motion_test.running")),
            ("data_offline_motion_enable", lambda b: b.files.add("/data/offline_motion_test.enable")),
            ("data_offline_motion_running", lambda b: b.files.add("/data/offline_motion_test.running")),
            ("cw_state", lambda b: b.globals.__setitem__("_CW_STATE", {"alive": True})),
            ("hud", lambda b: b.globals.__setitem__("_HUD", object())),
            ("vision_running", lambda b: b.sys_modules.__setitem__(
                "vision_service", types.SimpleNamespace(_service=types.SimpleNamespace(running=True))
            )),
            ("verify_failed", lambda b: setattr(b, "verify_return", False)),
            ("preloaded_stream", lambda b: setattr(b, "preloaded_rx", b"busy\n")),
            ("repl_not_idle", lambda b: setattr(b, "repl_idle", False)),
        ]
        for name, mutate in guard_cases:
            with self.subTest(case=name):
                board = FakeBoardState(
                    port="COM21",
                    actual_role="top",
                    globals={"_LP_TOP_CLOSED": True},
                )
                mutate(board)
                self.boards["COM21"] = board
                client = CamTopClient(
                    "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                    usb_role="top", log=lambda _msg: None,
                )
                with self.assertRaises(RuntimeError):
                    client.start(wait_ready_s=3.0)
                self._assert_no_interrupt_or_reset(board)
                self.assertEqual(board.soft_reset_count, 0)
                self.assertEqual(board.uploaded_scripts, [])

    def test_top_soft_reset_post_checks_and_never_repeats(self) -> None:
        # 1) 软刷新后未重新出现 >>> -> 拒绝，且只发过一次 \x04
        b1 = FakeBoardState(
            port="COM21",
            actual_role="top",
            globals={"_LP_TOP_CLOSED": True},
            soft_reset_ready=False,
        )
        self.boards["COM21"] = b1
        c1 = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            c1.start(wait_ready_s=7.0)
        self.assertEqual(b1.soft_reset_count, 1)
        self.assertEqual(b1.uploaded_scripts, [])

        # 2) 软刷新后重新 verify_open_port 失败 -> 拒绝，且绝不重复软刷新
        b2 = FakeBoardState(
            port="COM21",
            actual_role="top",
            globals={"_LP_TOP_CLOSED": True},
            soft_reset_on_boot=lambda b: setattr(b, "actual_role", "wrist"),
        )
        self.boards["COM21"] = b2
        self.verified_calls.clear()
        c2 = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            c2.start(wait_ready_s=4.0)
        self.assertEqual(b2.soft_reset_count, 1)
        self.assertEqual(self.verified_calls, [("COM21", "top"), ("COM21", "top")])
        self.assertEqual(b2.uploaded_scripts, [])

        # 3) 软刷新后 boot 阶段出现活动任务或离线标志 -> 完整预检拒绝，且绝不重复软刷新
        post_fail_cases: list[tuple[str, Callable[[FakeBoardState], None]]] = [
            ("post_standby_profiles", lambda b: b.sys_modules.__setitem__(
                "standby_power", types.SimpleNamespace(_profiles={"cpu": 1})
            )),
            ("post_offline_motion", lambda b: b.files.add("/sdcard/offline_motion_test.running")),
            ("post_vision_running", lambda b: b.sys_modules.__setitem__(
                "vision_service",
                types.SimpleNamespace(
                    get_service=lambda: types.SimpleNamespace(
                        status=lambda detail=True: {"state": "RUNNING", "thread_running": True}
                    )
                ),
            )),
        ]
        for name, on_boot in post_fail_cases:
            with self.subTest(case=name):
                board = FakeBoardState(
                    port="COM21",
                    actual_role="top",
                    globals={"_LP_TOP_CLOSED": True},
                    soft_reset_on_boot=on_boot,
                )
                self.boards["COM21"] = board
                client = CamTopClient(
                    "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                    usb_role="top", log=lambda _msg: None,
                )
                with self.assertRaises(RuntimeError):
                    client.start(wait_ready_s=4.0)
                self.assertEqual(board.soft_reset_count, 1)
                self.assertEqual(board.uploaded_scripts, [])

        # 4) 软刷新后 _LP_TOP_CLOSED 未清空仍为 True -> 拒绝且绝不发第二次 \x04
        b4 = FakeBoardState(
            port="COM21",
            actual_role="top",
            globals={"_LP_TOP_CLOSED": True},
            soft_reset_clear_globals=False,
        )
        self.boards["COM21"] = b4
        c4 = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            c4.start(wait_ready_s=4.0)
        self.assertEqual(b4.soft_reset_count, 1)
        self.assertEqual(b4.normal_written_bytes().count(b"\x04"), 1)
        self.assertEqual(b4.uploaded_scripts, [])

    def test_vision_service_get_service_status_check(self) -> None:
        class _FakeVisionSvc:
            def __init__(self, payload: Any) -> None:
                self.payload = payload
                self.calls: list[Any] = []

            def status(self, include_detail: Any = True) -> Any:
                self.calls.append(include_detail)
                if isinstance(self.payload, Exception):
                    raise self.payload
                return self.payload

        # 允许通过：明确 STOPPED 且 thread_running 严格 False，并验证传入参数为 False
        ok_payloads = [
            ("state_stopped", {"state": "STOPPED", "thread_running": False}),
            ("status_stopped", {"status": "STOPPED", "thread_running": False}),
            ("obj_stopped", types.SimpleNamespace(state="STOPPED", thread_running=False)),
        ]
        for name, payload in ok_payloads:
            with self.subTest(ok_case=name):
                svc = _FakeVisionSvc(payload)
                board = FakeBoardState(
                    port="COM21",
                    actual_role="top",
                    sys_modules={"vision_service": types.SimpleNamespace(get_service=lambda s=svc: s)},
                )
                self.boards["COM21"] = board
                client = CamTopClient(
                    "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                    usb_role="top", log=lambda _msg: None,
                )
                client.start(wait_ready_s=4.0)
                try:
                    self.assertEqual(svc.calls, [False])
                finally:
                    client.stop()

        # 拒绝：非 STOPPED、thread_running 非严格 False、缺字段或异常
        bad_payloads = [
            ("running_state", {"state": "RUNNING", "thread_running": False}),
            ("idle_state", {"state": "IDLE", "thread_running": False}),
            ("lowercase_stopped", {"state": "stopped", "thread_running": False}),
            ("thread_running_true", {"state": "STOPPED", "thread_running": True}),
            ("thread_running_zero", {"state": "STOPPED", "thread_running": 0}),
            ("missing_thread_running", {"state": "STOPPED"}),
            ("missing_state", {"thread_running": False}),
            ("status_raises", RuntimeError("status boom")),
            ("none_status", None),
        ]
        for name, payload in bad_payloads:
            with self.subTest(bad_case=name):
                svc = _FakeVisionSvc(payload)
                board = FakeBoardState(
                    port="COM22",
                    actual_role="wrist",
                    files={"/sdcard/dual_usb_wrist.marker"},
                    sys_modules={"vision_service": types.SimpleNamespace(get_service=lambda s=svc: s)},
                )
                self.boards["COM22"] = board
                client = CamTopClient(
                    "COM22", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                    usb_role="wrist", log=lambda _msg: None,
                )
                with self.assertRaises(RuntimeError):
                    client.start(wait_ready_s=3.0)
                self.assertEqual(svc.calls, [False])
                self._assert_no_interrupt_or_reset(board)

        # 模块没有 get_service 时，保持既有逻辑（非运行态允许，运行态拒绝）
        board_no_gs = FakeBoardState(
            port="COM21",
            actual_role="top",
            sys_modules={"vision_service": types.SimpleNamespace(_service=types.SimpleNamespace(running=False))},
        )
        self.boards["COM21"] = board_no_gs
        c_no_gs = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        c_no_gs.start(wait_ready_s=4.0)
        c_no_gs.stop()

    def test_offline_motion_test_flags_rejected(self) -> None:
        offline_cases: list[tuple[str, Callable[[FakeBoardState], None]]] = [
            ("sdcard_enable", lambda b: b.files.add("/sdcard/offline_motion_test.enable")),
            ("sdcard_running", lambda b: b.files.add("/sdcard/offline_motion_test.running")),
            ("data_enable", lambda b: b.files.add("/data/offline_motion_test.enable")),
            ("data_running", lambda b: b.files.add("/data/offline_motion_test.running")),
            ("mod_running", lambda b: b.sys_modules.__setitem__(
                "offline_motion_test", types.SimpleNamespace(running=True)
            )),
            ("mod_enabled", lambda b: b.sys_modules.__setitem__(
                "offline_motion_test", types.SimpleNamespace(enabled=True)
            )),
            ("global_flag", lambda b: b.globals.__setitem__("_OFFLINE_MOTION_TEST", True)),
        ]
        for role, port in (("top", "COM21"), ("wrist", "COM22")):
            for name, mutate in offline_cases:
                with self.subTest(role=role, case=name):
                    board = FakeBoardState(
                        port=port,
                        actual_role=role,
                        files={"/sdcard/dual_usb_wrist.marker"} if role == "wrist" else set(),
                    )
                    mutate(board)
                    self.boards[port] = board
                    client = CamTopClient(
                        port, None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                        usb_role=role, log=lambda _msg: None,
                    )
                    with self.assertRaises(RuntimeError):
                        client.start(wait_ready_s=3.0)
                    self._assert_no_interrupt_or_reset(board)
                    self.assertEqual(board.soft_reset_count, 0)

    def test_wrist_never_soft_resets_even_when_closed_true(self) -> None:
        self.wrist_board.globals["_LP_TOP_CLOSED"] = True
        client = CamTopClient(
            "COM22", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="wrist", log=lambda _msg: None,
        )
        client.start(wait_ready_s=4.0)
        client.stop()
        self.assertEqual(self.wrist_board.soft_reset_count, 0)
        self.assertNotIn(b"\x04", self.wrist_board.normal_written_bytes())
        self.assertEqual(self.verified_calls, [("COM22", "wrist")])

    def test_exclusive_port_and_no_ctrl_reset_or_auto_reconnect(self) -> None:
        # 1) 同一端口独占：活动期间拒绝同实例重复启动及另一实例抢占
        c1 = CamTopClient(
            "COM21", "COM10", preview_only=False, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        c1.start(wait_ready_s=4.0)
        try:
            with self.assertRaises(RuntimeError):
                c1.start(wait_ready_s=1.0)
            c2 = CamTopClient(
                "COM21", "COM10", preview_only=False, legacy_jpeg=True, sync_clock=True,
                usb_role="top", log=lambda _msg: None,
            )
            with self.assertRaises(RuntimeError):
                c2.start(wait_ready_s=1.0)
        finally:
            c1.stop()

        # 2) 即使传入 ctrl_port 且 preview_only=False，无帧超时也绝不调用控制口重启或自动重连
        b_stall = FakeBoardState(
            port="COM21",
            actual_role="top",
            emit_frames=False,
        )
        self.boards["COM21"] = b_stall
        c3 = CamTopClient(
            "COM21", "COM10", stale_timeout_s=0.25, preview_only=False, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            c3.start(wait_ready_s=2.0)
        self.assertEqual(b_stall.open_count, 1)
        self.assertEqual(c3.reconnects, 0)

    def test_identity_mismatch_rejects_without_interrupt_and_rolls_back(self) -> None:
        # 情况 1：俯视身份校验失败，腕部根本不被打开
        self.top_board.actual_role = "wrist"
        hub = DualUsbHub(log=lambda _msg: None)
        with self.assertRaises(RuntimeError):
            hub.start()
        self._assert_no_interrupt_or_reset(self.top_board)
        self.assertEqual(self.wrist_board.open_count, 0)
        self.assertIsNone(hub.top_client)
        self.assertIsNone(hub.wrist_client)

        # 情况 2：俯视成功启动后，腕部身份校验失败 -> 停止已启动的俯视，且不向腕部发 Q/Ctrl-C/复位
        self.top_board.actual_role = "top"
        self.top_board.all_writes.clear()
        self.wrist_board.actual_role = "top"
        hub2 = DualUsbHub(log=lambda _msg: None)
        with self.assertRaises(RuntimeError):
            hub2.start()
        self._assert_no_interrupt_or_reset(self.wrist_board)
        self.assertEqual(self.top_board.clean_stops, 1)
        self.assertTrue(self.top_board.globals.get("_LP_TOP_CLOSED"))
        self.assertIsNone(hub2.top_client)
        self.assertIsNone(hub2.wrist_client)

    def test_active_stream_and_busy_repl_rejected_silently(self) -> None:
        self.top_board.preloaded_rx = b"@@FRM:10,1\n"
        client = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            client.start(wait_ready_s=3.0)
        self.assertEqual(self.top_board.all_written_bytes(), b"")

        self.top_board.preloaded_rx = b""
        self.top_board.repl_idle = False
        client2 = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        with self.assertRaises(RuntimeError):
            client2.start(wait_ready_s=3.0)
        self._assert_no_interrupt_or_reset(self.top_board)

    def test_common_preflight_guards_on_both_boards(self) -> None:
        cases: list[tuple[str, Any]] = [
            ("lp_top_closed_false", lambda b: b.globals.__setitem__("_LP_TOP_CLOSED", False)),
            ("standby_profiles", lambda b: b.sys_modules.__setitem__(
                "standby_power", types.SimpleNamespace(_profiles={"cpu": 1})
            )),
            ("cw_state", lambda b: b.globals.__setitem__("_CW_STATE", {"alive": True})),
            ("hud", lambda b: b.globals.__setitem__("_HUD", object())),
            ("vision_service", lambda b: b.sys_modules.__setitem__(
                "vision_service", types.SimpleNamespace(_service=types.SimpleNamespace(running=True))
            )),
            ("offline_global", lambda b: b.globals.__setitem__("_OFFLINE_ACTION", True)),
            ("offline_flag_file", lambda b: b.files.add("/sdcard/offline_action.flag")),
        ]
        for role, port in (("top", "COM21"), ("wrist", "COM22")):
            for name, mutate in cases:
                with self.subTest(role=role, case=name):
                    board = FakeBoardState(
                        port=port,
                        actual_role=role,
                        files={"/sdcard/dual_usb_wrist.marker"} if role == "wrist" else set(),
                    )
                    mutate(board)
                    self.boards[port] = board
                    client = CamTopClient(
                        port, None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                        usb_role=role, log=lambda _msg: None,
                    )
                    with self.assertRaises(RuntimeError):
                        client.start(wait_ready_s=3.0)
                    self._assert_no_interrupt_or_reset(board)
                    self.assertEqual(board.uploaded_scripts, [])
                    self.assertNotIn("ok_cl", board.globals)
                    self.assertNotIn("cl", board.globals)

    def test_wrist_requires_marker_and_forbids_dummy_controller(self) -> None:
        # 1) 腕部缺少 /sdcard/dual_usb_wrist.marker -> 拒绝并回滚已启动的俯视
        self.wrist_board.files.clear()
        hub = DualUsbHub(log=lambda _msg: None)
        with self.assertRaises(RuntimeError):
            hub.start()
        self._assert_no_interrupt_or_reset(self.wrist_board)
        self.assertEqual(self.top_board.clean_stops, 1)
        self.assertIsNone(hub.top_client)
        self.assertIsNone(hub.wrist_client)

        # 2) 腕部加载了 dummy_controller / tele_stream 或全局存在活动 dummy_controller -> 全部拒绝
        dummy_cases = [
            ("dummy_module", lambda b: b.sys_modules.__setitem__("dummy_controller", types.SimpleNamespace(active=True))),
            ("dummy_global", lambda b: b.globals.__setitem__("dummy_controller", object())),
            ("tele_stream_module", lambda b: b.sys_modules.__setitem__("tele_stream", types.SimpleNamespace())),
            ("dummy_running_flag", lambda b: b.globals.__setitem__("_DUMMY_RUNNING", True)),
        ]
        for name, mutate in dummy_cases:
            with self.subTest(case=name):
                board = FakeBoardState(
                    port="COM22",
                    actual_role="wrist",
                    files={"/sdcard/dual_usb_wrist.marker"},
                )
                mutate(board)
                self.boards["COM22"] = board
                client = CamTopClient(
                    "COM22", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
                    usb_role="wrist", log=lambda _msg: None,
                )
                with self.assertRaises(RuntimeError):
                    client.start(wait_ready_s=3.0)
                self._assert_no_interrupt_or_reset(board)

    def test_cleanup_falls_back_to_ctrl_c_only_for_own_started_script(self) -> None:
        self.top_board.ignore_q = True
        client = CamTopClient(
            "COM21", None, preview_only=True, legacy_jpeg=True, sync_clock=True,
            usb_role="top", log=lambda _msg: None,
        )
        client.start(wait_ready_s=4.0)
        client.stop()
        self.assertEqual(self.top_board.clean_stops, 1)
        self.assertEqual(self.top_board.stopped_by, ["CTRL_C"])
        self.assertTrue(self.top_board.globals.get("_LP_TOP_CLOSED"))

    def test_port_validation_and_invalid_usb_role(self) -> None:
        with self.assertRaises(ValueError):
            CamTopClient("COM21", usb_role="invalid")

        self.detect_result = types.SimpleNamespace(cam_top_otg="COM21", cam_wrist_otg="COM21")
        hub = DualUsbHub(log=lambda _msg: None)
        with self.assertRaises(RuntimeError):
            hub.start()

        self.detect_result = types.SimpleNamespace(cam_top_otg="COM21", cam_wrist_otg=None)
        with self.assertRaises(RuntimeError):
            hub.start()

    def test_legacy_cam_top_client_defaults_unchanged(self) -> None:
        legacy = CamTopClient("COM15", "COM10")
        self.assertIsNone(legacy.usb_role)
        self.assertEqual(legacy._frame_name, "cam_top")


if __name__ == "__main__":
    unittest.main()
