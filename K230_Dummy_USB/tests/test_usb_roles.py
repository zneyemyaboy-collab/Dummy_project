"""双 CanMV CDC 串口只读身份绑定的离线单元测试。"""
from __future__ import annotations

from contextlib import ExitStack, contextmanager, redirect_stderr, redirect_stdout
import hashlib
import io
from types import SimpleNamespace
import unittest
from unittest import mock

from tools.imitation import config as cfg
from tools.imitation import usb_roles as ur

_TOP_CHIP_REPR = "b'\\x01\\x02TOP_SECRET_CHIPID'"
_WRIST_CHIP_REPR = "b'\\x03\\x04WRIST_SECRET_CHIPID'"
_UNKNOWN_CHIP_REPR = "b'\\x99\\x99UNKNOWN_SECRET_CHIPID'"

_TOP_SHA256 = hashlib.sha256(_TOP_CHIP_REPR.encode("utf-8")).hexdigest()
_WRIST_SHA256 = hashlib.sha256(_WRIST_CHIP_REPR.encode("utf-8")).hexdigest()


@contextmanager
def _passthrough_borrowed(ser, _token):
    yield ser


def _make_port_info(
    device: str,
    vid: int,
    pid: int,
    hwid: str = "",
    description: str = "",
    serial_number: str = "",
) -> SimpleNamespace:
    return SimpleNamespace(
        device=device,
        vid=vid,
        pid=pid,
        hwid=hwid,
        description=description,
        serial_number=serial_number,
    )


def _ch342_and_leader_ports(
    top_ctrl: str = "COM10",
    top_unused_b: str = "COM12",
    wrist_ctrl: str = "COM9",
    wrist_repl: str = "COM11",
    leader: str = "COM16",
) -> list[SimpleNamespace]:
    return [
        _make_port_info(
            top_ctrl,
            *cfg.CH342_VID_PID,
            hwid=f"USB VID:PID=1A86:55D2 SER={cfg.CAM_TOP_CH342_SER} MI_00",
            description="USB-Enhanced-SERIAL-A CH342",
        ),
        _make_port_info(
            top_unused_b,
            *cfg.CH342_VID_PID,
            hwid=f"USB VID:PID=1A86:55D2 SER={cfg.CAM_TOP_CH342_SER} MI_02",
            description="USB-Enhanced-SERIAL-B CH342",
        ),
        _make_port_info(
            wrist_ctrl,
            *cfg.CH342_VID_PID,
            hwid=f"USB VID:PID=1A86:55D2 SER={cfg.CAM_WRIST_CH342_SER} MI_00",
            description="USB-Enhanced-SERIAL-A CH342",
        ),
        _make_port_info(
            wrist_repl,
            *cfg.CH342_VID_PID,
            hwid=f"USB VID:PID=1A86:55D2 SER={cfg.CAM_WRIST_CH342_SER} MI_02",
            description="USB-Enhanced-SERIAL-B CH342",
        ),
        _make_port_info(
            leader,
            *cfg.LEADER_CH340_VID_PID,
            hwid="USB VID:PID=1A86:7523",
            description="USB-SERIAL CH340",
        ),
    ]


class _FakeSerial:
    """记录构造参数、DTR/RTS 设置顺序、打开与关闭状态的离线串口替身。"""

    def __init__(
        self,
        *,
        port=None,
        baudrate=9600,
        timeout=None,
        write_timeout=None,
        in_waiting_by_port: dict[str, object] | None = None,
        open_errors: dict[str, Exception] | None = None,
        close_errors: dict[str, Exception] | None = None,
    ) -> None:
        self.init_kwargs = {
            "port": port,
            "baudrate": baudrate,
            "timeout": timeout,
            "write_timeout": write_timeout,
        }
        self.port = port
        self._dtr: bool | None = None
        self._rts: bool | None = None
        self.is_open = False
        self.closed = False
        self.close_calls = 0
        self.events: list[str] = []
        self._in_waiting_by_port = in_waiting_by_port or {}
        self._open_errors = open_errors or {}
        self._close_errors = close_errors or {}

    @property
    def dtr(self) -> bool | None:
        return self._dtr

    @dtr.setter
    def dtr(self, value: bool) -> None:
        self._dtr = value
        self.events.append(f"dtr={value}")

    @property
    def rts(self) -> bool | None:
        return self._rts

    @rts.setter
    def rts(self, value: bool) -> None:
        self._rts = value
        self.events.append(f"rts={value}")

    @property
    def in_waiting(self) -> object:
        self.events.append("in_waiting")
        val = self._in_waiting_by_port.get(self.port, 0)
        if isinstance(val, Exception):
            raise val
        return val

    def open(self) -> None:
        self.events.append(f"open:{self.port}")
        if self.port in self._open_errors:
            raise self._open_errors[self.port]
        self.is_open = True

    def close(self) -> None:
        self.close_calls += 1
        self.events.append("close")
        self.is_open = False
        self.closed = True
        if self.port in self._close_errors:
            raise self._close_errors[self.port]


class TestVerifyOpenPort(unittest.TestCase):
    def test_commissioned_identities_are_distinct(self):
        self.assertRegex(ur.TOP_HASH, r"^[a-f0-9]{64}$")
        self.assertRegex(ur.WRIST_HASH, r"^[a-f0-9]{64}$")
        self.assertNotEqual(ur.TOP_HASH,ur.WRIST_HASH)

    @mock.patch.object(ur, 'TOP_HASH', 'TOP_PLACEHOLDER')
    @mock.patch.object(ur, 'WRIST_HASH', 'WRIST_PLACEHOLDER')
    def test_default_placeholders_defined_and_rejected(self) -> None:
        self.assertEqual(ur.TOP_HASH, "TOP_PLACEHOLDER")
        self.assertEqual(ur.WRIST_HASH, "WRIST_PLACEHOLDER")
        ser = _FakeSerial(port="COM15")
        ser.is_open = True
        with mock.patch.object(ur.ws, "_borrowed") as mock_borrowed:
            with self.assertRaises(RuntimeError):
                ur.verify_open_port(ser, "top")
            with self.assertRaises(RuntimeError):
                ur.verify_open_port(ser, "wrist")
            mock_borrowed.assert_not_called()

    def test_verify_open_port_top_and_wrist_success(self) -> None:
        for role, chip_repr, expected_hash_attr in (
            ("top", _TOP_CHIP_REPR, "TOP_HASH"),
            ("wrist", _WRIST_CHIP_REPR, "WRIST_HASH"),
        ):
            with self.subTest(role=role):
                ser = _FakeSerial(port="COM15")
                ser.is_open = True
                borrowed_calls: list[tuple[object, str]] = []
                call_args: list[tuple[object, str, str]] = []
                fake_repl = object()

                @contextmanager
                def fake_borrowed(s, token):
                    borrowed_calls.append((s, token))
                    yield fake_repl

                def fake_call(repl, setup_code, expr):
                    call_args.append((repl, setup_code, expr))
                    return chip_repr

                expected_val = _TOP_SHA256 if role == "top" else _WRIST_SHA256
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, expected_hash_attr, expected_val))
                    stack.enter_context(mock.patch.object(ur.ws, "_borrowed", side_effect=fake_borrowed))
                    stack.enter_context(mock.patch.object(ur.ws, "_call", side_effect=fake_call))
                    self.assertTrue(ur.verify_open_port(ser, role))

                self.assertEqual(len(borrowed_calls), 1)
                self.assertIs(borrowed_calls[0][0], ser)
                self.assertEqual(len(borrowed_calls[0][1]), 32)
                self.assertEqual(
                    call_args,
                    [(fake_repl, "import machine", "repr(machine.chipid())")],
                )
                # 不关闭调用方持有的串口，也不改 DTR/RTS
                self.assertTrue(ser.is_open)
                self.assertEqual(ser.close_calls, 0)
                self.assertIsNone(ser.dtr)
                self.assertIsNone(ser.rts)

    def test_verify_open_port_rejects_invalid_role(self) -> None:
        ser = _FakeSerial(port="COM15")
        ser.is_open = True
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
            mock_borrowed = stack.enter_context(mock.patch.object(ur.ws, "_borrowed"))
            for bad_role in ("other", "TOP", "", None):
                with self.assertRaises(ValueError):
                    ur.verify_open_port(ser, bad_role)  # type: ignore[arg-type]
            mock_borrowed.assert_not_called()

    def test_verify_open_port_rejects_busy_or_closed_port(self) -> None:
        for bad_waiting in (1, 16, -1, False, None):
            with self.subTest(bad_waiting=bad_waiting):
                ser = _FakeSerial(port="COM15", in_waiting_by_port={"COM15": bad_waiting})
                ser.is_open = True
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
                    mock_borrowed = stack.enter_context(mock.patch.object(ur.ws, "_borrowed"))
                    with self.assertRaises(RuntimeError):
                        ur.verify_open_port(ser, "top")
                    mock_borrowed.assert_not_called()

        closed_ser = _FakeSerial(port="COM15")
        closed_ser.is_open = False
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            mock_borrowed = stack.enter_context(mock.patch.object(ur.ws, "_borrowed"))
            with self.assertRaises(RuntimeError):
                ur.verify_open_port(closed_ser, "top")
            mock_borrowed.assert_not_called()

    def test_verify_open_port_rejects_mismatch_and_exceptions_without_leaking_chipid(self) -> None:
        ser = _FakeSerial(port="COM15")
        ser.is_open = True

        buf_out, buf_err = io.StringIO(), io.StringIO()
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
            stack.enter_context(mock.patch.object(ur.ws, "_borrowed", side_effect=_passthrough_borrowed))
            stack.enter_context(mock.patch.object(ur.ws, "_call", return_value=_WRIST_CHIP_REPR))
            stack.enter_context(redirect_stdout(buf_out))
            stack.enter_context(redirect_stderr(buf_err))
            with self.assertRaises(RuntimeError) as ctx:
                ur.verify_open_port(ser, "top")

        combined = buf_out.getvalue() + buf_err.getvalue() + str(ctx.exception)
        self.assertNotIn("WRIST_SECRET_CHIPID", combined)
        self.assertNotIn("TOP_SECRET_CHIPID", combined)

        # ws._call 抛异常时同样拒绝且不泄露原始信息
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            stack.enter_context(mock.patch.object(ur.ws, "_borrowed", side_effect=_passthrough_borrowed))
            stack.enter_context(mock.patch.object(ur.ws, "_call", side_effect=OSError(_UNKNOWN_CHIP_REPR)))
            with self.assertRaises(RuntimeError) as ctx2:
                ur.verify_open_port(ser, "top")
            self.assertNotIn("UNKNOWN_SECRET_CHIPID", str(ctx2.exception))

        # 空串 / 非字符串返回同样拒绝
        for bad_ret in ("", "   ", None, b"bytes"):
            with ExitStack() as stack:
                stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
                stack.enter_context(mock.patch.object(ur.ws, "_borrowed", side_effect=_passthrough_borrowed))
                stack.enter_context(mock.patch.object(ur.ws, "_call", return_value=bad_ret))
                with self.assertRaises(RuntimeError):
                    ur.verify_open_port(ser, "top")

        # in_waiting 读取异常同样拒绝
        err_ser = _FakeSerial(port="COM15", in_waiting_by_port={"COM15": OSError("usb drop")})
        err_ser.is_open = True
        with mock.patch.object(ur, "TOP_HASH", _TOP_SHA256):
            with self.assertRaises(RuntimeError):
                ur.verify_open_port(err_ser, "top")

        # TOP_HASH 与 WRIST_HASH 相同也拒绝
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _TOP_SHA256))
            with self.assertRaises(RuntimeError):
                ur.verify_open_port(ser, "top")


class TestDetectDualPorts(unittest.TestCase):
    def _setup_detect_stack(
        self,
        stack: ExitStack,
        comports_list: list[SimpleNamespace],
        chip_by_port: dict[str, object],
        *,
        in_waiting_by_port: dict[str, object] | None = None,
        open_errors: dict[str, Exception] | None = None,
        close_errors: dict[str, Exception] | None = None,
        top_hash: str = _TOP_SHA256,
        wrist_hash: str = _WRIST_SHA256,
        sleep_error_on_call: int | None = None,
    ):
        created_serials: list[_FakeSerial] = []
        sleep_calls: list[float] = []
        ws_calls: list[str] = []
        buf_out, buf_err = io.StringIO(), io.StringIO()

        def make_serial(**kwargs):
            s = _FakeSerial(
                in_waiting_by_port=in_waiting_by_port,
                open_errors=open_errors,
                close_errors=close_errors,
                **kwargs,
            )
            created_serials.append(s)
            return s

        def fake_sleep(sec: float) -> None:
            sleep_calls.append(sec)
            if created_serials:
                created_serials[-1].events.append(f"sleep:{sec}")
            if sleep_error_on_call is not None and len(sleep_calls) == sleep_error_on_call:
                raise RuntimeError("sleep interrupted")

        @contextmanager
        def fake_borrowed(s, _token):
            s.events.append("borrowed")
            yield s

        def fake_call(repl, setup_code, expr):
            self.assertEqual(setup_code, "import machine")
            self.assertEqual(expr, "repr(machine.chipid())")
            repl.events.append("call")
            ws_calls.append(repl.port)
            val = chip_by_port[repl.port]
            if isinstance(val, Exception):
                raise val
            return val

        stack.enter_context(mock.patch.object(ur, "TOP_HASH", top_hash))
        stack.enter_context(mock.patch.object(ur, "WRIST_HASH", wrist_hash))
        stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=comports_list))
        stack.enter_context(mock.patch.object(ur.serial, "Serial", side_effect=make_serial))
        stack.enter_context(mock.patch.object(ur.time, "sleep", side_effect=fake_sleep))
        stack.enter_context(mock.patch.object(ur.ws, "_borrowed", side_effect=fake_borrowed))
        stack.enter_context(mock.patch.object(ur.ws, "_call", side_effect=fake_call))
        stack.enter_context(redirect_stdout(buf_out))
        stack.enter_context(redirect_stderr(buf_err))
        return created_serials, sleep_calls, ws_calls, buf_out, buf_err

    def test_detect_dual_ports_independent_of_order_com_or_usb_serial(self) -> None:
        # 故意颠倒顺序、反置 COM 号与误导性 USB 序列号，验证完全依赖板端 chipid 哈希
        ports = [
            _make_port_info(
                "COM3",
                *cfg.CAM_TOP_OTG_VID_PID,
                hwid="USB VID:PID=1209:ABD1 SER=FAKE_TOP_0001",
                serial_number="FAKE_TOP_0001",
            ),
            _make_port_info(
                "COM99",
                *cfg.CAM_TOP_OTG_VID_PID,
                hwid="USB VID:PID=1209:ABD1 SER=FAKE_WRIST_0002",
                serial_number="FAKE_WRIST_0002",
            ),
            *_ch342_and_leader_ports(),
        ]
        with ExitStack() as stack:
            serials, sleeps, ws_calls, buf_out, buf_err = self._setup_detect_stack(
                stack,
                ports,
                {"COM3": _WRIST_CHIP_REPR, "COM99": _TOP_CHIP_REPR},
            )
            res = ur.detect_dual_ports()

        self.assertEqual(res.cam_top_otg, "COM99")
        self.assertEqual(res.cam_wrist_otg, "COM3")
        self.assertEqual(res.cam_top_ctrl, "COM10")
        self.assertEqual(res.cam_wrist_ctrl, "COM9")
        self.assertEqual(res.cam_wrist_repl, "COM11")
        for attr in ("cam_top_otg", "cam_wrist_otg", "cam_top_ctrl", "cam_wrist_ctrl", "cam_wrist_repl"):
            self.assertIsInstance(getattr(res, attr), str)

        self.assertEqual(sleeps, [0.2, 0.2])
        self.assertEqual(ws_calls, ["COM3", "COM99"])
        self.assertEqual(len(serials), 2)
        for s in serials:
            self.assertEqual(
                s.init_kwargs,
                {"port": None, "baudrate": 115200, "timeout": 0.08, "write_timeout": 1.5},
            )
            self.assertTrue(s.closed)
            self.assertEqual(s.close_calls, 1)
            # 双 CDC 开 dtr、关 rts，再 open，再 sleep(0.2)，再检查 in_waiting 与读取，最后 close
            idx_dtr = s.events.index("dtr=True")
            idx_rts = s.events.index("rts=False")
            idx_open = s.events.index(f"open:{s.port}")
            idx_sleep = s.events.index("sleep:0.2")
            idx_wait = s.events.index("in_waiting")
            idx_call = s.events.index("call")
            idx_close = s.events.index("close")
            self.assertLess(idx_dtr, idx_open)
            self.assertLess(idx_rts, idx_open)
            self.assertLess(idx_open, idx_sleep)
            self.assertLess(idx_sleep, idx_wait)
            self.assertLess(idx_wait, idx_call)
            self.assertLess(idx_call, idx_close)

        leaked = buf_out.getvalue() + buf_err.getvalue() + repr(res)
        self.assertNotIn("TOP_SECRET_CHIPID", leaked)
        self.assertNotIn("WRIST_SECRET_CHIPID", leaked)

    def test_rejects_wrong_cdc_count(self) -> None:
        base = _ch342_and_leader_ports()
        for count in (0, 1, 3):
            with self.subTest(cdc_count=count):
                cdcs = [
                    _make_port_info(f"COM{20 + i}", *cfg.CAM_TOP_OTG_VID_PID)
                    for i in range(count)
                ]
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
                    stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
                    stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=cdcs + base))
                    mock_serial = stack.enter_context(mock.patch.object(ur.serial, "Serial"))
                    with self.assertRaises(RuntimeError):
                        ur.detect_dual_ports()
                    mock_serial.assert_not_called()

    def test_rejects_missing_or_duplicate_ch342(self) -> None:
        two_cdcs = [
            _make_port_info("COM15", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("COM18", *cfg.CAM_TOP_OTG_VID_PID),
        ]
        # 逐个删掉 3 个必需 CH342 端口（索引 0=top_ctrl, 2=wrist_ctrl, 3=wrist_repl）
        for drop_idx in (0, 2, 3):
            with self.subTest(drop_idx=drop_idx):
                ch342 = _ch342_and_leader_ports()
                del ch342[drop_idx]
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
                    stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
                    stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=two_cdcs + ch342))
                    mock_serial = stack.enter_context(mock.patch.object(ur.serial, "Serial"))
                    with self.assertRaises(RuntimeError):
                        ur.detect_dual_ports()
                    mock_serial.assert_not_called()

        # 重复出现两个 top_ctrl
        dup_ch342 = _ch342_and_leader_ports() + [
            _make_port_info(
                "COM30",
                *cfg.CH342_VID_PID,
                hwid=f"USB VID:PID=1A86:55D2 SER={cfg.CAM_TOP_CH342_SER} MI_00",
                description="USB-Enhanced-SERIAL-A CH342",
            )
        ]
        with ExitStack() as stack:
            stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
            stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
            stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=two_cdcs + dup_ch342))
            mock_serial = stack.enter_context(mock.patch.object(ur.serial, "Serial"))
            with self.assertRaises(RuntimeError):
                ur.detect_dual_ports()
            mock_serial.assert_not_called()

    def test_rejects_duplicate_port_names(self) -> None:
        # CDC 间端口名重复（含大小写不同）
        dup_cdc = [
            _make_port_info("COM15", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("com15", *cfg.CAM_TOP_OTG_VID_PID),
            *_ch342_and_leader_ports(),
        ]
        # CDC 与 CH342 控制口端口名冲突
        overlap_ctrl = [
            _make_port_info("COM10", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("COM18", *cfg.CAM_TOP_OTG_VID_PID),
            *_ch342_and_leader_ports(top_ctrl="COM10"),
        ]
        for label, ports in (("dup_cdc", dup_cdc), ("overlap_ctrl", overlap_ctrl)):
            with self.subTest(label=label):
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, "TOP_HASH", _TOP_SHA256))
                    stack.enter_context(mock.patch.object(ur, "WRIST_HASH", _WRIST_SHA256))
                    stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=ports))
                    mock_serial = stack.enter_context(mock.patch.object(ur.serial, "Serial"))
                    with self.assertRaises(RuntimeError):
                        ur.detect_dual_ports()
                    mock_serial.assert_not_called()

    def test_rejects_unknown_or_duplicate_chip_hashes_and_releases_ports(self) -> None:
        ports = [
            _make_port_info("COM15", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("COM18", *cfg.CAM_TOP_OTG_VID_PID),
            *_ch342_and_leader_ports(),
        ]
        cases = (
            ("unknown_first", {"COM15": _UNKNOWN_CHIP_REPR, "COM18": _WRIST_CHIP_REPR}),
            ("unknown_second", {"COM15": _TOP_CHIP_REPR, "COM18": _UNKNOWN_CHIP_REPR}),
            ("dup_top", {"COM15": _TOP_CHIP_REPR, "COM18": _TOP_CHIP_REPR}),
            ("dup_wrist", {"COM15": _WRIST_CHIP_REPR, "COM18": _WRIST_CHIP_REPR}),
        )
        for label, chip_map in cases:
            with self.subTest(label=label):
                with ExitStack() as stack:
                    serials, _sleeps, _calls, buf_out, buf_err = self._setup_detect_stack(
                        stack, ports, chip_map
                    )
                    with self.assertRaises(RuntimeError) as ctx:
                        ur.detect_dual_ports()

                self.assertTrue(serials)
                self.assertTrue(all(s.closed for s in serials))
                leaked = buf_out.getvalue() + buf_err.getvalue() + str(ctx.exception)
                self.assertNotIn("UNKNOWN_SECRET_CHIPID", leaked)
                self.assertNotIn("TOP_SECRET_CHIPID", leaked)
                self.assertNotIn("WRIST_SECRET_CHIPID", leaked)

    def test_releases_all_ports_on_stream_activity_or_any_exception(self) -> None:
        ports = [
            _make_port_info("COM15", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("COM18", *cfg.CAM_TOP_OTG_VID_PID),
            *_ch342_and_leader_ports(),
        ]

        # 场景 1: 第二个 CDC 串口有未读流，拒绝且不对其调用 ws._call，全部释放
        with ExitStack() as stack:
            serials, _sleeps, ws_calls, _out, _err = self._setup_detect_stack(
                stack,
                ports,
                {"COM15": _TOP_CHIP_REPR, "COM18": _WRIST_CHIP_REPR},
                in_waiting_by_port={"COM18": 4},
            )
            with self.assertRaises(RuntimeError):
                ur.detect_dual_ports()
        self.assertEqual(len(serials), 2)
        self.assertEqual(ws_calls, ["COM15"])
        self.assertTrue(all(s.closed for s in serials))

        # 场景 2: 第二个 CDC 打开时抛 OSError，全部释放
        with ExitStack() as stack:
            serials2, _sleeps, _calls, _out, _err = self._setup_detect_stack(
                stack,
                ports,
                {"COM15": _TOP_CHIP_REPR, "COM18": _WRIST_CHIP_REPR},
                open_errors={"COM18": OSError("port busy")},
            )
            with self.assertRaises(OSError):
                ur.detect_dual_ports()
        self.assertEqual(len(serials2), 2)
        self.assertTrue(all(s.closed for s in serials2))

        # 场景 3: 第二个 CDC 在 ws._call 抛异常，全部释放
        with ExitStack() as stack:
            serials3, _sleeps, _calls, _out, _err = self._setup_detect_stack(
                stack,
                ports,
                {"COM15": _TOP_CHIP_REPR, "COM18": TimeoutError("repl timeout")},
            )
            with self.assertRaises(RuntimeError):
                ur.detect_dual_ports()
        self.assertEqual(len(serials3), 2)
        self.assertTrue(all(s.closed for s in serials3))

        # 场景 4: 第二个 CDC 在 sleep(0.2) 时抛异常，全部释放
        with ExitStack() as stack:
            serials4, _sleeps, _calls, _out, _err = self._setup_detect_stack(
                stack,
                ports,
                {"COM15": _TOP_CHIP_REPR, "COM18": _WRIST_CHIP_REPR},
                sleep_error_on_call=2,
            )
            with self.assertRaises(RuntimeError):
                ur.detect_dual_ports()
        self.assertEqual(len(serials4), 2)
        self.assertTrue(all(s.closed for s in serials4))

        # 场景 5: close() 异常也拒绝
        with ExitStack() as stack:
            serials5, _sleeps, _calls, _out, _err = self._setup_detect_stack(
                stack,
                ports,
                {"COM15": _TOP_CHIP_REPR, "COM18": _WRIST_CHIP_REPR},
                close_errors={"COM15": OSError("close failed")},
            )
            with self.assertRaises(RuntimeError):
                ur.detect_dual_ports()
        self.assertEqual(len(serials5), 1)
        self.assertTrue(serials5[0].closed)

    def test_rejects_placeholder_or_equal_hashes(self) -> None:
        ports = [
            _make_port_info("COM15", *cfg.CAM_TOP_OTG_VID_PID),
            _make_port_info("COM18", *cfg.CAM_TOP_OTG_VID_PID),
            *_ch342_and_leader_ports(),
        ]
        for th, wh in (
            ("TOP_PLACEHOLDER", _WRIST_SHA256),
            (_TOP_SHA256, "WRIST_PLACEHOLDER"),
            (_TOP_SHA256, _TOP_SHA256),
            ("not-a-sha256", _WRIST_SHA256),
        ):
            with self.subTest(th=th, wh=wh):
                with ExitStack() as stack:
                    stack.enter_context(mock.patch.object(ur, "TOP_HASH", th))
                    stack.enter_context(mock.patch.object(ur, "WRIST_HASH", wh))
                    stack.enter_context(mock.patch.object(ur.list_ports, "comports", return_value=ports))
                    mock_serial = stack.enter_context(mock.patch.object(ur.serial, "Serial"))
                    with self.assertRaises(RuntimeError):
                        ur.detect_dual_ports()
                    mock_serial.assert_not_called()


if __name__ == "__main__":
    unittest.main()
