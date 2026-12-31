"""两块 K230 的独立串口独占与时钟电源管理（Windows 直连 REF 架构）。

同时支持现有单 USB CDC（俯视 OTG + 腕部 CH342）与新双 USB CDC 纯相机模式。
保持主控原状态，不包含运动、使能、夹爪、复位、写盘和网络命令。
"""
from __future__ import annotations

import ast
from datetime import datetime
import sys
import time
import uuid

import serial
from serial.tools import list_ports

from tools.imitation.config import CAM_TOP_OTG_VID_PID, detect_hardware_ports
try:
    from tools.imitation import usb_roles
    from tools.imitation.usb_roles import detect_dual_ports, verify_open_port
except ImportError:  # pragma: no cover - 允许离线或延迟注入 mock
    usb_roles = None
    detect_dual_ports = None
    verify_open_port = None
from workbench import wrist_stream as ws

_VALID_BOARDS = ("top", "wrist")
_VALID_OPS = ("status", "sleep", "wake")
_IDLE_CHECK_DELAY_S = 0.22
_COLD_TOP_AUTH = "cold_top_readonly"
_TOP_NORMAL_CPU_HZ = 1600000000
_TOP_NORMAL_KPU_HZ = 800000000
_ORIG_USB_ROLES = usb_roles
_ORIG_DETECT_DUAL_PORTS = detect_dual_ports
_ORIG_VERIFY_OPEN_PORT = verify_open_port

# 纯 ASCII 板端代码：不发中断、不重启、不写盘、不停止已有任务。
# 单 CDC 腕部仍强制核验 dummy_controller 的两把授权锁均为 False；
# 双 USB CDC 纯相机腕部无控制器，强制核验 /sdcard/dual_usb_wrist.marker、
# 无 dummy_controller 活动与启动文件且 _LP_TOP_CLOSED 不为 False，返回 'camera_only'；
# 双 USB 已验身俯视板在仅读 status 且物理冷启动缺失 _LP_TOP_CLOSED 时，
# 严格核验无占用/无控制器/无离线任务/无腕部标记、未低功耗且处于正常时钟档后返回 'cold_top_readonly'。
_CODE = r"""
def _direct_board_clock(wrist, mode, camera_only=False, verified_dual_top=False):
    import os, sys, standby_power as power
    from mpp import pm

    def clocks():
        return tuple((d.get_profile(), d.get_governor(), d.get_freq()) for d in (pm.cpu, pm.kpu))

    def gate():
        if type(verified_dual_top) is not bool:
            raise RuntimeError('invalid verified_dual_top')
        if verified_dual_top and (wrist or camera_only or mode != 'status'):
            raise RuntimeError('invalid verified_dual_top')
        if globals().get('_CW_STATE') is not None or globals().get('_HUD') is not None:
            raise RuntimeError('camera occupied')
        if globals().get('_vs_lcd_on'):
            raise RuntimeError('lcd occupied')
        names = os.listdir('/sdcard')
        if 'offline_motion_test.enable' in names or 'offline_motion_test.running' in names:
            raise RuntimeError('standalone task present')
        service = sys.modules.get('vision_service')
        if service is not None:
            v = service.get_service().status(False)
            if v.get('state') != 'STOPPED' or v.get('thread_running') is not False:
                raise RuntimeError('vision occupied')
        vm = sys.modules.get('vision_main')
        if vm is not None and hasattr(vm, 'camera_lent') and vm.camera_lent():
            raise RuntimeError('camera lent')
        for cap_name in ('calibration_capture', 'nn_dataset_capture'):
            session = getattr(sys.modules.get(cap_name), '_session', None)
            if session is not None and getattr(session, 'state', None) != 'STOPPED':
                raise RuntimeError('capture occupied')
        if not wrist:
            if camera_only:
                raise RuntimeError('invalid camera_only for top')
            if 'dual_usb_wrist.marker' in names:
                raise RuntimeError('wrist marker on top')
            if '_LP_TOP_CLOSED' in globals():
                if globals().get('_LP_TOP_CLOSED') is not True:
                    raise RuntimeError('camera not released')
                return None
            if not (verified_dual_top is True and mode == 'status'):
                raise RuntimeError('camera not released')
            if sys.modules.get('dummy_controller') is not None or globals().get('dummy_controller') is not None:
                raise RuntimeError('controller module active')
            for mod_name in sys.modules:
                if isinstance(mod_name, str) and mod_name.startswith('dummy_controller.') and sys.modules.get(mod_name) is not None:
                    raise RuntimeError('controller module active')
            if 'dummy_controller' in names or 'dummy_controller.py' in names or 'dummy_controller.mpy' in names:
                raise RuntimeError('controller file present')
            for fname in names:
                if isinstance(fname, str) and fname.startswith('offline_motion_test'):
                    raise RuntimeError('standalone task present')
            if power._profiles is not None:
                raise RuntimeError('cold top in low power')
            return 'cold_top_readonly'
        if camera_only:
            if 'dual_usb_wrist.marker' not in names:
                raise RuntimeError('wrist marker missing')
            if sys.modules.get('dummy_controller') is not None or globals().get('dummy_controller') is not None:
                raise RuntimeError('controller module active')
            for mod_name in sys.modules:
                if isinstance(mod_name, str) and mod_name.startswith('dummy_controller.') and sys.modules.get(mod_name) is not None:
                    raise RuntimeError('controller module active')
            if 'dummy_controller.py' in names or 'dummy_controller.mpy' in names:
                raise RuntimeError('controller file present')
            for fname in names:
                if isinstance(fname, str) and fname.startswith('offline_motion_test'):
                    raise RuntimeError('standalone task present')
            if globals().get('_LP_TOP_CLOSED') is False:
                raise RuntimeError('camera not released')
            return 'camera_only'
        dc = sys.modules.get('dummy_controller')
        if dc is None:
            raise RuntimeError('controller module missing')
        auth = dc.get_controller().authorization_status(False)
        if not isinstance(auth, dict):
            raise RuntimeError('controller auth invalid')
        motion = auth.get('motion_armed')
        maint = auth.get('maintenance_armed')
        if motion is not False or maint is not False:
            raise RuntimeError('controller not locked')
        return (motion, maint)

    if mode not in ('status', 'sleep', 'wake'):
        return 'DENIED'
    try:
        auth = gate()
        if mode == 'sleep' and power._profiles is None:
            power.set_low_power(True, True)
        if mode == 'wake' and power._profiles is not None:
            power.set_low_power(False, True)
        if mode != 'status':
            auth = gate()
        low = power._profiles is not None and bool(power._profiles.confirmed())
        if power._profiles is not None and not low:
            return 'UNCONFIRMED'
        cur = clocks()
        if auth == 'cold_top_readonly':
            if (mode != 'status' or low is not False or power._profiles is not None
                    or type(cur[0][2]) is not int or type(cur[1][2]) is not int
                    or cur[0][2] != 1600000000 or cur[1][2] != 800000000):
                raise RuntimeError('cold top clock mismatch')
        return repr((cur, low, auth))
    except Exception as exc:
        return 'NOT_READY ' + str(exc)[:60]
"""


def _resolve_usb_roles():
    if usb_roles is not _ORIG_USB_ROLES and usb_roles is not None:
        return usb_roles
    mod = sys.modules.get("tools.imitation.usb_roles")
    if mod is not None:
        return mod
    if usb_roles is not None:
        return usb_roles
    from tools.imitation import usb_roles as imported_mod  # type: ignore

    return imported_mod


def _get_detect_dual_ports():
    if detect_dual_ports is not _ORIG_DETECT_DUAL_PORTS and detect_dual_ports is not None:
        return detect_dual_ports
    mod = _resolve_usb_roles()
    fn = getattr(mod, "detect_dual_ports", None)
    if fn is None:
        raise RuntimeError("缺少双 USB CDC 角色识别接口 detect_dual_ports")
    return fn


def _get_verify_open_port():
    if verify_open_port is not _ORIG_VERIFY_OPEN_PORT and verify_open_port is not None:
        return verify_open_port
    mod = _resolve_usb_roles()
    fn = getattr(mod, "verify_open_port", None)
    if fn is None:
        raise RuntimeError("缺少双 USB CDC 串口身份核验接口 verify_open_port")
    return fn


def _detect_board_mode_and_ports() -> tuple[dict[str, str], bool]:
    ports = list(list_ports.comports())
    cdc_ports = [x for x in ports if (x.vid, x.pid) == CAM_TOP_OTG_VID_PID]
    cdc_count = len(cdc_ports)
    if cdc_count == 2:
        dual = _get_detect_dual_ports()()
        top_port = getattr(dual, "cam_top_otg", None)
        wrist_port = getattr(dual, "cam_wrist_otg", None)
        if (not isinstance(top_port, str) or not top_port.strip()
                or not isinstance(wrist_port, str) or not wrist_port.strip()
                or top_port == wrist_port):
            raise RuntimeError("未确认双 USB CDC 两块 K230 的身份")
        cdc_devices = {getattr(x, "device", None) for x in cdc_ports if getattr(x, "device", None)}
        if cdc_devices and (top_port not in cdc_devices or wrist_port not in cdc_devices):
            raise RuntimeError("双 USB CDC 端口与枚举结果不匹配，禁止回退到非 CDC 串口")
        return ({"top": top_port, "wrist": wrist_port}, True)
    if cdc_count == 1:
        hw = detect_hardware_ports(ports)
        if (not hw.cam_wrist_ctrl or not hw.cam_wrist_repl
                or not hw.cam_top_ctrl or not hw.cam_top_otg
                or hw.cam_wrist_repl == hw.cam_top_otg):
            raise RuntimeError("未确认两块 K230 的身份")
        return ({"top": hw.cam_top_otg, "wrist": hw.cam_wrist_repl}, False)
    raise RuntimeError("未确认两块 K230 的身份")


def _detect_board_ports() -> dict[str, str]:
    names, _ = _detect_board_mode_and_ports()
    return names


_ORIG_DETECT_BOARD_PORTS = _detect_board_ports


def _open_idle_port(name: str, *, dual_cdc: bool = False) -> serial.Serial:
    port = serial.Serial(port=None, baudrate=115200, timeout=0.08, write_timeout=1.5)
    try:
        port.dtr = dual_cdc  # CanMV CDC v1.8 requires DTR, CH342 must remain low.
        port.rts = False
        port.port = name
        port.open()
        time.sleep(_IDLE_CHECK_DELAY_S)
        if port.in_waiting:
            raise RuntimeError(f"{name} 有活动，未打断现有任务")
        return port
    except Exception:
        try:
            port.close()
        except Exception:
            pass
        raise


def _valid_freq(value: object) -> bool:
    return type(value) is int and value > 0


class Boards:
    """同时独占两块 K230 串口的上下文管理器。"""

    def __init__(self) -> None:
        self._ports: dict[str, serial.Serial] = {}
        self._names: dict[str, str] = {}
        self._dual_usb: bool = False
        self._verified: bool = False

    @property
    def dual_usb(self) -> bool:
        return self._dual_usb

    def __enter__(self) -> Boards:
        if self._ports:
            raise RuntimeError("Boards 已处于打开状态")
        if _detect_board_ports is not _ORIG_DETECT_BOARD_PORTS:
            names = _detect_board_ports()
            dual_usb = False
        else:
            names, dual_usb = _detect_board_mode_and_ports()
        opened: dict[str, serial.Serial] = {}
        try:
            for which in _VALID_BOARDS:
                opened[which] = _open_idle_port(names[which], dual_cdc=True) if dual_usb else _open_idle_port(names[which])
            if dual_usb:
                verify_fn = _get_verify_open_port()
                for which in _VALID_BOARDS:
                    ok = verify_fn(opened[which], which)
                    if ok is False:
                        raise RuntimeError(f"{which} 串口身份核验失败")
        except Exception:
            for port in opened.values():
                try:
                    port.close()
                except Exception:
                    pass
            raise
        self._ports = opened
        self._names = names
        self._dual_usb = dual_usb
        self._verified = True
        return self

    def close(self) -> None:
        ports = self._ports
        self._ports = {}
        self._names = {}
        self._dual_usb = False
        self._verified = False
        first_error: Exception | None = None
        for port in ports.values():
            try:
                port.close()
            except Exception as exc:
                if first_error is None:
                    first_error = exc
        if first_error is not None:
            raise first_error

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def read(self, which: str, op: str = "status") -> dict:
        if which not in _VALID_BOARDS or op not in _VALID_OPS:
            raise ValueError("无效的设备或操作")
        port = self._ports.get(which)
        if port is None or not self._verified:
            raise RuntimeError("串口未打开，请先通过 with Boards() 使用")
        wrist = which == "wrist"
        camera_only = wrist and self._dual_usb
        verified_dual_top = (
            self._verified
            and self._dual_usb
            and which == "top"
            and op == "status"
        )
        if camera_only:
            expr = f"_direct_board_clock(True, {op!r}, True)"
        elif verified_dual_top:
            expr = f"_direct_board_clock(False, {op!r}, verified_dual_top=True)"
        else:
            expr = f"_direct_board_clock({wrist}, {op!r})"
        with ws._borrowed(port, uuid.uuid4().hex) as repl:
            res = ws._call(repl, _CODE, expr)
        if not isinstance(res, str) or not res.startswith("("):
            raise RuntimeError(f"{which} {op} 未通过检查 {str(res)[:80]}")
        try:
            parsed = ast.literal_eval(res)
        except (SyntaxError, ValueError) as exc:
            raise RuntimeError("回读时钟格式无效") from exc
        if not isinstance(parsed, tuple) or len(parsed) != 3:
            raise RuntimeError("回读时钟格式无效")
        clocks, low, auth = parsed
        if (not isinstance(clocks, tuple) or len(clocks) != 2
                or any(not isinstance(d, tuple) or len(d) != 3 or not _valid_freq(d[2]) for d in clocks)
                or type(low) is not bool):
            raise RuntimeError("回读时钟格式无效")
        cold_top_readonly = False
        if camera_only:
            if auth != "camera_only":
                raise RuntimeError("回读纯相机腕部状态无效")
        elif wrist:
            if auth != (False, False):
                raise RuntimeError("回读主控锁定状态无效")
        elif auth == _COLD_TOP_AUTH:
            if (not verified_dual_top
                    or low is not False
                    or clocks[0][2] != _TOP_NORMAL_CPU_HZ
                    or clocks[1][2] != _TOP_NORMAL_KPU_HZ):
                raise RuntimeError("回读冷启动俯视板状态无效")
            cold_top_readonly = True
        elif auth is not None:
            raise RuntimeError("回读俯视板状态无效")
        if op != "status" and low != (op == "sleep"):
            raise RuntimeError(f"{which} 未确认目标时钟档")
        return {
            "board": which,
            "port": self._names[which],
            "op": op,
            "time": datetime.now().astimezone().isoformat(timespec="seconds"),
            "low": low,
            "cpu_hz": clocks[0][2],
            "kpu_hz": clocks[1][2],
            "clocks": clocks,
            "auth": auth,
            "camera_only": camera_only,
            "camera_closed": None if cold_top_readonly else True,
            "cold_top_readonly": cold_top_readonly,
        }
