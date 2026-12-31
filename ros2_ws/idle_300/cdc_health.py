#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Windows USB CDC (1209:ABD1) 短时只读健康探测子进程与编排器。

职责：
- 仅在 Windows 实际硬件路径（自动休眠触发前、手动 wake、手动 check）中，于持有 switch_lock 且未打开 REF 前调用。
- 通过 serial.tools.list_ports.comports 仅识别 1209:ABD1 且精确 COM<数字> 名称，数量必须为 1 或 2。
- 逐个以无窗口子进程显式执行 `sys.executable -B -X utf8 cdc_health.py COMxx`（禁止 shell）。
- 子进程再次枚举核对身份后，仅使用 ctypes Win32 `CreateFileW`(独占只读) / `GetCommState`(DCB) / `CloseHandle` 探测，
  不读写任何字节、不调用 SetCommState、不改 DTR/RTS/波特率、不打开其他端口。
- 父进程对每个子进程限时 `wait(timeout=5)`；超时仅终止该子进程并限时等待 `0.25s`，不使用 Popen 上下文管理器、
  `communicate()` 或任何管道，防止驱动内核 IRP 卡死拖垮主流程。
- 安全错误分类仅保留已校验 COM 端口、分类与错误码，不泄露路径、命令行或原始异常文本。
"""

from __future__ import annotations

import ctypes
import dataclasses
import re
import subprocess
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# 常量与退出码定义
# ---------------------------------------------------------------------------

AUX_VID = 0x1209
AUX_PID = 0xABD1

PROBE_TIMEOUT_SEC = 5.0
TERMINATE_WAIT_SEC = 0.25

# Win32 常量
GENERIC_READ = 0x80000000
OPEN_EXISTING = 3
FILE_ATTRIBUTE_NORMAL = 0x00000080
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
CREATE_NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)

# 子进程结构化退出码（0..255，跨平台安全且无需管道）
EXIT_OK = 0
EXIT_INVALID_PORT = 2
EXIT_IDENTITY_MISMATCH = 10
EXIT_COUNT_INVALID = 11
EXIT_ENUM_FAILED = 12
EXIT_ACCESS_DENIED = 20
EXIT_DEVICE_DISCONNECTED = 21
EXIT_OPEN_FAILED = 22
EXIT_STATE_DISCONNECTED = 30
EXIT_GET_COMM_STATE_FAILED = 31
EXIT_CLOSE_FAILED = 40
EXIT_UNSUPPORTED_PLATFORM = 50

_EXIT_CODE_CATEGORY: Dict[int, str] = {
    EXIT_INVALID_PORT: "invalid_port",
    EXIT_IDENTITY_MISMATCH: "identity_mismatch",
    EXIT_COUNT_INVALID: "count_invalid",
    EXIT_ENUM_FAILED: "enum_failed",
    EXIT_ACCESS_DENIED: "access_denied",
    EXIT_DEVICE_DISCONNECTED: "device_disconnected",
    EXIT_OPEN_FAILED: "open_failed",
    EXIT_STATE_DISCONNECTED: "device_disconnected",
    EXIT_GET_COMM_STATE_FAILED: "get_comm_state_failed",
    EXIT_CLOSE_FAILED: "close_failed",
    EXIT_UNSUPPORTED_PLATFORM: "unsupported_platform",
}

# Win32 错误码分类集合
_ACCESS_DENIED_WINERRORS = frozenset(
    {
        5,    # ERROR_ACCESS_DENIED
        32,   # ERROR_SHARING_VIOLATION
        33,   # ERROR_LOCK_VIOLATION
        170,  # ERROR_BUSY
    }
)

_DISCONNECTED_WINERRORS = frozenset(
    {
        2,     # ERROR_FILE_NOT_FOUND
        3,     # ERROR_PATH_NOT_FOUND
        20,    # ERROR_BAD_UNIT
        21,    # ERROR_NOT_READY
        22,    # ERROR_BAD_COMMAND
        31,    # ERROR_GEN_FAILURE
        55,    # ERROR_DEV_NOT_EXIST
        121,   # ERROR_SEM_TIMEOUT
        433,   # ERROR_NO_SUCH_DEVICE
        995,   # ERROR_OPERATION_ABORTED
        1167,  # ERROR_DEVICE_NOT_CONNECTED
    }
)

_VID_PID_RE = re.compile(r"VID:PID=([0-9A-Fa-f]{4}):([0-9A-Fa-f]{4})", re.IGNORECASE)
_COM_NAME_RE = re.compile(r"\ACOM[1-9][0-9]*\Z")

SCRIPT_PATH = Path(__file__).resolve()


# ---------------------------------------------------------------------------
# Win32 DCB 结构（精确 28 字节，与 WinBase.h _DCB 一致）
# ---------------------------------------------------------------------------


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", ctypes.c_uint32),
        ("BaudRate", ctypes.c_uint32),
        ("fBitFields", ctypes.c_uint32),
        ("wReserved", ctypes.c_uint16),
        ("XonLim", ctypes.c_uint16),
        ("XoffLim", ctypes.c_uint16),
        ("ByteSize", ctypes.c_uint8),
        ("Parity", ctypes.c_uint8),
        ("StopBits", ctypes.c_uint8),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", ctypes.c_uint16),
    ]


# ---------------------------------------------------------------------------
# 结果模型与安全异常
# ---------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class CdcPortProbeResult:
    port: str
    ok: bool
    category: str
    exit_code: Optional[int] = None

    def to_safe_dict(self) -> Dict[str, Any]:
        data: Dict[str, Any] = {
            "port": self.port,
            "ok": self.ok,
            "category": self.category,
        }
        if self.exit_code is not None:
            data["code"] = self.exit_code
        return data


@dataclasses.dataclass(frozen=True)
class CdcHealthReport:
    ok: bool
    skipped: bool = False
    ports: Tuple[str, ...] = ()
    results: Tuple[CdcPortProbeResult, ...] = ()
    failed_port: Optional[str] = None
    error_category: Optional[str] = None
    error_code: Optional[int] = None

    def safe_error_detail(self) -> Dict[str, Any]:
        """仅返回已校验端口、分类与错误码，不含任何敏感或无关数据。"""
        detail: Dict[str, Any] = {}
        if self.failed_port and is_valid_com_name(self.failed_port):
            detail["port"] = self.failed_port
        if self.error_category:
            detail["category"] = self.error_category
        if self.error_code is not None:
            detail["code"] = self.error_code
        return detail

    def safe_summary(self) -> str:
        """面向状态/事件/终端的安全简述（仅含端口、分类及错误码）。"""
        if self.ok:
            return "CDC探测正常"
        parts: List[str] = []
        if self.failed_port and is_valid_com_name(self.failed_port):
            parts.append(self.failed_port)
        parts.append(self.error_category or "probe_failed")
        if self.error_code is not None:
            parts.append(f"code={self.error_code}")
        return f"CDC探测失败({', '.join(parts)})"


class CdcHealthError(RuntimeError):
    """CDC 健康探测未通过（携带安全错误分类报告）。"""

    def __init__(self, report: CdcHealthReport) -> None:
        self.report = report
        super().__init__(report.safe_summary())


# ---------------------------------------------------------------------------
# 端口枚举与身份核对
# ---------------------------------------------------------------------------


def _import_comports() -> Callable[[], Any]:
    from serial.tools.list_ports import comports  # type: ignore

    return comports


def is_valid_com_name(name: Any) -> bool:
    """严格校验精确 COM 数字名（如 COM14、COM15）。"""
    return isinstance(name, str) and bool(_COM_NAME_RE.fullmatch(name))


def _parse_vid_pid(port: Any) -> Tuple[Optional[int], Optional[int]]:
    vid = getattr(port, "vid", None)
    pid = getattr(port, "pid", None)
    if vid is None or pid is None:
        hwid = getattr(port, "hwid", None) or ""
        if isinstance(hwid, str) and hwid:
            m = _VID_PID_RE.search(hwid)
            if m:
                vid = int(m.group(1), 16)
                pid = int(m.group(2), 16)
    return vid, pid


def enumerate_cdc_ports(
    comports_fn: Optional[Callable[[], Any]] = None,
) -> Tuple[Optional[Tuple[str, ...]], Optional[Tuple[str, int]]]:
    """按 comports() 枚举 1209:ABD1 串口，校验精确 COM 数字名与数量 1 或 2。

    返回 (ports_tuple, None) 或 (None, (error_category, error_code))。
    """
    try:
        fn = comports_fn or _import_comports()
        raw_ports = list(fn())
    except Exception:
        return None, ("enum_failed", EXIT_ENUM_FAILED)

    matched: List[str] = []
    for port in raw_ports:
        vid, pid = _parse_vid_pid(port)
        if vid == AUX_VID and pid == AUX_PID:
            dev = getattr(port, "device", None)
            if not is_valid_com_name(dev):
                return None, ("invalid_port", EXIT_INVALID_PORT)
            matched.append(dev)

    if len(matched) not in (1, 2):
        return None, ("count_invalid", EXIT_COUNT_INVALID)

    if len(set(matched)) != len(matched):
        return None, ("identity_mismatch", EXIT_IDENTITY_MISMATCH)

    matched.sort(key=lambda p: int(p[3:]))
    return tuple(matched), None


# ---------------------------------------------------------------------------
# 子进程端：Win32 ctypes 只读独占探测（仅 CreateFileW / GetCommState / CloseHandle）
# ---------------------------------------------------------------------------


def _load_kernel32() -> Any:
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CreateFileW.argtypes = [
        ctypes.c_wchar_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_uint32,
        ctypes.c_void_p,
    ]
    k32.CreateFileW.restype = ctypes.c_void_p

    k32.GetCommState.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(DCB),
    ]
    k32.GetCommState.restype = ctypes.c_int32

    k32.CloseHandle.argtypes = [ctypes.c_void_p]
    k32.CloseHandle.restype = ctypes.c_int32
    return k32


def _is_invalid_handle(handle: Any) -> bool:
    return handle is None or handle == 0 or handle == -1 or handle == INVALID_HANDLE_VALUE


def _classify_open_winerror(winerr: int) -> int:
    if winerr in _ACCESS_DENIED_WINERRORS:
        return EXIT_ACCESS_DENIED
    if winerr in _DISCONNECTED_WINERRORS:
        return EXIT_DEVICE_DISCONNECTED
    return EXIT_OPEN_FAILED


def _classify_state_winerror(winerr: int) -> int:
    if winerr in _DISCONNECTED_WINERRORS:
        return EXIT_STATE_DISCONNECTED
    return EXIT_GET_COMM_STATE_FAILED


def _win32_probe_com_port(
    port_name: str,
    *,
    kernel32: Optional[Any] = None,
    get_last_error: Optional[Callable[[], int]] = None,
    set_last_error: Optional[Callable[[int], None]] = None,
) -> int:
    """对已核验的 COMxx 执行仅 CreateFileW(独占只读) -> GetCommState(DCB) -> CloseHandle。"""
    if not is_valid_com_name(port_name):
        return EXIT_INVALID_PORT

    k32 = kernel32 if kernel32 is not None else _load_kernel32()
    get_err = get_last_error if get_last_error is not None else ctypes.get_last_error
    set_err = set_last_error if set_last_error is not None else ctypes.set_last_error

    device_path = f"\\\\.\\{port_name}"
    set_err(0)
    handle = k32.CreateFileW(
        device_path,
        GENERIC_READ,
        0,  # 独占访问，禁止共享
        None,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        None,
    )
    if _is_invalid_handle(handle):
        return _classify_open_winerror(int(get_err()))

    state_ok = False
    state_err = 0
    close_ok = False
    try:
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        set_err(0)
        state_ok = bool(k32.GetCommState(handle, ctypes.byref(dcb)))
        if not state_ok:
            state_err = int(get_err())
    finally:
        set_err(0)
        close_ok = bool(k32.CloseHandle(handle))

    if not state_ok:
        return _classify_state_winerror(state_err)
    if not close_ok:
        return EXIT_CLOSE_FAILED
    return EXIT_OK


def run_single_port_probe(
    port_name: str,
    *,
    comports_fn: Optional[Callable[[], Any]] = None,
    kernel32: Optional[Any] = None,
    get_last_error: Optional[Callable[[], int]] = None,
    set_last_error: Optional[Callable[[int], None]] = None,
    platform: Optional[str] = None,
) -> int:
    """子进程入口核心：校验参数 -> 非 Windows 拒绝 -> 再次枚举核对身份 -> Win32 只读探测。"""
    if not is_valid_com_name(port_name):
        return EXIT_INVALID_PORT

    plat = sys.platform if platform is None else platform
    if plat != "win32":
        return EXIT_UNSUPPORTED_PLATFORM

    ports, err = enumerate_cdc_ports(comports_fn=comports_fn)
    if err is not None:
        return err[1]
    assert ports is not None
    if port_name not in ports:
        return EXIT_IDENTITY_MISMATCH

    return _win32_probe_com_port(
        port_name,
        kernel32=kernel32,
        get_last_error=get_last_error,
        set_last_error=set_last_error,
    )


# ---------------------------------------------------------------------------
# 父进程端：无窗口短时子进程编排（禁止 shell、禁止管道阻塞、禁止无限等待）
# ---------------------------------------------------------------------------


def probe_port_subprocess(
    port_name: str,
    *,
    timeout_sec: float = PROBE_TIMEOUT_SEC,
    terminate_wait_sec: float = TERMINATE_WAIT_SEC,
    popen_fn: Optional[Callable[..., Any]] = None,
    python_exe: Optional[str] = None,
    script_path: Optional[Path] = None,
) -> CdcPortProbeResult:
    """启动单个无窗口子进程探测指定已校验 COM 端口，限时 wait(timeout=5)。"""
    if not is_valid_com_name(port_name):
        return CdcPortProbeResult(
            port="",
            ok=False,
            category="invalid_port",
            exit_code=EXIT_INVALID_PORT,
        )

    exe = python_exe or sys.executable
    target_script = str((script_path or SCRIPT_PATH).resolve())
    cmd = [exe, "-B", "-X", "utf8", target_script, port_name]
    launcher = popen_fn or subprocess.Popen

    try:
        proc = launcher(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            shell=False,
            creationflags=CREATE_NO_WINDOW,
        )
    except OSError:
        return CdcPortProbeResult(
            port=port_name,
            ok=False,
            category="spawn_failed",
            exit_code=None,
        )

    try:
        rc = proc.wait(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        try:
            proc.terminate()
        except OSError:
            pass
        try:
            proc.wait(timeout=terminate_wait_sec)
        except (subprocess.TimeoutExpired, OSError):
            pass
        return CdcPortProbeResult(
            port=port_name,
            ok=False,
            category="timeout",
            exit_code=None,
        )

    if rc == EXIT_OK:
        return CdcPortProbeResult(
            port=port_name,
            ok=True,
            category="ok",
            exit_code=EXIT_OK,
        )

    category = _EXIT_CODE_CATEGORY.get(rc, "nonzero_exit")
    return CdcPortProbeResult(
        port=port_name,
        ok=False,
        category=category,
        exit_code=rc,
    )


def probe_cdc_ports(
    *,
    timeout_sec: float = PROBE_TIMEOUT_SEC,
    terminate_wait_sec: float = TERMINATE_WAIT_SEC,
    comports_fn: Optional[Callable[[], Any]] = None,
    popen_fn: Optional[Callable[..., Any]] = None,
    python_exe: Optional[str] = None,
    script_path: Optional[Path] = None,
    platform: Optional[str] = None,
) -> CdcHealthReport:
    """Windows 单/双 CDC 独立短时只读健康探测。

    非 Windows 直接返回 skipped=True, ok=True，不执行 Windows 探测。
    """
    plat = sys.platform if platform is None else platform
    if plat != "win32":
        return CdcHealthReport(ok=True, skipped=True)

    ports, err = enumerate_cdc_ports(comports_fn=comports_fn)
    if err is not None:
        return CdcHealthReport(
            ok=False,
            skipped=False,
            error_category=err[0],
            error_code=err[1],
        )

    assert ports is not None
    results: List[CdcPortProbeResult] = []
    for port_name in ports:
        res = probe_port_subprocess(
            port_name,
            timeout_sec=timeout_sec,
            terminate_wait_sec=terminate_wait_sec,
            popen_fn=popen_fn,
            python_exe=python_exe,
            script_path=script_path,
        )
        results.append(res)
        if not res.ok:
            return CdcHealthReport(
                ok=False,
                skipped=False,
                ports=ports,
                results=tuple(results),
                failed_port=res.port or None,
                error_category=res.category,
                error_code=res.exit_code,
            )

    return CdcHealthReport(
        ok=True,
        skipped=False,
        ports=ports,
        results=tuple(results),
    )


def main(argv: Optional[List[str]] = None) -> int:
    args = sys.argv[1:] if argv is None else list(argv)
    if len(args) != 1:
        return EXIT_INVALID_PORT
    return run_single_port_probe(args[0])


if __name__ == "__main__":
    raise SystemExit(main())
