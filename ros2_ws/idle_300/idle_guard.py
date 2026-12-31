#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Windows 后台空闲休眠守护服务入口 (ros2_ws/idle_300/idle_guard.py)。

职责：
- 每 3 秒检查三设备在位状态与当前用户机器人相关进程活跃度（不看鼠标键盘）。
- 连续空闲满 300 秒后，先只读检查 REF 失能与安全状态，确认安全后再打开 Boards 协同休眠。
- 不操作电机使能、运动、复位或夹爪。REF 低功耗切换会先关 RGB 灯环。
- 通过 Windows msvcrt 文件锁防止多守护或并发切换，通过文件信号实现进程间重置/取消/暂停/停止。
- 所有状态与事件写入 K230_Dummy_USB/build/idle_300/{status.json,events.jsonl}，不记录进程命令行或敏感信息。
"""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import datetime as _dt
import getpass
import json
import os
import re
import sys
import tempfile
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Dict, Iterator, List, Optional, Tuple

try:
    import msvcrt  # type: ignore
except ImportError:  # pragma: no cover - 仅非 Windows 环境降级
    msvcrt = None


# ---------------------------------------------------------------------------
# 路径与 sys.path 初始化
# ---------------------------------------------------------------------------

SCRIPT_DIR = Path(__file__).resolve().parent


def _resolve_project_root(script_file: Optional[Path] = None) -> Path:
    resolved = (script_file or Path(__file__)).resolve()
    parents = resolved.parents
    if len(parents) >= 3:
        return parents[2]
    return parents[-1]


PROJECT_ROOT = _resolve_project_root()


def ensure_sys_path(project_root: Optional[Path] = None) -> None:
    root = project_root or PROJECT_ROOT
    candidates = [
        SCRIPT_DIR,
        root / "K230_Dummy_USB",
        root / "ros2_ws" / "src" / "dummy_driver",
    ]
    for p in candidates:
        s = str(p)
        if s not in sys.path:
            sys.path.insert(0, s)


ensure_sys_path()

import cdc_health


@dataclasses.dataclass(frozen=True)
class GuardPaths:
    state_dir: Path
    status_file: Path
    events_file: Path
    daemon_lock: Path
    switch_lock: Path
    paused_flag: Path
    stop_signal: Path
    reset_signal: Path
    cancel_signal: Path

    @classmethod
    def from_root(cls, project_root: Optional[Path] = None) -> "GuardPaths":
        root = project_root or PROJECT_ROOT
        state_dir = root / "K230_Dummy_USB" / "build" / "idle_300"
        return cls.from_state_dir(state_dir)

    @classmethod
    def from_state_dir(cls, state_dir: Path) -> "GuardPaths":
        return cls(
            state_dir=state_dir,
            status_file=state_dir / "status.json",
            events_file=state_dir / "events.jsonl",
            daemon_lock=state_dir / "daemon.lock",
            switch_lock=state_dir / "switch.lock",
            paused_flag=state_dir / "paused.flag",
            stop_signal=state_dir / "stop.signal",
            reset_signal=state_dir / "reset.signal",
            cancel_signal=state_dir / "cancel.signal",
        )


DEFAULT_PATHS = GuardPaths.from_root()


# ---------------------------------------------------------------------------
# 常量定义
# ---------------------------------------------------------------------------

POLL_INTERVAL_SEC = 3.0
IDLE_THRESHOLD_SEC = 300.0
GAP_RESET_SEC = 12.0
ERROR_BACKOFF_BASE_SEC = 60.0
ERROR_BACKOFF_MAX_SEC = 300.0

# 3 设备硬件识别标准
REF_VID = 0x1209
REF_PID = 0x0D32
REF_SERIAL = "315934803433"

CH342_VID = 0x1A86
CH342_PID = 0x55D2
CH342_SERIALS = ("5C38089142", "5C78108979")

AUX_VID = 0x1209
AUX_PID = 0xABD1

# 明确排除的无关进程 / 虚拟机进程名（小写）
IGNORED_PROCESS_NAMES = frozenset(
    {
        "system",
        "system idle process",
        "registry",
        "svchost.exe",
        "explorer.exe",
        "dwm.exe",
        "csrss.exe",
        "wininit.exe",
        "winlogon.exe",
        "services.exe",
        "lsass.exe",
        "smss.exe",
        "conhost.exe",
        "cmd.exe",
        "powershell.exe",
        "pwsh.exe",
        "wt.exe",
        "windowsterminal.exe",
        "code.exe",
        "cursor.exe",
        "chrome.exe",
        "msedge.exe",
        "firefox.exe",
        "wechat.exe",
        "qq.exe",
        "dingtalk.exe",
        "feishu.exe",
        # 虚拟机相关
        "vmware.exe",
        "vmware-vmx.exe",
        "vmplayer.exe",
        "vmware-authd.exe",
        "vmware-usbarbitrator64.exe",
        "virtualbox.exe",
        "virtualboxvm.exe",
        "vboxheadless.exe",
        "vboxsvc.exe",
        "qemu-system-x86_64.exe",
        "qemu-system-aarch64.exe",
        "vmmem",
        "vmmemwsl",
        "wsl.exe",
        "wslhost.exe",
        "wslservice.exe",
        "docker.exe",
        "dockerd.exe",
        "com.docker.backend.exe",
        "vmcompute.exe",
        "vmwp.exe",
    }
)

# 已知机器人 / K230 / 烧录 / ROS 真机相关可执行文件前缀或名称（小写）
ROBOT_EXE_PATTERNS = (
    "kburn",
    "kflash",
    "canmv",
    "kendryte",
    "k230",
    "dummy_arm",
    "dummy_ctrl",
    "dummy_workbench",
    "dummy_studio",
    "ref_studio",
    "odrivetool",
    "ros2",
    "rviz",
    "rqt",
    "st-link_cli",
    "stm32cubeprogrammer",
)

# Python 解释器可执行文件名（小写）
PYTHON_EXE_NAMES = frozenset(
    {
        "python.exe",
        "pythonw.exe",
        "python3.exe",
        "python",
        "python3",
        "py.exe",
        "pyw.exe",
    }
)

# Python 命令行中识别机器人/K230/烧录/ROS真机/图传的关键词（小写）
# 注意：绝不将匹配到的命令行写入日志或状态文件，只返回抽象类别。
ROBOT_CMDLINE_KEYWORDS: Tuple[Tuple[str, Tuple[str, ...]], ...] = (
    (
        "机械臂/Dummy控制",
        (
            "dummy_driver",
            "dummy_robot",
            "dummy_arm",
            "dummy_ctrl",
            "dummy_cli",
            "dummy_gui",
            "dummy_workbench",
            "ref_native",
            "fibre",
            "moveit",
            "arm_control",
            "watch_ref.py",
            "ref_observe.py",
            "j1_trial.py",
        ),
    ),
    (
        "K230控制工作台",
        (
            "k230",
            "direct_boards",
            "tools.imitation",
            "tools/imitation",
            "tools\\imitation",
            "canmv",
            "kendryte",
            "board_ctrl",
            "k230_workbench",
            "workbench",
        ),
    ),
    (
        "固件烧录",
        (
            "kburn",
            "kflash",
            "flash_k230",
            "burn_k230",
            "dfu-util",
            "stm32_programmer",
        ),
    ),
    (
        "ROS真机运行",
        (
            "ros2",
            "rclpy",
            "dummy_bringup",
            "dummy_hardware",
            "robot_state_publisher",
            "controller_manager",
            "ros2_ws",
        ),
    ),
    (
        "图传/视觉流",
        (
            "k230_stream",
            "camera_stream",
            "video_stream",
            "rtsp_viewer",
            "mjpeg_stream",
            "image_transport",
            "imitation_record",
            "teleop",
            "live_bridge.py",
            "live_feed.py",
        ),
    ),
)

_VID_PID_RE = re.compile(r"VID:PID=([0-9A-Fa-f]{4}):([0-9A-Fa-f]{4})")
_SER_RE = re.compile(r"SER=([^\s&]+)")


# ---------------------------------------------------------------------------
# 时间与持久化工具
# ---------------------------------------------------------------------------


def now_str() -> str:
    return _dt.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def _ensure_state_dir(paths: GuardPaths) -> None:
    paths.state_dir.mkdir(parents=True, exist_ok=True)


def atomic_write_json(path: Path, data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(data, ensure_ascii=False, indent=2) + "\n"
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=str(path.parent),
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            f.write(payload)
            f.flush()
            os.fsync(f.fileno())
        for attempt in range(5):
            try:
                os.replace(tmp_name, path)
                break
            except PermissionError:
                if attempt == 4:
                    raise
                time.sleep(0.05)
    except Exception:
        with contextlib.suppress(OSError):
            os.unlink(tmp_name)
        raise


def read_json_safe(path: Path) -> Optional[Dict[str, Any]]:
    if not path.exists():
        return None
    try:
        text = path.read_text(encoding="utf-8")
        obj = json.loads(text)
        return obj if isinstance(obj, dict) else None
    except Exception:
        return None


def append_event(
    paths: GuardPaths,
    event: str,
    message: str,
    level: str = "info",
    extra: Optional[Dict[str, Any]] = None,
) -> None:
    """追加写入 events.jsonl（UTF-8 JSON Lines，不含任何命令行或敏感信息）。"""
    _ensure_state_dir(paths)
    record: Dict[str, Any] = {
        "time": now_str(),
        "level": level,
        "event": event,
        "message": message,
    }
    if extra:
        record["detail"] = extra
    line = json.dumps(record, ensure_ascii=False) + "\n"
    with paths.events_file.open("a", encoding="utf-8", newline="\n") as f:
        f.write(line)
        f.flush()


# ---------------------------------------------------------------------------
# Windows msvcrt 文件锁
# ---------------------------------------------------------------------------


class LockBusyError(RuntimeError):
    """文件锁已被其他进程占用。"""


@contextlib.contextmanager
def file_lock(lock_path: Path, blocking: bool = False, timeout_sec: float = 0.0) -> Iterator[None]:
    """使用 Windows msvcrt.locking 实现跨进程文件锁。"""
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    f = lock_path.open("a+b")
    locked = False
    deadline = time.monotonic() + max(0.0, timeout_sec)
    try:
        f.seek(0, 2)
        if f.tell() == 0:
            # 确保文件至少有 1 字节可供锁定
            f.write(b"\x00")
            f.flush()
        while True:
            f.seek(0)
            try:
                if msvcrt is not None:
                    msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
                locked = True
                break
            except OSError as exc:
                if not blocking or time.monotonic() >= deadline:
                    raise LockBusyError(f"无法获取文件锁: {lock_path.name}") from exc
                time.sleep(0.1)
        yield
    finally:
        if locked and msvcrt is not None:
            with contextlib.suppress(OSError):
                f.seek(0)
                msvcrt.locking(f.fileno(), msvcrt.LK_UNLCK, 1)
        with contextlib.suppress(OSError):
            f.close()


# ---------------------------------------------------------------------------
# 进程间文件信号
# ---------------------------------------------------------------------------


def write_signal(signal_path: Path, reason: str = "") -> str:
    signal_path.parent.mkdir(parents=True, exist_ok=True)
    token = f"{time.time_ns()}-{uuid.uuid4().hex[:8]}"
    payload = {
        "token": token,
        "time": now_str(),
        "reason": reason,
    }
    atomic_write_json(signal_path, payload)
    return token


def read_signal_token(signal_path: Path) -> Optional[str]:
    data = read_json_safe(signal_path)
    if not data:
        return None
    token = data.get("token")
    return str(token) if token is not None else None


def clear_file(path: Path) -> None:
    with contextlib.suppress(OSError):
        if path.exists():
            path.unlink()


# ---------------------------------------------------------------------------
# 延迟导入外部硬件与策略模块（便于 status/pause/resume/stop 离线运行与单测）
# ---------------------------------------------------------------------------


def _import_idle_policy():
    ensure_sys_path()
    from idle_policy import IdleTimer, switch  # type: ignore

    return IdleTimer, switch


def _import_usb_device():
    ensure_sys_path()
    from dummy_driver.ref_native import usb_device  # type: ignore

    return usb_device


def _import_boards():
    ensure_sys_path()
    from tools.imitation.direct_boards import Boards  # type: ignore

    return Boards


def _import_psutil():
    import psutil  # type: ignore

    return psutil


def _import_comports():
    from serial.tools.list_ports import comports  # type: ignore

    return comports


# ---------------------------------------------------------------------------
# 硬件安全检查与序列化辅助
# ---------------------------------------------------------------------------


def _extract_field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def is_ref_safe_for_sleep(frame: Any) -> Tuple[bool, str]:
    """检查 REF snapshot 帧是否已失能且安全。

    规则：frame.flags & 511 或 state 或 fault 非 0 即已使能或不安全。
    """
    if frame is None:
        return False, "无法读取REF状态帧"
    flags = _extract_field(frame, "flags", None)
    state = _extract_field(frame, "state", None)
    fault = _extract_field(frame, "fault", None)
    if flags is None or state is None or fault is None:
        return False, "REF状态帧缺少flags/state/fault字段"
    try:
        flags_int = int(flags)
        state_int = int(state)
        fault_int = int(fault)
    except (TypeError, ValueError):
        return False, "REF状态帧字段类型异常"

    reasons: List[str] = []
    if (flags_int & 511) != 0:
        reasons.append(f"电机已使能或标志非零(flags&511={flags_int & 511})")
    if state_int != 0:
        reasons.append(f"状态非零(state={state_int})")
    if fault_int != 0:
        reasons.append(f"存在故障(fault={fault_int})")
    if reasons:
        return False, "，".join(reasons)
    return True, "REF已失能且安全"


def to_jsonable(obj: Any) -> Any:
    """尽量原样将硬件返回对象转为可 JSON 序列化的数据结构。"""
    if obj is None or isinstance(obj, (bool, int, float, str)):
        return obj
    if isinstance(obj, bytes):
        return obj.hex()
    if isinstance(obj, dict):
        return {str(k): to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple, set)):
        return [to_jsonable(v) for v in obj]
    if dataclasses.is_dataclass(obj):
        return to_jsonable(dataclasses.asdict(obj))
    if hasattr(obj, "_asdict") and callable(obj._asdict):
        return to_jsonable(obj._asdict())
    if hasattr(obj, "__dict__"):
        return {
            str(k): to_jsonable(v)
            for k, v in vars(obj).items()
            if not str(k).startswith("_")
        }
    return repr(obj)


# ---------------------------------------------------------------------------
# 三设备在位检测（仅枚举串口，不打开串口或 USB）
# ---------------------------------------------------------------------------


def _parse_port_identity(port: Any) -> Tuple[Optional[int], Optional[int], str]:
    vid = getattr(port, "vid", None)
    pid = getattr(port, "pid", None)
    serial_num = getattr(port, "serial_number", None) or ""
    hwid = getattr(port, "hwid", None) or ""

    if (vid is None or pid is None) and hwid:
        m = _VID_PID_RE.search(hwid)
        if m:
            vid = int(m.group(1), 16)
            pid = int(m.group(2), 16)
    if not serial_num and hwid:
        m_ser = _SER_RE.search(hwid)
        if m_ser:
            serial_num = m_ser.group(1)

    return vid, pid, str(serial_num).strip().upper()


def check_devices_present(comports_fn: Optional[Callable[[], Any]] = None) -> Dict[str, Any]:
    """用 serial.tools.list_ports.comports() 识别三设备在位。

    匹配标准：
    - REF: 1209:0D32, serial 315934803433
    - 两块 CH342: 1A86:55D2, 序号 5C38089142 和 5C78108979
    - 1209:ABD1 数量必须为 1（单 USB CDC 旧模式）或 2（双 USB CDC 纯相机模式）
    """
    fn = comports_fn or _import_comports()
    try:
        ports = list(fn())
    except Exception as exc:
        return {
            "all_present": False,
            "ref": False,
            "ch342_top_or_wrist_1": False,
            "ch342_top_or_wrist_2": False,
            "aux_abd1_count": 0,
            "aux_abd1_unique": False,
            "aux_abd1_valid": False,
            "usb_cdc_count": 0,
            "usb_mode": "invalid",
            "error": f"枚举串口失败: {type(exc).__name__}",
        }

    ref_found = False
    ch342_found = {s: False for s in CH342_SERIALS}
    abd1_count = 0

    for port in ports:
        vid, pid, ser = _parse_port_identity(port)
        if vid == REF_VID and pid == REF_PID and (ser == REF_SERIAL or ser.startswith(REF_SERIAL)):
            ref_found = True
        elif vid == CH342_VID and pid == CH342_PID:
            for target_ser in CH342_SERIALS:
                if ser == target_ser or ser.startswith(target_ser):
                    ch342_found[target_ser] = True
        elif vid == AUX_VID and pid == AUX_PID:
            abd1_count += 1

    ch1 = ch342_found[CH342_SERIALS[0]]
    ch2 = ch342_found[CH342_SERIALS[1]]
    abd1_unique = abd1_count == 1
    abd1_valid = abd1_count in (1, 2)
    usb_mode = "single_cdc" if abd1_count == 1 else ("dual_cdc" if abd1_count == 2 else "invalid")
    all_present = ref_found and ch1 and ch2 and abd1_valid

    return {
        "all_present": all_present,
        "ref": ref_found,
        "ch342_5C38089142": ch1,
        "ch342_5C78108979": ch2,
        "aux_abd1_count": abd1_count,
        "aux_abd1_unique": abd1_unique,
        "aux_abd1_valid": abd1_valid,
        "usb_cdc_count": abd1_count,
        "usb_mode": usb_mode,
    }


# ---------------------------------------------------------------------------
# 机器人进程活跃检测（不记录命令行/敏感信息）
# ---------------------------------------------------------------------------


def _normalize_username(username: Optional[str]) -> str:
    if not username:
        return ""
    # 兼容 Windows DOMAIN\user 格式
    return username.split("\\")[-1].strip().lower()


def _is_self_or_guard_cmdline(cmdline: List[str]) -> bool:
    # On a stalled USB driver a terminated health probe can linger in the process list.
    # Only ignore the exact local probe, never a similarly named third-party script.
    if (len(cmdline) == 6 and cmdline[1:4] == ["-B", "-X", "utf8"]
            and os.path.normcase(cmdline[4]) == os.path.normcase(str(cdc_health.SCRIPT_PATH))
            and cdc_health.is_valid_com_name(cmdline[5])):
        return True
    joined = " ".join(cmdline).lower()
    return "idle_guard.py" in joined or "idle_guard" in joined


def detect_robot_activity(
    psutil_mod: Optional[Any] = None,
    current_pid: Optional[int] = None,
    current_user: Optional[str] = None,
) -> Tuple[bool, str]:
    """检测当前用户是否有机器人相关进程活动。

    返回 (is_busy, safe_reason)。
    safe_reason 仅包含抽象类别中文说明，绝不包含命令行或敏感信息。
    若 psutil 枚举发生异常，返回 (True, "进程检测异常，按忙碌处理并重置计时")。
    """
    try:
        ps = psutil_mod or _import_psutil()
        my_pid = os.getpid() if current_pid is None else current_pid
        if current_user is None:
            try:
                my_user = _normalize_username(ps.Process(my_pid).username())
            except Exception:
                my_user = _normalize_username(getpass.getuser())
        else:
            my_user = _normalize_username(current_user)

        for proc in ps.process_iter(["pid", "name"]):
            try:
                info = proc.info
                pid = info.get("pid")
                if pid == my_pid:
                    continue

                name = (info.get("name") or "").strip().lower()
                if not name or name in IGNORED_PROCESS_NAMES:
                    continue

                is_robot_exe = any(pat in name for pat in ROBOT_EXE_PATTERNS)
                is_python = name in PYTHON_EXE_NAMES
                if not is_robot_exe and not is_python:
                    continue

                if "username" in info:
                    raw_user = info.get("username")
                elif hasattr(proc, "username"):
                    raw_user = proc.username()
                else:
                    raw_user = None
                proc_user = _normalize_username(raw_user)
                if my_user and proc_user and proc_user != my_user:
                    continue

                if "cmdline" in info:
                    cmdline_raw = info.get("cmdline") or []
                elif hasattr(proc, "cmdline"):
                    cmdline_raw = proc.cmdline() or []
                else:
                    cmdline_raw = []
                cmdline = [str(x) for x in cmdline_raw if x is not None]

                # 排除本脚本的其他调用（如 status/wake/pause/resume/stop/check）
                if cmdline and _is_self_or_guard_cmdline(cmdline):
                    continue

                # 1) 已知机器人/K230/烧录/ROS 可执行文件
                if is_robot_exe:
                    return True, "检测到机器人/K230相关程序运行"

                # 2) Python 进程：按命令行关键词分类识别
                if is_python and cmdline:
                    joined = " ".join(cmdline).lower()
                    for category, keywords in ROBOT_CMDLINE_KEYWORDS:
                        if any(kw in joined for kw in keywords):
                            return True, f"检测到{category}进程活动"
            except (ps.NoSuchProcess, ps.AccessDenied, ps.ZombieProcess):
                continue
    except Exception:
        return True, "进程检测异常，按忙碌处理并重置计时"

    return False, "无机器人相关进程活动"


# ---------------------------------------------------------------------------
# 核心状态写入与守护循环
# ---------------------------------------------------------------------------


def _write_status(
    paths: GuardPaths,
    *,
    state: str,
    summary: str,
    paused: bool = False,
    auto_slept: bool = False,
    devices: Optional[Dict[str, Any]] = None,
    idle_seconds: float = 0.0,
    last_switch_result: Optional[Dict[str, Any]] = None,
    last_error: Optional[str] = None,
    next_retry_time: Optional[str] = None,
    pid: Optional[int] = None,
) -> Dict[str, Any]:
    data: Dict[str, Any] = {
        "updated_at": now_str(),
        "state": state,
        "summary": summary,
        "paused": paused,
        "auto_slept": auto_slept,
        "idle_seconds": round(max(0.0, idle_seconds), 1),
        "idle_threshold_seconds": IDLE_THRESHOLD_SEC,
        "devices": devices or {},
    }
    if pid is not None:
        data["pid"] = pid
    if last_switch_result is not None:
        data["last_switch_result"] = to_jsonable(last_switch_result)
    if last_error:
        data["last_error"] = last_error
    if next_retry_time:
        data["next_retry_time"] = next_retry_time
    atomic_write_json(paths.status_file, data)
    return data


def _default_cdc_probe() -> cdc_health.CdcHealthReport:
    return cdc_health.probe_cdc_ports()


def _skip_cdc_probe() -> cdc_health.CdcHealthReport:
    return cdc_health.CdcHealthReport(ok=True, skipped=True)


def _resolve_cdc_probe_fn(
    cdc_probe_fn: Optional[Callable[[], Any]],
    *,
    has_mock_deps: bool,
) -> Optional[Callable[[], Any]]:
    """仅在实际硬件路径（或显式注入 cdc_probe_fn）时执行 CDC 短时只读探测。"""
    if cdc_probe_fn is not None:
        return cdc_probe_fn
    if has_mock_deps:
        return None
    return _default_cdc_probe


def _run_cdc_probe(probe_fn: Callable[[], Any]) -> cdc_health.CdcHealthReport:
    res = probe_fn()
    if isinstance(res, cdc_health.CdcHealthReport):
        if not res.ok:
            raise cdc_health.CdcHealthError(res)
        return res
    if isinstance(res, dict):
        if res.get("ok", False):
            return cdc_health.CdcHealthReport(ok=True)
        raw_port = res.get("port")
        safe_port = raw_port if cdc_health.is_valid_com_name(raw_port) else None
        raw_code = res.get("code")
        code_int = raw_code if isinstance(raw_code, int) and not isinstance(raw_code, bool) else None
        cat = str(res.get("category") or "probe_failed")
        raise cdc_health.CdcHealthError(
            cdc_health.CdcHealthReport(
                ok=False,
                failed_port=safe_port,
                error_category=cat,
                error_code=code_int,
            )
        )
    raise cdc_health.CdcHealthError(
        cdc_health.CdcHealthReport(ok=False, error_category="invalid_probe_result")
    )


def _perform_auto_sleep(
    paths: GuardPaths,
    is_cancelled: Callable[[], bool],
    usb_device_ctx: Optional[Any] = None,
    boards_ctx: Optional[Any] = None,
    switch_fn: Optional[Callable[..., Dict[str, Any]]] = None,
    cdc_probe_fn: Optional[Callable[[], Any]] = None,
) -> Tuple[str, str, Optional[Dict[str, Any]]]:
    """执行自动休眠：锁内先做 CDC 短时只读探测，再判 REF 安全，再开 Boards，拒绝时绝不动相机。

    返回 (outcome, message, result_dict)
    outcome 取值: "slept" | "rejected" | "cancelled" | "busy_lock"
    """
    probe_fn = _resolve_cdc_probe_fn(
        cdc_probe_fn=cdc_probe_fn,
        has_mock_deps=(
            usb_device_ctx is not None
            or boards_ctx is not None
            or switch_fn is not None
        ),
    )

    try:
        lock_cm = file_lock(paths.switch_lock, blocking=False)
    except Exception:
        return "busy_lock", "切换锁不可用", None

    try:
        with lock_cm:
            if is_cancelled():
                return "cancelled", "自动休眠前收到取消/重置信号，已中止", None

            if probe_fn is not None:
                _run_cdc_probe(probe_fn)
                if is_cancelled():
                    return "cancelled", "CDC探测后收到取消/重置信号，已中止", None

            usb_dev = usb_device_ctx or _import_usb_device()
            boards_cls = boards_ctx or _import_boards()
            sw_fn = switch_fn
            if sw_fn is None:
                _, sw_fn = _import_idle_policy()

            with usb_dev(standby=True) as ref:
                _ = ref.power()
                frame = ref.snapshot()
                safe, safe_msg = is_ref_safe_for_sleep(frame)
                if not safe:
                    # 拒绝时绝不允许打开 Boards / 动相机
                    return "rejected", f"拒绝自动休眠：{safe_msg}，重新等待300秒", None

                if is_cancelled():
                    return "cancelled", "打开相机前收到取消信号，已中止", None

                with boards_cls() as boards:
                    result = sw_fn(ref, boards, True, cancelled=is_cancelled)
                    return "slept", "三设备已自动进入低功耗休眠", result
    except LockBusyError:
        return "busy_lock", "检测到其他切换操作正在进行，本次跳过并重置计时", None


def run_daemon(
    paths: GuardPaths = DEFAULT_PATHS,
    *,
    poll_interval: float = POLL_INTERVAL_SEC,
    max_ticks: Optional[int] = None,
    sleep_fn: Callable[[float], None] = time.sleep,
    monotonic_fn: Callable[[], float] = time.monotonic,
    comports_fn: Optional[Callable[[], Any]] = None,
    psutil_mod: Optional[Any] = None,
    idle_timer_cls: Optional[Any] = None,
    switch_fn: Optional[Callable[..., Dict[str, Any]]] = None,
    usb_device_ctx: Optional[Any] = None,
    boards_ctx: Optional[Any] = None,
    cdc_probe_fn: Optional[Callable[[], Any]] = None,
) -> int:
    """前台常驻守护主循环（供 pythonw 运行）。"""
    daemon_has_mocks = any(
        dep is not None
        for dep in (
            comports_fn,
            psutil_mod,
            idle_timer_cls,
            switch_fn,
            usb_device_ctx,
            boards_ctx,
        )
    )
    _ensure_state_dir(paths)
    try:
        daemon_lock_cm = file_lock(paths.daemon_lock, blocking=False)
        daemon_lock_cm.__enter__()
    except LockBusyError:
        print(f"[{now_str()}] 启动失败：已有另一个空闲休眠守护进程正在运行。")
        return 1

    try:
        if idle_timer_cls is None or switch_fn is None:
            pol_timer_cls, pol_switch_fn = _import_idle_policy()
            idle_timer_cls = idle_timer_cls or pol_timer_cls
            switch_fn = switch_fn or pol_switch_fn

        timer = idle_timer_cls()
        start_mono = monotonic_fn()
        timer.reset(start_mono)
        idle_since = start_mono
        last_tick_mono = start_mono

        auto_slept = False
        last_switch_result: Optional[Dict[str, Any]] = None
        last_error: Optional[str] = None
        error_count = 0
        backoff_until_mono = 0.0
        next_retry_str: Optional[str] = None

        seen_reset_token = read_signal_token(paths.reset_signal)
        seen_cancel_token = read_signal_token(paths.cancel_signal)
        # 清理历史遗留的 stop 信号（仅启动前若存在则提示退出? 不，避免误杀，启动时清除旧 stop）
        clear_file(paths.stop_signal)

        append_event(paths, "daemon_start", "空闲休眠守护进程已启动", extra={"pid": os.getpid()})
        _write_status(
            paths,
            state="运行中",
            summary="守护进程已启动，等待检查",
            paused=paths.paused_flag.exists(),
            auto_slept=False,
            idle_seconds=0.0,
            pid=os.getpid(),
        )

        ticks = 0
        while True:
            if max_ticks is not None and ticks >= max_ticks:
                break
            ticks += 1

            now_mono = monotonic_fn()
            gap = now_mono - last_tick_mono
            last_tick_mono = now_mono

            # 1) 检查停止信号
            if paths.stop_signal.exists():
                clear_file(paths.stop_signal)
                append_event(paths, "daemon_stop", "收到停止信号，守护进程正常退出")
                _write_status(
                    paths,
                    state="已停止",
                    summary="收到停止信号，守护进程已退出",
                    paused=paths.paused_flag.exists(),
                    auto_slept=auto_slept,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    pid=os.getpid(),
                )
                return 0

            # 2) 检查外部重置 / 取消信号
            cur_reset = read_signal_token(paths.reset_signal)
            cur_cancel = read_signal_token(paths.cancel_signal)
            signal_triggered = False
            if cur_reset != seen_reset_token:
                seen_reset_token = cur_reset
                signal_triggered = True
            if cur_cancel != seen_cancel_token:
                seen_cancel_token = cur_cancel
                signal_triggered = True

            if signal_triggered:
                timer.reset(now_mono)
                idle_since = now_mono
                auto_slept = False
                append_event(paths, "timer_reset", "收到外部控制信号，已重置空闲计时")

            # 3) 检查系统睡眠恢复（间隔 > 12s）
            if gap > GAP_RESET_SEC:
                timer.reset(now_mono)
                idle_since = now_mono
                auto_slept = False
                append_event(
                    paths,
                    "sleep_resume_reset",
                    f"检测到系统休眠恢复或时间跳变({gap:.1f}s)，已重置空闲计时",
                )

            # 4) 检查持久暂停状态
            if paths.paused_flag.exists():
                timer.reset(now_mono)
                idle_since = now_mono
                auto_slept = False
                _write_status(
                    paths,
                    state="已暂停",
                    summary="守护已暂停，等待用户手动恢复(resume)",
                    paused=True,
                    auto_slept=False,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 5) 检查三设备在位（仅枚举串口，不打开串口或 USB）
            devices = check_devices_present(comports_fn=comports_fn)
            if not devices.get("all_present", False):
                timer.reset(now_mono)
                idle_since = now_mono
                if auto_slept:
                    auto_slept = False
                    append_event(paths, "device_disconnected", "检测到设备断开，清除已休眠标记并重置计时")
                _write_status(
                    paths,
                    state="等待设备",
                    summary="三设备未全部在位，已重置空闲计时",
                    paused=False,
                    auto_slept=False,
                    devices=devices,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 6) 检查机器人进程活跃度
            is_busy, busy_reason = detect_robot_activity(psutil_mod=psutil_mod)
            if is_busy:
                timer.tick(now_mono, True)
                idle_since = now_mono
                if auto_slept:
                    auto_slept = False
                    append_event(paths, "activity_resumed", f"{busy_reason}，清除已休眠标记并重置计时")
                _write_status(
                    paths,
                    state="忙碌",
                    summary=busy_reason,
                    paused=False,
                    auto_slept=False,
                    devices=devices,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 7) 已自动休眠且持续空闲：不再重复写设备
            if auto_slept:
                _write_status(
                    paths,
                    state="已自动休眠",
                    summary="三设备已处于自动休眠状态，等待活动或手动唤醒",
                    paused=False,
                    auto_slept=True,
                    devices=devices,
                    idle_seconds=IDLE_THRESHOLD_SEC,
                    last_switch_result=last_switch_result,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 8) 异常退避冷却期：禁止快速重试
            if now_mono < backoff_until_mono:
                timer.reset(now_mono)
                idle_since = now_mono
                remain = max(0.0, backoff_until_mono - now_mono)
                _write_status(
                    paths,
                    state="异常冷却中",
                    summary=f"上次切换异常，冷却中（剩余约{int(remain)}秒），禁止快速重试",
                    paused=False,
                    auto_slept=False,
                    devices=devices,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    next_retry_time=next_retry_str,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 9) 推进空闲计时
            triggered = timer.tick(now_mono, False)
            idle_elapsed = max(0.0, now_mono - idle_since)
            usb_count = devices.get("usb_cdc_count", devices.get("aux_abd1_count", 0))

            if not triggered:
                _write_status(
                    paths,
                    state="空闲计时中",
                    summary=f"三设备在位且空闲(USB_CDC={usb_count})，已连续空闲 {int(idle_elapsed)}/{int(IDLE_THRESHOLD_SEC)} 秒",
                    paused=False,
                    auto_slept=False,
                    devices=devices,
                    idle_seconds=idle_elapsed,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    pid=os.getpid(),
                )
                if max_ticks is None or ticks < max_ticks:
                    sleep_fn(poll_interval)
                continue

            # 10) 满 300 秒：检查硬件并尝试自动休眠
            append_event(
                paths,
                "idle_threshold",
                f"连续空闲已达 {int(idle_elapsed)} 秒，触发自动休眠检查(USB_CDC={usb_count})",
                extra={
                    "idle_seconds": round(idle_elapsed, 1),
                    "usb_cdc_count": usb_count,
                    "usb_mode": devices.get("usb_mode", "unknown"),
                },
            )

            def _is_cancelled() -> bool:
                if paths.stop_signal.exists() or paths.paused_flag.exists():
                    return True
                if read_signal_token(paths.cancel_signal) != seen_cancel_token:
                    return True
                if read_signal_token(paths.reset_signal) != seen_reset_token:
                    return True
                return detect_robot_activity(psutil_mod=psutil_mod)[0]

            effective_probe_fn = (
                cdc_probe_fn
                if cdc_probe_fn is not None
                else (_skip_cdc_probe if daemon_has_mocks else _default_cdc_probe)
            )

            try:
                outcome, msg, result = _perform_auto_sleep(
                    paths,
                    is_cancelled=_is_cancelled,
                    usb_device_ctx=usb_device_ctx,
                    boards_ctx=boards_ctx,
                    switch_fn=switch_fn,
                    cdc_probe_fn=effective_probe_fn,
                )
                last_tick_mono = monotonic_fn()
                if outcome == "slept":
                    auto_slept = True
                    last_switch_result = result
                    last_error = None
                    error_count = 0
                    backoff_until_mono = 0.0
                    next_retry_str = None
                    append_event(paths, "auto_sleep_ok", msg, extra={"result": to_jsonable(result)})
                    _write_status(
                        paths,
                        state="已自动休眠",
                        summary=msg,
                        paused=False,
                        auto_slept=True,
                        devices=devices,
                        idle_seconds=IDLE_THRESHOLD_SEC,
                        last_switch_result=result,
                        pid=os.getpid(),
                    )
                elif outcome == "rejected":
                    timer.reset(monotonic_fn())
                    idle_since = monotonic_fn()
                    append_event(paths, "auto_sleep_rejected", msg, level="warning")
                    _write_status(
                        paths,
                        state="拒绝休眠",
                        summary=msg,
                        paused=False,
                        auto_slept=False,
                        devices=devices,
                        idle_seconds=0.0,
                        last_switch_result=last_switch_result,
                        pid=os.getpid(),
                    )
                else:
                    # cancelled 或 busy_lock
                    timer.reset(monotonic_fn())
                    idle_since = monotonic_fn()
                    append_event(paths, "auto_sleep_aborted", msg, level="warning")
                    _write_status(
                        paths,
                        state="空闲计时中",
                        summary=msg,
                        paused=False,
                        auto_slept=False,
                        devices=devices,
                        idle_seconds=0.0,
                        last_switch_result=last_switch_result,
                        pid=os.getpid(),
                    )
            except Exception as exc:
                error_count += 1
                backoff = min(ERROR_BACKOFF_BASE_SEC * (2 ** (error_count - 1)), ERROR_BACKOFF_MAX_SEC)
                now_err = monotonic_fn()
                backoff_until_mono = now_err + backoff
                retry_dt = _dt.datetime.now() + _dt.timedelta(seconds=backoff)
                next_retry_str = retry_dt.strftime("%Y-%m-%d %H:%M:%S")
                if isinstance(exc, cdc_health.CdcHealthError):
                    last_error = exc.report.safe_summary()
                    err_extra: Optional[Dict[str, Any]] = {"cdc_error": exc.report.safe_error_detail()}
                else:
                    last_error = f"自动休眠切换异常({type(exc).__name__})"
                    err_extra = None
                timer.reset(now_err)
                idle_since = now_err
                last_tick_mono = now_err
                append_event(
                    paths,
                    "auto_sleep_error",
                    f"{last_error}，已进入冷却至 {next_retry_str}，禁止快速重试",
                    level="error",
                    extra=err_extra,
                )
                _write_status(
                    paths,
                    state="切换异常",
                    summary=f"{last_error}，冷却至 {next_retry_str} 后重新计时",
                    paused=False,
                    auto_slept=False,
                    devices=devices,
                    idle_seconds=0.0,
                    last_switch_result=last_switch_result,
                    last_error=last_error,
                    next_retry_time=next_retry_str,
                    pid=os.getpid(),
                )

            if max_ticks is None or ticks < max_ticks:
                sleep_fn(poll_interval)

        return 0
    except KeyboardInterrupt:
        append_event(paths, "daemon_interrupt", "收到中断信号，守护进程退出")
        return 0
    finally:
        daemon_lock_cm.__exit__(None, None, None)


# ---------------------------------------------------------------------------
# CLI 控制命令
# ---------------------------------------------------------------------------


def cmd_status(paths: GuardPaths = DEFAULT_PATHS) -> int:
    """只读取并显示本地 status.json，绝不访问设备。"""
    data = read_json_safe(paths.status_file)
    if data is None:
        print(f"[{now_str()}] 当前无本地状态文件（守护进程可能尚未运行）。")
        return 1
    print(f"[{now_str()}] 本地守护状态：")
    print(json.dumps(data, ensure_ascii=False, indent=2))
    return 0


def cmd_wake(
    paths: GuardPaths = DEFAULT_PATHS,
    *,
    usb_device_ctx: Optional[Any] = None,
    boards_ctx: Optional[Any] = None,
    switch_fn: Optional[Callable[..., Dict[str, Any]]] = None,
    cdc_probe_fn: Optional[Callable[[], Any]] = None,
) -> int:
    """手动仅唤醒三设备：先发信号取消并重置守护计时，锁内先探测 CDC，再唤醒三设备。"""
    _ensure_state_dir(paths)
    write_signal(paths.cancel_signal, reason="manual_wake")
    write_signal(paths.reset_signal, reason="manual_wake")

    probe_fn = _resolve_cdc_probe_fn(
        cdc_probe_fn=cdc_probe_fn,
        has_mock_deps=(
            usb_device_ctx is not None
            or boards_ctx is not None
            or switch_fn is not None
        ),
    )

    try:
        with file_lock(paths.switch_lock, blocking=True, timeout_sec=10.0):
            if probe_fn is not None:
                _run_cdc_probe(probe_fn)
            usb_dev = usb_device_ctx or _import_usb_device()
            boards_cls = boards_ctx or _import_boards()
            sw_fn = switch_fn
            if sw_fn is None:
                _, sw_fn = _import_idle_policy()
            with usb_dev(standby=True) as ref:
                with boards_cls() as boards:
                    result = sw_fn(ref, boards, False, cancelled=lambda: False)
        append_event(paths, "manual_wake_ok", "手动唤醒三设备成功", extra={"result": to_jsonable(result)})
        _write_status(
            paths,
            state="已手动唤醒",
            summary="已手动唤醒三设备，守护计时已重置",
            paused=paths.paused_flag.exists(),
            auto_slept=False,
            idle_seconds=0.0,
            last_switch_result=result,
        )
        print(f"[{now_str()}] 手动唤醒三设备成功：")
        print(json.dumps(to_jsonable(result), ensure_ascii=False, indent=2))
        return 0
    except LockBusyError:
        msg = "手动唤醒失败：切换锁正被占用，请稍后重试"
        append_event(paths, "manual_wake_lock_busy", msg, level="warning")
        print(f"[{now_str()}] {msg}")
        return 1
    except cdc_health.CdcHealthError as exc:
        detail = exc.report.safe_error_detail()
        err_text = exc.report.safe_summary()
        msg = f"手动唤醒失败：{err_text}"
        append_event(paths, "manual_wake_cdc_error", msg, level="error", extra={"cdc_error": detail})
        existing = read_json_safe(paths.status_file) or {}
        _write_status(
            paths,
            state="手动唤醒异常",
            summary=msg,
            paused=paths.paused_flag.exists(),
            auto_slept=bool(existing.get("auto_slept", False)),
            devices=existing.get("devices"),
            idle_seconds=0.0,
            last_switch_result=existing.get("last_switch_result"),
            last_error=err_text,
        )
        print(f"[{now_str()}] {msg}")
        return 1
    except Exception as exc:
        msg = f"手动唤醒失败({type(exc).__name__})"
        append_event(paths, "manual_wake_error", msg, level="error")
        print(f"[{now_str()}] {msg}")
        return 1


def cmd_pause(paths: GuardPaths = DEFAULT_PATHS) -> int:
    """持久暂停自动休眠，直到用户手动执行 resume。"""
    _ensure_state_dir(paths)
    write_signal(paths.cancel_signal, reason="manual_pause")
    write_signal(paths.paused_flag, reason="user_paused")
    append_event(paths, "manual_pause", "用户已暂停空闲休眠守护（持久生效，直到手动恢复）")
    existing = read_json_safe(paths.status_file) or {}
    _write_status(
        paths,
        state="已暂停",
        summary="用户已暂停空闲休眠守护，等待手动恢复(resume)",
        paused=True,
        auto_slept=False,
        devices=existing.get("devices"),
        idle_seconds=0.0,
        last_switch_result=existing.get("last_switch_result"),
    )
    print(f"[{now_str()}] 已暂停空闲休眠守护（持久生效，需手动执行 resume 恢复）。")
    return 0


def cmd_resume(paths: GuardPaths = DEFAULT_PATHS) -> int:
    """恢复空闲休眠守护并重置计时。"""
    _ensure_state_dir(paths)
    clear_file(paths.paused_flag)
    write_signal(paths.reset_signal, reason="manual_resume")
    append_event(paths, "manual_resume", "用户已恢复空闲休眠守护并重置计时")
    existing = read_json_safe(paths.status_file) or {}
    _write_status(
        paths,
        state="运行中",
        summary="用户已恢复空闲休眠守护，计时已重置",
        paused=False,
        auto_slept=False,
        devices=existing.get("devices"),
        idle_seconds=0.0,
        last_switch_result=existing.get("last_switch_result"),
    )
    print(f"[{now_str()}] 已恢复空闲休眠守护，空闲计时已重置。")
    return 0


def cmd_stop(paths: GuardPaths = DEFAULT_PATHS) -> int:
    """通知守护进程优雅停止。"""
    _ensure_state_dir(paths)
    write_signal(paths.cancel_signal, reason="manual_stop")
    write_signal(paths.stop_signal, reason="manual_stop")
    append_event(paths, "manual_stop", "已发送停止信号给空闲休眠守护进程")
    print(f"[{now_str()}] 已发送停止信号，守护进程将在当前周期结束后退出。")
    return 0


def cmd_check(
    paths: GuardPaths = DEFAULT_PATHS,
    *,
    usb_device_ctx: Optional[Any] = None,
    boards_ctx: Optional[Any] = None,
    comports_fn: Optional[Callable[[], Any]] = None,
    cdc_probe_fn: Optional[Callable[[], Any]] = None,
) -> int:
    """一次只读硬件状态：ref.power()、ref.snapshot() 及 boards.read('top'/'wrist')，尽量原样输出 JSON。"""
    _ensure_state_dir(paths)
    probe_fn = _resolve_cdc_probe_fn(
        cdc_probe_fn=cdc_probe_fn,
        has_mock_deps=(
            usb_device_ctx is not None
            or boards_ctx is not None
            or comports_fn is not None
        ),
    )

    devices = check_devices_present(comports_fn=comports_fn)
    try:
        with file_lock(paths.switch_lock, blocking=True, timeout_sec=10.0):
            if probe_fn is not None:
                _run_cdc_probe(probe_fn)
            usb_dev = usb_device_ctx or _import_usb_device()
            boards_cls = boards_ctx or _import_boards()
            with usb_dev(standby=True) as ref:
                power = ref.power()
                snapshot = ref.snapshot()
                safe, safe_msg = is_ref_safe_for_sleep(snapshot)
            with boards_cls() as boards:
                top_info = boards.read("top")
                wrist_info = boards.read("wrist")

        payload = {
            "time": now_str(),
            "devices": devices,
            "ref": {
                "power": to_jsonable(power),
                "snapshot": to_jsonable(snapshot),
                "safe_for_sleep": safe,
                "safe_message": safe_msg,
            },
            "boards": {
                "top": to_jsonable(top_info),
                "wrist": to_jsonable(wrist_info),
            },
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return 0
    except LockBusyError:
        err = {"time": now_str(), "error": "硬件切换锁正被占用，无法执行只读检查", "devices": devices}
        print(json.dumps(err, ensure_ascii=False, indent=2))
        return 1
    except cdc_health.CdcHealthError as exc:
        detail = exc.report.safe_error_detail()
        err_text = exc.report.safe_summary()
        append_event(
            paths,
            "manual_check_cdc_error",
            f"只读硬件检查失败：{err_text}",
            level="error",
            extra={"cdc_error": detail},
        )
        err = {
            "time": now_str(),
            "error": err_text,
            "cdc_error": detail,
            "devices": devices,
        }
        print(json.dumps(err, ensure_ascii=False, indent=2))
        return 1
    except Exception as exc:
        err = {
            "time": now_str(),
            "error": f"只读硬件检查异常: {type(exc).__name__}",
            "devices": devices,
        }
        print(json.dumps(err, ensure_ascii=False, indent=2))
        return 1


# ---------------------------------------------------------------------------
# CLI 入口
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="idle_guard.py",
        description="Windows 机器人空闲 300 秒自动休眠守护服务",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("run", help="前台常驻运行守护（供 pythonw 使用）")
    sub.add_parser("status", help="只读显示本地状态 JSON（不访问设备）")
    sub.add_parser("wake", help="手动仅唤醒三设备（先重置守护计时）")
    sub.add_parser("pause", help="持久暂停自动休眠，直到手动恢复")
    sub.add_parser("resume", help="恢复自动休眠并重置计时")
    sub.add_parser("stop", help="停止正在运行的守护进程")
    sub.add_parser("check", help="一次只读硬件状态并尽量原样输出 JSON")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.command == "run":
        return run_daemon()
    if args.command == "status":
        return cmd_status()
    if args.command == "wake":
        return cmd_wake()
    if args.command == "pause":
        return cmd_pause()
    if args.command == "resume":
        return cmd_resume()
    if args.command == "stop":
        return cmd_stop()
    if args.command == "check":
        return cmd_check()
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
