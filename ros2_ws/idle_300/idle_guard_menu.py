#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""空闲休眠守护中文控制菜单 (ros2_ws/idle_300/idle_guard_menu.py)。

职责：
- 替代 Windows cmd 长中文 echo，提供简明易懂的 UTF-8 中文控制界面。
- 不带参数运行时进入交互菜单：仅在用户选择 2 时调用硬件唤醒，绝不使能电机；EOF 正常退出。
- 带 wake 参数运行时仅调用 cmd_wake 一次（不会使能电机）并返回退出码。
- 关闭菜单不会停止后台守护进程；不输出任何隐私信息或本地敏感路径。
"""

from __future__ import annotations

import argparse
import datetime as _dt
import inspect
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from idle_guard import (
    DEFAULT_PATHS,
    cmd_pause,
    cmd_resume,
    cmd_wake,
    read_json_safe,
)

STALE_CACHE_SECONDS = 30.0
DEFAULT_IDLE_THRESHOLD_SECONDS = 300.0


def _configure_utf8_stdio() -> None:
    """尽量将标准输出与错误流配置为 UTF-8，避免 Windows 控制台乱码。"""
    for stream in (sys.stdout, sys.stderr):
        reconfigure = getattr(stream, "reconfigure", None)
        if not callable(reconfigure):
            continue
        try:
            encoding = (getattr(stream, "encoding", None) or "").lower().replace("_", "-")
            if encoding != "utf-8":
                reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def _call_guard_cmd(fn: Callable[..., int], paths: Any) -> int:
    """调用守护控制函数，兼容带 paths 参数或不带参数的测试替身。"""
    try:
        sig = inspect.signature(fn)
        accepts_pos = any(
            p.kind
            in (
                inspect.Parameter.POSITIONAL_ONLY,
                inspect.Parameter.POSITIONAL_OR_KEYWORD,
                inspect.Parameter.VAR_POSITIONAL,
            )
            for p in sig.parameters.values()
        )
    except (TypeError, ValueError):
        accepts_pos = True

    result = fn(paths) if accepts_pos else fn()
    return int(result) if result is not None else 0


def _format_number(val: float) -> str:
    if val.is_integer():
        return str(int(val))
    return f"{val:.2f}".rstrip("0").rstrip(".")


def _format_duration_cn(seconds: float) -> str:
    sec = max(0, int(seconds))
    if sec < 60:
        return f"{sec} 秒"
    if sec < 3600:
        mins, rem = divmod(sec, 60)
        return f"{mins} 分钟 {rem} 秒" if rem else f"{mins} 分钟"
    if sec < 86400:
        hours, rem = divmod(sec, 3600)
        mins = rem // 60
        return f"{hours} 小时 {mins} 分钟" if mins else f"{hours} 小时"
    days, rem = divmod(sec, 86400)
    hours = rem // 3600
    return f"{days} 天 {hours} 小时" if hours else f"{days} 天"


def _parse_timestamp(value: Any) -> Optional[_dt.datetime]:
    if not isinstance(value, str):
        return None
    text = value.strip()
    if not text:
        return None
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M:%S.%f"):
        try:
            return _dt.datetime.strptime(text, fmt)
        except ValueError:
            continue
    try:
        parsed = _dt.datetime.fromisoformat(text.replace("Z", "+00:00"))
        if parsed.tzinfo is not None:
            parsed = parsed.astimezone().replace(tzinfo=None)
        return parsed
    except ValueError:
        return None


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _format_hz(val: Any) -> Optional[str]:
    if not _is_number(val):
        return None
    num = float(val)
    if num < 0:
        return None
    if num >= 1_000_000.0:
        return f"{_format_number(round(num / 1_000_000.0, 2))} MHz"
    if num >= 1_000.0:
        return f"{_format_number(round(num / 1_000.0, 2))} kHz"
    return f"{_format_number(num)} Hz"


def _format_mhz(val: Any) -> Optional[str]:
    if not _is_number(val):
        return None
    num = float(val)
    if num < 0:
        return None
    return f"{_format_number(round(num, 2))} MHz"


def _format_board_entry(board_data: Any) -> Optional[str]:
    if not isinstance(board_data, dict):
        return None
    parts: List[str] = []

    low = board_data.get("low")
    if isinstance(low, bool):
        parts.append("低功耗" if low else "正常模式")

    if "cpu_hz" in board_data:
        cpu_str = _format_hz(board_data["cpu_hz"])
        if cpu_str:
            parts.append(f"CPU {cpu_str}")
    elif "cpu_mhz" in board_data:
        cpu_str = _format_mhz(board_data["cpu_mhz"])
        if cpu_str:
            parts.append(f"CPU {cpu_str}")

    if "kpu_hz" in board_data:
        kpu_str = _format_hz(board_data["kpu_hz"])
        if kpu_str:
            parts.append(f"KPU {kpu_str}")
    elif "kpu_mhz" in board_data:
        kpu_str = _format_mhz(board_data["kpu_mhz"])
        if kpu_str:
            parts.append(f"KPU {kpu_str}")

    handled = {"low", "cpu_hz", "cpu_mhz", "kpu_hz", "kpu_mhz"}
    for key, val in board_data.items():
        if key in handled or not isinstance(key, str):
            continue
        key_lower = key.lower()
        if key_lower.endswith("_hz"):
            freq = _format_hz(val)
            if freq:
                label = key_lower[:-3].upper() or "FREQ"
                parts.append(f"{label} {freq}")
        elif key_lower.endswith("_mhz"):
            freq = _format_mhz(val)
            if freq:
                label = key_lower[:-4].upper() or "FREQ"
                parts.append(f"{label} {freq}")

    return "，".join(parts) if parts else None


def _extract_low_power_lines(status: Dict[str, Any]) -> List[str]:
    lines: List[str] = []
    result = status.get("last_switch_result")
    boards_fallback = status.get("boards")

    if isinstance(result, dict):
        if "main" in result:
            main_val = result["main"]
            # REF StandbyPower::status() is a state code, not an enabled flag.
            labels = {0: "正常模式", 1: "低功耗模式", 2: "切换中", 255: "已拒绝"}
            label = labels.get(main_val, "未知") if type(main_val) is int else "未知"
            lines.append(f"  主控(REF)：{label}")

        boards_src = result.get("boards") if isinstance(result.get("boards"), dict) else result
        for key, label in (("top", "俯视 K230"), ("wrist", "腕部 K230")):
            if key in boards_src:
                entry = _format_board_entry(boards_src[key])
                if entry:
                    lines.append(f"  {label}：{entry}")
    elif isinstance(boards_fallback, dict):
        for key, label in (("top", "俯视 K230"), ("wrist", "腕部 K230")):
            if key in boards_fallback:
                entry = _format_board_entry(boards_fallback[key])
                if entry:
                    lines.append(f"  {label}：{entry}")

    return lines


def format_status_lines(
    status: Optional[Dict[str, Any]],
    *,
    paused_flag_exists: bool = False,
    now: Optional[_dt.datetime] = None,
    stale_threshold_sec: float = STALE_CACHE_SECONDS,
) -> List[str]:
    """将本地 status.json 格式化为简明中文摘要行（不输出任何隐私信息）。"""
    current_time = now or _dt.datetime.now()

    if status is None:
        lines = [
            "当前状态：暂无本地状态缓存",
            "说明：未读取到守护状态记录，后台守护进程可能尚未启动。",
            "空闲秒数：未知",
            "最后记录时间：无",
        ]
        if paused_flag_exists:
            lines.append("暂停状态：已暂停（需手动选择恢复自动休眠）")
        lines.append("提示：本地暂无守护缓存，请确认后台守护进程是否正在运行。")
        return lines

    state = str(status.get("state") or "未知").strip() or "未知"
    summary = str(status.get("summary") or "暂无摘要").strip() or "暂无摘要"
    paused = bool(status.get("paused", False)) or paused_flag_exists
    auto_slept = bool(status.get("auto_slept", False))

    state_tags: List[str] = []
    if paused and "暂停" not in state:
        state_tags.append("已暂停")
    if auto_slept and "休眠" not in state:
        state_tags.append("已自动休眠")
    state_display = f"{state}（{'，'.join(state_tags)}）" if state_tags else state

    raw_idle = status.get("idle_seconds")
    raw_threshold = status.get("idle_threshold_seconds", DEFAULT_IDLE_THRESHOLD_SECONDS)
    idle_text = "未知"
    try:
        if raw_idle is not None and not isinstance(raw_idle, bool):
            idle_val = max(0.0, float(raw_idle))
            thresh_val = (
                float(raw_threshold)
                if raw_threshold is not None and not isinstance(raw_threshold, bool)
                else DEFAULT_IDLE_THRESHOLD_SECONDS
            )
            idle_text = f"{_format_number(idle_val)} / {_format_number(thresh_val)} 秒"
    except (TypeError, ValueError):
        idle_text = "未知"

    raw_updated = status.get("updated_at")
    updated_str = str(raw_updated).strip() if raw_updated is not None else ""
    updated_dt = _parse_timestamp(updated_str)

    lines = [
        f"当前状态：{state_display}",
        f"说明：{summary}",
        f"空闲秒数：{idle_text}",
        f"最后记录时间：{updated_str or '无'}",
    ]

    devices = status.get("devices")
    if isinstance(devices, dict) and "all_present" in devices:
        dev_text = "三设备已全部在位" if devices.get("all_present") else "三设备未全部在位"
        lines.append(f"设备在位：{dev_text}")

    lp_lines = _extract_low_power_lines(status)
    if lp_lines:
        lines.append("上次切换回读：")
        lines.extend(lp_lines)

    next_retry = status.get("next_retry_time")
    if isinstance(next_retry, str) and next_retry.strip():
        lines.append(f"下次重试时间：{next_retry.strip()}")

    if not updated_str:
        lines.append("提示：本地状态缺少最后记录时间，守护缓存可能已过旧或异常。")
    elif updated_dt is None:
        lines.append("提示：最后记录时间格式无法解析，守护缓存可能异常。")
    else:
        age_sec = (current_time - updated_dt).total_seconds()
        if age_sec > stale_threshold_sec:
            lines.append(
                f"提示：守护缓存时间太旧（距今约 {_format_duration_cn(age_sec)} 未更新），"
                "后台守护进程可能未运行或已停止。"
            )

    return lines


def show_local_status(
    paths: Any = None,
    *,
    now: Optional[_dt.datetime] = None,
) -> Optional[Dict[str, Any]]:
    """只读取本地缓存文件并打印中文状态摘要，绝不访问硬件。"""
    active_paths = DEFAULT_PATHS if paths is None else paths
    status = read_json_safe(active_paths.status_file)
    try:
        paused_flag_exists = bool(active_paths.paused_flag.exists())
    except Exception:
        paused_flag_exists = False

    print("【当前本地守护状态】")
    for line in format_status_lines(
        status,
        paused_flag_exists=paused_flag_exists,
        now=now,
    ):
        print(f"  {line}")
    return status


def run_wake(paths: Any = None) -> int:
    """仅执行一次手动唤醒（不会使能电机）。"""
    active_paths = DEFAULT_PATHS if paths is None else paths
    print("=" * 60)
    print("  手动唤醒三设备")
    print("=" * 60)
    print("说明：仅执行唤醒并重置守护计时，不会使能电机。")
    print("正在执行手动唤醒...")

    try:
        rc = _call_guard_cmd(cmd_wake, active_paths)
    except Exception as exc:
        print(f"手动唤醒发生异常（{type(exc).__name__}），未使能电机。")
        return 1

    if rc == 0:
        print("结果：手动唤醒完成（不会使能电机）。")
    else:
        print(f"结果：手动唤醒未成功（返回码：{rc}），未使能电机。")
    return rc


def _print_menu_header() -> None:
    print("=" * 60)
    print("  空闲休眠守护控制菜单")
    print("=" * 60)
    print("提示：关闭本菜单不会停止后台守护进程。")
    print("说明：查看状态仅读本地缓存，不访问硬件；手动唤醒不会使能电机。")
    print("-" * 60)


def _print_menu_options() -> None:
    print("-" * 60)
    print("  [1] 查询并刷新本地状态（不访问硬件）")
    print("  [2] 手动唤醒三设备（不会使能电机）")
    print("  [3] 暂停自动休眠")
    print("  [4] 恢复自动休眠")
    print("  [5] 退出菜单（不会停止后台守护）")
    print("-" * 60)


def run_menu(
    paths: Any = None,
    *,
    input_fn: Optional[Callable[[str], str]] = None,
) -> int:
    """运行交互式中文控制菜单。不带参数启动时在用户选择 2 之前绝不调用硬件。"""
    active_paths = DEFAULT_PATHS if paths is None else paths
    reader = input if input_fn is None else input_fn

    _print_menu_header()
    show_local_status(active_paths)

    while True:
        _print_menu_options()
        try:
            raw = reader("请选择操作 [1-5]: ")
        except EOFError:
            print("\n已到达输入结尾，退出控制菜单。关闭菜单不会停止后台守护进程。")
            return 0
        except KeyboardInterrupt:
            print("\n已退出控制菜单。关闭菜单不会停止后台守护进程。")
            return 0

        choice = raw.strip()
        if choice == "1":
            print()
            show_local_status(active_paths)
        elif choice == "2":
            print()
            run_wake(active_paths)
            print()
            show_local_status(active_paths)
        elif choice == "3":
            print()
            try:
                rc = _call_guard_cmd(cmd_pause, active_paths)
                if rc != 0:
                    print(f"暂停自动休眠失败（返回码：{rc}）。")
            except Exception as exc:
                print(f"暂停自动休眠发生异常（{type(exc).__name__}）。")
            print()
            show_local_status(active_paths)
        elif choice == "4":
            print()
            try:
                rc = _call_guard_cmd(cmd_resume, active_paths)
                if rc != 0:
                    print(f"恢复自动休眠失败（返回码：{rc}）。")
            except Exception as exc:
                print(f"恢复自动休眠发生异常（{type(exc).__name__}）。")
            print()
            show_local_status(active_paths)
        elif choice == "5":
            print("\n已退出控制菜单。关闭菜单不会停止后台守护进程。")
            return 0
        else:
            print("\n无效选项，请输入 1 到 5 之间的数字。")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="idle_guard_menu.py",
        description="空闲休眠守护中文控制菜单",
    )
    parser.add_argument(
        "action",
        nargs="?",
        choices=["wake"],
        help="可选参数：wake 表示直接执行一次手动唤醒（不会使能电机）",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    _configure_utf8_stdio()
    parser = build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    if args.action == "wake":
        return run_wake()
    return run_menu()


if __name__ == "__main__":
    raise SystemExit(main())
