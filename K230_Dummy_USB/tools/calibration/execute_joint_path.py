#!/usr/bin/env python3
"""低速分段执行一个已离线审查的标定 MoveJ 路径。默认只预演。"""

from __future__ import annotations

import argparse
import ast
import itertools
import json
import math
from pathlib import Path
import re
import sys
import time

import numpy as np
import serial


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.upload_canmv_files import (  # noqa: E402
    BAUDRATE, PROMPT, enter_friendly_repl, write_paced,
)


EXECUTE_TOKEN = "I_UNDERSTAND_CALIBRATION_PATH"
MOTION_TOKEN = "I_UNDERSTAND_MOTION"
JOINT_MIN = np.asarray([-170, -75, 35, -180, -120, -720], float)
JOINT_MAX = np.asarray([170, 90, 180, 180, 120, 720], float)
MAX_TOTAL_JOINT_DELTA_DEG = 50.0
MAX_SEGMENT_JOINT_DELTA_DEG = 4.0
MIN_PREDICTED_BOARD_CLEARANCE_MM = 25.0


_REMOTE_SEQUENCE = itertools.count(1)


def _remote(port: serial.Serial, expression: str, marker: str,
            timeout: float = 30.0) -> str:
    # Dummy 后台每隔数秒打印一次状态；普通 command() 要求提示符位于响应末尾，
    # 恰好跟在提示符后的状态行会让它误判超时。这里以独立结果标记和其后出现的
    # REPL 提示符为完成条件，允许提示符之后继续有后台日志。
    #
    # 2026-10-15 提速：以前发送前要等串口静默 0.15 s、收到结果后再等静默 0.12 s，
    # 每次调用固定多花约 0.3 s（抓取中关节读数间隔约 0.8 s，3D 卡顿、到位确认慢）。
    # 现在每次调用使用带序号的唯一标记：上一次超时后迟到的输出、后台日志都不可能
    # 被当成本次结果，所以发送前只需清掉已到达的数据，结果后的提示符一出现即返回。
    unique = "%s%d" % (marker, next(_REMOTE_SEQUENCE))
    waiting = port.in_waiting
    if waiting:
        port.read(waiting)
    source = "print(%r,%s)" % (unique, expression)
    write_paced(port, source.encode("ascii") + b"\r\n")
    deadline = time.monotonic() + timeout
    data = bytearray()
    pattern = re.compile(r"^%s\s+(.+?)\r?$" % re.escape(unique), re.MULTILINE)
    while time.monotonic() < deadline:
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            data.extend(chunk)
            decoded = bytes(data).decode("utf-8", "replace")
            if "Traceback (most recent call last)" in decoded:
                raise RuntimeError(decoded)
            match = None
            for match in pattern.finditer(decoded):
                pass
            if match is not None and PROMPT.decode("ascii") in decoded[match.end():]:
                return match.group(1).strip()
        else:
            time.sleep(0.005)
    raise TimeoutError(
        "等待 %s 超时；收到=%r" % (unique, bytes(data)))


def _angles(port: serial.Serial) -> np.ndarray:
    value = _remote(
        port, "__import__('dummy_controller').joint_angles(True,60)",
        "__ANGLES__", timeout=15.0)
    parsed = np.asarray(ast.literal_eval(value), dtype=float)
    if parsed.shape != (6,) or not np.isfinite(parsed).all():
        raise RuntimeError("K230 返回了无效关节角：%r" % value)
    return parsed


def plan_path(start, target, segments, board_path, tool_path) -> dict:
    start = np.asarray(start, dtype=float)
    target = np.asarray(target, dtype=float)
    if start.shape != (6,) or target.shape != (6,):
        raise ValueError("起点和目标必须各包含六个关节角")
    if not np.isfinite(start).all() or not np.isfinite(target).all():
        raise ValueError("关节角必须是有限数值")
    if np.any(target < JOINT_MIN) or np.any(target > JOINT_MAX):
        raise ValueError("目标超出关节限位")
    if not isinstance(segments, int) or segments < 1 or segments > 100:
        raise ValueError("segments 必须是 1～100 的整数")
    waypoints = np.linspace(start, target, segments + 1)[1:]
    max_total = float(np.max(np.abs(target - start)))
    max_segment = float(np.max(np.abs(np.diff(
        np.vstack([start, waypoints]), axis=0))))
    if max_total > MAX_TOTAL_JOINT_DELTA_DEG:
        raise ValueError("总关节变化过大：%.3f°" % max_total)
    if max_segment > MAX_SEGMENT_JOINT_DELTA_DEG:
        raise ValueError("单段关节变化过大：%.3f°" % max_segment)

    board = json.loads(Path(board_path).read_text(encoding="utf-8"))
    tool = json.loads(Path(tool_path).read_text(encoding="utf-8"))
    if board.get("status") != "accepted":
        raise ValueError("T_base_board 当前无效或未启用")
    if tool.get("status") != "accepted":
        raise ValueError("指针 TCP 当前无效或未启用：%s" % (
            tool.get("invalidation_reason", tool.get("status", "缺少状态")),))
    if not board.get("quality", {}).get("accepted", False):
        raise ValueError("T_base_board 未通过验收")
    if not tool.get("quality", {}).get("accepted", False):
        raise ValueError("指针 TCP 未通过历史验收")
    t_board_base = np.linalg.inv(np.asarray(
        board["T_base_board"], dtype=float))
    offset = np.asarray(
        tool["tool_tip_offset_tool_mm"] + [1.0], dtype=float)
    board_points = []
    for joints in np.vstack([start, waypoints]):
        t_base_tcp = np.asarray(
            forward_kinematics(joints)["T_base_tcp"], dtype=float)
        board_points.append((t_board_base @ t_base_tcp @ offset)[:3])
    board_points = np.asarray(board_points)
    # Board +Z 指向板下方，负 Z 为板面上方。
    minimum_clearance = float(-np.max(board_points[:, 2]))
    if minimum_clearance < MIN_PREDICTED_BOARD_CLEARANCE_MM:
        raise ValueError("预测离板间隙不足：%.3f mm" % minimum_clearance)
    return {
        "start_joints_deg": start.tolist(),
        "target_joints_deg": target.tolist(),
        "segments": segments,
        "waypoints": waypoints.tolist(),
        "max_total_joint_delta_deg": max_total,
        "max_segment_joint_delta_deg": max_segment,
        "minimum_predicted_board_clearance_mm": minimum_clearance,
        "predicted_target_tip_board_mm": board_points[-1].tolist(),
    }


def execute(port_name, target, segments, speed, acceleration,
            execute_token, board_path, tool_path) -> dict:
    if execute_token != EXECUTE_TOKEN:
        raise ValueError("未提供标定路径执行确认口令，仅允许预演")
    if speed <= 0.0 or speed > 4.0:
        raise ValueError("标定路径速度必须在 0～4°/s")
    if acceleration < 1.0 or acceleration > 8.0:
        raise ValueError("标定路径加速度必须在 1～8%")
    with serial.Serial(
            port_name, BAUDRATE, timeout=0.1, write_timeout=2.0) as port:
        port.dtr = True
        port.rts = True
        enter_friendly_repl(port)
        start = _angles(port)
        plan = plan_path(start, target, segments, board_path, tool_path)
        state = _remote(
            port, "__import__('dummy_controller').get_controller().state",
            "__STATE__")
        if state != "READY":
            raise RuntimeError("Dummy 未就绪：%s" % state)
        armed = False
        try:
            _remote(
                port,
                "__import__('dummy_controller').arm_motion(%r,300)" %
                MOTION_TOKEN,
                "__ARM__")
            armed = True
            _remote(
                port, "__import__('dummy_controller').robot_enable(True)",
                "__ENABLE__")
            _remote(
                port,
                "__import__('dummy_controller').set_joint_speed(%.9g)" %
                speed,
                "__SPEED__")
            _remote(
                port,
                "__import__('dummy_controller').set_joint_acc(%.9g)" %
                acceleration,
                "__ACC__")
            feedback = start
            for index, waypoint in enumerate(plan["waypoints"], 1):
                values = ",".join("%.10g" % value for value in waypoint)
                accepted = _remote(
                    port,
                    "__import__('dummy_controller').move_j(%s)" % values,
                    "__MOVE__", timeout=15.0)
                if accepted != "True":
                    raise RuntimeError(
                        "第 %d 段被 Dummy 拒绝：%s" % (index, accepted))
                deadline = time.monotonic() + 12.0
                stable_hits = 0
                while time.monotonic() < deadline:
                    feedback = _angles(port)
                    error = float(np.max(np.abs(
                        feedback - np.asarray(waypoint))))
                    if error <= 0.45:
                        stable_hits += 1
                        if stable_hits >= 1:
                            break
                    else:
                        stable_hits = 0
                    time.sleep(0.15)
                else:
                    raise RuntimeError(
                        "第 %d 段跟踪超时，最大误差 %.3f°" %
                        (index, error))
                print("SEGMENT %02d/%02d max_error=%.3f deg" %
                      (index, segments, error))
            # 最终点额外刷新一次，避免只记录到首次跨入容差带的瞬时读数。
            time.sleep(0.25)
            feedback = _angles(port)
            plan["achieved_joints_deg"] = feedback.tolist()
            plan["max_final_tracking_error_deg"] = float(np.max(
                np.abs(feedback - np.asarray(target, dtype=float))))
            return plan
        finally:
            if armed:
                try:
                    _remote(
                        port, "__import__('dummy_controller').disarm()",
                        "__DISARM__")
                except Exception as error:
                    print("[警告] 自动重新锁定未确认：%s" % error)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="低速分段执行已审查的标定 MoveJ 路径；默认只预演")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--target", nargs=6, type=float, required=True)
    parser.add_argument("--segments", type=int, default=24)
    parser.add_argument("--speed", type=float, default=4.0)
    parser.add_argument("--acceleration", type=float, default=8.0)
    parser.add_argument("--execute")
    parser.add_argument(
        "--board", default="calibration_data/results/board_in_base.json")
    parser.add_argument(
        "--tool", default="calibration_data/results/tool_tip_tcp_active.json")
    arguments = parser.parse_args()
    if arguments.execute is None:
        raise SystemExit("执行真机路径必须显式提供 --execute 确认口令")
    result = execute(
        arguments.port, arguments.target, arguments.segments,
        arguments.speed, arguments.acceleration, arguments.execute,
        arguments.board, arguments.tool)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
