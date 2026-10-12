#!/usr/bin/env python3
"""从 K230 只读六轴角度，并写入标定板基座配准触碰点。"""

from __future__ import annotations

import argparse
import ast
import json
import math
import re
import sys
from datetime import datetime, timezone
from pathlib import Path


TOOLS_DIR = Path(__file__).resolve().parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from upload_canmv_files import BAUDRATE, command, find_k230_port  # noqa: E402

import serial  # noqa: E402

try:  # 既支持 ``python -m``，也支持直接运行脚本。
    from .dummy_fk import tool_point_in_base
except ImportError:
    from dummy_fk import tool_point_in_base


JOINT_PATTERN = re.compile(r"__TOUCH_JOINTS__=\s*(\([^\r\n]+\))")
DEFAULT_GEOMETRY_TOLERANCE_MM = 5.0


def _distance(first, second) -> float:
    return math.sqrt(sum(
        (float(first[index]) - float(second[index])) ** 2
        for index in range(3)
    ))


def _checked_joints(values) -> list[float]:
    result = [float(value) for value in values]
    if len(result) != 6 or not all(math.isfinite(value) for value in result):
        raise ValueError("关节角必须包含 6 个有限数值")
    return result


def geometry_check(data: dict, name: str, joints,
                   tolerance_mm: float = DEFAULT_GEOMETRY_TOLERANCE_MM) -> dict:
    """用刚体变换保持距离不变的性质，写入前检查候选触点。

    不需要提前知道 T_base_board：同一标定板上任意两点在 Board 和 Base
    坐标系中的欧氏距离必须相同。该检查能在采集现场立即发现点位认错、
    TCP 偏移错误或关节角记录错误。
    """

    tolerance = float(tolerance_mm)
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError("geometry tolerance 必须是正的有限数值")
    matches = [sample for sample in data.get("samples", [])
               if sample.get("name") == name]
    if len(matches) != 1:
        raise ValueError("触碰点名称不存在或不唯一：%s" % name)
    candidate = matches[0]
    tip_offset = data.get("tool_tip_offset_tool_mm")
    if tip_offset is None:
        raise ValueError("触碰数据缺少 tool_tip_offset_tool_mm")
    checked_joints = _checked_joints(joints)
    candidate_base = tool_point_in_base(checked_joints, tip_offset)
    checks = []
    for sample in data.get("samples", []):
        previous_joints = sample.get("joints_deg")
        if sample is candidate or previous_joints is None:
            continue
        previous_base = tool_point_in_base(previous_joints, tip_offset)
        board_distance = _distance(
            candidate["board_point_mm"], sample["board_point_mm"])
        robot_distance = _distance(candidate_base, previous_base)
        error = robot_distance - board_distance
        checks.append({
            "against": sample.get("name"),
            "board_distance_mm": board_distance,
            "robot_distance_mm": robot_distance,
            "error_mm": error,
            "accepted": abs(error) <= tolerance,
        })
    failed = [item for item in checks if not item["accepted"]]
    return {
        "accepted": not failed,
        "base_point_mm": candidate_base,
        "tolerance_mm": tolerance,
        "checks": checks,
        "failed": failed,
    }


def extract_joints(response: str) -> list[float]:
    match = JOINT_PATTERN.search(response)
    if match is None:
        raise ValueError("K230 返回中没有找到六轴角度")
    values = ast.literal_eval(match.group(1))
    if not isinstance(values, tuple) or len(values) != 6:
        raise ValueError("K230 返回的关节角格式错误")
    return _checked_joints(values)


def read_joints(port_name: str, baudrate: int = BAUDRATE) -> list[float]:
    with serial.Serial(
            port_name, baudrate, timeout=0.1, write_timeout=2.0) as port:
        port.dtr = True
        port.rts = True
        response = command(
            port,
            "import dummy_controller as dc; "
            "print('__TOUCH_JOINTS__=',dc.joint_angles(True,180))",
            timeout=20.0,
        )
    return extract_joints(response.decode("utf-8", "replace"))


def record_sample(path: Path, name: str, joints: list[float],
                  overwrite: bool = False,
                  geometry_tolerance_mm: float =
                  DEFAULT_GEOMETRY_TOLERANCE_MM,
                  source: str = "K230 COM11 dc.joint_angles(refresh=True)") -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    matches = [sample for sample in data.get("samples", [])
               if sample.get("name") == name]
    if len(matches) != 1:
        raise ValueError("触碰点名称不存在或不唯一：%s" % name)
    sample = matches[0]
    if sample.get("joints_deg") is not None and not overwrite:
        raise ValueError("该触碰点已有数据；如需替换请使用 --overwrite")
    checked_joints = _checked_joints(joints)
    validation = geometry_check(
        data, name, checked_joints, geometry_tolerance_mm)
    if not validation["accepted"]:
        worst = max(validation["failed"], key=lambda item: abs(item["error_mm"]))
        raise ValueError(
            "几何校验失败，未写入：与 %s 的理论距离 %.3f mm，"
            "机器人距离 %.3f mm，误差 %+.3f mm（阈值 %.3f mm）" % (
                worst["against"], worst["board_distance_mm"],
                worst["robot_distance_mm"], worst["error_mm"],
                validation["tolerance_mm"],
            ))
    sample["joints_deg"] = [round(value, 7) for value in checked_joints]
    sample["recorded_at"] = datetime.now(timezone.utc).isoformat()
    sample["source"] = source
    sample["geometry_checks"] = validation["checks"]
    completed = sum(item.get("joints_deg") is not None
                    for item in data.get("samples", []))
    data["status"] = ("complete" if completed == len(data["samples"])
                      else "collecting")
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)
    return {"sample": sample, "completed": completed,
            "total": len(data["samples"]),
            "geometry": validation}


def print_list(path: Path) -> None:
    data = json.loads(path.read_text(encoding="utf-8"))
    for sample in data.get("samples", []):
        state = "已记录" if sample.get("joints_deg") is not None else "待记录"
        print("%-22s %-3s %s  板坐标=%s" % (
            sample["name"], sample["role"], state,
            sample["board_point_mm"],
        ))


def main() -> None:
    parser = argparse.ArgumentParser(
        description="只读记录 T_base_board 标定板触碰点")
    parser.add_argument(
        "--file", default="calibration_data/eye_to_hand/touch_points.json")
    parser.add_argument("--port", help="K230 UART3，通常为 COM11")
    parser.add_argument("--baud", type=int, default=BAUDRATE)
    parser.add_argument("--name", help="要写入的样本名称")
    parser.add_argument(
        "--joints", nargs=6, type=float, metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="直接使用给出的六轴角，不读取 COM11")
    parser.add_argument("--list", action="store_true", help="列出采集进度")
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument(
        "--geometry-tolerance-mm", type=float,
        default=DEFAULT_GEOMETRY_TOLERANCE_MM,
        help="与已有点的成对距离误差阈值，默认 5 mm")
    arguments = parser.parse_args()
    path = Path(arguments.file)
    if arguments.list:
        print_list(path)
        return
    if not arguments.name:
        parser.error("记录数据时必须提供 --name")
    if arguments.joints is None:
        port_name = find_k230_port(arguments.port)
        joints = read_joints(port_name, arguments.baud)
        source = "K230 COM11 dc.joint_angles(refresh=True)"
    else:
        joints = _checked_joints(arguments.joints)
        source = "manual joints_deg supplied on PC command line"
    result = record_sample(
        path, arguments.name, joints, arguments.overwrite,
        arguments.geometry_tolerance_mm, source)
    print("已记录 %s：%s" % (arguments.name, tuple(joints)))
    for check in result["geometry"]["checks"]:
        print("  与 %-22s 理论=%8.3f mm  实测=%8.3f mm  误差=%+7.3f mm" % (
            check["against"], check["board_distance_mm"],
            check["robot_distance_mm"], check["error_mm"],
        ))
    print("进度：%d/%d" % (result["completed"], result["total"]))


if __name__ == "__main__":
    main()
