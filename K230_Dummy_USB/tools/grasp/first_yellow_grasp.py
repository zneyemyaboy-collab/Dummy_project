#!/usr/bin/env python3
"""First yellow-block grasp preflight and guarded host orchestrator.

The script never treats a serial ACK as physical arrival.  The vision target,
TCP configuration, IK and collision profile must all pass before arm motion.
"""

from __future__ import annotations

import argparse
import ast
import json
import re
import sys
import time
from pathlib import Path

import serial


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.grasp.grasp_planner import (  # noqa: E402
    GraspPreflightError,
    build_grasp_targets,
    plan_cartesian_descent,
    require_measured_collision_profile,
    validate_collision_path,
)
from tools.grasp.tool_tcp import load_active_gripper_tcp  # noqa: E402
from tools.upload_canmv_files import command, enter_friendly_repl  # noqa: E402
from cli.gripper_settings import GRASP_PULSE_US  # noqa: E402


LAST_TARGET_LOCK = ROOT / "calibration_data/grasp_runs/last_locked_yellow_target.json"


def _remote_value(port: serial.Serial, expression: str, marker: str = "VALUE",
                  timeout: float = 20.0):
    response = command(
        port, "print('%s=',repr(%s))" % (marker, expression), timeout=timeout
    ).decode("utf-8", "replace")
    matches = re.findall(r"%s=\s*(.*)\r?\n" % re.escape(marker), response)
    if not matches:
        raise RuntimeError("板端响应缺少 %s: %s" % (marker, response))
    return ast.literal_eval(matches[-1].strip())


def collect_stable_vision(port: serial.Serial, timeout_s: float = 20.0,
                          required: int = 6) -> dict:
    """Ask K230 to collect strict unique frames at camera rate."""

    target = _remote_value(
        port,
        "__import__('grasp_observer').collect(%d,%d)" %
        (required, int(timeout_s * 1000.0)),
        marker="VISION", timeout=timeout_s + 8.0)
    if target is None:
        raise GraspPreflightError(
            "[Vision] %.1fs 内未获得 %d 个稳定全目标 TRACK 样本" %
            (timeout_s, required))
    geometry = target.get("geometry")
    window = target.get("strict_window") or {}
    valid = bool(
        target.get("color") == "YELLOW" and
        target.get("stable_state") == "TRACK" and target.get("fresh") and
        target.get("eligible_for_selection") and
        not target.get("is_partial", False) and target.get("quality_verified") and
        geometry and geometry.get("pose_quality_valid") and geometry.get("inside_board") and
        int(window.get("accepted_frames", 0)) >= required and
        max(window.get("pixel_span", [999.0, 999.0])) <= 3.0)
    if not valid:
        raise GraspPreflightError("[Vision] K230 多帧融合结果未通过主机复核")
    return target


def save_target_lock(target: dict, path: Path = LAST_TARGET_LOCK) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "schema_version": 1,
        "source": "k230_strict_multiframe_before_approach",
        "scene_must_remain_unchanged": True,
        "target": target,
    }
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")


def load_target_lock(path: Path) -> dict:
    payload = json.loads(path.read_text(encoding="utf-8"))
    target = payload.get("target")
    geometry = target.get("geometry") if isinstance(target, dict) else None
    window = target.get("strict_window") if isinstance(target, dict) else None
    if (payload.get("schema_version") != 1 or
            payload.get("source") != "k230_strict_multiframe_before_approach" or
            payload.get("scene_must_remain_unchanged") is not True or
            not isinstance(target, dict) or target.get("color") != "YELLOW" or
            not isinstance(geometry, dict) or not geometry.get("inside_board") or
            not geometry.get("pose_quality_valid") or
            not isinstance(window, dict) or int(window.get("accepted_frames", 0)) < 6 or
            max(window.get("pixel_span", [999.0, 999.0])) > 3.0):
        raise GraspPreflightError("[Vision] 锁定目标文件未通过严格多帧复核")
    return target


def print_target(target: dict, targets: dict, tcp: dict, plan: dict) -> None:
    geometry = target["geometry"]
    print("[Vision] Yellow block detected")
    print("[Vision] Pixel: u=%.2f, v=%.2f" % (target["cx"], target["cy"]))
    print("[Vision] Bounding box: %s area=%s confidence=%.3f state=%s" % (
        target.get("bounding_box", [target.get(k) for k in ("x", "y", "w", "h")]),
        target.get("area"), target.get("confidence", 0.0), target.get("stable_state")))
    print("[Camera] Target: X=%.3f, Y=%.3f, Z=%.3f mm" % tuple(geometry["camera_mm"]))
    print("[Base]   Top target: X=%.3f, Y=%.3f, Z=%.3f mm" % tuple(geometry["base_mm"]))
    print("[Base]   Object center: X=%.3f, Y=%.3f, Z=%.3f mm" %
          tuple(targets["physical_base_mm"]["cube_center"]))
    print("[TCP] Active calibration: %s" % tcp.get("calibration_method"))
    print("[TCP] Active gripper offset: %s mm" % tcp["gripper_tcp_offset_tool_mm"])
    print("[TCP] Gripper target: X=%.3f, Y=%.3f, Z=%.3f mm" %
          tuple(targets["command_base_mm"]["grasp"]))
    print("[IK] Solution: " + ", ".join(
        "J%d=%.3f" % (i + 1, value)
          for i, value in enumerate(plan["descent"][-1]["joints_deg"])))


def read_joints(port: serial.Serial) -> list[float]:
    return list(_remote_value(
        port, "__import__('dummy_controller').joint_angles(True,60)", "JOINTS"))


def send_move_and_wait(port: serial.Serial, target: list[float], *,
                       timeout_s: float = 45.0,
                       label: str = "segment") -> None:
    """发送普通 MoveJ，并只用真实关节反馈判断是否到位。

    电流上限统一为 1.5A 后不再插入 J3 优先或重发目标。连续 5 秒没有
    有效进展仍会安全中止，由调用方保持当前位置并清除授权。
    """
    values = ",".join("%.9g" % value for value in target)
    accepted = _remote_value(
        port, "__import__('dummy_controller').move_j(%s)" % values,
        "MOVE_ACCEPTED")
    if accepted is not True:
        raise GraspPreflightError("[Motion] MoveJ 被控制器拒绝")
    deadline = time.monotonic() + timeout_s
    stable = 0
    best = float("inf")
    progress_at = time.monotonic()
    while time.monotonic() < deadline:
        feedback = read_joints(port)
        error = max(abs(feedback[i] - target[i]) for i in range(6))
        if error <= 0.25:
            stable += 1
            progress_at = time.monotonic()
            if stable >= 3:
                return
        else:
            stable = 0
        if error < best - 0.03:
            best = error
            progress_at = time.monotonic()
        elif time.monotonic() - progress_at > 5.0:
            errors = [feedback[i] - target[i] for i in range(6)]
            raise GraspPreflightError(
                "[Motion] %s 关节迟迟未进入目标范围；逐轴误差=%s" %
                (label, [round(value, 4) for value in errors]))
        time.sleep(0.12)
    raise GraspPreflightError("[Motion] 等待关节反馈到位超时")


def hold_and_lock(port: serial.Serial) -> None:
    try:
        joints = read_joints(port)
        values = ",".join("%.9g" % value for value in joints)
        command(port, "import dummy_controller as dc; dc.move_j(%s); dc.disarm()" % values,
                timeout=10)
    except Exception:
        command(port, "import dummy_controller as dc; dc.disarm()", timeout=10)


def execute_guarded_grasp(port: serial.Serial, path: dict,
                          targets: dict, profile: dict) -> None:
    command(port,
            "import dummy_controller as dc; dc.arm_motion('I_UNDERSTAND_MOTION',300); "
            "dc.set_joint_speed(5); dc.set_joint_acc(5); dc.robot_enable(True)", timeout=20)
    try:
        print("[Motion] Move to pre-grasp (one direct MoveJ)")
        send_move_and_wait(
            port, path["approach_waypoints"][-1], label="direct-approach")

        print("[Vision] Target coordinates locked; intentional near-tool occlusion begins")
        command(port, "import dummy_controller as dc; dc.set_joint_speed(2); dc.set_joint_acc(3)",
                timeout=10)
        print("[Motion] Descending (one direct MoveJ; swept path prevalidated)")
        send_move_and_wait(
            port, path["descent_waypoints"][-1], label="direct-descent")

        print("[Gripper] Close")
        command(port,
                "import local_gripper as grip; print('GRASP=',grip.set_pulse_us(%d))" % GRASP_PULSE_US,
                timeout=10)
        time.sleep(2.0)

        command(port, "import dummy_controller as dc; dc.set_joint_speed(3); dc.set_joint_acc(3)",
                timeout=10)
        print("[Motion] Lift object")
        for index, waypoint in enumerate(path["lift_waypoints"]):
            send_move_and_wait(
                port, waypoint,
                label="lift-%d/%d" % (index + 1, len(path["lift_waypoints"])))
        print("[Motion] Lift complete; holding position")
    except BaseException:
        hold_and_lock(port)
        raise
    command(port, "import dummy_controller as dc; dc.disarm()", timeout=10)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", action="store_true",
                        help="只在全部安全门通过后执行；默认只读规划")
    parser.add_argument("--skip-setup", action="store_true",
                        help="机械臂已在 resting、夹爪已开、视觉已运行时使用")
    parser.add_argument("--locked-target", type=Path,
                        help="从已通过严格多帧门限的目标锁继续；仅用于接近后自身遮挡")
    args = parser.parse_args()

    tcp = load_active_gripper_tcp()
    print("[TCP] Loaded gripper-center TCP %s mm" % tcp["gripper_tcp_offset_tool_mm"])
    port = serial.Serial(port=None, baudrate=115200, timeout=0.1, write_timeout=2.0)
    port.dtr = False
    port.rts = False
    port.port = args.port
    port.open()
    try:
        enter_friendly_repl(port)
        if args.locked_target is None and not args.skip_setup:
            # Setup commands intentionally remain explicit and low speed.  A
            # future measured collision profile does not weaken these gates.
            command(port,
                    "import dummy_controller as dc; dc.arm_motion('I_UNDERSTAND_MOTION',300); "
                    "dc.set_joint_speed(5); dc.set_joint_acc(5); dc.robot_enable(True)",
                    timeout=20)
            try:
                send_move_and_wait(
                    port, [0.0, -73.0, 180.0, 0.0, 0.0, 0.0], timeout_s=180.0)
            finally:
                command(port, "import dummy_controller as dc; dc.disarm()", timeout=10)
            joints = read_joints(port)
            if max(abs(joints[i] - (0.0, -73.0, 180.0, 0.0, 0.0, 0.0)[i])
                   for i in range(6)) > 0.3:
                raise GraspPreflightError("[Motion] resting 反馈未到位")
            command(port,
                    "import dummy_controller as dc,local_gripper as grip; "
                    "dc.arm_motion('I_UNDERSTAND_MOTION',60); grip.enable(); grip.open(); dc.disarm(); "
                    "import config; config.INTEGRATION_TARGET_COLOR='YELLOW'; "
                    "import vision_service as vs; vs.start() if vs.get_service().status(log=False)['state'] "
                    "not in ('RUNNING','STARTING') else None",
                    timeout=45)
            time.sleep(4.0)

        if args.locked_target is not None:
            target = load_target_lock(args.locked_target)
            print("[Vision] Reusing strict target lock; near-tool occlusion is expected")
        else:
            try:
                target = collect_stable_vision(port, timeout_s=4.0)
            except GraspPreflightError:
                # Resting view is known to put this target under the robot mask.
                # A small high-clearance J5 observation tilt was physically tested
                # in this run and keeps J6 at the camera-safe 0 degree orientation.
                command(port,
                        "import dummy_controller as dc; dc.arm_motion('I_UNDERSTAND_MOTION',60); "
                        "dc.set_joint_speed(2); dc.set_joint_acc(3)", timeout=15)
                try:
                    send_move_and_wait(port, [0.0, -73.0, 180.0, 0.0, 10.0, 0.0],
                                       timeout_s=20.0)
                finally:
                    command(port, "import dummy_controller as dc; dc.disarm()", timeout=10)
                target = collect_stable_vision(port, timeout_s=20.0)
            save_target_lock(target)
        targets = build_grasp_targets(target)
        current = _remote_value(port, "__import__('dummy_controller').joint_angles(True,60)", "JOINTS")
        plan = plan_cartesian_descent(targets, current)
        print_target(target, targets, tcp, plan)

        # This is deliberately checked after vision/IK so a failed first test
        # still produces an exact failed stage, but before any approach motion.
        profile = require_measured_collision_profile()
        path = validate_collision_path(plan, targets, current, profile)
        print("[Safety] Collision path accepted; minimum board clearance=%.2f mm" %
              path["minimum_tool_board_clearance_mm"])
        if not args.execute:
            print("[Motion] Preflight complete; --execute not supplied, no motion sent")
            return 0
        execute_guarded_grasp(port, path, targets, profile)
        return 0
    except GraspPreflightError as error:
        print("[ABORT] %s" % error)
        try:
            command(port, "import dummy_controller as dc; dc.disarm()", timeout=10)
        except Exception as lock_error:
            print("[ABORT] 授权锁回失败：%s" % lock_error)
        return 2
    finally:
        port.close()


if __name__ == "__main__":
    raise SystemExit(main())
