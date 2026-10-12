"""Hardware-free replay of grasp CLI messages for logging review.

Usage: python -m tools.demo_cli_logging --scenario success --mode normal
"""

from __future__ import annotations

import argparse
import sys

from cli.task_logger import TaskLogger, STAGES_PLACE


class EncodedStream:
    def __init__(self, encoding):
        self.encoding = encoding

    def write(self, value):
        value.encode(self.encoding)  # Simulate the destination code page.
        sys.stdout.buffer.write((value + "\n").encode("utf-8"))
        sys.stdout.buffer.flush()


def replay(scenario="success", mode="normal", encoding="utf-8"):
    stream = EncodedStream(encoding)
    log = TaskLogger(stream.write, stream=stream, mode=mode,
                     stages=STAGES_PLACE, compact=True)
    log.start("YELLOW")
    log.warning("SAFETY", "YELLOW 尚未完成全工作空间实测，当前为操作者临时放行",
                details=("执行期间 Ctrl+C 可中止后续动作",))
    log.stage("DETECT")
    log.debug("原始像素=(221,124) | 相机坐标=[12.1, 5.3, 201.4] mm")
    log.stage("PLAN")
    log.success("VISION", "YELLOW 已锁定 | XYZ=[129.36, 202.07, -25.00] mm | 轮廓误差=2.63 px")
    log.stage("CHECK")
    log.warning("SAFETY", "放置位位于已标定区域之外",
                details=("已校验：机械臂与已知板面的净空", "未校验：外部接收区域；需现场确认"))
    log.stage("VERIFY")
    log.vision("目标已在运动前复核；靠近后离开画面不会取消已校验路径", level="NOTE")
    for key, motion in (("APPROACH", "接近悬停位"), ("DESCEND", "下降到抓取位")):
        log.stage(key)
        log.motion(motion + " | MoveJ 指令待发送", essential=True)
        log.success("MOTION", motion + " 已到达，关节反馈连续 3 次在 0.3° 内")
    log.stage("CLOSE")
    log.gripper("闭合指令待发送", essential=True)
    log.success("GRIPPER", "1300 μs 闭合指令已确认，未验证物体是否夹持")
    log.stage("LIFT")
    log.motion("抓取后抬升 | MoveJ 指令待发送", essential=True)
    log.success("MOTION", "抓取后抬升已到达，关节反馈连续 3 次在 0.3° 内")
    if scenario == "cancel":
        log.stage("CARRY")
        log.action("剩余动作已中止", level="WARNING")
        log.action("当前位置保持指令已被控制器接受；停止状态未复核", level="WARNING")
        log.stage("VISION_STOP")
        log.success("SYSTEM", "视觉服务已确认停止")
        log.stage("RECORD")
        log.record("抓取记录：grasp_demo.json")
        log.summary("cancelled", failed_stage="CARRY", reason="操作者 Ctrl+C 中断",
                    target="YELLOW", vision_error_px=2.63, robot_state="UNKNOWN",
                    completed=("接近目标 ✓", "下探 ✓", "闭合夹爪 ✓", "抬升 ✓"),
                    record_path="grasp_demo.json", vision_stopped=True)
        return
    log.stage("CARRY")
    log.motion("带物搬运到 MoveJ 放置位 | MoveJ 指令待发送", essential=True)
    log.success("MOTION", "带物搬运到 MoveJ 放置位已到达，关节反馈连续 3 次在 0.3° 内")
    log.stage("RELEASE")
    log.gripper("张开指令待发送", essential=True)
    log.success("GRIPPER", "2000 μs 张开指令已确认，物体落位未复核")
    log.stage("VISION_STOP")
    log.success("SYSTEM", "视觉服务已确认停止")
    log.stage("RETURN")
    log.motion("松爪后返回 resting | MoveJ 指令待发送", essential=True)
    if scenario == "error":
        log.joint_limit_error("关节反馈超限：J3=180.002° > 上限 180.000°；六轴角度=[0.145, -74.902, 180.002, 0.000, -0.000, 0.492]°")
        log.action("剩余动作已中止", level="WARNING")
        log.action("当前位置保持指令已被控制器接受；停止状态未复核", level="WARNING")
        log.stage("RECORD")
        log.record("抓取记录：grasp_demo.json")
        log.summary("aborted", failed_stage="RETURN",
                    reason="J3=180.002° > 上限 180.000°", target="YELLOW",
                    vision_error_px=2.63, robot_state="UNKNOWN",
                    completed=("闭合夹爪 ✓", "搬运 ✓", "放置松爪 ✓"),
                    record_path="grasp_demo.json", vision_stopped=True)
        return
    log.success("MOTION", "松爪后返回 resting 已到达，关节反馈连续 3 次在 0.3° 内")
    log.stage("RECORD")
    log.record("抓取记录：grasp_demo.json")
    log.summary("completed", target="YELLOW", vision_error_px=2.63,
                robot_state="RESTING", physical_grasp_verified=False,
                completed=("闭合夹爪 ✓", "搬运 ✓", "放置松爪 ✓", "返回 Resting ✓"),
                record_path="grasp_demo.json", vision_stopped=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("success", "error", "cancel"),
                        default="success")
    parser.add_argument("--mode", choices=("normal", "quiet", "debug"),
                        default="normal")
    parser.add_argument("--encoding", default="utf-8")
    args = parser.parse_args(argv)
    replay(args.scenario, args.mode, args.encoding)


if __name__ == "__main__":
    main()
