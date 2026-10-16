#!/usr/bin/env python3
"""Dummy 断电重启后的 J4 零点核对（10-14 现场流程的脚本化）。

1. 若电机失能下垂（J2<-75.25° 或 J3>180.25°），先使能：臂会自己抬回 resting；
2. 以 5°/s 单条 MoveJ 移到已验收高位 ``[10,-40,150,2.742609,10,0]``（先过 50 mm 纸面净空检查）；
3. 静止拍一张标定板照片（chn2 RGB565，与标定同通道），记录拍摄前后关节实测角；
4. 用 ``replay_board_alignment`` 按活动标定模型复放，并单独拟合 J4 零位偏移；
5. 回 resting。

判读：活动模型误差 ≲ 4 px 且单独拟合 |dJ4| < 1.5° → 零点与当前标定一致；
|dJ4| ≈ 7° → 零点跳变（10-12/10-14 两次都是约 7°），抓取/采集前必须先处理。
会动臂：必须带 ``--execute I_UNDERSTAND_MOTION``。
"""

from __future__ import annotations

import argparse
import ast
import json
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

HIGH_POSE = (10.0, -40.0, 150.0, 2.742609, 10.0, 0.0)
SPEED_DEG_S = 5.0
OUTPUT = ROOT / "calibration_data" / "grasp_runs" / "cli" / "j4_zero_checks"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default=None)
    args = parser.parse_args(argv)
    if args.execute != "I_UNDERSTAND_MOTION":
        print("会动臂：确认现场安全后加 --execute I_UNDERSTAND_MOTION")
        return 2

    import serial
    from tools.calibration.capture_client import (download_capture, request_capture,
                                                  start_capture, stop_capture)
    from tools.calibration.execute_joint_path import _remote
    from tools.calibration import replay_board_alignment as replay_tool
    from tools.grasp import auto_grasp as ag
    from tools.upload_canmv_files import (BAUDRATE, enter_friendly_repl, find_k230_port,
                                          prepare_hot_deploy)

    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()
    board = np.asarray(json.loads(ag.BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    folder = OUTPUT / stamp
    folder.mkdir(parents=True, exist_ok=True)
    report = {"time": stamp, "high_pose": list(HIGH_POSE)}

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, find_k230_port(args.port)
    port.open()
    runner = ag.GraspRunner(port, emit=print)
    capturing = False

    def raw_joints():
        return np.asarray(ast.literal_eval(_remote(
            port, "repr(__import__('dummy_controller').joint_angles(True,60))", "__J4__")), float)

    try:
        enter_friendly_repl(port)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise ag.GraspPreflightError("Dummy 未就绪")
        prepare_hot_deploy(port, stop_vision=True)
        start = raw_joints()
        report["start_raw_deg"] = start.tolist()
        if start[1] < -75.25 or start[2] > 180.25:
            print("[ENABLE] 电机失能下垂 %s，使能后臂会自己抬回 resting" % np.round(start, 3).tolist())
            runner.arm()
            runner.value("__import__('dummy_controller').robot_enable(True)")
            deadline, history = time.monotonic() + 30, []
            while time.monotonic() < deadline:
                history.append(raw_joints())
                if (len(history) >= 3 and np.ptp(np.array(history[-3:]), axis=0).max() < .1
                        and history[-1][1] >= -75.25 and history[-1][2] <= 180.25):
                    break
                time.sleep(.3)
            runner.lock()
            report["after_enable_raw_deg"] = history[-1].tolist()
        current = ag._stable_joints(port)
        clearance = ag._board_clear_path(current, np.asarray(HIGH_POSE), profile, board, 50)
        report["clearance_to_high_mm"] = clearance
        runner.arm()
        runner.value("__import__('dummy_controller').robot_enable(True)")
        runner.move(HIGH_POSE, SPEED_DEG_S, "J4 核对高位")
        runner.lock()

        start_capture(port, 30)
        capturing = True
        before = ag._stable_joints(port)
        remote = request_capture(port, "j4zero", 95)
        after = ag._stable_joints(port)
        image, metadata = download_capture(port, remote, folder)
        stop_capture(port)
        capturing = False
        data = json.loads(Path(metadata).read_text(encoding="utf-8"))
        data.update(joints_deg=((before + after) / 2).tolist(), joints_before=before.tolist(),
                    joints_after=after.tolist(), camera_mount="eye_in_hand",
                    camera_mount_frame="wrist_before_j6", board_fixed_in_base=True,
                    capture_purpose="J4 zero check after Dummy power cycle, stationary")
        Path(metadata).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")

        replay = replay_tool.Replay()
        sample = replay.sample(Path(image))
        if not sample:
            raise RuntimeError("照片里没有足够的标定板标签，无法复放")
        offset, rms = replay_tool.single_joint_fit(replay, sample, 3)
        report.update(image=str(Path(image).relative_to(ROOT)), tags=sample["tags"],
                      pnp_rms_px=sample["pnp_rms_px"], model_rms_px=sample["model_rms_px"],
                      dj4_deg=offset, dj4_fit_rms_px=rms,
                      verdict=("consistent" if abs(offset) < 1.5 and sample["model_rms_px"] < 4.0
                               else "jumped" if abs(abs(offset) - 7.0) < 2.0 else "unclear"))
        print("[RESULT] 标签 %d 个 | 活动模型误差 %.2f px | 单独拟合 dJ4=%+.2f° → %.2f px | %s" % (
            sample["tags"], sample["model_rms_px"], offset, rms, report["verdict"]))

        current = ag._stable_joints(port)
        ag._board_clear_path(current, ag.RESTING_JOINTS_DEG, profile, board, 50)
        runner.arm()
        runner.value("__import__('dummy_controller').robot_enable(True)")
        runner.move(ag.RESTING_JOINTS_DEG, SPEED_DEG_S, "J4 核对后回 resting")
        runner.lock()
    except BaseException as error:
        print("[ERROR] 中止：%s" % error)
        report["error"] = "%s: %s" % (type(error).__name__, error)
        if runner.motion_may_be_active or runner.armed:
            runner.recover()
        raise
    finally:
        if capturing:
            try:
                stop_capture(port)
            except Exception:
                pass
        (folder / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                            encoding="utf-8")
        port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
