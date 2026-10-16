#!/usr/bin/env python3
"""NPU 方块检测训练数据采集（电脑端）。每次运行采一个“摆放”。

两种模式：
* ``--mode sweep``（默认）：resting → 4 个观察位（各带 2 个小扰动）→ 回 resting，每个位姿拍
  ``--frames`` 张。**会动臂**，必须带 ``--execute I_UNDERSTAND_MOTION``；每段移动先过与抓取找
  目标相同的 50 mm 纸面净空检查，不通过就跳过该位姿；速度同抓取的相机观察段。
* ``--mode here``：不动臂，在当前位姿拍 ``--frames`` 张（手持遮挡、夹爪里夹着方块等手动场景）。

``--plan-only``：不连板子，只打印走位并离线检查各段净空。

图像存在板上 ``/sdcard/nn_dataset/<session>/``（用读卡器拷回）；关节角、摆放、光照等写进
电脑上的 ``datasets/nn_cubes/<session>/manifest.jsonl``，自动预标注（tools/nn/autolabel.py）用它。

摆放写法见 tools/nn/dataset.py：``R7,B12,G22,Y3`` 表示红块在 ID7、蓝块在 ID12……，
``EMPTY`` 表示空场景（负样本）。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.nn import dataset  # noqa: E402

MOTION_TOKEN = "I_UNDERSTAND_MOTION"
BOARD_MODULE = ROOT / "canmv" / "nn_dataset_capture.py"


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_plan(plan, start, profile, board):
    """离线：逐段做 50 mm 纸面净空检查；返回 [(名称, 位姿, 净空 或 None, 原因)]。"""
    from tools.grasp import auto_grasp as ag

    results = []
    previous = np.asarray(start, float)
    for name, goal in plan:
        goal = np.asarray(goal, float)
        try:
            clearance = ag._board_clear_path(previous, goal, profile, board, 50)
            results.append((name, tuple(goal), clearance, None))
            previous = goal
        except ag.GraspPreflightError as error:
            results.append((name, tuple(goal), None, str(error)))
    return results


def fetch_file(runner, remote):
    """只读下载板上一个文件（base64 分块，约 8 KB/s）并核对 SHA-256。"""
    import base64

    size = runner.value("__import__('os').stat(%r)[6]" % remote)
    runner.value("(globals().__setitem__('_nn_dl', open(%r,'rb')), True)[1]" % remote)
    data = bytearray()
    try:
        while len(data) < size:
            data += base64.b64decode(runner.value(
                "__import__('ubinascii').b2a_base64(_nn_dl.read(1536))", 30))
    finally:
        runner.value("(_nn_dl.close(), globals().pop('_nn_dl'), True)[2]")
    digest = runner.value(
        "(lambda f: (__import__('ubinascii').hexlify(__import__('hashlib').sha256("
        "f.read()).digest()).decode(),f.close())[0])(open(%r,'rb'))" % remote)
    if hashlib.sha256(bytes(data)).hexdigest() != digest:
        raise RuntimeError("下载校验失败：%s" % remote)
    return bytes(data)


def checkable_colors(layout, joints, pending):
    """本位姿下能完整看到（不被截断）的、尚未核对的颜色；不用下载图就能算。"""
    return {label["color"] for label in dataset.project_layout(layout, joints)
            if not label["truncated"] and label["color"] in pending}


def verify_layout(runner, remote, layout, joints, colors=None):
    """下载一帧，确认完整可见的预测框里确实有方块；返回本帧核对过的颜色集合。"""
    import cv2

    image = cv2.imdecode(np.frombuffer(fetch_file(runner, remote), np.uint8), cv2.IMREAD_COLOR)
    labels = [label for label in dataset.project_layout(layout, joints)
              if colors is None or label["color"] in colors]
    checked, missing = dataset.check_layout_present(image, labels)
    if missing:
        raise RuntimeError("摆放与画面不符，以下位置看起来没有方块（框内亮度 std > %.0f，是空的"
                           "标签格）：%s；请按摆放表放好方块后重采" % (dataset.PRESENCE_MAX_STD, missing))
    return {label["color"] for label in labels if not label["truncated"]} if checked else set()


def deploy(port_name):
    """上传并校验板端采集模块；不停 Dummy 控制器、不重载其他模块。"""
    import serial
    from tools.upload_canmv_files import (BAUDRATE, enter_friendly_repl, find_k230_port,
                                          prepare_hot_deploy, upload)

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, find_k230_port(port_name)
    port.open()
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        upload(port, BOARD_MODULE, "/sdcard/nn_dataset_capture.py", vision_only=True,
               module_names=("nn_dataset_capture",), stop_controller=False)
    finally:
        port.close()
    return 0


def next_layout_id(manifest):
    if not manifest.exists():
        return 1
    ids = [row.get("layout_id", 0) for row in dataset.read_manifest(manifest)]
    return max(ids, default=0) + 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--session", required=True, help="例如 day1、night1、test1")
    parser.add_argument("--layout", default="", help="摆放，如 R7,B12,G22,Y3；EMPTY 为空场景")
    parser.add_argument("--lighting", default="unknown", help="day / night / lamp …")
    parser.add_argument("--note", default="", help="场景备注（夹持中、手遮挡……）")
    parser.add_argument("--mode", choices=("sweep", "here"), default="sweep")
    parser.add_argument("--frames", type=int, default=2)
    parser.add_argument("--variant", type=int, default=None, help="扰动组合，默认按摆放序号轮换")
    parser.add_argument("--reference", action="store_true", help="同帧另存 chn2 用于几何核对")
    parser.add_argument("--execute", default=None)
    parser.add_argument("--plan-only", action="store_true")
    parser.add_argument("--no-verify", action="store_true",
                        help="不核对画面里是否真的摆了方块（默认在首个能完整看到方块的位姿核对）")
    parser.add_argument("--deploy", action="store_true",
                        help="只把 canmv/nn_dataset_capture.py 部署到板上（会停视觉服务，不动臂）")
    args = parser.parse_args(argv)
    if args.deploy:
        return deploy(args.port)

    from tools.grasp import auto_grasp as ag

    session = dataset.safe_session(args.session)
    layout = dataset.parse_layout(args.layout)
    folder = dataset.DATASET_DIR / session
    manifest = folder / "manifest.jsonl"
    layout_id = next_layout_id(manifest)
    variant = layout_id if args.variant is None else args.variant
    plan = (dataset.collection_poses(ag.BOARD_OBSERVATION_POSES, ag.RESTING_JOINTS_DEG, variant)
            if args.mode == "sweep" else [])
    profile = ag.require_operator_override_evidence()
    board = np.asarray(json.loads(ag.BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])

    if args.plan_only:
        for name, goal, clearance, reason in check_plan(plan, ag.RESTING_JOINTS_DEG, profile, board):
            print("%-12s %s  %s" % (name, [round(float(v), 2) for v in goal],
                                    "净空 %.0f mm" % clearance if reason is None else "跳过：" + reason))
        return 0
    if args.mode == "sweep" and args.execute != MOTION_TOKEN:
        print("sweep 模式会动臂：确认现场安全后加 --execute %s；或先用 --plan-only 查看走位" %
              MOTION_TOKEN)
        return 2
    ag.require_no_board_alignment_hold()

    import serial
    from tools.upload_canmv_files import (BAUDRATE, enter_friendly_repl, find_k230_port,
                                          prepare_hot_deploy)

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, find_k230_port(args.port)
    port.open()
    runner = ag.GraspRunner(port, emit=print)
    capture_started = False
    rows = []
    # 每种颜色都要在某个能完整看到它的位姿核对一次；任何一次不符就整轮作废（不写记录）。
    pending = set() if args.no_verify else {item["color"] for item in layout}
    layout_ok = True
    try:
        enter_friendly_repl(port)
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise ag.GraspPreflightError("Dummy 未就绪")
        prepare_hot_deploy(port, stop_vision=True)
        digest = runner.value(
            "(lambda f: (__import__('ubinascii').hexlify(__import__('hashlib').sha256("
            "f.read()).digest()).decode(),f.close())[0])(open('/sdcard/nn_dataset_capture.py','rb'))")
        if digest != _sha256(BOARD_MODULE):
            raise ag.GraspPreflightError("K230 上的 nn_dataset_capture.py 与电脑不同，请先部署")
        if runner.value("__import__('nn_dataset_capture').start(%r)" % session, 60) is not True:
            status = runner.value("__import__('nn_dataset_capture').status()")
            raise ag.GraspPreflightError("采集相机启动失败：%s" % status.get("last_error"))
        capture_started = True
        # 摆放核对失败的那一轮不写记录，但板上已有它的图：编号要同时避开板上已有文件。
        on_board = runner.value("__import__('os').listdir(%r)" % ("/sdcard/nn_dataset/" + session))
        used = [int(n[1:4]) for n in on_board if len(n) > 4 and n[0] == "L" and n[1:4].isdigit()]
        if used and max(used) >= layout_id:
            layout_id = max(used) + 1
            if args.variant is None and args.mode == "sweep":
                plan = dataset.collection_poses(ag.BOARD_OBSERVATION_POSES,
                                                ag.RESTING_JOINTS_DEG, layout_id)
        current = ag._stable_joints(port)
        targets = [("here", tuple(current))] if args.mode == "here" else plan
        previous = current
        folder.mkdir(parents=True, exist_ok=True)
        model_hash = _sha256(ag.ROOT / "calibration_data/results/vision_calibration_active.json")
        for name, goal in targets:
            if args.mode == "sweep":
                try:
                    ag._board_clear_path(previous, np.asarray(goal), profile, board, 50)
                except ag.GraspPreflightError as error:
                    print("[SKIP] %s：%s" % (name, error))
                    continue
                if np.abs(np.asarray(goal) - ag._stable_joints(port)).max() >= .3:
                    runner.arm()
                    runner.value("__import__('dummy_controller').robot_enable(True)")
                    runner.move(goal, ag.OBSERVATION_MOTION_SPEED_DEG_S, "采集:" + name)
                    runner.lock()
                previous = np.asarray(goal, float)
            before = ag._stable_joints(port)
            stem = "L%03d_%s" % (layout_id, name)
            shots = runner.value(
                "__import__('nn_dataset_capture').capture(%r,%d,250,95,%r)" %
                (stem, args.frames, bool(args.reference)), 30)
            after = ag._stable_joints(port)
            colors = checkable_colors(layout, before, pending)
            if colors:
                try:
                    done = verify_layout(runner, shots[0]["path"], layout, before, colors)
                except RuntimeError:
                    layout_ok = False
                    raise
                pending -= done
                print("[CHECK] %s 已核对：%s%s" % (name, "、".join(sorted(done)),
                                                  "；待核对 " + "、".join(sorted(pending))
                                                  if pending else "；全部方块核对完毕"))
            for shot in shots:
                rows.append({
                    "image": shot["path"].rsplit("/", 1)[1], "board_path": shot["path"],
                    "reference": (shot.get("reference") or "").rsplit("/", 1)[-1] or None,
                    "session": session, "layout_id": layout_id, "layout_text": args.layout,
                    "layout": layout, "lighting": args.lighting, "note": args.note,
                    "pose": name, "mode": args.mode, "joints_deg": before.tolist(),
                    "joints_after_deg": after.tolist(),
                    "joint_drift_deg": float(np.abs(after - before).max()),
                    "time_utc": datetime.now(timezone.utc).isoformat(),
                    "vision_model_sha256": model_hash})
            print("[OK] %s：%d 张" % (name, len(shots)))
        if pending:
            print("[WARN] 以下颜色在本轮所有位姿都没有完整出现在画面里，未能核对：%s" %
                  "、".join(sorted(pending)))
            for row in rows:
                row["unverified_colors"] = sorted(pending)
            pending = set()
    except BaseException as error:
        print("[ERROR] 采集中止：%s" % error)
        if not layout_ok or pending:
            rows = []      # 摆放未核对通过的帧不写记录（板上的图留着，不会进训练集）
        if runner.motion_may_be_active or runner.armed:
            runner.recover()
        raise
    finally:
        if capture_started:
            try:
                runner.value("__import__('nn_dataset_capture').stop()")
            except Exception as error:
                print("[WARN] 采集相机停止未确认：%s" % error)
        if rows:
            with manifest.open("a", encoding="utf-8") as stream:
                for row in rows:
                    stream.write(json.dumps(row, ensure_ascii=False) + "\n")
            print("[RECORD] 摆放 L%03d：%d 张，记录 %s" % (layout_id, len(rows), manifest))
        port.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
