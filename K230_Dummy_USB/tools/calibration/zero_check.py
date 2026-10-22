#!/usr/bin/env python3
"""断电 / 失能下垂之后的关节零点核对（只读：不动臂、不动夹爪、不写 SD 卡）。

    .venv-workbench/Scripts/python.exe tools/calibration/zero_check.py            # 只核对
    .venv-workbench/Scripts/python.exe tools/calibration/zero_check.py --clear    # 通过后解除“零点核对”暂停

在机械臂当前姿态拍一张标定纸（相机须能看到至少 MIN_TAGS 个标签），按活动标定（纸面位姿 + 相机模型）把标签角点
重投影，误差 ≤ MAX_RMS_PX 判为零点一致。不一致时逐个放开 J1～J5 的零点单独拟合，报出最能解释误差的关节与偏移量
（单张照片里 J2 / J3 / J5 同为俯仰、彼此相关，要分清请用多姿态 board_relocalize capture）。

背景：10-22 20:25 失能下垂、重新使能后直接开抓，J5（单帧拟合 −7.15°，误差 81 px → 1.45 px）零点跳变，
方块在 12 号格却定位到 46 mm 外。auto_grasp 检测到失能下垂会写 board_alignment_hold.json（kind=joint_zero_check）
暂停抓取，本工具 --clear 只在核对通过时解除这一种暂停（其他原因的暂停不动）。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

OUT = ROOT / "calibration_data" / "zero_checks"
MIN_TAGS = 6
MAX_RMS_PX = 3.0          # 正常 1～2 px（10-20 重标定后各观察位 1.0～1.6 px）


def analyse(replay, sample):
    """活动标定下的重投影误差 + 逐个关节单独放开零点的拟合。"""
    from tools.calibration.replay_board_alignment import single_joint_fit

    fits = []
    for joint in range(5):
        offset, rms = single_joint_fit(replay, sample, joint)
        fits.append({"joint": joint + 1, "offset_deg": round(offset, 2), "rms_px": round(rms, 2)})
    best = min(fits, key=lambda row: row["rms_px"])
    ok = sample["tags"] >= MIN_TAGS and sample["model_rms_px"] <= MAX_RMS_PX
    return {"tags": sample["tags"], "pnp_rms_px": round(sample["pnp_rms_px"], 2),
            "model_rms_px": round(sample["model_rms_px"], 2), "joints_deg": np.round(sample["joints"], 3).tolist(),
            "single_joint_fits": fits, "best_single_joint": best, "consistent": bool(ok)}


def clear_hold(report, hold_path):
    """核对通过且当前暂停是“零点核对”这一种时解除（改名留档）；返回说明。"""
    if not hold_path.exists():
        return "没有暂停记录"
    hold = json.loads(hold_path.read_text(encoding="utf-8"))
    if hold.get("kind") != "joint_zero_check":
        return "暂停原因不是零点核对（%s），不解除" % hold.get("reason")
    if not report["consistent"]:
        return "核对未通过，不解除"
    archive = hold_path.with_name("board_alignment_hold.resolved_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
    hold.update(active=False, resolved_by="zero_check", resolved_report=report)
    archive.write_text(json.dumps(hold, ensure_ascii=False, indent=1), encoding="utf-8")
    hold_path.unlink()
    return "已解除（留档 %s）" % archive.name


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--clear", action="store_true", help="核对通过时解除“零点核对”暂停")
    args = parser.parse_args(argv)

    from tools.calibration.board_relocalize import Rig
    from tools.calibration.replay_board_alignment import Replay
    from tools.grasp import auto_grasp as ag

    folder = OUT / time.strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    rig = Rig(args.port)
    error = None
    try:
        rig.prepare()
        image, drift = rig.photo(folder, "zero_check", "joint zero check", raw=True)
    except BaseException as caught:
        error = caught
        raise
    finally:
        rig.close(error)
    replay = Replay()
    sample = replay.sample(Path(image))
    if not sample:
        print("[ZERO] 画面里标签不足，无法核对：请让相机看到标定纸（如主观察位）后重试")
        return 1
    report = dict(analyse(replay, sample), image=Path(image).name, joint_drift_deg=float(drift))
    if args.clear:
        report["clear"] = clear_hold(report, ag.BOARD_ALIGNMENT_HOLD_PATH)
    (folder / "zero_check.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    best = report["best_single_joint"]
    print("[ZERO] 标签 %d，活动标定下重投影 %.2f px（≤ %.1f px 为一致）→ %s" % (
        report["tags"], report["model_rms_px"], MAX_RMS_PX, "一致" if report["consistent"] else "不一致"))
    if not report["consistent"]:
        print("[ZERO] 单关节最能解释：J%d 零点 %+.2f°（剩 %.2f px）；单张照片分不清 J2/J3/J5，"
              "需多姿态核对" % (best["joint"], best["offset_deg"], best["rms_px"]))
    if args.clear:
        print("[ZERO] 暂停：" + report["clear"])
    print("[ZERO] 记录：%s" % (folder / "zero_check.json"))
    return 0 if report["consistent"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
