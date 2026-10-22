#!/usr/bin/env python3
"""断电 / 失能下垂之后的关节零点核对（只读：不动臂、不动夹爪、不写 SD 卡；只报告，不拦截抓取）。

    .venv-workbench/Scripts/python.exe tools/calibration/zero_check.py

在机械臂当前姿态拍一张标定纸（相机须能看到标签，如主观察位），按活动标定（纸面位姿 + 相机模型）把标签角点重投影。
误差 ≤ MAX_RMS_PX 报“一致”；否则逐个放开 J1～J5 的零点单独拟合，报出最能解释误差的关节与偏移量
（单张照片里 J2 / J3 / J5 同为俯仰、彼此相关，要分清请用多姿态 board_relocalize capture）。

背景：10-22 20:25 失能下垂、重新使能后直接开抓，J5 零点跳了 −7.20°（活动标定下 81 px，单放 J5 → 1.45 px），
方块在 12 号格却定位到 46 mm 外。auto_grasp 检测到失能下垂时在日志里提示运行本工具（不暂停抓取）。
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
MIN_TAGS = 4
# 一致 / 不一致的分界。观察位距纸面约 270～310 mm，1 px ≈ 0.55～0.6 mm。标定正确时单张 1～3 px、个别姿态到约 6 px
# （10-20 重标定后各姿态）；零点跳一圈（7.2°）是 75～81 px。8 px ≈ 纸面 5 mm：高于正常、远低于跳变，
# 也在伺服还能吸收的范围内（修正 10 mm，固定偏差约占 4 mm）。
MAX_RMS_PX = 8.0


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


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    args = parser.parse_args(argv)

    from tools.calibration.board_relocalize import Rig
    from tools.calibration.replay_board_alignment import Replay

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
    (folder / "zero_check.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    best = report["best_single_joint"]
    print("[ZERO] 标签 %d，活动标定下重投影 %.2f px（≤ %.1f px 为一致）→ %s" % (
        report["tags"], report["model_rms_px"], MAX_RMS_PX, "一致" if report["consistent"] else "不一致"))
    if not report["consistent"]:
        print("[ZERO] 单关节最能解释：J%d 零点 %+.2f°（剩 %.2f px）；单张照片分不清 J2/J3/J5，"
              "需多姿态核对" % (best["joint"], best["offset_deg"], best["rms_px"]))
    print("[ZERO] 记录：%s" % (folder / "zero_check.json"))
    return 0 if report["consistent"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
