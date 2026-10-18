#!/usr/bin/env python3
"""抓取对比实测：主观察位定位补偿开 / 关时，抓起后放回纸面的落点偏差。

    .venv-workbench/Scripts/python.exe tools/servo/grasp_bias_trial.py --bias on --color RED --execute I_UNDERSTAND_MOTION

平行夹爪闭合只会把方块沿“夹紧方向”居中，另一方向的定位误差会留在夹爪里；所以抓起后放回纸面，
比较实际落点与“完美抓取”时的预测落点，就能看出定位误差有多少进了夹爪。
1. 按 --bias 设置 grasp_position_bias.json（试验结束恢复原状态）；
2. 计算放置位：TCP 在目标标签格中心上方、方块底面离纸约 --drop-gap mm（与抓取同姿态）；
3. 调用 grasp override（同一放行门与全部路径/避障/复查检查）：源方块须在源标签格中心；
4. grasp 结束后臂在 resting：检查路径后以 10°/s 回主观察位，视觉定位落点（测量统一加补偿）；
5. 记录 build/servo_align/grasp_trial_<时间>.json：落点 − 预测落点、落点 − 目标格真值。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for path in (ROOT, ROOT / "tools"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from tools.grasp import position_bias as pb  # noqa: E402
from tools.grasp.grasp_planner import load_board_transform, solve_position_ik  # noqa: E402

OUT = ROOT / "build" / "servo_align"
GRASP_TCP_HEIGHT_MM = 28.0       # 与 make_plan 的 grasp_center_height_mm 一致


def tag_center(tag):
    return np.array([15.0 + 38.0 * (tag % 5), 15.0 + 38.0 * (tag // 5)])


def place_joints(dest_xy, drop_gap_mm, seed, board=None):
    board = load_board_transform() if board is None else board
    tcp = (board @ [dest_xy[0], dest_xy[1], -(GRASP_TCP_HEIGHT_MM + drop_gap_mm), 1])[:3]
    return [float(v) for v in solve_position_ik(tcp, seed, [0, 0, 125])["joints_deg"]]


def measure_landing(port, runner, ag, color, board):
    from tools.grasp.cube_localization import fit_cube

    observation = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
    current = np.asarray(ag._stable_joints(port), float)
    profile = json.loads(ag.PROFILE_PATH.read_text(encoding="utf-8"))
    ag._board_clear_path(current, observation, profile, board, 50)
    runner.arm()
    try:
        runner.value("__import__('dummy_controller').robot_enable(True)")
        runner.move(observation, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回主观察位测落点",
                    max_joint_delta_deg=110, max_j2_delta_deg=140, max_j3_delta_deg=140)
    finally:
        runner.lock()
    runner.vision_stopped = False
    runner.start_vision(color)
    try:
        raw = ag._collect(port, color, timeout_ms=8000)
    finally:
        runner.stop_vision()
    if raw is None:
        return None
    fit = fit_cube(raw, raw["geometry"]["joints_deg"], allow_adjacent_tabletop=True)
    measured = np.asarray(fit["board_top_center_mm"][:2]) + pb.DEFAULT["correction_board_mm"]
    return {"uncorrected_xy": fit["board_top_center_mm"][:2], "measured_xy": measured.tolist(),
            "bbox_residual_px": fit["bbox_residual_px"]}


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bias", choices=("on", "off"), required=True)
    parser.add_argument("--color", default="RED")
    parser.add_argument("--source-tag", type=int, default=13)
    parser.add_argument("--dest-tag", type=int, default=18)
    parser.add_argument("--drop-gap", type=float, default=5.0)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default="")
    parser.add_argument("--plan-only", action="store_true", help="只算放置位，不连设备")
    args = parser.parse_args(argv)
    if not args.plan_only and args.execute != "I_UNDERSTAND_MOTION":
        parser.error("会动臂和开合夹爪：须 --execute I_UNDERSTAND_MOTION")
    if not 2.0 <= args.drop_gap <= 10.0:
        parser.error("--drop-gap 须在 2～10 mm")

    from tools.grasp import auto_grasp as ag

    board = load_board_transform()
    dest = tag_center(args.dest_tag)
    seed_xy = dest
    seed_tcp = (board @ [seed_xy[0], seed_xy[1], -(25 + 65), 1])[:3]
    seed = solve_position_ik(seed_tcp, ag.BOARD_OBSERVATION_POSES[0], [0, 0, 125])["joints_deg"]
    place = place_joints(dest, args.drop_gap, seed, board)
    print("放置位（标签 %d 中心 %s 上方，底面离纸约 %.0f mm）：%s" %
          (args.dest_tag, dest.tolist(), args.drop_gap, np.round(place, 3).tolist()))
    if args.plan_only:
        return 0

    ag.require_no_board_alignment_hold()
    ag.require_operator_override_evidence()
    original = pb.load()
    trial = dict(original, enabled=args.bias == "on")
    pb.save(trial)
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "bias": args.bias, "color": args.color.upper(),
              "source_tag": args.source_tag, "source_truth_xy": tag_center(args.source_tag).tolist(),
              "dest_tag": args.dest_tag, "dest_truth_xy": dest.tolist(), "place_joints_deg": place,
              "drop_gap_mm": args.drop_gap, "status": "started"}
    import serial

    port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        grasp = ag.run(args.port, record["color"], execute=True, operator_override=True, approach="direct",
                       place_joints_deg=place, port=port)
        plan = grasp.get("place_plan") or {}
        record.update(grasp_status=grasp.get("status"), grasp_result=grasp.get("result"),
                      grasp_verdict=grasp.get("grasp_verdict"), position_bias=grasp.get("position_bias"),
                      source_fit_xy=grasp["target"]["cube_fit"]["board_top_center_mm"][:2],
                      predicted_landing_xy=plan.get("predicted_cube_center_board_mm", [None, None])[:2])
        runner = ag.GraspRunner(port, emit=print)
        landing = measure_landing(port, runner, ag, record["color"], board)
        record["landing"] = landing
        if landing and record["predicted_landing_xy"][0] is not None:
            m = np.asarray(landing["measured_xy"])
            record["landing_minus_predicted_mm"] = np.round(m - record["predicted_landing_xy"], 2).tolist()
            record["landing_minus_dest_truth_mm"] = np.round(m - dest, 2).tolist()
            record["source_fit_minus_truth_mm"] = np.round(
                np.asarray(record["source_fit_xy"]) - tag_center(args.source_tag), 2).tolist()
        record["status"] = "completed"
    except BaseException as error:
        record.update(status="aborted", error="%s: %s" % (type(error).__name__, error))
        raise
    finally:
        pb.save(original)
        port.close()
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / ("grasp_trial_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        summary = {k: record.get(k) for k in ("bias", "status", "grasp_verdict", "source_fit_minus_truth_mm",
                                              "landing_minus_predicted_mm", "landing_minus_dest_truth_mm")}
        print(json.dumps(summary, ensure_ascii=False))
        print("记录：", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
