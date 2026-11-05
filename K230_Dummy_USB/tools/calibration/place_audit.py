"""放置落点自动验证：不用人量、不用人摆方块。

臂自己把方块在 17 号格和目标格之间来回抓放；每次放完退到能看到纸的姿态，K230 拍几张，**直接用纸上的标签定位方块**
（照片 → 相机在纸面下的位姿 → 投到方块顶面高度），不经过机械臂运动学，所以量到的是真实落点。
几个视角的差异就是这次测量的误差，不靠人判断。每张照片顺便算模型重投影，纸或底座中途动了会被发现。

    量一次（动臂）：place_audit.py survey --execute I_UNDERSTAND_MOTION
    整轮（动臂）：  place_audit.py run --execute I_UNDERSTAND_MOTION
    重算已有照片：  place_audit.py report --session <文件夹>
    中途停过，合并判定：place_audit.py merge <记录文件夹> ...

判定标准在 measure_place_photo.PREDICTIONS，写在测试之前，这里不改。无人看管：任何一步失败就停，臂尽量回休息位。
"""
from __future__ import annotations

import argparse
import itertools
import json
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.calibration import measure_place_photo as mp  # noqa: E402

OUT = ROOT / "build" / "place_audit"
SOURCE_CELL = 17
# 落到各判定格两次；每次中间回 17 号格，抓取位置和 10-18 的试验一样固定。4 号格最远，放在最后，抓不起来也不影响前面
PLACE_SEQUENCE = (17, 12, 17, 12, 17, 22, 17, 22, 17, 4, 17, 4)
VIEWS_PER_SURVEY = 3
VIEWS_PER_LANDING = 2                 # 实拍 8 张视角差 ≤ 0.4 mm，两个视角够用
MIN_CORNERS = 24
MAX_PNP_PX = 1.5                      # 400×240 的小图：门限按照片长边算只有 0.8 px，太紧
MIN_VISIBLE_TAGS = 7                  # 选视角时要求完整可见的标签数（方块自己挡掉一个）
MIN_VIEW_GAP_MM = 15.0                # 两个视角的相机至少隔这么远
NEAR_J1_DEG, NEAR_J2_DEG, NEAR_J5_DEG = (-6, -3, 0, 3, 6), (-5, 0, 5), (-10, -5, 0, 5, 10)
MAX_MODEL_RMS_PX = 8.0                # 同 zero_check：超过就说明纸或底座又动了
MAX_VIEW_SPREAD_MM = 1.5              # 几个视角差这么多，这次测量不可信
FRAME_MARGIN_PX = 12
FINGER_ROW_PX = 150                   # 这一行以下左右两侧是张开的手指，方块不能落在那里
FINGER_LEFT_PX, FINGER_RIGHT_PX = 90, 300
RUN_TIMEOUT_S = 300
K230_EDGE_MM = 25.7                   # 11-05 实拍：看不到侧面的方向量出 25.6～26.1 mm
RESULT_OK = "placed_released_vision_stopped_resting"


class AuditError(RuntimeError):
    """停止整轮验证。"""


# ---------------------------------------------------------------- 量一张照片
def white_gains(image, K, R, t):
    """K230 原始图偏色很重（白纸发青），用标签之间的白纸（纸面坐标已知）定白平衡。"""
    points = [(34.0 + 38.0 * i, 15.0 + 38.0 * j) for i in range(4) for j in range(6)]
    points += [(15.0 + 38.0 * i, 34.0 + 38.0 * j) for i in range(5) for j in range(5)]
    matrix = mp.plane_homography(K, R, t, 0.0)
    samples = []
    for x, y in points:
        pixel = matrix @ (x, y, 1.0)
        u, v = int(round(pixel[0] / pixel[2])), int(round(pixel[1] / pixel[2]))
        if 1 <= u < image.shape[1] - 1 and 1 <= v < image.shape[0] - 1:
            samples.append(image[v - 1:v + 2, u - 1:u + 2].reshape(-1, 3).mean(axis=0))
    if len(samples) < 6:
        raise mp.PhotoError("能看到的白纸太少，定不了白平衡")
    white = np.median(np.asarray(samples), axis=0)
    return 230.0 / np.maximum(white, 1.0)


def chroma(image):
    """Lab 色度：白纸、黑标签都接近 0，只有方块大。"""
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(np.float32)
    return np.hypot(lab[..., 1] - 128.0, lab[..., 2] - 128.0)


def local_shift(world, points, K, R, t, center, radius_mm=65.0):
    """全局位姿在方块附近的残差：周围标签角点按位姿反投回纸面，和它们的真实纸面坐标差多少，方块就挪多少。"""
    near = np.linalg.norm(world[:, :2] - center, axis=1) < radius_mm
    if near.sum() < 8:
        return np.zeros(2)
    to_paper = np.linalg.inv(mp.plane_homography(K, R, t, 0.0))
    mapped = (to_paper @ np.column_stack([points[near], np.ones(near.sum())]).T).T
    return (world[near, :2] - mapped[:, :2] / mapped[:, 2:3]).mean(axis=0)


def measure_frame(path, replay, cube_mm=mp.CUBE_MM, edge_mm=K230_EDGE_MM):
    """一张 K230 照片 → 方块顶面的纸面位置。返回 dict。

    edge_mm：能看到侧面时从对侧量多宽。K230 图小、色度模糊，量出的顶面比 25 mm 宽，用同样口径量出的宽度才抵得掉。"""
    path = Path(path)
    world, pixels = replay.detect(path)
    if world is None or len(world) < MIN_CORNERS:
        raise mp.PhotoError("标签角点不够（%d 个）" % (0 if world is None else len(world)))
    image = mp.read_image(path)
    K = replay.k
    flat = cv2.undistort(image, K, replay.dist)
    points = cv2.undistortPoints(pixels.reshape(-1, 1, 2), K, replay.dist, P=K).reshape(-1, 2)
    _, R, t, rms = mp.solve_pose(world, points, flat.shape, K, MAX_PNP_PX)
    gains = white_gains(flat, K, R, t)
    balanced = np.clip(flat.astype(np.float32) * gains, 0, 255).astype(np.uint8)
    rectified = mp.rectify(balanced, K, R, t, cube_mm)
    strength = chroma(rectified)
    level = max(18.0, .5 * float(np.percentile(strength, 99.8)))
    mask = (strength > level).astype(np.uint8) * 255
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    mask = cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel)
    contour = mp.find_cube_blob(mask)
    edge = mp.refine_edge(rectified, contour, strength=strength)
    camera = -R.T @ t
    center, yaw, size = mp.locate_top(edge, camera[:2], edge_mm)
    center = center + local_shift(world, points, K, R, t, center)
    return {"image": path.name, "center_mm": np.round(center, 2).tolist(), "yaw_deg": round(yaw, 1),
            "size_mm": np.round(size, 2).tolist(), "tags": len(world) // 4, "pnp_px": round(rms, 2),
            "camera_mm": np.round(camera, 0).tolist()}


def combine(views):
    """几个视角合成一次测量：方块边长取最小值（侧面只会让它变大），位置取中位数，差异就是这次的误差。"""
    centers = np.asarray([view["center_mm"] for view in views], float)
    center = np.median(centers, axis=0)
    cell = mp.nearest_cell(center)
    spread = centers.max(axis=0) - centers.min(axis=0)
    return {"cell": cell, "center_mm": np.round(center, 2).tolist(),
            "error_mm": np.round(center - mp.cell_center(cell), 2).tolist(),
            "spread_mm": np.round(spread, 2).tolist(), "views": len(views),
            "size_mm": round(float(min(min(view["size_mm"]) for view in views)), 2)}


def measure_session(folder, replay, cube_mm=mp.CUBE_MM):
    views, failed = [], []
    for path in sorted(Path(folder).glob("*.jpg")):
        try:
            views.append(measure_frame(path, replay, cube_mm))
        except mp.PhotoError as error:
            failed.append({"image": path.name, "reason": str(error)})
    return views, failed


# ---------------------------------------------------------------- 选视角
def candidate_poses():
    from tools.calibration.board_relocalize import CAPTURE_POSES
    from tools.grasp import auto_grasp as ag

    poses = [tuple(float(v) for v in pose) for _, pose in CAPTURE_POSES]
    poses += [tuple(float(v) for v in pose) for pose in ag.BOARD_OBSERVATION_POSES]
    poses = list(dict.fromkeys(poses))
    # 现成姿态对纸的两头（22、4 号格）看得太偏，在它们附近小幅挪一挪；能不能走由 view_clear 查净空
    near = [(p[0] + d1, p[1] + d2, p[2], p[3], p[4] + d5, p[5]) for p in poses
            for d1, d2, d5 in itertools.product(NEAR_J1_DEG, NEAR_J2_DEG, NEAR_J5_DEG)]
    return list(dict.fromkeys(poses + near))


def cube_pixels(pose, center_xy, replay, cube_mm=mp.CUBE_MM):
    """按活动标定预测方块 8 个角在这个姿态的图像位置（只用来选视角，不用于测量）。"""
    from tools.calibration.replay_board_alignment import _camera_transform

    half = cube_mm / 2
    corners = [(center_xy[0] + a * half, center_xy[1] + b * half, z)
               for a in (-1, 1) for b in (-1, 1) for z in (0.0, -cube_mm)]
    T_camera_board = np.linalg.inv(_camera_transform(np.asarray(pose, float), replay.model)) @ replay.T_base_board
    return replay.project(T_camera_board, np.asarray(corners, float))


def pose_sees(pixels):
    u, v = pixels[:, 0], pixels[:, 1]
    if u.min() < FRAME_MARGIN_PX or u.max() > 400 - FRAME_MARGIN_PX:
        return False
    if v.min() < FRAME_MARGIN_PX or v.max() > 240 - FRAME_MARGIN_PX:
        return False
    return v.max() < FINGER_ROW_PX or (u.min() > FINGER_LEFT_PX and u.max() < FINGER_RIGHT_PX)


def visible_tags(pose, center_xy, replay):
    """这个姿态能完整看到几个标签：在画面内、不被手指和方块挡住。"""
    from tools.calibration.replay_board_alignment import _camera_transform

    T_camera_board = np.linalg.inv(_camera_transform(np.asarray(pose, float), replay.model)) @ replay.T_base_board
    count = 0
    for corners in replay.points.values():
        pixels = replay.project(T_camera_board, np.asarray(corners, float))
        inside = (pixels[:, 0].min() > 4 and pixels[:, 0].max() < 396 and pixels[:, 1].min() > 4 and
                  pixels[:, 1].max() < 236)
        fingers = pixels[:, 1].max() > FINGER_ROW_PX and (pixels[:, 0].min() < FINGER_LEFT_PX or
                                                          pixels[:, 0].max() > FINGER_RIGHT_PX)
        covered = np.linalg.norm(np.asarray(corners, float)[:, :2].mean(axis=0) - center_xy) < 30.0
        count += bool(inside and not fingers and not covered)
    return count


def camera_on_paper(pose, replay):
    from tools.calibration.replay_board_alignment import _camera_transform

    return (np.linalg.inv(replay.T_base_board) @ _camera_transform(np.asarray(pose, float), replay.model))[:3, 3]


def view_clear(pose, replay):
    """从休息位和中间点走到这个姿态都过纸面净空（和 Rig.move 动臂前查的是同一个）。"""
    from tools.calibration.board_relocalize import CLEARANCE_MM, SAFE_WAYPOINT
    from tools.grasp import auto_grasp as ag

    profile = ag.require_operator_override_evidence()
    try:
        for start in (ag.RESTING_JOINTS_DEG, SAFE_WAYPOINT):
            ag._board_clear_path(np.asarray(start, float), np.asarray(pose, float), profile, replay.T_base_board,
                                 CLEARANCE_MM)
    except Exception:       # 净空检查不过就换下一个姿态，不是错误
        return False
    return True


def plan_views(center_xy, replay, count=VIEWS_PER_SURVEY):
    """能完整看到方块、不被手指挡、标签够多的姿态里，挑标签最多的几个（定位全靠标签）；相机位置要分开，视角差才有意义。"""
    scored = []
    for pose in candidate_poses():
        pixels = cube_pixels(pose, center_xy, replay)
        if pose_sees(pixels):
            tags = visible_tags(pose, center_xy, replay)
            if tags >= MIN_VISIBLE_TAGS:
                scored.append((-tags, float(np.hypot(pixels[:, 0].mean() - 200, pixels[:, 1].mean() - 100)), pose))
    chosen = []
    for _, _, pose in sorted(scored):
        camera = camera_on_paper(pose, replay)
        if (all(np.linalg.norm(camera - camera_on_paper(other, replay)) >= MIN_VIEW_GAP_MM for other in chosen)
                and view_clear(pose, replay)):
            chosen.append(pose)
            if len(chosen) == count:
                break
    return chosen


# ---------------------------------------------------------------- 动臂
def survey(port, folder, expected_xy, replay, count=VIEWS_PER_SURVEY):
    """臂到几个视角拍纸，回休息位。expected_xy 是方块大概位置，只用来选视角。"""
    from tools.calibration.board_relocalize import SAFE_WAYPOINT, Rig

    views = plan_views(expected_xy, replay, count)
    if not views:
        raise AuditError("没有姿态能完整看到 (%.0f, %.0f) 处的方块" % tuple(expected_xy))
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    rig = Rig(port)
    profile = rig.ag.require_operator_override_evidence()
    board = replay.T_base_board
    rest = rig.ag.RESTING_JOINTS_DEG
    error = None
    drift = []
    try:
        rig.prepare()

        def go(goal, label):
            here = rig.ag._stable_joints(rig.port)
            if np.abs(here - np.asarray(goal, float)).max() > 45.0:
                rig.move(SAFE_WAYPOINT, "量落点中间点", board, profile)
            rig.move(goal, label, board, profile)

        for index, pose in enumerate(views, 1):
            go(pose, "量落点视角 %d" % index)
            image, moved = rig.photo(folder, "view_%d" % index, "place audit view")
            sample = replay.sample(Path(image))
            if sample:
                drift.append(float(sample["model_rms_px"]))
        go(rest, "量落点后回 resting")
    except BaseException as caught:
        error = caught
        raise
    finally:
        rig.close(error)
    return drift


def place_once(port, cell):
    """模式 A 抓起方块放到 cell，和工作台同一条路径（servo_modes grasp），结束时臂在休息位。"""
    command = [sys.executable, str(ROOT / "tools" / "servo" / "servo_modes.py"), "grasp", "--port", port,
               "--color", "BLUE", "--place", str(cell), "--execute", "I_UNDERSTAND_MOTION"]
    started = time.monotonic()
    done = subprocess.run(command, cwd=ROOT, capture_output=True, encoding="utf-8", errors="replace",
                          timeout=RUN_TIMEOUT_S, env=_utf8_env())
    text = done.stdout + done.stderr
    match = re.findall(r"结果：(\S+)", text)
    result = match[-1] if match else "no_result"
    return {"cell": cell, "result": result, "returncode": done.returncode,
            "seconds": round(time.monotonic() - started, 1), "tail": text[-1500:]}


def _utf8_env():
    import os

    return dict(os.environ, PYTHONIOENCODING="utf8", PYTHONUTF8="1")


def return_to_rest(port, replay):
    """失败后尽量回休息位：每段都过净空检查，走不了就停在原地。"""
    from tools.calibration.board_relocalize import SAFE_WAYPOINT, Rig

    rig = Rig(port)
    profile = rig.ag.require_operator_override_evidence()
    error = None
    try:
        rig.prepare()
        here = rig.ag._stable_joints(rig.port)
        rest = rig.ag.RESTING_JOINTS_DEG
        if np.abs(here - rest).max() < .5:
            return "已在休息位"
        if np.abs(here - rest).max() > 45.0:
            rig.move(SAFE_WAYPOINT, "回程中间点", replay.T_base_board, profile)
        rig.move(rest, "验证结束回 resting", replay.T_base_board, profile)
        return "已回休息位"
    except BaseException as caught:
        error = caught
        return "回休息位失败，臂停在原地：%s" % caught
    finally:
        rig.close(error)


# ---------------------------------------------------------------- 流程
def write_log(session, log):
    (session / "audit.json").write_text(json.dumps(log, ensure_ascii=False, indent=1), encoding="utf-8")


def measure_landing(port, session, name, expected_xy, replay, log, count=VIEWS_PER_SURVEY):
    folder = session / name
    drift = survey(port, folder, expected_xy, replay, count)
    views, failed = measure_session(folder, replay)
    if not views:
        raise AuditError("%s：一张都量不了：%s" % (name, failed))
    entry = dict(combine(views), name=name, photos=views, failed=failed, model_rms_px=drift)
    log["measurements"].append(entry)
    write_log(session, log)
    print("[量] %s：%d 号格，落点误差 (%+.2f, %+.2f) mm，视角差 (%.2f, %.2f) mm，%d 个视角，方块 %.1f mm，模型 %s px" % (
        name, entry["cell"], entry["error_mm"][0], entry["error_mm"][1], entry["spread_mm"][0], entry["spread_mm"][1],
        entry["views"], entry["size_mm"], [round(v, 1) for v in drift]), flush=True)
    if drift and max(drift) > MAX_MODEL_RMS_PX:
        raise AuditError("模型重投影 %.1f px 超过 %.0f px：纸或底座又动了，停止" % (max(drift), MAX_MODEL_RMS_PX))
    return entry


def summarize(log):
    rows = []
    for entry in log["measurements"]:
        if entry.get("placed_at") is None or entry["cell"] != entry["placed_at"]:
            continue
        if max(entry["spread_mm"]) <= MAX_VIEW_SPREAD_MM:
            rows.append((entry["cell"], entry["error_mm"][0], entry["error_mm"][1]))
    return rows, mp.judge(rows)


def cmd_survey(args):
    from tools.calibration.replay_board_alignment import Replay

    if args.execute != "I_UNDERSTAND_MOTION":
        print("会动臂：加 --execute I_UNDERSTAND_MOTION")
        return 2
    session = OUT / datetime.now().strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True)
    log = {"time": session.name, "measurements": [], "placements": []}
    measure_landing(args.port, session, "survey", mp.cell_center(args.cell), Replay(), log, args.views)
    print("记录：%s" % session)
    return 0


def cmd_run(args):
    from tools.calibration.replay_board_alignment import Replay

    if args.execute != "I_UNDERSTAND_MOTION":
        print("会动臂：加 --execute I_UNDERSTAND_MOTION")
        return 2
    replay = Replay()
    session = OUT / datetime.now().strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True)
    log = {"time": session.name, "sequence": list(args.cells), "measurements": [], "placements": []}
    stop = None
    try:
        if args.landed_at is not None:
            entry = measure_landing(args.port, session, "00_cell%d" % args.landed_at, mp.cell_center(args.landed_at),
                                    replay, log, VIEWS_PER_LANDING)
            entry["placed_at"] = args.landed_at
            write_log(session, log)
        for index, cell in enumerate(args.cells, 1):
            print("[放] 第 %d/%d 次：放到 %d 号格" % (index, len(args.cells), cell), flush=True)
            placed = place_once(args.port, cell)
            log["placements"].append(placed)
            write_log(session, log)
            print("[放] 结果 %s，%.0f s" % (placed["result"], placed["seconds"]), flush=True)
            if placed["result"] != RESULT_OK:
                raise AuditError("第 %d 次放置没有完成：%s\n%s" % (index, placed["result"], placed["tail"]))
            views = VIEWS_PER_LANDING if cell in mp.PREDICTIONS else 1    # 一个视角连拍带下载要 45 s
            entry = measure_landing(args.port, session, "%02d_cell%d" % (index, cell), mp.cell_center(cell), replay,
                                    log, views)
            entry["placed_at"] = cell
            write_log(session, log)
            if entry["cell"] != cell:
                raise AuditError("方块在 %d 号格，应该在 %d 号格，停止" % (entry["cell"], cell))
    except Exception as error:      # 无人看管：什么错都停下，尽量回休息位
        stop = str(error)
        log["stopped"] = stop
        print("[停] %s" % stop, flush=True)
        log["final_state"] = return_to_rest(args.port, replay)
        print("[停] %s" % log["final_state"], flush=True)
    rows, summary = summarize(log)
    log["summary"], log["rows"] = summary, rows
    write_log(session, log)
    print()
    mp.print_report(rows, summary)
    print("记录：%s" % session)
    return 1 if stop else 0


def merge_sessions(sessions):
    """几次运行（中途停过）的测量合起来判定。"""
    measurements = []
    for session in sessions:
        measurements += json.loads((Path(session) / "audit.json").read_text(encoding="utf-8"))["measurements"]
    return summarize({"measurements": measurements})


def cmd_merge(args):
    rows, summary = merge_sessions(args.sessions)
    mp.print_report(rows, summary)
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "merged.json").write_text(json.dumps({"sessions": args.sessions, "rows": rows, "summary": summary},
                                                ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


def cmd_report(args):
    from tools.calibration.replay_board_alignment import Replay

    replay = Replay()
    views, failed = measure_session(args.session, replay, args.cube_mm)
    for view in views:
        print(view)
    for item in failed:
        print(item)
    if views:
        print(combine(views))
    return 0


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description="放置落点自动验证（K230 看标签量真实落点）")
    sub = parser.add_subparsers(dest="command", required=True)
    item = sub.add_parser("survey")
    item.add_argument("--port", default="COM11")
    item.add_argument("--cell", type=int, default=12, help="方块大概在几号格，只用来选视角")
    item.add_argument("--views", type=int, default=VIEWS_PER_SURVEY, help="拍几个视角")
    item.add_argument("--execute")
    item = sub.add_parser("run")
    item.add_argument("--port", default="COM11")
    item.add_argument("--cells", type=int, nargs="+", default=list(PLACE_SEQUENCE))
    item.add_argument("--landed-at", type=int, help="续跑：方块已经放在这一格，先量它")
    item.add_argument("--execute")
    item = sub.add_parser("report")
    item.add_argument("--session", required=True)
    item.add_argument("--cube-mm", type=float, default=mp.CUBE_MM)
    item = sub.add_parser("merge")
    item.add_argument("sessions", nargs="+")
    args = parser.parse_args(argv)
    return {"survey": cmd_survey, "run": cmd_run, "report": cmd_report, "merge": cmd_merge}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
