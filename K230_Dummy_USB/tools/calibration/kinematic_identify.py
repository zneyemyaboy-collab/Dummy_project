#!/usr/bin/env python3
"""离线运动学辨识：用历史标定纸照片检验连杆、零点是否偏离名义值（不连设备、不写任何标定文件）。

    .venv-workbench/Scripts/python.exe tools/calibration/kinematic_identify.py compare
    .venv-workbench/Scripts/python.exe tools/calibration/kinematic_identify.py transfer
    .venv-workbench/Scripts/python.exe tools/calibration/kinematic_identify.py fit --model zeros_sag2
    .venv-workbench/Scripts/python.exe tools/calibration/kinematic_identify.py check

一张照片给出“相机相对纸面”的位姿，纸面不动时，同一纸面的多张照片就约束了运动链。
所有照片一起做光束平差，每种候选模型都放开：

- 纸面位姿：每次摆放一组 6 参数（old = 10-20 之前，new = 之后）；
- 相机安装：相对手腕 6 参数；
- J4 / J5 零点：每个上电段一组（它们跳过整圈，只有段内的相对关系可信）；
- 模型本身的候选参数（连杆、零点、减速比、重力下垂、轴线倾斜），见 ``GEOMETRY_TERMS``。

判断一个参数是否真的存在，看：拟合值是否明显大于不确定度（按照片聚类，单张照片里的角点误差高度
相关，不能当独立样本）；按姿态分折的交叉验证；在一个摆放上拟合、搬到另一摆放是否仍然有效
（``transfer``）；以及拟合时完全没用到的数据能否被预测出来（``check``：段零点是否落在 ±7.2°、
纸面是否与 J1 轴垂直、伺服到位时方块的位置、落点实测、手指绕 J6 的转动中心）。

相机只能看到 J5 之后的东西，所以 J1 零点、底座高度（并入纸面）、J5 零点、L_WRIST（并入相机安装）
都不可辨识，这里不放开。

输入都在 ``calibration_data/kinematic_id/``，结果写到 ``build/kinematic_id/``。结论见
``docs/KINEMATIC_IDENTIFICATION.md``。
"""

from __future__ import annotations

import argparse
import json
import pickle
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402

from tools.calibration.dummy_fk import ALPHA_RAD, HOME_OFFSETS_RAD, LINKS_M  # noqa: E402

INPUTS = ROOT / "calibration_data" / "kinematic_id"
MANIFEST = INPUTS / "sessions.json"
OUT = ROOT / "build" / "kinematic_id"
VISION_MODEL = ROOT / "calibration_data" / "results" / "vision_calibration_active.json"
REFERENCE_FRAME = ROOT / "calibration_data" / "results" / "approach_servo_reference.json"
OLD_LAYOUT_MODEL = ROOT / "tests" / "fixtures" / "calibration_layout_20261005" / "vision_calibration_active.json"
J6_PAIR = ROOT / "calibration_data" / "grasp_runs" / "cli" / "corner_projection_check_20261012_083203"

LINKS_MM = {name: value * 1000.0 for name, value in LINKS_M.items()}
REFERENCE_SESSION = "1005"       # 相机安装以这一段的 J4 / J5 零点为准，其余各段相对它
OLD_SESSION, NEW_SESSION = "1014c", "1020"     # 10-18 / 10-21 之后的抓取记录用哪一段的零点
OBSERVATION_DEG = (0.0, -45.0, 150.0, 2.742609, 10.0, 0.0)     # 10-18 主观察位
SAG_FOREARM_SHARE = 0.5          # J2 处小臂重力矩相对大臂的比例（按 URDF 质量估算）
CUBE_TOP_Z, CUBE_CENTER_Z = -25.0, -12.5      # 纸面 +z 朝下

# 候选几何项 → 单位与缩放。缩放让各列量级相近，迭代才稳。
GEOMETRY_TERMS = {
    "d_base": ("mm", 1.0),       # J1 轴到 J2 轴的径向距离
    "l_arm": ("mm", 1.0),        # 大臂
    "l_forearm": ("mm", 1.0),    # 小臂沿轴长度
    "d_elbow": ("mm", 1.0),      # 肘部横向偏距
    "zero2": ("deg", 0.1),
    "zero3": ("deg", 0.1),
    "zero4": ("deg", 0.1),       # 全局 J4 零点（相对相机安装）
    "ratio2": ("%", 0.1),        # 减速比误差：实际转角 = 读数 ×(1+r)，基准 J2=0
    "ratio3": ("%", 0.1),        # 基准 J3=90
    "ratio5": ("%", 0.1),        # 基准 J5=60
    "sag2": ("deg", 0.1),        # 重力下垂：J2 ≈ sag2 ×（sin J2 + 0.5 sin(J2+J3)）
    "sag3": ("deg", 0.1),        # J3 ≈ sag3 × sin(J2+J3)
    "tilt2": ("deg", 0.1),       # J3 轴相对 J2 轴的扭角误差
    "tilt3": ("deg", 0.1),       # J4 轴相对 J3 轴
    "tilt4": ("deg", 0.1),       # J5 轴相对 J4 轴
}

# 候选模型。slope：fixed = 沿用活动标定的“相机外参随 J5 线性变化”，free = 重新拟合，none = 去掉
ZEROS = ("zero2", "zero3", "zero4")
LINKS = ("d_base", "l_arm", "l_forearm", "d_elbow")
MODELS = {
    "active": dict(mount=False, slope="fixed", terms=()),
    "mount_slope": dict(mount=True, slope="free", terms=()),
    "rigid": dict(mount=True, slope="none", terms=()),
    "links": dict(mount=True, slope="none", terms=LINKS),
    "j4": dict(mount=True, slope="none", terms=("zero4",)),
    "j4_j2": dict(mount=True, slope="none", terms=("zero4", "zero2")),
    "zeros": dict(mount=True, slope="none", terms=ZEROS),
    "zeros_sag2": dict(mount=True, slope="none", terms=ZEROS + ("sag2",)),
    "zeros_ratio2": dict(mount=True, slope="none", terms=ZEROS + ("ratio2",)),
    "zeros_arm": dict(mount=True, slope="none", terms=ZEROS + ("l_arm",)),
    "zeros_links": dict(mount=True, slope="none", terms=ZEROS + LINKS),
    "zeros_links_slope": dict(mount=True, slope="free", terms=ZEROS + LINKS),
    "zeros_sag": dict(mount=True, slope="none", terms=ZEROS + ("sag2", "sag3")),
    "zeros_ratios": dict(mount=True, slope="none", terms=ZEROS + ("ratio2", "ratio3", "ratio5")),
    "zeros_tilts": dict(mount=True, slope="none", terms=ZEROS + ("tilt2", "tilt3", "tilt4")),
}
RECOMMENDED = "zeros_ratio2"      # 交叉验证、迁移都最好；名字不代表成因，数据范围内它与下垂分不开
SPREAD_MODELS = ("zeros_ratio2", "zeros_sag2", "zeros_links")      # 拟合一样好、外推不同：用来看模型不确定度


# ---------------------------------------------------------------- 批量运动链
def _rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    out = np.zeros(np.shape(angle) + (3, 3))
    out[..., 0, 0], out[..., 0, 1], out[..., 1, 0], out[..., 1, 1], out[..., 2, 2] = c, -s, s, c, 1.0
    return out


def _rot_x(angle):
    c, s = np.cos(angle), np.sin(angle)
    out = np.zeros(np.shape(angle) + (3, 3))
    out[..., 0, 0], out[..., 1, 1], out[..., 1, 2], out[..., 2, 1], out[..., 2, 2] = 1.0, c, -s, s, c
    return out


def effective_joints(joints_deg, terms):
    """读数 → 实际关节角（度）：减速比、重力下垂、全局零点。"""
    q = np.array(joints_deg, float)
    q[:, 1] += terms.get("ratio2", 0.0) * 0.01 * joints_deg[:, 1]
    q[:, 2] += terms.get("ratio3", 0.0) * 0.01 * (joints_deg[:, 2] - 90.0)
    q[:, 4] += terms.get("ratio5", 0.0) * 0.01 * (joints_deg[:, 4] - 60.0)
    if "sag2" in terms or "sag3" in terms:
        # 大臂与竖直夹角 = J2，小臂与竖直夹角 = J2 + J3（J2=0、J3=90 时小臂水平）；下垂量正比于重力矩
        upper = np.radians(joints_deg[:, 1])
        fore = np.radians(joints_deg[:, 1] + joints_deg[:, 2])
        q[:, 1] += terms.get("sag2", 0.0) * (np.sin(upper) + SAG_FOREARM_SHARE * np.sin(fore))
        q[:, 2] += terms.get("sag3", 0.0) * np.sin(fore)
    q[:, 1] += terms.get("zero2", 0.0)
    q[:, 2] += terms.get("zero3", 0.0)
    q[:, 3] += terms.get("zero4", 0.0)
    return q


def wrist_poses(joints_deg, terms=None):
    """(N, 6) 读数 → (N, 4, 4) ``T_base_wrist_before_j6``。名义参数下与 ``dummy_fk`` 完全一致。"""
    terms = terms or {}
    joints_deg = np.atleast_2d(np.asarray(joints_deg, float))
    q = np.radians(effective_joints(joints_deg, terms)) + HOME_OFFSETS_RAD
    alpha = ALPHA_RAD
    tilt = {index: np.radians(terms.get("tilt%d" % index, 0.0)) for index in (2, 3, 4)}

    r1 = _rot_z(q[:, 0]) @ _rot_x(np.array(alpha[0]))
    r2 = r1 @ _rot_z(q[:, 1]) @ _rot_x(np.array(alpha[1] + tilt[2]))
    r3 = r2 @ _rot_z(q[:, 2]) @ _rot_x(np.array(alpha[2] + tilt[3]))
    r4 = r3 @ _rot_z(q[:, 3]) @ _rot_x(np.array(alpha[3] + tilt[4]))
    r5 = r4 @ _rot_z(q[:, 4]) @ _rot_x(np.array(alpha[4]))

    base = np.array([LINKS_MM["D_BASE"] + terms.get("d_base", 0.0), -LINKS_MM["L_BASE"], 0.0])
    arm = np.array([LINKS_MM["L_ARM"] + terms.get("l_arm", 0.0), 0.0, 0.0])
    elbow = np.array([-(LINKS_MM["D_ELBOW"] + terms.get("d_elbow", 0.0)), 0.0,
                      LINKS_MM["L_FOREARM"] + terms.get("l_forearm", 0.0)])
    wrist = np.array([0.0, 0.0, LINKS_MM["L_WRIST"]])
    position = r1 @ base + r2 @ arm + r3 @ elbow + r5 @ wrist

    out = np.zeros((len(q), 4, 4))
    out[:, :3, :3], out[:, :3, 3], out[:, 3, 3] = r5, position, 1.0
    return out


def pose_delta(vector):
    """(rx, ry, rz 度, x, y, z mm) → 4×4。"""
    out = np.eye(4)
    out[:3, :3] = Rotation.from_rotvec(np.radians(vector[:3])).as_matrix()
    out[:3, 3] = vector[3:6]
    return out


def j5_slope_transforms(joints_deg, camera, slope_delta=None):
    """相机外参随 J5 的线性项 → (N, 4, 4)。"""
    rotation = np.radians(np.asarray(camera["delta_rotation_slope_rotvec_deg"], float))
    translation = np.asarray(camera["delta_translation_slope_mm"], float)
    if slope_delta is not None:
        rotation = rotation + np.radians(slope_delta[:3])
        translation = translation + slope_delta[3:6]
    fraction = (np.asarray(joints_deg, float)[:, 4] - camera["j5_pivot_deg"]) / camera["j5_scale_deg"]
    out = np.tile(np.eye(4), (len(fraction), 1, 1))
    out[:, :3, :3] = Rotation.from_rotvec(fraction[:, None] * rotation).as_matrix()
    out[:, :3, 3] = fraction[:, None] * translation
    return out


def project(points_camera, camera):
    """相机系点 → 像素，与 ``cv2.projectPoints`` 同口径（只有 k1、k2）。"""
    k = camera["k"]
    k1, k2 = camera["dist"][:2]
    x = points_camera[:, 0] / points_camera[:, 2]
    y = points_camera[:, 1] / points_camera[:, 2]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2
    return np.column_stack([k[0, 0] * x * radial + k[0, 2], k[1, 1] * y * radial + k[1, 2]])


# ---------------------------------------------------------------- 数据
@dataclass
class Dataset:
    """所有照片的角点，按图连续排好。"""
    names: list            # 每张图的相对路径
    joints: np.ndarray     # (N, 6) 读数
    session: np.ndarray    # (N,) 上电段序号
    board: np.ndarray      # (N,) 纸面序号
    session_names: list
    board_names: list
    image_of_point: np.ndarray    # (P,)
    object_points: np.ndarray     # (P, 3)
    image_points: np.ndarray      # (P, 2)

    def subset(self, keep):
        keep = np.asarray(keep, bool)
        point_keep = keep[self.image_of_point]
        remap = np.cumsum(keep) - 1
        return Dataset([n for n, k in zip(self.names, keep) if k], self.joints[keep], self.session[keep],
                       self.board[keep], self.session_names, self.board_names,
                       remap[self.image_of_point[point_keep]], self.object_points[point_keep],
                       self.image_points[point_keep])

    def resample(self, picks):
        """按图序号（可重复）重组。"""
        rows = [np.flatnonzero(self.image_of_point == image) for image in picks]
        return Dataset([self.names[i] for i in picks], self.joints[picks], self.session[picks], self.board[picks],
                       self.session_names, self.board_names,
                       np.repeat(np.arange(len(picks)), [len(r) for r in rows]),
                       np.concatenate([self.object_points[r] for r in rows]),
                       np.concatenate([self.image_points[r] for r in rows]))


def load_camera(path=VISION_MODEL):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    data["k"] = np.asarray(data["camera_matrix"], float)
    data["dist"] = np.asarray(data["dist_coeffs"], float)
    data["mount"] = np.asarray(data["T_wrist_camera_at_j5_60"], float)
    return data


def load_dataset(manifest=MANIFEST, cache=OUT / "samples.pkl"):
    manifest = Path(manifest)
    if cache is not None and Path(cache).exists() and \
            Path(cache).stat().st_mtime >= manifest.stat().st_mtime:
        return pickle.loads(Path(cache).read_bytes())
    from tools.calibration.replay_board_alignment import Replay

    replay = Replay()
    sessions = json.loads(manifest.read_text(encoding="utf-8"))["sessions"]
    board_names = sorted({row["board"] for row in sessions}, reverse=True)
    names, joints, session, board, of_point, objects, pixels = [], [], [], [], [], [], []
    for index, row in enumerate(sessions):
        for relative in row["images"]:
            sample = replay.sample(ROOT / "calibration_data" / relative)
            if sample is None:
                raise SystemExit("读不出照片：%s" % relative)
            of_point.append(np.full(len(sample["object_points"]), len(names)))
            names.append(relative)
            joints.append(sample["joints"])
            session.append(index)
            board.append(board_names.index(row["board"]))
            objects.append(sample["object_points"])
            pixels.append(sample["image_points"])
    data = Dataset(names, np.array(joints), np.array(session), np.array(board),
                   [row["name"] for row in sessions], board_names, np.concatenate(of_point),
                   np.concatenate(objects), np.concatenate(pixels))
    if cache is not None:
        Path(cache).parent.mkdir(parents=True, exist_ok=True)
        Path(cache).write_bytes(pickle.dumps(data))
    return data


def initial_boards(data, camera):
    """每个纸面的初值：用活动相机链把各图的 PnP 取平均（old 纸面不在活动标定里）。"""
    import cv2

    boards = {}
    for index in range(len(data.board_names)):
        rotations, origins = [], []
        for image in np.flatnonzero(data.board == index):
            points = data.image_of_point == image
            ok, rvec, tvec = cv2.solvePnP(data.object_points[points], data.image_points[points],
                                          camera["k"], camera["dist"])
            if not ok:
                continue
            camera_board = np.eye(4)
            camera_board[:3, :3], camera_board[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.reshape(3)
            joints = data.joints[image:image + 1]
            chain = wrist_poses(joints)[0] @ camera["mount"] @ j5_slope_transforms(joints, camera)[0]
            implied = chain @ camera_board
            rotations.append(implied[:3, :3])
            origins.append(implied[:3, 3])
        board = np.eye(4)
        board[:3, :3] = Rotation.from_matrix(np.array(rotations)).mean().as_matrix()
        board[:3, 3] = np.median(origins, axis=0)
        boards[index] = board
    return boards


# ---------------------------------------------------------------- 模型
class Model:
    """参数向量 ↔ 各项；``residuals`` 是全部角点的像素误差。"""

    def __init__(self, data, camera, name, boards=None, frozen=None):
        spec = MODELS[name]
        self.data, self.camera, self.name, self.spec = data, camera, name, spec
        self.boards = boards if boards is not None else initial_boards(data, camera)
        self.frozen = dict(frozen or {})      # {"terms": {...}, "mount": 6 维, "slope": 6 维}：搬到另一纸面时用
        self.layout, self.scale = [], []
        pose_axes = list(zip(("rx", "ry", "rz", "x", "y", "z"), (.1, .1, .1, 1., 1., 1.)))

        for index in sorted(set(data.board.tolist())):
            for axis, unit in pose_axes:
                self._add(("board", index, axis), unit)
        present = sorted(set(data.session.tolist()))
        reference = data.session_names.index(REFERENCE_SESSION) if REFERENCE_SESSION in data.session_names else -1
        if reference not in present:
            reference = present[0]
        for index in present:
            if self.frozen or index != reference:
                self._add(("zero_session", index, "J4"), 0.1)
                self._add(("zero_session", index, "J5"), 0.1)
        if not self.frozen:
            if spec["mount"]:
                for axis, unit in pose_axes:
                    self._add(("mount", 0, axis), unit)
            if spec["slope"] == "free":
                for axis, unit in pose_axes:
                    self._add(("slope", 0, axis), unit)
            for term in spec["terms"]:
                self._add(("term", term, ""), GEOMETRY_TERMS[term][1])
        self.scale = np.array(self.scale)
        self.size = len(self.layout)

    def _add(self, label, unit):
        self.layout.append(label)
        self.scale.append(unit)

    def unpack(self, x):
        values = np.asarray(x, float) * self.scale
        board = {index: np.zeros(6) for index in set(self.data.board.tolist())}
        zero = np.zeros((len(self.data.session_names), 2))
        mount, slope = np.zeros(6), np.zeros(6)
        terms = {}
        axes = {"rx": 0, "ry": 1, "rz": 2, "x": 3, "y": 4, "z": 5}
        for (kind, key, axis), value in zip(self.layout, values):
            if kind == "board":
                board[key][axes[axis]] = value
            elif kind == "zero_session":
                zero[key, 0 if axis == "J4" else 1] = value
            elif kind == "mount":
                mount[axes[axis]] = value
            elif kind == "slope":
                slope[axes[axis]] = value
            else:
                terms[key] = float(value)
        if self.frozen:
            mount, slope, terms = self.frozen["mount"], self.frozen["slope"], self.frozen["terms"]
        return board, zero, mount, slope, terms

    def camera_poses(self, joints, session, zero, mount, slope, terms):
        """(N, 4, 4) ``T_base_camera``。"""
        q = np.array(joints, float)
        q[:, 3] += zero[session, 0]
        q[:, 4] += zero[session, 1]
        chain = wrist_poses(q, terms) @ (self.camera["mount"] @ pose_delta(mount))
        if self.spec["slope"] != "none":
            chain = chain @ j5_slope_transforms(q, self.camera, slope)
        return chain

    def residuals(self, x, data=None):
        data = data or self.data
        board, zero, mount, slope, terms = self.unpack(x)
        poses = self.camera_poses(data.joints, data.session, zero, mount, slope, terms)
        boards = np.array([self.boards[b] @ pose_delta(board[b]) for b in data.board])
        camera_board = np.linalg.inv(poses) @ boards
        rotation = camera_board[data.image_of_point, :3, :3]
        offset = camera_board[data.image_of_point, :3, 3]
        points = np.einsum("nij,nj->ni", rotation, data.object_points) + offset
        return (project(points, self.camera) - data.image_points).reshape(-1)

    def fit(self, x0=None, max_nfev=60):
        x0 = np.zeros(self.size) if x0 is None else x0
        return least_squares(self.residuals, x0, method="lm", max_nfev=max_nfev * (self.size + 1))


def rms(values):
    return float(np.sqrt(np.mean(np.square(values)) * 2.0))      # 每个角点 x、y 合起来算


def image_rms(residuals, data):
    pairs = residuals.reshape(-1, 2)
    sums = np.bincount(data.image_of_point, (pairs ** 2).sum(axis=1), minlength=len(data.names))
    counts = np.bincount(data.image_of_point, minlength=len(data.names))
    return np.sqrt(sums / counts)


def cluster_std(model, result):
    """参数不确定度（按照片聚类的三明治估计）：单张照片的角点误差共用同一个关节 / 姿态误差，不独立。"""
    jacobian = result.jac
    pairs = np.repeat(model.data.image_of_point, 2)
    bread = np.linalg.pinv(jacobian.T @ jacobian)
    meat = np.zeros_like(bread)
    for image in range(len(model.data.names)):
        rows = pairs == image
        score = jacobian[rows].T @ result.fun[rows]
        meat += np.outer(score, score)
    count = len(model.data.names)
    covariance = bread @ meat @ bread * (count / max(count - model.size / 3.0, 1.0))
    return np.sqrt(np.clip(np.diag(covariance), 0.0, None)) * model.scale, covariance


def pose_groups(data, digits=1):
    """同一关节读数（四舍五入）的照片算一个姿态；交叉验证按姿态分折。"""
    keys = [tuple(np.round(row / digits).astype(int)) for row in data.joints]
    unique = sorted(set(keys))
    return np.array([unique.index(key) for key in keys]), len(unique)


def cross_validate(data, camera, name, folds=8, seed=7, boards=None):
    """按姿态分折：返回每张图留出时的误差（px）。一段的图不能全被留出，否则那段的零点定不了。"""
    groups, count = pose_groups(data)
    order = np.random.default_rng(seed).permutation(count)
    fold_of_group = np.empty(count, int)
    fold_of_group[order] = np.arange(count) % folds
    fold = fold_of_group[groups]
    held = np.full(len(data.names), np.nan)
    boards = boards if boards is not None else initial_boards(data, camera)
    for index in range(folds):
        test = fold == index
        missing = set(data.session.tolist()) - set(data.session[~test].tolist())
        test = test & ~np.isin(data.session, list(missing))
        train = data.subset(~test)
        model = Model(train, camera, name, boards)
        result = model.fit()
        held_out = data.subset(test)
        held[test] = image_rms(model.residuals(result.x, held_out), held_out)
    return held


# ---------------------------------------------------------------- 拟合好的相机链
class Chain:
    """一条完整的“读数 → 相机 / 手腕位姿 + 纸面”链，用来做拟合之外的预测。"""

    def __init__(self, camera, boards, zero, mount, slope, terms, spec, name):
        self.camera, self.boards, self.zero = camera, boards, zero
        self.mount, self.slope, self.terms, self.spec, self.name = mount, slope, terms, spec, name

    @classmethod
    def from_fit(cls, model, result):
        board, zero, mount, slope, terms = model.unpack(result.x)
        boards = {index: model.boards[index] @ pose_delta(board[index]) for index in board}
        return cls(model.camera, boards, zero, mount, slope, terms, model.spec, model.name)

    @classmethod
    def runtime(cls, data, camera, old_layout=OLD_LAYOUT_MODEL):
        """当时实际运行的链：名义运动学 + 活动相机外参 + 当时的纸面，零点不修。"""
        old = np.asarray(json.loads(Path(old_layout).read_text(encoding="utf-8"))["T_base_board"], float)
        boards = {data.board_names.index("old"): old,
                  data.board_names.index("new"): np.asarray(camera["T_base_board"], float)}
        return cls(camera, boards, np.zeros((len(data.session_names), 2)), np.zeros(6), np.zeros(6), {},
                   MODELS["active"], "runtime")

    def _joints(self, joints, session):
        q = np.array(joints, float).reshape(1, 6)
        q[0, 3] += self.zero[session, 0]
        q[0, 4] += self.zero[session, 1]
        return q

    def wrist(self, joints, session):
        return wrist_poses(self._joints(joints, session), self.terms)[0]

    def wrist_camera(self, joints, session):
        """相机在手腕系里的位姿。"""
        q = self._joints(joints, session)
        mount = self.camera["mount"] @ pose_delta(self.mount)
        if self.spec["slope"] != "none":
            mount = mount @ j5_slope_transforms(q, self.camera, self.slope)[0]
        return mount

    def pose(self, joints, session):
        return self.wrist(joints, session) @ self.wrist_camera(joints, session)

    def pixel(self, joints, session, board, xyz):
        """纸面点 → 像素。"""
        point = np.linalg.inv(self.pose(joints, session)) @ self.boards[board] @ np.r_[xyz, 1.0]
        return project(point[None, :3], self.camera)[0]

    def hit(self, joints, session, board, pixel, z):
        """像素射线与纸面 z 平面的交点（纸面 xy）。"""
        import cv2

        pose = self.pose(joints, session)
        normalized = cv2.undistortPoints(np.asarray(pixel, float).reshape(1, 1, 2), self.camera["k"],
                                         self.camera["dist"]).reshape(2)
        inverse = np.linalg.inv(self.boards[board])
        origin = (inverse @ np.r_[pose[:3, 3], 1.0])[:3]
        direction = inverse[:3, :3] @ pose[:3, :3] @ np.r_[normalized, 1.0]
        return (origin + (z - origin[2]) / direction[2] * direction)[:2]

    def feature(self, joints, session, board, xy, yaw_deg):
        """方块在画面里的闭环特征（左右沿中点 x、上沿 y），口径同 ``approach_servo``。"""
        from tools.servo import approach_servo as servo

        angle = np.radians(yaw_deg)
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        surface = servo._SURFACE
        points = np.c_[surface[:, :2] @ rotation.T + np.asarray(xy, float), surface[:, 2], np.ones(len(surface))]
        local = (np.linalg.inv(self.pose(joints, session)) @ self.boards[board] @ points.T).T[:, :3]
        pixels = project(local, self.camera)
        pixels = pixels[pixels[:, 1] < 240.0]
        return servo.feature([pixels[:, 0].min(), pixels[:, 1].min(), pixels[:, 0].max(), pixels[:, 1].max()])

    def feature_jacobian(self, joints, session, board, xy, yaw_deg):
        out = np.zeros((2, 2))
        for axis in (0, 1):
            step = np.zeros(2)
            step[axis] = 0.5
            out[:, axis] = (self.feature(joints, session, board, xy + step, yaw_deg) -
                            self.feature(joints, session, board, xy - step, yaw_deg))
        return out

    def locate(self, joints, session, board, feature, yaw_deg, start):
        """画面特征 → 方块纸面 xy。"""
        xy = np.array(start, float)
        for _ in range(8):
            error = np.asarray(feature, float) - self.feature(joints, session, board, xy, yaw_deg)
            xy = xy + np.linalg.solve(self.feature_jacobian(joints, session, board, xy, yaw_deg), error)
        return xy


def fit_chain(data, camera, name, boards=None):
    model = Model(data, camera, name, boards)
    return Chain.from_fit(model, model.fit())


# ---------------------------------------------------------------- 拟合之外的检验
def board_plane(chain, board):
    """纸面相对 J1 轴：(倾角 度, 纸面在 J1 轴上的高度 mm)。"""
    transform = chain.boards[board]
    normal = transform[:3, 2]
    height = transform[2, 3] + (normal[0] * transform[0, 3] + normal[1] * transform[1, 3]) / normal[2]
    return float(np.degrees(np.arccos(abs(normal[2])))), float(height)


def cell_center(cell):
    """标签格中心的纸面 xy。"""
    return np.array([15.0 + 38.0 * (cell % 5), 15.0 + 38.0 * (cell // 5)])


def load_reference(path=REFERENCE_FRAME):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return {"joints": np.asarray(data["grasp_joints"], float), "feature": np.asarray(data["feature"], float),
            "yaw_deg": float(data["cube_yaw_deg"]), "xy": np.asarray(data["cube_board_mm"][:2], float)}


def gripped_cube(chain, reference, session, board):
    """10-18 参考帧：夹爪闭合把方块推正后，方块中心在相机系里的位置（相机与夹爪之间是刚性的）。"""
    xy = chain.locate(reference["joints"], session, board, reference["feature"], reference["yaw_deg"], reference["xy"])
    pose = chain.pose(reference["joints"], session)
    center = np.linalg.inv(pose) @ chain.boards[board] @ np.r_[xy, CUBE_CENTER_Z, 1.0]
    return xy, center


def landing(chain, center, joints, session, board):
    """夹着方块到 ``joints`` 松爪：方块中心的纸面 xy（垂直落下）。"""
    return (np.linalg.inv(chain.boards[board]) @ chain.pose(joints, session) @ center)[:2]


def read_back(chain, runtime, xy, session, board, observation=OBSERVATION_DEG):
    """落在 ``xy`` 的方块，当时的相机链从主观察位读出来是多少。"""
    pixel = chain.pixel(observation, session, board, np.r_[xy, CUBE_TOP_Z])
    return runtime.hit(observation, 0, board, pixel, CUBE_TOP_Z)


def predict_trials(chain, runtime, data, reference=None, trials=None):
    """每组放置实测 → 该链预测的“读数 − 目标”（方块被夹到中线后搬过去，再回主观察位看）。"""
    reference = reference or load_reference()
    trials = trials or json.loads((INPUTS / "place_trials.json").read_text(encoding="utf-8"))
    board = data.board_names.index("old")
    session = 0 if chain.name == "runtime" else data.session_names.index(OLD_SESSION)
    _, center = gripped_cube(chain, reference, session, board)
    compensation = np.asarray(trials["compensation_mm"], float)
    rows = []
    for trial in trials["trials"]:
        dest = np.asarray(trial["dest_xy"], float)
        true_xy = landing(chain, center, trial["q_place"], session, board)
        reading = read_back(chain, runtime, true_xy, session, board) + compensation
        measured = np.asarray(trial["landing_minus_dest_mm"], float)
        tool = np.linalg.inv(chain.boards[board]) @ chain.wrist(trial["q_place"], session) @ np.r_[0.0, 0.0, 125.0, 1.0]
        rows.append({"label": trial["label"], "measured_mm": measured.mean(axis=0).tolist(),
                     "measured_spread_mm": np.ptp(measured, axis=0).tolist(),
                     "predicted_mm": (reading - dest).tolist(), "true_mm": (true_xy - dest).tolist(),
                     "tool_point_mm": (tool[:2] - dest).tolist()})
    return rows


def reading_bias(chain, runtime, data, cells=(13, 18, 14, 4, 21, 19, 7)):
    """方块摆在标签格上，当时的相机链从主观察位读偏多少（10-18 真值对比的 7 格，实测 (−1.93, +0.18) mm）。"""
    board = data.board_names.index("old")
    session = data.session_names.index(OLD_SESSION)
    return np.mean([read_back(chain, runtime, cell_center(cell), session, board) - cell_center(cell)
                    for cell in cells], axis=0)


def servo_consistency(chain, data, records=None):
    """伺服到位时方块的位置 vs 主观察位定的位置：相机链对的话两者重合，差值就是低位时的链误差。

    返回 (N, 2)：接近方向、横向 mm。只用 10-23 之前、J5 零点与 ``NEW_SESSION`` 相同的记录。"""
    from tools.servo import approach_servo as servo

    records = records or json.loads((INPUTS / "servo_records.json").read_text(encoding="utf-8"))["records"]
    board = data.board_names.index("new")
    session = 0 if chain.name == "runtime" else data.session_names.index(NEW_SESSION)
    rows = []
    for record in records:
        if not "2026-10-20 22:00" <= record["time"] < "2026-10-23 12:00":
            continue
        xy = chain.hit(record["q_obs"], session, board, record["top_center_pixel"], CUBE_TOP_Z)
        box = record["box"]
        seen = np.array([box[0] + box[2] / 2.0, box[1]], float)
        error = seen - chain.feature(record["q_end"], session, board, xy, record["cube_yaw_deg"])
        jacobian = chain.feature_jacobian(record["q_end"], session, board, xy, record["cube_yaw_deg"])
        shift = np.linalg.solve(jacobian, error)
        approach, lateral = servo.approach_axes(xy, chain.boards[board])
        rows.append((float(shift @ approach), float(shift @ lateral)))
    return np.array(rows)


def track_fingers(first, second, moved_px=12.0):
    """两张只差 J6 的照片：跟踪手指上的点 → (N, 2), (N, 2)。背景不动，靠位移筛掉。"""
    import cv2

    difference = cv2.GaussianBlur(cv2.absdiff(first, second), (3, 3), 0)
    mask = cv2.dilate((difference > 8).astype(np.uint8) * 255, np.ones((15, 15), np.uint8))
    mask[:130, :] = 0
    points = cv2.goodFeaturesToTrack(first, 800, 0.004, 3, mask=mask, blockSize=5)
    start, end = [], []
    for window in (11, 15, 21):
        options = dict(winSize=(window, window), maxLevel=3,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, .005))
        forward, status, _ = cv2.calcOpticalFlowPyrLK(first, second, points, None, **options)
        backward, status_back, _ = cv2.calcOpticalFlowPyrLK(second, first, forward, None, **options)
        good = (status.ravel() == 1) & (status_back.ravel() == 1) & \
            (np.linalg.norm((points - backward).reshape(-1, 2), axis=1) < .4)
        start.append(points.reshape(-1, 2)[good])
        end.append(forward.reshape(-1, 2)[good])
    start, end = np.vstack(start), np.vstack(end)
    keep = np.linalg.norm(end - start, axis=1) > moved_px
    return start[keep], end[keep]


def solve_j6_axis(start, end, angle_deg, wrist_camera, camera, depth_mm=110.0):
    """手指点绕 J6 转 ``angle_deg`` → J6 轴在手腕系的 y（夹紧方向），轴向取手腕 z。

    手指点的深度未知，两张图只定得出相机与手指相对平移的方向，定不出大小：所有解都在手腕 xy 平面里
    一条过相机中心的线上，重投影都一样好。相机在轴后约 67 mm，这条线几乎沿 x，所以把 x 定在名义的 0
    来解 y：x 差 1 mm，y 只差约 0.05 mm。x 本身量不出来。"""
    import cv2

    normalized = cv2.undistortPoints(start.reshape(-1, 1, 2).astype(float), camera["k"], camera["dist"]).reshape(-1, 2)
    inverse = np.linalg.inv(wrist_camera)
    angle = np.radians(angle_deg)
    turn = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])

    def residual(x):
        axis, depth = np.array([0.0, x[0], 0.0]), x[1:]
        in_camera = np.c_[normalized * depth[:, None], depth]
        in_wrist = in_camera @ wrist_camera[:3, :3].T + wrist_camera[:3, 3]
        moved = (in_wrist - axis) @ turn.T + axis
        return (project(moved @ inverse[:3, :3].T + inverse[:3, 3], camera) - end).ravel()

    count = len(start)
    solved = least_squares(residual, np.r_[0.0, np.full(count, depth_mm)], loss="soft_l1",
                           bounds=(np.r_[-40.0, np.full(count, 30.0)], np.r_[40.0, np.full(count, 300.0)]))
    return float(solved.x[0]), solved.x[1:], float(np.sqrt(np.mean(residual(solved.x) ** 2) * 2.0))


def j6_axis_check(chains, camera, rounds=60, seed=3):
    """J6 轴（实测）在各链手腕系 y 上的位置。"""
    import cv2

    first = cv2.imread(str(J6_PAIR / "cornerj6base_0001.jpg"), cv2.IMREAD_GRAYSCALE)
    second = cv2.imread(str(J6_PAIR / "cornerj6plus10_0001.jpg"), cv2.IMREAD_GRAYSCALE)
    joints = [json.loads((J6_PAIR / name).read_text(encoding="utf-8"))["joints_deg"]
              for name in ("cornerj6base_0001.json", "cornerj6plus10_0001.json")]
    start, end = track_fingers(first, second)
    turn = joints[1][5] - joints[0][5]
    rng = np.random.default_rng(seed)
    rows = {}
    for chain in chains:
        mount = chain.wrist_camera(joints[0], 0)
        axis_y, depth, error = solve_j6_axis(start, end, turn, mount, camera)
        picks = [rng.integers(0, len(start), len(start)) for _ in range(rounds)]
        samples = [solve_j6_axis(start[pick], end[pick], turn, mount, camera)[0] for pick in picks]
        rows[chain.name] = {"points": len(start), "axis_y_mm": axis_y, "axis_y_std_mm": float(np.std(samples)),
                            "reprojection_px": error, "depth_mm": float(np.median(depth))}
    return rows


def midline_in_wrist(chain, reference, session, board):
    """夹紧后方块中心在手腕系里的位置：名义上在 J6 轴上。"""
    _, center = gripped_cube(chain, reference, session, board)
    return (chain.wrist_camera(reference["joints"], session) @ center)[:3]


def bootstrap(data, camera, name, rounds, boards, seed=11):
    """段内按照片有放回抽样重拟合：参数、落点预测的分布。"""
    rng = np.random.default_rng(seed)
    runtime = Chain.runtime(data, camera)
    reference = load_reference()
    groups = [np.flatnonzero(data.session == index) for index in sorted(set(data.session.tolist()))]
    terms, predicted = [], []
    for _ in range(rounds):
        resampled = data.resample(np.concatenate([rng.choice(group, len(group)) for group in groups]))
        chain = fit_chain(resampled, camera, name, boards)
        terms.append(chain.terms)
        predicted.append([row["predicted_mm"] for row in predict_trials(chain, runtime, resampled, reference)])
    keys = list(terms[0])
    return keys, np.array([[row[key] for key in keys] for row in terms]), np.array(predicted)


def new_layout_cells(chain, runtime, data, cells=(2, 4, 7, 12, 17, 22, 26)):
    """新摆放下按现行规划（``place_joints_for_board_xy``）放到各格：预测的真实落点 − 目标，纸面和（径向, 横向）两种坐标。"""
    from tools.grasp.auto_grasp import place_joints_for_board_xy
    from tools.servo import approach_servo as servo

    reference = load_reference()
    old, new = data.board_names.index("old"), data.board_names.index("new")
    session_old = data.session_names.index(OLD_SESSION)
    session_new = data.session_names.index(NEW_SESSION)
    _, center = gripped_cube(chain, reference, session_old, old)
    board = runtime.boards[new]
    rows = []
    for cell in cells:
        target = cell_center(cell)
        joints = place_joints_for_board_xy(target)
        error = landing(chain, center, joints, session_new, new) - target
        approach, lateral = servo.approach_axes(target, board)
        rows.append({"cell": cell, "joints_deg": np.round(joints, 2).tolist(), "error_mm": error.tolist(),
                     "approach_lateral_mm": [float(error @ approach), float(error @ lateral)]})
    return rows


# ---------------------------------------------------------------- 命令
def describe(model, result):
    std, _ = cluster_std(model, result)
    rows = []
    for (kind, key, axis), value, sigma in zip(model.layout, result.x * model.scale, std):
        if kind == "term":
            rows.append({"name": key, "unit": GEOMETRY_TERMS[key][0], "value": float(value), "std": float(sigma)})
        elif kind == "zero_session":
            rows.append({"name": "%s %s" % (model.data.session_names[key], axis), "unit": "deg",
                         "value": float(value), "std": float(sigma)})
        elif kind in ("mount", "slope"):
            rows.append({"name": "%s %s" % (kind, axis), "unit": "deg" if axis[0] == "r" else "mm",
                         "value": float(value), "std": float(sigma)})
    return rows


def write_result(name, payload):
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / name).write_text(json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")


def cmd_compare(args):
    data, camera = load_dataset(), load_camera()
    print("照片 %d 张，角点 %d 个，姿态 %d 个，上电段 %s" % (
        len(data.names), len(data.image_points), pose_groups(data)[1], data.session_names))
    boards = initial_boards(data, camera)
    rows = {}
    for name in args.models or list(MODELS):
        model = Model(data, camera, name, boards)
        result = model.fit()
        held = cross_validate(data, camera, name, boards=boards)
        rows[name] = {"params": model.size, "fit_rms_px": rms(result.fun),
                      "worst_image_px": float(image_rms(result.fun, data).max()),
                      "cv_rms_px": float(np.sqrt(np.nanmean(held ** 2))), "cv_worst_px": float(np.nanmax(held))}
        print("%-18s 参数 %2d  拟合 %.2f px  最差图 %5.2f px  交叉验证 %.2f px（最差 %5.2f）" % (
            name, model.size, rows[name]["fit_rms_px"], rows[name]["worst_image_px"], rows[name]["cv_rms_px"],
            rows[name]["cv_worst_px"]))
    write_result("compare.json", rows)
    return 0


def transfer_rows(data, camera, boards, names):
    rows = {}
    for source, target in (("old", "new"), ("new", "old")):
        train = data.subset(data.board == data.board_names.index(source))
        test = data.subset(data.board == data.board_names.index(target))
        rows[source + "->" + target] = {}
        for name in names:
            model = Model(train, camera, name, boards)
            result = model.fit()
            _, _, mount, slope, terms = model.unpack(result.x)
            moved_model = Model(test, camera, name, boards, frozen={"mount": mount, "slope": slope, "terms": terms})
            moved = moved_model.fit()
            rows[source + "->" + target][name] = {
                "train_rms_px": rms(result.fun), "transfer_rms_px": rms(moved.fun),
                "transfer_worst_px": float(image_rms(moved.fun, test).max()), "terms": terms}
    return rows


def cmd_transfer(args):
    data, camera = load_dataset(), load_camera()
    rows = transfer_rows(data, camera, initial_boards(data, camera), args.models or list(MODELS))
    for direction, models in rows.items():
        print("%s（运动学和相机安装冻结，只放开纸面与段零点）" % direction)
        for name, row in models.items():
            print("  %-18s 训练 %.2f px → 迁移 %.2f px（最差图 %.2f） %s" % (
                name, row["train_rms_px"], row["transfer_rms_px"], row["transfer_worst_px"],
                " ".join("%s=%+.2f" % item for item in row["terms"].items())))
    write_result("transfer.json", rows)
    return 0


def cmd_fit(args):
    data, camera = load_dataset(), load_camera()
    model = Model(data, camera, args.model)
    result = model.fit()
    print("%s：拟合 %.2f px，参数 %d 个（* = 超过 3 倍不确定度）" % (args.model, rms(result.fun), model.size))
    for row in describe(model, result):
        print("  %-14s %+8.3f ± %.3f %s%s" % (row["name"], row["value"], row["std"], row["unit"],
                                              "  *" if abs(row["value"]) > 3.0 * row["std"] else ""))
    return 0


def cmd_check(args):
    data, camera = load_dataset(), load_camera()
    boards = initial_boards(data, camera)
    names = ("active", "j4", "j4_j2") + SPREAD_MODELS
    chains = {name: fit_chain(data, camera, name, boards) for name in names}
    runtime = Chain.runtime(data, camera)
    everything = [runtime] + list(chains.values())
    reference = load_reference()
    report = {}

    print("纸面相对 J1 轴（桌面是平的，倾角应接近 0；CAD 底座底面在 Base z ≈ −15.5 mm）")
    report["plane"] = {}
    for chain in everything:
        planes = [board_plane(chain, index) for index in range(len(data.board_names))]
        report["plane"][chain.name] = planes
        print("  %-14s %s" % (chain.name, " | ".join("%s 倾 %.2f° J1 轴处 z %.1f" % (name, *plane)
                                                    for name, plane in zip(data.board_names, planes))))

    print("伺服到位时方块相对主观察位定位的偏差（接近, 横向 mm；新摆放 10-20～10-23，相机链对的话接近 0）")
    report["servo"] = {}
    for chain in everything:
        shift = servo_consistency(chain, data)
        report["servo"][chain.name] = {"count": len(shift), "mean_mm": shift.mean(axis=0).tolist(),
                                       "std_mm": shift.std(axis=0).tolist()}
        print("  %-14s %2d 次  均值 (%+.2f, %+.2f)  标准差 (%.2f, %.2f)" % (
            chain.name, len(shift), *shift.mean(axis=0), *shift.std(axis=0)))

    print("放置落点：读数 − 目标（mm）")
    report["landing"] = {}
    rows = []
    for chain in everything:
        rows = predict_trials(chain, runtime, data, reference)
        report["landing"][chain.name] = rows
        print("  %-14s %s" % (chain.name, " | ".join("%s 预测 (%+.2f, %+.2f)" % (
            row["label"][:5], *row["predicted_mm"]) for row in rows)))
    print("  实测           %s" % " | ".join("%s (%+.2f, %+.2f)，跨度 (%.1f, %.1f)" % (
        row["label"][:5], *row["measured_mm"], *row["measured_spread_mm"]) for row in rows))
    print("放置时名义工具点 (0, 0, 125) 的真实位置 − 目标、方块的真实位置 − 目标（mm，差值就是方块相对名义工具点的偏置）")
    for name in SPREAD_MODELS:
        print("  %-14s %s" % (name, " | ".join("%s 工具点 (%+.2f, %+.2f) 方块 (%+.2f, %+.2f)" % (
            row["label"][:5], *row["tool_point_mm"], *row["true_mm"]) for row in report["landing"][name])))

    print("标签格读数偏差（mm；实测 7 格均值 (−1.93, +0.18)，当时的链读出的方块位置 − 真值）")
    report["reading_bias"] = {}
    for name, chain in chains.items():
        report["reading_bias"][name] = reading_bias(chain, runtime, data).tolist()
        print("  %-14s (%+.2f, %+.2f)" % (name, *report["reading_bias"][name]))

    print("夹紧后方块中心在手腕系（名义在 J6 轴上）与 J6 轴实测（手指绕 J6 转 10°）")
    session = data.session_names.index(OLD_SESSION)
    old = data.board_names.index("old")
    axes = j6_axis_check(everything, camera, rounds=args.rounds)
    report["midline"] = {}
    for chain in everything:
        centre = midline_in_wrist(chain, reference, 0 if chain is runtime else session, old)
        axis = axes[chain.name]
        report["midline"][chain.name] = {"cube_center_wrist_mm": centre.tolist(), **axis}
        print("  %-14s 方块 (%+.2f, %+.2f, %.1f)  J6 轴 y %+.2f ± %.2f（%d 点，%.2f px）→ 中线离 J6 轴 %+.2f mm" % (
            chain.name, *centre, axis["axis_y_mm"], axis["axis_y_std_mm"], axis["points"], axis["reprojection_px"],
            centre[1] - axis["axis_y_mm"]))

    print("新摆放按现行规划放到各格，预测真实落点 − 目标（mm）")
    report["new_layout"] = {}
    for name in SPREAD_MODELS:
        cells = new_layout_cells(chains[name], runtime, data)
        report["new_layout"][name] = cells
        print("  %-14s 纸面 %s" % (name, " ".join("%d:(%+.1f,%+.1f)" % (row["cell"], *row["error_mm"]) for row in cells)))
        print("  %-14s 径向,横向 %s" % ("", " ".join("%d:(%+.1f,%+.1f)" % (row["cell"], *row["approach_lateral_mm"])
                                                  for row in cells)))

    print("自助法（%d 轮，段内按照片重抽样）：%s" % (args.bootstrap, RECOMMENDED))
    keys, values, predicted = bootstrap(data, camera, RECOMMENDED, args.bootstrap, boards)
    report["bootstrap"] = {"terms": {key: np.percentile(values[:, i], (2.5, 50, 97.5)).tolist()
                                     for i, key in enumerate(keys)},
                           "landing_mm": np.percentile(predicted, (2.5, 50, 97.5), axis=0).tolist()}
    for key, (low, middle, high) in report["bootstrap"]["terms"].items():
        print("  %-8s %+.3f（95%% 区间 %+.3f ～ %+.3f）" % (key, middle, low, high))
    for index, row in enumerate(rows):
        low, middle, high = np.percentile(predicted[:, index, :], (2.5, 50, 97.5), axis=0)
        print("  %s 预测 (%+.2f, %+.2f)，95%% 区间 x %+.2f～%+.2f、y %+.2f～%+.2f" % (
            row["label"][:5], *middle, low[0], high[0], low[1], high[1]))
    write_result("check.json", report)
    return 0


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("compare", "transfer"):
        item = sub.add_parser(name)
        item.add_argument("--models", nargs="*", choices=list(MODELS))
    item = sub.add_parser("fit")
    item.add_argument("--model", choices=list(MODELS), default=RECOMMENDED)
    item = sub.add_parser("check")
    item.add_argument("--bootstrap", type=int, default=200)
    item.add_argument("--rounds", type=int, default=60, help="J6 轴自助法轮数")
    args = parser.parse_args(argv)
    return {"compare": cmd_compare, "transfer": cmd_transfer, "fit": cmd_fit, "check": cmd_check}[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
