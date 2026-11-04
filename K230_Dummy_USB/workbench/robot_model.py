"""与固件运动学逐项一致的 Dummy V2 URDF，并把仓库 CAD 网格配准上去。

关节链复刻 ``canmv/dummy_kinematics.forward_kinematics``：URDF 的关节值就是
``dc.joint_angles()`` 返回的实际角（换成弧度），所以三维模型、TCP 读数和
固件 FK/IK 在数学上一致，由 ``tests/test_workbench_model.py`` 校验。

CAD 网格来自 dummy-auk 的 ROS2 描述包。七个 STL 都在同一个装配坐标系里导出，
装配姿态对应固件运动学角 ``CAD_REFERENCE_JOINTS_DEG``（上臂竖直、前臂水平）。
每个网格固定在对应的固件连杆上，偏移只在参考姿态求一次。CAD 与固件连杆长度
有 1～2 mm 的差异，只影响外形，不影响 TCP 数值。本模块只做计算，不访问硬件。
"""

from __future__ import annotations

import io
import math
import warnings
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from canmv.dummy_interface import JOINT_LIMITS_DEG
from canmv.dummy_kinematics import ALPHA, HOME_OFFSETS


ROOT = Path(__file__).resolve().parents[1]
MESH_DIR = (ROOT.parent / "dummy-auk" / "dummy-auk" / "ros2" / "dummy_ws" / "src" /
            "dummy-ros2_description" / "meshes")
JOINT_NAMES = tuple("j%d" % index for index in range(1, 7))
# 固件 FK 在第 1、2、3、6 个关节之后沿当前连杆平移（mm，见 dummy_kinematics）。
LINK_VECTORS_MM = {0: (35.0, -109.0, 0.0), 1: (146.0, 0.0, 0.0),
                   2: (-52.0, 0.0, 115.0), 5: (0.0, 0.0, 72.0)}
# CAD 装配姿态下的固件运动学角：上臂竖直、前臂水平、腕部伸直。
CAD_REFERENCE_JOINTS_DEG = (0.0, 0.0, 90.0, 0.0, 0.0, 0.0)
# 抄自 dummy-ros2.xacro 的关节原点与轴（装配坐标系，mm）。只用于配准核对。
_CAD_JOINT_ORIGINS_MM = (
    (-19.225, -0.523, 100.684), (-15.5, 35.0, 28.5), (36.65, 0.0, 146.0),
    (-18.55, -10.0, 52.0), (16.8, 127.0, 0.0), (-18.506, 77.0, -0.106))
_CAD_JOINT_AXES = ((0, 0, -1), (-1, 0, 0), (-1, 0, 0), (0, -1, 0), (-1, 0, 0),
                   (0, -1, 0))
MESH_FILES = ("base_link.stl",) + tuple(
    "link%d_1_1.stl" % index for index in range(1, 7))
# 工具与相机坐标系（2026-10-27 加入 URDF；数值来源与验证状态见 urdf/README.md）。
# 夹爪中心：抓取代码（auto_grasp）写死在法兰外 125 mm、无横向偏移，这里与之一致。
GRIPPER_CENTER_MM = (0.0, 0.0, 125.0)
# 两指实际中线相对上面夹爪中心的偏移（工具坐标系 mm）：10-18 参考帧闭合把方块沿工具 +y
# 推了 5.5 mm（换算为 (0.07, 5.50, 0.16)）；10-21～10-23 新摆放 10 次伺服横向修正同向，
# 中位 3.8 mm（3.4～4.4）。只作为单独的坐标系记录，抓取 / 放置暂不使用，待现场验证。
GRIPPER_MIDLINE_OFFSET_MM = (0.0, 5.5, 0.0)
# URDF 里手指固定在夹住 25 mm 方块的位置（工作台 3D 仍按舵机脉宽画张合）。
URDF_GRIP_GAP_MM = 25.0
# 两种灰度区分底座/连杆，末端法兰用强调色，方便看 J6 自转。
_LINK_RGBA = ((0.30, 0.33, 0.36, 1.0), (0.80, 0.82, 0.84, 1.0),
              (0.86, 0.87, 0.88, 1.0), (0.80, 0.82, 0.84, 1.0),
              (0.86, 0.87, 0.88, 1.0), (0.80, 0.82, 0.84, 1.0),
              (0.93, 0.62, 0.20, 1.0))


def _rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    matrix = np.eye(4)
    matrix[:2, :2] = ((c, -s), (s, c))
    return matrix


def _rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    matrix = np.eye(4)
    matrix[1:3, 1:3] = ((c, -s), (s, c))
    return matrix


def _translation(vector):
    matrix = np.eye(4)
    matrix[:3, 3] = vector
    return matrix


def joint_origins_mm():
    """URDF 每个关节（以及 TCP 固定关节）相对父连杆的原点，单位 mm。

    固件链为 Π Rz(q_i + home_i)·Rx(alpha_i)·T(v_i)。把 Rz(home_i)·Rx(alpha_i)·T(v_i)
    放进下一个关节的原点，URDF 关节值就恰好是固件运动学角 q_i。
    """

    origins = [np.eye(4)]
    for index in range(6):
        origin = _rz(HOME_OFFSETS[index]) @ _rx(ALPHA[index])
        if index in LINK_VECTORS_MM:
            origin = origin @ _translation(LINK_VECTORS_MM[index])
        origins.append(origin)
    return origins  # 6 个关节原点 + TCP


def link_frames_mm(joints_deg):
    """返回 [T_base_link1, ..., T_base_link6, T_base_tcp]（mm）。"""

    if len(joints_deg) != 6:
        raise ValueError("需要 6 个关节角")
    origins = joint_origins_mm()
    frames = []
    current = np.eye(4)
    for index, value in enumerate(joints_deg):
        current = current @ origins[index] @ _rz(math.radians(float(value)))
        frames.append(current)
    frames.append(current @ origins[6])
    return frames


def tool_frames_mm(vision_model=None):
    """URDF 里额外的固定坐标系：[(名称, 父连杆, 相对父连杆的 4x4 位姿 mm)]。

    ``wrist_before_j6`` 即固件 ``T_base_wrist_before_j6``：与 TCP 同原点、姿态只累计到 J5，
    相机挂在它上面（随 J5 转、不随 J6 转）。``vision_model`` 为已接受的视觉标定
    （``vision_calibration_active.json``）时加相机光心坐标系，取 J5 = 标定中心角的安装位姿；
    标定里随 J5 线性变化的小修正不是固定变换，URDF 表达不了，仍由视觉代码按 J5 叠加。
    """

    origins = joint_origins_mm()
    center = np.asarray(GRIPPER_CENTER_MM, float)
    half_gap = URDF_GRIP_GAP_MM / 2.0
    frames = [("wrist_before_j6", "link5", origins[5] @ origins[6]),
              ("gripper_center", "tcp", _translation(center)),
              ("gripper_center_measured", "tcp",
               _translation(center + np.asarray(GRIPPER_MIDLINE_OFFSET_MM, float))),
              ("finger_pad_minus_y", "tcp", _translation(center + (0.0, -half_gap, 0.0))),
              ("finger_pad_plus_y", "tcp", _translation(center + (0.0, half_gap, 0.0)))]
    if vision_model is not None:
        frames.append(("k230_camera_optical", "wrist_before_j6",
                       np.asarray(vision_model["T_wrist_camera_at_j5_60"], float)))
    return frames


def assembly_to_base_mm():
    """CAD 装配坐标系 → 固件 Base 坐标系（mm）。

    装配姿态的手臂朝装配 +Y 伸出，固件参考姿态朝 Base +X，所以绕 Z 转 -90°；
    平移使 J1 轴落在 Base 原点、J2 轴高度为固件的 109 mm。
    """

    transform = _rz(-math.pi / 2.0)
    j1 = np.asarray(_CAD_JOINT_ORIGINS_MM[0])
    j1_in_base = transform[:3, :3] @ j1
    cad_j2_height = j1[2] + _CAD_JOINT_ORIGINS_MM[1][2]
    fw_j2_height = -LINK_VECTORS_MM[0][1]  # Rx(-90°)·(35,-109,0) 的 z 分量
    transform[:3, 3] = (-j1_in_base[0], -j1_in_base[1], fw_j2_height - cad_j2_height)
    return transform


def cad_joint_axes_assembly_mm():
    """装配姿态下 CAD 六个关节轴在装配坐标系中的 (点, 单位方向)。"""

    point = np.zeros(3)
    axes = []
    for origin, axis in zip(_CAD_JOINT_ORIGINS_MM, _CAD_JOINT_AXES):
        point = point + np.asarray(origin, float)
        axes.append((point.copy(), np.asarray(axis, float)))
    return axes


def alignment_report(reference_deg=CAD_REFERENCE_JOINTS_DEG):
    """参考姿态下，固件关节轴与配准后 CAD 关节轴的线距（mm）和夹角（度）。"""

    to_base = assembly_to_base_mm()
    frames = link_frames_mm(reference_deg)
    rows = []
    for index, (point, axis) in enumerate(cad_joint_axes_assembly_mm()):
        cad_point = to_base[:3, :3] @ point + to_base[:3, 3]
        cad_axis = to_base[:3, :3] @ axis
        fw_point = frames[index][:3, 3]
        fw_axis = frames[index][:3, 2]
        offset = cad_point - fw_point
        distance = float(np.linalg.norm(offset - np.dot(offset, fw_axis) * fw_axis))
        angle = math.degrees(math.acos(min(1.0, abs(float(np.dot(cad_axis, fw_axis))))))
        rows.append({"joint": index + 1, "line_distance_mm": distance,
                     "axis_angle_deg": angle})
    return rows


def _pose_xml(transform_mm):
    xyz = transform_mm[:3, 3] / 1000.0
    with warnings.catch_warnings():
        # ±90° 俯仰时 scipy 提示万向锁；返回的 rpy 仍精确表示同一旋转（测试校验）。
        warnings.simplefilter("ignore", UserWarning)
        rpy = Rotation.from_matrix(transform_mm[:3, :3]).as_euler("xyz")
    return '<origin xyz="%.9f %.9f %.9f" rpy="%.9f %.9f %.9f"/>' % (
        tuple(xyz) + tuple(rpy))


def shell_visuals(mesh_dir: Path = MESH_DIR):
    """ROS 描述包的 7 个外壳 STL（无电机/减速器），作为轻量外观。"""

    reference = link_frames_mm(CAD_REFERENCE_JOINTS_DEG)
    to_base = assembly_to_base_mm()
    visuals = {}
    for index, filename in enumerate(MESH_FILES):
        # STL 在装配坐标系：visual = T_base_link(参考)^-1 · T_base_装配。
        origin = to_base if index == 0 else np.linalg.inv(reference[index - 1]) @ to_base
        geometry = '<mesh filename="%s" scale="0.001 0.001 0.001"/>' % (
            (Path(mesh_dir) / filename).as_posix())
        visuals[index] = [(origin, geometry, _LINK_RGBA[index])]
    return visuals


def cad_visuals(manifest_path: Path):
    """``workbench.cad_build`` 生成的分连杆网格（已在连杆坐标系、单位米）。"""

    import json

    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    visuals = {}
    for item in manifest["visuals"]:
        geometry = '<mesh filename="%s"/>' % (Path(manifest_path).parent / item["file"]).as_posix()
        visuals.setdefault(int(item["link"]), []).append(
            (np.eye(4), geometry, tuple(item["rgba"])))
    return visuals


def _with_flange(visuals):
    """没有独立法兰网格时，在 TCP 前 1.5 mm 处补一个法兰盘，便于看出 J6 转动。"""

    if visuals.get(6):
        return visuals
    flange = np.eye(4)
    flange[2, 3] = LINK_VECTORS_MM[5][2] - 1.5
    visuals = dict(visuals)
    visuals[6] = [(flange, '<cylinder radius="0.013" length="0.003"/>', _LINK_RGBA[6])]
    return visuals


def _inertial_xml(mass_kg, com_mm, inertia_kg_m2):
    i = np.asarray(inertia_kg_m2, float)
    return ('<inertial><origin xyz="%.9f %.9f %.9f" rpy="0 0 0"/><mass value="%.9f"/>'
            '<inertia ixx="%.9e" ixy="%.9e" ixz="%.9e" iyy="%.9e" iyz="%.9e" izz="%.9e"/>'
            '</inertial>' % (tuple(np.asarray(com_mm, float) / 1000.0) + (mass_kg,) +
                             (i[0, 0], i[0, 1], i[0, 2], i[1, 1], i[1, 2], i[2, 2])))


def build_urdf_xml(mesh_dir: Path | None = MESH_DIR, visuals=None, frames=(),
                   name="dummy_v2_fw", header=(), inertials=None, collisions=None, extra=()):
    """生成 URDF 文本。

    ``visuals`` 为 {连杆号: [(原点 4x4 mm, geometry XML, rgba)]}；省略时使用
    ``mesh_dir`` 下的外壳 STL，``mesh_dir`` 也为 None 时只有运动学链（测试用）。
    ``frames`` 为 ``tool_frames_mm`` 的结果，各挂一个无外观的连杆和固定关节；
    ``header`` 是写在文件开头的注释行。``inertials`` 为 {连杆号: (质量 kg, 质心 mm,
    绕质心的惯量 kg·m²，连杆坐标轴)}，``collisions`` 为 {连杆号: [(原点 4x4 mm, geometry XML)]}，
    ``extra`` 是放在 ``<robot>`` 里最前面的 XML 行（如 MuJoCo 编译选项）。
    """

    origins = joint_origins_mm()
    if visuals is None and mesh_dir is not None:
        visuals = shell_visuals(mesh_dir)
    link_names = ("base",) + tuple("link%d" % index for index in range(1, 7))
    parts = ['<?xml version="1.0"?>']
    parts.extend("<!-- %s -->" % line for line in header)
    parts.append('<robot name="%s">' % name)
    parts.extend(extra)
    material = 0
    for index, name in enumerate(link_names):
        parts.append('<link name="%s">' % name)
        if index in (inertials or {}):
            parts.append(_inertial_xml(*inertials[index]))
        for origin, geometry in (collisions or {}).get(index, ()):
            parts.append('<collision>%s<geometry>%s</geometry></collision>' % (
                _pose_xml(origin), geometry))
        for origin, geometry, rgba in (visuals or {}).get(index, ()):
            parts.append(
                '<visual>%s<geometry>%s</geometry><material name="m%d"><color '
                'rgba="%.3f %.3f %.3f %.3f"/></material></visual>' % (
                    (_pose_xml(origin), geometry, material) + tuple(rgba)))
            material += 1
        parts.append('</link>')
    parts.append('<link name="tcp"/>')
    for index in range(6):
        lower, upper = JOINT_LIMITS_DEG[index]
        parts.append(
            '<joint name="%s" type="revolute"><parent link="%s"/><child link="%s"/>'
            '%s<axis xyz="0 0 1"/><limit lower="%.9f" upper="%.9f" effort="10" '
            'velocity="3"/></joint>' % (
                JOINT_NAMES[index], link_names[index], link_names[index + 1],
                _pose_xml(origins[index]), math.radians(lower), math.radians(upper)))
    parts.append('<joint name="tcp_fixed" type="fixed"><parent link="link6"/>'
                 '<child link="tcp"/>%s</joint>' % _pose_xml(origins[6]))
    for frame, parent, origin in frames:
        parts.append('<link name="%s"/>' % frame)
        parts.append('<joint name="%s_fixed" type="fixed"><parent link="%s"/>'
                     '<child link="%s"/>%s</joint>' % (frame, parent, frame, _pose_xml(origin)))
    parts.append('</robot>')
    return "\n".join(parts)


SHELL_APPEARANCE = "shell"
ASSETS_DIR = Path(__file__).resolve().parent / "assets"
FLANGE_RADIUS_M = 0.013


def mesh_set(appearance=SHELL_APPEARANCE, lod="high"):
    """渲染用网格集合：[{link, mesh(trimesh，连杆坐标系，米), rgba, metallic, roughness}]。

    ``lod="high"`` 为实际臂（按颜色/材质分组），``lod="ghost"`` 为幽灵臂（每根连杆一个
    低面数网格）。与 ``build_urdf_xml`` 使用同一组连杆坐标系，运动学由
    ``link_frames_mm`` 统一给出。
    """
    import json

    import trimesh

    entries = []
    manifest_path = ASSETS_DIR / appearance / "manifest.json"
    if appearance != SHELL_APPEARANCE and manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        key = "ghost_visuals" if lod == "ghost" and manifest.get("ghost_visuals") else "visuals"
        for item in manifest[key]:
            mesh = trimesh.load(manifest_path.parent / item["file"], process=False)
            entries.append({"link": int(item["link"]), "mesh": mesh,
                            "rgba": tuple(item.get("rgba", (0.8, 0.8, 0.8, 1.0))),
                            "metallic": float(item.get("metallic", 0.1)),
                            "roughness": float(item.get("roughness", 0.5))})
    elif all((MESH_DIR / name).is_file() for name in MESH_FILES):
        for link, visuals in shell_visuals(MESH_DIR).items():
            origin, geometry, rgba = visuals[0]
            mesh = trimesh.load(MESH_DIR / MESH_FILES[link], process=False)
            transform = origin.copy()
            transform[:3, 3] = transform[:3, 3] / 1000.0
            mesh.apply_scale(0.001)
            mesh.apply_transform(transform)
            entries.append({"link": link, "mesh": mesh, "rgba": tuple(rgba),
                            "metallic": 0.1, "roughness": 0.5})
    if entries and not any(item["link"] == 6 for item in entries):
        # 没有独立法兰网格时补一个法兰盘（TCP 前 1.5 mm），便于看出 J6 转动。
        disc = trimesh.creation.cylinder(radius=FLANGE_RADIUS_M, height=0.003, sections=48)
        disc.apply_translation((0.0, 0.0, (LINK_VECTORS_MM[5][2] - 1.5) / 1000.0))
        entries.append({"link": 6, "mesh": disc, "rgba": (0.55, 0.57, 0.6, 1.0),
                        "metallic": 0.85, "roughness": 0.3})
    return entries


def base_frames_m(joints_deg):
    """[T_base_base, T_base_link1, ..., T_base_link6]（米），供渲染层逐连杆摆放。"""

    frames = [np.eye(4)] + [frame.copy() for frame in link_frames_mm(joints_deg)[:6]]
    for frame in frames:
        frame[:3, 3] = frame[:3, 3] / 1000.0
    return frames


def appearance_options():
    """可用外观：{键: 标题}。完整 CAD 外观需先运行 workbench.cad_build。"""

    import json

    options = {}
    for manifest in sorted(ASSETS_DIR.glob("*/manifest.json")):
        try:
            options[manifest.parent.name] = json.loads(
                manifest.read_text(encoding="utf-8"))["title"] + " · 含电机/减速器"
        except (OSError, ValueError, KeyError):
            continue
    if all((MESH_DIR / name).is_file() for name in MESH_FILES):
        options[SHELL_APPEARANCE] = "简化外壳（ROS 描述包）"
    return options


def load_urdf(mesh_dir: Path | None = MESH_DIR, appearance: str = SHELL_APPEARANCE,
              vision_model=None):
    """返回 yourdfpy.URDF（含 ``tool_frames_mm`` 的坐标系）；外观资源缺失时退化为外壳或只有运动学链。"""

    import yourdfpy

    visuals = None
    manifest = ASSETS_DIR / appearance / "manifest.json"
    if appearance != SHELL_APPEARANCE and manifest.is_file():
        visuals = cad_visuals(manifest)
    elif mesh_dir is not None and all((Path(mesh_dir) / name).is_file()
                                      for name in MESH_FILES):
        visuals = shell_visuals(mesh_dir)
    if visuals is not None:
        visuals = _with_flange(visuals)
    xml = build_urdf_xml(None, visuals=visuals, frames=tool_frames_mm(vision_model))
    return yourdfpy.URDF.load(io.StringIO(xml),
                              filename_handler=yourdfpy.filename_handler_null,
                              build_scene_graph=True, load_meshes=visuals is not None)
