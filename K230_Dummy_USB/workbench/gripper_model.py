"""舵机平行连杆夹爪 + K230 开发板的三维模型（工具坐标系，按 2026-10-15 实物照片建模）。

两套 STEP 都没有这只夹爪，这里按照片和已知尺寸参数化建模：
* 已知（标定）：法兰到夹持中心 125 mm、到指尖 140 mm（夹 25 mm 方块时）；K230 相机在
  法兰坐标系 x≈-67 mm（开发板在 -x 一侧），舵机挂在掌板 +x 一侧；
* 照片估计（±5 mm 级别）：掌板约 56×(48~68)×18 mm，舵机约 40×20×22 mm，每侧两根平行
  连杆（四连杆，手指始终平行），连杆长 45 mm，手指内侧白色夹持垫。

坐标：z 沿工具轴（法兰朝外），y 为手指张合方向，x 为掌板法向。单位：生成网格用米，
参数用毫米。四连杆在 y-z 平面内摆动：连杆角 θ=0 时手指竖直、开口 25 mm。
"""

from __future__ import annotations

import math

import numpy as np

LINK_LENGTH_MM = 45.0
# 每侧两根平行连杆在掌板上的转轴 (|y|, z)；手指上的两个铰点与之相差同样的偏移。
PIVOTS_MM = ((28.0, 58.0), (18.0, 50.0))
LINK_LAYER_X_MM = ((9.0, 13.0), (-13.0, -9.0))   # 两根连杆分别贴在掌板两侧
PAD_INNER_MM = 15.5      # 外侧铰点到夹持垫表面的距离（向内）
CLOSED_HALF_GAP_MM = PIVOTS_MM[0][0] - PAD_INNER_MM   # θ=0 时半开口 12.5 mm
FINGER_TIP_Z_MM = 37.0   # 外侧铰点到指尖（沿 z）

LOOKS = {   # rgba, metallic, roughness
    "pla": ((0.055, 0.057, 0.062, 1.0), 0.0, 0.72),
    "pad": ((0.86, 0.87, 0.85, 1.0), 0.0, 0.65),
    "servo": ((0.07, 0.07, 0.08, 1.0), 0.0, 0.45),
    "metal": ((0.62, 0.64, 0.67, 1.0), 0.85, 0.32),
    "pcb": ((0.06, 0.09, 0.11, 1.0), 0.1, 0.5),
    "acrylic": ((0.70, 0.76, 0.80, 1.0), 0.0, 0.15),
    "lens": ((0.02, 0.02, 0.025, 1.0), 0.6, 0.2),
}


def link_angle_deg(gap_mm):
    """夹持垫间隙 → 连杆摆角（度，向外为正）。"""
    gap = 25.0 if gap_mm is None else float(gap_mm)
    ratio = (gap / 2.0 - CLOSED_HALF_GAP_MM) / LINK_LENGTH_MM
    return math.degrees(math.asin(max(-0.95, min(0.95, ratio))))


def _prism(points_yz, x0, x1):
    """凸多边形（y,z，毫米）沿 x 拉伸成棱柱，返回按折角平滑着色的网格（米）。"""
    import trimesh

    points = np.asarray(points_yz, float)
    area = 0.5 * np.sum(points[:, 0] * np.roll(points[:, 1], -1) -
                        np.roll(points[:, 0], -1) * points[:, 1])
    if area < 0:
        points = points[::-1]
    count = len(points)
    vertices = np.vstack([np.column_stack([np.full(count, x0), points]),
                          np.column_stack([np.full(count, x1), points])]) / 1000.0
    faces = []
    for index in range(1, count - 1):
        faces.append((count, count + index, count + index + 1))   # +x 端面
        faces.append((0, index + 1, index))                       # -x 端面
    for index in range(count):
        a, b = index, (index + 1) % count
        faces.append((a, b, count + b))
        faces.append((a, count + b, count + a))
    mesh = trimesh.Trimesh(vertices, np.asarray(faces), process=True)
    return trimesh.graph.smooth_shade(mesh, angle=math.radians(35.0))


def _rounded_rect(y0, y1, z0, z1, radius, segments=6):
    points = []
    corners = ((y1 - radius, z0 + radius, -90.0), (y1 - radius, z1 - radius, 0.0),
               (y0 + radius, z1 - radius, 90.0), (y0 + radius, z0 + radius, 180.0))
    for cy, cz, start in corners:
        for step in range(segments + 1):
            angle = math.radians(start + 90.0 * step / segments)
            points.append((cy + radius * math.cos(angle), cz + radius * math.sin(angle)))
    return points


def _cylinder(radius_mm, length_mm, center_mm, axis):
    import trimesh

    mesh = trimesh.creation.cylinder(radius=radius_mm / 1000.0, height=length_mm / 1000.0,
                                     sections=48)
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    mesh.apply_transform(trimesh.geometry.align_vectors((0.0, 0.0, 1.0), axis))
    mesh.apply_translation(np.asarray(center_mm, float) / 1000.0)
    return mesh


def _box(size_mm, center_mm):
    import trimesh

    mesh = trimesh.creation.box(extents=np.asarray(size_mm, float) / 1000.0)
    mesh.apply_translation(np.asarray(center_mm, float) / 1000.0)
    return mesh


def static_parts(camera_in_tool=None):
    """不随张合运动的零件：[(名称, 网格, 外观键)]。"""
    palm = [(-24.0, 8.0), (24.0, 8.0), (31.0, 30.0), (34.0, 52.0), (32.0, 62.0),
            (26.0, 66.0), (-26.0, 66.0), (-32.0, 62.0), (-34.0, 52.0), (-31.0, 30.0)]
    parts = [
        ("adapter", _cylinder(15.0, 8.0, (0.0, 0.0, 4.0), (0, 0, 1)), "metal"),
        ("palm", _prism(palm, -9.0, 9.0), "pla"),
        # 舵机挂在掌板 +x 一侧（照片侧视图下方），带安装耳。
        ("servo", _box((22.0, 20.0, 40.0), (20.0, 0.0, 38.0)), "servo"),
        ("servo_ears", _box((3.0, 20.0, 54.0), (10.5, 0.0, 38.0)), "servo"),
    ]
    for side in (-1.0, 1.0):
        for (pivot_y, pivot_z), (x0, x1) in zip(PIVOTS_MM, LINK_LAYER_X_MM):
            x = x1 + 0.6 if x0 > 0 else x0 - 0.6
            parts.append(("pin", _cylinder(2.6, 1.6, (x, side * pivot_y, pivot_z), (1, 0, 0)),
                          "metal"))
    if camera_in_tool is not None:
        parts += k230_board_parts(camera_in_tool)
    return parts


def k230_board_parts(camera_in_tool):
    """K230 开发板（示意）：按标定相机位姿摆放，板面法向沿工具 x，镜头朝相机光轴。"""
    camera = np.asarray(camera_in_tool, float)
    center = camera[:3, 3]
    lens_axis = camera[:3, 2]
    board_center = (center[0], center[1], center[2] - 36.0)
    # 安装板（示意）：夹在法兰与夹爪转接件之间，伸到开发板一侧并托住开发板。
    near = -14.0
    far = board_center[0] - 9.0
    return [
        ("k230_mount", _box((near - far, 50.0, 4.0), ((near + far) / 2.0, 0.0, 2.0)), "pla"),
        ("k230_bracket", _box((4.0, 50.0, 26.0), (far + 2.0, 0.0, -9.0)), "pla"),
        ("k230_pcb", _box((2.0, 60.0, 70.0), (board_center[0] + 3.0,) + board_center[1:]),
         "pcb"),
        ("k230_case", _box((3.0, 64.0, 74.0), (board_center[0] - 7.0,) + board_center[1:]),
         "acrylic"),
        ("k230_parts", _box((8.0, 46.0, 52.0), (board_center[0] - 2.0,) + board_center[1:]),
         "pcb"),
        ("k230_lens", _cylinder(6.5, 9.0, center - lens_axis * 2.0, lens_axis), "lens"),
    ]


def link_part(layer):
    """一根连杆（局部坐标：转轴在原点，沿 +z 伸出 LINK_LENGTH_MM）。"""
    x0, x1 = LINK_LAYER_X_MM[layer]
    width = 8.0 if layer == 0 else 7.0
    return _prism(_rounded_rect(-width / 2.0, width / 2.0, -width / 2.0,
                                LINK_LENGTH_MM + width / 2.0, width / 2.0 - 0.01), x0, x1)


def finger_parts(side):
    """手指与夹持垫（局部坐标：原点在外侧铰点，手指始终平行于工具轴）。"""
    s = float(side)
    inner = -PAD_INNER_MM + 3.0     # 指体内表面；3 mm 白色夹持垫再向内
    body = [(inner, -12.0), (3.0, -12.0), (3.0, 18.0), (2.0, 24.0), (-0.5, 29.5),
            (-4.5, 34.0), (-9.0, FINGER_TIP_Z_MM), (inner, FINGER_TIP_Z_MM)]
    pad = [(-PAD_INNER_MM, 4.0), (inner, 4.0), (inner, FINGER_TIP_Z_MM - 1.0),
           (-PAD_INNER_MM, FINGER_TIP_Z_MM - 1.0)]
    mirror = lambda points: [(s * y, z) for y, z in points]
    return [("finger", _prism(mirror(body), -12.0, 12.0), "pla"),
            ("pad", _prism(mirror(pad), -10.0, 10.0), "pad")]


def moving_poses(gap_mm):
    """{(侧, 名称): (wxyz, 位置 m)}：四根连杆绕 x 摆动，两只手指平移。"""
    theta = math.radians(link_angle_deg(gap_mm))
    poses = {}
    for side in (-1, 1):
        angle = -side * theta            # 绕 x 转 angle：+z 转向 side·y
        wxyz = (math.cos(angle / 2.0), math.sin(angle / 2.0), 0.0, 0.0)
        for layer, (pivot_y, pivot_z) in enumerate(PIVOTS_MM):
            poses[(side, "link%d" % layer)] = (wxyz, (0.0, side * pivot_y / 1000.0,
                                                       pivot_z / 1000.0))
        pivot_y, pivot_z = PIVOTS_MM[0]
        end = (side * (pivot_y + LINK_LENGTH_MM * math.sin(theta)),
               pivot_z + LINK_LENGTH_MM * math.cos(theta))
        poses[(side, "finger")] = ((1.0, 0.0, 0.0, 0.0), (0.0, end[0] / 1000.0,
                                                           end[1] / 1000.0))
    return poses


def pad_gap_mm(gap_mm):
    """由连杆角反算的夹持垫间隙（校验 link_angle_deg 的反函数）。"""
    theta = math.radians(link_angle_deg(gap_mm))
    return 2.0 * (PIVOTS_MM[0][0] + LINK_LENGTH_MM * math.sin(theta) - PAD_INNER_MM)


def tip_z_mm(gap_mm):
    theta = math.radians(link_angle_deg(gap_mm))
    return PIVOTS_MM[0][1] + LINK_LENGTH_MM * math.cos(theta) + FINGER_TIP_Z_MM
