"""舵机平行连杆夹爪 + K230 开发板的三维模型（工具坐标系，按 2026-10-15 实物照片建模）。

两套 STEP 都没有这只夹爪，这里按照片和已知尺寸参数化建模：
* 已知（标定）：法兰到夹持中心 125 mm、到指尖 140 mm（夹 25 mm 方块时）；舵机挂在掌板
  +x 一侧。K230 相机装在 J5 结构件的电机上面（随 J5、不随 J6 转），由
  ``k230_camera_parts`` 挂到 J5 输出端连杆上，不属于夹爪；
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
    # CanMV-K230 V3.0 开发板（照片配色）
    "pcb_black": ((0.035, 0.037, 0.04, 1.0), 0.05, 0.55),
    "plastic_black": ((0.05, 0.05, 0.055, 1.0), 0.0, 0.5),
    "gold": ((0.86, 0.66, 0.25, 1.0), 0.9, 0.3),
    "silver": ((0.74, 0.75, 0.77, 1.0), 0.9, 0.28),
    "module_green": ((0.18, 0.52, 0.24, 1.0), 0.05, 0.5),
    "flex_orange": ((0.92, 0.45, 0.10, 1.0), 0.0, 0.5),
    "connector_white": ((0.88, 0.87, 0.84, 1.0), 0.0, 0.6),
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


def static_parts():
    """不随张合运动的零件：[(名称, 网格, 外观键)]。K230 相机不在这里（见 k230_camera_parts）。"""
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
    return parts


def k230_camera_parts(camera_in_link_mm, housing_radius_mm):
    """K230 开发板与镜头（示意），挂在 J5 输出端连杆上（随 J5 转、不随 J6 转）。

    2026-10-15 用户确认：相机装在 J5 结构件的电机上面。抓取用的手眼标定也以
    J6 之前的腕部坐标系为基准，光心在腕部轴线外约 67 mm；这里镜头就画在标定光心，
    板子垂直于光轴、在镜头后面，再用一块支架落到电机壳表面。

    ``camera_in_link_mm``：相机（OpenCV：z 为光轴、y 向下）在该连杆坐标系下的 4x4 位姿；
    ``housing_radius_mm``：从腕部轴线到电机壳表面、朝相机一侧的距离。
    返回连杆坐标系下的 [(名称, 网格(米), 外观键)]。
    """
    camera = np.asarray(camera_in_link_mm, float)
    to_link = camera.copy()
    to_link[:3, 3] = camera[:3, 3] / 1000.0
    parts = []
    for name, mesh, look in canmv_k230_v3_parts():
        mesh.apply_transform(to_link)
        parts.append((name, mesh, look))
    # 支架：在连杆坐标系里从电机壳表面沿“轴线→相机”方向立起，托住板子背面下半部。
    center = camera[:3, 3]
    axis = np.asarray((0.0, 1.0, 0.0))            # 连杆 y = 腕部（J6）轴线
    radial = center - axis * np.dot(center, axis)
    distance = float(np.linalg.norm(radial))
    if distance > housing_radius_mm + 5.0:
        outward = radial / distance
        back = -camera[:3, 2]                       # 光轴反方向 = 板子背面
        start = housing_radius_mm
        end = max(distance - K230_LENS_FROM_TOP_MM - 20.0, start + 4.0)
        length = end - start
        bracket = _box((length, 5.0, 36.0), (0.0, 0.0, 0.0))
        frame = np.eye(4)
        side = np.cross(outward, axis)
        frame[:3, :3] = np.column_stack([outward, axis, side])
        middle = axis * np.dot(center, axis) + outward * (start + length / 2.0)
        frame[:3, 3] = (middle + back * (K230_BOARD_BACK_MM + 2.5)) / 1000.0
        bracket.apply_transform(frame)
        parts.append(("k230_bracket", bracket, "pla"))
    return parts


# CanMV-K230 V3.0（LP4）开发板，按 2026-10-16 用户提供的商品照片估计（±2 mm 级）：
# 板 85×56 mm、黑色阻焊；摄像头模组在上边缘中部（下方橙色软排线），左边 HDMI、网口、
# 音频口，右边两个 USB-C，下边缘 2×20 排针，6 个金色安装孔。
# 板坐标（mm）：原点在板左上角，x 向右、y 向下（与照片一致），元件朝 +z（与镜头同面）。
K230_BOARD_MM = (85.0, 56.0, 1.6)
K230_LENS_XY_MM = (42.0, 4.5)        # 镜头中心在板上的位置
K230_LENS_FROM_TOP_MM = K230_LENS_XY_MM[1]
K230_BOARD_BACK_MM = 7.6             # 光心到板背面的距离（镜头高约 6 mm + 板厚）
K230_HOLES_MM = ((3.0, 2.5), (82.0, 2.5), (19.5, 45.5), (66.0, 45.5), (3.0, 53.5), (82.0, 53.5))


def canmv_k230_v3_parts():
    """CanMV-K230 V3.0 开发板，在相机坐标系（OpenCV：z 光轴、y 向下，原点为光心）下。

    照片里镜头在板的上边缘、板身向下延伸；装到机械臂上时板身正好朝向腕部电机
    （相机坐标 +y 指向腕部轴线），与标定光心离轴约 67 mm、板高 56 mm 吻合。
    """
    width, height, thickness = K230_BOARD_MM
    lens_x, lens_y = K230_LENS_XY_MM
    top = -6.0                                      # 板正面（元件面）在光心后 6 mm

    def at(x, y, z_bottom, size):
        """板坐标 (x, y) 处、从 z_bottom 起高 size[2] 的盒子 → 相机坐标。"""
        sx, sy, sz = size
        return _box(size, (x - lens_x, y - lens_y, z_bottom + sz / 2.0))

    def ring(x, y):
        return _cylinder(2.6, 0.3, (x - lens_x, y - lens_y, top + 0.15), (0, 0, 1))

    parts = [
        ("k230_pcb", _box((width, height, thickness),
                          (width / 2.0 - lens_x, height / 2.0 - lens_y, top - thickness / 2.0)),
         "pcb_black"),
        # 摄像头模组：方形底座 + 镜筒 + 橙色软排线（向下接到 CSI2）
        ("k230_cam_base", at(lens_x, lens_y, top, (8.5, 8.5, 2.5)), "plastic_black"),
        ("k230_cam_barrel", _cylinder(3.6, 3.5, (0.0, 0.0, top + 2.5 + 1.75), (0, 0, 1)),
         "plastic_black"),
        ("k230_lens", _cylinder(2.4, 0.4, (0.0, 0.0, top + 6.2), (0, 0, 1)), "lens"),
        ("k230_flex", at(lens_x, 11.5, top, (6.5, 8.0, 0.3)), "flex_orange"),
        ("k230_csi1", at(23.0, 2.6, top, (15.0, 3.5, 1.5)), "connector_white"),
        ("k230_csi0", at(61.0, 2.6, top, (15.0, 3.5, 1.5)), "connector_white"),
        ("k230_csi2", at(lens_x, 17.0, top, (12.0, 3.0, 1.2)), "plastic_black"),
        # 芯片：K230 SoC、LPDDR4、Wi-Fi 模组（绿）
        ("k230_soc", at(57.0, 27.5, top, (13.0, 13.0, 1.2)), "plastic_black"),
        ("k230_dram", at(42.0, 27.0, top, (11.0, 13.0, 1.0)), "plastic_black"),
        ("k230_wifi", at(29.0, 42.0, top, (12.0, 11.0, 2.0)), "module_green"),
        # 左边：HDMI、网口、音频口（伸出板边约 2 mm）
        ("k230_hdmi", at(3.5, 17.5, top, (11.0, 15.0, 5.5)), "gold"),
        ("k230_rj45", at(5.5, 32.0, top, (15.0, 14.5, 12.5)), "silver"),
        ("k230_audio", _cylinder(3.2, 12.0, (2.0 - lens_x, 44.5 - lens_y, top + 3.2), (1, 0, 0)),
         "gold"),
        # 右边：两个 USB-C；下边缘：2×20 排针
        ("k230_usbc_1", at(82.5, 15.0, top, (7.5, 9.0, 3.2)), "silver"),
        ("k230_usbc_2", at(82.5, 43.0, top, (7.5, 9.0, 3.2)), "silver"),
        ("k230_header", at(54.0, 52.5, top, (51.0, 5.0, 8.5)), "plastic_black"),
        ("k230_header_pins", at(54.0, 52.5, top + 8.5, (49.0, 3.0, 0.6)), "gold"),
    ]
    for index, (x, y) in enumerate(K230_HOLES_MM):
        parts.append(("k230_hole%d" % index, ring(x, y), "gold"))
    return parts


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
