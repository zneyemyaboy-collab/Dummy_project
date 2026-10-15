"""数字孪生 3D 场景：实际机械臂、幽灵臂（目标/规划预演）、标定纸、相机视锥与夹爪。

场景单位为米，世界坐标系就是固件 Base 坐标系（+Z 向上）。所有位姿都由
``robot_model``（固件 FK）和 ``calibration_data/results`` 中已接受的标定结果
计算，不另行假设几何。

渲染约定（2026-10-15 修复“抓取时模型短暂消失”后确立）：
* 场景对象只在启动或切换外观时创建/删除；运行期间只改位姿、颜色和可见性。
* 实际臂永远显示**最后一次有效的实测姿态**；反馈过期只加标注，不隐藏模型。
* 实际臂与幽灵臂是两个独立的 ``RobotRig`` 实例，互不共享节点或状态。
* 非有限的关节角在这里被拒绝（抛 ValueError），不会写进场景。
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np
import viser
import viser.transforms as vtf

from canmv.dummy_kinematics import forward_kinematics
from workbench import robot_model


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "calibration_data" / "results"
VISION_MODEL_PATH = RESULTS / "vision_calibration_active.json"
GRIPPER_TCP_PATH = RESULTS / "gripper_tcp_active.json"
BOARD_CONFIG_PATH = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.json"
BOARD_IMAGE_PATH = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.png"
TRAIL_SECONDS = 20.0
CUBE_SIZE_M = 0.025
# 幽灵臂样式：(RGB, 不透明度)。手动目标为蓝；规划预演为青绿；失败为红。
GHOST_STYLES = {
    "manual": ((77, 158, 255), 0.28),
    "preview": ((38, 214, 170), 0.36),
    "executing": ((38, 214, 170), 0.26),
    "failed": ((240, 82, 72), 0.34),
}
CUBE_COLORS = {"RED": (220, 60, 50), "BLUE": (60, 120, 230), "GREEN": (60, 190, 90),
               "YELLOW": (235, 200, 40), "SKIN": (230, 175, 140)}
# 夹爪示意几何（工具坐标系 = 固件 TCP/法兰，mm）。实测：法兰→夹持中心 125 mm、
# 指尖超出夹持中心约 15 mm；主体尺寸与开口为估计（无夹爪 CAD）。
GRIPPER_CENTER_MM = 125.0
FINGER_TIP_MM = 140.0
FINGER_LENGTH_MM = 45.0
FINGER_SECTION_MM = (8.0, 6.0)
BODY_CENTER_MM = (10.0, 0.0, 62.0)
BODY_SIZE_MM = (46.0, 38.0, 64.0)
ADAPTER = (14.0, 8.0)            # 半径、厚度
# 脉宽 → 两指内侧间隙（mm）：1100 µs 夹住 25 mm 方块、1300 µs 约 45～50 mm 为实测，
# 700 µs 视为闭合；其余线性外推并截断在 60 mm（未标定）。
GAP_POINTS = ((700.0, 0.0), (1100.0, 25.0), (1300.0, 47.0), (1400.0, 58.0))
GAP_MAX_MM = 60.0


def _load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _pose(matrix_mm):
    """4x4（mm）→ viser 的 (wxyz, position[m])。"""
    matrix = np.asarray(matrix_mm, float)
    return (vtf.SO3.from_matrix(matrix[:3, :3]).wxyz, matrix[:3, 3] / 1000.0)


def finite_joints(joints_deg):
    values = np.asarray(joints_deg, float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("关节角必须是 6 个有限数值：%r" % (joints_deg,))
    return values


def gripper_gap_mm(pulse_us):
    """估算两指内侧间隙；None 表示未知（PWM 未初始化）。"""
    if pulse_us is None:
        return None
    pulse = float(pulse_us)
    points = GAP_POINTS
    if pulse <= points[0][0]:
        return 0.0
    for (p0, g0), (p1, g1) in zip(points, points[1:]):
        if pulse <= p1:
            return g0 + (g1 - g0) * (pulse - p0) / (p1 - p0)
    return GAP_MAX_MM


def load_calibration():
    """读取标定结果；缺失的项为 None，界面会注明。"""

    vision = _load_json(VISION_MODEL_PATH)
    gripper = _load_json(GRIPPER_TCP_PATH)
    board = _load_json(BOARD_CONFIG_PATH)
    offset = (gripper or {}).get("gripper_tcp_offset_tool_mm") or [0.0, 0.0, GRIPPER_CENTER_MM]
    return {
        "vision_model": vision,
        "T_base_board": None if vision is None else np.asarray(vision["T_base_board"], float),
        "gripper_offset_mm": np.asarray(offset, float),
        "gripper_status": (gripper or {}).get("status", "missing"),
        "board": (board or {}).get("board"),
    }


def board_texture(config):
    """从打印用 PNG 裁出标签区域（板坐标原点 = ID0 外角，x 右 y 下）。"""

    try:
        import cv2
    except ImportError:
        return None
    image = cv2.imread(str(BOARD_IMAGE_PATH), cv2.IMREAD_COLOR)
    if image is None or config is None:
        return None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    ys, xs = np.nonzero(gray < 128)
    if xs.size == 0:
        return None
    px_per_mm = (xs.max() + 1 - xs.min()) / float(config["board_width_mm"])
    left, top = int(xs.min()), int(ys.min())
    height = int(round(float(config["board_height_mm"]) * px_per_mm))
    crop = image[top:top + height, left:xs.max() + 1]
    # 4 px/mm 足够看清标签，又不让每个浏览器连接传几 MB。
    size = (int(round(config["board_width_mm"] * 4)), int(round(config["board_height_mm"] * 4)))
    crop = cv2.resize(crop, size, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)


PREFERRED_APPEARANCES = ("dummy_v2b", "dummy_v164", robot_model.SHELL_APPEARANCE)


def default_appearance():
    options = robot_model.appearance_options()
    return next((key for key in PREFERRED_APPEARANCES if key in options),
                robot_model.SHELL_APPEARANCE)


def _gradient_background(height=256):
    top, bottom = np.array([40, 46, 54], float), np.array([13, 15, 18], float)
    ramp = np.linspace(0.0, 1.0, height)[:, None]
    column = (top * (1 - ramp) + bottom * ramp).astype(np.uint8)
    return np.repeat(column[:, None, :], 4, axis=1)


def camera_pose_mm(joints_deg, vision_model):
    """K230 相机在 Base 下的位姿（OpenCV 约定），与抓取定位用同一模型。"""

    from tools.grasp.cube_localization import _camera_transform
    return _camera_transform(np.asarray(joints_deg, float), vision_model)


def srgb_to_linear(value):
    """glTF 的 baseColorFactor 是线性色彩空间；STEP/配色里的颜色是 sRGB。"""
    value = float(value)
    return value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4


def _pbr_mesh(entry):
    import trimesh

    mesh = entry["mesh"].copy()
    rgb = [srgb_to_linear(c) for c in entry["rgba"][:3]]
    rgba = [int(round(c * 255)) for c in rgb] + [int(round(entry["rgba"][3] * 255))]
    mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
        baseColorFactor=rgba, metallicFactor=entry["metallic"],
        roughnessFactor=entry["roughness"]))
    return mesh


def _box_mesh(size_mm, center_mm):
    import trimesh

    box = trimesh.creation.box(extents=np.asarray(size_mm, float) / 1000.0)
    box.apply_translation(np.asarray(center_mm, float) / 1000.0)
    return box


class RobotRig:
    """一台机械臂的渲染实例：7 个连杆节点 + 网格 + 示意夹爪。

    只在构造/``remove`` 时增删场景节点；``set_joints`` 只改连杆节点位姿。
    """

    def __init__(self, server, root, appearance, *, ghost=False):
        self.server = server
        self.root = root
        self.ghost = ghost
        self.root_frame = server.scene.add_frame(root, show_axes=False)
        self.links = [server.scene.add_frame("%s/link%d" % (root, index), show_axes=False)
                      for index in range(7)]
        self.meshes = []
        style_rgb, style_opacity = GHOST_STYLES["manual"]
        for number, entry in enumerate(robot_model.mesh_set(appearance,
                                                            "ghost" if ghost else "high")):
            name = "%s/link%d/mesh%02d" % (root, entry["link"], number)
            if ghost:
                mesh = entry["mesh"]
                handle = server.scene.add_mesh_simple(
                    name, mesh.vertices.astype(np.float32), mesh.faces.astype(np.uint32),
                    color=style_rgb, opacity=style_opacity, cast_shadow=False,
                    receive_shadow=False)
            else:
                handle = server.scene.add_mesh_trimesh(name, _pbr_mesh(entry),
                                                       cast_shadow=True, receive_shadow=True)
            self.meshes.append(handle)
        self._add_gripper()
        self.joints = None

    # 夹爪（示意）挂在 link6 下，随 J6 转动；手指位置随开口更新。
    def _add_gripper(self):
        tcp = np.asarray(robot_model.LINK_VECTORS_MM[5], float)  # link6 → 法兰
        parent = "%s/link6/gripper" % self.root
        self.gripper = self.server.scene.add_frame(parent, show_axes=False,
                                                   position=tcp / 1000.0)
        parts = [("adapter", None), ("body", _box_mesh(BODY_SIZE_MM, BODY_CENTER_MM))]
        import trimesh

        adapter = trimesh.creation.cylinder(radius=ADAPTER[0] / 1000.0,
                                            height=ADAPTER[1] / 1000.0, sections=40)
        adapter.apply_translation((0.0, 0.0, ADAPTER[1] / 2000.0))
        parts[0] = ("adapter", adapter)
        finger = _box_mesh((FINGER_SECTION_MM[0], FINGER_SECTION_MM[1], FINGER_LENGTH_MM),
                           (0.0, 0.0, FINGER_TIP_MM - FINGER_LENGTH_MM / 2.0))
        self.fingers = []
        handles = []
        if self.ghost:
            rgb, opacity = GHOST_STYLES["manual"]
            for label, mesh in parts:
                handles.append(self.server.scene.add_mesh_simple(
                    "%s/%s" % (parent, label), mesh.vertices.astype(np.float32),
                    mesh.faces.astype(np.uint32), color=rgb, opacity=opacity,
                    cast_shadow=False, receive_shadow=False))
            for side in (-1, 1):
                handle = self.server.scene.add_mesh_simple(
                    "%s/finger%+d" % (parent, side), finger.vertices.astype(np.float32),
                    finger.faces.astype(np.uint32), color=rgb, opacity=opacity,
                    cast_shadow=False, receive_shadow=False)
                self.fingers.append((side, handle))
                handles.append(handle)
        else:
            looks = {"adapter": ((0.30, 0.31, 0.33, 1.0), 0.8, 0.35),
                     "body": ((0.16, 0.17, 0.19, 1.0), 0.0, 0.6)}
            for label, mesh in parts:
                rgba, metallic, roughness = looks[label]
                handles.append(self.server.scene.add_mesh_trimesh(
                    "%s/%s" % (parent, label), _pbr_mesh({"mesh": mesh, "rgba": rgba,
                                                          "metallic": metallic,
                                                          "roughness": roughness})))
            for side in (-1, 1):
                handle = self.server.scene.add_mesh_trimesh(
                    "%s/finger%+d" % (parent, side),
                    _pbr_mesh({"mesh": finger, "rgba": (0.70, 0.72, 0.75, 1.0),
                               "metallic": 0.85, "roughness": 0.3}))
                self.fingers.append((side, handle))
                handles.append(handle)
        self.meshes.extend(handles)
        self.set_gripper_gap(None)

    def set_gripper_gap(self, gap_mm):
        """两指内侧间隙（mm）；未知时按夹 25 mm 方块的位置画。"""
        gap = 25.0 if gap_mm is None else float(gap_mm)
        offset = (gap / 2.0 + FINGER_SECTION_MM[1] / 2.0) / 1000.0
        for side, handle in self.fingers:
            handle.position = (0.0, side * offset, 0.0)

    def set_joints(self, joints_deg):
        joints = finite_joints(joints_deg)
        frames = robot_model.base_frames_m(joints)
        with self.server.atomic():
            for handle, frame in zip(self.links, frames):
                handle.wxyz = vtf.SO3.from_matrix(frame[:3, :3]).wxyz
                handle.position = frame[:3, 3]
        self.joints = joints

    def set_style(self, style):
        if not self.ghost:
            return
        rgb, opacity = GHOST_STYLES[style]
        for handle in self.meshes:
            handle.color = rgb
            handle.opacity = opacity

    @property
    def visible(self):
        return self.root_frame.visible

    @visible.setter
    def visible(self, value):
        self.root_frame.visible = bool(value)

    def remove(self):
        self.root_frame.remove()


class TwinScene:
    def __init__(self, server: viser.ViserServer, calibration=None, appearance=None):
        self.server = server
        self.cal = calibration if calibration is not None else load_calibration()
        scene = server.scene
        scene.set_up_direction("+z")
        # 工作室环境光 + 默认主光投影：金属件有反光层次，机械臂在桌面上有阴影。
        scene.configure_environment_map("studio", environment_intensity=0.8)
        scene.configure_default_lights(enabled=True, cast_shadow=True)
        scene.set_background_image(_gradient_background(), format="png")
        scene.add_frame("/base_axes", axes_length=0.05, axes_radius=0.002,
                        origin_radius=0.003)
        self._add_board()

        self.appearance = appearance or default_appearance()
        self.table = None
        self.actual = None
        self.ghost = None
        self.current_deg = None
        self.ghost_deg = None
        self.ghost_visible = False
        self.ghost_style = "manual"
        self.gripper_gap = None
        self.layers = {"gripper": True, "camera": True}
        self.set_appearance(self.appearance)

        self.tcp_frame = scene.add_frame("/tcp_actual", axes_length=0.03,
                                         axes_radius=0.0015, origin_radius=0.0025)
        self.gripper_point = scene.add_icosphere("/gripper_center", radius=0.004,
                                                 color=(237, 158, 51))
        self.camera = None
        model = self.cal["vision_model"]
        if model is not None:
            k = np.asarray(model["camera_matrix"], float)
            width, height = model["image"]["width"], model["image"]["height"]
            fov = 2.0 * math.atan(height / 2.0 / k[1, 1])
            self.camera = scene.add_camera_frustum(
                "/camera", fov=fov, aspect=width / float(height), scale=0.06,
                thickness=0.0012, color=(90, 200, 220))
        # 收到第一个实测姿态之前，实际臂及其附属元素（TCP、夹爪中心、相机）都不显示，
        # 不用默认姿态冒充实测；同时由 app 标注“尚无实测反馈”。
        for handle in self._measured_handles():
            handle.visible = False
        # 状态标注、规划路径、目标方块：创建一次，运行中只改内容/可见性。
        self.status_label = scene.add_label("/status_label", " ", position=(0.0, 0.0, 0.44),
                                            visible=False)
        self.plan_path = scene.add_line_segments(
            "/plan/path", points=np.zeros((1, 2, 3)), colors=GHOST_STYLES["preview"][0],
            thickness=2.5, thickness_units="screen", visible=False)
        self.plan_label = scene.add_label("/plan/label", " ", visible=False)
        self.target_cube = scene.add_box("/plan/cube", dimensions=(CUBE_SIZE_M,) * 3,
                                         color=(60, 120, 230), opacity=0.55, visible=False)
        self.target_label = scene.add_label("/plan/cube/label", " ",
                                            position=(0.0, 0.0, 0.03), visible=False)
        self.trail = deque()
        self.trail_handle = None
        self.observation_handles = []

    def set_appearance(self, key):
        """切换外观（完整 CAD / 简化外壳）；不影响运动学。只在这里重建网格。"""
        for rig in (self.actual, self.ghost):
            if rig is not None:
                rig.remove()
        self.actual = RobotRig(self.server, "/robot", key)
        self.ghost = RobotRig(self.server, "/ghost", key, ghost=True)
        self.appearance = key
        self.actual.visible = self.current_deg is not None
        if self.current_deg is not None:
            self.actual.set_joints(self.current_deg)
        self.actual.set_gripper_gap(self.gripper_gap)
        self.ghost.visible = self.ghost_visible
        self.ghost.set_style(self.ghost_style)
        if self.ghost_deg is not None:
            self.ghost.set_joints(self.ghost_deg)
        # 桌面网格放在当前外观的底座底面（底座网格的最低点），与标定纸相互独立。
        base_entries = [entry for entry in robot_model.mesh_set(key, "ghost")
                        if entry["link"] == 0]
        table_z = min(float(entry["mesh"].bounds[0][2]) for entry in base_entries)
        if self.table is not None:
            self.table.remove()
        self.table = self.server.scene.add_grid(
            "/table", width=0.8, height=0.6, cell_size=0.02, section_size=0.1,
            position=(0.18, 0.0, table_z - 0.0005), cell_color=(52, 58, 66),
            section_color=(86, 94, 104), cell_thickness=0.6, section_thickness=1.0,
            shadow_opacity=0.35)

    # ------------------------------------------------------------------ 静态元素
    def _add_board(self):
        scene = self.server.scene
        transform = self.cal["T_base_board"]
        board = self.cal["board"]
        self.board_handles = []
        if transform is None or board is None:
            return
        width, height = float(board["board_width_mm"]), float(board["board_height_mm"])
        # viser 图片平面的局部坐标与板坐标同为 +X 向右、+Y 向下（已用测试图核对），
        # 只需把图片中心平移到板中心。
        local = np.eye(4)
        local[:3, 3] = (width / 2.0, height / 2.0, 0.0)
        wxyz, position = _pose(transform @ local)
        texture = board_texture(board)
        if texture is not None:
            self.board_handles.append(scene.add_image(
                "/board/paper", texture, width / 1000.0, height / 1000.0,
                wxyz=wxyz, position=position, cast_shadow=False))
        origin_wxyz, origin_position = _pose(transform)
        self.board_handles.append(scene.add_frame(
            "/board/origin", wxyz=origin_wxyz, position=origin_position,
            axes_length=0.03, axes_radius=0.0015, origin_radius=0.0025))
        self.board_handles.append(scene.add_label(
            "/board/origin/label", "Board origin · ID0", position=(0, 0, -0.004)))

    def set_observation_poses(self, poses):
        for handle in self.observation_handles:
            handle.remove()
        self.observation_handles = []
        for index, (name, joints) in enumerate(poses):
            frames = robot_model.link_frames_mm(joints)
            wxyz, position = _pose(frames[-1])
            frame = self.server.scene.add_frame(
                "/observation/%d" % index, wxyz=wxyz, position=position,
                axes_length=0.018, axes_radius=0.001, origin_radius=0.0018)
            label = self.server.scene.add_label("/observation/%d/label" % index,
                                                "V%d" % (index + 1))
            self.observation_handles += [frame, label]

    # ------------------------------------------------------------------ 实际臂
    def _measured_handles(self):
        handles = [self.tcp_frame, self.gripper_point] if self.layers["gripper"] else []
        if self.camera is not None and self.layers["camera"]:
            handles.append(self.camera)
        return handles

    def update_actual(self, joints_deg, *, record_trail=True):
        joints = finite_joints(joints_deg)
        self.actual.set_joints(joints)
        first = self.current_deg is None
        self.current_deg = joints
        tcp = robot_model.link_frames_mm(joints)[-1]
        wxyz, position = _pose(tcp)
        center = tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]
        with self.server.atomic():
            self.tcp_frame.wxyz, self.tcp_frame.position = wxyz, position
            self.gripper_point.position = center / 1000.0
            if self.camera is not None:
                camera = camera_pose_mm(joints, self.cal["vision_model"])
                self.camera.wxyz, self.camera.position = _pose(camera)
            if first:   # 第一个实测姿态：此后实际臂一直显示（过期只加标注）
                self.actual.visible = True
                for handle in self._measured_handles():
                    handle.visible = True
        if record_trail:
            self._record_trail(center / 1000.0)

    def set_gripper_gap(self, gap_mm):
        if gap_mm == self.gripper_gap:
            return
        self.gripper_gap = gap_mm
        self.actual.set_gripper_gap(gap_mm)

    def set_feedback_state(self, text):
        """反馈过期/断线时在机械臂上方标注；模型本身保持最后有效姿态继续显示。"""
        if text:
            self.status_label.text = text
        self.status_label.visible = bool(text)

    def _record_trail(self, point):
        now = time.monotonic()
        if self.trail and np.linalg.norm(self.trail[-1][1] - point) < 0.0015:
            return
        self.trail.append((now, point))
        while self.trail and now - self.trail[0][0] > TRAIL_SECONDS:
            self.trail.popleft()
        if len(self.trail) < 2:
            return
        points = np.asarray([item[1] for item in self.trail])
        segments = np.stack([points[:-1], points[1:]], axis=1)
        if self.trail_handle is None:
            self.trail_handle = self.server.scene.add_line_segments(
                "/trail", points=segments, colors=(237, 158, 51), thickness=1.5,
                thickness_units="screen")
        else:
            self.trail_handle.points = segments

    # ------------------------------------------------------------------ 幽灵臂与规划
    def update_ghost(self, joints_deg, visible=True, style="manual", label=None):
        if style != self.ghost_style:
            self.ghost_style = style
            self.ghost.set_style(style)
        self.ghost_visible = bool(visible) and joints_deg is not None
        self.ghost.visible = self.ghost_visible
        if joints_deg is not None:
            joints = finite_joints(joints_deg)
            self.ghost.set_joints(joints)
            self.ghost_deg = joints
            if label:
                tcp = robot_model.link_frames_mm(joints)[-1]
                center = tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]
                self.plan_label.position = center / 1000.0 + np.array([0.0, 0.0, 0.035])
                self.plan_label.text = label
        self.plan_label.visible = bool(label) and self.ghost_visible

    def gripper_center_m(self, joints_deg):
        tcp = robot_model.link_frames_mm(finite_joints(joints_deg))[-1]
        return (tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]) / 1000.0

    def show_plan_path(self, waypoints, style="preview", samples=24):
        """规划路径：相邻关节目标之间按 MoveJ 的关节线性插值求夹爪中心轨迹。"""
        if not waypoints or len(waypoints) < 2:
            self.plan_path.visible = False
            return
        points = []
        for start, end in zip(waypoints, waypoints[1:]):
            start, end = finite_joints(start), finite_joints(end)
            for t in np.linspace(0.0, 1.0, samples):
                points.append(self.gripper_center_m(start + (end - start) * t))
        points = np.asarray(points)
        segments = np.stack([points[:-1], points[1:]], axis=1)
        colors = np.broadcast_to(np.asarray(GHOST_STYLES[style][0], np.uint8),
                                 segments.shape).copy()
        with self.server.atomic():
            self.plan_path.points = segments
            self.plan_path.colors = colors
            self.plan_path.visible = True

    def hide_plan_path(self):
        self.plan_path.visible = False

    def show_target(self, center_mm, color_name):
        if center_mm is None:
            self.target_cube.visible = False
            self.target_label.visible = False
            return
        center = np.asarray(center_mm, float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("目标方块位置无效：%r" % (center_mm,))
        self.target_cube.position = center / 1000.0
        self.target_cube.color = CUBE_COLORS.get(str(color_name).upper(), (200, 200, 200))
        self.target_label.text = "Target %s" % str(color_name).upper()
        self.target_cube.visible = True
        self.target_label.visible = True

    def set_layer(self, layer, visible):
        if layer in self.layers:
            self.layers[layer] = bool(visible)
            visible = visible and self.current_deg is not None
        handles = {
            "board": self.board_handles,
            "camera": [self.camera] if self.camera is not None else [],
            "gripper": [self.gripper_point, self.tcp_frame],
            "observation": self.observation_handles,
            "trail": [self.trail_handle] if self.trail_handle is not None else [],
        }[layer]
        for handle in handles:
            handle.visible = bool(visible)

    def tcp_summary(self, joints_deg):
        """法兰 TCP、夹爪中心（Base 与板坐标），单位 mm/度。"""
        pose = forward_kinematics(list(joints_deg))
        rotation = np.asarray(pose["rotation_matrix"], float)
        flange = np.asarray(pose["position_mm"], float)
        center = rotation @ self.cal["gripper_offset_mm"] + flange
        board_xyz = None
        if self.cal["T_base_board"] is not None:
            inverse = np.linalg.inv(self.cal["T_base_board"])
            board_xyz = inverse[:3, :3] @ center + inverse[:3, 3]
        return {"flange_mm": flange, "abc_deg": np.asarray(pose["abc_deg"], float),
                "gripper_mm": center, "gripper_board_mm": board_xyz}
