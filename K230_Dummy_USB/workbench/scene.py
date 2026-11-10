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
import time
from collections import deque
from pathlib import Path

import numpy as np
import viser
import viser.transforms as vtf

from canmv.dummy_kinematics import forward_kinematics
from workbench import gripper_model, leader_model, robot_model


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "calibration_data" / "results"
from tools.active_calibration import VISION_MODEL_PATH as ACTIVE_VISION_MODEL_PATH
VISION_MODEL_PATH = ACTIVE_VISION_MODEL_PATH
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
FOV_LINE_RGB = (150, 214, 228)
FOV_FILL_RGB = (170, 224, 236)
FOV_FILL_OPACITY = 0.10
FOV_MAX_RANGE_MM = 700.0     # 光线不与纸面相交（朝上/平行）时画到这么远为止
CUBE_COLORS = {"RED": (220, 60, 50), "BLUE": (60, 120, 230), "GREEN": (60, 190, 90),
               "YELLOW": (235, 200, 40), "SKIN": (230, 175, 140)}
# 夹爪（工具坐标系 = 固件 TCP/法兰，mm）。实测：法兰→夹持中心 125 mm、指尖 140 mm；
# 外形由 gripper_model 按实物照片建模。
GRIPPER_CENTER_MM = 125.0
# 脉宽 → 两指内侧间隙（mm）：1100 µs 夹住 25 mm 方块、1300 µs 约 45～50 mm 为实测，
# 700 µs 视为闭合；其余线性外推并截断在 60 mm（未标定）。
GAP_POINTS = ((700.0, 0.0), (1100.0, 25.0), (1300.0, 47.0), (1400.0, 58.0))
GAP_MAX_MM = 60.0
# 主动臂（Star Arm 102-LD）读数骨架画在 Dummy 左侧（Base +Y 0.4 m），不与 Dummy 重叠
LEADER_OFFSET_M = (0.0, 0.40, 0.0)
# 三维环境（地面网格）的范围，以 Dummy 底座为中心。原来 0.8 × 0.6 m 只够放臂和标定纸，主动臂都在网格外面；
# 用户 11-06 要求环境扩大、能放更多东西。网格线从底座原点数起，一大格 0.1 m，可以当尺子看
ENVIRONMENT_SIZE_M = 6.0
LEADER_RGB = (80, 200, 255)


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

    # 用 Pillow 而不是 OpenCV：安装包为控制体积排除了 cv2（1.0.0～1.0.3 因此
    # 只剩“Board origin”标签、标定纸贴图消失），Pillow 是 viser 的依赖，一定在。
    try:
        from PIL import Image
    except ImportError:
        return None
    if config is None:
        return None
    try:
        with Image.open(BOARD_IMAGE_PATH) as source:
            image = source.convert("RGB")
    except OSError:
        return None
    gray = np.asarray(image.convert("L"))
    ys, xs = np.nonzero(gray < 128)
    if xs.size == 0:
        return None
    px_per_mm = (xs.max() + 1 - xs.min()) / float(config["board_width_mm"])
    left, top = int(xs.min()), int(ys.min())
    height = int(round(float(config["board_height_mm"]) * px_per_mm))
    crop = image.crop((left, top, int(xs.max()) + 1, top + height))
    # 4 px/mm 足够看清标签，又不让每个浏览器连接传几 MB。
    size = (int(round(config["board_width_mm"] * 4)), int(round(config["board_height_mm"] * 4)))
    return np.asarray(crop.resize(size, Image.Resampling.BOX), dtype=np.uint8)


PREFERRED_APPEARANCES = ("dummy_v2b", "dummy_v164", robot_model.SHELL_APPEARANCE)


def default_appearance():
    options = robot_model.appearance_options()
    return next((key for key in PREFERRED_APPEARANCES if key in options),
                robot_model.SHELL_APPEARANCE)


def _gradient_background(height=256):
    # 与面板同一色调（ui_theme）：上方深海蓝，往下沉到蓝黑
    top, bottom = np.array([18, 34, 52], float), np.array([4, 8, 13], float)
    ramp = np.linspace(0.0, 1.0, height)[:, None]
    column = (top * (1 - ramp) + bottom * ramp).astype(np.uint8)
    return np.repeat(column[:, None, :], 4, axis=1)


def camera_pose_mm(joints_deg, vision_model):
    """K230 相机在 Base 下的位姿（OpenCV 约定），与抓取定位用同一模型。"""

    from tools.grasp.cube_localization import _camera_transform
    return _camera_transform(np.asarray(joints_deg, float), vision_model)


CAMERA_LINK = 5   # 相机挂在 J5 输出端连杆（RobotRig.links[5]，即 link_frames_mm()[4]）


def camera_footprint_m(camera_mm, vision_model, board_mm):
    """相机光心与四个图像角点射线落到纸面（板坐标 z=0 平面）的位置（米）。

    角点先按标定的 k1、k2 去畸变；射线不与纸面相交时截断在 FOV_MAX_RANGE_MM。
    纸面点离纸面 1 mm（朝相机一侧），避免和标定纸贴图闪烁。
    """
    camera = np.asarray(camera_mm, float)
    k = np.asarray(vision_model["camera_matrix"], float)
    d = vision_model["dist_coeffs"]
    width, height = vision_model["image"]["width"], vision_model["image"]["height"]
    corners = np.asarray([(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)])
    distorted = (corners - [k[0, 2], k[1, 2]]) / [k[0, 0], k[1, 1]]
    normalized = distorted.copy()
    for _ in range(10):
        radius2 = np.sum(normalized ** 2, axis=1, keepdims=True)
        normalized = distorted / (1.0 + d[0] * radius2 + d[1] * radius2 ** 2)
    directions = (camera[:3, :3] @ np.column_stack([normalized, np.ones(4)]).T).T
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    apex = camera[:3, 3]
    if board_mm is None:
        ground = apex + directions * FOV_MAX_RANGE_MM
    else:
        board = np.asarray(board_mm, float)
        # 板坐标 z 轴指向桌面（x 右、y 下），所以“抬高”是沿 -z。
        normal, origin = board[:3, 2], board[:3, 3] - board[:3, 2] * 1.0
        denominator = directions @ normal
        with np.errstate(divide="ignore", invalid="ignore"):
            distance = ((origin - apex) @ normal) / denominator
        distance = np.where((denominator != 0) & (distance > 0),
                            np.minimum(distance, FOV_MAX_RANGE_MM), FOV_MAX_RANGE_MM)
        ground = apex + directions * distance[:, None]
    return apex / 1000.0, ground / 1000.0


def camera_in_link_mm(vision_model):
    """K230 相机在 J5 输出端连杆坐标系下的位姿（mm）。

    手眼标定以 J6 之前的腕部坐标系为基准（相机随 J5 转、不随 J6 转），另有一个随 J5
    线性变化的小修正；示意模型取 J5 = 标定中心角时的位姿。视锥仍逐帧按完整标定计算。
    """
    if vision_model is None:
        return None
    joints = list(robot_model.CAD_REFERENCE_JOINTS_DEG)
    joints[4] = float(vision_model.get("j5_pivot_deg", joints[4]))
    try:
        camera = camera_pose_mm(joints, vision_model)
    except Exception:
        return None
    link = robot_model.link_frames_mm(joints)[CAMERA_LINK - 1]
    return np.linalg.inv(link) @ np.asarray(camera, float)


def _housing_radius_mm(appearance, camera_in_link):
    """J5 输出端连杆网格朝相机一侧离腕部轴线（连杆 y 轴）的最远距离。"""
    center = np.asarray(camera_in_link, float)[:3, 3]
    radial = center.copy()
    radial[1] = 0.0
    if np.linalg.norm(radial) < 1e-6:
        return 0.0
    outward = radial / np.linalg.norm(radial)
    reach = 0.0
    for entry in robot_model.mesh_set(appearance, "ghost"):
        if entry["link"] == CAMERA_LINK:
            reach = max(reach, float(np.max(np.asarray(entry["mesh"].vertices) @ outward)) * 1000.0)
    return reach


def srgb_to_linear(value):
    """glTF 的 baseColorFactor 是线性色彩空间；STEP/配色里的颜色是 sRGB。"""
    value = float(value)
    return value / 12.92 if value <= 0.04045 else ((value + 0.055) / 1.055) ** 2.4


def _pbr_mesh(entry):
    import trimesh

    mesh = entry["mesh"].copy(include_cache=True)   # 保留文件中的精确法线
    rgb = [srgb_to_linear(c) for c in entry["rgba"][:3]]
    rgba = [int(round(c * 255)) for c in rgb] + [int(round(entry["rgba"][3] * 255))]
    mesh.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
        baseColorFactor=rgba, metallicFactor=entry["metallic"],
        roughnessFactor=entry["roughness"]))
    return mesh


class LeaderRig:
    """主动臂 Star Arm 102-LD 的模型：9 个坐标系节点 + 官方网格（leader_model）。

    第一次显示主动臂时创建（加载约 5 MB 网格，0.2 s 左右），之后只改位姿和可见性。本机没有网格时
    ``create`` 返回 False，工作台照旧只画骨架。"""

    ROOT = "/leader/model"

    def __init__(self, server, offset_m, meshes):
        self.server = server
        self.root = server.scene.add_frame(self.ROOT, show_axes=False, position=tuple(float(v) for v in offset_m))
        self.frames = [server.scene.add_frame("%s/f%d" % (self.ROOT, index), show_axes=False)
                       for index in range(len(leader_model.MESH_FILES))]
        look = {"rgba": leader_model.RGBA, "metallic": leader_model.METALLIC, "roughness": leader_model.ROUGHNESS}
        self.meshes = [server.scene.add_mesh_trimesh("%s/f%d/mesh" % (self.ROOT, index), _pbr_mesh(dict(look, mesh=mesh)),
                                                     cast_shadow=True, receive_shadow=True)
                       for index, mesh in meshes]

    @classmethod
    def create(cls, server, offset_m, mesh_dir=None):
        try:
            meshes = leader_model.load_meshes(mesh_dir)
        except Exception:                      # 网格坏了：不影响骨架和其他显示
            meshes = []
        return cls(server, offset_m, meshes) if meshes else False

    def set_joints(self, joints_deg):
        values = np.asarray(joints_deg, float)
        if values.shape != (6,) or not np.isfinite(values).all():
            raise ValueError("主动臂关节角必须是 6 个有限数值：%r" % (joints_deg,))
        with self.server.atomic():
            for handle, frame in zip(self.frames, leader_model.frames_m(values)):
                handle.wxyz = vtf.SO3.from_matrix(frame[:3, :3]).wxyz
                handle.position = frame[:3, 3]

    @property
    def visible(self):
        return self.root.visible

    @visible.setter
    def visible(self, value):
        self.root.visible = bool(value)


class RobotRig:
    """一台机械臂的渲染实例：7 个连杆节点 + 网格 + 示意夹爪。

    只在构造/``remove`` 时增删场景节点；``set_joints`` 只改连杆节点位姿。
    """

    def __init__(self, server, root, appearance, *, ghost=False, camera_in_link=None):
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
        if camera_in_link is not None:
            self._add_camera(appearance, camera_in_link)
        self.joints = None

    # 夹爪（按实物照片建模的舵机平行连杆夹爪）挂在法兰下，随 J6 转动；
    # 连杆绕各自转轴摆动、手指保持平行平移，开口由舵机脉宽换算。
    def _add_gripper(self):
        tcp = np.asarray(robot_model.LINK_VECTORS_MM[5], float)  # link6 → 法兰
        parent = "%s/link6/gripper" % self.root
        self.gripper = self.server.scene.add_frame(parent, show_axes=False,
                                                   position=tcp / 1000.0)
        handles = []
        for number, (label, mesh, look) in enumerate(
                gripper_model.static_parts()):
            handles.append(self._add_part("%s/%s%02d" % (parent, label, number), mesh, look))
        self.moving = {}
        for side in (-1, 1):
            for layer in range(len(gripper_model.PIVOTS_MM)):
                frame = self.server.scene.add_frame(
                    "%s/link%d%+d" % (parent, layer, side), show_axes=False)
                handles.append(self._add_part(frame.name + "/mesh",
                                              gripper_model.link_part(layer), "pla"))
                self.moving[(side, "link%d" % layer)] = frame
            frame = self.server.scene.add_frame("%s/finger%+d" % (parent, side),
                                                show_axes=False)
            for label, mesh, look in gripper_model.finger_parts(side):
                handles.append(self._add_part(frame.name + "/" + label, mesh, look))
            self.moving[(side, "finger")] = frame
        self.meshes.extend(handles)
        self.set_gripper_gap(None)

    def _add_camera(self, appearance, camera_in_link):
        # K230 装在 J5 结构件的电机上面：挂在 J5 输出端连杆下，随 J5 转、不随 J6 转。
        parent = "%s/link%d/k230" % (self.root, CAMERA_LINK)
        radius = _housing_radius_mm(appearance, camera_in_link)
        for number, (label, mesh, look) in enumerate(
                gripper_model.k230_camera_parts(camera_in_link, radius)):
            self.meshes.append(self._add_part("%s/%s%02d" % (parent, label, number), mesh, look))

    def _add_part(self, name, mesh, look):
        if self.ghost:
            rgb, opacity = GHOST_STYLES["manual"]
            return self.server.scene.add_mesh_simple(
                name, mesh.vertices.astype(np.float32), mesh.faces.astype(np.uint32),
                color=rgb, opacity=opacity, cast_shadow=False, receive_shadow=False)
        rgba, metallic, roughness = gripper_model.LOOKS[look]
        return self.server.scene.add_mesh_trimesh(
            name, _pbr_mesh({"mesh": mesh, "rgba": rgba, "metallic": metallic,
                             "roughness": roughness}),
            cast_shadow=True, receive_shadow=True)

    def set_gripper_gap(self, gap_mm):
        """夹持垫间隙（mm）；未知时按夹 25 mm 方块的位置画。"""
        poses = gripper_model.moving_poses(gap_mm)
        with self.server.atomic():
            for key, frame in self.moving.items():
                frame.wxyz, frame.position = poses[key]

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
        # V1–V4 观察位标记默认不显示（10-15 用户要求），可在“视图”里打开。
        self.observation_visible = False
        self.set_appearance(self.appearance)

        self.tcp_frame = scene.add_frame("/tcp_actual", axes_length=0.03,
                                         axes_radius=0.0015, origin_radius=0.0025)
        self.gripper_point = scene.add_icosphere("/gripper_center", radius=0.004,
                                                 color=(237, 158, 51))
        # 相机视野：四条棱线从光心一直延伸到纸面，纸面上画出取景四边形和很淡的填充；
        # 颜色浅、不投影、填充只有约 10% 不透明，不遮挡机械臂与方块。
        self.camera = []
        if self.cal["vision_model"] is not None:
            self.camera = [
                scene.add_line_segments(
                    "/camera/rays", points=np.zeros((8, 2, 3), np.float32),
                    colors=FOV_LINE_RGB, thickness=1.2, thickness_units="screen"),
                scene.add_mesh_simple(
                    "/camera/footprint", np.zeros((4, 3), np.float32),
                    np.array([[0, 1, 2], [0, 2, 3]], np.uint32), color=FOV_FILL_RGB,
                    opacity=FOV_FILL_OPACITY, side="double", cast_shadow=False,
                    receive_shadow=False),
            ]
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
        # 夹起后的方块：独立节点，随夹爪移动/留原位/落到放置点；显示期间隐藏规划目标方块。
        self.held_cube = scene.add_box("/held/cube", dimensions=(CUBE_SIZE_M,) * 3,
                                       color=(60, 190, 90), visible=False)
        # 视觉闭环期间板端由最新一帧估计的方块位置：线框、单独标注数据年龄，与锁定位置分开显示
        self.estimate_cube = scene.add_box("/servo/estimate", dimensions=(CUBE_SIZE_M,) * 3,
                                           color=(255, 255, 255), wireframe=True, visible=False)
        self.estimate_label = scene.add_label("/servo/estimate/label", " ",
                                              position=(0.0, 0.0, -0.03), visible=False)
        self._held_active = False
        self.leader_handles = None       # 主动臂骨架：第一次收到读数时创建
        self.leader_rig = None           # 主动臂模型（有网格时）：同上，第一次收到读数时加载
        self._target_request = (None, None)
        self.trail = deque()
        self.trail_handle = None
        self.observation_handles = []

    def set_appearance(self, key):
        """切换外观（完整 CAD / 简化外壳）；不影响运动学。只在这里重建网格。"""
        for rig in (self.actual, self.ghost):
            if rig is not None:
                rig.remove()
        camera = camera_in_link_mm(self.cal["vision_model"])
        self.actual = RobotRig(self.server, "/robot", key, camera_in_link=camera)
        self.ghost = RobotRig(self.server, "/ghost", key, ghost=True, camera_in_link=camera)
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
            "/table", width=ENVIRONMENT_SIZE_M, height=ENVIRONMENT_SIZE_M, cell_size=0.02, section_size=0.1,
            position=(0.0, 0.0, table_z - 0.0005), cell_color=(26, 54, 74),
            section_color=(46, 104, 138), cell_thickness=0.6, section_thickness=1.0,
            fade_distance=ENVIRONMENT_SIZE_M / 2.0, fade_strength=1.5, fade_from="origin",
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
            frame.visible = label.visible = self.observation_visible
            self.observation_handles += [frame, label]

    # ------------------------------------------------------------------ 实际臂
    def _measured_handles(self):
        handles = [self.tcp_frame, self.gripper_point] if self.layers["gripper"] else []
        if self.layers["camera"]:
            handles.extend(self.camera)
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
            if self.camera:
                apex, ground = camera_footprint_m(
                    camera_pose_mm(joints, self.cal["vision_model"]),
                    self.cal["vision_model"], self.cal["T_base_board"])
                rays, fill = self.camera
                rays.points = np.concatenate([
                    np.stack([np.repeat(apex[None], 4, axis=0), ground], axis=1),
                    np.stack([ground, np.roll(ground, -1, axis=0)], axis=1)]).astype(np.float32)
                fill.vertices = ground.astype(np.float32)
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

    def set_ghost_gripper_gap(self, gap_mm):
        """幽灵臂夹爪开口（主动臂手柄）；None 按夹 25 mm 方块画。"""
        self.ghost.set_gripper_gap(gap_mm)

    def show_leader(self, points_mm, label, joints_deg=None, tip_mm=(0.0, 0.0, 0.0)):
        """主动臂读数对应的骨架（画在 Dummy 旁边 LEADER_OFFSET_M 处）：Base → 各关节 → 末端（mm），
        核对关节方向用；小球在末端（手柄前端）。给了 URDF 关节角且本机有官方网格时，同时画主动臂模型
        （leader_model），骨架改按模型的 LD 链算（与 points_mm 最多差 18 mm）、变细留在模型里。"""
        offset = np.asarray(LEADER_OFFSET_M, float)
        if joints_deg is not None and self.leader_rig is None:
            self.leader_rig = LeaderRig.create(self.server, offset)
        model = joints_deg is not None and bool(self.leader_rig)
        if model:
            points_mm = leader_model.points_mm(joints_deg, tip_mm)
        points = [offset + np.asarray(point, float) / 1000.0 for point in points_mm]
        segments = np.stack([points[:-1], points[1:]], axis=1).astype(np.float32)
        if self.leader_handles is None:
            scene = self.server.scene
            self.leader_handles = (
                scene.add_line_segments("/leader/skeleton", points=segments, colors=LEADER_RGB,
                                        thickness=2.0 if model else 4.0, thickness_units="screen"),
                scene.add_icosphere("/leader/tip", radius=0.006, color=LEADER_RGB),
                scene.add_label("/leader/label", label),
            )
        skeleton, tip, text = self.leader_handles
        skeleton.points = segments
        tip.position = points[-1]
        text.position = points[-1] + np.array([0.0, 0.0, 0.04])
        text.text = label
        for handle in self.leader_handles:
            handle.visible = True
        if self.leader_rig:
            if model:
                self.leader_rig.set_joints(joints_deg)
            self.leader_rig.visible = model

    def hide_leader(self):
        for handle in self.leader_handles or ():
            handle.visible = False
        if self.leader_rig:
            self.leader_rig.visible = False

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

    def gripper_pose_mm(self, joints_deg):
        """夹持中心位姿（Base，mm）：姿态同法兰，原点在夹持中心。"""
        tcp = robot_model.link_frames_mm(finite_joints(joints_deg))[-1]
        pose = tcp.copy()
        pose[:3, 3] = tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]
        return pose

    def released_cube_pose_mm(self, joints_deg):
        """松爪后方块的显示位置：夹持中心在标定纸上方时竖直落到纸面；否则（放到纸外的
        接收盒，落点高度未标定）返回 None，方块不再显示。"""
        board_T, board = self.cal["T_base_board"], self.cal["board"]
        if board_T is None or board is None:
            return None
        center = self.gripper_pose_mm(joints_deg)[:3, 3]
        local = np.linalg.inv(board_T) @ np.r_[center, 1.0]
        width, height = float(board["board_width_mm"]), float(board["board_height_mm"])
        if not (0.0 <= local[0] <= width and 0.0 <= local[1] <= height):
            return None
        pose = np.asarray(board_T, float).copy()
        # 板坐标 z 指向桌面：方块中心在纸面上方 12.5 mm，即 z = -12.5。
        pose[:3, 3] = (board_T @ np.r_[local[0], local[1], -CUBE_SIZE_M * 500.0, 1.0])[:3]
        return pose

    def show_held_cube(self, pose_mm, color_name):
        """pose_mm 为 None 时隐藏，并恢复规划目标方块的显示。"""
        if pose_mm is None:
            self.held_cube.visible = False
            if self._held_active:
                self._held_active = False
                self._apply_target()
            return
        pose = np.asarray(pose_mm, float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("方块位姿无效：%r" % (pose_mm,))
        with self.server.atomic():
            self.held_cube.wxyz, self.held_cube.position = _pose(pose)
            self.held_cube.color = CUBE_COLORS.get(str(color_name).upper(), (200, 200, 200))
            self.held_cube.visible = True
            if not self._held_active:
                self._held_active = True
                self.target_cube.visible = False
                self.target_label.visible = False
                self.estimate_cube.visible = False
                self.estimate_label.visible = False

    def show_target(self, center_mm, color_name):
        self._target_request = (center_mm, color_name)
        self._apply_target()

    def _apply_target(self):
        center_mm, color_name = self._target_request
        if center_mm is None or self._held_active:
            self.target_cube.visible = False
            self.target_label.visible = False
            return
        center = np.asarray(center_mm, float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("目标方块位置无效：%r" % (center_mm,))
        self.target_cube.position = center / 1000.0
        self.target_cube.color = CUBE_COLORS.get(str(color_name).upper(), (200, 200, 200))
        self.target_label.text = "Target %s · 锁定位置" % str(color_name).upper()
        self.target_cube.visible = True
        self.target_label.visible = True

    def show_servo_estimate(self, center_mm, color_name, label):
        """视觉闭环的方块位置估计（不是锁定位置，也不是实测真值）；None = 隐藏。"""
        if center_mm is None or self._held_active:
            self.estimate_cube.visible = False
            self.estimate_label.visible = False
            return
        center = np.asarray(center_mm, float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("方块估计位置无效：%r" % (center_mm,))
        self.estimate_cube.position = center / 1000.0
        self.estimate_cube.color = CUBE_COLORS.get(str(color_name).upper(), (255, 255, 255))
        self.estimate_label.text = label
        self.estimate_cube.visible = True
        self.estimate_label.visible = True

    def set_layer(self, layer, visible):
        if layer in self.layers:
            self.layers[layer] = bool(visible)
            visible = visible and self.current_deg is not None
        if layer == "observation":
            self.observation_visible = bool(visible)
        handles = {
            "board": self.board_handles,
            "camera": list(self.camera),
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
