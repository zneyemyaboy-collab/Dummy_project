"""数字孪生 3D 场景：实际机械臂、目标幽灵臂、标定纸、相机视锥和夹爪 TCP。

场景单位为米，世界坐标系就是固件 Base 坐标系（+Z 向上）。所有位姿都由
``robot_model``（固件 FK）和 ``calibration_data/results`` 中已接受的标定结果
计算，不另行假设几何。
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
from viser.extras import ViserUrdf

from canmv.dummy_kinematics import forward_kinematics
from workbench import robot_model


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "calibration_data" / "results"
VISION_MODEL_PATH = RESULTS / "vision_calibration_active.json"
GRIPPER_TCP_PATH = RESULTS / "gripper_tcp_active.json"
BOARD_CONFIG_PATH = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.json"
BOARD_IMAGE_PATH = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.png"
GHOST_RGBA = (0.30, 0.62, 1.0, 0.30)
TRAIL_SECONDS = 20.0


def _load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _pose(matrix_mm):
    """4x4（mm）→ viser 的 (wxyz, position[m])。"""
    matrix = np.asarray(matrix_mm, float)
    return (vtf.SO3.from_matrix(matrix[:3, :3]).wxyz, matrix[:3, 3] / 1000.0)


def load_calibration():
    """读取标定结果；缺失的项为 None，界面会注明。"""

    vision = _load_json(VISION_MODEL_PATH)
    gripper = _load_json(GRIPPER_TCP_PATH)
    board = _load_json(BOARD_CONFIG_PATH)
    offset = (gripper or {}).get("gripper_tcp_offset_tool_mm") or [0.0, 0.0, 125.0]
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
    top, bottom = np.array([38, 44, 52], float), np.array([12, 14, 17], float)
    ramp = np.linspace(0.0, 1.0, height)[:, None]
    column = (top * (1 - ramp) + bottom * ramp).astype(np.uint8)
    return np.repeat(column[:, None, :], 4, axis=1)


def camera_pose_mm(joints_deg, vision_model):
    """K230 相机在 Base 下的位姿（OpenCV 约定），与抓取定位用同一模型。"""

    from tools.grasp.cube_localization import _camera_transform
    return _camera_transform(np.asarray(joints_deg, float), vision_model)


class TwinScene:
    def __init__(self, server: viser.ViserServer, calibration=None, appearance=None):
        self.server = server
        self.cal = calibration if calibration is not None else load_calibration()
        scene = server.scene
        scene.set_up_direction("+z")
        # 工作室光照 + 深色渐变背景：金属件有反光层次，外壳不再“发灰发平”。
        scene.configure_environment_map("studio", environment_intensity=0.75)
        scene.set_background_image(_gradient_background(), format="png")
        scene.add_frame("/base_axes", axes_length=0.06, axes_radius=0.0025,
                        origin_radius=0.004)
        self._add_board()

        self.appearance = appearance or default_appearance()
        self.table = None
        self.actual = None
        self.ghost = None
        self.current_deg = None
        self.ghost_deg = None
        self.ghost_visible = False
        self.set_appearance(self.appearance)

        self.tcp_frame = scene.add_frame("/tcp_actual", axes_length=0.035,
                                         axes_radius=0.0018, origin_radius=0.003)
        self.gripper_line = scene.add_line_segments(
            "/gripper_axis", points=np.zeros((1, 2, 3)), colors=(237, 158, 51),
            thickness=3.0, thickness_units="screen")
        self.gripper_point = scene.add_icosphere("/gripper_center", radius=0.006,
                                                 color=(237, 158, 51))
        self.ghost_gripper = scene.add_icosphere("/ghost_gripper_center", radius=0.006,
                                                 color=(77, 158, 255), visible=False)
        self.camera = None
        model = self.cal["vision_model"]
        if model is not None:
            k = np.asarray(model["camera_matrix"], float)
            width, height = model["image"]["width"], model["image"]["height"]
            fov = 2.0 * math.atan(height / 2.0 / k[1, 1])
            self.camera = scene.add_camera_frustum(
                "/camera", fov=fov, aspect=width / float(height), scale=0.06,
                thickness=0.0012, color=(90, 200, 220))
        self.trail = deque()
        self.trail_handle = None
        self.observation_handles = []

    def set_appearance(self, key):
        """切换实际臂外观（完整 CAD / 简化外壳）；不影响运动学。"""
        urdf = robot_model.load_urdf(appearance=key)
        visible = True if self.actual is None else self.actual.show_visual
        if self.actual is not None:
            self.actual.remove()
        self.actual = ViserUrdf(self.server, urdf, root_node_name="/robot")
        self.appearance = key
        if self.current_deg is not None:
            self.actual.update_cfg(np.radians(self.current_deg))
        self.actual.show_visual = visible
        # 目标臂与实际臂使用同一套外观，只是整体半透明蓝色。
        if self.ghost is not None:
            self.ghost.remove()
        self.ghost = ViserUrdf(self.server, robot_model.load_urdf(appearance=key),
                               root_node_name="/ghost", mesh_color_override=GHOST_RGBA)
        if self.ghost_deg is not None:
            self.ghost.update_cfg(np.radians(self.ghost_deg))
        self.ghost.show_visual = self.ghost_visible
        if urdf.scene is not None:
            # 桌面网格放在当前外观的底座底面，与标定纸相互独立。
            table_z = float(urdf.scene.bounds[0][2])
            if self.table is not None:
                self.table.remove()
            self.table = self.server.scene.add_grid(
                "/table", width=0.8, height=0.6, cell_size=0.02, section_size=0.1,
                position=(0.18, 0.0, table_z - 0.0005), cell_color=(58, 64, 72),
                section_color=(92, 100, 110), cell_thickness=0.6, section_thickness=1.0,
                shadow_opacity=0.3)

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
            "/board/origin/label", "标定纸原点 (ID0 外角)", position=(0, 0, -0.004)))

    def set_observation_poses(self, poses):
        for handle in self.observation_handles:
            handle.remove()
        self.observation_handles = []
        for index, (name, joints) in enumerate(poses):
            frames = robot_model.link_frames_mm(joints)
            wxyz, position = _pose(frames[-1])
            frame = self.server.scene.add_frame(
                "/observation/%d" % index, wxyz=wxyz, position=position,
                axes_length=0.02, axes_radius=0.0012, origin_radius=0.002)
            label = self.server.scene.add_label("/observation/%d/label" % index,
                                                name.replace("观察位 ", "观"))
            self.observation_handles += [frame, label]

    # ------------------------------------------------------------------ 动态更新
    def update_actual(self, joints_deg, *, record_trail=True):
        joints = np.asarray(joints_deg, float)
        self.current_deg = joints
        self.actual.update_cfg(np.radians(joints))
        tcp = robot_model.link_frames_mm(joints)[-1]
        wxyz, position = _pose(tcp)
        self.tcp_frame.wxyz, self.tcp_frame.position = wxyz, position
        center = tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]
        self.gripper_line.points = np.asarray([[tcp[:3, 3], center]]) / 1000.0
        self.gripper_point.position = center / 1000.0
        if self.camera is not None:
            camera = camera_pose_mm(joints, self.cal["vision_model"])
            self.camera.wxyz, self.camera.position = _pose(camera)
        if record_trail:
            self._record_trail(center / 1000.0)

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

    def update_ghost(self, joints_deg, visible=True):
        self.ghost_visible = bool(visible)
        self.ghost.show_visual = self.ghost_visible
        self.ghost_gripper.visible = self.ghost_visible
        if joints_deg is None:
            return
        joints = np.asarray(joints_deg, float)
        self.ghost_deg = joints
        self.ghost.update_cfg(np.radians(joints))
        tcp = robot_model.link_frames_mm(joints)[-1]
        center = tcp[:3, :3] @ self.cal["gripper_offset_mm"] + tcp[:3, 3]
        self.ghost_gripper.position = center / 1000.0

    def set_actual_visible(self, visible):
        self.actual.show_visual = bool(visible)

    def set_layer(self, layer, visible):
        handles = {
            "board": self.board_handles,
            "camera": [self.camera] if self.camera is not None else [],
            "gripper": [self.gripper_line, self.gripper_point, self.tcp_frame],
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
