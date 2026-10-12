"""Eye-in-Hand 像素到标定板坐标的只读运行时变换。

本模块只做数学计算，不导入 Fibre，也不发送机械臂控制请求。常量来自已经验收的
``camera_intrinsics.json``、``eye_in_hand.json`` 和 ``board_in_base.json``。
图像坐标对应正式视觉管线的 400x240、180 度翻转后画面。
"""

import math

from dummy_kinematics import forward_kinematics


IMAGE_SIZE = (400, 240)
CAMERA_MATRIX = (
    (492.0560649751672, 0.0, 202.92894459673354),
    (0.0, 522.1111621449835, 129.42053706215844),
    (0.0, 0.0, 1.0),
)
DIST_COEFFS = (-0.018298940426114463, 0.21651619348927167, 0.0, 0.0, 0.0)

T_WRIST_CAMERA = (
    (-0.032526956089907626, 0.9290985451813654,
     0.3683990912982758, -61.13769317794248),
    (-0.9964510381407894, -0.001514119441246108,
     -0.08416077489222827, -4.450687722450827),
    (-0.07763585328743365, -0.36982915080370266,
     0.925850459577649, 15.035719914367897),
    (0.0, 0.0, 0.0, 1.0),
)

T_BASE_BOARD = (
    (0.999274234289224, -0.03807388502042397,
     -0.0011764204758338242, 287.5984856954168),
    (-0.03808052092698742, -0.9992550889289074,
     -0.006256290882864005, 124.26708473696742),
    (-0.0009373428474686239, 0.0062965489860135155,
     -0.9999797372243365, -44.85996812280814),
    (0.0, 0.0, 0.0, 1.0),
)

BOARD_SIZE_MM = (182.0, 220.0)
VALIDATED_REGION_MM = (53.0, 129.0, 53.0, 129.0)
REFERENCE_COMMAND_Z_MM = -30.0
COMMAND_XY_MATRIX = (
    (1.0576498344944605, -0.09757494771468139),
    (0.03441167127423834, 0.9591622349030482),
    (-8.484996801793637, 5.6929116332271565),
)
COMMAND_Z_COEFF = (
    -0.024904472416897493,
    -0.0367289180609419,
    2.3047772761149594,
)

CALIBRATION_STATUS = "accepted"
CAMERA_MOUNT_FRAME = "wrist_before_j6_same_origin_as_tcp"


def _finite(value, name):
    value = float(value)
    if math.isnan(value) or math.isinf(value):
        raise ValueError("%s 必须是有限数值" % name)
    return value


def _matrix4(value, name):
    if len(value) != 4 or any(len(row) != 4 for row in value):
        raise ValueError("%s 必须是 4x4 矩阵" % name)
    return [[_finite(value[row][column], name)
             for column in range(4)] for row in range(4)]


def _matmul4(left, right):
    return [[sum(left[row][k] * right[k][column] for k in range(4))
             for column in range(4)] for row in range(4)]


def _matvec3(matrix, vector):
    return [sum(matrix[row][k] * vector[k] for k in range(3))
            for row in range(3)]


def _dot(left, right):
    return sum(left[index] * right[index] for index in range(3))


def undistort_pixel_to_ray(pixel, camera_matrix=CAMERA_MATRIX,
                           dist_coeffs=DIST_COEFFS, iterations=8):
    """把畸变图像像素转换为相机坐标系射线 ``[x, y, 1]``。"""

    if len(pixel) != 2:
        raise ValueError("pixel 必须包含 u、v")
    u = _finite(pixel[0], "pixel u")
    v = _finite(pixel[1], "pixel v")
    fx = _finite(camera_matrix[0][0], "fx")
    fy = _finite(camera_matrix[1][1], "fy")
    cx = _finite(camera_matrix[0][2], "cx")
    cy = _finite(camera_matrix[1][2], "cy")
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError("焦距必须为正数")
    if len(dist_coeffs) < 2:
        raise ValueError("dist_coeffs 至少需要 k1、k2")
    k1 = _finite(dist_coeffs[0], "k1")
    k2 = _finite(dist_coeffs[1], "k2")
    xd = (u - cx) / fx
    yd = (v - cy) / fy
    x = xd
    y = yd
    for _ in range(iterations):
        radius2 = x * x + y * y
        scale = 1.0 + k1 * radius2 + k2 * radius2 * radius2
        if abs(scale) < 1e-9:
            raise ValueError("像素去畸变失败：径向缩放接近零")
        x = xd / scale
        y = yd / scale
    return [x, y, 1.0]


def board_command_point(point_board_mm, allow_extrapolation=False):
    """应用已验证的板面实物补偿；默认拒绝 X/Y 验证区域外的点。"""

    if len(point_board_mm) != 3:
        raise ValueError("point_board_mm 必须包含三个数值")
    x = _finite(point_board_mm[0], "board x")
    y = _finite(point_board_mm[1], "board y")
    z = _finite(point_board_mm[2], "board z")
    x0, x1, y0, y1 = VALIDATED_REGION_MM
    inside = x0 <= x <= x1 and y0 <= y <= y1
    if not inside and not allow_extrapolation:
        raise ValueError("目标超出已实测验证的板面 X/Y 区域")
    command_x = (x * COMMAND_XY_MATRIX[0][0] +
                 y * COMMAND_XY_MATRIX[1][0] +
                 COMMAND_XY_MATRIX[2][0])
    command_y = (x * COMMAND_XY_MATRIX[0][1] +
                 y * COMMAND_XY_MATRIX[1][1] +
                 COMMAND_XY_MATRIX[2][1])
    command_z = (z + x * COMMAND_Z_COEFF[0] +
                 y * COMMAND_Z_COEFF[1] + COMMAND_Z_COEFF[2])
    return [command_x, command_y, command_z]


class VisionGeometry:
    """用当前前五轴姿态把目标像素投到固定标定板平面。"""

    def __init__(self, camera_matrix=CAMERA_MATRIX,
                 dist_coeffs=DIST_COEFFS,
                 t_wrist_camera=T_WRIST_CAMERA,
                 t_base_board=T_BASE_BOARD,
                 board_size_mm=BOARD_SIZE_MM):
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs
        self.t_wrist_camera = _matrix4(
            t_wrist_camera, "T_wrist_camera")
        self.t_base_board = _matrix4(t_base_board, "T_base_board")
        if len(board_size_mm) != 2:
            raise ValueError("board_size_mm 必须包含宽和高")
        self.board_width_mm = _finite(board_size_mm[0], "board width")
        self.board_height_mm = _finite(board_size_mm[1], "board height")

    def locate_pixel(self, pixel, joints_deg):
        """返回像素射线与板面的交点；不执行任何机械臂动作。"""

        fk = forward_kinematics(joints_deg)
        t_base_wrist = _matrix4(
            fk["T_base_wrist_before_j6"], "T_base_wrist_before_j6")
        t_base_camera = _matmul4(t_base_wrist, self.t_wrist_camera)
        ray_camera = undistort_pixel_to_ray(
            pixel, self.camera_matrix, self.dist_coeffs)
        rotation_base_camera = [row[:3] for row in t_base_camera[:3]]
        ray_base = _matvec3(rotation_base_camera, ray_camera)
        camera_base = [t_base_camera[index][3] for index in range(3)]

        board_origin_base = [
            self.t_base_board[index][3] for index in range(3)]
        board_normal_base = [
            self.t_base_board[index][2] for index in range(3)]
        denominator = _dot(board_normal_base, ray_base)
        if abs(denominator) < 1e-9:
            raise ValueError("相机射线与标定板平面近似平行")
        ray_scale = _dot(
            board_normal_base,
            [board_origin_base[index] - camera_base[index]
             for index in range(3)],
        ) / denominator
        if ray_scale <= 0.0:
            raise ValueError("标定板交点位于相机后方")
        point_base = [
            camera_base[index] + ray_scale * ray_base[index]
            for index in range(3)]

        delta = [point_base[index] - board_origin_base[index]
                 for index in range(3)]
        # R_base_board 为正交矩阵，逆旋转等于转置。
        point_board = [
            sum(self.t_base_board[row][column] * delta[row]
                for row in range(3))
            for column in range(3)
        ]
        x, y = point_board[0], point_board[1]
        inside_board = (0.0 <= x <= self.board_width_mm and
                        0.0 <= y <= self.board_height_mm)
        x0, x1, y0, y1 = VALIDATED_REGION_MM
        inside_validated = x0 <= x <= x1 and y0 <= y <= y1
        command = None
        if inside_validated:
            command = board_command_point(
                (x, y, REFERENCE_COMMAND_Z_MM))
        return {
            "pixel": [float(pixel[0]), float(pixel[1])],
            "joints_deg": [float(value) for value in joints_deg],
            "base_mm": point_base,
            "board_surface_mm": point_board,
            "inside_board": inside_board,
            "inside_validated_region": inside_validated,
            # 仅供下一阶段预览；此字段不会触发运动。
            "reference_command_board_mm": command,
            "reference_command_z_mm": REFERENCE_COMMAND_Z_MM,
            "camera_origin_base_mm": camera_base,
            "actuation_enabled": False,
        }

