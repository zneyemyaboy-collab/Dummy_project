"""Eye-in-Hand 像素到标定板坐标的只读运行时变换。

本模块只做数学计算，不导入 Fibre，也不发送机械臂控制请求。相机常量来自
``vision_calibration_active.json``；旧的指针标定和板面命令补偿不用于当前抓取。
图像坐标对应正式视觉管线的 400x240、180 度翻转后画面。
"""

import math

from dummy_kinematics import forward_kinematics


IMAGE_SIZE = (400, 240)
CAMERA_MATRIX = (
    (501.4022588861393, 0.0, 199.97335953984359),
    (0.0, 534.7000536980048, 120.95327221161313),
    (0.0, 0.0, 1.0),
)
DIST_COEFFS = (0.11400572281937274, -0.27877869833461455, 0.0, 0.0, 0.0)

T_WRIST_CAMERA = (
    (-0.03221506493069509, 0.9327709411584152,
     0.35902724259024615, -67.52505792063768),
    (-0.9972191976078689, -0.005844558446526593,
     -0.07429477141012861, 2.4697195962185923),
    (-0.06720164814816099, -0.3604222696601994,
     0.9303653723237777, -4.587278395059797),
    (0.0, 0.0, 0.0, 1.0),
)

# 2026-11-05 零点核对 13.42 px 后由 tools/calibration/board_relocalize.py 10 姿态重求
T_BASE_BOARD = (
    (-0.04275601000941561, -0.996052836156593,
     0.07778606039954752, 427.30995478309904),
    (-0.9990660158920016, 0.04213860660867674,
     -0.009562098240552562, 75.2479248962354),
    (0.0062465588732950805, -0.07812224662339456,
     -0.9969242173228393, -10.01981551001895),
    (0.0, 0.0, 0.0, 1.0),
)

J5_PIVOT_DEG = 60.0
J5_SCALE_DEG = 50.0
J5_ROTATION_SLOPE_DEG = (-0.6132045174150581, 1.4832265032215741,
                         2.340097146366849)
J5_TRANSLATION_SLOPE_MM = (4.422607161263157, -1.2775916717041038,
                            2.8357271673358335)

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

CALIBRATION_STATUS = "accepted_pose_dependent_20261005"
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


def _j5_camera_delta(j5_deg):
    """经验相机安装偏移；旋转向量是每 50° J5 的局部坐标增量。"""

    fraction = (_finite(j5_deg, "J5") - J5_PIVOT_DEG) / J5_SCALE_DEG
    vector = [math.radians(value * fraction)
              for value in J5_ROTATION_SLOPE_DEG]
    angle2 = _dot(vector, vector)
    if angle2 < 1e-16:
        sine_over_angle = 1.0 - angle2 / 6.0
        cosine_term = 0.5 - angle2 / 24.0
    else:
        angle = math.sqrt(angle2)
        sine_over_angle = math.sin(angle) / angle
        cosine_term = (1.0 - math.cos(angle)) / angle2
    x, y, z = vector
    skew = ((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0))
    skew2 = [[sum(skew[row][k] * skew[k][column] for k in range(3))
              for column in range(3)] for row in range(3)]
    result = [[0.0] * 4 for _ in range(4)]
    for row in range(3):
        for column in range(3):
            result[row][column] = ((1.0 if row == column else 0.0) +
                                   sine_over_angle * skew[row][column] +
                                   cosine_term * skew2[row][column])
        result[row][3] = J5_TRANSLATION_SLOPE_MM[row] * fraction
    result[3][3] = 1.0
    return result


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
                 board_size_mm=BOARD_SIZE_MM,
                 surface_height_mm=0.0, pose_dependent=True):
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs
        self.t_wrist_camera = _matrix4(
            t_wrist_camera, "T_wrist_camera")
        self.t_base_board = _matrix4(t_base_board, "T_base_board")
        self.pose_dependent = bool(pose_dependent)
        if len(board_size_mm) != 2:
            raise ValueError("board_size_mm 必须包含宽和高")
        self.board_width_mm = _finite(board_size_mm[0], "board width")
        self.board_height_mm = _finite(board_size_mm[1], "board height")
        # 板坐标+Z朝向桌面下方；25mm物块顶面是board_z=-25，而非+25。
        self.surface_height_mm = _finite(surface_height_mm, "surface height")
        if not 0.0 <= self.surface_height_mm <= 200.0:
            raise ValueError("surface_height_mm 必须为0～200mm")

    def locate_pixel(self, pixel, joints_deg):
        """返回像素射线与板面的交点；不执行任何机械臂动作。"""

        fk = forward_kinematics(joints_deg)
        t_base_wrist = _matrix4(
            fk["T_base_wrist_before_j6"], "T_base_wrist_before_j6")
        t_base_camera = _matmul4(t_base_wrist, self.t_wrist_camera)
        if self.pose_dependent:
            t_base_camera = _matmul4(
                t_base_camera, _j5_camera_delta(joints_deg[4]))
        ray_camera = undistort_pixel_to_ray(
            pixel, self.camera_matrix, self.dist_coeffs)
        rotation_base_camera = [row[:3] for row in t_base_camera[:3]]
        ray_base = _matvec3(rotation_base_camera, ray_camera)
        camera_base = [t_base_camera[index][3] for index in range(3)]

        board_origin_base = [
            self.t_base_board[index][3] for index in range(3)]
        board_normal_base = [
            self.t_base_board[index][2] for index in range(3)]
        surface_origin_base = [
            board_origin_base[index] -
            self.surface_height_mm * board_normal_base[index]
            for index in range(3)]
        denominator = _dot(board_normal_base, ray_base)
        if abs(denominator) < 1e-9:
            raise ValueError("相机射线与标定板平面近似平行")
        ray_scale = _dot(
            board_normal_base,
            [surface_origin_base[index] - camera_base[index]
             for index in range(3)],
        ) / denominator
        if ray_scale <= 0.0:
            raise ValueError("标定板交点位于相机后方")
        point_base = [
            camera_base[index] + ray_scale * ray_base[index]
            for index in range(3)]
        # ``ray_scale`` applies to the original camera-frame ray as well.
        # Expose the same physical point in Camera coordinates so the grasp
        # preflight can print and audit the complete Camera -> Base chain.
        point_camera = [ray_scale * ray_camera[index] for index in range(3)]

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
        # 旧板面命令补偿由指针触点拟合；它没有随此次视觉重标定复验。
        # 保持只读投影，不给出会被误用的自动运动命令。
        command = None
        return {
            "pixel": [float(pixel[0]), float(pixel[1])],
            "joints_deg": [float(value) for value in joints_deg],
            "base_mm": point_base,
            "camera_mm": point_camera,
            "board_surface_mm": point_board,
            "surface_height_prior_mm": self.surface_height_mm,
            "height_measured": False,
            "projection_model": "ray_intersection_with_known_height_plane",
            "coordinate_frame": "dummy_base_mm",
            "grasp_verified": False,
            "inside_board": inside_board,
            "inside_validated_region": inside_validated,
            # 仅供下一阶段预览；此字段不会触发运动。
            "reference_command_board_mm": command,
            "reference_command_z_mm": (
                REFERENCE_COMMAND_Z_MM if self.surface_height_mm == 0.0 else None),
            "camera_origin_base_mm": camera_base,
            "actuation_enabled": False,
            "calibration_model": "effective_camera_mount_pose_linear_in_j5",
        }
