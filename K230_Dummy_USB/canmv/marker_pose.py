"""400x240 相机中的定向方框 -> 25 mm 正方体位姿；纯 Python 数学。

记号 T_a_b：b 坐标系在 a 中的位姿，p_a = T_a_b * p_b (列向量)。
Camera: +X 图像右、+Y 图像下、+Z 光轴向前；Marker: +X 图案右、
+Y 图案上、+Z 从方块表面朝外；Cube: 原点在几何中心、轴沿棱。
长度 mm、内部角度 rad。P0..P3 = 左下、右下、右上、左上。
本模块不采集图像，不导入机器人控制模块，也不发送运动命令。
"""

import math

from vision_geometry import CAMERA_MATRIX, DIST_COEFFS, undistort_pixel_to_ray


_EPS = 1e-12


def _finite(value):
    return not (math.isnan(value) or math.isinf(value))


_FACE_AXES = {
    "+Z": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    "-Z": ((-1, 0, 0), (0, 1, 0), (0, 0, -1)),
    "+X": ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
    "-X": ((0, -1, 0), (0, 0, 1), (-1, 0, 0)),
    "+Y": ((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
    "-Y": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
}


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _norm(v):
    return math.sqrt(_dot(v, v))


def _hypot2(x, y):
    # CanMV v1.8 math lacks hypot(), despite exposing most CPython math APIs.
    return math.sqrt(x * x + y * y)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _unit(v):
    length = _norm(v)
    if length < _EPS:
        raise ValueError("zero-length vector")
    return tuple(value / length for value in v)


def _matmul3(a, b):
    # 显式展开：PnP 每次迭代都调用，MicroPython 下生成器 sum 很慢。
    b0, b1, b2 = b[0], b[1], b[2]
    rows = []
    for row in a:
        x, y, z = row[0], row[1], row[2]
        rows.append([x * b0[0] + y * b1[0] + z * b2[0],
                     x * b0[1] + y * b1[1] + z * b2[1],
                     x * b0[2] + y * b1[2] + z * b2[2]])
    return rows


def matmul4(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4))
             for j in range(4)] for i in range(4)]


def build_transform(rotation, translation_mm):
    """由 R_a_b、t_a_b 构造把 b 点转换到 a 的 T_a_b。"""
    if len(rotation) != 3 or any(len(row) != 3 for row in rotation):
        raise ValueError("rotation must be 3x3")
    if len(translation_mm) != 3:
        raise ValueError("translation must have 3 values")
    rows = []
    for i in range(3):
        rows.append([float(rotation[i][j]) for j in range(3)] +
                    [float(translation_mm[i])])
    rows.append([0.0, 0.0, 0.0, 1.0])
    return rows


def invert_transform(T_a_b):
    """只对刚体变换求逆：[R^T, -R^T t]，不调用通用矩阵逆。"""
    rotation = [[T_a_b[j][i] for j in range(3)] for i in range(3)]
    translation = [-sum(rotation[i][j] * T_a_b[j][3] for j in range(3))
                   for i in range(3)]
    return build_transform(rotation, translation)


def marker_points(marker_size_mm):
    half = float(marker_size_mm) / 2.0
    if half <= 0.0 or not _finite(half):
        raise ValueError("marker_size_mm must be positive and finite")
    return ((-half, -half, 0.0), (half, -half, 0.0),
            (half, half, 0.0), (-half, half, 0.0))


def build_T_marker_cube(cube_size_mm, marker_face="+Z",
                        inplane_rot_deg=0, marker_offset_mm=(0.0, 0.0)):
    """返回 Cube 相对于 Marker 的 T_marker_cube。

    _FACE_AXES 给出 0° 时 Marker 的 X/Y/Z 轴在 Cube 中的方向；
    依右手系 X×Y=Z 构造，其 Z 始终是所选面的向外法向。
    面内角绕 Marker +Z 旋转。Marker 中心相对面中心的偏移按旋转后
    Marker X/Y 计，因此无论选哪一面，Cube 中心在 Marker 中都是
    (-offset_x, -offset_y, -cube_size/2)。
    """
    size = float(cube_size_mm)
    if size <= 0.0 or not _finite(size):
        raise ValueError("cube_size_mm must be positive and finite")
    if marker_face not in _FACE_AXES:
        raise ValueError("marker_face must be one of +/-X,Y,Z")
    if len(marker_offset_mm) != 2:
        raise ValueError("marker_offset_mm must have two values")
    angle = math.radians(float(inplane_rot_deg))
    cosine, sine = math.cos(angle), math.sin(angle)
    x0, y0, z0 = _FACE_AXES[marker_face]
    x = tuple(cosine * x0[i] + sine * y0[i] for i in range(3))
    y = tuple(-sine * x0[i] + cosine * y0[i] for i in range(3))
    R_cube_marker = [[x[i], y[i], z0[i]] for i in range(3)]
    offset_x, offset_y = (float(value) for value in marker_offset_mm)
    t_cube_marker = [z0[i] * size / 2.0 + x[i] * offset_x + y[i] * offset_y
                     for i in range(3)]
    return invert_transform(build_transform(R_cube_marker, t_cube_marker))


def marker_pose_to_cube_pose(T_camera_marker, T_marker_cube):
    """T_camera_cube = T_camera_marker * T_marker_cube。"""
    return matmul4(T_camera_marker, T_marker_cube)


def rpy_to_rotation(roll_rad, pitch_rad, yaw_rad):
    """ZYX: R = Rz(yaw) Ry(pitch) Rx(roll)。"""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def rotation_matrix_to_rpy(rotation):
    """ZYX RPY(rad) 与万向锁标志；RPY 仅供显示。"""
    pitch = math.atan2(-rotation[2][0],
                       _hypot2(rotation[0][0], rotation[1][0]))
    gimbal = abs(math.cos(pitch)) < 1e-6
    if gimbal:
        roll = 0.0
        yaw = math.atan2(-rotation[0][1], rotation[1][1])
    else:
        roll = math.atan2(rotation[2][1], rotation[2][2])
        yaw = math.atan2(rotation[1][0], rotation[0][0])
    return (roll, pitch, yaw), gimbal


def rodrigues(vector_rad):
    angle = _norm(vector_rad)
    if angle < 1e-10:
        a = 1.0 - angle * angle / 6.0
        b = 0.5 - angle * angle / 24.0
    else:
        a = math.sin(angle) / angle
        b = (1.0 - math.cos(angle)) / (angle * angle)
    x, y, z = vector_rad
    skew = ((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0))
    skew2 = _matmul3(skew, skew)
    return [[(1.0 if i == j else 0.0) + a * skew[i][j] + b * skew2[i][j]
             for j in range(3)] for i in range(3)]


def _solve_linear(matrix, rhs):
    """部分主元高斯消元；显式循环（无 lambda/生成器）以适配 MicroPython。"""
    n = len(rhs)
    rows = [[float(matrix[i][j]) for j in range(n)] + [float(rhs[i])]
            for i in range(n)]
    for column in range(n):
        pivot = column
        best = abs(rows[column][column])
        for i in range(column + 1, n):
            value = abs(rows[i][column])
            if value > best:
                pivot, best = i, value
        if best < 1e-15:
            raise ValueError("singular linear system")
        rows[column], rows[pivot] = rows[pivot], rows[column]
        pivot_row = rows[column]
        divisor = pivot_row[column]
        for j in range(column, n + 1):
            pivot_row[j] /= divisor
        for i in range(column + 1, n):
            row = rows[i]
            factor = row[column]
            if factor != 0.0:
                for j in range(column, n + 1):
                    row[j] -= factor * pivot_row[j]
    result = [0.0] * n
    for i in range(n - 1, -1, -1):
        row = rows[i]
        value = row[n]
        for j in range(i + 1, n):
            value -= row[j] * result[j]
        result[i] = value
    return result


def _homography_start(corners_px, points_mm, camera_matrix, dist_coeffs):
    rows, values = [], []
    for point, pixel in zip(points_mm, corners_px):
        X, Y = point[0], point[1]
        x, y, _ = undistort_pixel_to_ray(pixel, camera_matrix, dist_coeffs)
        rows.append([X, Y, 1.0, 0.0, 0.0, 0.0, -x * X, -x * Y])
        values.append(x)
        rows.append([0.0, 0.0, 0.0, X, Y, 1.0, -y * X, -y * Y])
        values.append(y)
    h = _solve_linear(rows, values) + [1.0]
    h1 = (h[0], h[3], h[6])
    h2 = (h[1], h[4], h[7])
    scale = (_norm(h1) + _norm(h2)) / 2.0
    if scale < _EPS:
        raise ValueError("degenerate homography")
    sign = 1.0 if h[8] / scale > 0.0 else -1.0
    r1 = _unit([sign * value for value in h1])
    h2_orth = [sign * h2[i] - _dot(h2, r1) * sign * r1[i]
               for i in range(3)]
    r2 = _unit(h2_orth)
    r3 = _cross(r1, r2)
    rotation = [[r1[i], r2[i], r3[i]] for i in range(3)]
    translation = [sign * h[i] / scale for i in (2, 5, 8)]
    return rotation, translation


def _mirror_start(rotation, translation):
    normal = [rotation[i][2] for i in range(3)]
    sight = _unit(translation)
    component = _dot(normal, sight)
    reflected = [2.0 * component * sight[i] - normal[i] for i in range(3)]
    axis = _cross(normal, reflected)
    sine = _norm(axis)
    cosine = max(-1.0, min(1.0, _dot(normal, reflected)))
    if sine < 1e-10:
        return [row[:] for row in rotation], translation[:]
    angle = math.atan2(sine, cosine)
    omega = [axis[i] * angle / sine for i in range(3)]
    return _matmul3(rodrigues(omega), rotation), translation[:]


def _project_one(point_camera_mm, camera_matrix, dist_coeffs):
    X, Y, Z = point_camera_mm
    if Z <= 0.0 or not _finite(Z):
        return None
    x, y = X / Z, Y / Z
    k1, k2, p1, p2, k3 = dist_coeffs[:5]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return (camera_matrix[0][0] * xd + camera_matrix[0][2],
            camera_matrix[1][1] * yd + camera_matrix[1][2])


def project_points(T_camera_object, points_mm,
                   camera_matrix=CAMERA_MATRIX, dist_coeffs=DIST_COEFFS):
    """含 k1,k2,p1,p2,k3 的前向投影；相机后方的点返回 None。"""
    projected = []
    for point in points_mm:
        camera = [sum(T_camera_object[i][j] * point[j] for j in range(3)) +
                  T_camera_object[i][3] for i in range(3)]
        projected.append(_project_one(camera, camera_matrix, dist_coeffs))
    return projected


def calculate_reprojection_error(corners_px, T_camera_marker, points_mm,
                                 camera_matrix=CAMERA_MATRIX,
                                 dist_coeffs=DIST_COEFFS):
    projected = project_points(T_camera_marker, points_mm,
                               camera_matrix, dist_coeffs)
    if any(point is None for point in projected):
        return float("inf"), float("inf")
    errors = [_hypot2(corners_px[i][0] - projected[i][0],
                      corners_px[i][1] - projected[i][1])
              for i in range(len(points_mm))]
    return sum(errors) / len(errors), max(errors)


def _residuals_jacobian(rotation, translation, corners_px, points_mm,
                        camera_matrix, dist_coeffs):
    """一次投影同时得到残差 r=观测-预测、解析雅可比 J=d预测/d参数 和 Σr²。

    参数为左乘旋转增量 ω（R' = exp(ω)R）与平移 t：
    dP/dω = -[R·X]×，dP/dt = I；再链式乘以针孔+畸变的导数。
    解析雅可比既省去数值差分的 6 次额外投影，也避免板端单精度下
    差分步长难以兼顾精度与噪声的问题。显式循环而非生成器：MicroPython 更快。
    """
    fx, cx = camera_matrix[0][0], camera_matrix[0][2]
    fy, cy = camera_matrix[1][1], camera_matrix[1][2]
    k1, k2, p1, p2, k3 = dist_coeffs[:5]
    r00, r01, r02 = rotation[0]
    r10, r11, r12 = rotation[1]
    r20, r21, r22 = rotation[2]
    tx, ty, tz = translation
    residuals = []
    jacobian = []
    cost = 0.0
    for index in range(len(points_mm)):
        X, Y, Z = points_mm[index]
        ax = r00 * X + r01 * Y + r02 * Z
        ay = r10 * X + r11 * Y + r12 * Z
        az = r20 * X + r21 * Y + r22 * Z
        px, py, pz = ax + tx, ay + ty, az + tz
        if pz <= 0.0 or not _finite(pz):
            return None
        inv_z = 1.0 / pz
        x, y = px * inv_z, py * inv_z
        xx, yy, xy = x * x, y * y, x * y
        r2 = xx + yy
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        d_radial = k1 + r2 * (2.0 * k2 + 3.0 * k3 * r2)
        xd = x * radial + 2.0 * p1 * xy + p2 * (r2 + 2.0 * xx)
        yd = y * radial + p1 * (r2 + 2.0 * yy) + 2.0 * p2 * xy
        observed = corners_px[index]
        ru = observed[0] - (fx * xd + cx)
        rv = observed[1] - (fy * yd + cy)
        residuals.append(ru)
        residuals.append(rv)
        cost += ru * ru + rv * rv
        # 畸变坐标对归一化坐标的导数。
        dxd_dx = radial + 2.0 * xx * d_radial + 2.0 * p1 * y + 6.0 * p2 * x
        dxd_dy = 2.0 * xy * d_radial + 2.0 * p1 * x + 2.0 * p2 * y
        dyd_dx = dxd_dy
        dyd_dy = radial + 2.0 * yy * d_radial + 6.0 * p1 * y + 2.0 * p2 * x
        # 像素对相机点 P 的导数：d(u,v)/d(x,y) · d(x,y)/dP。
        dx_dpx, dx_dpz = inv_z, -x * inv_z
        dy_dpy, dy_dpz = inv_z, -y * inv_z
        du_dpx = fx * dxd_dx * dx_dpx
        du_dpy = fx * dxd_dy * dy_dpy
        du_dpz = fx * (dxd_dx * dx_dpz + dxd_dy * dy_dpz)
        dv_dpx = fy * dyd_dx * dx_dpx
        dv_dpy = fy * dyd_dy * dy_dpy
        dv_dpz = fy * (dyd_dx * dx_dpz + dyd_dy * dy_dpz)
        # dP = ω × a，a = R·X：ω 各分量对应列 e×a 为
        # (0,-az,ay), (az,0,-ax), (-ay,ax,0)。
        jacobian.append((du_dpz * ay - du_dpy * az,
                         du_dpx * az - du_dpz * ax,
                         du_dpy * ax - du_dpx * ay,
                         du_dpx, du_dpy, du_dpz))
        jacobian.append((dv_dpz * ay - dv_dpy * az,
                         dv_dpx * az - dv_dpz * ax,
                         dv_dpy * ax - dv_dpx * ay,
                         dv_dpx, dv_dpy, dv_dpz))
    return residuals, jacobian, cost


def _normal_equations(jacobian, residuals):
    hessian = [[0.0] * 6 for _ in range(6)]
    gradient = [0.0] * 6
    for row in range(len(residuals)):
        values = jacobian[row]
        residual = residuals[row]
        for i in range(6):
            value = values[i]
            if value == 0.0:
                continue
            gradient[i] += value * residual
            hessian_row = hessian[i]
            for j in range(i, 6):
                hessian_row[j] += value * values[j]
    for i in range(6):
        for j in range(i):
            hessian[i][j] = hessian[j][i]
    return hessian, gradient


def _refine(initial_rotation, initial_translation, corners_px, points_mm,
            camera_matrix, dist_coeffs, max_iterations):
    """6 参数 Levenberg-Marquardt；旋转增量左乘 Rodrigues。

    被接受的试探步的残差与雅可比直接作为下一轮的线性化点，
    每轮通常只需 1 次投影（旧版数值差分每轮至少 7 次）。
    返回 (T, converged)；用尽迭代仍未收敛时 converged=False。
    """
    rotation = [row[:] for row in initial_rotation]
    translation = list(initial_translation)
    state = _residuals_jacobian(rotation, translation, corners_px, points_mm,
                                camera_matrix, dist_coeffs)
    if state is None:
        return None, False
    residual, jacobian, error = state
    damping = 1e-3
    converged = False
    for _ in range(max_iterations):
        hessian, gradient = _normal_equations(jacobian, residual)
        accepted = False
        # 远处小码、单应初值差时需较大阻尼才被接受（合成实测最多 5 次）。
        for _attempt in range(6):
            regularized = [row[:] for row in hessian]
            for i in range(6):
                regularized[i][i] += damping * max(hessian[i][i], 1e-7)
            try:
                delta = _solve_linear(regularized, gradient)
            except ValueError:
                damping *= 10.0
                continue
            new_rotation = _matmul3(rodrigues(delta[:3]), rotation)
            new_translation = [translation[i] + delta[3 + i]
                               for i in range(3)]
            trial = _residuals_jacobian(new_rotation, new_translation,
                                        corners_px, points_mm,
                                        camera_matrix, dist_coeffs)
            if trial is not None and trial[2] < error:
                decrease = error - trial[2]
                rotation, translation = new_rotation, new_translation
                residual, jacobian, error = trial
                damping = max(1e-8, damping / 3.0)
                accepted = True
                break
            damping *= 10.0
        if not accepted:
            # 任何阻尼都无法再下降：已在（数值精度内的）极小点。
            converged = True
            break
        # 板端单精度下步长不会小到 1e-8，以相对下降量判断收敛。
        step_rot = max(abs(delta[0]), abs(delta[1]), abs(delta[2]))
        step_t = max(abs(delta[3]), abs(delta[4]), abs(delta[5]))
        if ((step_rot < 1e-7 and step_t < 1e-5) or
                decrease <= 1e-9 * error + 1e-14):
            converged = True
            break
    return build_transform(rotation, translation), converged


def _physical(T_camera_marker):
    if T_camera_marker is None:
        return False
    if not all(_finite(value) for row in T_camera_marker for value in row):
        return False
    t = [T_camera_marker[i][3] for i in range(3)]
    normal = [T_camera_marker[i][2] for i in range(3)]
    return t[2] > 0.0 and _dot(normal, t) < 0.0


def estimate_marker_pose(corners_px, marker_size_mm,
                         camera_matrix=CAMERA_MATRIX, dist_coeffs=DIST_COEFFS,
                         max_iterations=20):
    """4 个有序角点的平面 PnP，返回最佳解、次解和歧义比。

    次解从标记法向相对中心视线的镜像初始化，然后独立精化；近正视或
    低分辨率时两解可能合并，此时 ratio=1，明确标记姿态不可信。
    """
    if len(corners_px) != 4:
        raise ValueError("exactly four ordered corners required")
    points_mm = marker_points(marker_size_mm)
    initial_R, initial_t = _homography_start(
        corners_px, points_mm, camera_matrix, dist_coeffs)
    second_R, second_t = _mirror_start(initial_R, initial_t)
    candidates = []
    all_converged = True
    for rotation, translation in ((initial_R, initial_t),
                                  (second_R, second_t)):
        T, converged = _refine(rotation, translation, corners_px, points_mm,
                               camera_matrix, dist_coeffs, max_iterations)
        all_converged = all_converged and converged
        if _physical(T):
            mean, maximum = calculate_reprojection_error(
                corners_px, T, points_mm, camera_matrix, dist_coeffs)
            candidates.append((mean, maximum, T))
    if not candidates:
        raise ValueError("no physically valid PnP solution")
    candidates.sort(key=lambda item: item[0])
    best = candidates[0]
    second = candidates[1] if len(candidates) > 1 else None
    ratio = (max(1.0, second[0] / max(best[0], 1e-9))
             if second else float("inf"))
    if not all_converged:
        # 未收敛的候选误差偏大，会让错误分支显得“明显更好”（合成实测
        # 10 次迭代时曾以 ratio=2.5 选中偏 120° 的解）；比值不可信。
        ratio = 1.0
    return {"T_camera_marker": best[2], "reproj_err_px": best[0],
            "reproj_err_max_px": best[1],
            "T_camera_marker_second": second[2] if second else None,
            "ambiguity_ratio": ratio, "converged": all_converged}


def _clamped_reader(read_gray, image_size):
    width, height = image_size

    def pixel(x, y):
        x = 0 if x < 0 else (width - 1 if x >= width else x)
        y = 0 if y < 0 else (height - 1 if y >= height else y)
        return read_gray(x, y)

    return pixel


def _scan_edge_points(ax, ay, bx, by, nx, ny, pixel, search_px,
                      min_contrast):
    """沿整像素行（近竖直边）或列（近水平边）取亚像素边缘点。

    模糊直边的 50% 等值线就是边线本身，所以剖面不必沿法向：逐行/逐列
    只读整数像素即可求得边线上的点，免去双线性插值（板端主要耗时），
    且每行都是一个样本，样本数比固定 8 个法向剖面更多。
    仍只取边长 20%～80% 段，避开角点附近两条边模糊叠加。
    """
    points = []
    vertical = abs(nx) >= abs(ny)
    # 主扫描轴：近竖直边沿 x 扫描、逐行取样；近水平边相反。
    along_a, along_b = (ay, by) if vertical else (ax, bx)
    cross_a, cross_b = (ax, bx) if vertical else (ay, by)
    span = along_b - along_a
    if abs(span) < 1e-9:
        return points
    slope = (cross_b - cross_a) / span
    normal = nx if vertical else ny
    direction = 1 if normal > 0.0 else -1
    reach = int(math.ceil(search_px / abs(normal)))
    first = along_a + 0.2 * span
    last = along_a + 0.8 * span
    lo = int(math.ceil(min(first, last)))
    hi = int(math.floor(max(first, last)))
    for along in range(lo, hi + 1):
        base = int(math.floor(cross_a + (along - along_a) * slope + 0.5))
        if vertical:
            profile = [pixel(base + direction * k, along)
                       for k in range(-reach, reach + 1)]
        else:
            profile = [pixel(along, base + direction * k)
                       for k in range(-reach, reach + 1)]
        offset = _edge_crossing(profile, 1.0, reach, min_contrast)
        if offset is None:
            continue
        cross = base + direction * offset
        points.append((cross, float(along)) if vertical
                      else (float(along), cross))
    return points


def _edge_crossing(profile, step, search_px, min_contrast):
    """黑框向外的暗→亮跳变；返回相对剖面中心的偏移（单位同 step）。

    只接受向外变亮的梯度：向内一格是码元内边（亮→暗）。向外越过
    2.5 mm 白边后，若方块侧面/标定板比白边更亮，也会出现第二个暗→亮
    跳变，因此取“最靠内”的强梯度峰，而非全局最大值。
    位置取梯度峰的抛物线插值，不依赖两侧平台电平：白边只有 2～3 px 宽、
    外侧背景更亮时，50% 交点法的“亮电平”会被背景抬高而偏移（合成
    真值中曾因此使一个角偏 0.57 px 并误选分支）。
    """
    count = len(profile)
    gradients = [0.0] * count
    for i in range(1, count - 1):
        gradients[i] = profile[i + 1] - profile[i - 1]
    strongest = max(gradients)
    if strongest <= 0.0:
        return None
    peak = -1
    for i in range(1, count - 1):
        if (gradients[i] >= 0.5 * strongest and
                gradients[i] >= gradients[i - 1] and
                gradients[i] >= gradients[i + 1]):
            peak = i
            break
    if peak < 0:
        return None
    window = max(1, int(round(2.0 / step)))
    dark = min(profile[max(0, peak - window):peak + 1])
    bright = max(profile[peak:min(count, peak + window + 1)])
    if bright - dark < min_contrast:
        return None
    center = gradients[peak]
    # 台阶检测：孤立模糊边在峰外 2～3 个样本处梯度已很小；若仍强烈上升，
    # 说明白边被透视压到 1～2 px、黑→白与白→更亮背景两级台阶融在一起，
    # 峰值会落在两者之间。此时宁可丢弃样本（合成应力集误接受 6/100→0）。
    for j in (peak + 2, peak + 3):
        if j < count - 1 and gradients[j] > 0.5 * center:
            return None
    before, after = gradients[peak - 1], gradients[peak + 1]
    curvature = before - 2.0 * center + after
    frac = 0.5 * (before - after) / curvature if abs(curvature) > 1e-9 else 0.0
    frac = -0.5 if frac < -0.5 else (0.5 if frac > 0.5 else frac)
    return -search_px + (peak + frac) * step


def _fit_line(points):
    """总最小二乘直线：返回 (质心, 单位方向)；剔除一次离群点。"""
    for _pass in range(2):
        count = len(points)
        if count < 3:
            return None
        mx = sum(p[0] for p in points) / count
        my = sum(p[1] for p in points) / count
        sxx = sum((p[0] - mx) ** 2 for p in points)
        syy = sum((p[1] - my) ** 2 for p in points)
        sxy = sum((p[0] - mx) * (p[1] - my) for p in points)
        angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        direction = (math.cos(angle), math.sin(angle))
        residuals = [abs((p[0] - mx) * direction[1] -
                         (p[1] - my) * direction[0]) for p in points]
        limit = max(0.6, 3.0 * sorted(residuals)[count // 2])
        kept = [p for p, r in zip(points, residuals) if r <= limit]
        if len(kept) == count:
            break
        points = kept
    return (mx, my), direction


def _intersect(first, second):
    (x1, y1), (dx1, dy1) = first
    (x2, y2), (dx2, dy2) = second
    cross = dx1 * dy2 - dy1 * dx2
    if abs(cross) < 0.2:  # 夹角 < 约 11.5°，交点数值不稳定。
        return None
    a = ((x2 - x1) * dy2 - (y2 - y1) * dx2) / cross
    return (x1 + a * dx1, y1 + a * dy1)


def refine_corners_by_edges(corners_px, read_gray, image_size=(400, 240),
                            search_px=3.5, min_contrast=8.0,
                            max_shift_px=2.5):
    """用 Marker 黑色外框四条边的亚像素边缘点拟合直线，求交得角点。

    corners_px 是按 P0..P3 循环顺序的整数角点（CanMV 已重排）；
    read_gray(x, y) 返回整数像素灰度。比 cornerSubPix 更适合方块外角：
    后者为棋盘 X 角设计，对 L 形外角有系统偏置（同帧实测双解比下降）。
    任一边点数不足、交点异常或移动超过 max_shift_px 时返回 None，
    调用方必须拒绝本帧，不得退回整数角点（整数角点常选错平面双解）。
    """
    if len(corners_px) != 4:
        raise ValueError("exactly four ordered corners required")
    pixel = _clamped_reader(read_gray, image_size)
    center_x = sum(p[0] for p in corners_px) / 4.0
    center_y = sum(p[1] for p in corners_px) / 4.0
    lines = []
    for index in range(4):
        ax, ay = corners_px[index]
        bx, by = corners_px[(index + 1) % 4]
        dx, dy = bx - ax, by - ay
        length = _hypot2(dx, dy)
        if length < 6.0:
            return None
        nx, ny = dy / length, -dx / length
        if (nx * ((ax + bx) / 2.0 - center_x) +
                ny * ((ay + by) / 2.0 - center_y)) < 0.0:
            nx, ny = -nx, -ny
        points = _scan_edge_points(ax, ay, bx, by, nx, ny, pixel,
                                   search_px, min_contrast)
        # 约 60% 边长内的行/列数；至少一半成功且不少于 3 点。
        expected = max(1, int(0.6 * max(abs(dx), abs(dy))))
        if len(points) < max(3, expected // 2):
            return None
        line = _fit_line(points)
        if line is None:
            return None
        lines.append(line)
    refined = []
    for index in range(4):
        corner = _intersect(lines[index - 1], lines[index])
        if corner is None:
            return None
        if _hypot2(corner[0] - corners_px[index][0],
                   corner[1] - corners_px[index][1]) > max_shift_px:
            return None
        refined.append(corner)
    return tuple(refined)


def rotation_to_quaternion(rotation):
    trace = rotation[0][0] + rotation[1][1] + rotation[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = (0.25 * s, (rotation[2][1] - rotation[1][2]) / s,
             (rotation[0][2] - rotation[2][0]) / s,
             (rotation[1][0] - rotation[0][1]) / s)
    else:
        axis = max(range(3), key=lambda i: rotation[i][i])
        if axis == 0:
            s = math.sqrt(max(0.0, 1.0 + rotation[0][0] -
                              rotation[1][1] - rotation[2][2])) * 2.0
            q = ((rotation[2][1] - rotation[1][2]) / s, 0.25 * s,
                 (rotation[0][1] + rotation[1][0]) / s,
                 (rotation[0][2] + rotation[2][0]) / s)
        elif axis == 1:
            s = math.sqrt(max(0.0, 1.0 + rotation[1][1] -
                              rotation[0][0] - rotation[2][2])) * 2.0
            q = ((rotation[0][2] - rotation[2][0]) / s,
                 (rotation[0][1] + rotation[1][0]) / s, 0.25 * s,
                 (rotation[1][2] + rotation[2][1]) / s)
        else:
            s = math.sqrt(max(0.0, 1.0 + rotation[2][2] -
                              rotation[0][0] - rotation[1][1])) * 2.0
            q = ((rotation[1][0] - rotation[0][1]) / s,
                 (rotation[0][2] + rotation[2][0]) / s,
                 (rotation[1][2] + rotation[2][1]) / s, 0.25 * s)
    length = math.sqrt(sum(value * value for value in q))
    return tuple(value / length for value in q)


def quaternion_to_rotation(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
             2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
             2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w),
             1 - 2 * (x * x + y * y)]]


class PoseFilter:
    """位置 EMA + 四元数 nlerp；丢失后输出无效。"""

    def __init__(self, alpha=0.25, max_lost_frames=3,
                 jump_reset_mm=30.0, jump_reset_deg=30.0):
        self.alpha = float(alpha)
        if not 0.0 < self.alpha <= 1.0:
            raise ValueError("alpha must be in (0,1]")
        self.max_lost_frames = int(max_lost_frames)
        self.jump_reset_mm = float(jump_reset_mm)
        self.jump_reset_rad = math.radians(float(jump_reset_deg))
        self.T_camera_cube = None
        self.lost_count = 0
        self.state = "LOST"
        self.valid = False

    def update(self, raw_pose):
        if raw_pose is None:
            self.valid = False
            self.lost_count += 1
            if self.T_camera_cube is not None and self.lost_count <= self.max_lost_frames:
                self.state = "HOLD"
            else:
                self.T_camera_cube = None
                self.state = "LOST"
            return self.T_camera_cube
        self.valid = True
        self.state = "FOUND"
        self.lost_count = 0
        if self.T_camera_cube is None:
            self.T_camera_cube = [row[:] for row in raw_pose]
            return self.T_camera_cube
        old = self.T_camera_cube
        distance = math.sqrt(sum((raw_pose[i][3] - old[i][3]) ** 2
                                 for i in range(3)))
        old_q = rotation_to_quaternion([row[:3] for row in old[:3]])
        new_q = rotation_to_quaternion([row[:3] for row in raw_pose[:3]])
        dot = sum(old_q[i] * new_q[i] for i in range(4))
        if dot < 0.0:
            new_q = tuple(-value for value in new_q)
            dot = -dot
        angle = 2.0 * math.acos(min(1.0, dot))
        if distance > self.jump_reset_mm or angle > self.jump_reset_rad:
            self.T_camera_cube = [row[:] for row in raw_pose]
            return self.T_camera_cube
        q = [(1.0 - self.alpha) * old_q[i] + self.alpha * new_q[i]
             for i in range(4)]
        length = math.sqrt(sum(value * value for value in q))
        rotation = quaternion_to_rotation([value / length for value in q])
        translation = [(1.0 - self.alpha) * old[i][3] +
                       self.alpha * raw_pose[i][3] for i in range(3)]
        self.T_camera_cube = build_transform(rotation, translation)
        return self.T_camera_cube


def camera_cube_to_base(T_camera_cube, joints_deg):
    """只读预留接口：复用现有 J5 修正的 T_base_camera 链，绝不发运动命令。"""
    from dummy_kinematics import forward_kinematics
    from vision_geometry import T_WRIST_CAMERA, _j5_camera_delta
    T_base_wrist = forward_kinematics(joints_deg)["T_base_wrist_before_j6"]
    T_base_camera = matmul4(
        matmul4(T_base_wrist, T_WRIST_CAMERA),
        _j5_camera_delta(joints_deg[4]))
    return matmul4(T_base_camera, T_camera_cube)
