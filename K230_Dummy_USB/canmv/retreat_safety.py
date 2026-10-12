"""自动退离的纯数学检查。导入、检查均不连接或控制机械臂。

与夹爪TCP验收分开：允许预览未验收偏移，但执行必须有实测碰撞包络、
不确定度和工作空间确认。不能用“中心点抬高”代替夹指扫碰检查。
"""

import math

try:
    from dummy_kinematics import forward_kinematics
except ImportError:
    from .dummy_kinematics import forward_kinematics


JOINT_MIN = (-170., -75., 35., -180., -120., -720.)
JOINT_MAX = (170., 90., 180., 180., 120., 720.)
MAX_SEGMENT_DEG = 0.5
MAX_PATH_JOINT_DELTA_DEG = 35.
MAX_WAYPOINTS = 160
REQUIRED_COMPONENTS = ("left_finger", "right_finger", "gripper_body", "camera")


def vector(value, size, name):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError("%s必须包含%d个数值" % (name, size))
    result = []
    for item in value:
        if isinstance(item, bool):
            raise ValueError("%s不能使用布尔值" % name)
        try:
            number = float(item)
        except (ValueError, TypeError):
            raise ValueError("%s必须为数值" % name)
        if math.isnan(number) or math.isinf(number):
            raise ValueError("%s必须为有限数值" % name)
        result.append(number)
    return result


def joints(value):
    q = vector(value, 6, "关节角")
    if any(q[i] < JOINT_MIN[i] or q[i] > JOINT_MAX[i] for i in range(6)):
        raise ValueError("关节角超限")
    return q


def board_transform(value):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError("板变换必须为4x4")
    matrix = [vector(row, 4, "板变换") for row in value]
    if any(abs(matrix[3][i] - (1. if i == 3 else 0.)) > 1e-6 for i in range(4)):
        raise ValueError("板变换末行无效")
    for i in range(3):
        for j in range(3):
            if abs(sum(matrix[k][i] * matrix[k][j] for k in range(3)) -
                   (1. if i == j else 0.)) > 1e-4:
                raise ValueError("板变换旋转非正交")
    r = matrix
    det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) -
           r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) +
           r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
    if abs(det - 1.) > 1e-4:
        raise ValueError("板变换必须为右手刚体变换")
    return matrix


def point_board(matrix, point_base):
    delta = [point_base[i] - matrix[i][3] for i in range(3)]
    return [sum(matrix[k][i] * delta[k] for k in range(3)) for i in range(3)]


def tool_center_board(q, offset, matrix):
    pose = forward_kinematics(q)
    offset = vector(offset, 3, "夹持中心偏移")
    point = [pose["position_mm"][i] + sum(
        pose["rotation_matrix"][i][j] * offset[j] for j in range(3))
             for i in range(3)]
    return point_board(matrix, point)


def profile_block_reasons(profile):
    """未实测的模板只能预览，不从照片自动臆测尺寸或间隙。"""
    reasons = []
    if not isinstance(profile, dict):
        return ["missing_collision_profile"]
    measured = profile.get("measured") is True and bool(profile.get("measurement_source"))
    supervised = (
        profile.get("evidence_level") == "conservative_supervised_first_grasp" and
        profile.get("supervised_first_grasp") is True and
        isinstance(profile.get("engineering_sources"), list) and
        len(profile["engineering_sources"]) >= 3)
    if not measured and not supervised:
        reasons.append("collision_envelope_not_measured_or_conservatively_verified")
    if profile.get("workspace_clear_confirmed") is not True:
        reasons.append("workspace_not_confirmed_clear")
    if profile.get("arm_and_self_collision_reviewed") is not True:
        reasons.append("arm_and_self_collision_not_reviewed")
    if profile.get("cube_stationary_confirmed") is not True:
        reasons.append("cube_stationary_not_confirmed")
    components = profile.get("components", [])
    if not isinstance(components, list) or not 4 <= len(components) <= 12:
        reasons.append("missing_full_tool_components")
        return reasons
    names = [item.get("name") if isinstance(item, dict) else None for item in components]
    if any(name not in names for name in REQUIRED_COMPONENTS) or len(set(names)) != len(names):
        reasons.append("missing_or_duplicate_tool_components")
    try:
        bounds = vector(profile.get("cube_bounds_board_mm"), 6, "方块边界")
        if any(bounds[i + 3] <= bounds[i] for i in range(3)):
            raise ValueError("方块边界为空")
        margin = vector([profile.get("clearance_margin_mm"),
                         profile.get("geometry_uncertainty_mm")], 2, "安全余量")
        if not 0.2 <= margin[0] <= 20. or not 0. <= margin[1] <= 20.:
            raise ValueError("安全余量超限")
        for component in components:
            if not isinstance(component, dict):
                raise ValueError("碰撞包络无效")
            if component.get("frame") not in ("tcp", "wrist_before_j6"):
                raise ValueError("碰撞包络坐标系无效")
            if component.get("role", "tool") not in ("tool", "carried_object"):
                raise ValueError("碰撞包络角色无效")
            vector(component.get("center_mm"), 3, "包络中心")
            half = vector(component.get("half_size_mm"), 3, "包络半尺寸")
            if any(size <= 0. or size > 250. for size in half):
                raise ValueError("包络半尺寸无效")
            local_rotation = component.get("rotation_matrix")
            if local_rotation is not None:
                board_transform([
                    vector(local_rotation[0], 3, "局部旋转") + [0.],
                    vector(local_rotation[1], 3, "局部旋转") + [0.],
                    vector(local_rotation[2], 3, "局部旋转") + [0.],
                    [0., 0., 0., 1.],
                ])
    except (ValueError, TypeError):
        reasons.append("invalid_collision_profile_dimensions")
    return reasons


def _box_in_board(component, pose, matrix):
    transform = (pose["T_base_tcp"] if component["frame"] == "tcp"
                 else pose["T_base_wrist_before_j6"])
    center = component["center_mm"]
    base_center = [transform[i][3] + sum(transform[i][j] * center[j] for j in range(3))
                   for i in range(3)]
    local = component.get("rotation_matrix")
    if local is None:
        local = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    rotation = [[sum(matrix[k][i] * transform[k][axis] * local[axis][j]
                     for k in range(3) for axis in range(3))
                 for j in range(3)] for i in range(3)]
    return point_board(matrix, base_center), rotation, component["half_size_mm"]


def _boxes_intersect(center, rotation, half, obstacle_center, obstacle_half):
    """OBB/AABB分离轴检查；方块不是只检查二维中心距离。"""
    axes = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    box_axes = [[rotation[i][j] for i in range(3)] for j in range(3)]
    axes.extend(box_axes)
    for axis in box_axes:
        for k in range(3):
            unit = [1. if i == k else 0. for i in range(3)]
            axes.append([axis[1] * unit[2] - axis[2] * unit[1],
                         axis[2] * unit[0] - axis[0] * unit[2],
                         axis[0] * unit[1] - axis[1] * unit[0]])
    delta = [obstacle_center[i] - center[i] for i in range(3)]
    for axis in axes:
        if sum(x * x for x in axis) < 1e-12:
            continue
        distance = abs(sum(delta[i] * axis[i] for i in range(3)))
        radius = sum(half[j] * abs(sum(box_axes[j][i] * axis[i] for i in range(3)))
                     for j in range(3))
        obstacle_radius = sum(obstacle_half[i] * abs(axis[i]) for i in range(3))
        if distance > radius + obstacle_radius + 1e-7:
            return False
    return True


def segment_sampling_margin(start, target, profile, count):
    """相邻采样中点的保守运动界，避免仅检查离散姿态漏过薄障碍物。

    550mm覆盖REF连杆长度之和；再加包络最远角点到末端原点的距离。
    六轴角变化之和给出刚体点的保守弧长界。这个余量不能替代实测包络。
    """
    radius = 550. + max(
        math.sqrt(sum(x * x for x in item["center_mm"])) +
        math.sqrt(sum(x * x for x in item["half_size_mm"]))
        for item in profile["components"])
    angular_change = sum(math.radians(abs(target[i] - start[i])) for i in range(6))
    return radius * angular_change / (2. * count)


def check_pose(q, matrix, profile, sampling_margin_mm=0.):
    reasons = profile_block_reasons(profile)
    if reasons:
        return {"safe": False, "reasons": reasons}
    pose = forward_kinematics(joints(q))
    bounds = profile["cube_bounds_board_mm"]
    sampling = vector([sampling_margin_mm], 1, "采样余量")[0]
    if sampling < 0.:
        raise ValueError("采样余量不能为负")
    margin = profile["clearance_margin_mm"] + profile["geometry_uncertainty_mm"] + sampling
    obstacle_center = [(bounds[i + 3] + bounds[i]) / 2. for i in range(3)]
    obstacle_half = [(bounds[i + 3] - bounds[i]) / 2. + margin for i in range(3)]
    minimum = float("inf")
    for component in profile["components"]:
        center, rotation, half = _box_in_board(component, pose, matrix)
        lowest_height = -center[2] - sum(abs(rotation[2][j]) * half[j] for j in range(3))
        minimum = min(minimum, lowest_height)
        carried = component.get("role") == "carried_object"
        # A just-grasped object starts at the table and must move monotonically
        # upward; requiring the full uncertainty margin at the first sample
        # would make a safe escape mathematically impossible.  It may never
        # penetrate the board, while the robot tool still requires full margin.
        required_height = 0.0 if carried else margin
        if lowest_height < required_height:
            reasons.append("board_clearance:" + component["name"])
        if (not carried and
                _boxes_intersect(center, rotation, half, obstacle_center, obstacle_half)):
            reasons.append("cube_sweep:" + component["name"])
    return {"safe": not reasons, "reasons": reasons,
            "minimum_tool_board_clearance_mm": minimum,
            "required_clearance_mm": margin}


def validate_path(plan, interpolation_step_deg=0.05, cooperate=None):
    """重算MoveJ段内扫掠，不信任外部JSON中的execution_allowed布尔值。"""
    if plan.get("schema_version") != 1 or plan.get("phase") != "LIFT_CLEARANCE":
        raise ValueError("只支持近板抬升路径，不自动回resting")
    step = vector([interpolation_step_deg], 1, "插值步长")[0]
    if not 0.01 <= step <= 0.05:
        raise ValueError("插值检查步长无效")
    start = joints(plan["start_joints_deg"])
    path = plan.get("waypoints")
    if not isinstance(path, list) or not 1 <= len(path) <= MAX_WAYPOINTS:
        raise ValueError("路径长度无效")
    matrix = board_transform(plan["T_base_board"])
    offset = vector(plan["tool_grasp_offset_tool_mm"], 3, "工具偏移")
    profile = plan.get("collision_profile")
    reasons = profile_block_reasons(profile)
    geometry_available = not reasons
    reference = tool_center_board(start, offset, matrix)
    previous, minimum_height, maximum_lateral = start, float("inf"), 0.
    previous_height = -reference[2]
    previous_envelope_height = None
    sample_count = 0
    for waypoint in [start] + path:
        target = joints(waypoint)
        if any(abs(target[i] - start[i]) > 1e-6 for i in (1, 3, 5)):
            raise ValueError("抬升阶段必须保持J2/J4/J6，J6不是强制数值0")
        delta = max(abs(target[i] - previous[i]) for i in range(6))
        if delta > MAX_SEGMENT_DEG + 1e-6:
            raise ValueError("单段角度过大")
        if max(abs(target[i] - start[i]) for i in range(6)) > MAX_PATH_JOINT_DELTA_DEG:
            raise ValueError("总关节变化过大")
        count = max(1, int(math.ceil(delta / step)))
        sampling_margin = (segment_sampling_margin(previous, target, profile, count)
                           if geometry_available else 0.)
        for index in range(count + 1):
            sample_count += 1
            if cooperate is not None and sample_count % 32 == 0:
                cooperate()
            t = index / count
            q = [previous[i] + t * (target[i] - previous[i]) for i in range(6)]
            center = tool_center_board(q, offset, matrix)
            height = -center[2]
            lateral = math.sqrt(sum((center[i] - reference[i]) ** 2 for i in (0, 1)))
            maximum_lateral = max(maximum_lateral, lateral)
            if lateral > 0.25:
                reasons.append("lateral_sweep_exceeds_limit")
            if height < previous_height - 0.03:
                reasons.append("non_monotonic_lift")
            previous_height = height
            if geometry_available:
                geometry = check_pose(q, matrix, profile, sampling_margin)
                reasons.extend(geometry["reasons"])
                clearance = geometry["minimum_tool_board_clearance_mm"]
                minimum_height = min(minimum_height, clearance)
                if previous_envelope_height is not None and clearance < previous_envelope_height - 0.03:
                    reasons.append("tool_envelope_descends")
                previous_envelope_height = clearance
        previous = target
    lift = previous_height + reference[2]
    requested_lift = vector([plan["lift_mm"]], 1, "抬升量")[0]
    if not 1. <= requested_lift <= 50. or abs(lift - requested_lift) > 0.15:
        reasons.append("lift_target_mismatch")
    return {"safe": not reasons, "execution_allowed": not reasons,
            "reasons": sorted(set(reasons)), "actual_lift_mm": lift,
            "maximum_center_lateral_sweep_mm": maximum_lateral,
            "minimum_tool_board_clearance_mm": None if minimum_height == float("inf") else minimum_height}
