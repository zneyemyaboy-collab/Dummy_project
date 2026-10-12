"""六姿态固定点 TCP 枢轴标定向导。

六次采样必须让同一工具尖端接触同一个固定凹点，只改变末端姿态。
本模块不会发送运动、使能、失能或夹爪命令；capture() 只读取稳定关节角。
"""

import math
import os
import time

try:
    import ujson as json
except ImportError:
    import json

import dummy_controller as dc
from dummy_kinematics import forward_kinematics


SESSION_PATH = "/sdcard/tcp_calibration_session.json"
RESULT_PATH = "/sdcard/tcp_calibration_result.json"
CANDIDATE_PATH = "/sdcard/tcp_calibration_candidate.json"
SAMPLE_COUNT = 6
MIN_LENGTH_MM = 20.0
MAX_LENGTH_MM = 300.0
MIN_ORIENTATION_DELTA_DEG = 2.0
MIN_ORIENTATION_SPREAD_DEG = 20.0
MAX_CONDITION_NUMBER = 100.0
MAX_RMS_MM = 2.0
MAX_RESIDUAL_MM = 4.0
MAX_LENGTH_DIFFERENCE_MM = 10.0
MAX_JOINT_ZERO_CORRECTION_DEG = 10.0
MIN_VERIFY_ORIENTATION_DELTA_DEG = 3.0
VERIFY_REQUIRED = 3
VERIFY_MAX_RMS_MM = 2.0
VERIFY_MAX_RESIDUAL_MM = 3.0
STABLE_READS = 3
STABLE_DELTA_DEG = 0.12
CAPTURE_TIMEOUT_S = 8.0

_session = None
_result = None
_candidate = None


def _sleep_ms(value):
    if hasattr(time, "sleep_ms"):
        time.sleep_ms(value)
    else:
        time.sleep(value / 1000.0)


def _ticks_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    if hasattr(time, "monotonic"):
        return int(time.monotonic() * 1000)
    return int(time.time() * 1000)


def _ticks_diff(newer, older):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(newer, older)
    return newer - older


def _finite(value, name):
    value = float(value)
    if math.isnan(value) or math.isinf(value):
        raise ValueError("%s 必须是有限数值" % name)
    return value


def _checked_length(value):
    value = _finite(value, "作用中心长度")
    if value < MIN_LENGTH_MM or value > MAX_LENGTH_MM:
        raise ValueError("作用中心长度必须在 %.0f～%.0f mm" %
                         (MIN_LENGTH_MM, MAX_LENGTH_MM))
    return value


def _atomic_write(path, value):
    temporary = path + ".tmp"
    with open(temporary, "w") as stream:
        stream.write(json.dumps(value))
    normalized = path.replace("\\", "/")
    directory = normalized.rsplit("/", 1)[0] or "."
    filename = normalized.rsplit("/", 1)[-1]
    names = os.listdir(directory)
    if filename in names:
        os.remove(path)
    os.rename(temporary, path)


def _read_json(path):
    try:
        with open(path, "r") as stream:
            value = json.load(stream)
    except (OSError, ValueError):
        return None
    return value if isinstance(value, dict) else None


def _load_session(required=True):
    global _session
    if _session is None:
        _session = _read_json(SESSION_PATH)
    if required and _session is None:
        raise RuntimeError("没有 TCP 标定会话；先执行 tcp-cal start <长度mm>")
    return _session


def _load_result():
    global _result
    if _result is None:
        _result = _read_json(RESULT_PATH)
    return _result


def _load_candidate(required=True):
    global _candidate
    if _candidate is None:
        _candidate = _read_json(CANDIDATE_PATH)
    if required and _candidate is None:
        raise RuntimeError("尚无实机补偿候选；先执行 tcp-cal compensate")
    return _candidate


def _checked_joint_correction(value, name):
    value = _finite(value, name)
    if abs(value) > MAX_JOINT_ZERO_CORRECTION_DEG:
        raise ValueError("%s 必须在 ±%.0f° 内" %
                         (name, MAX_JOINT_ZERO_CORRECTION_DEG))
    return value


def _corrected_joints(joints, correction):
    if len(joints) != 6 or len(correction) != 6:
        raise ValueError("关节角与零位补偿必须各包含6项")
    return [float(joints[index]) + float(correction[index])
            for index in range(6)]


def _transform_with_correction(joints, correction):
    return forward_kinematics(
        _corrected_joints(joints, correction))["T_base_tcp"]


def _point_from_transform(transform, point):
    return [sum(transform[row][column] * point[column]
                for column in range(3)) + transform[row][3]
            for row in range(3)]


def _rotation_delta_deg(first, second):
    trace = 0.0
    for row in range(3):
        for column in range(3):
            trace += first[column][row] * second[column][row]
    cosine = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    return math.degrees(math.acos(cosine))


def _stable_angles():
    started = _ticks_ms()
    previous = None
    consecutive = []
    while _ticks_diff(_ticks_ms(), started) < int(CAPTURE_TIMEOUT_S * 1000):
        latest = [float(value) for value in dc.joint_angles(True, 80)]
        if len(latest) != 6 or any(
                math.isnan(value) or math.isinf(value) for value in latest):
            raise RuntimeError("Dummy 返回了无效关节角")
        if previous is not None:
            delta = max(abs(latest[index] - previous[index])
                        for index in range(6))
            if delta <= STABLE_DELTA_DEG:
                consecutive.append(latest)
            else:
                consecutive = []
        previous = latest
        if len(consecutive) >= STABLE_READS:
            samples = consecutive[-STABLE_READS:]
            average = [sum(item[index] for item in samples) / len(samples)
                       for index in range(6)]
            return average, samples
        _sleep_ms(250)
    raise RuntimeError("关节反馈未稳定；未记录样本，请保持机械臂静止后重试")


def _transpose(matrix):
    return [list(row) for row in zip(*matrix)]


def _matmul(first, second):
    return [[sum(first[row][k] * second[k][column]
                 for k in range(len(second)))
             for column in range(len(second[0]))]
            for row in range(len(first))]


def _matvec(matrix, vector):
    return [sum(row[index] * vector[index]
                for index in range(len(vector))) for row in matrix]


def _solve_square(matrix, values):
    size = len(values)
    augmented = [list(matrix[row]) + [float(values[row])]
                 for row in range(size)]
    smallest_pivot = None
    for column in range(size):
        pivot_row = max(range(column, size),
                        key=lambda row: abs(augmented[row][column]))
        pivot = abs(augmented[pivot_row][column])
        if pivot < 1e-10:
            raise ValueError("姿态组合退化，无法求解完整三维 TCP")
        if smallest_pivot is None or pivot < smallest_pivot:
            smallest_pivot = pivot
        augmented[column], augmented[pivot_row] = (
            augmented[pivot_row], augmented[column])
        scale = augmented[column][column]
        augmented[column] = [value / scale
                             for value in augmented[column]]
        for row in range(size):
            if row == column:
                continue
            factor = augmented[row][column]
            if factor == 0.0:
                continue
            augmented[row] = [
                augmented[row][index] - factor * augmented[column][index]
                for index in range(size + 1)
            ]
    return [augmented[row][-1] for row in range(size)], smallest_pivot


def _inverse(matrix):
    size = len(matrix)
    columns = []
    for column in range(size):
        basis = [0.0] * size
        basis[column] = 1.0
        solution, _ = _solve_square(matrix, basis)
        columns.append(solution)
    return _transpose(columns)


def _norm_inf(matrix):
    return max(sum(abs(value) for value in row) for row in matrix)


def solve_transforms(transforms, nominal_length_mm):
    """Pure-Python pivot solve for tests and K230 runtime."""

    if len(transforms) < SAMPLE_COUNT:
        raise ValueError("至少需要 %d 个不同姿态" % SAMPLE_COUNT)
    rows = []
    values = []
    rotations = []
    for transform in transforms:
        if len(transform) != 4 or any(len(row) != 4 for row in transform):
            raise ValueError("TCP 位姿必须为 4x4 矩阵")
        rotation = [list(row[:3]) for row in transform[:3]]
        translation = [float(transform[index][3]) for index in range(3)]
        rotations.append(rotation)
        for axis in range(3):
            row = [float(rotation[axis][index]) for index in range(3)]
            row += [-1.0 if axis == index else 0.0 for index in range(3)]
            rows.append(row)
            values.append(-translation[axis])
    transposed = _transpose(rows)
    normal = _matmul(transposed, rows)
    target = _matvec(transposed, values)
    solution, smallest_pivot = _solve_square(normal, target)
    inverse = _inverse(normal)
    condition = math.sqrt(_norm_inf(normal) * _norm_inf(inverse))
    tip = solution[:3]
    pivot = solution[3:]
    residual_vectors = []
    residuals = []
    for transform, rotation in zip(transforms, rotations):
        translation = [float(transform[index][3]) for index in range(3)]
        predicted = [sum(rotation[axis][k] * tip[k] for k in range(3)) +
                     translation[axis] for axis in range(3)]
        vector = [predicted[index] - pivot[index] for index in range(3)]
        residual_vectors.append(vector)
        residuals.append(math.sqrt(sum(value * value for value in vector)))
    rms = math.sqrt(sum(value * value for value in residuals) /
                    len(residuals))
    maximum = max(residuals)
    spread = max(_rotation_delta_deg(first, second)
                 for index, first in enumerate(rotations)
                 for second in rotations[index + 1:])
    fitted_length = math.sqrt(sum(value * value for value in tip))
    nominal_length = _checked_length(nominal_length_mm)
    length_difference = fitted_length - nominal_length
    geometry_ok = (spread >= MIN_ORIENTATION_SPREAD_DEG and
                   condition <= MAX_CONDITION_NUMBER and
                   rms <= MAX_RMS_MM and maximum <= MAX_RESIDUAL_MM)
    length_ok = abs(length_difference) <= MAX_LENGTH_DIFFERENCE_MM
    return {
        "tool_tip_offset_tool_mm": tip,
        "pivot_point_base_mm": pivot,
        "fitted_length_mm": fitted_length,
        "nominal_length_mm": nominal_length,
        "length_difference_mm": length_difference,
        "residual_vectors_mm": residual_vectors,
        "residuals_mm": residuals,
        "quality": {
            "accepted": bool(geometry_ok and length_ok),
            "geometry_accepted": bool(geometry_ok),
            "length_consistent": bool(length_ok),
            "samples": len(transforms),
            "matrix_rank": 6,
            "condition_number_estimate": condition,
            "normal_matrix_smallest_pivot": smallest_pivot,
            "orientation_spread_deg": spread,
            "residual_rms_mm": rms,
            "residual_max_mm": maximum,
        },
    }


def start(length_mm=170.5, reset=False):
    """Create a six-pose session. This call never moves the robot."""

    global _session, _result
    existing = _load_session(required=False)
    if (existing is not None and existing.get("status") == "collecting" and
            any(item is not None for item in existing.get("samples", [])) and
            not reset):
        raise RuntimeError("已有未完成会话；用 tcp-cal status 查看，或 tcp-cal restart <长度>")
    length = _checked_length(length_mm)
    _session = {
        "schema_version": 1,
        "calibration_type": "six_pose_same_fixed_point_tcp_pivot",
        "status": "collecting",
        "nominal_length_mm": length,
        "samples": [None] * SAMPLE_COUNT,
        "safety": {
            "automatic_motion": False,
            "same_fixed_point_required": True,
            "move_only_after_tip_retracted": True,
        },
    }
    _result = None
    _atomic_write(SESSION_PATH, _session)
    print("[TCP-CAL][INFO] 已建立六姿态会话；机械臂未运动")
    print("[TCP-CAL][INFO] 名义作用中心长度=%.3fmm" % length)
    print("[TCP-CAL][NEXT] 同一尖端接触同一凹点后执行 tcp-cal capture")
    return status()


def set_length(length_mm):
    """Adjust expected flange-to-action-center length without moving."""

    session = _load_session()
    length = _checked_length(length_mm)
    session["nominal_length_mm"] = length
    session["status"] = "collecting"
    _atomic_write(SESSION_PATH, session)
    global _result
    _result = None
    print("[TCP-CAL][OK] 名义作用中心长度已调整为 %.3fmm" % length)
    print("[TCP-CAL][INFO] 已有姿态不会丢失；重新 solve 后生效")
    return status()


def capture(index=None):
    """Capture one stable pose; automatically solve after pose six."""

    session = _load_session()
    samples = session.get("samples")
    if not isinstance(samples, list) or len(samples) != SAMPLE_COUNT:
        raise RuntimeError("会话文件损坏，请使用 tcp-cal restart <长度>")
    if index is None:
        empty = [number for number, item in enumerate(samples)
                 if item is None]
        if not empty:
            raise RuntimeError("六个姿态已满；用 tcp-cal solve 或 tcp-cal drop <序号>")
        slot = empty[0]
    else:
        slot = int(index) - 1
        if slot < 0 or slot >= SAMPLE_COUNT:
            raise ValueError("姿态序号必须为 1～6")
    average, stability = _stable_angles()
    rotation = forward_kinematics(average)["rotation_matrix"]
    for number, item in enumerate(samples):
        if item is None or number == slot:
            continue
        previous_rotation = forward_kinematics(
            item["joints_deg"])["rotation_matrix"]
        delta = _rotation_delta_deg(previous_rotation, rotation)
        if delta < MIN_ORIENTATION_DELTA_DEG:
            raise ValueError(
                "当前姿态与第%d姿态仅相差%.2f°，未记录；请改变末端方向" %
                (number + 1, delta))
    samples[slot] = {
        "index": slot + 1,
        "joints_deg": average,
        "stability_samples_deg": stability,
    }
    session["samples"] = samples
    session["status"] = "collecting"
    _atomic_write(SESSION_PATH, session)
    captured = sum(item is not None for item in samples)
    print("[TCP-CAL][OK] 已记录姿态 %d/%d，关节=%s" %
          (slot + 1, SAMPLE_COUNT,
           tuple(round(value, 5) for value in average)))
    if captured == SAMPLE_COUNT:
        print("[TCP-CAL][INFO] 六姿态齐全，开始自动拟合")
        return solve()
    print("[TCP-CAL][NEXT] 指针先离开凹点，再改变姿态；重新对准后 capture")
    return status()


def drop(index):
    session = _load_session()
    slot = int(index) - 1
    if slot < 0 or slot >= SAMPLE_COUNT:
        raise ValueError("姿态序号必须为 1～6")
    session["samples"][slot] = None
    session["status"] = "collecting"
    _atomic_write(SESSION_PATH, session)
    global _result
    _result = None
    print("[TCP-CAL][OK] 已删除姿态 %d；机械臂未运动" % (slot + 1))
    return status()


def solve():
    global _result
    session = _load_session()
    missing = [index + 1 for index, item in enumerate(session["samples"])
               if item is None]
    if missing:
        raise RuntimeError("缺少姿态：%s" % missing)
    transforms = [forward_kinematics(item["joints_deg"])["T_base_tcp"]
                  for item in session["samples"]]
    result = solve_transforms(transforms, session["nominal_length_mm"])
    result.update({
        "schema_version": 1,
        "calibration_type": session["calibration_type"],
        "transform_convention": "p_base=T_base_tcp*p_tcp",
        "samples": session["samples"],
        "activation": "not_written_to_robot_firmware",
    })
    _result = result
    _atomic_write(RESULT_PATH, result)
    session["status"] = ("solved_accepted" if result["quality"]["accepted"]
                         else "solved_rejected")
    _atomic_write(SESSION_PATH, session)
    quality = result["quality"]
    print("[TCP-CAL][RESULT] offset_tool_mm=%s" %
          ([round(value, 4) for value in result["tool_tip_offset_tool_mm"]],))
    print("[TCP-CAL][RESULT] 拟合长度=%.3fmm 设定=%.3fmm 差值=%+.3fmm" %
          (result["fitted_length_mm"], result["nominal_length_mm"],
           result["length_difference_mm"]))
    print("[TCP-CAL][QUALITY] 跨度=%.2f° 条件数≈%.1f RMS=%.3fmm 最大=%.3fmm" %
          (quality["orientation_spread_deg"],
           quality["condition_number_estimate"],
           quality["residual_rms_mm"], quality["residual_max_mm"]))
    print("[TCP-CAL][%s] %s" %
          ("OK" if quality["accepted"] else "REJECT",
           "结果通过，可导出给坐标转换使用" if quality["accepted"] else
           "结果未通过，禁止用于抓取；检查滑移、姿态跨度和长度设定"))
    return result


def status():
    session = _load_session(required=False)
    if session is None:
        result = {"active": False}
        print("[TCP-CAL][INFO] 当前没有会话")
        return result
    samples = session.get("samples", [])
    captured = [index + 1 for index, item in enumerate(samples)
                if item is not None]
    result = {
        "active": True,
        "status": session.get("status"),
        "nominal_length_mm": session.get("nominal_length_mm"),
        "captured": captured,
        "remaining": SAMPLE_COUNT - len(captured),
        "automatic_motion": False,
    }
    print("[TCP-CAL][STATUS] 状态=%s 长度=%.3fmm 已采集=%s 剩余=%d" %
          (result["status"], result["nominal_length_mm"], captured,
           result["remaining"]))
    return result


def result():
    value = _load_result()
    if value is None:
        raise RuntimeError("尚无拟合结果；先采集六个姿态或执行 tcp-cal solve")
    quality = value.get("quality", {})
    print("[TCP-CAL][RESULT] offset_tool_mm=%s accepted=%s" %
          (value.get("tool_tip_offset_tool_mm"), quality.get("accepted")))
    return value


def abort():
    session = _load_session(required=False)
    if session is None:
        print("[TCP-CAL][INFO] 没有需要中止的会话")
        return True
    session["status"] = "aborted"
    _atomic_write(SESSION_PATH, session)
    print("[TCP-CAL][INFO] 会话已中止并保留记录；机械臂未运动")
    return True


def compensate(j2_deg, j3_deg, j4_deg, j5_deg, length_mm=None):
    """Evaluate a non-active joint-zero correction candidate.

    The candidate is stored separately and is never applied to robot motion or
    the global kinematic model.  Independent verification is mandatory.
    """

    global _candidate
    session = _load_session()
    missing = [index + 1 for index, item in enumerate(session["samples"])
               if item is None]
    if missing:
        raise RuntimeError("缺少姿态：%s" % missing)
    correction = [
        0.0,
        _checked_joint_correction(j2_deg, "J2零位补偿"),
        _checked_joint_correction(j3_deg, "J3零位补偿"),
        _checked_joint_correction(j4_deg, "J4零位补偿"),
        _checked_joint_correction(j5_deg, "J5零位补偿"),
        0.0,
    ]
    nominal_length = _checked_length(
        session["nominal_length_mm"] if length_mm is None else length_mm)
    transforms = [_transform_with_correction(
        item["joints_deg"], correction) for item in session["samples"]]
    result = solve_transforms(transforms, nominal_length)
    result.update({
        "schema_version": 1,
        "calibration_type": "tcp_with_candidate_joint_zero_correction",
        "joint_zero_correction_deg": correction,
        "source_session_samples": session["samples"],
        "verification_samples": [],
        "verification": {
            "required": VERIFY_REQUIRED,
            "count": 0,
            "accepted": False,
            "residual_rms_mm": None,
            "residual_max_mm": None,
        },
        "candidate_status": ("pending_independent_verification"
                             if result["quality"]["accepted"] else
                             "training_rejected"),
        "activation": "not_applied_to_motion_or_global_kinematics",
    })
    _candidate = result
    _atomic_write(CANDIDATE_PATH, result)
    quality = result["quality"]
    print("[TCP-CAL][CANDIDATE] joint_zero_deg=%s" %
          ([round(value, 4) for value in correction],))
    print("[TCP-CAL][CANDIDATE] offset_tool_mm=%s 长度=%.3fmm" %
          ([round(value, 4) for value in result["tool_tip_offset_tool_mm"]],
           result["fitted_length_mm"]))
    print("[TCP-CAL][CANDIDATE] RMS=%.3fmm 最大=%.3fmm training=%s" %
          (quality["residual_rms_mm"], quality["residual_max_mm"],
           "PASS" if quality["accepted"] else "REJECT"))
    if quality["accepted"]:
        print("[TCP-CAL][NEXT] 候选未激活；请用3个新姿态执行 tcp-cal verify")
    else:
        print("[TCP-CAL][REJECT] 候选训练集未通过，禁止验证和激活")
    return result


def verify():
    """Capture one independent same-pivot pose and test the candidate."""

    candidate = _load_candidate()
    if not candidate.get("quality", {}).get("accepted"):
        raise RuntimeError("补偿候选训练集未通过，不能进入独立验证")
    correction = candidate["joint_zero_correction_deg"]
    angles, stability = _stable_angles()
    transform = _transform_with_correction(angles, correction)
    rotation = [row[:3] for row in transform[:3]]
    prior_rotations = []
    for item in candidate.get("source_session_samples", []):
        previous = _transform_with_correction(
            item["joints_deg"], correction)
        prior_rotations.append([row[:3] for row in previous[:3]])
    for item in candidate.get("verification_samples", []):
        previous = _transform_with_correction(
            item["joints_deg"], correction)
        prior_rotations.append([row[:3] for row in previous[:3]])
    minimum_delta = min(_rotation_delta_deg(rotation, previous)
                        for previous in prior_rotations)
    if minimum_delta < MIN_VERIFY_ORIENTATION_DELTA_DEG:
        raise ValueError(
            "验证姿态与已有姿态最近仅相差%.2f°，未记录；请换一个新方向" %
            minimum_delta)
    predicted = _point_from_transform(
        transform, candidate["tool_tip_offset_tool_mm"])
    pivot = candidate["pivot_point_base_mm"]
    error_vector = [predicted[index] - pivot[index]
                    for index in range(3)]
    error = math.sqrt(sum(value * value for value in error_vector))
    samples = candidate.setdefault("verification_samples", [])
    samples.append({
        "index": len(samples) + 1,
        "joints_deg": angles,
        "stability_samples_deg": stability,
        "minimum_orientation_delta_deg": minimum_delta,
        "error_vector_mm": error_vector,
        "error_mm": error,
    })
    residuals = [item["error_mm"] for item in samples]
    rms = math.sqrt(sum(value * value for value in residuals) /
                    len(residuals))
    maximum = max(residuals)
    accepted = (len(samples) >= VERIFY_REQUIRED and
                rms <= VERIFY_MAX_RMS_MM and
                maximum <= VERIFY_MAX_RESIDUAL_MM)
    candidate["verification"] = {
        "required": VERIFY_REQUIRED,
        "count": len(samples),
        "accepted": bool(accepted),
        "residual_rms_mm": rms,
        "residual_max_mm": maximum,
    }
    candidate["candidate_status"] = (
        "independently_verified" if accepted else
        "pending_independent_verification")
    _atomic_write(CANDIDATE_PATH, candidate)
    print("[TCP-CAL][VERIFY] %d/%d 误差=%.3fmm 向量=%s 新颖度=%.2f°" %
          (len(samples), VERIFY_REQUIRED, error,
           [round(value, 4) for value in error_vector], minimum_delta))
    print("[TCP-CAL][VERIFY] RMS=%.3fmm 最大=%.3fmm 状态=%s" %
          (rms, maximum, "PASS" if accepted else "PENDING"))
    if accepted:
        print("[TCP-CAL][OK] 候选已通过独立验证，但仍未写入运动控制")
    return candidate["verification"]


def candidate():
    value = _load_candidate()
    print("[TCP-CAL][CANDIDATE] status=%s correction=%s offset=%s" %
          (value.get("candidate_status"),
           value.get("joint_zero_correction_deg"),
           value.get("tool_tip_offset_tool_mm")))
    print("[TCP-CAL][CANDIDATE] training=%s verification=%s" %
          (value.get("quality"), value.get("verification")))
    return value


def verify_reset():
    value = _load_candidate()
    value["verification_samples"] = []
    value["verification"] = {
        "required": VERIFY_REQUIRED,
        "count": 0,
        "accepted": False,
        "residual_rms_mm": None,
        "residual_max_mm": None,
    }
    value["candidate_status"] = "pending_independent_verification"
    _atomic_write(CANDIDATE_PATH, value)
    print("[TCP-CAL][INFO] 独立验证记录已清空；候选仍未激活")
    return value["verification"]

