"""Dummy V2 REF Fibre 的完整静态接口目录与数值编解码。

端点来自当前 Dummy REF 固件源码，并已用真机描述长度 22501、
CRC16 0xD9E9 交叉验证。这里仅描述接口，不会主动发送任何命令。
"""

try:
    import ustruct as struct
except ImportError:
    import struct


REFERENCE_JSON_LENGTH = 22501
REFERENCE_JSON_CRC = 0xD9E9
ENDPOINT_COUNT = 336
ALL_ENDPOINTS = frozenset(range(ENDPOINT_COUNT))

# 从真实、完整校验过的 22501 字节描述中均匀抽取 16 个 30 字节片段。
# 快速启动会重新读取这些只读片段，并对“偏移量 + 内容”计算 SHA-256。
# 这不是完整描述 CRC 的替代品：缓存缺失/不匹配以及每 20 次冷启动时，
# 控制器仍会执行一次完整读取与 336 端点 schema 校验。
REFERENCE_FINGERPRINT_VERSION = 2
REFERENCE_FINGERPRINT_CHUNK_SIZE = 30
REFERENCE_FINGERPRINT_OFFSETS = (
    0, 1498, 2996, 4494, 5992, 7490, 8988, 10486,
    11985, 13483, 14981, 16479, 17977, 19475, 20973, 22471,
)
REFERENCE_FINGERPRINT_SHA256 = (
    "ecb652e531d167e13fc4b2d05f82e397"
    "cb8933914710cb452dc459b0b0b0efb8"
)

# v1 在电脑 mock 上按 62 字节片段生成；真机驱动每次实际返回 30 字节。
# 仅用于无损迁移已经由完整校验生成的 v1 缓存，新的缓存一律写 v2。
LEGACY_FINGERPRINT_OFFSETS_V1 = (
    0, 1496, 2992, 4488, 5984, 7480, 8976, 10472,
    11967, 13463, 14959, 16455, 17951, 19447, 20943, 22439,
)
LEGACY_FINGERPRINT_CHUNK_SIZE_V1 = 62

# 流式伺服主控固件（firmware/dummy-ref-core-fw，docs/FIRMWARE_STREAMING_SERVO_DESIGN.md）
# 在 robot 末尾追加 15 个端点（336～350），描述变长、CRC 随之改变。Fibre 对每个非 0 号
# 端点请求都校验 CRC，所以新旧固件必须分别登记，连接时按读到的长度 + CRC 自动识别。
# 以下数值按固件 write_json 格式离线重建（tests/descriptor_fixture.py），待刷机后真机核对。
STREAM_JSON_LENGTH = 23451
STREAM_JSON_CRC = 0xF3A6
STREAM_ENDPOINT_COUNT = 351
STREAM_FINGERPRINT_OFFSETS = (
    0, 1561, 3123, 4684, 6246, 7807, 9368, 10930,
    12491, 14053, 15614, 17175, 18737, 20298, 21860, 23421,
)
STREAM_FINGERPRINT_SHA256 = (
    "7051e5e81098252663123d7316afc3ae"
    "82d98c92711973dcc3d666d3e2781467"
)

PROFILE_BASELINE = "baseline"   # 原版 inverse3_v3 与基线版：336 个端点
PROFILE_STREAM = "stream"       # 流式伺服版：351 个端点
PROFILE_POWER = "stream_power"  # 可选休眠固件，原 0～350 不变
EP_STANDBY_POWER = 351
PROFILE_RING = "stream_power_rgb"
POWER_PROFILES = (PROFILE_POWER, PROFILE_RING)
EP_RGB_BRIGHTNESS = 352
DESCRIPTOR_PROFILES = {
    PROFILE_RING: {
        "json_length": 23574,
        "json_crc": 0x4C7E,
        "endpoint_count": 353,
        "fingerprint_offsets": (
            0, 1570, 3139, 4709, 6278, 7848, 9418, 10987,
            12557, 14126, 15696, 17266, 18835, 20405, 21974, 23544,
        ),
        "fingerprint_sha256": "674c291c5aa164f5a8118295c7fbb2955a8b4d26317574a73cfd674d8ce0485e",
    },
    PROFILE_POWER: {
        "json_length": 23512,
        "json_crc": 0xA514,
        "endpoint_count": 352,
        "fingerprint_offsets": (
            0, 1565, 3131, 4696, 6262, 7827, 9393, 10958,
            12524, 14089, 15655, 17220, 18786, 20351, 21917, 23482,
        ),
        "fingerprint_sha256": (
            "553502efc6c08ff59573d339aadcbb50"
            "2d2635133716bb782649527a45dfee70"
        ),
    },
    PROFILE_BASELINE: {
        "json_length": REFERENCE_JSON_LENGTH,
        "json_crc": REFERENCE_JSON_CRC,
        "endpoint_count": ENDPOINT_COUNT,
        "fingerprint_offsets": REFERENCE_FINGERPRINT_OFFSETS,
        "fingerprint_sha256": REFERENCE_FINGERPRINT_SHA256,
    },
    PROFILE_STREAM: {
        "json_length": STREAM_JSON_LENGTH,
        "json_crc": STREAM_JSON_CRC,
        "endpoint_count": STREAM_ENDPOINT_COUNT,
        "fingerprint_offsets": STREAM_FINGERPRINT_OFFSETS,
        "fingerprint_sha256": STREAM_FINGERPRINT_SHA256,
    },
}
MAX_KNOWN_JSON_LENGTH = max(
    item["json_length"] for item in DESCRIPTOR_PROFILES.values())


def descriptor_profile(name):
    try:
        return DESCRIPTOR_PROFILES[name]
    except KeyError:
        raise ValueError("未知协议档案: %r" % (name,))


RISK_READ = "read"
RISK_MOTION = "motion"
RISK_MAINTENANCE = "maintenance"

EP_JSON = 0
EP_SERIAL_NUMBER = 1

ROOT_FUNCTIONS = {
    "get_temperature": (2, (), (3, "float")),
    "get_voltage": (4, (), (5, "float")),
}

ROBOT_FUNCTIONS = {
    "calibrate_home_offset": (6, (), None),
    "homing": (7, (), None),
    "resting": (8, (), None),
    "reboot": (302, (), None),
    "set_enable": (303, ((304, "bool"),), None),
    "set_rgb_enable": (305, ((306, "bool"),), None),
    "set_rgb_mode": (307, ((308, "uint32"),), None),
    "move_j": (
        309,
        ((310, "float"), (311, "float"), (312, "float"),
         (313, "float"), (314, "float"), (315, "float")),
        (316, "bool"),
    ),
    "move_l": (
        317,
        ((318, "float"), (319, "float"), (320, "float"),
         (321, "float"), (322, "float"), (323, "float")),
        (324, "bool"),
    ),
    "set_joint_speed": (325, ((326, "float"),), None),
    "set_joint_acc": (327, ((328, "float"),), None),
    "set_command_mode": (329, ((330, "uint32"),), None),
}

HAND_FUNCTIONS = {
    "set_angle": (296, ((297, "float"),), None),
    "set_enable": (298, ((299, "bool"),), None),
    "set_current_limit": (300, ((301, "float"),), None),
}

TUNING_FUNCTIONS = {
    "set_tuning_freq_amp": (
        331, ((332, "float"), (333, "float")), None),
    "set_tuning_flag": (334, ((335, "uint8"),), None),
}

# 以下仅流式固件（PROFILE_STREAM）存在
STREAM_FUNCTIONS = {
    "stream_begin": (
        336, ((337, "uint32"), (338, "float"), (339, "float")),
        (340, "bool")),
    "stream_end": (341, (), None),
}
EP_STREAM_EXCHANGE = 342   # 原始端点：写 32 字节指令，回 30 字节状态
EP_STREAM_STATE = 343      # 原始端点：无输入，回 30 字节状态（任何模式可用）
STREAM_RAW_ENDPOINTS = (
    ("stream_exchange", EP_STREAM_EXCHANGE),
    ("stream_state", EP_STREAM_STATE),
)
STREAM_PROPERTIES = (
    ("stream_lead_s", 344, "float", "rw"),
    ("stream_catch_up", 345, "float", "rw"),
    ("stream_fault", 346, "uint32", "r"),
    ("stream_accepted", 347, "uint32", "r"),
    ("stream_rejected", 348, "uint32", "r"),
    ("stream_watchdog", 349, "uint32", "r"),
    ("stream_clamped", 350, "uint32", "r"),
)
STREAM_COMMAND_BYTES = 32
STREAM_STATE_BYTES = 30

# 每个 joint_1 ... joint_6、joint_all 均占 41 个连续端点。
JOINT_BASES = (255, 9, 50, 91, 132, 173, 214)
JOINT_FUNCTION_OFFSETS = {
    "reboot": (1, (), None),
    "get_temperature": (2, (), (3, "uint32")),
    "set_enable_temperature": (4, ((5, "bool"),), None),
    "erase_configs": (6, (), None),
    "set_enable": (7, ((8, "bool"),), None),
    "set_position_with_time": (
        9, ((10, "float"), (11, "float")), None),
    "set_position": (12, ((13, "float"),), None),
    "set_velocity": (14, ((15, "float"),), None),
    "set_velocity_limit": (16, ((17, "float"),), None),
    "set_current": (18, ((19, "float"),), None),
    "set_current_limit": (20, ((21, "float"),), None),
    "set_node_id": (22, ((23, "uint32"),), None),
    "set_acceleration": (24, ((25, "float"),), None),
    "apply_home_offset": (26, (), None),
    "do_calibration": (27, (), None),
    "set_enable_on_boot": (28, ((29, "bool"),), None),
    "set_dce_kp": (30, ((31, "int32"),), None),
    "set_dce_kv": (32, ((33, "int32"),), None),
    "set_dce_ki": (34, ((35, "int32"),), None),
    "set_dce_kd": (36, ((37, "int32"),), None),
    "set_enable_stall_protect": (38, ((39, "bool"),), None),
    "update_angle": (40, (), None),
}

TYPE_SIZES = {
    "bool": 1,
    "uint8": 1,
    "int32": 4,
    "uint32": 4,
    "uint64": 8,
    "float": 4,
}

FUNCTION_ARGUMENT_NAMES = {
    "set_enable_temperature": ("enable",),
    "set_enable": ("enable",),
    "set_position_with_time": ("pos", "time"),
    "set_position": ("pos",),
    "set_velocity": ("vel",),
    "set_velocity_limit": ("vel",),
    "set_current": ("current",),
    "set_current_limit": ("current",),
    "set_node_id": ("id",),
    "set_acceleration": ("acc",),
    "set_enable_on_boot": ("enable",),
    "set_dce_kp": ("vel",),
    "set_dce_kv": ("vel",),
    "set_dce_ki": ("vel",),
    "set_dce_kd": ("vel",),
    "set_enable_stall_protect": ("enable",),
    "set_angle": ("angle",),
    "set_rgb_enable": ("enable",),
    "set_rgb_mode": ("mode",),
    "move_j": ("j1", "j2", "j3", "j4", "j5", "j6"),
    "move_l": ("x", "y", "z", "a", "b", "c"),
    "set_joint_speed": ("speed",),
    "set_joint_acc": ("acc",),
    "set_command_mode": ("mode",),
    "set_tuning_freq_amp": ("freq", "amp"),
    "set_tuning_flag": ("flag",),
    "stream_begin": ("timeout_ms", "max_vel", "max_acc"),
}

JOINT_LIMITS_DEG = (
    (-170.0, 170.0),
    (-75.0, 90.0),
    (35.0, 180.0),
    (-180.0, 180.0),
    (-120.0, 120.0),
    (-720.0, 720.0),
)

COMMAND_TARGET_POINT_SEQUENTIAL = 1
COMMAND_TARGET_POINT_INTERRUPTABLE = 2
COMMAND_CONTINUOUS_TRAJECTORY = 3
COMMAND_MOTOR_TUNING = 4
COMMAND_STREAM = 5   # 只能经 stream_begin 进入


def joint_base(index):
    """返回关节端点基址；0 代表 joint_all，1～6 代表单个关节。"""
    if not isinstance(index, int) or isinstance(index, bool) or index < 0 or index > 6:
        raise ValueError("joint 必须是 0～6；0 表示全部关节")
    return JOINT_BASES[index]


def joint_angle_endpoint(index):
    return joint_base(index)


def joint_function_spec(index, name):
    try:
        trigger_offset, inputs, output = JOINT_FUNCTION_OFFSETS[name]
    except KeyError:
        raise ValueError("未知关节接口: %s" % name)
    base = joint_base(index)
    mapped_inputs = tuple((base + offset, value_type)
                          for offset, value_type in inputs)
    mapped_output = (None if output is None else
                     (base + output[0], output[1]))
    return base + trigger_offset, mapped_inputs, mapped_output


def is_finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    value = float(value)
    return value == value and value != float("inf") and value != -float("inf")


def require_finite(name, value, minimum=None, maximum=None):
    if not is_finite_number(value):
        raise ValueError("%s 必须是有限数值" % name)
    value = float(value)
    if minimum is not None and value < minimum:
        raise ValueError("%s 不能小于 %s" % (name, minimum))
    if maximum is not None and value > maximum:
        raise ValueError("%s 不能大于 %s" % (name, maximum))
    return value


def pack_value(value_type, value):
    """按 Fibre 小端格式编码一个标量，并执行严格类型/范围检查。"""
    if value_type == "bool":
        if not isinstance(value, bool):
            raise ValueError("bool 参数必须是 True 或 False")
        return bytes((1 if value else 0,))
    if value_type == "float":
        return struct.pack("<f", require_finite("float", value))
    if value_type == "uint8":
        if not isinstance(value, int) or isinstance(value, bool) or not 0 <= value <= 0xFF:
            raise ValueError("uint8 参数超出 0～255")
        return struct.pack("<B", value)
    if value_type == "int32":
        if (not isinstance(value, int) or isinstance(value, bool) or
                value < -0x80000000 or value > 0x7FFFFFFF):
            raise ValueError("int32 参数超出范围")
        return struct.pack("<i", value)
    if value_type == "uint32":
        if (not isinstance(value, int) or isinstance(value, bool) or
                value < 0 or value > 0xFFFFFFFF):
            raise ValueError("uint32 参数超出范围")
        return struct.pack("<I", value)
    if value_type == "uint64":
        if (not isinstance(value, int) or isinstance(value, bool) or
                value < 0 or value > 0xFFFFFFFFFFFFFFFF):
            raise ValueError("uint64 参数超出范围")
        return struct.pack("<Q", value)
    raise ValueError("不支持的 Fibre 类型: %s" % value_type)


def unpack_value(value_type, payload):
    """解码一个 Fibre 标量；长度不匹配时拒绝使用残缺响应。"""
    expected = TYPE_SIZES.get(value_type)
    if expected is None:
        raise ValueError("不支持的 Fibre 类型: %s" % value_type)
    if len(payload) != expected:
        raise ValueError("%s 响应长度错误: %d != %d" %
                         (value_type, len(payload), expected))
    if value_type == "bool":
        return payload[0] != 0
    formats = {
        "uint8": "<B",
        "int32": "<i",
        "uint32": "<I",
        "uint64": "<Q",
        "float": "<f",
    }
    return struct.unpack(formats[value_type], payload)[0]


def _add_function(entries, path, spec):
    trigger, inputs, output = spec
    entries.append((path, trigger, "function", None))
    for index, (endpoint, value_type) in enumerate(inputs):
        entries.append((path + ".arg%d" % index, endpoint,
                        value_type, "rw"))
    if output is not None:
        entries.append((path + ".result", output[0], output[1], "rw"))


def expected_endpoint_entries(profile=PROFILE_BASELINE):
    """构建按端点 ID 排序的完整预期目录，仅在启动校验时临时使用。"""
    descriptor_profile(profile)
    entries = [
        ("", 0, "json", "r"),
        ("serial_number", 1, "uint64", "r"),
    ]
    _add_function(entries, "get_temperature", ROOT_FUNCTIONS["get_temperature"])
    _add_function(entries, "get_voltage", ROOT_FUNCTIONS["get_voltage"])

    robot_names = ("calibrate_home_offset", "homing", "resting")
    for name in robot_names:
        _add_function(entries, "robot." + name, ROBOT_FUNCTIONS[name])

    joint_names = (
        "reboot", "get_temperature", "set_enable_temperature",
        "erase_configs", "set_enable", "set_position_with_time",
        "set_position", "set_velocity", "set_velocity_limit",
        "set_current", "set_current_limit", "set_node_id",
        "set_acceleration", "apply_home_offset", "do_calibration",
        "set_enable_on_boot", "set_dce_kp", "set_dce_kv",
        "set_dce_ki", "set_dce_kd", "set_enable_stall_protect",
        "update_angle",
    )
    for index in range(7):
        object_name = "joint_all" if index == 0 else "joint_%d" % index
        entries.append(("robot.%s.angle" % object_name,
                        joint_angle_endpoint(index), "float", "r"))
        for name in joint_names:
            _add_function(
                entries,
                "robot.%s.%s" % (object_name, name),
                joint_function_spec(index, name),
            )

    for name in ("set_angle", "set_enable", "set_current_limit"):
        _add_function(entries, "robot.hand." + name, HAND_FUNCTIONS[name])

    for name in (
            "reboot", "set_enable", "set_rgb_enable", "set_rgb_mode",
            "move_j", "move_l", "set_joint_speed", "set_joint_acc",
            "set_command_mode"):
        _add_function(entries, "robot." + name, ROBOT_FUNCTIONS[name])

    for name in ("set_tuning_freq_amp", "set_tuning_flag"):
        _add_function(entries, "robot.tuning." + name,
                      TUNING_FUNCTIONS[name])

    if profile in (PROFILE_STREAM, PROFILE_POWER, PROFILE_RING):
        for name in ("stream_begin", "stream_end"):
            _add_function(entries, "robot." + name, STREAM_FUNCTIONS[name])
        for name, endpoint in STREAM_RAW_ENDPOINTS:
            entries.append(("robot." + name, endpoint, "raw", "rw"))
        for name, endpoint, value_type, access in STREAM_PROPERTIES:
            entries.append(("robot." + name, endpoint, value_type, access))
        if profile in POWER_PROFILES:
            entries.append(("robot.standby_power", EP_STANDBY_POWER, "raw", "rw"))
        if profile == PROFILE_RING:
            entries.append(("robot.rgb_brightness", EP_RGB_BRIGHTNESS, "raw", "rw"))

    # 参数的真实名字由 descriptor 校验器单独读取；这里先以端点 ID 排序，
    # 再在 verify_descriptor_tree 中用真实路径替换 argN 做完整比较。
    entries.sort(key=lambda item: item[1])
    return entries


def _flatten_descriptor(items, prefix, result):
    for item in items:
        if not isinstance(item, dict):
            raise ValueError("协议成员不是对象")
        name = item.get("name")
        item_type = item.get("type")
        if not isinstance(name, str):
            raise ValueError("协议成员缺少名称")
        path = prefix + name
        if item_type == "object":
            members = item.get("members")
            if not isinstance(members, list):
                raise ValueError("对象 members 无效: %s" % path)
            _flatten_descriptor(members, path + ".", result)
            continue
        endpoint = item.get("id")
        if not isinstance(endpoint, int):
            raise ValueError("协议端点缺少 id: %s" % path)
        result.append((path, endpoint, item_type, item.get("access")))
        if item_type == "function":
            for argument in item.get("inputs", []):
                result.append((path + "." + argument.get("name", ""),
                               argument.get("id"), argument.get("type"),
                               argument.get("access")))
            for output in item.get("outputs", []):
                result.append((path + "." + output.get("name", ""),
                               output.get("id"), output.get("type"),
                               output.get("access")))


def _normalise_expected_paths(entries):
    """把 argN 占位名替换为固件声明的精确参数名。"""
    normalised = []
    for path, endpoint, item_type, access in entries:
        if ".arg" in path:
            parent, placeholder = path.rsplit(".", 1)
            function_name = parent.rsplit(".", 1)[-1]
            argument_index = int(placeholder[3:])
            names = FUNCTION_ARGUMENT_NAMES.get(function_name)
            if names is None or argument_index >= len(names):
                raise ValueError("缺少函数参数目录: %s" % parent)
            normalised.append((parent + "." + names[argument_index],
                               endpoint, item_type, access))
        else:
            normalised.append((path, endpoint, item_type, access))
    return normalised


def verify_descriptor_tree(root, profile=PROFILE_BASELINE):
    """校验完整目录（原版 336、流式 351、可选休眠版 352）的路径、ID、类型和访问属性。"""
    endpoint_count = descriptor_profile(profile)["endpoint_count"]
    if not isinstance(root, list):
        raise ValueError("JSON 根节点必须是列表")
    actual = []
    _flatten_descriptor(root, "", actual)
    actual.sort(key=lambda item: item[1] if isinstance(item[1], int) else -1)
    if len(actual) != endpoint_count:
        raise ValueError("端点数量错误: %d != %d" %
                         (len(actual), endpoint_count))
    actual_by_id = {item[1]: item for item in actual}
    if len(actual_by_id) != endpoint_count:
        raise ValueError("协议描述包含重复端点 ID")
    expected = _normalise_expected_paths(expected_endpoint_entries(profile))
    if actual != expected:
        for index in range(min(len(actual), len(expected))):
            if actual[index] != expected[index]:
                raise ValueError("端点不匹配: 实际=%r 预期=%r" %
                                 (actual[index], expected[index]))
        raise ValueError("协议端点目录不匹配")
    return True
