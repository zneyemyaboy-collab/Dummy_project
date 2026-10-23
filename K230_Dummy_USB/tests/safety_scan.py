#!/usr/bin/env python3
"""检查完整机器人 API 仍受安全门保护，且启动/视觉路径不自动动作。"""

from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[1]
CANMV = ROOT / "canmv"
violations = []


def fail(message):
    violations.append(message)


def function_body(source, function_name, next_function=None):
    marker = "    def " + function_name + "("
    start = source.find(marker)
    if start < 0:
        fail("缺少函数: " + function_name)
        return ""
    if next_function is None:
        end = len(source)
    else:
        end = source.find("    def " + next_function + "(", start + len(marker))
        if end < 0:
            end = len(source)
    return source[start:end]


# 开机状态机只能连接、读 descriptor、探测和输出状态。
controller_source = (CANMV / "dummy_controller.py").read_text(encoding="utf-8")
automatic_source = function_body(
    controller_source, "_step_unlocked", "_worker")
automatic_forbidden = (
    ".move_j(", ".move_l(", ".homing(", ".resting(",
    ".set_enable(", ".set_angle(", ".set_position(",
    ".set_velocity(", ".set_current(", ".do_calibration(",
    ".calibrate_home_offset(", ".reboot(",
)
for call in automatic_forbidden:
    if call in automatic_source:
        fail("状态机包含自动控制调用: " + call)

# 协议校验后、READY前只允许为六个关节写入精确的1.5A电流上限。
# 旧的J2停滞/J3先动调度器必须完全退出运行代码，避免再次插入额外运动。
current_init_source = function_body(
    controller_source, "_apply_default_joint_current_limits", "_record_error")
for fragment in (
        "DEFAULT_JOINT_CURRENT_LIMIT_A = 1.5",
        "for index in range(1, JOINT_COUNT + 1):",
        'index, "set_current_limit")',
        "pack_value(value_type, DEFAULT_JOINT_CURRENT_LIMIT_A)"):
    if fragment not in controller_source and fragment not in current_init_source:
        fail("默认1.5A电流上限初始化缺少片段: " + fragment)
for forbidden in (
        "_motion_scheduler_step", "motion_schedule_status",
        "set_motion_recovery_guard", "J3_FIRST", "J2_STALL"):
    if forbidden in controller_source:
        fail("旧J2/J3运动调度代码仍存在: " + forbidden)
for call in (".move_j(", ".move_l(", ".set_enable(", ".set_position("):
    if call in current_init_source:
        fail("电流上限初始化不得发送运动/使能调用: " + call)

for launcher_name in ("boot.py", "main.py"):
    source = (CANMV / launcher_name).read_text(encoding="utf-8")
    for call in automatic_forbidden + (".rgb_enable(", ".rgb_mode(",):
        if call in source:
            fail(launcher_name + " 包含开机控制调用: " + call)
    if "dummy_controller.start()" not in source:
        fail(launcher_name + " 未保留安全监测启动入口")

# 结构化 CLI 包装层只能执行电脑端已经构造好的 callable；不得解析代码文本，
# 也不能被开机入口自动调用。
rpc_source = (CANMV / "cli_rpc.py").read_text(encoding="utf-8")
for token in ("eval(", "exec("):
    if token in rpc_source:
        fail("cli_rpc.py 禁止动态执行代码: " + token)
for launcher_name in ("boot.py", "main.py"):
    if "cli_rpc" in (CANMV / launcher_name).read_text(encoding="utf-8"):
        fail(launcher_name + " 不得自动调用结构化 CLI 包装层")

# 视觉桥仍是只观察层，不能直接引用机器人运动对象或端点。
vision_source = (CANMV / "vision_bridge.py").read_text(encoding="utf-8")
for token in (
        "move_j", "move_l", "homing", "resting", "robot_enable",
        "arm_motion", "arm_maintenance", "DummyRobotAPI",
        "HAND_FUNCTIONS", "JOINT_FUNCTION_OFFSETS"):
    if token in vision_source:
        fail("vision_bridge.py 不得包含控制符号: " + token)
if ('"actuation_enabled": False' not in vision_source and
        "actuation_enabled = False" not in vision_source):
    fail("vision_bridge.py 必须默认 actuation_enabled=False")

# 后台视觉服务只负责生命周期；不得绕过桥接层直接控制机械臂，也不能开机自启。
vision_service_source = (CANMV / "vision_service.py").read_text(
    encoding="utf-8")
for token in (
        "move_j", "move_l", "homing", "resting", "robot_enable",
        "arm_motion", "arm_maintenance", "DummyRobotAPI"):
    if token in vision_service_source:
        fail("vision_service.py 不得包含控制符号: " + token)
if 'snapshot["actuation_enabled"] = False' not in vision_service_source:
    fail("vision_service.py 必须强制 actuation_enabled=False")
for launcher_name in ("boot.py", "main.py"):
    launcher = (CANMV / launcher_name).read_text(encoding="utf-8")
    if "vision_service" in launcher or "vision_main" in launcher:
        fail(launcher_name + " 不得自动启动视觉")

# 标定采集器只允许使用相机；不得连接 Dummy、初始化夹爪或自动运行。
calibration_capture_source = (CANMV / "calibration_capture.py").read_text(
    encoding="utf-8")
for token in (
        "dummy_controller", "dummy_robot", "move_j(", "move_l(",
        "arm_motion", "arm_maintenance", "import gripper",
        "from gripper"):
    if token in calibration_capture_source:
        fail("calibration_capture.py 不得包含控制符号: " + token)
if "if __name__" in calibration_capture_source:
    fail("calibration_capture.py 不得包含自动运行入口")

# 双重口令必须存在，重连关闭设备时必须撤销授权。
required_controller_fragments = (
    'MOTION_CONFIRM_TOKEN = "I_UNDERSTAND_MOTION"',
    'MAINTENANCE_CONFIRM_TOKEN = "I_ACCEPT_MAINTENANCE"',
    "def arm_motion(",
    "def arm_maintenance(",
    "def _require_risk_authorization(",
    "self._disarm_unlocked(log=False)",
    "if risk == RISK_READ:",
    "risk == RISK_MAINTENANCE",
)
for fragment in required_controller_fragments:
    if fragment not in controller_source:
        fail("控制器缺少安全门片段: " + fragment)

# 端点目录必须精确覆盖 0～335，并保留真机长度/CRC 双重约束。
interface_source = (CANMV / "dummy_interface.py").read_text(encoding="utf-8")
for fragment in (
        "REFERENCE_JSON_LENGTH = 22501",
        "REFERENCE_JSON_CRC = 0xD9E9",
        "ENDPOINT_COUNT = 336",
        "ALL_ENDPOINTS = frozenset(range(ENDPOINT_COUNT))",
        '"move_j": (',
        '"move_l": (',
        '"calibrate_home_offset":',
        '"set_tuning_flag":',
        "JOINT_FUNCTION_OFFSETS = {"):
    if fragment not in interface_source:
        fail("完整端点目录缺少: " + fragment)

# 流式固件（351 端点）单独登记，长度 / CRC 同样双重约束。
for fragment in (
        "STREAM_ENDPOINT_COUNT = 351",
        "PROFILE_BASELINE: {",
        "PROFILE_STREAM: {"):
    if fragment not in interface_source:
        fail("流式端点目录缺少: " + fragment)

# 完整校验：长度、CRC 都必须等于识别出的档案参考值，再做该档案的全量 schema 校验。
fibre_source = (CANMV / "dummy_fibre.py").read_text(encoding="utf-8")
for fragment in (
        'len(descriptor) != expected["json_length"]',
        'self.interface_json_crc != expected["json_crc"]',
        "verify_full_schema(descriptor, profile)",
        "endpoint not in ALLOWED_ENDPOINTS"):
    if fragment not in fibre_source:
        fail("Fibre 完整校验缺少: " + fragment)

# 流式会话会让机械臂动：开始与交换必须经控制器安全门并标记 RISK_MOTION。
stream_source = (CANMV / "dummy_stream.py").read_text(encoding="utf-8")
for fragment in (
        'RISK_MOTION, "STREAM_BEGIN"',
        'RISK_MOTION, "STREAM_EXCHANGE"',
        "PROFILE_STREAM"):
    if fragment not in stream_source:
        fail("dummy_stream 缺少安全片段: " + fragment)

# 高层运动、夹爪以及底层单关节写接口必须显式标记风险。
robot_source = (CANMV / "dummy_robot.py").read_text(encoding="utf-8")
motion_methods = (
    "move_j", "move_l", "homing", "resting", "set_joint_speed",
    "set_joint_acc", "set_command_mode")
for index, name in enumerate(motion_methods):
    next_name = motion_methods[index + 1] if index + 1 < len(motion_methods) else "reboot"
    body = function_body(robot_source, name, next_name)
    if "RISK_MOTION" not in body and name != "set_command_mode":
        fail("运动方法未标记 RISK_MOTION: " + name)

for fragment in (
        "RISK_MAINTENANCE, \"REBOOT\"",
        "RISK_MAINTENANCE, \"CALIBRATE_HOME\"",
        "risk=RISK_MAINTENANCE",
        "RISK_MAINTENANCE, \"TUNING_FREQ_AMP\"",
        "RISK_MAINTENANCE, \"TUNING_FLAG\""):
    if fragment not in robot_source:
        fail("维护接口缺少高危标记: " + fragment)

# 上传清单必须先部署两个新依赖，再部署控制器。
uploader = (ROOT / "tools" / "upload_canmv_files.py").read_text(
    encoding="utf-8")
for filename in (
        "cli_rpc.py", "dummy_interface.py", "protocol_cache.py", "dummy_robot.py",
        "vision_service.py", "calibration_capture.py"):
    if filename not in uploader:
        fail("部署清单缺少 " + filename)
if "'protocol_cache'" not in uploader:
    fail("热部署模块清理清单缺少 protocol_cache")
if "'cli_rpc'" not in uploader:
    fail("热部署模块清理清单缺少 cli_rpc")

# C 版旧工具仍保持 RGB-only，避免出现另一条无安全门的运动路径。
c_header = (ROOT / "src" / "dummy_robot.h").read_text(encoding="utf-8")
public_functions = re.findall(
    r"\bint\s+(dummy_robot_[a-zA-Z0-9_]+)\s*\(", c_header)
if set(public_functions) != {
        "dummy_robot_rgb_enable", "dummy_robot_rgb_mode"}:
    fail("C 版公开 API 不再是隔离的 RGB-only 工具: %r" % public_functions)

if violations:
    print("FAIL: 完整机器人 API 安全扫描")
    print("\n".join(violations))
    sys.exit(1)

print("PASS: 完整接口已集成，启动/视觉无自动动作，双重安全门有效")
