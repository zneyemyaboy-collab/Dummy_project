"""Friendly command parser for the PC-side Dummy Robot CLI."""

from __future__ import annotations

import shlex
import os
import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .command_registry import DEFAULT_REGISTRY, RGB_MODES, help_text
from .gripper_settings import GRASP_PULSE_US, HAND_CLOSE_PULSE_US


SEND = "SEND"
CONTROL = "CONTROL"
HELP = "HELP"
CLEAR = "CLEAR"
REOPEN = "REOPEN"
DEMO = "DEMO"
EXIT = "EXIT"
EMPTY = "EMPTY"
INVALID = "INVALID"
GRASP = "GRASP"
GRASP6D = "GRASP6D"


# Backward-compatible exported constants.  Their content is generated from the
# registry instead of being maintained as a second command definition.
HELP_TEXT = help_text()
ROBOT_HELP_TEXT = help_text("robot")
JOINT_HELP_TEXT = help_text("joint")
MAINTENANCE_HELP_TEXT = help_text("maintenance")
HELP_TOPICS = {
    "": HELP_TEXT,
    "robot": ROBOT_HELP_TEXT,
    "joint": JOINT_HELP_TEXT,
    "maintenance": MAINTENANCE_HELP_TEXT,
    "all": help_text("all"),
}


def _dc(code: str) -> str:
    return "import dummy_controller as dc; %s" % code


def _gripper(code: str) -> str:
    return "import local_gripper as grip; %s" % code


def _tcp_cal(code: str) -> str:
    return "import tcp_calibration as tc; %s" % code


@dataclass(frozen=True)
class ParsedCommand:
    action: str
    payload: str = ""
    error: str = ""


@dataclass(frozen=True)
class CompletionResult:
    """Updated input text plus the candidates relevant at the cursor."""

    text: str
    cursor: int
    options: Tuple[str, ...] = ()


class CommandParser:
    """Convert short CLI commands to existing CanMV Python calls."""

    REGISTRY = DEFAULT_REGISTRY
    TOP_LEVEL = DEFAULT_REGISTRY.top_level
    PY_DC_COMPLETIONS = DEFAULT_REGISTRY.python_completions

    def complete(self, source: str, cursor: int) -> CompletionResult:
        """Complete one token without changing text to the right of cursor."""

        cursor = min(max(0, int(cursor)), len(source))
        prefix = source[:cursor]
        suffix = source[cursor:]

        if prefix.startswith("py "):
            code = prefix[3:]
            # Python completion intentionally stays conservative: only the
            # existing public dc.* entry points are suggested.
            if " " not in code and code.startswith("dc."):
                return self._complete_token(
                    prefix, suffix, cursor, self.PY_DC_COMPLETIONS)
            if not code:
                new_prefix = prefix + "dc."
                return CompletionResult(
                    new_prefix + suffix, len(new_prefix), ("dc.",))
            return CompletionResult(source, cursor)

        words = prefix.split()
        ends_with_space = bool(prefix) and prefix[-1].isspace()
        if not words:
            context = ()
            choices = self.REGISTRY.completion_choices(())
        elif len(words) == 1 and not ends_with_space:
            context = ()
            choices = self.REGISTRY.completion_choices(())
        else:
            context_words = words if ends_with_space else words[:-1]
            context = tuple(word.lower() for word in context_words)
            if context and context[0] == "help":
                if len(context) == 1:
                    choices = self.REGISTRY.help_topics
                else:
                    choices = self.REGISTRY.completion_choices(context[1:])
            else:
                choices = self.REGISTRY.completion_choices(context)
        if not choices:
            return CompletionResult(source, cursor)
        return self._complete_token(prefix, suffix, cursor, choices)

    @staticmethod
    def _complete_token(prefix: str, suffix: str, cursor: int,
                        choices) -> CompletionResult:
        token_start = len(prefix)
        while token_start > 0 and not prefix[token_start - 1].isspace():
            token_start -= 1
        current = prefix[token_start:]
        matches = tuple(choice for choice in choices
                        if choice.lower().startswith(current.lower()))
        if not matches:
            return CompletionResult(prefix + suffix, cursor)

        completed = os.path.commonprefix(matches)
        if len(matches) == 1:
            completed = matches[0]
            if not completed.endswith(("(", ")")):
                completed += " "
        new_prefix = prefix[:token_start] + completed
        return CompletionResult(
            new_prefix + suffix,
            len(new_prefix),
            matches,
        )

    def parse(self, source: str) -> ParsedCommand:
        source = source.strip()
        if not source:
            return ParsedCommand(EMPTY)

        try:
            words = shlex.split(source, posix=True)
        except ValueError as error:
            return ParsedCommand(INVALID, error="命令格式错误：%s" % error)
        if not words:
            return ParsedCommand(EMPTY)

        command = words[0].lower()
        if command in ("help", "?", "帮助"):
            if len(words) == 1:
                return ParsedCommand(HELP)
            topic = " ".join(words[1:]).lower()
            if self.REGISTRY.is_help_topic(topic):
                return ParsedCommand(HELP, topic)
            return ParsedCommand(
                INVALID,
                error="未知帮助主题：%s；输入 help 查看可用分类" % topic)
        if command in ("exit", "quit", "退出"):
            return ParsedCommand(EXIT)
        if command in ("clear", "cls", "清屏"):
            return ParsedCommand(CLEAR)
        if command == "reopen":
            return ParsedCommand(REOPEN)
        if command == "demo" and len(words) == 1:
            return ParsedCommand(DEMO)
        if command == "status" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.status()"))
        if command == "stats" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.stats()"))
        if command == "info" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.device_info()"))
        if command == "angles" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.joint_angles()"))
        if command in ("auth", "authorization") and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.authorization_status()"))
        if command == "reconnect" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.reconnect()"))
        if command == "protocol":
            return self._parse_protocol(words)
        if command == "emergency-stop" and len(words) == 1:
            return ParsedCommand(SEND, _dc("dc.emergency_stop()"))
        if command == "robot":
            return self._parse_robot(words)
        if command in ("movej", "move-j"):
            return self._parse_move(words, linear=False)
        if command in ("movel", "move-l"):
            return self._parse_move(words, linear=True)
        if command == "hand":
            return self._parse_hand(words)
        if command in ("dummy-hand", "can-hand"):
            return self._parse_dummy_hand(words)
        if command == "joint":
            return self._parse_joint(words)
        if command == "tuning":
            return self._parse_tuning(words)
        if command == "vision":
            return self._parse_vision(words)
        if command == "grasp":
            return self._parse_grasp(words)
        if command == "grasp6d":
            if len(words) == 2 and words[1].lower() in ("preview", "status"):
                return ParsedCommand(GRASP6D, words[1].lower())
            return ParsedCommand(INVALID, error="grasp6d 仅支持 preview 或 status；当前 6D 不执行运动")
        if command == "teach":
            return self._parse_teach(words)
        if command in ("tcp-cal", "tcpcal"):
            return self._parse_tcp_cal(words)
        if command == "debug" and len(words) == 2:
            enabled = self._on_off(words[1])
            if enabled is not None:
                return ParsedCommand(SEND, _dc("dc.debug(%s)" % enabled))
            return ParsedCommand(INVALID, error="debug 仅支持 on 或 off")
        if command == "rgb":
            return self._parse_rgb(words)
        if command == "motion":
            return self._parse_motion(words)
        if command == "maintenance":
            return self._parse_maintenance(words)
        if command == "repl" and len(words) == 2 and words[1].lower() == "cancel":
            return ParsedCommand(CONTROL, "\x03")
        if command == "py":
            code = source[2:].lstrip()
            if not code:
                return ParsedCommand(INVALID, error="py 后必须提供一行 Python 代码")
            if "\r" in code or "\n" in code or "\x00" in code:
                return ParsedCommand(INVALID, error="一次只能发送一行 Python 代码")
            return ParsedCommand(SEND, code)

        return ParsedCommand(
            INVALID,
            error="未知命令：%s；输入 help 查看支持的命令" % words[0])

    @staticmethod
    def _on_off(value: str) -> Optional[str]:
        lowered = value.lower()
        if lowered in ("on", "true", "1", "开"):
            return "True"
        if lowered in ("off", "false", "0", "关"):
            return "False"
        return None

    @staticmethod
    def _number(value: str, name: str, minimum=None, maximum=None):
        try:
            parsed = float(value)
        except ValueError:
            raise ValueError("%s 必须是数值" % name)
        if not math.isfinite(parsed):
            raise ValueError("%s 必须是有限数值" % name)
        if minimum is not None and parsed < minimum:
            raise ValueError("%s 不能小于 %s" % (name, minimum))
        if maximum is not None and parsed > maximum:
            raise ValueError("%s 不能大于 %s" % (name, maximum))
        return repr(parsed)

    @staticmethod
    def _integer(value: str, name: str, minimum=None, maximum=None):
        try:
            parsed = int(value, 10)
        except ValueError:
            raise ValueError("%s 必须是十进制整数" % name)
        if minimum is not None and parsed < minimum:
            raise ValueError("%s 不能小于 %s" % (name, minimum))
        if maximum is not None and parsed > maximum:
            raise ValueError("%s 不能大于 %s" % (name, maximum))
        return parsed

    @classmethod
    def _joint_index(cls, value: str) -> int:
        return cls._integer(value, "关节号", 0, 6)

    @staticmethod
    def _invalid(error) -> ParsedCommand:
        return ParsedCommand(INVALID, error=str(error))

    def _parse_rgb(self, words) -> ParsedCommand:
        if len(words) == 2 and words[1].lower() == "white":
            return ParsedCommand(SEND, _dc("dc.rgb_mode(7)"))
        if len(words) in (2, 3) and words[1].lower() == "brightness":
            if len(words) == 2:
                return ParsedCommand(SEND, _dc("dc.rgb_brightness()"))
            try:
                percent = self._integer(words[2], "亮度", 0, 100)
            except ValueError as exc:
                return self._invalid(exc)
            return ParsedCommand(SEND, _dc("dc.rgb_brightness(%d)" % percent))
        if len(words) == 2:
            enabled = self._on_off(words[1])
            if enabled is not None:
                return ParsedCommand(SEND, _dc("dc.rgb_enable(%s)" % enabled))
        if len(words) == 3 and words[1].lower() == "mode":
            try:
                mode = int(words[2])
            except ValueError:
                mode = -1
            if str(mode) in RGB_MODES:
                return ParsedCommand(SEND, _dc("dc.rgb_mode(%d)" % mode))
            return ParsedCommand(
                INVALID,
                error=("RGB 模式只允许 0～7：0 彩色流动，1 白色渐变，"
                       "2 白色闪动，3 红色，4 绿色，5 蓝色，6 关闭，7 白色常亮"))
        return ParsedCommand(INVALID,
                             error="用法：rgb on|off|white、rgb mode <0～7> 或 rgb brightness [0～100]")

    def _parse_motion(self, words) -> ParsedCommand:
        if len(words) == 2 and words[1].lower() == "lock":
            return ParsedCommand(SEND, _dc("dc.disarm()"))
        if len(words) in (2, 3) and words[1].lower() == "unlock":
            seconds = 300
            if len(words) == 3:
                try:
                    seconds = int(words[2])
                except ValueError:
                    return ParsedCommand(INVALID, error="授权秒数必须是整数")
            if seconds < 10 or seconds > 3600:
                return ParsedCommand(INVALID, error="授权时间必须在 10～3600 秒之间")
            return ParsedCommand(
                SEND,
                _dc("dc.arm_motion('I_UNDERSTAND_MOTION', %d)" % seconds))
        return ParsedCommand(INVALID, error="用法：motion unlock [秒] 或 motion lock")

    def _parse_maintenance(self, words) -> ParsedCommand:
        if len(words) not in (2, 3) or words[1].lower() != "unlock":
            return ParsedCommand(
                INVALID, error="用法：maintenance unlock [秒]")
        try:
            seconds = (120 if len(words) == 2 else
                       self._integer(words[2], "维护授权秒数", 10, 600))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(
            SEND,
            _dc("dc.arm_maintenance('I_ACCEPT_MAINTENANCE', %d)" % seconds))

    def _parse_robot(self, words) -> ParsedCommand:
        if len(words) < 2:
            return ParsedCommand(INVALID, error="输入 help robot 查看用法")
        operation = words[1].lower()
        simple = {
            "enable": "dc.robot_enable(True)",
            "disable": "dc.robot_enable(False)",
            "home": "dc.homing()",
            "homing": "dc.homing()",
            "rest": "dc.resting()",
            "resting": "dc.resting()",
            "calibrate-home": "dc.calibrate_home_offset()",
            "reboot": "dc.reboot_dummy()",
        }
        if len(words) == 2 and operation in simple:
            return ParsedCommand(SEND, _dc(simple[operation]))
        try:
            if len(words) == 3 and operation == "speed":
                value = self._number(words[2], "关节速度", 0.001, 100.0)
                return ParsedCommand(
                    SEND, _dc("dc.set_joint_speed(%s)" % value))
            if len(words) == 3 and operation in ("accel", "acceleration"):
                value = self._number(words[2], "关节加速度", 0.0, 100.0)
                return ParsedCommand(
                    SEND, _dc("dc.set_joint_acc(%s)" % value))
            if operation == "current-limit" and len(words) in (2, 3):
                value = ("1.5" if len(words) == 2 else
                         self._number(words[2], "六轴电流上限", 0.0))
                return ParsedCommand(
                    SEND, _dc("dc.all_joint_current_limit(%s)" % value))
            if len(words) == 3 and operation == "mode":
                mode = self._integer(words[2], "命令模式", 1, 4)
                return ParsedCommand(
                    SEND, _dc("dc.set_command_mode(%d)" % mode))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(INVALID, error="机械臂命令无效；输入 help robot 查看用法")

    def _parse_move(self, words, linear: bool) -> ParsedCommand:
        if len(words) != 7:
            usage = ("movel X Y Z A B C" if linear else
                     "movej J1 J2 J3 J4 J5 J6")
            return ParsedCommand(INVALID, error="用法：" + usage)
        try:
            if linear:
                names = ("X(mm)", "Y(mm)", "Z(mm)",
                         "A(度)", "B(度)", "C(度)")
                values = [self._number(value, name)
                          for value, name in zip(words[1:], names)]
                return ParsedCommand(
                    SEND, _dc("dc.move_l(%s)" % ",".join(values)))
            limits = (
                (-170.0, 170.0), (-75.0, 90.0), (35.0, 180.0),
                (-180.0, 180.0), (-120.0, 120.0), (-720.0, 720.0),
            )
            values = [
                self._number(value, "J%d(度)" % (index + 1), *limits[index])
                for index, value in enumerate(words[1:])
            ]
            return ParsedCommand(
                SEND, _dc("dc.move_j(%s)" % ",".join(values)))
        except ValueError as error:
            return self._invalid(error)

    def _parse_hand(self, words) -> ParsedCommand:
        if len(words) == 2 and words[1].lower() in ("enable", "disable"):
            enabled = words[1].lower() == "enable"
            return ParsedCommand(
                SEND, _gripper("grip.%s()" %
                               ("enable" if enabled else "disable")))
        if len(words) == 2 and words[1].lower() in (
                "open", "close", "grasp", "status"):
            operation = words[1].lower()
            if operation == "close":
                return ParsedCommand(
                    SEND, _gripper("grip.set_pulse_us(%d)" % HAND_CLOSE_PULSE_US))
            if operation == "grasp":
                return ParsedCommand(
                    SEND, _gripper("grip.set_pulse_us(%d)" % GRASP_PULSE_US))
            return ParsedCommand(SEND, _gripper("grip.%s()" % operation))
        try:
            if len(words) == 3 and words[1].lower() == "angle":
                value = self._number(words[2], "夹爪角度", 0.0, 30.0)
                return ParsedCommand(
                    SEND, _gripper("grip.set_angle(%s)" % value))
            if len(words) == 3 and words[1].lower() == "pulse":
                value = self._integer(words[2], "夹爪脉宽(us)", 700, 2000)
                return ParsedCommand(
                    SEND, _gripper("grip.set_pulse_us(%d)" % value))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(
            INVALID,
            error=("K230夹爪命令无效；支持 enable/disable/open/close/grasp/"
                   "status/angle/pulse；输入 help hand 查看用法"))

    def _parse_dummy_hand(self, words) -> ParsedCommand:
        """Keep the unwired Dummy CAN hand endpoint available explicitly."""
        if len(words) == 2 and words[1].lower() in ("enable", "disable"):
            enabled = words[1].lower() == "enable"
            return ParsedCommand(
                SEND, _dc("dc.hand_enable(%s)" % enabled))
        try:
            if len(words) == 3 and words[1].lower() == "angle":
                value = self._number(words[2], "Dummy CAN夹爪角度", 0.0, 30.0)
                return ParsedCommand(
                    SEND, _dc("dc.hand_angle(%s)" % value))
            if len(words) == 3 and words[1].lower() in (
                    "current", "current-limit"):
                value = self._number(words[2], "Dummy CAN夹爪电流上限", 0.0, 1.0)
                return ParsedCommand(
                    SEND, _dc("dc.hand_current_limit(%s)" % value))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(
            INVALID,
            error="Dummy CAN夹爪命令无效；输入 help dummy-hand 查看用法")

    def _parse_joint(self, words) -> ParsedCommand:
        if len(words) < 3:
            return ParsedCommand(INVALID, error="输入 help joint 查看用法")
        try:
            index = self._joint_index(words[1])
        except ValueError as error:
            return self._invalid(error)
        operation = words[2].lower()
        try:
            if operation == "angle" and len(words) in (3, 4):
                refresh = len(words) == 4 and words[3].lower() == "refresh"
                if len(words) == 4 and not refresh:
                    raise ValueError("angle 的可选参数只能是 refresh")
                return ParsedCommand(
                    SEND, _dc("dc.joint_angle(%d, %s)" % (index, refresh)))
            if operation in ("temperature", "temp") and len(words) == 3:
                return ParsedCommand(
                    SEND, _dc("dc.joint_temperature(%d)" % index))
            if operation == "update" and len(words) == 3:
                return ParsedCommand(
                    SEND, _dc("dc.joint_update_angle(%d)" % index))
            if operation in ("enable", "disable") and len(words) == 3:
                enabled = operation == "enable"
                return ParsedCommand(
                    SEND, _dc("dc.joint_enable(%d, %s)" %
                              (index, enabled)))
            toggle_calls = {
                "temperature-monitor": "joint_temperature_monitor",
                "enable-on-boot": "joint_enable_on_boot",
                "stall-protect": "joint_stall_protect",
            }
            if operation in toggle_calls and len(words) == 4:
                enabled = self._on_off(words[3])
                if enabled is None:
                    raise ValueError("%s 仅支持 on 或 off" % operation)
                return ParsedCommand(
                    SEND, _dc("dc.%s(%d, %s)" %
                              (toggle_calls[operation], index, enabled)))
            if operation == "position-time" and len(words) == 5:
                position = self._number(words[3], "位置")
                speed = self._number(words[4], "速度限制", 0.0)
                return ParsedCommand(
                    SEND, _dc("dc.joint_position_with_time(%d, %s, %s)" %
                              (index, position, speed)))
            scalar_calls = {
                "position": ("joint_position", "位置", None, None),
                "velocity": ("joint_velocity", "速度", None, None),
                "velocity-limit": (
                    "joint_velocity_limit", "速度限制", 0.0, None),
                "current": ("joint_current", "电流", None, None),
                "current-limit": (
                    "joint_current_limit", "电流上限", 0.0, None),
                "acceleration": (
                    "joint_acceleration", "加速度", 0.0, None),
            }
            if operation in scalar_calls and len(words) == 4:
                function, name, minimum, maximum = scalar_calls[operation]
                value = self._number(words[3], name, minimum, maximum)
                return ParsedCommand(
                    SEND, _dc("dc.%s(%d, %s)" %
                              (function, index, value)))
            if operation == "node-id" and len(words) == 4:
                node_id = self._integer(words[3], "节点ID", 0, 15)
                return ParsedCommand(
                    SEND, _dc("dc.joint_node_id(%d, %d)" %
                              (index, node_id)))
            dce_calls = {
                "dce-kp": "joint_dce_kp", "dce-kv": "joint_dce_kv",
                "dce-ki": "joint_dce_ki", "dce-kd": "joint_dce_kd",
            }
            if operation in dce_calls and len(words) == 4:
                value = self._integer(
                    words[3], operation, -0x80000000, 0x7FFFFFFF)
                return ParsedCommand(
                    SEND, _dc("dc.%s(%d, %d)" %
                              (dce_calls[operation], index, value)))
            no_arg_calls = {
                "apply-home-offset": "joint_apply_home_offset",
                "calibrate": "joint_calibrate",
                "erase-configs": "joint_erase_configs",
                "reboot": "joint_reboot",
            }
            if operation in no_arg_calls and len(words) == 3:
                return ParsedCommand(
                    SEND, _dc("dc.%s(%d)" %
                              (no_arg_calls[operation], index)))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(INVALID, error="关节命令无效；输入 help joint 或 help maintenance")

    def _parse_tuning(self, words) -> ParsedCommand:
        try:
            if len(words) == 4 and words[1].lower() == "freq-amp":
                frequency = self._number(words[2], "频率(Hz)", 0.1, 5.0)
                amplitude = self._number(words[3], "幅度(度)", 1.0, 50.0)
                return ParsedCommand(
                    SEND, _dc("dc.tuning_freq_amp(%s, %s)" %
                              (frequency, amplitude)))
            if len(words) == 3 and words[1].lower() == "flag":
                flag = self._integer(words[2], "调参位掩码", 0, 63)
                return ParsedCommand(
                    SEND, _dc("dc.tuning_flag(%d)" % flag))
        except ValueError as error:
            return self._invalid(error)
        return ParsedCommand(
            INVALID, error="用法：tuning freq-amp <频率> <幅度> 或 tuning flag <0~63>")

    def _parse_teach(self, words) -> ParsedCommand:
        if len(words) == 2:
            operation = words[1].lower()
            calls = {
                "start": "ct.start()",
                "status": "ct.status()",
                "angles": "ct.angles()",
                "close": "ct.close()",
            }
            if operation in calls:
                return ParsedCommand(
                    SEND, "import calibration_teach as ct; %s" %
                    calls[operation])
        if len(words) in (3, 4) and words[1].lower() == "jog":
            return ParsedCommand(
                INVALID,
                error="teach jog 已禁用：真机 MoveL 坐标方向验证失败，请使用人工摆位触点流程")
        return ParsedCommand(
            INVALID,
            error="用法：teach start|status|jog <x+|x-|y+|y-|z+|z-> [0.2~10mm]|angles|close")

    def _parse_tcp_cal(self, words) -> ParsedCommand:
        """Parse the non-actuating six-pose TCP calibration wizard."""

        if len(words) < 2:
            return ParsedCommand(
                INVALID,
                error=("用法：tcp-cal start [长度]|restart [长度]|capture [1~6]|"
                       "length <mm>|drop <1~6>|status|solve|result|abort|"
                       "compensate <J2> <J3> <J4> <J5> [长度]|verify|candidate|verify-reset"))
        operation = words[1].lower()
        if len(words) == 2 and operation in (
                "status", "solve", "result", "abort", "verify",
                "candidate", "verify-reset"):
            method = "verify_reset" if operation == "verify-reset" else operation
            return ParsedCommand(
                SEND, _tcp_cal("tc.%s()" % method))
        if operation in ("start", "restart") and len(words) in (2, 3):
            try:
                length = ("170.5" if len(words) == 2 else
                          self._number(words[2], "作用中心长度", 20.0, 300.0))
            except ValueError as error:
                return self._invalid(error)
            return ParsedCommand(
                SEND, _tcp_cal("tc.start(%s, reset=%s)" %
                               (length, operation == "restart")))
        if operation == "capture" and len(words) in (2, 3):
            if len(words) == 2:
                return ParsedCommand(SEND, _tcp_cal("tc.capture()"))
            try:
                index = self._integer(words[2], "姿态序号", 1, 6)
            except ValueError as error:
                return self._invalid(error)
            return ParsedCommand(
                SEND, _tcp_cal("tc.capture(%d)" % index))
        if operation == "length" and len(words) == 3:
            try:
                length = self._number(
                    words[2], "作用中心长度", 20.0, 300.0)
            except ValueError as error:
                return self._invalid(error)
            return ParsedCommand(
                SEND, _tcp_cal("tc.set_length(%s)" % length))
        if operation == "drop" and len(words) == 3:
            try:
                index = self._integer(words[2], "姿态序号", 1, 6)
            except ValueError as error:
                return self._invalid(error)
            return ParsedCommand(SEND, _tcp_cal("tc.drop(%d)" % index))
        if operation == "compensate" and len(words) in (6, 7):
            try:
                corrections = [self._number(
                    words[index], "J%d零位补偿" % index, -10.0, 10.0)
                    for index in range(2, 6)]
                length = ("None" if len(words) == 6 else self._number(
                    words[6], "作用中心长度", 20.0, 300.0))
            except ValueError as error:
                return self._invalid(error)
            return ParsedCommand(
                SEND, _tcp_cal("tc.compensate(%s, %s, %s, %s, %s)" %
                               tuple(corrections + [length])))
        return ParsedCommand(
            INVALID,
            error=("用法：tcp-cal start [长度]|restart [长度]|capture [1~6]|"
                   "length <mm>|drop <1~6>|status|solve|result|abort|"
                   "compensate <J2> <J3> <J4> <J5> [长度]|verify|candidate|verify-reset"))

    @staticmethod
    def _parse_grasp(words) -> ParsedCommand:
        aliases = {"红": "RED", "红色": "RED", "蓝": "BLUE", "蓝色": "BLUE",
                   "黄": "YELLOW", "黄色": "YELLOW", "绿": "GREEN", "绿色": "GREEN",
                   "肤色": "SKIN", "肉色": "SKIN"}
        if len(words) == 2 and words[1].lower() == "status":
            return ParsedCommand(GRASP, "status")
        mode = "execute"
        destination = ""
        if len(words) == 9 and words[1].lower() == "override":
            mode, raw = "override", words[2]
            try:
                joints = [float(word) for word in words[3:9]]
            except ValueError:
                return ParsedCommand(INVALID, error="放置 MoveJ 角度必须是有限数值")
            if not all(math.isfinite(value) for value in joints):
                return ParsedCommand(INVALID, error="放置 MoveJ 角度必须是有限数值")
            limits = ((-170, 170), (-75, 90), (35, 180), (-180, 180),
                      (-120, 120), (-720, 720))
            if any(not low <= value <= high
                   for value, (low, high) in zip(joints, limits)):
                return ParsedCommand(INVALID, error="放置 MoveJ 角度超出关节限位")
            destination = " " + " ".join("%.6f" % value for value in joints)
        elif len(words) == 3 and words[1].lower() == "preview":
            mode, raw = "preview", words[2]
        elif len(words) >= 2 and words[1].lower() == "override":
            return ParsedCommand(
                INVALID,
                error="用法：grasp override <颜色> <J1> <J2> <J3> <J4> <J5> <J6>")
        elif len(words) == 2:
            raw = words[1]
        else:
            return ParsedCommand(INVALID, error="用法：grasp <颜色> | grasp override <颜色> <J1> <J2> <J3> <J4> <J5> <J6> | grasp preview <颜色> | grasp status")
        color = aliases.get(raw, raw.upper())
        if color not in ("RED", "BLUE", "SKIN", "YELLOW", "GREEN"):
            return ParsedCommand(INVALID, error="颜色支持 red/blue/skin/yellow/green，也可输入中文颜色")
        return ParsedCommand(GRASP, "%s %s%s" % (mode, color, destination))

    @staticmethod
    def _parse_vision(words) -> ParsedCommand:
        if len(words) != 2:
            return ParsedCommand(
                INVALID, error="用法：vision start|stop|status")
        operation = words[1].lower()
        if operation == "start":
            return ParsedCommand(
                SEND, "import vision_service as vs; vs.start()")
        if operation == "stop":
            return ParsedCommand(
                SEND, "import vision_service as vs; vs.stop()")
        if operation == "status":
            return ParsedCommand(
                SEND, "import vision_service as vs; vs.status()")
        return ParsedCommand(
            INVALID, error="vision 仅支持 start、stop、status")

    @staticmethod
    def _parse_protocol(words) -> ParsedCommand:
        if len(words) != 2:
            return ParsedCommand(
                INVALID, error="用法：protocol status|invalidate")
        operation = words[1].lower()
        if operation == "status":
            return ParsedCommand(SEND, _dc("dc.protocol_cache_status()"))
        if operation == "invalidate":
            return ParsedCommand(
                SEND, _dc("dc.invalidate_protocol_cache()"))
        return ParsedCommand(
            INVALID, error="protocol 仅支持 status、invalidate")
