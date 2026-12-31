"""Offline tests for the PC-side Dummy Robot CLI."""

from __future__ import annotations

import io
import pathlib
import sys
import tempfile
import threading


ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cli.command import (  # noqa: E402
    CONTROL,
    HELP,
    INVALID,
    SEND,
    CommandParser,
    help_text,
)
from cli.command_registry import DEFAULT_REGISTRY  # noqa: E402
from cli.logger import (  # noqa: E402
    ERROR,
    HEARTBEAT,
    ROBOT,
    SUCCESS,
    VISION,
    WARNING,
    CliLogger,
)
from cli.events import HeartbeatCoalescer  # noqa: E402
from cli.history import CommandHistory  # noqa: E402
import cli.main  # noqa: E402
from cli.main import DummyCli, SerialConnection, SerialLineFramer  # noqa: E402
from cli.terminal import InteractiveTerminal, LineBuffer, display_width  # noqa: E402
from cli.terminal import (  # noqa: E402
    KEY_CTRL_A,
    KEY_CTRL_E,
    KEY_CTRL_R,
    KEY_CTRL_U,
    KEY_CTRL_W,
    KEY_ENTER,
    KEY_TAB,
)

# 测试里的 DummyCli 不得写实机事件日志 calibration_data/cli_events.log。
cli.main.EVENT_LOG_PATH = None


def test_log_classification_and_fallback():
    logger = CliLogger(color=False)
    cases = [
        ("[00:00:01.000][STATUS][OK] K230运行", HEARTBEAT),
        ("[00:00:01.000][VISION][INFO] 检测到红色方块", VISION),
        ("[00:00:01.000][TARGET][INFO] 已锁定目标", VISION),
        ("[00:00:01.000][ROBOT][INFO] 运动完成", ROBOT),
        ("[00:00:01.000][ROBOT][OK] 请求已接收", SUCCESS),
        ("[00:00:01.000][USB][WARN] Dummy断开", WARNING),
        ("[00:00:01.000][PROTO][ERROR] ACK超时", ERROR),
    ]
    for line, expected in cases:
        assert logger.classify(line).kind == expected
        rendered = logger.format_serial(line)
        assert "\x1b[" not in rendered
        assert rendered.startswith("[%s]" % expected)
    assert logger.classify("[VISION] 摄像头就绪").kind == VISION
    assert logger.classify("[GRIPPER] 夹爪已张开").kind == ROBOT


def test_color_records_have_ansi_codes():
    logger = CliLogger(color=True)
    rendered = logger.format_serial(
        "[00:00:01.000][STATUS][OK] K230运行")
    assert "\x1b[2;32m" in rendered
    assert rendered.endswith("\x1b[0m")

    success = logger.format_serial(
        "[00:00:01.000][ROBOT][OK] ACK已确认")
    assert "\x1b[32;1m" in success


def test_repl_echo_is_removed_but_appended_heartbeat_survives():
    logger = CliLogger(color=False)
    command = "import dummy_controller as dc; dc.status()"
    assert logger.normalize_serial_line(">>> " + command, command) is None
    mixed = command + "[00:00:03.000][STATUS][OK] Dummy在线"
    assert logger.normalize_serial_line(mixed, command) == (
        "[00:00:03.000][STATUS][OK] Dummy在线")
    assert logger.normalize_serial_line("... ") is None


def test_input_buffer_editing():
    buffer = LineBuffer()
    buffer.insert("STAR_VISION")
    buffer.cursor = 4
    buffer.insert("T")
    assert buffer.text == "START_VISION"
    buffer.left()
    buffer.backspace()
    assert buffer.text == "STAT_VISION"
    buffer.set("START_VISION")
    buffer.home()
    buffer.delete()
    assert buffer.text == "TART_VISION"

    buffer.set("robot speed 20")
    buffer.cursor = len("robot speed")
    buffer.delete_previous_word()
    assert buffer.text == "robot  20"
    buffer.kill_before_cursor()
    assert buffer.text == " 20"


def test_chinese_display_width_and_single_line_viewport():
    assert display_width("中文A") == 5
    output = io.StringIO()
    terminal = InteractiveTerminal(
        stream=output, ansi=True, prompt="CMD > ", columns=12)
    terminal.buffer.set("abc中文def")
    terminal.begin_input()

    rendered = output.getvalue()
    assert "abc中文def" not in rendered
    assert rendered.endswith("CMD > 文def")
    assert terminal.buffer.text == "abc中文def"

    output.seek(0)
    output.truncate(0)
    terminal.buffer.set("A中文")
    terminal.buffer.cursor = 1
    terminal.begin_input()
    assert output.getvalue().endswith("CMD > A中文\x1b[4D")


def test_heartbeat_redraw_preserves_pending_input_and_cursor():
    output = io.StringIO()
    terminal = InteractiveTerminal(stream=output, ansi=True, prompt="CMD > ")
    terminal.buffer.set("START_VISION")
    terminal.buffer.cursor = 5
    terminal.begin_input()
    terminal.write_event("[HEARTBEAT] Dummy Online")

    rendered = output.getvalue()
    assert "[HEARTBEAT] Dummy Online\n" in rendered
    # The pending command is redrawn after the heartbeat, and the cursor is
    # restored five characters before the end (START|_VISION).
    assert rendered.endswith("CMD > START_VISION\x1b[7D")
    assert terminal.buffer.text == "START_VISION"
    assert terminal.buffer.cursor == 5

    for sequence in range(20):
        terminal.write_event("[HEARTBEAT] sequence=%d" % sequence)
    assert terminal.buffer.text == "START_VISION"
    assert terminal.buffer.cursor == 5


def test_plain_text_redraw_preserves_pending_input():
    output = io.StringIO()
    terminal = InteractiveTerminal(stream=output, ansi=False, prompt="CMD > ")
    terminal.buffer.set("status")
    terminal.begin_input()
    terminal.write_event("[HEARTBEAT] ONLINE")
    assert output.getvalue().endswith("CMD > status")
    assert terminal.buffer.text == "status"


def test_heartbeat_coalescing_keeps_changes_and_failures_visible():
    gate = HeartbeatCoalescer(interval_s=9.0)
    first = gate.process(
        "[00:00:03.000][STATUS][OK] K230运行 | Dummy在线 | 计数40/40/0",
        now=0.0)
    duplicate = gate.process(
        "[00:00:06.000][STATUS][OK] K230运行 | Dummy在线 | 计数41/41/0",
        now=3.0)
    summary = gate.process(
        "[00:00:12.000][STATUS][OK] K230运行 | Dummy在线 | 计数43/43/0",
        now=9.0)
    failure = gate.process(
        "[00:00:13.000][STATUS][OK] K230运行 | Dummy在线 | 计数44/43/1",
        now=10.0)
    disconnected = gate.process(
        "[00:00:14.000][STATUS][WARN] K230运行 | Dummy离线 | 计数44/43/1",
        now=11.0)

    assert first.emit
    assert not duplicate.emit
    assert summary.emit and "已合并1条重复心跳" in summary.text
    assert failure.emit
    assert disconnected.emit


def test_dummy_cli_coalesces_only_stable_heartbeat_display():
    output = io.StringIO()
    cli = DummyCli(
        "COM_TEST", 115200, color=False, stream=output,
        input_stream=io.StringIO(), persist_history=False,
        heartbeat_interval=999.0,
    )
    cli._on_serial_line(
        "[00:00:03.000][STATUS][OK] K230运行 | Dummy在线 | 计数1/1/0")
    cli._on_serial_line(
        "[00:00:06.000][STATUS][OK] K230运行 | Dummy在线 | 计数2/2/0")
    cli._on_serial_line(
        "[00:00:07.000][STATUS][WARN] K230运行 | Dummy离线 | 计数2/2/0")
    rendered = output.getvalue()
    assert rendered.count("[STATUS]") == 1
    assert rendered.count("[SYSTEM] ⚠") == 1
    assert "Dummy在线" in rendered
    assert "Dummy离线" in rendered


def test_dummy_cli_default_heartbeat_shows_only_state_changes():
    output = io.StringIO()
    cli = DummyCli("COM_TEST", 115200, color=False, stream=output,
                   input_stream=io.StringIO(), persist_history=False)
    cli._on_serial_line(
        "[00:00:03.000][STATUS][OK] K230运行 | Dummy在线 | 计数1/1/0")
    cli._on_serial_line(
        "[00:01:03.000][STATUS][OK] K230运行 | Dummy在线 | 计数21/21/0")
    cli._on_serial_line(
        "[00:01:04.000][STATUS][WARN] K230运行 | Dummy离线 | 计数21/21/0")
    rendered = output.getvalue()
    assert rendered.count("Dummy在线") == 1
    assert rendered.count("Dummy离线") == 1


def test_dummy_cli_hides_legacy_verbose_vision_diagnostics_in_normal_mode():
    output = io.StringIO()
    cli = DummyCli(
        "COM_TEST", 115200, color=False, stream=output,
        input_stream=io.StringIO(), persist_history=False,
        heartbeat_interval=0.0,
    )
    cli._on_serial_line(
        "[SYSTEM] -> 颜色=GREEN#1 来源=lab_blob_partial 框=(1,2,3,4) "
        "像素=1717 填充率=0.91 LAB=(50,-51,36)")
    cli._on_serial_line(
        "[SYSTEM] -> 状态/过滤/耗时={'raw_candidates': 3, 'total_ms': 64}")
    cli._on_serial_line("[VISION] FPS=8.4 目标=GREEN#1/TRACK Dummy=READY "
                        "actuation=disabled")
    rendered = output.getvalue()
    assert "来源=lab_blob_partial" not in rendered
    assert "状态/过滤/耗时" not in rendered
    assert "FPS=8.4" in rendered


def test_persistent_history_and_shell_shortcuts():
    class ScriptedTerminal(InteractiveTerminal):
        def __init__(self, keys, **kwargs):
            super().__init__(**kwargs)
            self.keys = iter(keys)

        def _read_key(self):
            return next(self.keys)

    with tempfile.TemporaryDirectory() as directory:
        path = pathlib.Path(directory) / "history.txt"
        store = CommandHistory(path, limit=3)
        assert store.save(("status", "status", "vision status", "angles"))
        assert store.load() == ["status", "vision status", "angles"]

        terminal = ScriptedTerminal(
            [KEY_CTRL_R, KEY_ENTER],
            stream=io.StringIO(), input_stream=io.StringIO(), ansi=True,
            history_store=store,
        )
        assert terminal.readline() == "angles"

        editor = ScriptedTerminal(
            list("abc def") + [KEY_CTRL_W] + list("status") +
            [KEY_CTRL_A, KEY_CTRL_E, KEY_CTRL_U] + list("info") +
            [KEY_ENTER],
            stream=io.StringIO(), input_stream=io.StringIO(), ansi=True,
        )
        assert editor.readline() == "info"


def test_command_parser_and_validation():
    parser = CommandParser()
    status = parser.parse("status")
    assert status.action == SEND
    assert status.payload.endswith("dc.status()")

    assert parser.parse("debug on").payload.endswith("dc.debug(True)")
    assert parser.parse("rgb mode 0").payload.endswith("dc.rgb_mode(0)")
    assert parser.parse("rgb mode 5").payload.endswith("dc.rgb_mode(5)")
    assert parser.parse("rgb mode 6").payload.endswith("dc.rgb_mode(6)")
    assert parser.parse("rgb mode 7").payload.endswith("dc.rgb_mode(7)")
    assert parser.parse("rgb white").payload.endswith("dc.rgb_mode(7)")
    assert parser.parse("rgb mode 8").action == INVALID
    assert parser.parse("rgb brightness").payload.endswith("dc.rgb_brightness()")
    for percent in (0, 30, 100):
        assert parser.parse("rgb brightness %d" % percent).payload.endswith("dc.rgb_brightness(%d)" % percent)
    for bad in ("101", "-1", "1.5", "True", "10 20"):
        assert parser.parse("rgb brightness " + bad).action == INVALID
    assert parser.parse("motion unlock 301").payload.endswith(
        "dc.arm_motion('I_UNDERSTAND_MOTION', 301)")
    assert parser.parse("motion unlock 0").action == INVALID
    assert parser.parse("motion unlock 9").action == INVALID
    assert parser.parse("maintenance unlock 120").payload.endswith(
        "dc.arm_maintenance('I_ACCEPT_MAINTENANCE', 120)")
    assert parser.parse("help joint").action == HELP
    assert "joint <号> angle" in help_text("joint")
    assert parser.parse("vision start").payload == (
        "import vision_service as vs; vs.start()")
    assert parser.parse("vision stop").payload.endswith("vs.stop()")
    assert parser.parse("vision status").payload.endswith("vs.status()")
    assert parser.parse("vision run").action == INVALID
    assert parser.parse("teach start").payload.endswith("ct.start()")
    assert parser.parse("teach status").payload.endswith("ct.status()")
    assert parser.parse("teach angles").payload.endswith("ct.angles()")
    assert parser.parse("teach close").payload.endswith("ct.close()")
    assert parser.parse("tcp-cal start 170.5").payload.endswith(
        "tc.start(170.5, reset=False)")
    assert parser.parse("tcp-cal restart 169").payload.endswith(
        "tc.start(169.0, reset=True)")
    assert parser.parse("tcp-cal capture").payload.endswith("tc.capture()")
    assert parser.parse("tcp-cal capture 6").payload.endswith("tc.capture(6)")
    assert parser.parse("tcp-cal length 171.25").payload.endswith(
        "tc.set_length(171.25)")
    assert parser.parse("tcp-cal drop 2").payload.endswith("tc.drop(2)")
    assert parser.parse("tcp-cal solve").payload.endswith("tc.solve()")
    assert parser.parse(
        "tcp-cal compensate -2.14 0.44 3.48 -1.55 170.5"
    ).payload.endswith(
        "tc.compensate(-2.14, 0.44, 3.48, -1.55, 170.5)")
    assert parser.parse("tcp-cal verify").payload.endswith("tc.verify()")
    assert parser.parse("tcp-cal candidate").payload.endswith(
        "tc.candidate()")
    assert parser.parse("tcp-cal verify-reset").payload.endswith(
        "tc.verify_reset()")
    assert parser.parse("tcp-cal capture 7").action == INVALID
    assert parser.parse("tcp-cal length 301").action == INVALID
    assert parser.parse(
        "tcp-cal compensate -11 0 0 0 170.5").action == INVALID
    assert parser.parse("teach jog x+ 5").action == INVALID
    assert "已禁用" in parser.parse("teach jog x+ 5").error
    assert parser.parse("teach jog z-").action == INVALID
    assert parser.parse("teach jog q+ 1").action == INVALID
    assert parser.parse("teach jog x+ 11").action == INVALID
    assert parser.parse("protocol status").payload.endswith(
        "dc.protocol_cache_status()")
    assert parser.parse("protocol invalidate").payload.endswith(
        "dc.invalidate_protocol_cache()")
    assert parser.parse("protocol refresh").action == INVALID
    assert parser.parse("repl cancel").action == CONTROL
    assert parser.parse("START_VISION").action == INVALID


def test_command_registry_drives_help_and_completion():
    parser = CommandParser()

    assert parser.TOP_LEVEL == DEFAULT_REGISTRY.top_level
    assert len(DEFAULT_REGISTRY.python_completions) == len(
        set(DEFAULT_REGISTRY.python_completions))
    assert parser.parse("help robot speed").action == HELP
    assert parser.parse("help robot speed").payload == "robot speed"
    assert parser.parse("help unknown-topic").action == INVALID

    detail = help_text("robot speed")
    assert "命令：robot speed <速度>" in detail
    assert "单位=度/秒" in detail
    assert "范围=0~100，不含 0" in detail
    assert "风险：运动授权" in detail

    categories = help_text()
    assert "系统与连接" in categories
    assert "机械臂高层控制" in categories
    assert "高危维护" in categories
    assert "标定示教" in categories

    help_completion = parser.complete("help robot h", len("help robot h"))
    assert help_completion.text == "help robot home "
    assert help_completion.options == ("home",)


def test_complete_robot_command_surface():
    parser = CommandParser()
    valid = {
        "info": "dc.device_info()",
        "angles": "dc.joint_angles()",
        "robot enable": "dc.robot_enable(True)",
        "robot disable": "dc.robot_enable(False)",
        "robot home": "dc.homing()",
        "robot rest": "dc.resting()",
        "robot speed 20": "dc.set_joint_speed(20.0)",
        "robot accel 30": "dc.set_joint_acc(30.0)",
        "robot current-limit": "dc.all_joint_current_limit(1.5)",
        "robot current-limit 0.8": "dc.all_joint_current_limit(0.8)",
        "robot mode 3": "dc.set_command_mode(3)",
        "robot calibrate-home": "dc.calibrate_home_offset()",
        "robot reboot": "dc.reboot_dummy()",
        "movej 0 0 90 0 0 0": "dc.move_j(0.0,0.0,90.0,0.0,0.0,0.0)",
        "movel 100 20 200 0 90 0": "dc.move_l(100.0,20.0,200.0,0.0,90.0,0.0)",
        "hand angle 15": "grip.set_angle(15.0)",
        "hand enable": "grip.enable()",
        "hand disable": "grip.disable()",
        "hand open": "grip.open()",
        "hand close": "grip.set_pulse_us(1100)",
        "hand grasp": "grip.set_pulse_us(1100)",
        "hand pulse 1700": "grip.set_pulse_us(1700)",
        "hand status": "grip.status()",
        "dummy-hand angle 15": "dc.hand_angle(15.0)",
        "dummy-hand enable": "dc.hand_enable(True)",
        "dummy-hand disable": "dc.hand_enable(False)",
        "dummy-hand current 0.7": "dc.hand_current_limit(0.7)",
        "joint 1 angle refresh": "dc.joint_angle(1, True)",
        "joint 2 temperature": "dc.joint_temperature(2)",
        "joint 0 update": "dc.joint_update_angle(0)",
        "joint 3 enable": "dc.joint_enable(3, True)",
        "joint 3 disable": "dc.joint_enable(3, False)",
        "joint 1 temperature-monitor on": "dc.joint_temperature_monitor(1, True)",
        "joint 1 position-time 2.5 5": "dc.joint_position_with_time(1, 2.5, 5.0)",
        "joint 1 position 2.5": "dc.joint_position(1, 2.5)",
        "joint 1 velocity -1.5": "dc.joint_velocity(1, -1.5)",
        "joint 1 velocity-limit 3": "dc.joint_velocity_limit(1, 3.0)",
        "joint 1 current -0.2": "dc.joint_current(1, -0.2)",
        "joint 1 current-limit 1.5": "dc.joint_current_limit(1, 1.5)",
        "joint 1 node-id 6": "dc.joint_node_id(1, 6)",
        "joint 1 acceleration 30": "dc.joint_acceleration(1, 30.0)",
        "joint 1 enable-on-boot off": "dc.joint_enable_on_boot(1, False)",
        "joint 1 stall-protect on": "dc.joint_stall_protect(1, True)",
        "joint 1 dce-kp 1000": "dc.joint_dce_kp(1, 1000)",
        "joint 1 dce-kv 80": "dc.joint_dce_kv(1, 80)",
        "joint 1 dce-ki 200": "dc.joint_dce_ki(1, 200)",
        "joint 1 dce-kd 250": "dc.joint_dce_kd(1, 250)",
        "joint 1 apply-home-offset": "dc.joint_apply_home_offset(1)",
        "joint 1 calibrate": "dc.joint_calibrate(1)",
        "joint 1 erase-configs": "dc.joint_erase_configs(1)",
        "joint 1 reboot": "dc.joint_reboot(1)",
        "tuning freq-amp 1 5": "dc.tuning_freq_amp(1.0, 5.0)",
        "tuning flag 3": "dc.tuning_flag(3)",
    }
    for source, expected_tail in valid.items():
        parsed = parser.parse(source)
        assert parsed.action == SEND, (source, parsed)
        assert parsed.payload.endswith(expected_tail), (source, parsed.payload)

    invalid = (
        "movej 171 0 90 0 0 0",
        "movej 0 0 34 0 0 0",
        "movel 1 2 NaN 0 0 0",
        "hand angle 31",
        "hand current 0.7",
        "robot current-limit -0.1",
        "joint 7 angle",
        "joint 1 node-id 16",
        "joint 1 temperature-monitor maybe",
        "joint 1 dce-kp 1.5",
        "tuning flag 64",
        "tuning freq-amp 6 5",
    )
    for source in invalid:
        assert parser.parse(source).action == INVALID, source


def test_command_completion():
    parser = CommandParser()

    ambiguous = parser.complete("sta", 3)
    assert ambiguous.text == "stat"
    assert ambiguous.options == ("status", "stats")

    unique = parser.complete("rgb m", 5)
    assert unique.text == "rgb mode "
    assert unique.cursor == len(unique.text)

    mode = parser.complete("rgb mode ", 9)
    assert mode.options == ("0", "1", "2", "3", "4", "5", "6", "7")

    vision = parser.complete("vision st", 9)
    assert vision.text == "vision st"
    assert vision.options == ("start", "stop", "status")

    vision_stop = parser.complete("vision sto", 10)
    assert vision_stop.text == "vision stop "

    protocol = parser.complete("protocol i", 10)
    assert protocol.text == "protocol invalidate "

    teach = parser.complete("teach ", 6)
    assert "jog" not in teach.options
    assert "angles" in teach.options

    tcp_cal = parser.complete("tcp-cal ", len("tcp-cal "))
    assert "capture" in tcp_cal.options
    assert "length" in tcp_cal.options
    tcp_capture = parser.complete(
        "tcp-cal capture ", len("tcp-cal capture "))
    assert tcp_capture.options == ("1", "2", "3", "4", "5", "6")

    robot = parser.complete("robot h", 7)
    assert robot.text == "robot home "

    joint_number = parser.complete("joint ", 6)
    assert joint_number.options == ("0", "1", "2", "3", "4", "5", "6")

    joint_action = parser.complete("joint 1 dce-", 12)
    assert joint_action.options == ("dce-kp", "dce-kv", "dce-ki", "dce-kd")

    joint_toggle = parser.complete("joint 1 stall-protect ", 22)
    assert joint_toggle.options == ("on", "off")

    python_call = parser.complete("py dc.hom", 9)
    assert python_call.text == "py dc.homing()"
    assert python_call.options == ("dc.homing()",)

    python_root = parser.complete("py ", 3)
    assert python_root.text == "py dc."

    middle = parser.complete("debZZ", 3)
    assert middle.text == "debug ZZ"
    assert middle.cursor == 6


def test_terminal_tab_completion_and_candidate_list():
    class ScriptedTerminal(InteractiveTerminal):
        def __init__(self, keys, **kwargs):
            super().__init__(**kwargs)
            self.keys = iter(keys)

        def _read_key(self):
            return next(self.keys)

    output = io.StringIO()
    terminal = ScriptedTerminal(
        ["s", "t", "a", KEY_TAB, KEY_TAB, KEY_ENTER],
        stream=output,
        input_stream=io.StringIO(),
        ansi=True,
    )
    result = terminal.readline(completer=CommandParser().complete)
    assert result == "stat"
    assert "[COMPLETION] status  stats" in output.getvalue()


def test_serial_line_framer_handles_cr_lf_and_utf8_chunks():
    lines = []
    framer = SerialLineFramer(lines.append)
    encoded = "心跳正常\r\nDummy在线\n".encode("utf-8")
    for byte in encoded:
        framer.feed(bytes([byte]))
    framer.flush()
    assert lines == ["心跳正常", "Dummy在线"]


class _DisconnectingSerial:
    def __init__(self, **_kwargs):
        self.is_open = True
        self.in_waiting = 64
        self._reads = 0

    def read(self, _size):
        self._reads += 1
        if self._reads == 1:
            return b"[00:00:01.000][STATUS][OK] online\r\n"
        raise OSError("cable removed")

    def write(self, data):
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False


def test_serial_disconnect_is_reported_without_blocking():
    lines = []
    errors = []
    disconnected = threading.Event()

    def on_disconnect(message):
        errors.append(message)
        disconnected.set()

    connection = SerialConnection(
        "COM_TEST",
        115200,
        lines.append,
        on_disconnect,
        serial_factory=lambda **kwargs: _DisconnectingSerial(**kwargs),
    )
    connection.open()
    assert disconnected.wait(1.0)
    connection.close()
    assert lines == ["[00:00:01.000][STATUS][OK] online"]
    assert "cable removed" in errors[0]


def main():
    tests = [value for name, value in globals().items()
             if name.startswith("test_") and callable(value)]
    for test in tests:
        test()
    print("CLI tests passed: %d" % len(tests))


if __name__ == "__main__":
    main()
