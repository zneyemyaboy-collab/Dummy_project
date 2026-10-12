"""Hardware-free invariants for the grasp presentation layer."""

import io
import pathlib
import sys
import tempfile
import time
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cli.task_logger import TaskLogger, STAGES_PLACE, grasp_stages
from cli.main import build_argument_parser


class Cp936Sink:
    encoding = "cp936"

    def __init__(self):
        self.lines = []

    def write(self, value):
        value.encode(self.encoding)
        self.lines.append(value)


class TaskLoggerTests(unittest.TestCase):
    def test_stages_derive_from_real_modes(self):
        self.assertEqual(len(grasp_stages(False, False)), 4)
        self.assertEqual(len(grasp_stages(True, False)), 10)
        self.assertEqual(len(grasp_stages(True, True)), 13)
        output = io.StringIO()
        log = TaskLogger(output.write, stream=output, stages=STAGES_PLACE)
        log.stage("RETURN")
        self.assertIn("[12/13]", output.getvalue())

    def test_quiet_keeps_warning_action_and_summary(self):
        output = io.StringIO()
        log = TaskLogger(output.write, stream=output, mode="QUIET",
                         stages=STAGES_PLACE)
        log.stage("DETECT")
        log.vision("中间消息")
        log.warning("SAFETY", "需确认")
        log.stage("CLOSE")
        log.summary("cancelled", failed_stage="CLOSE", robot_state="UNKNOWN")
        content = output.getvalue()
        self.assertNotIn("中间消息", content)
        self.assertIn("需确认", content)
        self.assertIn("[07/13]", content)
        self.assertIn("GRASP CANCELLED", content)

    def test_cp936_fallback_and_failed_sink_never_throw(self):
        sink = Cp936Sink()
        log = TaskLogger(sink.write, stream=sink, stages=STAGES_PLACE)
        log.stage("CLOSE")
        log.success("GRIPPER", "已闭合")
        log.summary("aborted", robot_state="UNKNOWN")
        self.assertIn("[OK]", "".join(sink.lines))
        self.assertIn("===", "".join(sink.lines))
        broken = TaskLogger(lambda _: (_ for _ in ()).throw(OSError("console")))
        broken.error("ACTION", "测试")
        broken.summary("aborted")

    def test_structured_joint_error_and_debug_file_without_ansi(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "task.log"
            output = io.StringIO()
            log = TaskLogger(output.write, stream=output, mode="NORMAL",
                             color=False, file_path=path)
            log.debug("原始详情")
            log.joint_limit_error("关节反馈超限：J3=180.002° > 上限 180.000°；六轴角度=[0.145, -74.902, 180.002, 0.000, -0.000, 0.492]°")
            log.close()
            for _ in range(100):
                if path.exists() and "J6" in path.read_text(encoding="utf-8"):
                    break
                time.sleep(.01)
            self.assertNotIn("原始详情", output.getvalue())
            self.assertIn("原始详情", path.read_text(encoding="utf-8"))
            self.assertNotIn("\x1b", path.read_text(encoding="utf-8"))
            self.assertIn("J3", output.getvalue())

    def test_compact_normal_keeps_key_events_and_full_file_detail(self):
        with tempfile.TemporaryDirectory() as directory:
            output = io.StringIO()
            path = pathlib.Path(directory) / "task.log"
            log = TaskLogger(output.write, stream=output, mode="NORMAL",
                             compact=True, stages=STAGES_PLACE, file_path=path)
            log.start("YELLOW")
            log.stage("APPROACH")
            log.motion("接近悬停位 | MoveJ 指令待发送", essential=True)
            log.success("MOTION", "接近悬停位 已到达")
            log.stage("CLOSE")
            log.gripper("闭合指令待发送", essential=True)
            log.success("GRIPPER", "1300 μs 闭合指令已确认，未验证物体是否夹持",
                        essential=True)
            log.summary("completed", target="YELLOW", robot_state="RESTING",
                        record_path="grasp_demo.json", vision_stopped=True)
            log.close()
            shown = output.getvalue()
            saved = path.read_text(encoding="utf-8")
            self.assertNotIn("[05/13]", shown)
            self.assertNotIn("已到达", shown)
            self.assertNotIn("指令待发送", shown)
            self.assertIn("接近悬停位 | MoveJ", shown)
            self.assertIn("闭合指令已确认", shown)
            self.assertIn("Robot:RESTING", shown)
            self.assertIn("[05/13]", saved)
            self.assertIn("已到达", saved)
            self.assertIn("1300 μs", saved)

    def test_cli_mode_flag(self):
        args = build_argument_parser().parse_args(["COM11", "--log-level", "debug"])
        self.assertEqual(args.log_level, "debug")


if __name__ == "__main__":
    unittest.main()
