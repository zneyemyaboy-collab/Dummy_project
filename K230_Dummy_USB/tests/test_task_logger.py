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
        self.assertEqual(len(grasp_stages(True, False)), 11)
        self.assertEqual(len(grasp_stages(True, True)), 15)
        output = io.StringIO()
        log = TaskLogger(output.write, stream=output, stages=STAGES_PLACE)
        log.stage("RETURN")
        self.assertIn("[12/15]", output.getvalue())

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
        self.assertIn("[07/15]", content)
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
            output = []
            path = pathlib.Path(directory) / "task.log"
            log = TaskLogger(output.append, stream=io.StringIO(), mode="NORMAL",
                             compact=True, stages=STAGES_PLACE, file_path=path)
            log.start("YELLOW")
            log.warning("SAFETY", "YELLOW 尚未完成全工作空间实测，当前为操作者临时放行",
                        details=("执行期间 Ctrl+C 可中止后续动作",))
            log.success("VISION", "YELLOW 已锁定 | XYZ=[1.00, 2.00, -25.00] mm | 轮廓误差=2.63 px")
            log.warning("SAFETY", "放置位位于已标定区域之外",
                        details=("已校验：机械臂与已知板面的净空",
                                 "未校验：外部接收区域；需现场确认"))
            log.stage("APPROACH")
            log.motion("接近悬停位 | MoveJ 指令待发送", essential=True)
            log.success("MOTION", "接近悬停位 已到达")
            log.stage("CLOSE")
            log.gripper("闭合指令待发送", essential=True)
            log.success("GRIPPER", "1300 μs 闭合指令已确认，未验证物体是否夹持",
                        essential=True)
            log.stage("CARRY")
            log.motion("带物搬运到 MoveJ 放置位 | MoveJ 指令待发送", essential=True)
            log.summary("completed", target="YELLOW", robot_state="RESTING",
                        record_path="grasp_516c1bbab3c24ade9efa039fd2f0a518.json",
                        vision_stopped=True,
                        physical_grasp_verified=False)
            log.close()
            shown = "\n".join(output)
            saved = path.read_text(encoding="utf-8")
            self.assertTrue(all("\n" not in line for line in output))
            self.assertNotIn("[05/15]", shown)
            self.assertNotIn("已到达", shown)
            self.assertNotIn("指令待发送", shown)
            self.assertNotIn("MoveJ", shown)
            self.assertIn("[MOTION] → 接近悬停位", shown)
            self.assertIn("[MOTION] → 搬运至放置位", shown)
            self.assertIn("闭合指令已确认 | 夹持未验证", shown)
            self.assertIn("Board XYZ=", shown)
            self.assertIn("外部接收区未校验，需现场确认", shown)
            self.assertIn("Robot=RESTING | Vision=STOPPED", shown)
            self.assertIn("实物=未验证", shown)
            self.assertIn("记录ID=516c1bbab3c24ade", shown)
            self.assertNotIn("grasp_516c1bbab3c24ade9efa039fd2f0a518.json", shown)
            self.assertIn("[05/15]", saved)
            self.assertIn("已到达", saved)
            self.assertIn("1300 μs", saved)
            self.assertIn("带物搬运到 MoveJ 放置位 | MoveJ 指令待发送", saved)
            self.assertIn("grasp_516c1bbab3c24ade9efa039fd2f0a518.json", saved)

    def test_compact_failure_and_cancel_are_single_line_and_keep_state(self):
        for outcome in ("aborted", "cancelled"):
            with self.subTest(outcome=outcome):
                output = []
                log = TaskLogger(output.append, stream=io.StringIO(),
                                 compact=True, stages=STAGES_PLACE)
                log.stage("RETURN")
                log.summary(outcome, target="RED", failed_stage="RETURN",
                            reason="J3 超限\n请检查", robot_state="UNKNOWN",
                            record_path="grasp_demo.json", vision_stopped=True,
                            completed=("搬运 ✓", "放置松爪 ✓"))
                self.assertEqual(len(output), 1)
                self.assertNotIn("\n", output[0])
                self.assertIn("原因=J3 超限 请检查", output[0])
                self.assertIn("Robot=UNKNOWN | Vision=STOPPED", output[0])
                self.assertIn("已完成=搬运/放置松爪", output[0])

    def test_physical_failure_is_not_printed_as_success(self):
        output = []
        log = TaskLogger(output.append, compact=True, stages=STAGES_PLACE)
        log.summary("completed", target="GREEN", robot_state="RESTING",
                    grasp_verdict="likely_success", place_verdict="failed",
                    vision_stopped=True)
        self.assertEqual(len(output), 1)
        self.assertIn("✖", output[0])
        self.assertIn("实物判定失败", output[0])
        self.assertIn("放置=视觉判定失败", output[0])

    def test_cli_mode_flag(self):
        args = build_argument_parser().parse_args(["COM11", "--log-level", "debug"])
        self.assertEqual(args.log_level, "debug")


if __name__ == "__main__":
    unittest.main()
