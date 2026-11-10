"""工作台面板重排后的行为：独立按钮、授权切换、占位卡片、状态卡内容、样式约束。"""
import importlib.util
import pathlib
import re
import socket
import sys
import time
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

HAS_VISER = importlib.util.find_spec("viser") is not None
if HAS_VISER:
    from tests.test_workbench_link import SimulatedK230Serial
    from workbench import app as workbench_app
    from workbench import scene as workbench_scene
    from workbench import ui_html
    from workbench.link import RobotLink


def fake_task(**changes):
    values = dict(title="抓取", stages=(("a", "目标检测"), ("b", "保存记录")), completed=("a",), current="b",
                  running=True, outcome=None, failed_stage=None, failure_recorded=False, started_at=time.time(),
                  finished_at=None, message="")
    values.update(changes)
    return SimpleNamespace(**values)


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class PanelTests(unittest.TestCase):
    def setUp(self):
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        self.link = RobotLink("SIM", serial_factory=SimulatedK230Serial, simulated=True, autostart=False)
        self.addCleanup(self.link.close)
        self.app = workbench_app.WorkbenchApp(self.link, port=port)
        self.addCleanup(self.app.stop)
        self.app._notify = mock.Mock()

    def armed(self, value):
        snapshot = replace(self.link.snapshot(), motion_armed=value)
        self.link.snapshot = lambda: snapshot

    def test_standalone_button_reaches_the_group_handler_with_its_label(self):
        handler = mock.Mock()
        client = object()
        workbench_app._pressed(handler, "真机跟随")(SimpleNamespace(client=client))
        event = handler.call_args[0][0]
        self.assertIs(event.client, client)
        self.assertEqual(event.target.value, "真机跟随")

    def test_safety_button_follows_the_board_state(self):
        self.assertEqual(self.app.safety_button.label, workbench_app.SAFETY_KEYS[False].label)
        for armed in (True, False, None):
            self.armed(armed)
            self.app._refresh_status()
            self.assertEqual(self.app.safety_button.label, workbench_app.SAFETY_KEYS[bool(armed)].label)

    def test_safety_button_locks_at_once_but_confirms_before_unlocking(self):
        event = SimpleNamespace(client=object())
        self.app._send = mock.Mock()
        self.app._confirm = mock.Mock()
        self.armed(True)
        self.app._on_safety_button(event)
        self.app._send.assert_called_once_with(event.client, "motion lock")
        self.app._confirm.assert_not_called()

        self.app._send.reset_mock()
        self.armed(False)
        self.app._on_safety_button(event)
        self.app._send.assert_not_called()
        self.app._confirm.assert_called_once()

    def test_task_cards_stay_hidden_until_there_is_something_to_show(self):
        self.assertFalse(self.app.task_html.visible)
        self.assertFalse(self.app.task_progress.visible)
        self.assertFalse(self.app.servo_html.visible)
        self.assertFalse(self.app.track_html.visible)

        self.link.task_state = lambda: None
        self.app._refresh_task()
        self.assertFalse(self.app.task_html.visible)

        self.link.task_state = fake_task
        self.app._refresh_task()
        self.assertTrue(self.app.task_html.visible)
        self.assertTrue(self.app.task_progress.visible)
        self.assertIn("目标检测", self.app.task_html.content)

    def test_servo_and_track_cards_follow_their_state(self):
        servo = SimpleNamespace(seq=1, running=False, estimate_center_mm=None)
        track = SimpleNamespace(seq=1, running=False, estimate_mm=None)
        with mock.patch.object(ui_html, "servo_card", return_value="闭环"), \
                mock.patch.object(ui_html, "track_card", return_value="跟踪"):
            self.link.servo_state = lambda: servo
            self.link.track_state = lambda: track
            self.app._refresh_servo()
            self.app._refresh_track()
            self.assertTrue(self.app.servo_html.visible)
            self.assertTrue(self.app.track_html.visible)

            self.link.servo_state = lambda: None
            self.link.track_state = lambda: None
            self.app._refresh_servo()
            self.app._refresh_track()
            self.assertFalse(self.app.servo_html.visible)
            self.assertFalse(self.app.track_html.visible)

    def test_status_card_names_the_link_once(self):
        snapshot = replace(self.link.snapshot(), port="COM11", connected=True)
        self.assertIn("COM11 · 已连接", ui_html.status_card(snapshot))
        simulated = ui_html.status_card(snapshot, simulated=True)
        self.assertIn("模拟 · 已连接", simulated)
        self.assertNotIn("COM11", simulated)
        self.assertIn("未连接", ui_html.status_card(replace(snapshot, connected=False)))

    def test_status_card_keeps_warnings_visible(self):
        self.assertIn("电机未使能", ui_html.status_card(self.link.snapshot(), ["电机未使能"]))

    def test_viewport_frame_follows_the_motion_lock(self):
        # 主屏框的颜色就是授权状态：class 写错，解锁时框还是冰青，看着像安全的
        snapshot = replace(self.link.snapshot(), connected=True, motion_armed=True, channel_busy=False)
        armed = ui_html.viewport_hud(snapshot)
        self.assertIn('class="wb-hud armed"', armed)
        self.assertIn("运动已解锁", armed)
        self.assertIn("待命", armed)
        self.assertIn("LIVE", armed)
        locked = ui_html.viewport_hud(replace(snapshot, motion_armed=False), simulated=True)
        self.assertNotIn("armed", locked)
        self.assertIn("运动已锁定", locked)
        self.assertIn("SIM", locked)
        self.assertIn("授权未知", ui_html.viewport_hud(replace(snapshot, motion_armed=None)))
        lost = ui_html.viewport_hud(replace(snapshot, connected=False))
        self.assertIn('class="wb-hud fault"', lost)
        self.assertNotIn("运动已解锁", lost)
        self.assertIn("预热板端代码", ui_html.viewport_hud(replace(snapshot, channel_busy=True, busy_label="预热板端代码")))

    def test_status_refresh_updates_the_viewport_strip(self):
        snapshot = replace(self.link.snapshot(), connected=True, motion_armed=True)
        self.link.snapshot = lambda: snapshot
        self.app._refresh_status()
        self.assertIn("运动已解锁", self.app.hud_html.content)

    def test_environment_has_room_beyond_both_arms(self):
        # 用户 11-06 要求环境扩大、能放更多东西：原来 0.8 × 0.6 m，主动臂（Y +0.4 m）都在网格外面
        table = self.app.scene.table
        self.assertGreaterEqual(min(table.width, table.height), 4.0)
        self.assertEqual(tuple(table.position[:2]), (0.0, 0.0))
        self.assertGreater(table.height / 2.0, workbench_scene.LEADER_OFFSET_M[1] + 1.0)

    def test_flange_pose_moved_out_of_the_end_card(self):
        summary = {"flange_mm": (1, 2, 3), "abc_deg": (4, 5, 6), "gripper_mm": (7, 8, 9),
                   "gripper_board_mm": (10, 11, 12)}
        end = ui_html.tcp_card(summary)
        self.assertIn("夹爪中心", end)
        self.assertIn("纸面坐标", end)
        self.assertNotIn("法兰", end)
        self.assertIn("法兰位姿", ui_html.flange_card(summary))
        self.assertNotIn("纸面坐标", ui_html.tcp_card(dict(summary, gripper_board_mm=None)))


@unittest.skipUnless(HAS_VISER, "需要 viser（工作台虚拟环境）")
class StyleTests(unittest.TestCase):
    def test_keeps_the_required_fonts(self):
        self.assertTrue(ui_html.FONT_STACK.startswith('"Times New Roman"'))
        self.assertIn("Microsoft YaHei", ui_html.FONT_STACK)

    def test_font_sizes_never_shrink(self):
        # 用户 10-15 的硬性要求：字号只能大不能小。下限取 1.2.7 的值，换主题时最容易顺手改小
        floors = {".cb6siu7 .mantine-Text-root": 17, ".mantine-Button-label {": 15,
                  '.mantine-Button-root:not([style*="--button-bg"]) .mantine-Button-label': 16.5,
                  'button[style*="red-filled"] .mantine-Button-label': 18, '[role="tab"] span': 15,
                  ".wb {": 15, ".wb td.v": 17, ".wb .kv .v": 16, ".wb .light .v": 15.5}
        for selector, floor in floors.items():
            rule = next(line for line in ui_html.STYLE.splitlines() if line.startswith(selector))
            size = float(re.search(r"font-size: *([\d.]+)px", rule).group(1))
            self.assertGreaterEqual(size, floor, selector)
        sizes = [float(v) for v in re.findall(r"font-size: *([\d.]+)px", ui_html.STYLE)]
        self.assertGreaterEqual(min(sizes), 12)

    def test_sticky_stop_does_not_touch_the_scroll_viewport(self):
        # 急停的所有祖先都命中 :has()，不限定范围会把左栏的滚动视口也改成 overflow: visible，小窗口滚不动
        rule = next(line for line in ui_html.STYLE.splitlines() if "overflow: visible" in line and "red-filled" in line)
        self.assertTrue(rule.startswith(".mantine-ScrollArea-content "), rule)
        # 这串祖先里有网格项，overflow 放开后不归零 min-width，宽内容会把左栏撑到 659 px（1.2.7 现场 bug）
        self.assertIn("min-width: 0 !important", rule)

    def test_cards_never_force_a_width(self):
        self.assertNotIn("white-space: pre;", ui_html.STYLE)
        self.assertNotIn("grid-template-columns: 1fr", ui_html.STYLE)

    def test_notifications_do_not_slide_over_the_left_panel(self):
        # 默认从左滑入，动画途中盖住急停和页签，点击会落到通知上
        self.assertIn(".mantine-Notification-root { transform: none !important;", ui_html.STYLE)

    def test_theme_stays_restrained(self):
        # 用户否过：渐变键帽、发光、黄黑警示条“像幼儿园”。结构靠细线，刻度线是唯一允许的重复渐变
        for banned in ("radial-gradient", "repeating-linear-gradient(-45deg", "linear-gradient(180deg"):
            self.assertNotIn(banned, ui_html.STYLE)

    def test_viewport_frame_never_blocks_the_3d_view(self):
        # 主屏框盖在画布上，挡了鼠标就转不了视角
        self.assertIn('.cb6siu4::before, .cb6siu4::after { content: ""; position: absolute; pointer-events: none;', ui_html.STYLE)
        rule = next(line for line in ui_html.STYLE.splitlines() if line.startswith(".wb-hud {"))
        self.assertIn("pointer-events: none", rule)

    def test_button_icons_stay_in_the_flow(self):
        # viser 的图标是绝对定位，外层宽度放开后塌成 0，图标会压到文字上
        self.assertIn(".mantine-Button-section svg { position: static !important;", ui_html.STYLE)


if __name__ == "__main__":
    unittest.main()
