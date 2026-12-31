"""Dummy V2 + K230 上位机工作台（viser 网页界面）。

布局：左侧控制面板（急停、运动授权，页签 运动 / 主动臂 / 抓取 / 视觉伺服 / 设备），
右侧状态面板（状态 / 曲线 / 日志），中间是数字孪生 3D 场景。实际臂只由实体遥测驱动；半透明蓝色“幽灵臂”
显示尚未发送的目标，确认后才通过 ``RobotLink`` 发送。
"""

from __future__ import annotations

import argparse
import threading
import time
import webbrowser
from collections import deque
from types import SimpleNamespace
from typing import NamedTuple, Optional

import numpy as np
import viser

from canmv.dummy_interface import JOINT_LIMITS_DEG
from workbench import leader as leader_arm
from workbench import robot_model, ui_html
from workbench.ghost import GhostController
from workbench.motion_display import MotionInterpolator
from workbench.link import FRESH_S, RobotLink, command_risk
from workbench.ports import (choose_port, detect_k230, list_ports, load_settings,
                             save_settings)
from workbench.poses import PoseLibrary, place_position_xy
from workbench.scene import GAP_MAX_MM, TwinScene, gripper_gap_mm


COLORS = (("蓝色 BLUE", "BLUE"), ("绿色 GREEN", "GREEN"), ("红色 RED", "RED"),
          ("黄色 YELLOW", "YELLOW"), ("肤色 SKIN", "SKIN"))
# 与 canmv/dummy_fibre.RGB_MODE_NAMES 一致。原有开关命令仍兼容旧固件。
RGB_CHOICES = (("彩色流动", 0), ("白色渐变", 1), ("白色闪动", 2), ("红色", 3), ("绿色", 4),
               ("蓝色", 5), ("关闭", 6), ("白色常亮", 7))
MODES = (("只读预览（不动臂）", "preview"), ("执行抓取", "execute"),
         ("临时放行 + 放置", "override"))
PLACE_MODES = ("override",)
# 视觉伺服页（10-24）：两种模式共用板端跟踪闭环（tools/servo/servo_modes.py）
SERVO_MODES = (("模式 A · 视觉伺服抓取", "grasp"), ("模式 B · 保持距离追踪", "hold"))
SERVO_COLORS = COLORS[:4]          # 肤色不做伺服目标
SWITCH_WAIT_S = 60.0               # 切换模式：等上一任务安全结束（板端减速停下 / 回观察位）的最长时间
BIG_MOVE_CONFIRM_DEG = 30.0
CONNECT_QUIET_S = 4.0
SAG_MARGIN_DEG = 1.0   # 未使能下垂约 J2=-78.3°、J3=182.7°，均越过限位
STALL_CHECK_S = 3.0
STALE_LABEL_S = 4.0
TARGET_EPSILON_DEG = 0.3
# 3D 刷新：实际臂/幽灵臂在动时 60 fps（插值只在渲染端做，不增加串口读取）；
# 静止时 30 Hz 只检查状态，不向浏览器发消息。
ACTIVE_FRAME_S = 1.0 / 60.0
IDLE_FRAME_S = 1.0 / 30.0
HISTORY_SECONDS = 60.0
JOINT_COLORS = ("#e8590c", "#2f9e44", "#1c7ed6", "#ae3ec9", "#f59f00", "#0ca678")
RISK_TITLES = {"motion": "运动", "maintenance": "维护"}
# 视角预设：(相机位置, 注视点)，单位米，Base 坐标系。
CAMERA_VIEWS = {
    "等轴": ((0.46, -0.40, 0.34), (0.10, 0.0, 0.12)),
    "正视": ((0.62, 0.0, 0.16), (0.10, 0.0, 0.14)),
    "侧视": ((0.10, -0.62, 0.16), (0.10, 0.0, 0.14)),
    "俯视": ((0.16, 0.0, 0.80), (0.16, 0.0, 0.0)),
    "工作区": ((0.52, -0.22, 0.36), (0.30, 0.03, -0.02)),
}
LEFT_PANEL_WIDTH, RIGHT_PANEL_WIDTH = 372, 344
# 按键的角色：viser 的按钮没有自定义类名，ui_theme 靠 color 对应的内联样式变量区分
KEY_COLORS = {"plain": "gray", "move": "orange", "power": "green", "info": "blue", "stop": "pink"}
# 方块色卡的实物颜色
SWATCH_RGB = {"BLUE": (58, 124, 232), "GREEN": (52, 176, 96), "RED": (226, 62, 52), "YELLOW": (244, 200, 52),
              "SKIN": (238, 194, 156)}
# 风险登记为“运动”但不会让机械臂或夹爪位移的命令，命令行无需二次确认。
_NO_ACTUATION_PREFIXES = ("motion unlock", "robot speed", "robot accel", "robot acceleration",
                          "hand status", "grasp preview", "grasp status")


def moves_arm_free(source):
    return " ".join(source.lower().split()).startswith(_NO_ACTUATION_PREFIXES)


def _fmt(values, digits=1):
    return " / ".join(("%%.%df" % digits) % value for value in values)


class Key(NamedTuple):
    """一个按键。role 见 KEY_COLORS；value 是传给处理函数的动作名，默认同 label。"""
    label: str
    icon: Optional[str] = None
    role: str = "plain"
    hint: Optional[str] = None
    value: Optional[str] = None


SAFETY_KEYS = {False: Key("解锁运动 300 s", viser.Icon.LOCK), True: Key("锁定运动", viser.Icon.LOCK_OPEN, "move")}


class ColorKeys:
    """一条方块色卡，点谁选谁。``value`` 和下拉框一样是 COLORS 里的标签。"""

    def __init__(self, gui, title, choices):
        self.value = choices[0][0]
        self._keys = {}
        gui.add_html(ui_html.caption(title))
        gui.add_html(ui_html.swatch_marker(len(choices)))
        for label, code in choices:
            key = gui.add_button(label[0], color=SWATCH_RGB[code])
            key.on_click(lambda _, label=label: self.select(label))
            self._keys[label] = key
        self.select(self.value)

    def select(self, label):
        self.value = label
        for choice, key in self._keys.items():
            key.icon = viser.Icon.CHECK if choice == label else None


def _pressed(handler, label):
    """独立按钮的点击转成按钮组事件：处理函数都按 event.target.value 分支。"""
    return lambda event: handler(SimpleNamespace(client=event.client, target=SimpleNamespace(value=label)))


class WorkbenchApp:
    def __init__(self, link: RobotLink, *, host="127.0.0.1", port=8090, appearance=None):
        self.link = link
        self._ports = []
        self.server = viser.ViserServer(host=host, port=port, label="Dummy 工作台",
                                        verbose=False)
        self.poses = PoseLibrary()
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self.target = None              # 目标关节角（度）
        self.display = None             # 插值后的显示角
        self.motion = MotionInterpolator()
        self._held_key = None
        self.raw = None
        self._suppress_slider = False
        self._last_log_seq = 0
        self._log_lines = deque(maxlen=160)
        self._last_result_seq = 0
        self._history = deque()
        self._task_seen = None
        self._servo_key = None
        self._track_key = None
        self._sent_display = None
        self.ghost = GhostController()
        self._plan_seq_drawn = None
        self._ghost_key = None
        self._ghost_extras = None
        self._feedback_text = None
        self._gripper_pulse = "unset"
        self._plotted_until = None
        self._move_check = None
        self._stall_warning = None
        # 主动臂（Star Arm 102-LD）：平常只驱动蓝色目标臂；点“真机跟随”后才经 _tele 发给真机
        self.leader = None
        self._tele = None                # 真机跟随中的 tele_stream.TeleChannel
        self._tele_gripper = False
        self.leader_following = False
        self.leader_mapper = leader_arm.JointMapper(leader_arm.LeaderConfig.load())
        self._leader_ports = {}
        self._leader_seen = None
        self._leader_result = None
        self._leader_status_at = 0.0
        self._leader_log = []            # 跟随中每帧的读数与映射结果，停止跟随时存盘（调手感用）
        self._leader_applied = None      # 界面线程已应用的那一帧映射结果
        self._follow_stop = None
        self._follow_thread = None

        self._configure_theme()
        self.scene = TwinScene(self.server, appearance=appearance)
        self.leader_mapper.board_mm = self.scene.cal["T_base_board"]   # 主动臂映射的桌面 = 标定纸平面
        self.scene.set_observation_poses(
            [(name, joints) for name, joints in self.poses.all_poses()
             if name.startswith("观察位")])
        self._build_left_panel()
        self._build_right_panel()
        position, look_at = CAMERA_VIEWS["等轴"]
        self.server.initial_camera.position = position
        self.server.initial_camera.look_at = look_at
        self.server.initial_camera.up = (0.0, 0.0, 1.0)
        link.add_angle_listener(self._on_angles)
        # 新浏览器连上后的几秒里暂停面板刷新：持续的界面更新会让浏览器首次
        # 构建 3D 场景慢 2～3 倍（实测 15～20 s → 4～8 s）。
        self._quiet_until = 0.0
        self.server.on_client_connect(self._on_client_connect)

    def _on_client_connect(self, _client):
        self._quiet_until = time.monotonic() + CONNECT_QUIET_S

    # ================================================================== 界面
    def _configure_theme(self):
        self.server.gui.configure_theme(
            dark_mode=True, brand_color=(74, 163, 255), show_share_button=False,
            control_width="large", show_logo=False)
        self.server.gui.set_panel_label("Dummy V2 · K230 工作台")

    def _keys(self, handler, *keys):
        """一条工具条，点击按按钮组事件交给 handler。"""
        gui = self.server.gui
        gui.add_html(ui_html.row_marker(len(keys)))
        handles = []
        for key in keys:
            handle = gui.add_button(key.label, icon=key.icon, color=KEY_COLORS[key.role], hint=key.hint)
            handle.on_click(_pressed(handler, key.value or key.label))
            handles.append(handle)
        return handles

    def _build_left_panel(self):
        gui = self.server.gui
        gui.main_panel.dock_left()
        gui.main_panel.set_width(LEFT_PANEL_WIDTH)
        # 全局样式：放大字号、统一字体，并定义按键和卡片的样式。
        gui.add_html(ui_html.STYLE)
        self.hud_html = gui.add_html(ui_html.viewport_hud(self.link.snapshot(), self.link.simulated))
        # 放在页签外面：切到哪一页都看得到急停
        stop = gui.add_button("失能 / 急停  E-STOP", icon=viser.Icon.ALERT_OCTAGON, color="red",
                              hint="命令通道空闲时立即发送整机失能；通道忙时请用实体急停")
        stop.on_click(self._on_stop)
        self.safety_button = gui.add_button(SAFETY_KEYS[False].label, icon=SAFETY_KEYS[False].icon,
                                            color=KEY_COLORS[SAFETY_KEYS[False].role],
                                            hint="解锁后 300 秒内允许 MoveJ、抓取等运动命令")
        self.safety_button.on_click(self._on_safety_button)
        tabs = gui.add_tab_group()
        with tabs.add_tab("运动", viser.Icon.ARROWS_MOVE):
            self._build_motion_tab()
        with tabs.add_tab("主动臂", viser.Icon.DEVICE_GAMEPAD_2):
            self._build_leader_tab()
        with tabs.add_tab("抓取", viser.Icon.HAND_GRAB):
            self._build_grasp_tab()
        with tabs.add_tab("视觉伺服", viser.Icon.FOCUS_2):
            self._build_servo_tab()
        with tabs.add_tab("设备", viser.Icon.CPU):
            self._build_device_tab()

    def _build_motion_tab(self):
        gui = self.server.gui
        self.sliders = []
        for index, (lower, upper) in enumerate(JOINT_LIMITS_DEG):
            slider = gui.add_slider("J%d" % (index + 1), min=lower, max=upper,
                                    step=0.1, initial_value=min(max(0.0, lower), upper),
                                    disabled=True, hint="%g° ～ %g°" % (lower, upper))
            slider.on_update(self._on_slider)
            self.sliders.append(slider)
        self.delta_md = gui.add_markdown("等待实体关节反馈…")
        self.speed = gui.add_slider("速度 °/s", min=1.0, max=30.0, step=1.0,
                                    initial_value=10.0,
                                    hint="每次 MoveJ 前先设置该关节速度")
        self.execute_button = gui.add_button("执行 MoveJ", icon=viser.Icon.PLAYER_PLAY, disabled=True,
                                             hint="滑块只改变蓝色目标臂，点这里才发送")
        self.execute_button.on_click(self._on_execute)
        sync = gui.add_button("目标 = 当前姿态", icon=viser.Icon.REFRESH, color=KEY_COLORS["plain"])
        sync.on_click(self._on_sync_target)

        with gui.add_folder("点动", expand_by_default=False):
            self.jog_joint = gui.add_dropdown("关节", tuple("J%d" % i for i in range(1, 7)))
            self.jog_step = gui.add_dropdown("步长", ("0.5°", "1°", "2°", "5°", "10°"),
                                             initial_value="2°")
            self._keys(self._on_jog, Key("减小", viser.Icon.MINUS, "move", value="− 减小"),
                       Key("增大", viser.Icon.PLUS, "move", value="+ 增大"))
            self.jog_immediate = gui.add_checkbox(
                "点动后立即执行", False,
                hint="勾选后每次点动直接发送 MoveJ（仍经过反馈新鲜度与授权检查）")

        with gui.add_folder("预设姿态", expand_by_default=False):
            self.pose_dropdown = gui.add_dropdown("姿态", self._pose_names())
            load = gui.add_button("载入为目标", icon=viser.Icon.DOWNLOAD, color=KEY_COLORS["plain"])
            load.on_click(self._on_load_pose)
            self.pose_name = gui.add_text("新名称", "")
            save = gui.add_button("把当前目标存为预设", icon=viser.Icon.DEVICE_FLOPPY, color=KEY_COLORS["plain"])
            save.on_click(self._on_save_pose)
            hint = "固件动作：以固件内部速度执行，期间命令通道被占用，看不到中途反馈"
            self._keys(self._on_firmware_motion, Key("Resting", viser.Icon.ARROW_BACK_UP, "move", hint),
                       Key("Homing", viser.Icon.HOME, "move", hint))

    def _build_leader_tab(self):
        gui = self.server.gui
        self.leader_port = gui.add_dropdown("串口", self._leader_port_choices())
        self._keys(self._on_leader_port, Key("刷新列表", viser.Icon.REFRESH),
                   Key("连接", viser.Icon.PLUG_CONNECTED, "power"),
                   Key("断开", viser.Icon.PLUG_CONNECTED_X, "stop"))
        self.leader_md = gui.add_markdown("未连接")
        hint = "只改变蓝色目标臂，不发送任何运动"
        self._keys(self._on_leader_follow, Key("开始跟随", viser.Icon.EYE, "info", hint),
                   Key("停止跟随", viser.Icon.EYE_OFF, hint=hint))
        tele = gui.add_button("真机跟随", icon=viser.Icon.PLAYER_PLAY, hint="真机跟着主动臂动，开始前先确认")
        tele.on_click(_pressed(self._on_tele, "真机跟随"))
        stop = gui.add_button("停止真机", icon=viser.Icon.PLAYER_STOP, color=KEY_COLORS["stop"],
                              hint="减速停下并回主观察位")
        stop.on_click(_pressed(self._on_tele, "停止真机"))
        with gui.add_folder("参数", expand_by_default=False):
            self.tele_speed = gui.add_slider("最大速度 °/s", min=5.0, max=45.0, step=1.0, initial_value=30.0,
                                             hint="真机关节速度上限；11-05 回放 30 °/s、120 °/s² 被拒 0 次，"
                                                  "45 °/s 会每 2 分钟被拒几次")
            self.tele_acc = gui.add_slider("加速度 °/s²", min=20.0, max=200.0, step=5.0, initial_value=120.0,
                                           hint="真机关节加速度上限；与 30 °/s 搭配，回放被拒 0 次")
            # 最低值、默认值同 tele_stream.MIN_FLOOR_MM、TeleSettings.min_height_mm（那边用到时才导入）
            self.tele_height = gui.add_slider(
                "离桌下限 mm", min=5.0, max=200.0, step=1.0, initial_value=30.0,
                hint="夹爪中心离桌面的下限。板端按刹车落点检查，靠近时自动减速贴着它停。"
                     "夹爪中心离指尖 15 mm，所以 5 mm 时竖直的指尖已在桌面下 10 mm，"
                     "实际最低由碰撞包络（手指离桌 10 mm）挡住，竖直时约 25 mm")
            self.tele_gripper = gui.add_checkbox("夹爪跟手柄", True, hint="开启后手柄开合驱动真机夹爪，只在同步完成后跟")
            self.leader_skeleton = gui.add_checkbox(
                "显示主动臂", True,
                hint="在 Dummy 左侧画出主动臂读数对应的模型和骨架；与手里的主动臂对照，核对每个关节的方向。"
                     "模型用官方网格（workbench/assets/star_arm_102ld），没有时只画骨架")

    def _build_grasp_tab(self):
        gui = self.server.gui
        self.grasp_color = ColorKeys(gui, "目标颜色", COLORS)
        self.grasp_mode = gui.add_dropdown("模式", tuple(label for label, _ in MODES))
        self.place_text = gui.add_text("放置 J1..J6", "", visible=False,
                                       hint="临时放行模式的放置位 MoveJ 关节角")
        use_target = gui.add_button("放置位 = 当前目标", color=KEY_COLORS["plain"], visible=False)
        use_target.on_click(self._on_place_from_target)
        self.place_where = gui.add_text("放置位置", "", visible=False,
                                        hint="格号（0～29，如 12）或纸面 x y（mm，可在纸外，如 200 40）")
        from_where = gui.add_button("按位置算放置角", color=KEY_COLORS["plain"], visible=False)
        from_where.on_click(self._on_place_from_position)
        self._place_widgets = (self.place_text, use_target, self.place_where, from_where)
        self.grasp_mode.on_update(self._on_grasp_mode)
        start = gui.add_button("开始抓取", icon=viser.Icon.PLAYER_PLAY, hint="执行模式会让机械臂运动，先清空工作区")
        start.on_click(_pressed(self._on_grasp_buttons, "开始"))
        self._keys(self._on_grasp_buttons, Key("取消任务", viser.Icon.X, "stop"),
                   Key("检查条件", viser.Icon.CHECKLIST, "info"))
        # 跑过任务才显示：平常这一页只有上面几个控件
        self.task_progress = gui.add_progress_bar(0.0, animated=False, color="orange", visible=False)
        self.task_html = gui.add_html(ui_html.task_card(None), visible=False)
        self.servo_html = gui.add_html(ui_html.servo_card(None), visible=False)
        self.grasp_check_md = gui.add_markdown("")

    def _build_servo_tab(self):
        from tools.servo.servo_modes import RANGES, TrackSettings

        gui = self.server.gui
        self.vs_color = ColorKeys(gui, "目标颜色", SERVO_COLORS)
        self.vs_mode = gui.add_dropdown("模式", tuple(label for label, _ in SERVO_MODES))
        self.vs_place = gui.add_text("放置位置", "原位", hint="模式 A：原位（放回抓起的位置）、格号（0～29）或纸面 x y（mm）")
        defaults = TrackSettings.for_mode(dict(SERVO_MODES)[self.vs_mode.value])
        self._vs_fields = []                 # (滑块, TrackSettings 字段)：恢复默认值用

        def slider(label, key, step):
            low, high, _ = RANGES[key]
            handle = gui.add_slider(label, min=low, max=high, step=step, initial_value=getattr(defaults, key))
            self._vs_fields.append((handle, key))
            return handle

        start = gui.add_button("开始伺服", icon=viser.Icon.PLAYER_PLAY, hint="会让机械臂运动：先清空工作区、张开夹爪")
        start.on_click(_pressed(self._on_servo_buttons, "开始"))
        hint = "停止：减速停下；模式 B 随后回主观察位，模式 A 停在原地"
        self._keys(self._on_servo_buttons, Key("暂停", viser.Icon.PLAYER_PAUSE, hint=hint),
                   Key("继续", viser.Icon.PLAYER_TRACK_NEXT, "move", hint),
                   Key("停止", viser.Icon.PLAYER_STOP, "stop", hint))
        with gui.add_folder("参数", expand_by_default=False):
            self.vs_distance = slider("保持距离 mm", "distance_mm", 5.0)
            self.vs_stable = slider("稳定判定 s", "stable_s", 0.1)
            self.vs_deadband = slider("误差死区 px", "deadband_px", 0.1)
            self.vs_sensitivity = slider("跟踪灵敏度", "sensitivity", 0.05)
            self.vs_speed = slider("最大速度 °/s", "max_speed_deg_s", 1.0)
            self.vs_lost = slider("丢失超时 s", "lost_timeout_s", 0.5)
            self.vs_duration = slider("时长 s", "duration_s", 5.0)
            reset = gui.add_button("恢复默认参数", icon=viser.Icon.RESTORE, color=KEY_COLORS["plain"],
                                   hint="调参后不合适时一键回到当前模式的安全默认值")
            reset.on_click(self._on_servo_reset)
        self._vs_mode_key = dict(SERVO_MODES)[self.vs_mode.value]
        self.vs_mode.on_update(self._on_servo_mode)
        self._on_servo_mode(None)
        self.track_html = gui.add_html(ui_html.track_card(None), visible=False)

    def _build_device_tab(self):
        gui = self.server.gui
        with gui.add_folder("串口"):
            if self.link.simulated:
                gui.add_markdown("模拟模式：不打开任何串口。")
            else:
                self.port_dropdown = gui.add_dropdown("K230 串口", self._port_choices(),
                                                      initial_value=self._port_label(
                                                          self.link.cli.port))
                self._keys(self._on_port, Key("刷新列表", viser.Icon.REFRESH),
                           Key("连接所选", viser.Icon.PLUG_CONNECTED, "power"),
                           Key("自动识别", viser.Icon.SCAN, "info"))
        with gui.add_folder("主控"):
            self._keys(self._on_dummy_power, Key("使能", viser.Icon.POWER, "power"),
                       Key("重连 Dummy", viser.Icon.REFRESH))
            self._keys(self._on_dummy_query, Key("状态", viser.Icon.INFO_CIRCLE, "info"),
                       Key("设备信息", viser.Icon.CPU, "info"), Key("授权", viser.Icon.KEY, "info"))
        with gui.add_folder("夹爪"):
            self._keys(self._on_hand, Key("张开", viser.Icon.ARROWS_MAXIMIZE, "move"),
                       Key("闭合", viser.Icon.ARROWS_MINIMIZE, "move"),
                       Key("抓 25 mm", viser.Icon.HAND_GRAB, "move"), Key("状态", viser.Icon.INFO_CIRCLE, "info"))
            self.pulse = gui.add_slider("脉宽 µs", min=700, max=2000, step=10,
                                        initial_value=1500)
            set_pulse = gui.add_button("设置脉宽", icon=viser.Icon.ADJUSTMENTS_HORIZONTAL, color=KEY_COLORS["move"])
            set_pulse.on_click(lambda event: self._send(event.client,
                                                        "hand pulse %d" % self.pulse.value))
        with gui.add_folder("K230 视觉", expand_by_default=False):
            self._keys(self._on_vision, Key("启动", viser.Icon.PLAYER_PLAY, "power"),
                       Key("停止", viser.Icon.PLAYER_STOP, "stop"), Key("状态", viser.Icon.INFO_CIRCLE, "info"))
        with gui.add_folder("RGB 灯环", expand_by_default=False):
            self.rgb_choice = gui.add_dropdown("颜色 / 效果", tuple(label for label, _ in RGB_CHOICES),
                                               initial_value=RGB_CHOICES[0][0])
            hint = "应用颜色会打开灯环，选择关闭则熄灯。任务独占串口期间不能设置"
            self._keys(self._on_rgb, Key("应用颜色", viser.Icon.WAND, "info", hint),
                       Key("打开", viser.Icon.BULB, "power", hint), Key("关闭", viser.Icon.BULB_OFF, hint=hint))
            self.rgb_level = gui.add_slider("目标亮度 %", min=0, max=100, step=1, initial_value=30,
                                            hint="仅点击应用亮度时发送。设为 0 会变暗至全黑，调亮不会自动打开。")
            self._keys(self._on_rgb, Key("应用亮度", viser.Icon.BULB, "info"),
                       Key("读取灯环", viser.Icon.INFO_CIRCLE, "info"))
        with gui.add_folder("命令通道", expand_by_default=False):
            hint = "请求超时会锁定后续命令；复位前先确认机械臂已经静止"
            self._keys(self._on_channel, Key("重开串口", viser.Icon.REFRESH, hint=hint),
                       Key("复位通道 Ctrl+C", viser.Icon.RESTORE, "stop", hint))
        with gui.add_folder("命令行", expand_by_default=False):
            self.command_text = gui.add_text("命令", "", hint="与 dummy_cli 同一套命令和安全检查，如 angles、hand status、"
                                                            "help movej；原始 py 命令禁用")
            send = gui.add_button("发送", icon=viser.Icon.SEND, color=KEY_COLORS["plain"])
            send.on_click(self._on_command)
            self.command_md = gui.add_markdown("")

    def _build_right_panel(self):
        gui = self.server.gui
        panel = gui.add_panel()
        with panel.add_tab("状态", viser.Icon.HEARTBEAT):
            self.status_html = gui.add_html('<div class="wb muted">正在连接…</div>')
            self.joint_html = gui.add_html("")
            self.tcp_html = gui.add_html("")
            with gui.add_folder("视图", expand_by_default=False):
                self._keys(self._on_view, *(Key(name) for name in CAMERA_VIEWS))
                options = robot_model.appearance_options()
                self._appearance_keys = {title: key for key, title in options.items()}
                if options:
                    self.appearance = gui.add_dropdown(
                        "外观模型", tuple(options.values()),
                        initial_value=options.get(self.scene.appearance,
                                                  next(iter(options.values()))),
                        hint="完整 CAD 由仓库装配体 STEP 生成；各外观运动学完全相同")
                    self.appearance.on_update(self._on_appearance)
                for label, layer, default in (("标定纸", "board", True),
                                              ("相机视锥", "camera", True),
                                              ("夹爪中心与 TCP", "gripper", True),
                                              ("观察位 V1–V4", "observation", False),
                                              ("夹爪轨迹", "trail", True)):
                    box = gui.add_checkbox(label, default)
                    box.on_update(lambda _, layer=layer, box=box:
                                  self.scene.set_layer(layer, box.value))
                gui.add_html(ui_html.legend_card())
                self.flange_html = gui.add_html("")
        with panel.add_tab("曲线", viser.Icon.CHART_LINE):
            empty = np.zeros(2)
            self.plot = gui.add_uplot(
                data=(np.array([-1.0, 0.0]),) + (empty,) * 6,
                series=({"label": "t (s)"},) + tuple(
                    {"label": "J%d" % (i + 1), "stroke": JOINT_COLORS[i], "width": 1.5}
                    for i in range(6)),
                scales={"x": {"time": False}},
                title="关节实际角（近 60 s，度）", aspect=0.9)
        with panel.add_tab("日志", viser.Icon.LIST):
            self.log_html = gui.add_html("")
        panel.dock_right()
        panel.set_width(RIGHT_PANEL_WIDTH)

    # ================================================================== 工具
    def _notify(self, client, title, body, ok=True):
        target = [client] if client is not None else list(self.server.get_clients().values())
        for item in target:
            item.add_notification(title, body, auto_close_seconds=5.0 if ok else 8.0,
                                  color="green" if ok else "red")

    def _send(self, client, source, title=None):
        # 成功发送后不弹窗：K230 的 RETURNED/ERROR 会由 _refresh_results 统一通知。
        ok, message = self.link.submit(source)
        if not ok:
            self._notify(client, title or source, message, ok)
        return ok

    def _confirm(self, client, title, body, confirm_label, action, color="orange"):
        with client.gui.add_modal(title) as modal:
            client.gui.add_markdown(body)
            buttons = client.gui.add_button_group("", ("取消", confirm_label))

            @buttons.on_click
            def _(event):
                modal.close()
                if event.target.value == confirm_label:
                    action()
        return modal

    def _pose_names(self):
        return tuple(name for name, _ in self.poses.all_poses())

    def _set_target(self, values, *, update_sliders=True):
        with self._lock:
            self.target = None if values is None else [float(v) for v in values]
            if update_sliders and self.target is not None:
                self._suppress_slider = True
                try:
                    for slider, value in zip(self.sliders, self.target):
                        slider.value = round(value, 1)
                finally:
                    self._suppress_slider = False
        self._refresh_target_view()

    def _refresh_target_view(self):
        with self._lock:
            target, actual = self.target, self.raw
        differs = (target is not None and actual is not None and
                   max(abs(a - b) for a, b in zip(target, actual)) > TARGET_EPSILON_DEG)
        # 幽灵臂的绘制由 _render_ghost 每帧统一处理
        self.ghost.set_manual(target, self._follow_label() if self.leader_following else None)
        if target is None or actual is None:
            self._set_content(self.delta_md, "等待实体关节反馈…")
            return
        deltas = [t - a for t, a in zip(target, actual)]
        if not differs:
            self._set_content(self.delta_md, "目标与实际一致")
        else:
            worst = max(range(6), key=lambda i: abs(deltas[i]))
            self._set_content(self.delta_md, "目标偏差：" + "  ".join(
                ("**J%d %+.1f°**" if i == worst else "J%d %+.1f°") % (i + 1, d)
                for i, d in enumerate(deltas) if abs(d) > TARGET_EPSILON_DEG))

    # ================================================================== 回调：运动
    def _on_slider(self, _event):
        if self._suppress_slider:
            return
        self._set_target([slider.value for slider in self.sliders], update_sliders=False)

    def _on_sync_target(self, event):
        if self.raw is None:
            self._notify(event.client, "无法同步", "还没有实体关节反馈", ok=False)
            return
        self._set_target(self.raw)

    def _on_jog(self, event):
        if self.target is None:
            self._notify(event.client, "无法点动", "还没有实体关节反馈", ok=False)
            return
        index = int(self.jog_joint.value[1:]) - 1
        step = float(self.jog_step.value.rstrip("°"))
        sign = -1.0 if event.target.value.startswith("−") else 1.0
        values = list(self.target)
        lower, upper = JOINT_LIMITS_DEG[index]
        values[index] = min(upper, max(lower, values[index] + sign * step))
        self._set_target(values)
        if self.jog_immediate.value:
            self._execute(event.client, values, confirm_big=False)

    # ================================================================== 回调：主动臂
    def _leader_port_choices(self):
        choices = {}
        if self.link.simulated:
            choices[leader_arm.SIM_PORT] = leader_arm.SIM_PORT
        for device, description, _vid, _pid in list_ports():
            if device == self.link.cli.port:
                continue          # K230 正在用的串口不能当主动臂打开
            choices["%s · %s" % (device, description.replace("(%s)" % device, "").strip())] = device
        self._leader_ports = choices
        return tuple(choices) or ("（没有可用串口）",)

    def _on_leader_port(self, event):
        action = event.target.value
        if action == "刷新列表":
            self.leader_port.options = self._leader_port_choices()
            return
        if action == "断开":
            self._stop_leader()
            return
        device = self._leader_ports.get(self.leader_port.value)
        if device is None:
            self._notify(event.client, "无法连接", "没有选中主动臂串口（K230 正在用的串口不在列表里）", ok=False)
            return
        self._stop_leader()
        if device == leader_arm.SIM_PORT:
            reader = leader_arm.SimulatedLeader()
        else:
            reader = leader_arm.LeaderReader(device, on_error=lambda message: self.link.logs.add(
                "[LEADER] ⚠ 主动臂读数中断：%s" % message, "warning"))
        try:
            reader.start()
        except Exception as error:
            reader.stop()
            self._notify(event.client, "连接失败", "%s：%s: %s" % (device, type(error).__name__, error), ok=False)
            return
        self.leader = reader
        self._leader_seen = None
        self.link.logs.add("[LEADER] 已连接主动臂 %s（只读关节角，不驱动 Dummy）" % device, "info")

    def _follow_label(self):
        return "主动臂跟随（真机跟随中）" if self._tele is not None else "主动臂跟随（只显示，未发送）"

    def _on_leader_follow(self, event):
        if event.target.value == "停止跟随":
            self._stop_following()
            return
        if not self.leader_following:
            self._start_following(event.client)

    def _start_following(self, client):
        sample = None if self.leader is None else self.leader.latest()
        if sample is None:
            self._notify(client, "无法跟随", "还没有主动臂读数：先连接主动臂", ok=False)
            return False
        with self._lock:
            start = self.target if self.target is not None else self.raw
        limits = np.asarray(JOINT_LIMITS_DEG, float)
        if start is None or np.any(np.minimum(np.asarray(start) - limits[:, 0],
                                              limits[:, 1] - np.asarray(start)) < 2.0):
            # 没有姿态，或贴着限位（休息位就是 J2/J3 限位）：从一个关节都居中的姿态开始
            start = leader_arm.FOLLOW_START_DEG
        self.leader_mapper.engage(sample.servo_deg, start, sample.time)
        self._leader_result = None
        self._leader_applied = None
        self._leader_log = [{"start_deg": [round(float(v), 3) for v in start],
                             "mapping": "关节同步",
                             "leader0_deg": [round(v, 2) for v in sample.servo_deg]}]
        self.leader_following = True
        self._set_target(list(start), update_sliders=False)
        # 映射在单独线程里算：界面线程只取最新结果
        self._follow_stop = threading.Event()
        self._follow_thread = threading.Thread(target=self._leader_follow_loop, args=(self._follow_stop,),
                                               daemon=True, name="leader-follow")
        self._follow_thread.start()
        self.link.logs.add("[LEADER] 开始跟随：蓝色目标臂按关节同步主动臂（只显示，不发送）", "info")
        return True

    def _on_tele(self, event):
        if event.target.value == "停止真机":
            self._stop_tele()
            return
        from tools.servo import tele_stream

        if self._tele is not None:
            self._notify(event.client, "真机跟随", "已经在跟随：先点“停止真机”", ok=False)
            return
        settings = tele_stream.TeleSettings(max_speed_deg_s=float(self.tele_speed.value),
                                            max_acc_deg_s2=float(self.tele_acc.value),
                                            min_height_mm=float(self.tele_height.value),
                                            gripper=bool(self.tele_gripper.value))
        problems = settings.problems()
        if problems:
            self._notify(event.client, "未开始", "；".join(problems), ok=False)
            return
        if self.leader is None or self.leader.latest() is None:
            self._notify(event.client, "未开始", "还没有主动臂读数：先连接主动臂", ok=False)
            return
        body = ("**真机会跟着主动臂动。确认工作区无人，一只手放在实体急停旁。**\n\n"
                "1. 真机展开到主观察位。\n"
                "2. 以 %.0f °/s 沿直线走到主动臂的姿势，这时手**举着不动**。\n"
                "3. 差 2° 以内转入跟随，最大关节速度 %.0f °/s，夹爪中心离桌不低于 %.0f mm%s。\n\n"
                "点“停止真机”后减速停下、回主观察位。断线或主控保护停机时停在原地。" %
                (settings.sync_speed_deg_s, settings.max_speed_deg_s, settings.min_height_mm,
                 "，夹爪跟手柄" if settings.gripper else ""))
        self._confirm(event.client, "真机跟随", body, "开始", lambda: self._start_tele(event.client, settings))

    def _start_tele(self, client, settings):
        from tools.servo import tele_stream

        if not self.leader_following and not self._start_following(client):
            return
        channel = tele_stream.TeleChannel()
        params = tele_stream.tele_params([0.0] * 6, self.scene.cal["T_base_board"], None, settings)
        self.leader_mapper.height_fn = tele_stream.grip_height_fn(params)
        self.leader_mapper.clearance_mm = settings.lift_mm()
        self._tele_gripper = settings.gripper
        ok, message = self.link.start_tele(settings, channel)
        if not ok:
            self._reset_tele_limits()
            self._notify(client, "未开始", message, ok=False)
            return
        # 任务登记之后才放进 _tele：接管串口要约 0.1 s，提前放进去，_check_tele_done 这段时间看到“没有任务”就把
        # 通道清掉，板端一帧也收不到（11-05 现场：3 s 后“没收到第一帧”）。板端要准备几秒才要帧，晚放不耽误
        self._tele = channel
        self.link.logs.add("[LEADER] 真机跟随已开始（速度上限 %.0f °/s）" % settings.max_speed_deg_s, "info")

    def _reset_tele_limits(self):
        self.leader_mapper.height_fn = None
        self.leader_mapper.clearance_mm = 0.0

    def _stop_tele(self, return_home=True):
        """停止真机：跟随中由板端减速停下；还没进入跟随或已在回观察位时取消任务。可以重复调用。"""
        channel = self._tele
        if channel is None:
            return False
        first = not channel.stop_requested
        channel.stop(return_home=return_home)
        # 跟随已结束、正在回观察位时，第一次“停止”或急停才取消；连点第二下不能打断减速和回位
        if not channel.ready or (channel.closed and (first or not return_home)):
            self.link.cancel_task()
        return True

    def _check_tele_done(self):
        if self._tele is None:
            return
        task = self.link.task_state()
        if task is None or not task.running:
            self._tele = None
            self._reset_tele_limits()

    def _leader_follow_loop(self, stop):
        """跟随线程：每来一帧主动臂读数就映射一次，结果放进 _leader_result，并记一行跟随记录。"""
        seen = None
        while not stop.is_set():
            reader = self.leader
            sample = None if reader is None else reader.latest()
            if sample is None or sample.time == seen:
                stop.wait(0.003)
                continue
            seen = sample.time
            began = time.perf_counter()
            result = self.leader_mapper.update(sample.servo_deg, sample.time)
            channel = self._tele
            if channel is not None and result.joints is not None:
                opening = self.leader_mapper.config.gripper_open(sample.gripper_deg)
                channel.send(result.joints, int(round(1000.0 * opening)) if self._tele_gripper else -1)
            self._leader_log.append({
                "t": round(sample.time, 4), "servo": [round(v, 1) for v in sample.servo_deg],
                "grip": round(sample.gripper_deg, 1), "ok": result.ok, "why": result.reason,
                "ik_ms": round(1000.0 * (time.perf_counter() - began), 1),
                "q": None if result.joints is None else [round(v, 2) for v in result.joints]})
            self._leader_result = result

    def _stop_following(self):
        if not self.leader_following:
            return
        self._stop_tele()                 # 不再有目标帧：真机不能留在跟随里
        self.leader_following = False
        self._follow_stop.set()
        self._follow_thread.join(timeout=1.0)
        self.leader_mapper.release()
        with self._lock:
            target = self.target
        self._set_target(target)          # 滑块同步到最后的目标；之后可以照常检查、执行
        self.scene.set_ghost_gripper_gap(None)
        path = self._save_leader_log()
        self.link.logs.add("[LEADER] 停止跟随%s" % ("" if path is None else "，记录 %s" % path), "info")

    def _save_leader_log(self):
        """跟随记录 → build/leader_follow/follow_<时间>.json（每帧：t、舵机角、手柄、ok、原因、误差、关节）。"""
        log, self._leader_log = self._leader_log, []
        if len(log) < 2:
            return None
        return self._save_leader_record("follow", log[0], log[1:])

    def _save_leader_record(self, kind, meta, frames):
        """主动臂记录 → build/leader_follow/<kind>_<时间>.json；存不下只记日志，不影响跟随和标定。"""
        import json
        folder = robot_model.ROOT / "build" / "leader_follow"
        try:
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / time.strftime(kind + "_%Y%m%d_%H%M%S.json")
            path.write_text(json.dumps({"meta": meta, "frames": frames}, ensure_ascii=False),
                            encoding="utf-8")
        except OSError as error:
            self.link.logs.add("[LEADER] ⚠ 记录没有存下：%s" % error, "warning")
            return None
        return path.name

    def _stop_leader(self):
        self._stop_following()
        if self.leader is not None:
            self.leader.stop()
            self.leader = None
            self.link.logs.add("[LEADER] 已断开主动臂", "info")
        self.scene.hide_leader()
        self._set_content(self.leader_md, "未连接")

    def _step_leader(self):
        """每帧：画主动臂骨架；跟随时把映射结果写成目标（幽灵臂）。返回 True 表示保持 60 fps。"""
        self._check_tele_done()
        reader = self.leader
        if reader is None:
            return False
        sample = reader.latest()
        now = time.monotonic()
        if sample is not None and sample.time != self._leader_seen:
            self._leader_seen = sample.time
            config = self.leader_mapper.config
            opening = config.gripper_open(sample.gripper_deg)
            if self.leader_skeleton.value:
                joints = config.joints_deg(sample.servo_deg)
                self.scene.show_leader(leader_arm.leader_points_mm(joints, config.tip_mm),
                                       "主动臂读数 · 手柄 %.0f%%" % (100.0 * opening), joints_deg=joints,
                                       tip_mm=config.tip_mm)
            else:
                self.scene.hide_leader()
            if self.leader_following:
                self.scene.set_ghost_gripper_gap(opening * GAP_MAX_MM)
        result = self._leader_result
        if self.leader_following and result is not None and result is not self._leader_applied:
            # 跟随线程算好的最新结果。不经 _set_target：跟随时每帧都变，不逐帧推滑块（停止跟随时一次同步），
            # 偏差文字由 0.2 s 一次的状态刷新更新
            self._leader_applied = result
            if result.joints is not None:
                with self._lock:
                    self.target = list(result.joints)
                self.ghost.set_manual(self.target, self._follow_label())
        if now - self._leader_status_at >= 0.2:
            self._leader_status_at = now
            self._set_content(self.leader_md, self._leader_status(reader, sample, now))
        return True

    def _leader_status(self, reader, sample, now):
        if sample is None:
            return "已连接 %s，等待读数…%s" % (reader.port, "" if not reader.error else "（%s）" % reader.error)
        age = now - sample.time
        lines = ["%s · 读数 %.0f Hz%s" % (reader.port, sample.rate_hz,
                                         "" if age < 0.5 else "，**%.1f s 没有新读数**" % age),
                 "舵机角 %s · 手柄 %.0f°" % (" ".join("%.0f" % v for v in sample.servo_deg),
                                         sample.gripper_deg)]
        result = self._leader_result
        if not self.leader_following:
            lines.append("未跟随")
        elif result is not None:
            lines.append(("%s" if result.ok else "**%s**") % result.reason)
            if result.joints is not None:
                lines.append("目标关节 %s" % " ".join("%.0f" % v for v in result.joints))
        channel = self._tele
        if channel is not None:
            lines.append(channel.status())
        tip = self.leader_mapper.config.tip_mm
        if tuple(tip) != leader_arm.LEADER_TIP_MM:
            lines.append("末端 (%.1f, %.1f, %.1f) mm" % tuple(tip))
        if reader.error:
            lines.append("⚠ %s" % reader.error)
        return "  \n".join(lines)

    def _on_execute(self, event):
        if self.target is None:
            return
        self._execute(event.client, list(self.target), confirm_big=True)

    def _execute(self, client, values, *, confirm_big):
        if self.leader_following:
            # 跟随中目标每帧都在变，不能拿其中一帧去动真机
            self._notify(client, "未发送", "正在跟随主动臂：先点“停止跟随”，确认目标后再执行", ok=False)
            return
        snap = self.link.snapshot()
        if not snap.feedback_fresh:
            self._notify(client, "未发送", "实体关节反馈未就绪或超过 %.1f s" % FRESH_S, ok=False)
            return
        if snap.motion_armed is False:
            self._confirm(client, "运动未解锁",
                          "K230 当前未授权运动。确认工作区无人、路径安全后可解锁 300 秒并继续发送本次目标。",
                          "解锁并执行", lambda: self._unlock_then(client, values))
            return
        deltas = [abs(t - a) for t, a in zip(values, snap.angles_deg)]
        speed = float(self.speed.value)
        if confirm_big and max(deltas) > BIG_MOVE_CONFIRM_DEG:
            body = ("最大关节变化 **%.1f°**（J%d），按 %.0f °/s 约需 %.0f s。\n\n"
                    "目标：`%s`\n\n确认路径上没有障碍物。" % (
                        max(deltas), deltas.index(max(deltas)) + 1, speed,
                        max(deltas) / speed, _fmt(values)))
            self._confirm(client, "大幅度运动确认", body, "执行",
                          lambda: self._send_move(client, values, speed))
            return
        self._send_move(client, values, speed)

    def _unlock_then(self, client, values):
        def worker():
            ok, message = self.link.submit_and_wait("motion unlock 300")
            if not ok:
                self._notify(client, "解锁失败", message, ok=False)
                return
            self._send_move(client, values, float(self.speed.value))
        threading.Thread(target=worker, daemon=True).start()

    def _send_move(self, client, values, speed):
        ok, message = self.link.submit_and_wait("robot speed %g" % speed)
        if not ok:
            self._notify(client, "速度设置失败，MoveJ 未发送", message, ok=False)
            return
        ok, message = self.link.move_joints(values)
        if not ok:
            self._notify(client, "MoveJ 未发送", message, ok)
            return
        with self._lock:
            start = None if self.raw is None else list(self.raw)
        # 固件对未使能的电机也会 ACK MoveJ：发送后观察实际是否开始运动。
        self._move_check = (time.monotonic(), start, list(values), client)

    def _check_motion(self):
        """返回需要常驻显示的提示（未使能下垂、MoveJ 后未运动）。"""
        warnings = []
        with self._lock:
            raw = None if self.raw is None else list(self.raw)
        if raw is None:
            return warnings
        (j2_min, _), (_, j3_max) = JOINT_LIMITS_DEG[1], JOINT_LIMITS_DEG[2]
        if raw[1] < j2_min - SAG_MARGIN_DEG or raw[2] > j3_max + SAG_MARGIN_DEG:
            warnings.append("机械臂处于下垂姿态（J2/J3 越过限位），电机很可能未使能："
                            "到“设备 → 电机 → 使能”（使能瞬间会自行回到 resting）")
        check = self._move_check
        if check is not None and time.monotonic() - check[0] >= STALL_CHECK_S:
            sent_at, start, target, client = check
            self._move_check = None
            if start is not None:
                moved = max(abs(a - b) for a, b in zip(raw, start))
                remaining = max(abs(a - b) for a, b in zip(raw, target))
                if moved < 0.3 and remaining > 2.0:
                    self._stall_warning = ("MoveJ 已被固件接收，但 %.0f s 内关节没有运动："
                                           "检查电机使能、急停和供电" % STALL_CHECK_S)
                    self._notify(client, "机械臂没有运动", self._stall_warning, ok=False)
                else:
                    self._stall_warning = None
        if self._stall_warning:
            warnings.append(self._stall_warning)
        return warnings

    def _on_load_pose(self, event):
        poses = dict(self.poses.all_poses())
        joints = poses.get(self.pose_dropdown.value)
        if joints is None:
            return
        self._set_target(joints)
        self._notify(event.client, "已载入目标", "%s：%s（尚未发送）" % (
            self.pose_dropdown.value, _fmt(joints)))

    def _on_save_pose(self, event):
        if self.target is None:
            self._notify(event.client, "无法保存", "没有目标姿态", ok=False)
            return
        try:
            name = self.poses.save(self.pose_name.value, self.target)
        except ValueError as error:
            self._notify(event.client, "无法保存", str(error), ok=False)
            return
        self.pose_dropdown.options = self._pose_names()
        self._notify(event.client, "已保存", "★ " + name)

    def _on_firmware_motion(self, event):
        command = {"Resting": "robot rest", "Homing": "robot home"}[event.target.value]
        body = ("固件 `%s` 会以固件内部速度运动，期间命令通道被占用，网页失能按钮可能无法立即生效。"
                "确认工作区无人并能随时使用实体急停。" % command)
        self._confirm(event.client, "固件 %s" % event.target.value, body, "执行",
                      lambda: self._send(event.client, command))

    # ================================================================== 回调：抓取
    def _on_grasp_mode(self, _event):
        visible = dict(MODES)[self.grasp_mode.value] in PLACE_MODES
        for widget in self._place_widgets:
            widget.visible = visible

    def _on_place_from_target(self, event):
        if self.target is not None:
            self.place_text.value = " ".join("%.3f" % v for v in self.target)

    def _on_place_from_position(self, event):
        try:
            xy = place_position_xy(self.place_where.value)
            from tools.grasp import auto_grasp
            joints = auto_grasp.place_joints_for_board_xy(xy)
        except (ValueError, ImportError) as error:     # GraspPreflightError 是 ValueError
            self._notify(event.client, "放置角", str(error), ok=False)
            return
        self.place_text.value = " ".join("%.3f" % v for v in joints)
        self._notify(event.client, "放置角", "纸面 (%.1f, %.1f) mm 上方 %.0f mm：%s" % (
            xy[0], xy[1], auto_grasp.PLACE_TCP_HEIGHT_MM, self.place_text.value), True)

    def _on_grasp_buttons(self, event):
        action = event.target.value
        if action == "取消任务":
            ok, message = self.link.cancel_task()
            self._notify(event.client, "取消任务", message, ok)
            return
        if action == "检查条件":
            ok, message = self.link.submit("grasp status")
            self.grasp_check_md.content = "**执行条件**\n\n" + "\n".join(
                "- " + line for line in message.splitlines())
            return
        color = dict(COLORS)[self.grasp_color.value]
        mode = dict(MODES)[self.grasp_mode.value]
        place = None
        if mode in PLACE_MODES:
            try:
                place = [float(v) for v in self.place_text.value.replace(",", " ").split()]
            except ValueError:
                place = []
            if len(place) != 6:
                self._notify(event.client, "未开始", "请填写 6 个放置关节角", ok=False)
                return
        if mode == "preview":
            self._start_grasp(event.client, mode, color, place)
            return
        approach = "从方块后上方斜向接近、一路看着方块修正到夹取位（逐点约 5°/s，十几秒）"
        body = ("颜色 **%s**，模式 **%s**。机械臂会自动移动到观察位、%s并闭合夹爪%s。\n\n"
                "确认：工作区无人、方块位于纸面、能随时使用实体急停。" % (
                    color, self.grasp_mode.value, approach, "，再搬运到放置位" if place else ""))
        self._confirm(event.client, "开始抓取", body, "开始",
                      lambda: self._start_grasp(event.client, mode, color, place))

    def _start_grasp(self, client, mode, color, place):
        ok, message = self.link.start_grasp(mode, color, place)
        if not ok:
            self.link.note_refusal("抓取任务（%s %s）" % (color, mode), message)
        self._notify(client, "抓取任务", message, ok)

    # ================================================================== 回调：视觉伺服
    def _servo_settings(self):
        from tools.servo.servo_modes import TrackSettings

        return TrackSettings(
            color=dict(SERVO_COLORS)[self.vs_color.value], distance_mm=float(self.vs_distance.value),
            stable_s=float(self.vs_stable.value), deadband_px=float(self.vs_deadband.value),
            sensitivity=float(self.vs_sensitivity.value), max_speed_deg_s=float(self.vs_speed.value),
            lost_timeout_s=float(self.vs_lost.value), duration_s=float(self.vs_duration.value))

    def _on_servo_mode(self, _event):
        from tools.servo.servo_modes import TrackSettings

        mode = dict(SERVO_MODES)[self.vs_mode.value]
        grasp = mode == "grasp"
        self.vs_place.visible = grasp
        self.vs_distance.visible = not grasp
        previous, self._vs_mode_key = self._vs_mode_key, mode
        if previous != mode:
            # 换模式时没改过的参数跟着换成该模式的默认值（模式 A 慢收近 8°/s，模式 B 自适应上限 25°/s）
            old, new = TrackSettings.for_mode(previous), TrackSettings.for_mode(mode)
            for handle, key in self._vs_fields:
                if abs(float(handle.value) - float(getattr(old, key))) < 1e-9:
                    handle.value = getattr(new, key)

    def _on_servo_reset(self, event):
        from tools.servo.servo_modes import MODE_LABELS, TrackSettings

        mode = dict(SERVO_MODES)[self.vs_mode.value]
        defaults = TrackSettings.for_mode(mode)
        for handle, key in self._vs_fields:
            handle.value = getattr(defaults, key)
        self._notify(event.client, "参数", "已恢复%s的默认参数" % MODE_LABELS[mode], True)

    def _on_servo_buttons(self, event):
        action = event.target.value
        if action == "暂停":
            ok, message = self.link.pause_track()
            self._notify(event.client, "暂停", message, ok)
            return
        if action == "继续":
            ok, message = self.link.resume_track()
            self._notify(event.client, "继续", message, ok)
            return
        if action == "停止":
            ok, message = self.link.cancel_task()
            self._notify(event.client, "停止", message, ok)
            return
        from tools.servo.servo_modes import MODE_GRASP, MODE_LABELS

        mode = dict(SERVO_MODES)[self.vs_mode.value]
        settings = self._servo_settings()
        problems = settings.problems(mode)
        if problems:
            self._notify(event.client, "未开始", "；".join(problems), ok=False)
            return
        place = None
        if mode == MODE_GRASP:
            try:
                from tools.grasp import auto_grasp
                from tools.servo.servo_modes import PLACE_AT_SOURCE

                if self.vs_place.value.strip() in PLACE_AT_SOURCE:
                    place = "source"             # 放回抓起的位置（闭合前按夹取位算放置角）
                else:
                    place = auto_grasp.place_joints_for_board_xy(place_position_xy(self.vs_place.value))
            except (ValueError, ImportError) as error:
                self._notify(event.client, "放置位置", str(error), ok=False)
                return
            body = ("**%s**，%s 方块，放到 %s。\n\n机械臂从 resting 展开到主观察位后直接进入视觉跟踪：方块在动时在远处跟随，"
                    "静止 %.1f s 后缓慢收近，一路收到方块在两指之间（夹取位）再原地闭合，然后抬升、复查、搬运、松爪、回 resting。"
                    "\n\n确认：工作区无人、夹爪已上电、能随时按急停。"
                    % (MODE_LABELS[mode], settings.color, self.vs_place.value, settings.stable_s))
        else:
            body = ("**%s**，%s 方块，距离 %.0f mm，最长 %.0f s，速度 ≤ %.0f°/s。\n\n夹爪先张开、全程不闭合；"
                    "停止或结束后回主观察位。\n\n确认：手持方块的人知道机械臂会跟随移动、能随时按急停。"
                    % (MODE_LABELS[mode], settings.color, settings.distance_mm, settings.duration_s,
                       settings.max_speed_deg_s))
        task = self.link.task_state()
        if task is not None and task.running:
            body = ("当前任务「%s」仍在运行：先停止它（等它安全结束，最长 %.0f s），再开始新模式。\n\n" %
                    (task.title, SWITCH_WAIT_S)) + body
        self._confirm(event.client, MODE_LABELS[mode], body, "开始",
                      lambda: self._start_servo_mode(event.client, mode, settings, place))

    def _start_servo_mode(self, client, mode, settings, place):
        def worker():
            task = self.link.task_state()
            if task is not None and task.running:
                # 切换模式：先安全终止上一任务，等它的线程完全结束（串口交还）再开始，两个控制器不会同时下发
                self.link.cancel_task()
                deadline = time.monotonic() + SWITCH_WAIT_S
                while time.monotonic() < deadline:
                    task = self.link.task_state()
                    if task is None or not task.running:
                        break
                    time.sleep(0.2)
                else:
                    self._notify(client, "未切换", "上一任务 %.0f s 内没有结束，请现场确认后重试" % SWITCH_WAIT_S,
                                 ok=False)
                    return
            ok, message = self.link.start_visual_servo(mode, settings, place)
            if not ok:
                self.link.note_refusal("视觉伺服（%s）" % mode, message)
            self._notify(client, "视觉伺服", message, ok)

        threading.Thread(target=worker, daemon=True, name="workbench-servo-start").start()

    # ================================================================== 回调：设备
    def _on_hand(self, event):
        command = {"张开": "hand open", "闭合": "hand close", "抓 25 mm": "hand grasp",
                   "状态": "hand status"}[event.target.value]
        self._send(event.client, command)

    def _on_vision(self, event):
        command = {"启动": "vision start", "停止": "vision stop",
                   "状态": "vision status"}[event.target.value]
        self._send(event.client, command)

    def _on_rgb(self, event):
        action = event.target.value
        if action in ("应用亮度", "读取灯环"):
            cmd = "rgb brightness"
            if action == "应用亮度":
                cmd += " %d" % int(self.rgb_level.value)
            self._send(event.client, cmd)
            return
        if action in ("打开", "关闭"):
            self._send(event.client, "rgb on" if action == "打开" else "rgb off")
            return
        mode = dict(RGB_CHOICES)[self.rgb_choice.value]
        if mode in (6, 7):
            self._send(event.client, "rgb off" if mode == 6 else "rgb white")
            return
        self.apply_rgb(event.client, mode)

    def apply_rgb(self, client, mode):
        """先打开灯环、再设模式（两条命令依次等 K230 确认；同一时刻只有一条 RPC），后台线程里做，不卡界面。"""
        def worker():
            ok, message = self.link.submit_and_wait("rgb on")
            if ok:
                ok, message = self.link.submit_and_wait("rgb mode %d" % mode)
            if not ok:
                self._notify(client, "RGB 灯环", message, False)
        thread = threading.Thread(target=worker, daemon=True, name="workbench-rgb")
        thread.start()
        return thread

    def _on_dummy_query(self, event):
        command = {"状态": "status", "设备信息": "info", "授权": "auth"}[event.target.value]
        self._send(event.client, command)

    def _on_dummy_power(self, event):
        if event.target.value == "重连 Dummy":
            self._send(event.client, "reconnect")
            return
        armed = self.link.snapshot().motion_armed
        body = "使能瞬间机械臂会从下垂位自行回到 resting。确认周围无障碍。"
        if armed is False:
            body += "\n\n当前运动授权为锁定状态，将先解锁 300 秒再使能。"
        self._confirm(event.client, "使能电机", body, "使能",
                      lambda: self._enable_motors(event.client, armed is False))

    def _enable_motors(self, client, unlock_first):
        def worker():
            if unlock_first:
                ok, message = self.link.submit_and_wait("motion unlock 300")
                if not ok:
                    self._notify(client, "解锁失败，未使能", message, ok=False)
                    return
            ok, message = self.link.submit_and_wait("robot enable", timeout_s=10.0)
            if not ok:
                self._notify(client, "使能失败", message, ok=False)
        threading.Thread(target=worker, daemon=True).start()

    def _port_label(self, device):
        for item, description, _vid, _pid in self._ports:
            if item == device:
                return "%s · %s" % (item, description.replace("(%s)" % item, "").strip())
        return device

    def _port_choices(self):
        self._ports = list_ports()
        choices = [self._port_label(item[0]) for item in self._ports]
        current = self._port_label(self.link.cli.port)
        if current not in choices:
            choices.insert(0, current)
        return tuple(choices)

    def _on_port(self, event):
        action = event.target.value
        if action == "刷新列表":
            self.port_dropdown.options = self._port_choices()
            self.port_dropdown.value = self._port_label(self.link.cli.port)
            self._notify(event.client, "串口", "找到 %d 个串口" % len(self._ports))
            return
        if action == "自动识别":
            self.port_dropdown.options = self._port_choices()
            device = detect_k230(self._ports)
            if device is None:
                self._notify(event.client, "自动识别",
                             "没有找到 K230（CH342 USB 串口）。请检查 USB 线和驱动。", False)
                return
        else:
            device = self.port_dropdown.value.split(" · ")[0].strip()
        if device == self.link.cli.port and self.link.snapshot().connected:
            self._notify(event.client, "串口", "已连接 %s" % device)
            return
        ok, message = self.link.switch_port(device)
        if ok:
            save_settings({"port": device})
            self.port_dropdown.value = self._port_label(device)
        self._notify(event.client, "串口", message, ok)

    def _on_channel(self, event):
        if event.target.value == "重开串口":
            ok, message = self.link.reopen()
            self._notify(event.client, "重开串口", message, ok)
            return
        self._confirm(event.client, "复位命令通道",
                      "向 K230 发送 Ctrl+C 并清空待处理请求。正在执行的动作可能被中断，"
                      "请先确认机械臂状态。", "复位",
                      lambda: self._notify(event.client, "复位通道", *self.link.cancel_repl()[::-1]))

    def _on_command(self, event):
        source = self.command_text.value.strip()
        if not source:
            return
        risk = command_risk(source)
        if risk in ("motion", "maintenance") and not moves_arm_free(source):
            self._confirm(event.client, "确认%s命令" % RISK_TITLES[risk],
                          "`%s`\n\n这条命令属于**%s**级，可能让机械臂或夹爪动作。确认现场安全后再执行。"
                          % (source, RISK_TITLES[risk]), "执行",
                          lambda: self._run_command(event.client, source))
            return
        self._run_command(event.client, source)

    def _run_command(self, client, source):
        ok, message = self.link.submit(source)
        self.command_md.content = "`%s`\n\n%s" % (source, "\n".join(
            ("    " + line) for line in message.splitlines()))
        if not ok:
            self._notify(client, source, message.splitlines()[0] if message else "", ok)
        else:
            self.command_text.value = ""

    def _on_safety_button(self, event):
        action = "锁定" if self.link.snapshot().motion_armed else "解锁 300 s"
        _pressed(self._on_safety, action)(event)

    def _on_safety(self, event):
        if event.target.value == "锁定":
            self._send(event.client, "motion lock")
            return
        self._confirm(event.client, "解锁运动 300 s",
                      "解锁后 300 秒内允许 MoveJ / 抓取等运动命令。确认工作区无人、路径安全。",
                      "解锁", lambda: self._send(event.client, "motion unlock 300"))

    def _on_stop(self, event):
        if self._stop_tele(return_home=False):
            # 跟随时串口归板端循环用，急停命令发不出去：让板端减速停下、停在原地。要立刻断电用实体急停
            self.link.logs.add("[LEADER] 急停：真机减速停下、停在原地", "warning")
            self._notify(event.client, "急停", "真机减速停下、停在原地；要立刻断电用实体急停", ok=False)
            return
        self._send(event.client, "emergency-stop", "失能 / 急停")

    # ================================================================== 刷新循环
    def _on_angles(self, values, source):
        with self._lock:
            first = self.raw is None
            self.raw = list(values)
            now = time.monotonic()
            self.motion.add(now, values)
            self._history.append((now, values))
            while self._history and now - self._history[0][0] > HISTORY_SECONDS:
                self._history.popleft()
        if first:
            self._set_target(values)
            for slider in self.sliders:
                slider.disabled = False
            self.execute_button.disabled = False

    def run_forever(self):
        last_ui = 0.0
        last_plot = 0.0
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            dt, last = now - last, now
            busy = self._guarded("3D 动画", self._animate, dt)
            busy = self._guarded("主动臂", self._step_leader) or busy
            quiet = now < self._quiet_until
            if now - last_ui >= 0.2 and not quiet:
                last_ui = now
                # 每块面板单独兜底：10-24 任务卡出错（模式 B 阶段格式）把整个渲染线程带停，3D 实际臂从此不动
                for name, refresh in (("状态", self._refresh_status), ("日志", self._refresh_logs),
                                      ("结果通知", self._refresh_results), ("任务卡", self._refresh_task),
                                      ("视觉闭环卡", self._refresh_servo), ("跟踪卡", self._refresh_track)):
                    self._guarded(name, refresh)
            if now - last_plot >= 1.0 and not quiet:
                last_plot = now
                self._guarded("曲线", self._refresh_plot, now)
            time.sleep(ACTIVE_FRAME_S if busy else IDLE_FRAME_S)

    def _guarded(self, name, function, *args):
        """界面刷新出错只记一次日志、跳过这一帧，不让渲染线程退出（3D 与状态照常更新）。"""
        try:
            return function(*args)
        except Exception as error:
            key = (name, type(error).__name__, str(error))
            if key != getattr(self, "_last_render_error", None):
                self._last_render_error = key
                self.link.logs.add("[SYSTEM] ⚠ 界面刷新出错（%s）：%s: %s" % (name, type(error).__name__, error),
                                   "warning")
            return False

    def _animate(self, dt):
        """实际臂：永远显示最后一次有效实测姿态（平滑过渡），过期只加标注。

        2026-10-15 修复：此前在反馈超过 4 s 时隐藏实际臂；抓取任务独占串口期间只在
        MoveJ 过程中读关节角，视觉锁定/规划等阶段常超过 4 s 不读，模型因此“短暂消失”。
        """
        snap = self.link.snapshot()
        with self._lock:
            raw = None if self.raw is None else np.asarray(self.raw, float)
        self._render_feedback_label(snap)
        if snap.gripper_pulse_us != self._gripper_pulse:
            self._gripper_pulse = snap.gripper_pulse_us
            self.scene.set_gripper_gap(gripper_gap_mm(snap.gripper_pulse_us))
        now = time.monotonic()
        moving = False
        if raw is not None:
            with self._lock:
                shown = self.motion.at(now)
                moving = not self.motion.settled(now)
            self.display = raw.copy() if shown is None else shown
            # 只在显示角真的变化时推送，静止时不向浏览器发消息。
            if (self._sent_display is None or
                    np.max(np.abs(self.display - self._sent_display)) > 0.005):
                self._sent_display = self.display.copy()
                self.scene.update_actual(self.display)
        self._render_held()
        ghost_active = self._render_ghost(raw)
        return moving or ghost_active

    def _render_held(self):
        """夹住的方块跟随夹爪；复查见原位仍有方块则画回原位；松爪后落到纸面或消失。"""
        held = self.link.held_state()
        joints = None if self.display is None else tuple(np.round(self.display, 3))
        key = (None if held is None else held.seq,
               joints if held is not None and held.state == "held" else None)
        if key == self._held_key:
            return
        self._held_key = key
        if held is None:
            self.scene.show_held_cube(None, None)
        elif held.state == "held" and self.display is not None:
            self.scene.show_held_cube(self.scene.gripper_pose_mm(self.display), held.color)
        elif held.state == "at_source" and held.source_center_mm is not None:
            pose = np.eye(4)
            pose[:3, 3] = held.source_center_mm
            self.scene.show_held_cube(pose, held.color)
        elif held.state == "released" and held.release_joints_deg is not None:
            self.scene.show_held_cube(
                self.scene.released_cube_pose_mm(held.release_joints_deg), held.color)
        else:
            self.scene.show_held_cube(None, None)

    def _render_feedback_label(self, snap):
        age = snap.angles_age_s
        if snap.last_angles_deg is None:
            text = "尚无实测关节反馈 · 实际臂暂不显示" + (
                "" if snap.connected else "（串口未连接）")
        elif not snap.connected:
            text = "⚠ 串口断开 · 显示最后有效姿态"
        elif age is not None and age > STALE_LABEL_S:
            if snap.task is not None and snap.task.running:
                text = "任务进行中 · 关节读数 %d s 前（任务按阶段读取）" % age
            else:
                text = "⚠ 反馈过期 %d s · 显示最后有效姿态" % age
        else:
            text = ""
        if text != self._feedback_text:
            self._feedback_text = text
            self.scene.set_feedback_state(text)

    def _render_ghost(self, actual):
        now = time.monotonic()
        plan = self.link.plan_state()
        if plan.seq != self._plan_seq_drawn:
            self._plan_seq_drawn = plan.seq
            self.ghost.apply_plan(plan, actual, now)
        view = self.ghost.step(now, None if actual is None else list(actual))
        key = (None if view.joints is None else tuple(round(v, 2) for v in view.joints),
               view.visible, view.style, view.label)
        changed = key != self._ghost_key
        if changed:
            self._ghost_key = key
            self.scene.update_ghost(view.joints, visible=view.visible, style=view.style,
                                    label=view.label if view.style != "manual" else None)
        extras = (view.path, view.target_center_mm, view.target_color, view.style)
        if extras != self._ghost_extras:
            self._ghost_extras = extras
            if view.path:
                self.scene.show_plan_path(view.path, style=view.style)
            else:
                self.scene.hide_plan_path()
            self.scene.show_target(view.target_center_mm, view.target_color)
        return changed   # 幽灵臂还在动画中：主循环保持 60 fps

    @staticmethod
    def _set_content(handle, content):
        if handle.content != content:
            handle.content = content

    def _refresh_status(self):
        snap = self.link.snapshot()
        self._set_content(self.status_html, ui_html.status_card(snap, self._check_motion(), self.link.simulated))
        self._set_content(self.hud_html, ui_html.viewport_hud(snap, self.link.simulated))
        key = SAFETY_KEYS[bool(snap.motion_armed)]
        if self.safety_button.label != key.label:
            self.safety_button.label = key.label
            self.safety_button.icon = key.icon
            self.safety_button.color = KEY_COLORS[key.role]
        with self._lock:
            actual, target = self.raw, self.target
        if actual is not None:
            self._set_content(self.joint_html, ui_html.joint_card(actual, target))
            summary = self.scene.tcp_summary(actual)
            self._set_content(self.tcp_html, ui_html.tcp_card(summary))
            self._set_content(self.flange_html, ui_html.flange_card(summary))
            self._refresh_target_view()

    def _refresh_logs(self):
        entries = self.link.logs.since(self._last_log_seq)
        if not entries:
            return
        self._last_log_seq = entries[-1].seq
        for entry in entries:
            self._log_lines.append(entry)
        self.log_html.content = ui_html.log_view(list(self._log_lines))

    def _on_view(self, event):
        position, look_at = CAMERA_VIEWS[event.target.value]
        camera = event.client.camera
        with event.client.atomic():
            camera.up_direction = (0.0, 0.0, 1.0)
            camera.position = position
            camera.look_at = look_at

    def _on_appearance(self, event):
        key = self._appearance_keys.get(self.appearance.value)
        if key is None or key == self.scene.appearance:
            return
        self.scene.set_appearance(key)
        self._sent_display = None   # 下一帧重新推送当前关节角
        self._ghost_key = None
        self._gripper_pulse = "unset"

    def _refresh_results(self):
        for result in self.link.results_since(self._last_result_seq):
            self._last_result_seq = result.seq
            self._notify(None, ("✓ " if result.ok else "✖ ") + result.label,
                         result.message, result.ok)

    def _refresh_task(self):
        task = self.link.task_state()
        if task is None or task == self._task_seen:
            return
        self._task_seen = task
        self.task_html.content = ui_html.task_card(task)
        self.task_html.visible = self.task_progress.visible = True
        if task.stages:
            done = len(set(task.completed) | ({task.current} if task.outcome == "completed"
                                              else set()))
            self.task_progress.value = 100.0 * min(done, len(task.stages)) / len(task.stages)
        self.task_progress.color = ("red" if task.outcome == "aborted" else
                                    "green" if task.outcome == "completed" else "blue")
        self.task_progress.animated = task.running

    def _refresh_servo(self):
        """视觉闭环卡片与 3D 估计方块：只转述板端事件；数据年龄随时间增长，不冒充实时。"""
        servo = self.link.servo_state()
        now = time.time()
        if servo is not None and servo.running:
            age_key = round(now - servo.received_at, 1)
        else:
            age_key = None
        key = (None if servo is None else servo.seq, age_key)
        if key == self._servo_key:
            return
        self._servo_key = key
        self._set_content(self.servo_html, ui_html.servo_card(servo, now))
        self.servo_html.visible = servo is not None
        if servo is None or not servo.running or servo.estimate_center_mm is None:
            self.scene.show_servo_estimate(None, None, "")
        else:
            age = (servo.estimate_age_ms or 0) / 1000.0 + max(0.0, now - servo.received_at)
            self.scene.show_servo_estimate(servo.estimate_center_mm, servo.color,
                                           "视觉估计 · %.1f s 前" % age)

    def _refresh_track(self):
        """板端跟踪卡片与 3D 估计方块（两种模式共用）：只转述板端事件；跟踪结束后交还给斜向接近的显示。"""
        track = self.link.track_state()
        now = time.time()
        age_key = round(now - track.received_at, 1) if track is not None and track.running else None
        key = (None if track is None else track.seq, age_key)
        if key == self._track_key:
            return
        running_before = self._track_key is not None and self._track_key[1] is not None
        self._track_key = key
        self._set_content(self.track_html, ui_html.track_card(track, now))
        self.track_html.visible = track is not None
        if track is not None and track.running and track.estimate_mm is not None:
            age = (track.age_ms or 0) / 1000.0 + max(0.0, now - track.received_at)
            distance = ui_html.track_distance_mm(track)
            self.scene.show_servo_estimate(track.estimate_mm, track.color, "视觉估计%s · %.1f s 前" % (
                "" if distance is None else " · 距离 %.0f mm" % distance, age))
        elif running_before:
            self.scene.show_servo_estimate(None, None, "")

    def _refresh_plot(self, now):
        with self._lock:
            history = list(self._history)
        if len(history) < 2 or history[-1][0] == self._plotted_until:
            return
        self._plotted_until = history[-1][0]
        times = np.asarray([item[0] - now for item in history])
        values = np.asarray([item[1] for item in history]).T
        self.plot.data = (times,) + tuple(values[i] for i in range(6))

    def stop(self):
        self._stop.set()
        try:
            self._stop_following()        # 还在跟随时照样存跟随记录（10-29 重启工作台丢过一次）
        except Exception:
            pass
        if self._follow_stop is not None:
            self._follow_stop.set()
        if self.leader is not None:
            self.leader.stop()
        self.server.stop()


def _port_in_use(port):
    import socket

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.settimeout(0.5)
        return probe.connect_ex(("127.0.0.1", port)) == 0


def _ensure_cad_assets():
    """首次运行时由仓库 STEP 生成含电机/减速器的网格；失败则退回简化外壳。"""
    from workbench import cad_build

    missing = [key for key, design in cad_build.DESIGNS.items()
               if design["step"].is_file() and
               not (cad_build.ASSETS / key / "manifest.json").is_file()]
    if not missing:
        return
    try:
        import cascadio  # noqa: F401  # 只检查是否已安装
    except ImportError:
        print("未安装 cascadio，使用简化外壳外观；安装 requirements-workbench.txt 后可生成完整模型。")
        return
    for key in missing:
        print("正在由 STEP 生成 %s 网格（约 20 s，只需一次）…" % cad_build.DESIGNS[key]["title"],
              flush=True)
        try:
            cad_build.build(key)
        except Exception as error:
            print("生成失败，退回简化外壳：%s" % error, flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Dummy V2 + K230 上位机工作台")
    parser.add_argument("--port", default=None,
                        help="K230 串口；默认用上次的串口，否则自动识别 CH342，再否则 COM11")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--http-port", type=int, default=8090)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--sim", action="store_true",
                        help="使用离线模拟的 K230 与机械臂，不打开任何串口")
    parser.add_argument("--appearance", default=None,
                        help="外观：dummy_v2b / dummy_v164 / shell（默认优先 V2 视频款）")
    args = parser.parse_args(argv)
    url = "http://127.0.0.1:%d/" % args.http_port
    if _port_in_use(args.http_port):
        # viser 遇到端口占用会悄悄换到下一个端口，结果出现两个实例抢 COM11、
        # 浏览器却仍连着旧实例（2026-10-15 实际发生）。这里直接拒绝重复启动。
        print("工作台已在运行：%s。若要重启，请先关闭旧的工作台窗口。" % url, flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        return 3
    _ensure_cad_assets()
    factory = None
    if args.sim:
        from workbench.simulator import SimulatedK230Serial
        factory = SimulatedK230Serial
    port = args.port or choose_port(load_settings().get("port"))
    link = RobotLink("SIM" if args.sim else port, args.baud,
                     serial_factory=factory, simulated=args.sim)
    app = WorkbenchApp(link, port=args.http_port, appearance=args.appearance)
    print("Dummy 工作台已启动：%s（%s）。按 Ctrl+C 退出。" % (
        url, "模拟模式" if args.sim else "串口 " + port), flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        app.run_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.stop()
        link.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
