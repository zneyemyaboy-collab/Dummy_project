"""工作台面板的 HTML 组件（viser 的 add_html 直接渲染这些片段）。样式见 ``ui_theme``。"""

from __future__ import annotations

import html
import time

from canmv.dummy_interface import JOINT_LIMITS_DEG
from workbench.ui_theme import FONT_STACK, STYLE  # noqa: F401  STYLE 由 app 注入页面


# 与 ui_theme 的色板一致：琥珀 = 实测，电光蓝 = 目标（三维蓝色目标臂），青绿 = 规划预演
ORANGE, BLUE, TEAL, GREEN, RED, YELLOW, GREY = (
    "#ffad33", "#4aa3ff", "#2fd6b0", "#34d399", "#ff5a5f", "#f2c94c", "#5f7a92")
LEVEL_COLORS = {"error": RED, "warning": YELLOW, "success": GREEN, "info": "#93abc1"}
NEAR_LIMIT_DEG = 5.0
# 卡片标题的线条图标（24×24）
CARD_ICONS = {
    "系统": '<path d="M3 12h4l3 8 4-16 3 8h4"/>',
    "关节": '<path d="M4 6h9M17 6h3M4 12h3M11 12h9M4 18h6M14 18h6"/><circle cx="15" cy="6" r="2"/>'
            '<circle cx="9" cy="12" r="2"/><circle cx="12" cy="18" r="2"/>',
    "末端": '<circle cx="12" cy="12" r="6"/><path d="M12 3v5M12 16v5M3 12h5M16 12h5"/>',
    "法兰位姿": '<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="3"/>',
    "图例": '<path d="M4 6h3M4 12h3M4 18h3M11 6h9M11 12h9M11 18h9"/>',
    "任务": '<path d="M4 7l2 2 3-4M4 16l2 2 3-4M13 7h7M13 16h7"/>',
    "视觉闭环": '<path d="M4 8V5a1 1 0 0 1 1-1h3M16 4h3a1 1 0 0 1 1 1v3M20 16v3a1 1 0 0 1-1 1h-3M8 20H5a1 1 0 0 1-1-1v-3"/>'
                '<circle cx="12" cy="12" r="3"/>',
    "板端跟踪": '<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="3"/><path d="M12 12l6-6"/>',
}
# 卡片标题后面的英文代号（测控台的通道名）
CARD_CODES = {"系统": "SYS", "关节": "JNT", "末端": "TCP", "法兰位姿": "FLG", "图例": "KEY", "任务": "TSK",
              "视觉闭环": "VSN", "板端跟踪": "TRK"}
# 检测框示意图的底色、线色（与 ui_theme 的 sunken、line-strong、line 一致）
SCOPE_GROUND, SCOPE_FRAME, SCOPE_GUIDE, SCOPE_HUD = "#03070b", "#1d374c", "#13222f", "#5cd0ff"
# 轴向配色与 3D 坐标轴一致
AXIS_COLORS = (("X", "#ff5a5f"), ("Y", "#34d399"), ("Z", "#4aa3ff"))


def _esc(text):
    return html.escape(str(text))


def _card(title, body, extra=""):
    icon = CARD_ICONS.get(title)
    glyph = '<svg viewBox="0 0 24 24">%s</svg>' % icon if icon else ""
    code = '<em class="code">%s</em>' % CARD_CODES[title] if title in CARD_CODES else ""
    return ('<div class="wb"><div class="card"><div class="title"><span class="name">%s%s%s</span>'
            '<span>%s</span></div>%s</div></div>' % (glyph, _esc(title), code, extra, body))


def row_marker(count):
    """隐藏标记：让后面 count 个按钮排成一行。"""
    return '<i class="wb-keys wb-r%d"></i>' % count


def swatch_marker(count):
    """隐藏标记：后面 count 个按钮是颜色色卡。"""
    return '<i class="wb-keys wb-r%d wb-sw"></i>' % count


def caption(text):
    return '<div class="wb-cap">%s</div>' % _esc(text)


def _tile(label, value, color):
    return ('<div class="tile"><div class="k">%s</div>'
            '<div class="v"><span class="dot" style="color:%s"></span>%s</div></div>'
            % (_esc(label), color, _esc(value)))


def _state(ok, good, bad, unknown="未知"):
    if ok is None:
        return unknown, GREY
    return (good, GREEN) if ok else (bad, RED)


def _light(label, value, color):
    return ('<div class="light"><span class="led" style="color:%s"></span>'
            '<span class="k">%s</span><span class="v">%s</span></div>'
            % (color, _esc(label), _esc(value)))


def _pill(text, color="#93abc1"):
    return '<span class="pill" style="color:%s">%s</span>' % (color, _esc(text))


def status_card(snap, warnings=(), simulated=False):
    # 卡片内容只随“状态”变化：实时时不显示逐帧跳动的数据年龄，频率取整到 0.5 Hz。
    # 每次内容变化都要推送到浏览器，持续跳动的数字会拖慢新页面的 3D 加载。
    if snap.feedback_fresh:
        rate = round((snap.telemetry_hz or 0.0) * 2.0) / 2.0
        feedback = "%g Hz" % rate if rate else "实时"
    elif snap.angles_age_s is not None:
        feedback = "过期 %d s" % snap.angles_age_s
    else:
        feedback = "等待"
    lights = (
        _light("K230", *_state(snap.rpc_ready, "就绪", "未就绪")),
        _light("主控", *_state(snap.dummy_online, "在线", "离线")),
        _light("反馈", feedback, GREEN if snap.feedback_fresh else (RED if snap.angles_age_s else GREY)),
        _light("授权", *(("已解锁", ORANGE) if snap.motion_armed else
                         (("锁定", GREY) if snap.motion_armed is False else ("未知", GREY)))),
    )
    link, color = _state(snap.connected, "已连接", "未连接")
    pill = _pill("%s · %s" % ("模拟" if simulated else snap.port, link), color)
    foot = "夹爪 %s · 视觉 %s · 通道 %s" % (snap.gripper_state or "—", snap.vision_state or "—",
                                       snap.busy_label if snap.channel_busy else "空闲")
    messages = list(warnings) + ([snap.last_error] if snap.last_error else [])
    alert = "".join('<div class="alert">%s</div>' % _esc(text) for text in messages)
    return _card("系统", '<div class="lights">%s</div><div class="foot">%s</div>%s' % (
        "".join(lights), _esc(foot), alert), pill)


def viewport_hud(snap, simulated=False):
    """三维主屏顶上的状态窗。class 决定主屏框的颜色（ui_theme 的 --wb-frame），所以这里写的就是运动授权。

    和 status_card 一样只放随状态变化的内容：跳动的数字每帧都要推给浏览器。
    """
    if not snap.connected:
        level, state = "fault", "未连接"
    elif snap.motion_armed:
        level, state = "armed", "运动已解锁"
    elif snap.motion_armed is False:
        level, state = "", "运动已锁定"
    else:
        level, state = "", "授权未知"
    busy = snap.busy_label if snap.channel_busy else "待命"
    return ('<div class="wb-hud %s"><div class="strip"><i class="led"></i><span class="state">%s</span><i class="sep"></i>'
            '<span class="busy">%s</span><i class="sep"></i><em class="code">%s</em></div></div>'
            % (level, _esc(state), _esc(busy), "SIM" if simulated else "LIVE"))


def joint_card(actual, target):
    rows = []
    for index in range(6):
        lower, upper = JOINT_LIMITS_DEG[index]
        span = float(upper - lower)

        def at(value):
            return max(0.0, min(100.0, 100.0 * (value - lower) / span))

        value = actual[index]
        goal = target[index] if target is not None else value
        near = min(value - lower, upper - value) < NEAR_LIMIT_DEG
        delta = goal - value
        moving = abs(delta) > 0.3
        zero, here = at(min(max(0.0, lower), upper)), at(value)
        # 分段条从零位点亮到实测；暗格是全行程
        marks = ('<div class="seg"><div class="fill" style="left:%.1f%%;width:%.1f%%"></div></div>'
                 '<div class="zero" style="left:%.1f%%"></div>' % (min(zero, here), abs(here - zero), zero))
        if moving:
            marks += '<div class="tgt" style="left:%.1f%%"></div>' % at(goal)
        marks += '<div class="act" style="left:%.1f%%"></div>' % here
        classes = " ".join(name for name, on in (("near", near), ("moving", moving)) if on)
        rows.append(
            '<tr class="%s"><td class="j">J%d</td><td><div class="bar" title="%g° … %g°">%s</div></td>'
            '<td class="v num">%.2f°</td><td class="d num">%s</td></tr>' % (
                classes, index + 1, lower, upper, marks, value, ("%+.1f" % delta) if moving else "—"))
    legend = ('<span class="key"><i style="background:%s"></i>实测<i style="background:%s"></i>目标</span>'
              % (ORANGE, BLUE))
    return _card("关节", "<table>%s</table>" % "".join(rows), legend)


def _xyz(values):
    return "  ".join("%7.1f" % v for v in values)


def _kv(rows):
    return '<div class="kv">%s</div>' % "".join(
        '<div class="k">%s</div><div class="v num">%s</div>' % (_esc(k), _esc(v)) for k, v in rows)


def _axes(label, unit, values):
    cells = "".join('<div class="ax"><i style="color:%s">%s</i><b class="num">%.1f</b></div>' % (color, name, value)
                    for (name, color), value in zip(AXIS_COLORS, values))
    return '<div class="axes"><div class="k">%s<small>%s</small></div>%s</div>' % (_esc(label), _esc(unit), cells)


def tcp_card(summary):
    rows = [_axes("夹爪中心", "底座 mm", summary["gripper_mm"])]
    board = summary["gripper_board_mm"]
    if board is not None:
        rows.append(_axes("纸面坐标", "纸面 mm", board))
    return _card("末端", "".join(rows))


def flange_card(summary):
    return _card("法兰位姿", _axes("位置", "mm", summary["flange_mm"]) + _axes("姿态", "ABC °", summary["abc_deg"]))


def legend_card():
    items = (("#b9bec4", "实际机械臂（实测）"), (BLUE, "手动目标（未发送）"),
             (TEAL, "规划预演 / 下一目标"), (RED, "规划失败"),
             ("#3c78e6", "目标方块 · 锁定位置（规划用）"), ("#ffffff", "线框方块 · 视觉闭环估计"),
             ("#7a8189", "夹爪：示意几何"))
    body = "".join('<div><span class="sw" style="background:%s"></span>%s</div>'
                   % (color, _esc(text)) for color, text in items)
    note = ('<div class="muted" style="font-size:12.5px;margin-top:8px">夹爪无 CAD：法兰→夹持中心 '
            '125 mm、指尖 +15 mm 为实测，主体尺寸与开口为估计。</div>')
    return _card("图例", '<div class="legend">%s</div>%s' % (body, note))


SERVO_STATES = {"APPROACH": ("接近", GREEN), "TRACK": ("跟随等待", YELLOW), "RETREAT": ("原路退回", ORANGE)}
SERVO_RESULTS = {"running": ("闭环中", ORANGE), "converged": ("夹取位收敛", GREEN),
                 "error": ("板端异常 · 停在原地", RED), "stopped": ("已停止", RED)}


def _scope_frame():
    """检测框示意图的底：深色画面、四角 HUD 角标、中心十字。"""
    corners = "".join('<path d="M%d %d h%d M%d %d v%d"/>' % (x, y, dx, x, y, dy)
                      for x, y, dx, dy in ((1, 1, 18, 18), (399, 1, -18, 18), (1, 239, 18, -18), (399, 239, -18, -18)))
    return ['<rect x="0" y="0" width="400" height="240" fill="%s" stroke="%s"/>' % (SCOPE_GROUND, SCOPE_FRAME),
            '<g stroke="%s" stroke-width="2" fill="none" opacity=".8">%s</g>' % (SCOPE_HUD, corners),
            '<path d="M200 112v16M192 120h16" stroke="%s" stroke-width="1"/>' % SCOPE_FRAME]


def _servo_camera_svg(servo):
    """检测框示意（400×240 处理分辨率）：框、实测特征点（框上沿中点）、本帧特征目标。不是实拍画面。"""
    parts = _scope_frame() + ['<rect x="88" y="0" width="200" height="240" fill="none" stroke="%s" '
                              'stroke-dasharray="4 4"/>' % SCOPE_GUIDE]
    if servo.box is not None:
        x, y, w, h = servo.box
        parts.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="none" stroke="%s" '
                     'stroke-width="2"/>' % (x, y, w, h, GREEN if servo.state == "APPROACH" else YELLOW))
        parts.append('<circle cx="%.1f" cy="%.1f" r="4" fill="%s"/>' % (x + w / 2.0, y, ORANGE))
    if servo.feature_target is not None:
        u, v = servo.feature_target
        parts.append('<path d="M%.1f %.1f h16 M%.1f %.1f v16" stroke="%s" stroke-width="2"/>'
                     % (u - 8, v, u, v - 8, BLUE))
    if servo.box is None:
        parts.append('<text x="200" y="125" fill="%s" font-size="18" text-anchor="middle">本帧未检测到</text>'
                     % RED)
    return '<svg class="scope" viewBox="0 0 400 240">%s</svg>' % "".join(parts)


def servo_card(servo, now=None):
    if servo is None:
        return _card("视觉闭环", '<span class="muted">本次任务尚未进入视觉闭环</span>')
    now = time.time() if now is None else now
    state = SERVO_STATES.get(servo.state, (servo.state, GREY))
    result = SERVO_RESULTS.get(servo.status, ("已退回 · 重新定位", YELLOW))
    transfer = max(0.0, now - servo.received_at) if servo.running else None
    if servo.estimate_age_ms is None:
        age = "尚无有效检测"
    else:
        age = "%.1f s" % (servo.estimate_age_ms / 1000.0 + (transfer or 0.0))
    stale = servo.running and servo.estimate_age_ms is not None and (
        servo.estimate_age_ms / 1000.0 + (transfer or 0.0)) > 1.5

    def mm(value):
        return "—" if value is None else "%+.1f, %+.1f" % tuple(value)

    gap = None
    if servo.offset_mm is not None and servo.target_offset_mm is not None:
        gap = (servo.target_offset_mm[0] - servo.offset_mm[0], servo.target_offset_mm[1] - servo.offset_mm[1])
    error = "—" if servo.error_px is None else "%.1f px" % (sum(v * v for v in servo.error_px) ** .5)
    tiles = [
        _tile("闭环状态", state[0], state[1]),
        _tile("结果", result[0], result[1]),
        _tile("路径点", "%d / %d" % (servo.step, max(0, servo.steps - 1)), GREY),
        _tile("估计数据年龄", age, RED if stale else GREY),
        _tile("允许接近", "是" if servo.approach_allowed else "否", GREEN if servo.approach_allowed else GREY),
        _tile("允许闭合", "是" if servo.close_allowed else "否", GREEN if servo.close_allowed else GREY),
    ]
    rows = [("原因", servo.reason),
            ("特征误差", error),
            ("方块位移估计 d", mm(servo.target_offset_mm) + " mm（纸面 x 接近 / y 横向）"),
            ("控制修正 off", mm(servo.offset_mm) + " mm"),
            ("对准残差 d−off", mm(gap) + " mm（相对当前路径点）"),
            ("板端时间戳", "—" if servo.board_t_ms is None else "%.2f s · 第 %d 帧" % (
                servo.board_t_ms / 1000.0, servo.frames))]
    body = "".join('<div class="k">%s</div><div class="v num">%s</div>' % (_esc(k), _esc(v)) for k, v in rows)
    note = ('<div class="muted" style="font-size:12.5px">检测框示意（K230 处理分辨率 400×240），非实拍画面；'
            '橙点 = 实测特征，蓝十字 = 本帧目标，虚线 = 两指之间。3D 线框方块 = 视觉估计位置，'
            '实心半透明方块 = 锁定时的规划位置。</div>')
    return _card("视觉闭环", '<div class="grid">%s</div><div class="kv">%s</div>%s%s' % (
        "".join(tiles), body, _servo_camera_svg(servo), note))


TRACK_MODES = {"grasp": ("模式 A · 视觉伺服抓取", ORANGE), "hold": ("模式 B · 保持距离追踪", TEAL)}
TRACK_STATES = {"SEARCH": ("搜索", GREY), "FOLLOW": ("跟踪", BLUE), "CLOSE": ("逼近", TEAL),
                "CENTER": ("已对准", GREEN), "RETRACT": ("退回", YELLOW), "HOLD": ("保持", YELLOW),
                "PAUSE": ("暂停", YELLOW)}
TRACK_RESULTS = {"running": ("闭环中", ORANGE), "centered": ("已对准 · 交给抓取", GREEN),
                 "done": ("时长到 · 结束", GREEN), "lost": ("目标丢失 · 结束", YELLOW),
                 "stopped": ("已停止 · 停在原地", RED), "halted": ("主控保护停机", RED),
                 "error": ("异常 · 停在原地", RED), "search": ("一直没找到目标", YELLOW)}


def track_distance_mm(track):
    """沿接近方向的实际距离估计 = 板端目标留距 + 方块在接近方向上的误差（物理 mm，由框宽深度算出，不是像素）。"""
    if track is None or track.standoff_mm is None or track.offset_mm is None:
        return None
    return float(track.standoff_mm) + float(track.offset_mm[0])


def _track_camera_svg(track):
    """检测框示意（400×240 处理分辨率）：框、实测特征点（框上沿中点）、本帧目标。不是实拍画面。"""
    parts = _scope_frame()
    if track.box is not None:
        x, y, w, h = track.box[:4]
        parts.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="none" stroke="%s" '
                     'stroke-width="2"/>' % (x, y, w, h, TRACK_STATES.get(track.state, ("", GREY))[1]))
        parts.append('<circle cx="%.1f" cy="%.1f" r="4" fill="%s"/>' % (x + w / 2.0, y, ORANGE))
        if track.error_px is not None:
            u, v = x + w / 2.0 - track.error_px[0], y - track.error_px[1]
            parts.append('<path d="M%.1f %.1f h16 M%.1f %.1f v16" stroke="%s" stroke-width="2"/>'
                         % (u - 8, v, u, v - 8, BLUE))
    else:
        parts.append('<text x="200" y="125" fill="%s" font-size="18" text-anchor="middle">本帧未检测到</text>'
                     % RED)
    return '<svg class="scope" viewBox="0 0 400 240">%s</svg>' % "".join(parts)


def track_card(track, now=None):
    """视觉伺服两种模式共用的板端跟踪卡片；模式用颜色与标题区分。只转述板端事件，数据年龄随时间增长。"""
    if track is None:
        return _card("板端跟踪", '<span class="muted">尚未进入板端跟踪</span>')
    now = time.time() if now is None else now
    mode = TRACK_MODES.get(track.mode, (track.mode, GREY))
    state = TRACK_STATES.get(track.state, (track.state, GREY))
    result = TRACK_RESULTS.get(track.status, (track.status, YELLOW))
    transfer = max(0.0, now - track.received_at) if track.running else 0.0
    if track.age_ms is None:
        age, stale = "尚无有效检测", False
    else:
        seconds = track.age_ms / 1000.0 + transfer
        age, stale = "%.1f s" % seconds, track.running and seconds > 1.0
    distance = track_distance_mm(track)
    error = "—" if track.error_px is None else "%.1f px" % (sum(v * v for v in track.error_px) ** .5)
    settings = track.settings or {}
    tiles = [
        _tile("跟踪状态", state[0], state[1]),
        _tile("结果", result[0], result[1]),
        _tile("估计数据年龄", age, RED if stale else GREY),
        _tile("板端循环", track.rate or "—", GREY),
        _tile("实际距离", "—" if distance is None else "%.0f mm" % distance, mode[1]),
        _tile("可暂停", "是" if track.accepting else "否", GREEN if track.accepting else GREY),
    ]
    rows = [("原因", track.reason),
            ("像素误差", error),
            ("目标留距", "—" if track.standoff_mm is None else "%.0f mm" % track.standoff_mm),
            ("距离 / 横向误差", "—" if track.offset_mm is None else "%+.1f / %+.1f mm" % tuple(track.offset_mm[:2])),
            ("方块估计（底座）", "—" if track.estimate_mm is None else "%.0f, %.0f, %.0f mm" % tuple(track.estimate_mm)),
            ("参数", "距离 %s mm · 稳定 %s s · 死区 %s px · 灵敏度 %s · 速度 %s°/s · 丢失 %s s" % tuple(
                settings.get(key, "—") for key in ("distance_mm", "stable_s", "deadband_px", "sensitivity",
                                                   "max_speed_deg_s", "lost_timeout_s"))),
            ("板端时间戳", "—" if track.board_t_ms is None else "%.2f s · 第 %d 帧" % (
                track.board_t_ms / 1000.0, track.frames))]
    if track.result:
        rows.append(("本轮结果", "%s Hz · 收敛 %s ms · 安全限制 %s 次 · 最大领先 %s°" % tuple(
            track.result.get(key, "—") for key in ("hz", "centered_ms", "limits", "max_lead_deg"))))
    body = "".join('<div class="k">%s</div><div class="v num">%s</div>' % (_esc(k), _esc(v)) for k, v in rows)
    banner = '<div class="banner" style="color:%s"><i></i><span>%s</span></div>' % (mode[1], _esc(mode[0]))
    note = ('<div class="muted" style="font-size:12.5px">实际距离 = 目标留距 + 方块在接近方向上的误差，由方块边长 25 mm '
            '与相机内参按框宽算深度（物理量，不是像素）。3D 线框方块 = 视觉估计位置；幽灵臂 = 板端已下发的目标。</div>')
    return _card("板端跟踪", '%s<div class="grid">%s</div><div class="kv">%s</div>%s%s' % (
        banner, "".join(tiles), body, _track_camera_svg(track), note))


def task_card(task):
    if task is None:
        return _card("任务", '<span class="muted">尚未运行任务</span>')
    outcome = {"completed": ("已完成", GREEN), "cancelled": ("已取消", YELLOW),
               "aborted": ("已停止", RED)}.get(task.outcome, ("运行中", ORANGE))
    if task.running:
        outcome = ("运行中", ORANGE)
    done = set(task.completed)
    failed = task.failed_stage
    if failed is None and task.failure_recorded:
        # 还没进入任何阶段就失败（例如串口写入失败）：标在第一个阶段上。
        failed = next((code for code, _ in task.stages if code not in done), None)
    items = []
    for stage in task.stages:
        code, title = stage if isinstance(stage, (tuple, list)) else (stage, stage)
        if code == failed:
            state = "fail"
        elif code in done:
            state = "done"
        elif code == task.current and task.running:
            state = "run"
        else:
            state = "todo"
        items.append('<li class="%s"><span class="ic"></span>%s</li>' % (state, _esc(title)))
    elapsed = (task.finished_at or time.time()) - task.started_at
    message = "" if task.running else '<div class="muted" style="margin-top:4px">%s</div>' % (
        _esc(task.message))
    body = ('<div class="task-head"><span>%s</span><span class="state" style="color:%s">%s</span>'
            '<span class="time num">%.0f s</span></div><ul class="steps">%s</ul>%s'
            % (_esc(task.title), outcome[1], outcome[0], elapsed, "".join(items), message))
    return _card("任务", body)


def log_view(entries):
    rows = []
    for entry in reversed(entries):
        stamp = time.strftime("%H:%M:%S", time.localtime(entry.time))
        rows.append('<div style="color:%s"><span class="t num">%s</span>%s</div>' % (
            LEVEL_COLORS.get(entry.level, LEVEL_COLORS["info"]), stamp, _esc(entry.text)))
    return '<div class="wb"><div class="log">%s</div></div>' % "".join(rows)
