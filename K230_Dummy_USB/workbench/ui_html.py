"""工作台面板的 HTML 组件与全局样式（viser 的 add_html 直接渲染这些片段）。

设计规范（2026-10-15）：
* 字体：拉丁字母与数字用 Times New Roman；中文回落到微软雅黑 UI（Times 无中文字形，
  屏幕小字号下雅黑比宋体清晰）。数字统一 ``tabular-nums`` 等宽对齐。
* 字号层级：卡片标题 12.5 px（双语、字距加宽）→ 正文/控件 15 px → 关键数值 17 px 粗体
  → 抬头 21 px。行高 1.45，卡片内边距 12 px，圆角 8 px。
* 颜色：深色工业底（#14171b / 卡片 #1d2126 / 描边 #2b3138），品牌橙 #ed9e33；状态色
  绿 #3fb950、黄 #e3a92b、红 #f0524b、灰 #8a939c；幽灵臂：手动目标蓝 #4d9eff、
  规划预演青绿 #26d6aa。
viser 自身在元素上写死了 -apple-system 字体，单靠覆盖 CSS 变量无效（实测），
因此这里在元素级用 !important 指定字体。
"""

from __future__ import annotations

import html
import time

from canmv.dummy_interface import JOINT_LIMITS_DEG


ORANGE, BLUE, TEAL, GREEN, RED, YELLOW, GREY = (
    "#ed9e33", "#4d9eff", "#26d6aa", "#3fb950", "#f0524b", "#e3a92b", "#8a939c")
LEVEL_COLORS = {"error": RED, "warning": YELLOW, "success": GREEN, "info": "#c9d1d9"}
NEAR_LIMIT_DEG = 5.0
FONT_STACK = ('"Times New Roman", Times, "Microsoft YaHei UI", "Microsoft YaHei", '
              '"PingFang SC", serif')

STYLE = """
<style>
:root, :root:root {
  --wb-font: %(font)s;
  --mantine-font-family: var(--wb-font) !important;
  --mantine-font-family-headings: var(--wb-font) !important;
  --mantine-font-size-xs: 15px !important;
  --mantine-font-size-sm: 15px !important;
  --mantine-font-size-md: 16px !important;
  --mantine-radius-xs: 5px !important;
  --mantine-radius-sm: 6px !important;
  --wb-card: #1d2126; --wb-line: #2b3138; --wb-text: #e8ebee; --wb-muted: #8a939c;
}
/* viser 在元素上写死了系统字体：元素级强制统一（图标为 SVG，不受影响）。 */
body, body *:not(svg):not(path) { font-family: var(--wb-font) !important;
  font-variant-numeric: tabular-nums lining-nums; }
.mantine-Text-root, .mantine-InputWrapper-label, .mantine-Checkbox-label,
.mantine-Switch-label { font-size: 15px !important; letter-spacing: .01em; }
.mantine-Input-input, .mantine-NumberInput-input, .mantine-Select-input,
.mantine-TextInput-input { font-size: 15.5px !important; }
.mantine-Button-root { border-radius: 6px !important; min-height: 34px; }
.mantine-Button-label { font-size: 15px !important; font-weight: 600 !important;
  letter-spacing: .03em; }
.mantine-Slider-markLabel { font-size: 12px !important; color: var(--wb-muted) !important; }
.mantine-Slider-thumb { border-width: 2px !important; }
.mantine-Notification-title, .mantine-Notifications-root * { font-size: 15px !important; }
.mantine-Paper-root { border-color: var(--wb-line) !important; }
/* 页签标题 */
[role="tab"] span, [role="tab"] { font-size: 15px !important; letter-spacing: .04em; }

.wb { font-size: 15px; color: var(--wb-text); line-height: 1.45; }
.wb .num { font-variant-numeric: tabular-nums lining-nums; }
.wb .muted { color: var(--wb-muted); }
.wb .card { background: var(--wb-card); border: 1px solid var(--wb-line); border-radius: 8px;
            padding: 11px 12px 12px; margin: 0 0 10px 0;
            box-shadow: 0 1px 0 rgba(255,255,255,.03) inset, 0 6px 16px rgba(0,0,0,.18); }
.wb .title { display: flex; justify-content: space-between; align-items: baseline;
             font-size: 12.5px; letter-spacing: .14em; color: var(--wb-muted);
             margin-bottom: 8px; text-transform: uppercase; }
.wb .title b { color: #c9d1d9; font-weight: 600; letter-spacing: .08em; }
.wb .head { padding: 12px 12px 10px; border-radius: 8px; margin-bottom: 10px;
            background: linear-gradient(135deg, #22272e 0%%, #171a1f 100%%);
            border: 1px solid var(--wb-line); border-left: 3px solid #ed9e33; }
.wb .head .name { font-size: 21px; font-weight: 700; letter-spacing: .06em; color: #f2f4f6; }
.wb .head .sub { font-size: 13.5px; color: var(--wb-muted); margin-top: 2px; }
.wb .pill { display: inline-block; font-size: 12.5px; padding: 2px 8px; border-radius: 999px;
            border: 1px solid; margin: 8px 6px 0 0; letter-spacing: .05em; }
.wb .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
.wb .tile { background: #171a1e; border-radius: 6px; padding: 6px 9px 7px;
            border-left: 3px solid #484f58; }
.wb .tile .k { font-size: 12.5px; color: var(--wb-muted); letter-spacing: .04em; }
.wb .tile .v { font-size: 15.5px; font-weight: 700; white-space: nowrap; overflow: hidden;
               text-overflow: ellipsis; }
.wb .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%%;
           margin-right: 7px; vertical-align: 2px; }
.wb .alert { margin-top: 8px; padding: 7px 9px; border-radius: 6px; font-size: 14px;
             background: rgba(240,82,75,.10); border: 1px solid rgba(240,82,75,.38);
             color: #ffb8b3; }
.wb table { width: 100%%; border-collapse: collapse; }
.wb td { padding: 5px 2px; }
.wb td.j { font-weight: 700; width: 30px; color: #d6dbe0; font-size: 15.5px; }
.wb td.v { text-align: right; width: 84px; font-size: 17px; font-weight: 700; }
.wb td.d { text-align: right; width: 54px; font-size: 13.5px; }
.wb .bar { position: relative; height: 8px; background: #121519; border-radius: 4px;
           border: 1px solid var(--wb-line); }
.wb .bar .zero { position: absolute; top: -2px; bottom: -2px; width: 1px; background: #4a525b; }
.wb .bar .act { position: absolute; top: -3px; width: 4px; height: 12px; margin-left: -2px;
                border-radius: 2px; background: #ed9e33; box-shadow: 0 0 6px rgba(237,158,51,.45); }
.wb .bar .tgt { position: absolute; top: -4px; width: 2px; height: 14px; margin-left: -1px;
                background: #4d9eff; }
.wb .kv { display: grid; grid-template-columns: 82px 1fr; row-gap: 5px; align-items: baseline; }
.wb .kv .k { color: var(--wb-muted); font-size: 13.5px; }
.wb .kv .v { font-size: 16px; font-weight: 600; white-space: pre; }
.wb .legend { display: grid; grid-template-columns: 1fr 1fr; gap: 5px 10px; font-size: 13.5px; }
.wb .sw { display: inline-block; width: 18px; height: 10px; border-radius: 2px;
          margin-right: 7px; vertical-align: 0; }
.wb .steps { list-style: none; padding: 0; margin: 6px 0 0 0; }
.wb .steps li { position: relative; padding: 0 0 10px 27px; font-size: 15px; }
.wb .steps li:before { content: ""; position: absolute; left: 7px; top: 19px; bottom: -2px;
                       width: 2px; background: var(--wb-line); }
.wb .steps li:last-child:before { display: none; }
.wb .steps .ic { position: absolute; left: 0; top: 3px; width: 16px; height: 16px;
                 border-radius: 50%%; border: 2px solid #4a525b; box-sizing: border-box; }
.wb .steps .done .ic { background: #3fb950; border-color: #3fb950; }
.wb .steps .run .ic { border-color: #ed9e33; box-shadow: 0 0 0 3px rgba(237,158,51,.25); }
.wb .steps .fail .ic { background: #f0524b; border-color: #f0524b; }
.wb .steps .done { color: #d6dbe0; } .wb .steps .todo { color: #6b737c; }
.wb .log { font-size: 14px; line-height: 1.55; max-height: 68vh; overflow: auto;
           white-space: pre-wrap; }
.wb .log .t { color: #6b737c; margin-right: 8px; }
</style>
""" % {"font": FONT_STACK}


def _esc(text):
    return html.escape(str(text))


def _card(title_en, title_cn, body, extra=""):
    return ('<div class="wb"><div class="card"><div class="title"><span>%s <b>%s</b></span>'
            '%s</div>%s</div></div>' % (_esc(title_en), _esc(title_cn), extra, body))


def _tile(label, value, color):
    return ('<div class="tile" style="border-left-color:%s"><div class="k">%s</div>'
            '<div class="v"><span class="dot" style="background:%s"></span>%s</div></div>'
            % (color, _esc(label), color, _esc(value)))


def _state(ok, good, bad, unknown="未知"):
    if ok is None:
        return unknown, GREY
    return (good, GREEN) if ok else (bad, RED)


def header_card(port, simulated):
    mode = ("SIM · 离线模拟", BLUE) if simulated else ("LIVE · 实机", GREEN)
    return ('<div class="wb"><div class="head"><div class="name">DUMMY V2</div>'
            '<div class="sub">六轴机械臂数字孪生 · K230 视觉抓取工作台</div>'
            '<span class="pill" style="color:%s;border-color:%s">%s</span>'
            '<span class="pill" style="color:#c9d1d9;border-color:#3a414a">PORT %s</span>'
            '</div></div>' % (mode[1], mode[1], _esc(mode[0]), _esc(port)))


def status_card(snap, warnings=()):
    # 卡片内容只随“状态”变化：实时时不显示逐帧跳动的数据年龄，频率取整到 0.5 Hz。
    # 每次内容变化都要推送到浏览器，持续跳动的数字会拖慢新页面的 3D 加载。
    if snap.feedback_fresh:
        rate = round((snap.telemetry_hz or 0.0) * 2.0) / 2.0
        feedback = "实时 · %g Hz" % rate if rate else "实时"
    elif snap.angles_age_s is not None:
        feedback = "过期 %d s" % snap.angles_age_s
    else:
        feedback = "等待"
    tiles = [
        _tile("串口 " + snap.port, *_state(snap.connected, "已连接", "未连接")),
        _tile("K230 RPC", *_state(snap.rpc_ready, "就绪", "未就绪")),
        _tile("Dummy 主控", *_state(snap.dummy_online, "在线", "离线")),
        _tile("关节反馈", feedback,
              GREEN if snap.feedback_fresh else (RED if snap.angles_age_s else GREY)),
        _tile("运动授权", *(("已解锁", ORANGE) if snap.motion_armed else
                            (("锁定", GREY) if snap.motion_armed is False else ("未知", GREY)))),
        _tile("命令通道", snap.busy_label if snap.channel_busy else "空闲",
              YELLOW if snap.channel_busy else GREEN),
        _tile("夹爪 PWM", snap.gripper_state or "—", GREY),
        _tile("视觉", snap.vision_state or "—",
              GREEN if snap.vision_state == "RUNNING" else GREY),
    ]
    messages = list(warnings) + ([snap.last_error] if snap.last_error else [])
    alert = "".join('<div class="alert">%s</div>' % _esc(text) for text in messages)
    return _card("System", "系统状态", '<div class="grid">%s</div>%s' % ("".join(tiles), alert))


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
        marks = '<div class="zero" style="left:%.1f%%"></div>' % at(min(max(0.0, lower), upper))
        if abs(delta) > 0.3:
            marks += '<div class="tgt" style="left:%.1f%%"></div>' % at(goal)
        marks += '<div class="act" style="left:%.1f%%;%s"></div>' % (
            at(value), "background:%s" % YELLOW if near else "")
        rows.append(
            '<tr><td class="j">J%d</td><td><div class="bar" title="%g° … %g°">%s</div></td>'
            '<td class="v num" style="color:%s">%.2f°</td>'
            '<td class="d num" style="color:%s">%s</td></tr>' % (
                index + 1, lower, upper, marks, YELLOW if near else "#eef1f3", value,
                BLUE if abs(delta) > 0.3 else "#5c646d",
                ("%+.1f" % delta) if abs(delta) > 0.3 else "—"))
    legend = ('<span style="font-size:12px;letter-spacing:.05em">'
              '<span style="color:%s">■</span> 实测 <span style="color:%s">■</span> 目标</span>'
              % (ORANGE, BLUE))
    return _card("Joints", "关节", "<table>%s</table>" % "".join(rows), legend)


def _xyz(values):
    return "  ".join("%7.1f" % v for v in values)


def tcp_card(summary):
    board = summary["gripper_board_mm"]
    rows = [("法兰 XYZ", _xyz(summary["flange_mm"]) + "  mm"),
            ("法兰 ABC", _xyz(summary["abc_deg"]) + "  °"),
            ("夹爪中心", _xyz(summary["gripper_mm"]) + "  mm")]
    if board is not None:
        rows.append(("纸面坐标", _xyz(board) + "  mm"))
    body = "".join('<div class="k">%s</div><div class="v num">%s</div>' % (_esc(k), _esc(v))
                   for k, v in rows)
    return _card("End effector", "末端位姿 · Base", '<div class="kv">%s</div>' % body)


def legend_card():
    items = (("#b9bec4", "实际机械臂（实测）"), (BLUE, "手动目标（未发送）"),
             (TEAL, "规划预演 / 下一目标"), (RED, "规划失败"),
             ("#3c78e6", "目标方块 · 锁定位置（规划用）"), ("#ffffff", "线框方块 · 视觉闭环估计"),
             ("#7a8189", "夹爪：示意几何"))
    body = "".join('<div><span class="sw" style="background:%s"></span>%s</div>'
                   % (color, _esc(text)) for color, text in items)
    note = ('<div class="muted" style="font-size:12.5px;margin-top:8px">夹爪无 CAD：法兰→夹持中心 '
            '125 mm、指尖 +15 mm 为实测，主体尺寸与开口为估计。</div>')
    return _card("Legend", "图例", '<div class="legend">%s</div>%s' % (body, note))


SERVO_STATES = {"APPROACH": ("接近", GREEN), "TRACK": ("跟随等待", YELLOW), "RETREAT": ("原路退回", ORANGE)}
SERVO_RESULTS = {"running": ("闭环中", ORANGE), "converged": ("夹取位收敛", GREEN),
                 "error": ("板端异常 · 停在原地", RED), "stopped": ("已停止", RED)}


def _servo_camera_svg(servo):
    """检测框示意（400×240 处理分辨率）：框、实测特征点（框上沿中点）、本帧特征目标。不是实拍画面。"""
    parts = ['<rect x="0" y="0" width="400" height="240" fill="#101316" stroke="#3a414a"/>',
             '<rect x="88" y="0" width="200" height="240" fill="none" stroke="#2b3138" '
             'stroke-dasharray="4 4"/>']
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
    return ('<svg viewBox="0 0 400 240" style="width:100%%;max-width:400px;display:block;'
            'margin:6px 0">%s</svg>' % "".join(parts))


def servo_card(servo, now=None):
    if servo is None:
        return _card("Servo", "视觉闭环", '<span class="muted">本次任务尚未进入视觉闭环</span>')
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
    return _card("Servo", "视觉闭环", '<div class="grid">%s</div><div class="kv">%s</div>%s%s' % (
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
    parts = ['<rect x="0" y="0" width="400" height="240" fill="#101316" stroke="#3a414a"/>']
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
    return ('<svg viewBox="0 0 400 240" style="width:100%%;max-width:400px;display:block;'
            'margin:6px 0">%s</svg>' % "".join(parts))


def track_card(track, now=None):
    """视觉伺服两种模式共用的板端跟踪卡片；模式用颜色与标题区分。只转述板端事件，数据年龄随时间增长。"""
    if track is None:
        return _card("Tracking", "板端跟踪", '<span class="muted">尚未进入板端跟踪</span>')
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
    banner = ('<div style="font-size:16px;font-weight:700;color:%s;margin-bottom:6px">%s</div>'
              % (mode[1], _esc(mode[0])))
    note = ('<div class="muted" style="font-size:12.5px">实际距离 = 目标留距 + 方块在接近方向上的误差，由方块边长 25 mm '
            '与相机内参按框宽算深度（物理量，不是像素）。3D 线框方块 = 视觉估计位置；幽灵臂 = 板端已下发的目标。</div>')
    return _card("Tracking", "板端跟踪", '%s<div class="grid">%s</div><div class="kv">%s</div>%s%s' % (
        banner, "".join(tiles), body, _track_camera_svg(track), note))


def task_card(task):
    if task is None:
        return _card("Task", "任务", '<span class="muted">尚未运行任务</span>')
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
    body = ('<div style="font-size:16px;font-weight:700">%s <span style="color:%s;'
            'font-size:13.5px;margin-left:6px">● %s</span><span class="muted num" '
            'style="float:right;font-size:13px">%.0f s</span></div><ul class="steps">%s</ul>%s'
            % (_esc(task.title), outcome[1], outcome[0], elapsed, "".join(items), message))
    return _card("Task", "任务", body)


def log_view(entries):
    rows = []
    for entry in reversed(entries):
        stamp = time.strftime("%H:%M:%S", time.localtime(entry.time))
        rows.append('<div style="color:%s"><span class="t num">%s</span>%s</div>' % (
            LEVEL_COLORS.get(entry.level, "#c9d1d9"), stamp, _esc(entry.text)))
    return '<div class="wb"><div class="log">%s</div></div>' % "".join(rows)
