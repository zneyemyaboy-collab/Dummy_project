"""工作台右侧面板的 HTML 组件与全局样式（viser 的 add_html 直接渲染这些片段）。

viser 的输入控件统一使用 Mantine 的 CSS 变量取字号，这里在全局放大一档并换用
中文友好的字体；状态卡片、关节表、步骤条使用同一套深色配色。
"""

from __future__ import annotations

import html
import time

from canmv.dummy_interface import JOINT_LIMITS_DEG


ORANGE, BLUE, GREEN, RED, YELLOW, GREY = ("#ed9e33", "#4da3ff", "#3fb950", "#f85149",
                                           "#d29922", "#8b949e")
LEVEL_COLORS = {"error": RED, "warning": YELLOW, "success": GREEN, "info": "#c9d1d9"}
NEAR_LIMIT_DEG = 5.0

STYLE = """
<style>
:root, :root:root {
  --mantine-font-size-xs: 14px !important;
  --mantine-font-size-sm: 15px !important;
  --mantine-font-size-md: 16px !important;
  --mantine-font-family: "Microsoft YaHei UI", "Microsoft YaHei", "PingFang SC",
      "Segoe UI", system-ui, sans-serif !important;
  --mantine-font-family-monospace: "JetBrains Mono", "Cascadia Mono", Consolas, monospace !important;
}
.wb { font-family: var(--mantine-font-family); font-size: 14px; color: #e6e9ec;
      line-height: 1.45; }
.wb .mono { font-family: var(--mantine-font-family-monospace); font-variant-numeric: tabular-nums; }
.wb .muted { color: #8b949e; }
.wb .card { background: #23282e; border: 1px solid #30363d; border-radius: 8px;
            padding: 10px 12px; margin: 2px 0 10px 0; }
.wb .title { font-size: 12px; letter-spacing: .08em; color: #8b949e; margin-bottom: 6px;
             text-transform: uppercase; }
.wb .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
.wb .tile { background: #1b1f24; border-radius: 6px; padding: 6px 8px;
            border-left: 3px solid #484f58; }
.wb .tile .k { font-size: 12px; color: #8b949e; }
.wb .tile .v { font-size: 14px; font-weight: 600; white-space: nowrap; overflow: hidden;
               text-overflow: ellipsis; }
.wb .dot { display: inline-block; width: 8px; height: 8px; border-radius: 50%;
           margin-right: 6px; vertical-align: 1px; }
.wb .alert { margin-top: 8px; padding: 6px 8px; border-radius: 6px; font-size: 13px;
             background: rgba(248,81,73,.12); border: 1px solid rgba(248,81,73,.35); color: #ffb3ad; }
.wb table { width: 100%; border-collapse: collapse; }
.wb td { padding: 4px 2px; font-size: 14px; }
.wb td.j { font-weight: 700; width: 28px; color: #c9d1d9; }
.wb td.n { text-align: right; width: 64px; }
.wb .bar { position: relative; height: 8px; background: #161b22; border-radius: 4px;
           border: 1px solid #30363d; }
.wb .bar .zero { position: absolute; top: -2px; bottom: -2px; width: 1px; background: #484f58; }
.wb .bar .act { position: absolute; top: -3px; width: 4px; height: 12px; margin-left: -2px;
                border-radius: 2px; background: #ed9e33; }
.wb .bar .tgt { position: absolute; top: -4px; width: 2px; height: 14px; margin-left: -1px;
                background: #4da3ff; }
.wb .kv { display: grid; grid-template-columns: 76px 1fr; row-gap: 4px; }
.wb .kv .k { color: #8b949e; font-size: 13px; }
.wb .steps { list-style: none; padding: 0; margin: 4px 0 0 0; }
.wb .steps li { position: relative; padding: 0 0 10px 26px; font-size: 14px; }
.wb .steps li:before { content: ""; position: absolute; left: 7px; top: 18px; bottom: -2px;
                       width: 2px; background: #30363d; }
.wb .steps li:last-child:before { display: none; }
.wb .steps .ic { position: absolute; left: 0; top: 2px; width: 16px; height: 16px;
                 border-radius: 50%; border: 2px solid #484f58; box-sizing: border-box; }
.wb .steps .done .ic { background: #3fb950; border-color: #3fb950; }
.wb .steps .run .ic { border-color: #ed9e33; box-shadow: 0 0 0 3px rgba(237,158,51,.25); }
.wb .steps .fail .ic { background: #f85149; border-color: #f85149; }
.wb .steps .done { color: #c9d1d9; } .wb .steps .todo { color: #6e7681; }
.wb .log { font-family: var(--mantine-font-family-monospace); font-size: 13px;
           line-height: 1.5; max-height: 68vh; overflow: auto; white-space: pre-wrap; }
.wb .log .t { color: #6e7681; margin-right: 6px; }
</style>
"""


def _esc(text):
    return html.escape(str(text))


def _tile(label, value, color):
    return ('<div class="tile" style="border-left-color:%s"><div class="k">%s</div>'
            '<div class="v"><span class="dot" style="background:%s"></span>%s</div></div>'
            % (color, _esc(label), color, _esc(value)))


def _state(ok, good, bad, unknown="未知"):
    if ok is None:
        return unknown, GREY
    return (good, GREEN) if ok else (bad, RED)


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
        _tile("夹爪", snap.gripper_state or "—", GREY),
        _tile("视觉", snap.vision_state or "—",
              GREEN if snap.vision_state == "RUNNING" else GREY),
    ]
    messages = list(warnings) + ([snap.last_error] if snap.last_error else [])
    alert = "".join('<div class="alert">%s</div>' % _esc(text) for text in messages)
    return ('<div class="wb"><div class="card"><div class="title">系统状态</div>'
            '<div class="grid">%s</div>%s</div></div>' % ("".join(tiles), alert))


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
            '<tr><td class="j">J%d</td><td><div class="bar">%s</div></td>'
            '<td class="n mono" style="color:%s">%.2f°</td>'
            '<td class="n mono" style="color:%s">%s</td></tr>' % (
                index + 1, marks, YELLOW if near else "#e6e9ec", value,
                BLUE if abs(delta) > 0.3 else "#6e7681",
                ("%+.1f" % delta) if abs(delta) > 0.3 else "—"))
    return ('<div class="wb"><div class="card"><div class="title">关节 · 实际 '
            '<span style="color:%s">■</span> 目标 <span style="color:%s">■</span></div>'
            '<table>%s</table></div></div>' % (ORANGE, BLUE, "".join(rows)))


def _xyz(values):
    return " ".join("%7.1f" % v for v in values)


def tcp_card(summary, appearance_title=""):
    board = summary["gripper_board_mm"]
    rows = [("法兰 XYZ", _xyz(summary["flange_mm"]) + " mm"),
            ("法兰 ABC", _xyz(summary["abc_deg"]) + " °"),
            ("夹爪中心", _xyz(summary["gripper_mm"]) + " mm")]
    if board is not None:
        rows.append(("纸面坐标", _xyz(board) + " mm"))
    body = "".join('<div class="k">%s</div><div class="mono">%s</div>' % (_esc(k), _esc(v))
                   for k, v in rows)
    return ('<div class="wb"><div class="card"><div class="title">末端位姿 · Base 坐标系</div>'
            '<div class="kv">%s</div></div></div>' % body)


def task_card(task):
    if task is None:
        return ('<div class="wb"><div class="card"><div class="title">任务</div>'
                '<span class="muted">尚未运行任务</span></div></div>')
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
    for code, title in task.stages:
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
    return ('<div class="wb"><div class="card"><div class="title">任务</div>'
            '<div style="font-size:15px;font-weight:600">%s <span style="color:%s;'
            'font-size:13px;margin-left:6px">● %s</span><span class="muted mono" '
            'style="float:right;font-size:12px">%.0f s</span></div><ul class="steps">%s</ul>%s'
            '</div></div>' % (_esc(task.title), outcome[1], outcome[0], elapsed,
                              "".join(items), message))


def log_view(entries):
    rows = []
    for entry in reversed(entries):
        stamp = time.strftime("%H:%M:%S", time.localtime(entry.time))
        rows.append('<div style="color:%s"><span class="t">%s</span>%s</div>' % (
            LEVEL_COLORS.get(entry.level, "#c9d1d9"), stamp, _esc(entry.text)))
    return '<div class="wb"><div class="log">%s</div></div>' % "".join(rows)
