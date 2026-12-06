#!/usr/bin/env python3
"""视觉伺服跟踪（10-23 原型）：手持方块在相机前移动，机械臂流式跟随，方块静止后夹爪中心收敛到方块上。

    .venv-workbench/Scripts/python.exe tools/servo/track_servo.py --plan-only                  # 只做检查，不动臂
    .venv-workbench/Scripts/python.exe tools/servo/track_servo.py --simulate                   # 电脑端仿真 + LCD 界面预览
    .venv-workbench/Scripts/python.exe tools/servo/track_servo.py --color BLUE --execute I_UNDERSTAND_MOTION

与 approach_servo（夹取位修正）的区别：approach_servo 沿规划路径“下发 → 等到位 → 停 dwell → 取帧”，约 0.7 s 一帧，
只修 ±10 mm；这里不规划路径、不等到位，板端每帧“取帧 → 检测 → 读关节 → 算 → 下发 move_j”（固件新目标立即覆盖旧目标），
约 15 Hz（10-24 起走主控流式接口，约 33 Hz），跟随范围由关节窗口、关节限位与离桌 / 底座安全检查决定。

控制量与测量（全部在板端，眼在手）：
* 控制关节可选（--joints）：默认 J1～J3 + J5，J4、J6 保持起点值。3 个误差方程、4 个关节：加权阻尼最小二乘带首选步，
  J5 平时被拉回起点角，J2/J3 靠近限位时任务自然转给 J5（相机俯仰，方块抬高、靠近底座时还看得到、够得着）。
  10-23 版只动 J1～J3（--joints 123）：相机固定朝前下约 55°，方块一抬高 J2/J3 就顶限位。
  J4 在起点处每度只让方块在相机里移约 0.6 mm（J5 约 4.5 mm），仿真加不加结果一样，默认不放；J6 只转夹爪、不动相机。
* 方块框 → 相机系三维点 P：深度 Z = fx·边长/框宽，(u, v) 取左右沿中点与上沿（与 approach_servo 同口径，
  近距离方块下部会出画面）。P 只是特征 (u, v, 框宽) 的三维参数化：目标 P* 用同一公式由参考帧算出，
  P = P* 与特征重合等价，标定误差只影响动态，不影响收敛点。
* 方块在底座系的位置 X = 相机位姿(拍照时刻的关节) · P；拍照时刻的关节按读数时间插值，图像比关节滞后 img_lag_ms。
* 控制在“已下发的目标关节 q_cmd”上算：按模型预测 q_cmd 下方块在相机里的位置 P(q_cmd)，误差 P(q_cmd) − P*(d)，
  阻尼最小二乘 Δq = −λ (JᵀJ + μ²I)⁻¹ Jᵀ e，J = ∂P/∂q（J1～J3 解析雅可比）。在途指令已计入 q_cmd，
  不会因为图像延迟反复叠加修正（approach_servo 的增益只能 0.08～0.5 就是因为没有这一步）。
* 目标 P*(d) = P*_夹取 + d·a：a = 夹爪接近方向（工具 z）在相机系下，d = 夹爪离方块的“留距”。
  方块在动：d 退回 standoff_far_mm（远一点视野大、手指离手远）；方块静止且误差小：d 以 close_speed 收到 standoff_final_mm。

安全（板端每次下发前）：单次步长 ≤ max_step_deg、领先实测 ≤ max_lead_deg（循环停了臂最多再走这么多）、
相对起点的关节窗口、固件限位留余量、retreat_safety.check_pose 全包络离桌余量（与抓取同一包络与余量）、
夹爪中心离桌 ≥ min_height_mm、肘部 / 腕心离桌余量、肩部以下离底座立柱的距离；工作区 paper 另限纸面坐标盒。
不过就把这一步减半重试，都不过就原地保持（limit）。工作区 free（默认）不限纸面：桌面按纸面平面外推，
纸面以外离桌高度再与“过纸面最高角的水平面”取保守值。
夹爪全程不发指令（须事先张开）。丢失：短时沿用最后位置，超过 lost_hold_ms 原地保持并退回远留距，
超过 lost_end_ms 结束。电脑端 Ctrl-C：给板子发 \\x03，板端循环收到 KeyboardInterrupt 后停在原地返回 stopped。
结束后电脑端规划回起点路线（直线，或分两段）、逐段检查扫掠路径、以 10°/s 回起点。

LCD：与 approach_servo 同一套伺服界面（servo_hud）——借用普通视觉的相机、OSD 叠画。界面只在每帧下发之后画
（动画层约 5 ms、每 80 ms 一次；文字层约 12 ms、每 hud_info_ms 一次），不等界面取帧。
"""

from __future__ import annotations

import argparse
import ast
import json
import math
import re
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp.grasp_planner import GraspPreflightError, load_board_transform  # noqa: E402
from tools.servo import approach_servo as ap  # noqa: E402

OUT = ROOT / "build" / "servo_track"
TOOL = [0.0, 0.0, 125.0]
CUBE_MM = 25.0
IMAGE_W, IMAGE_H = 400, 240
DETECTION_ROI = [0, 8, 400, 232]          # 与板端 config.DETECTION_ROI 一致（顶部 8 行不检测）
LEVEL_STEP_MM = 5.0                       # 界面“步”= 留距每 5 mm 一档（准星画在当前档的目标特征上）
START_TOLERANCE_DEG = 0.5
# 方块框中心到夹爪中心：参考帧是夹取高度 28 mm、方块放在纸上时拍的，收敛时方块中心在夹爪中心下方约 15 mm（两指夹上半截）
PAPER_BOX_MM = (-30.0, -30.0, 215.0, 250.0)   # 夹爪中心允许的纸面 xy 范围（纸面约 182×220 mm，四周放宽 30 mm）

# 10-23 仿真定的默认值（tests/test_track_servo.py；关节动态按 10-18 可行性实测估：指令后约 80 ms 开始动、连续下发滞后约
# 115 ms）。控制在已下发目标上算，增益可以接近 1；前馈 lead_ms 补回路延迟（图像 45 + 处理约 60 + 关节约 120 ms）。
# 领先实测 max_lead_deg 是“循环停了臂最多再走多少”，5° 在 J1 半径约 250 mm 处约 22 mm。
TRACK_DEFAULTS = {
    "gain": .8, "damping": .3, "max_step_deg": 3.0, "max_lead_deg": 5.0,
    # 参与控制的关节（0 起）。10-24 起默认放开 J5（相机俯仰）：腕部锁死时相机固定朝前下约 55°，方块一抬高
    # J2/J3 就顶限位、框顶出画面。J4 可选（滚转，起点 J5≈5° 时与 J6 近共轴、主要转画面）；J6 只转夹爪、不动相机，不参与
    "joints": [0, 1, 2, 4],
    # 冗余分配（_tk_wz）：权重越大越少用；腕部每帧以 rest_gain 回起点角；离限位 / 窗口 limit_zone_deg 内加权并推离。
    # 10-24 仿真（4 个随机种子）：J5 权重 2 时过渡中 J5 用得多、之后慢慢回中，相机一直在动，稳态误差 6.3 mm（锁腕 3.8）；
    # 权重 8、回中 0.06：正常位置 3.8 mm 与锁腕相同，方块抬高 100 mm 且靠近底座 80 mm 时 4/4 收敛 2.8 mm（锁腕 0/4）
    "joint_weight": [1.0, 1.0, 1.0, 8.0, 8.0, 1.0], "rest_gain": .06, "limit_zone_deg": 12.0, "limit_push": .05,
    # 工作区：free（默认）= 不限纸面、不设关节转角窗口（10-24 用户要求解除），各关节只受固件限位（再留 limit_margin_deg），
    # 离桌、离底座的防撞检查照常；paper = 10-23 版纸面盒 + ±45° 窗口。360° 不小于任何关节的全行程，即“不限”；J6 不参与
    "workspace": "free",
    "window_deg": [360.0, 360.0, 360.0, 360.0, 360.0, 0.0], "limit_margin_deg": 1.0,
    "min_height_mm": 60.0, "max_height_mm": 400.0, "paper_box_mm": None,
    # free 工作区另加：肘部、腕心离桌 ≥ link_clear_mm；肩部以下（底座系 z < base_top_mm）夹爪中心、腕心离 J1 轴
    # ≥ base_radius_mm（底座立柱；起点夹爪中心离轴约 200～260 mm、腕心在肩部上方）
    "link_clear_mm": 40.0, "base_radius_mm": 110.0, "base_top_mm": 160.0,
    "standoff_far_mm": 60.0, "standoff_final_mm": 0.0, "close_speed_mm_s": 20.0, "retract_speed_mm_s": 80.0,
    "move_speed_mm_s": 25.0, "move_dev_mm": 5.0, "still_speed_mm_s": 12.0, "fast_speed_mm_s": 250.0, "speed_window_ms": 300,
    "still_window_ms": 700,
    "stable_ms": 600, "gate_mm": 8.0,
    # 留距 ≤ near_mm 时逼近门限收紧到 gate_near_mm（-1 = 不收紧，命令行默认）。模式 A 一路收到留距 0（两指跨过方块）
    "near_mm": -1.0, "gate_near_mm": 3.0,
    # 平面深度（模式 A：方块平放纸面）：框中心的视线与“离纸 plane_mm 的平面”求交得到方块点，不靠框宽 / 像素数，
    # 方块转动、斜看（J1 偏转时框变宽 10～15%、深度偏近、仿真停在离纸 31～40 mm）都不影响；参考目标按拍参考帧时的
    # 关节用同一规则算。None = 关（手持跟踪用框宽 / 面积）
    "plane_mm": None,
    # 控制误差沿接近方向（工具 z）的分量限幅（mm；None = 不限）。远处方块一开始深度差 100 mm 以上，按同一增益修正时
    # 臂直冲向前、方块从画面下沿出去丢失（10-24 仿真 2/6/7/8 号格）；限幅后横向 / 上下先对准、接近方向匀速推进
    "max_axial_mm": None,
    # 自适应速度（10-24 用户要求“随物块快慢改变速度、快速收敛、灵活机动”）：每帧关节速度上限
    # v = clamp(vmin + k_spd·方块速度(mm/s) + k_err·误差(mm), vmin, vmax)（°/s），升得快、降得慢（时间常数 1/3 s）；
    # 主控流式速度上限设为 vmax。方块慢 / 静止时低速平稳，快时放开。adapt_vmax = None 关（按固定上限）
    "adapt_vmax": None, "adapt_vmin": 5.0, "adapt_k_spd": .25, "adapt_k_err": .5,
    # J6 跟随实测（流式）：J6 只转夹爪、不影响相机，直驱（减速比 1）保持力小，其他关节快速运动时会被甩开 9～24°。
    # 1.2.1 让指令跟随实测仍保护停机（指令慢一拍、离主控参考超过 5° 被拒）。10-24 晚改固件：J6 偏差上限单独 40°、
    # 上报的跟踪偏差只算 J1～J5（Core-STM32F4-fw_stream_j6_20261024.bin），J6 改回按起点角保持（False）。
    # 旧固件（J6 也按 8°）下两种设置都会因 J6 被甩开停机
    "free_j6": False,
    # 误差死区：像素误差 ≤ deadband_px 且框宽相对差 ≤ tol_w 时不发新目标（流式模式照常发保持包），
    # 方块微小抖动不让臂来回动。0 = 关（命令行默认，与 10-24 实机一致）；上位机两种模式默认 1 px（≤ tol_px）
    "deadband_px": 0.0,
    "lead_ms": 200, "img_lag_ms": 45, "joint_wait_ms": 5,
    # 收敛判据：像素 ≤ tol_px 且等效框宽相对差 ≤ tol_w（夹取距离约 145 mm 时 2.5% ≈ 深度 3.6 mm）
    "tol_px": 2.0, "tol_w": .025, "settle": 5, "size_jump": .3, "kappa_alpha": .1,
    "lost_hold_ms": 300, "lost_timeout_ms": 2500, "lost_end_ms": 8000, "search_timeout_ms": 30000,
    "duration_s": 60.0, "stop_on_center": False, "emit_every": 3, "max_iters": 20000, "hud_info_ms": 500,
    # 下发方式：stream = 主控流式接口（10-24 流式固件，dummy_stream）；movej = 原来的点位 move_j（基线固件）。
    # 看门狗要大于最慢一帧（取帧 + 检测 + 界面文字层，10-24 前文字层约 180 ms、之后约 12 ms），300 ms 留够余量；
    # 速度 / 加速度上限由主控参考轨迹执行（点位模式实际只有指令的 72%、加速度档 5%）。
    "io": "stream", "stream_timeout_ms": 300, "stream_max_vel": 20.0, "stream_max_acc": 80.0, "stream_ff": 1.0,
    "stream_history": 256,
    # 一帧里离上次交换超过这么久就先补一包保持（10-24 实机：最慢一帧 310 ms > 看门狗 300 ms → 停机）
    "stream_keepalive_ms": 120,
}
# 工作区预设（覆盖 TRACK_DEFAULTS，再被调用方参数覆盖）
WORKSPACES = {
    "free": {},
    "paper": {"window_deg": [45.0, 45.0, 45.0, 30.0, 30.0, 0.0], "paper_box_mm": list(PAPER_BOX_MM),
              "max_height_mm": 260.0},
}
MOUNT_STEP_DEG = 5.0                      # 相机安装随 J5 打表的步长（板端线性插值，误差 < 0.01 mm）
# 流式模式下目标离主控参考超过 5° 会被拒收；参考在实测与已下发目标之间，领先实测上限收到 4°
STREAM_MAX_LEAD_DEG = 4.0
# 流式模式的图像滞后：帧取回时刻 → 关节等效时刻，按主控时间戳实测（10-24 stream_bench camlag：
# J1 正弦 ±2°、30 帧/秒、180/180 检出，31 ms 处横向残差最小 0.35 px；0 / 60 ms 时 1.48 / 1.37 px）
STREAM_IMG_LAG_MS = 31

TRACK = r'''
# ======== 视觉伺服跟踪（10-23 原型，tools/servo/track_servo.py）========
# 参数 p 由电脑端生成：K=(fx,fy,cx,cy)、r5c/t5c（相机在 J6 前腕部坐标系里的位姿）、pg（夹取时方块在相机系的位置）、
# a（夹爪接近方向在相机系）、levels（各档留距）、安全参数（board、profile、高度、纸面盒、关节窗口）。
_TK_HOME = (0.0, -1.5707963267948966, 1.5707963267948966, 0.0, 0.0, 0.0)
_TK_ALPHA = (-1.5707963267948966, 0.0, 1.5707963267948966, -1.5707963267948966, 1.5707963267948966, 0.0)
_TK_D2R = 0.017453292519943295

def _tk_mm(a, b):
    return [[a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3)] for i in range(3)]

def _tk_mv(a, v):
    return [a[i][0] * v[0] + a[i][1] * v[1] + a[i][2] * v[2] for i in range(3)]

def _tk_tv(a, v):
    return [a[0][i] * v[0] + a[1][i] * v[1] + a[2][i] * v[2] for i in range(3)]

def _tk_add(a, b, s=1.0):
    return [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]]

def _tk_cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

def _tk_norm(v):
    return (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) ** .5

def _tk_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

def _tk_fk(q):
    # 与 dummy_kinematics.forward_kinematics 同一 DH：返回 (J6 前腕部姿态 R5, 法兰位置, J1～J5 的 (轴向, 轴上一点))。
    # 轴上一点依次是底座原点、肩部 o1、肘部 o2、腕心 w、腕心 w（J4、J5 轴都过腕心）：安全检查也用这几个点
    import math
    c = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    cum = []
    for i in range(5):
        th = q[i] * _TK_D2R + _TK_HOME[i]
        cq, sq = math.cos(th), math.sin(th)
        ca, sa = math.cos(_TK_ALPHA[i]), math.sin(_TK_ALPHA[i])
        c = _tk_mm(c, [[cq, -ca * sq, sa * sq], [sq, ca * cq, -sa * cq], [0.0, sa, ca]])
        cum.append(c)
    o1 = _tk_mv(cum[0], [35.0, -109.0, 0.0])
    o2 = _tk_add(o1, _tk_mv(cum[1], [146.0, 0.0, 0.0]))
    w = _tk_add(o2, _tk_mv(cum[2], [-52.0, 0.0, 115.0]))
    z5 = [cum[4][0][2], cum[4][1][2], cum[4][2][2]]          # J6 绕自身 z 转：工具 z = J6 前腕部 z
    flange = _tk_add(w, z5, 72.0)
    axes = (([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]), ([cum[0][0][2], cum[0][1][2], cum[0][2][2]], o1),
            ([cum[1][0][2], cum[1][1][2], cum[1][2][2]], o2), ([cum[2][0][2], cum[2][1][2], cum[2][2][2]], w),
            ([cum[3][0][2], cum[3][1][2], cum[3][2][2]], w))
    return cum[4], flange, axes

def _tk_mount(p, j5):
    # 相机在 J6 前腕部坐标系里的位姿随 J5 线性变化（标定模型 camera_transform 的斜率项，每 50° 约转 2.8°、移 5 mm）：
    # 电脑端按 J5 每 step 度打表，这里线性插值；J5 不参与控制时表里只有起点一项
    m = p['mount']
    r, t = m['r'], m['t']
    if len(r) == 1:
        return r[0], t[0]
    i, f = _tk_mix(m, j5)
    a, b = r[i], r[i + 1]
    return ([[a[j][k] + f * (b[j][k] - a[j][k]) for k in range(3)] for j in range(3)],
            _tk_add(t[i], _tk_add(t[i + 1], t[i], -1.0), f))

def _tk_mix(m, j5):
    f = (j5 - m['j0']) / m['step']
    i = min(len(m['r']) - 2, max(0, int(f // 1)))
    return i, min(1.0, max(0.0, f - i))

def _tk_cam(p, q):
    r5, o, axes = _tk_fk(q)
    r5c, t5c = _tk_mount(p, q[4])
    return _tk_mm(r5, r5c), _tk_add(o, _tk_mv(r5, t5c)), axes, r5, o

def _tk_point(p, box, mem):
    # 方块框 (x, y, w, h, 像素数) → 相机系三维点（特征的三维参数化，见模块说明）。mem：跨帧记忆（宽高比、面积/框宽深度比）
    # (u, v) = 框中心；下沿出画面（近距离常见）时按记住的宽高比补回中心。
    # 深度 Z = κ·fx·边长/框宽：每帧用框宽（10-23 实机夹住静止方块：框宽波动 ±0.6%，色块像素数波动到 12%）；
    # κ 由面积慢慢学（有参考像素数时 √(参考像素/像素)·Z_ref 与框宽深度之比，指数平均 kappa_alpha）：
    # 方块转动时轮廓变大、框宽深度偏近（45° 时 33%），面积只差约 8%，κ 把这部分修回来；没有面积参考时 κ = 1。
    k = p['K']
    x, y, w, h = box[0], box[1], box[2], box[3]
    bottom = y + h >= p['img_h'] - 2
    if bottom:
        h = w * mem.get('rho', p['aspect'])
    else:
        mem['rho'] = .8 * mem.get('rho', p['aspect']) + .2 * h / w
    zw = k[0] * p['cube_mm'] / w
    ref = p.get('ref_pixels')
    if ref and len(box) > 4 and box[4] and not bottom and not mem.get('clipped'):
        r = p['z_ref'] * (ref / box[4]) ** .5 / zw
        r = min(1.4, max(.7, r))
        a = p.get('kappa_alpha', .1)
        mem['kappa'] = r if 'kappa' not in mem else (1 - a) * mem['kappa'] + a * r
    z = zw * mem.get('kappa', 1.0)
    return [z * (x + w / 2.0 - k[2]) / k[0], z * (y + h / 2.0 - k[3]) / k[1], z]

def _tk_feat(p, P):
    # 相机系点 → (u, v, 等效框宽)：界面误差与收敛判据用
    k = p['K']
    return [k[2] + k[0] * P[0] / P[2], k[3] + k[1] * P[1] / P[2], k[0] * p['cube_mm'] / P[2]]

def _tk_target(p, d, j5=None):
    # 留距 d 时方块在相机系的目标位置。“方块在两指正中”的关系固定在腕部坐标系里（参考帧拍摄时的 J5 下换算），
    # 相机安装随 J5 微变，所以相机系里的目标也随 J5 变（表里每项的 pg、a；J5 不参与控制时就是起点那一项）
    m = p['mount']
    if j5 is None or len(m['r']) == 1:
        return _tk_add(p['pg'], p['a'], d)
    i, f = _tk_mix(m, j5)
    pg = _tk_add(m['pg'][i], _tk_add(m['pg'][i + 1], m['pg'][i], -1.0), f)
    a = _tk_add(m['a'][i], _tk_add(m['a'][i + 1], m['a'][i], -1.0), f)
    return _tk_add(pg, a, d)

def _tk_level(p, d):
    lv = p['levels']
    best = 0
    for i in range(len(lv)):
        if abs(lv[i] - d) < abs(lv[best] - d):
            best = i
    return best

def _tk_inv3(m):
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-12:
        return None
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]

def _tk_jac(rc, axes, X, idx=(0, 1, 2)):
    # 底座系固定点 X 在相机系的坐标对关节 idx（每度）的导数：绕关节轴转动 → 相对运动 −ω×(X − 轴上一点)。返回 3×len(idx)
    cols = []
    for k in idx:
        z, o = axes[k]
        cols.append([-_TK_D2R * v for v in _tk_tv(rc, _tk_cross(z, _tk_add(X, o, -1.0)))])
    return [[cols[j][i] for j in range(len(idx))] for i in range(3)]

def _tk_jac_q(p, q, X, idx, d=0.0):
    # 控制用雅可比（误差 e = P − P*(d, J5) 对关节）：刚体部分 + J5 的相机安装斜率（相机在腕部的位姿随 J5 变，
    # 约占 J5 列的 5%）− 目标随 J5 的变化
    rc, oc, axes, r5, o = _tk_cam(p, q)
    J = _tk_jac(rc, axes, X, idx)
    if 4 in idx and len(p['mount']['r']) > 1:
        a5, b5 = _tk_mount(p, q[4] - .5), _tk_mount(p, q[4] + .5)
        loc = _tk_tv(r5, _tk_add(X, o, -1.0))
        pa = _tk_tv(a5[0], _tk_add(loc, a5[1], -1.0))
        pb = _tk_tv(b5[0], _tk_add(loc, b5[1], -1.0))
        ta, tb = _tk_target(p, d, q[4] - .5), _tk_target(p, d, q[4] + .5)
        k = list(idx).index(4)
        for i in range(3):
            J[i][k] += pb[i] - pa[i] - (tb[i] - ta[i])
    return J, rc, oc

def _tk_wz(p, q, idx):
    # 冗余分配：各控制关节的权重 w（越大越少用）与首选步 z（°/帧）。
    # 腕部首选回起点角（rest_gain）；任一关节离限位 / 关节窗口不到 limit_zone_deg 时权重按 (zone/距离)² 加大、
    # 首选步把它推离限位——J2/J3 顶到限位附近时，任务自然转给 J5（10-24 实机：方块抬高时 J3 顶 178° 限位、
    # 框顶贴画面上沿，腕部锁死、相机朝前下 55° 看不到高处）
    rs = _tk_rs()
    q0, zone = p['q0'], p['limit_zone_deg']
    w, z = [], []
    for i in idx:
        wi = p['joint_weight'][i]
        zi = p['rest_gain'] * (q0[i] - q[i]) if i >= 3 else 0.0
        lo = max(rs.JOINT_MIN[i] + p['limit_margin_deg'], q0[i] - p['window_deg'][i])
        hi = min(rs.JOINT_MAX[i] - p['limit_margin_deg'], q0[i] + p['window_deg'][i])
        dd = min(q[i] - lo, hi - q[i])
        if dd < zone:
            f = max(.1, dd / zone)
            wi /= f * f
            zi += p['limit_push'] * (zone - dd) * (1.0 if q[i] - lo < hi - q[i] else -1.0)
        w.append(wi)
        z.append(zi)
    return w, z

def _tk_dq(p, J, e, w=None, z=None):
    # 加权阻尼最小二乘、带首选步 z：min |J·Δq + λe|² + μ² Σ wᵢ (Δqᵢ − zᵢ)²
    #   Δq = z + W⁻¹Jᵀ (J W⁻¹ Jᵀ + I)⁻¹ (−λe − J z)，W = μ² diag(w)
    # w 全 1、z = 0 时就是原来的 (JᵀJ + μ²I)⁻¹Jᵀ(−λe)（锁腕时与 10-23 版完全一致）。只解 3×3
    n = len(J[0])
    mu2 = p['damping'] ** 2
    w = w or [1.0] * n
    z = z or [0.0] * n
    s = [1.0 / (mu2 * w[k]) for k in range(n)]
    M = [[sum(J[i][k] * s[k] * J[j][k] for k in range(n)) + (1.0 if i == j else 0.0) for j in range(3)]
         for i in range(3)]
    inv = _tk_inv3(M)
    if inv is None:
        return None
    r = [-p['gain'] * e[i] - sum(J[i][k] * z[k] for k in range(n)) for i in range(3)]
    y = _tk_mv(inv, r)
    return [z[k] + s[k] * (J[0][k] * y[0] + J[1][k] * y[1] + J[2][k] * y[2]) for k in range(n)]

def _tk_rs():
    try:
        import retreat_safety
    except ImportError:
        from canmv import retreat_safety
    return retreat_safety

def _tk_check(p, q, q_from):
    # 返回 None = 可以下发；否则原因代码
    # 工作区（p['workspace']）：paper = 夹爪中心限在纸面盒内（10-23 版）；free = 不限纸面，桌面按纸面平面外推，
    # 纸面以外离桌高度另按“过纸面最高角的水平面”取保守值（纸面相对底座倾斜约 4.5°，外推到底座附近会把桌面估低约 30 mm）
    rs = _tk_rs()
    q0 = p['q0']
    for i in range(6):
        if abs(q[i] - q0[i]) > p['window_deg'][i] + 1e-9:
            return 'window'
        if q[i] < rs.JOINT_MIN[i] + p['limit_margin_deg'] or q[i] > rs.JOINT_MAX[i] - p['limit_margin_deg']:
            return 'joint'
    r5, o, axes = _tk_fk(q)
    grip = _tk_add(o, [r5[0][2], r5[1][2], r5[2][2]], p['tool_mm'])
    box = p['paper_box_mm']
    hs = []
    for pt in (grip, axes[3][1], axes[2][1]):            # 夹爪中心、腕心、肘部
        b = rs.point_board(p['board'], pt)
        h = -b[2]
        if b[0] < p['table_box_mm'][0] or b[0] > p['table_box_mm'][2] or \
                b[1] < p['table_box_mm'][1] or b[1] > p['table_box_mm'][3]:
            h = min(h, pt[2] - p['table_z_mm'])
        hs.append((h, b))
    h, b = hs[0]
    if h < p['min_height_mm'] or h > p['max_height_mm']:
        return 'height'
    if box is not None and (b[0] < box[0] or b[0] > box[2] or b[1] < box[1] or b[1] > box[3]):
        return 'area'
    if min(hs[1][0], hs[2][0]) < p['link_clear_mm']:
        return 'link'
    # 底座立柱：夹爪中心、腕心在肩部以下时离 J1 轴不得小于 base_radius_mm（放开窗口后夹爪可以绕到底座旁边）
    for pt in (grip, axes[3][1]):
        if pt[2] < p['base_top_mm'] and (pt[0] * pt[0] + pt[1] * pt[1]) ** .5 < p['base_radius_mm']:
            return 'base'
    try:
        r = rs.check_pose(q, p['board'], p['profile'], rs.segment_sampling_margin(q_from, q, p['profile'], 1))
    except ValueError:
        return 'joint'
    if not r['safe']:
        return 'clearance'
    return None

def _tk_speed(hist, now, window):
    # 方块底座系速度（mm/s）：时间窗内最小二乘斜率
    pts = [h for h in hist if now - h[0] <= window]
    n = len(pts)
    if n < 3 or pts[-1][0] - pts[0][0] < 1:
        return [0.0, 0.0, 0.0]
    tm = sum(h[0] for h in pts) / n
    den = sum((h[0] - tm) ** 2 for h in pts)
    v = []
    for i in range(3):
        xm = sum(h[1][i] for h in pts) / n
        v.append(1000.0 * sum((h[0] - tm) * (h[1][i] - xm) for h in pts) / den)
    return v

def _tk_r(v, n=2):
    return None if v is None else [round(x, n) for x in v]

def _tk_moving(p, speed, X, anchor, over, near):
    # 方块是否在动（要退回）。速度超过 move_speed 是必要条件；已逼近（near）时还要确认：离对准时的方块位置
    # （anchor，静止 / 慢速时的平滑位置）偏了 move_dev_mm 以上，或连续两帧超速。
    # 10-23 第 5 次实机 12.6 s：方块只变了约 2.6 mm，短窗口速度估计却跳到 40 mm/s，误退了一次
    if speed <= p['move_speed_mm_s']:
        return False
    if not near or anchor is None or over >= 2:
        return True
    return _tk_norm(_tk_add(X, anchor, -1.0)) > p['move_dev_mm']

def _tk_errors(p, P, d, j5=None):
    # 方块相对当前留距目标的误差：像素 (du, dv, 框宽相对差)、相机系 mm、界面用的 (接近, 横向) mm
    tg = _tk_target(p, d, j5)
    ft = _tk_feat(p, tg)
    fm = _tk_feat(p, P)
    e_mm = _tk_add(P, tg, -1.0)
    return ([fm[0] - ft[0], fm[1] - ft[1], fm[2] / ft[2] - 1.0], e_mm,
            [round(_tk_dot(e_mm, p['a']), 1), round(_tk_dot(e_mm, p['lat']), 1)])

def _tk_servo(p, io):
    q0 = list(p['q0'])
    ctl = list(p['joints'])             # 参与控制的关节（0 起）：默认 J1、J2、J3、J5，其余保持起点值
    q_cmd = list(io.joints())
    t0 = io.now()
    d = p['standoff_far_mm']
    state, why, val = 'SEARCH', 'search', None
    X, V, Vs, hist = None, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], []
    seen_t, still_since, good, wf, jumps, mem = None, None, 0, None, 0, {}
    anchor, over = None, 0
    centered_t, status, iters, last_why = None, None, 0, None
    limits, misses, edges, sizes = 0, 0, 0, 0
    max_lead, last_t, hz, now, lock_t = 0.0, None, None, 0, None
    vgov, vgov_max = None, 0.0                  # 自适应速度上限（°/s）与本轮最大值
    # 流式模式：慢帧中途补保持包（keepalive）；各环节最长耗时 ms（取帧、读关节、计算、下发、界面）
    ka = io.keepalive if hasattr(io, 'keepalive') else None
    slow = [0, 0, 0, 0, 0]
    e_px, e_mm, off, box, tail = None, None, None, None, []
    # 上位机暂停（串口发 'P'，'R' 继续）：照常取帧、估计方块位置、发保持包，只是不发新目标；暂停时间不计入时长
    paused = False
    cmd = io.cmd if hasattr(io, 'cmd') else None
    while status is None:
        iters += 1
        now = io.now() - t0
        dt = 0.0 if last_t is None else (now - last_t) / 1000.0
        if last_t is not None and now > last_t:
            hz = 1000.0 / (now - last_t) if hz is None else .8 * hz + 200.0 / (now - last_t)
        if paused and lock_t is not None:
            lock_t += int(dt * 1000)
        last_t = now
        c = cmd() if cmd is not None else None
        if c == 'P':
            paused = True
        elif c == 'R':
            paused = False
        c0 = io.now()
        hit = io.sense()
        if ka is not None:
            ka()
        c1 = io.now()
        qm = io.joints()
        c2 = io.now()
        why, val, valid, P = None, None, False, None
        fault = io.fault() if hasattr(io, 'fault') else None
        if fault is not None:
            # 流式模式：主控自己停下并锁存（指令超时 / 电机回包过旧 / 跟踪偏差过大），不再下发
            status, why, val = 'halted', 'halted', fault
            ev = {'t': now, 'k': _tk_level(p, d), 's': state, 'q': [round(v, 2) for v in qm], 'box': None,
                  'e': None, 'off': None, 'est': None, 'why': why, 'v': val, 'age': None, 'd': round(d, 1),
                  'spd': 0, 'X': _tk_r(X, 1), 'cmd': [round(v, 2) for v in q_cmd], 'fb': None}
            io.show(ev, qm)
            io.emit(ev)
            break
        if hit is not None:
            x, y, w, h = hit[0], hit[1], hit[2], hit[3]
            clip_l, clip_r = x <= 0, x + w >= 400
            clip_top = y <= p['roi_top']
            if wf is not None and abs(w - wf) > p['size_jump'] * wf and not (clip_l or clip_r) and jumps < 5:
                # 框宽突变（手遮挡、与同色物体合并）：不用这帧的深度，防止“看起来变远”就往前顶；连续 5 帧都这样才接受
                why, val = 'size', round(w / wf, 2)
                sizes += 1
                jumps += 1
            elif clip_l or clip_r or clip_top:
                # 方块到画面边缘：框被截断，深度沿用上次框宽，按截断的那一侧补回中心，跟过去把方块拉回画面
                edges += 1
                if wf is not None and seen_t is not None and now - seen_t < 1000 and not (clip_l and clip_r):
                    bx = x + w - wf if clip_l else x
                    hh = h if not clip_top else wf * mem.get('rho', p['aspect'])
                    by = y + h - hh if clip_top else y
                    mem['clipped'] = True
                    P = _tk_point(p, (bx, by, wf, hh, None), mem)
                    mem['clipped'] = False
                    why, valid = 'edge_follow', True
                else:
                    why = 'edge'
            else:
                P = _tk_point(p, hit, mem)
                valid, jumps = True, 0
                wf = w if wf is None else .5 * wf + .5 * w
            box = [x, y, w, h]
        if valid:
            qi = io.q_at(io.t_frame - p['img_lag_ms'])
            rci, oci = _tk_cam(p, qi)[:2]
            pl = p.get('plane')
            if pl is not None:
                # 视线（相机系 P 方向）与平面 n·X = c 求交，按交点重定 P 的深度
                dv = _tk_mv(rci, P)
                den = pl[0][0] * dv[0] + pl[0][1] * dv[1] + pl[0][2] * dv[2]
                if abs(den) > 1e-9:
                    t = (pl[1] - (pl[0][0] * oci[0] + pl[0][1] * oci[1] + pl[0][2] * oci[2])) / den
                    if .2 < t < 5.0:
                        P = [t * P[0], t * P[1], t * P[2]]
            Xm = _tk_add(oci, _tk_mv(rci, P))
            hist = (hist + [(now, Xm)])[-40:]
            V = _tk_speed(hist, now, p['speed_window_ms'])
            Vs = _tk_speed(hist, now, p['still_window_ms'])
            X, seen_t = Xm, now
            e_px, e_mm, off = _tk_errors(p, P, d, qi[4])
        else:
            e_px, e_mm, off = None, None, None
            if hit is None:
                misses += 1
        speed = _tk_norm(V)
        d_before = d
        if X is None:
            state, why = 'SEARCH', why or 'search'
            if now > p['search_timeout_ms']:
                status, why, val = 'lost', 'lost', now
        elif not valid and now - seen_t > p['lost_hold_ms']:
            # 看不到了：不再追，原地保持；留距没在远档就沿接近方向退回（按最后位置算，离开方块原来所在处）
            V, Vs, good, still_since = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0, None
            if d < p['standoff_far_mm']:
                d = min(p['standoff_far_mm'], d + p['retract_speed_mm_s'] * dt)
                state, why, val = 'RETRACT', 'retract', round(d)
            else:
                state = 'HOLD'
                if now - seen_t > p['lost_timeout_ms']:
                    why, val = 'lost', now - seen_t
                elif why is None:
                    why = 'miss'                    # 本帧有框但被拒（size / edge）时保留原因与数值
            if now - seen_t > p['lost_end_ms']:
                status, why, val = 'lost', 'lost', now - seen_t
        else:
            over = over + 1 if valid and speed > p['move_speed_mm_s'] else (over if not valid else 0)
            moving = _tk_moving(p, speed, X, anchor, over, state in ('CLOSE', 'CENTER') or d < p['standoff_far_mm'])
            if valid and speed <= p['move_speed_mm_s']:
                anchor = list(X) if anchor is None else _tk_add(anchor, _tk_add(X, anchor, -1.0), .2)
            if moving:
                anchor, over = None, 0
                still_since, good = None, 0
                if d < p['standoff_far_mm']:
                    d = min(p['standoff_far_mm'], d + p['retract_speed_mm_s'] * dt)
                    state, why, val = 'RETRACT', 'retract', round(d)
                else:
                    state = 'FOLLOW'
                    if why is None:
                        why, val = ('fast', round(speed)) if speed > p['fast_speed_mm_s'] else ('follow', round(speed))
            else:
                # 回差：> move_speed 才退回；< still_speed 持续 stable_ms 才开始逼近（10-23 实机：手慢慢移动约 25 mm/s
                # 也被当成静止，方块还在动就逼近到了 30 mm）；介于两者之间只跟随、留距不变。
                # 已在逼近 / 对准时只按 move_speed 判：臂自己在动，图像与关节时间对不齐会造出 10～20 mm/s 的假速度。
                # 判静止用 still_window_ms 长窗口的速度：300 ms 窗口里框宽 0.5 px 噪声（深度约 1.7 mm）就给出 6～10 mm/s，
                # 与 12 mm/s 门槛几乎重合（10-24 第四次实机：方块静止时速度估计 5～20 mm/s，逼近反复被打断）
                if (speed > p['move_speed_mm_s'] if state in ('CLOSE', 'CENTER') else
                        _tk_norm(Vs) > p['still_speed_mm_s']):
                    still_since, good = None, 0
                elif still_since is None:
                    still_since = now
                rc, oc = _tk_cam(p, q_cmd)[:2]
                err = _tk_add(_tk_tv(rc, _tk_add(X, oc, -1.0)), _tk_target(p, d, q_cmd[4]), -1.0)
                # 离方块近了（留距 ≤ near_mm）收紧逼近门限：模式 A 一路收到留距 0、两指要跨过方块，横向差几毫米就会碰到
                small = _tk_norm(err) <= (p['gate_mm'] if d > p.get('near_mm', -1.0) else p.get('gate_near_mm', p['gate_mm']))
                if still_since is not None and now - still_since >= p['stable_ms'] and small and \
                        d > p['standoff_final_mm']:
                    d = max(p['standoff_final_mm'], d - p['close_speed_mm_s'] * dt)
                    state, good = 'CLOSE', 0
                    if why is None:
                        why, val = 'closing', round(d)
                elif d <= p['standoff_final_mm'] + 1e-6:
                    state = 'CENTER' if centered_t is not None else 'CLOSE'
                    if valid and e_px is not None:
                        ok = (e_px[0] ** 2 + e_px[1] ** 2) ** .5 <= p['tol_px'] and abs(e_px[2]) <= p['tol_w']
                        good = good + 1 if ok else 0
                        if good >= p['settle'] and centered_t is None:
                            centered_t, state = now, 'CENTER'
                            why, val = 'centered', round((e_px[0] ** 2 + e_px[1] ** 2) ** .5, 2)
                            if p['stop_on_center']:
                                status = 'centered'
                    if why is None:
                        why = 'hold' if centered_t is not None else 'final'
                        val = None if e_px is None else round((e_px[0] ** 2 + e_px[1] ** 2) ** .5, 2)
                else:
                    if state not in ('CLOSE', 'CENTER'):
                        state = 'FOLLOW'
                    if why is None:
                        why, val = 'follow', round(speed)
        if paused and status is None:
            state, why, val, d = 'PAUSE', 'paused', None, d_before      # 暂停期间留距不变（不逼近也不退回）
        q_new = None
        hold = paused or (valid and e_px is not None and state in ('FOLLOW', 'CENTER') and p['deadband_px'] > 0 and
                          (e_px[0] ** 2 + e_px[1] ** 2) ** .5 <= p['deadband_px'] and abs(e_px[2]) <= p['tol_w'])
        if not hold and X is not None and status is None and (
                valid or now - seen_t <= p['lost_hold_ms'] or state == 'RETRACT'):
            lead = p['lead_ms'] / 1000.0 if state in ('FOLLOW', 'RETRACT') else 0.0
            Xp = _tk_add(X, V, lead) if valid or now - seen_t <= p['lost_hold_ms'] else X
            J, rc, oc = _tk_jac_q(p, q_cmd, Xp, ctl, d)
            e = _tk_add(_tk_tv(rc, _tk_add(Xp, oc, -1.0)), _tk_target(p, d, q_cmd[4]), -1.0)
            lim_a = p.get('max_axial_mm')
            if lim_a:
                ax = _tk_add(_tk_target(p, d + 1.0, q_cmd[4]), _tk_target(p, d, q_cmd[4]), -1.0)
                ea = e[0] * ax[0] + e[1] * ax[1] + e[2] * ax[2]
                if abs(ea) > lim_a:
                    e = _tk_add(e, ax, -(ea - (lim_a if ea > 0 else -lim_a)))
            w, z = _tk_wz(p, q_cmd, ctl)
            dqc = _tk_dq(p, J, e, w, z)
            if dqc is None:
                why, val = 'limit', 'singular'
                limits += 1
            else:
                m = max(abs(v) for v in dqc)
                s = 1.0 if m <= p['max_step_deg'] else p['max_step_deg'] / m
                vmax = p.get('adapt_vmax')
                if vmax and m > 0:
                    want = p['adapt_vmin'] + p['adapt_k_spd'] * speed + p['adapt_k_err'] * _tk_norm(e)
                    want = min(vmax, max(p['adapt_vmin'], want))
                    vgov = want if vgov is None or want > vgov else vgov + (want - vgov) * min(1.0, 3.0 * dt)
                    cap = vgov * max(dt, .025)
                    if m * s > cap:
                        s = cap / m
                lead_max = io.lead_limit() if hasattr(io, 'lead_limit') else p['max_lead_deg']
                dq = [0.0] * 6
                for k, i in enumerate(ctl):
                    lo, hi = qm[i] - lead_max, qm[i] + lead_max
                    dq[i] = max(lo - q_cmd[i], min(hi - q_cmd[i], s * dqc[k]))
                reason = None
                for frac in (1.0, .5, .25):
                    cand = [q_cmd[i] + frac * dq[i] if i in ctl else q0[i] for i in range(6)]
                    if ka is not None:
                        ka()
                    reason = _tk_check(p, cand, q_cmd)
                    if reason is None:
                        q_new = cand
                        break
                if reason is not None:
                    why, val = 'limit', reason
                    limits += 1
        c3 = io.now()
        if q_new is not None and max(abs(q_new[i] - q_cmd[i]) for i in range(6)) > .005:
            if io.send(q_new) is False:
                # 主控拒收（离它的参考超过 5°）：不采纳这一步，已下发目标以 IO 实际发出的为准（流式模式会补一包保持）
                why, val = 'limit', 'rejected'
                limits += 1
                q_cmd = list(io.target)
            else:
                q_cmd = q_new
        elif hasattr(io, 'idle'):
            io.idle(q_cmd)          # 流式模式：没有新目标也要发一包保持，喂主控看门狗
        lead_now = max(abs(q_cmd[i] - qm[i]) for i in ctl)
        max_lead = max(max_lead, lead_now)
        if vgov is not None and vgov > vgov_max:
            vgov_max = vgov
        # 时长从第一次锁定方块算（10-23 第二次实机：方块一直没进画面，30 s 全花在搜索上）；锁定前由 search_timeout_ms 管
        if lock_t is None and X is not None:
            lock_t = now
        if status is None and ((lock_t is not None and now - lock_t > p['duration_s'] * 1000) or
                               iters >= p['max_iters']):
            status, why, val = 'done', 'done', round((now - lock_t) / 1000.0 if lock_t is not None else 0, 1)
        k = _tk_level(p, d)
        ev = {'t': now, 'k': k, 's': state, 'q': [round(v, 2) for v in qm], 'box': box if valid else None,
              'e': None if e_px is None else [round(e_px[0], 1), round(e_px[1], 1)], 'off': off, 'est': None,
              'why': why, 'v': val, 'age': None if seen_t is None else now - seen_t, 'd': round(d, 1),
              'spd': round(speed), 'X': _tk_r(X, 1), 'cmd': [round(v, 2) for v in q_cmd],
              'fb': None if hz is None else '%.0f Hz' % hz}
        c4 = io.now()
        io.show(ev, qm)
        c5 = io.now()
        for i, v in enumerate((c1 - c0, c2 - c1, c3 - c2, c4 - c3, c5 - c4)):
            if v > slow[i]:
                slow[i] = v
        if (iters - 1) % p['emit_every'] == 0 or why != last_why or status is not None:
            io.emit(ev)
        last_why = why
        tail = (tail + [(now, state, why, _tk_r(e_px, 2), round(d, 1), round(lead_now, 2))])[-40:]
    return {'status': status, 'why': why, 'why_value': val, 'iters': iters, 'elapsed_ms': now,
            'hz': None if hz is None else round(hz, 1), 'centered_ms': centered_t, 'locked_ms': lock_t, 'q0': q0,
            'q_end': [round(v, 3) for v in q_cmd], 'standoff_mm': round(d, 1), 'final_err_px': _tk_r(e_px, 2),
            'final_err_mm': _tk_r(e_mm, 2), 'max_lead_deg': round(max_lead, 2), 'limits': limits,
            'vgov_max': round(vgov_max, 1),
            'misses': misses, 'edges': edges, 'size_rejects': sizes, 'tail': tail, 't0_ms': t0,
            'slow_ms': {'sense': slow[0], 'joints': slow[1], 'compute': slow[2], 'send': slow[3], 'show': slow[4]}}

class _TkIO(_ApIO):
    # 与 approach_servo 同一套相机借用与伺服界面（_ApIO.__init__ → _hud_open）；取帧、读关节、下发改成流式
    def __init__(self, color, speed, p):
        _ApIO.__init__(self, color, speed)
        self.p, self.roi, self.qh, self.t_frame, self.cmd_poll = p, None, [], 0, None
        self.t_frame_us = None

    def joints(self):
        q = list(self.api.joint_angles(True, self.p['joint_wait_ms']))
        self.qh = (self.qh + [(self.now(), q)])[-4:]
        return q

    def cmd(self):
        # 上位机单字节指令（P 暂停 / R 继续）：raw REPL 执行期间串口输入就是本程序的 stdin，不等待
        if self.cmd_poll is None:
            import sys
            try:
                import uselect as select
            except ImportError:
                import select
            self.cmd_poll = select.poll()
            self.cmd_poll.register(sys.stdin, select.POLLIN)
        if self.cmd_poll.poll(0):
            return __import__('sys').stdin.read(1)
        return None

    def drain(self):
        # 收尾时读掉还没处理的上位机单字节：残留在串口里会被 raw REPL 当成下一条命令的开头
        if self.cmd_poll is not None:
            while self.cmd_poll.poll(0):
                __import__('sys').stdin.read(1)

    def q_at(self, t):
        # 按读数时间线性插值（拍照时刻的关节）；超出范围取端点
        h = self.qh
        if not h:
            return list(self.target)
        if t <= h[0][0] or len(h) == 1:
            return list(h[0][1])
        for i in range(1, len(h)):
            if t <= h[i][0]:
                a, b = h[i - 1], h[i]
                f = (t - a[0]) / max(1, b[0] - a[0])
                return [a[1][j] + f * (b[1][j] - a[1][j]) for j in range(6)]
        return list(h[-1][1])

    def sense(self):
        from media.sensor import CAM_CHN_ID_2
        img = self.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        self.t_frame = self.now()
        self.t_frame_us = self.time.ticks_us()
        hit = _vs_blob(img, self.color, self.roi) if self.roi is not None else None
        if hit is None:
            hit = _vs_blob(img, self.color, tuple(self.p['roi'][0]))
        img = None
        if hit is None:
            self.roi = None
            self.last_box = None
            return None
        self.roi = _vs_track_roi(hit)
        self.last_box = [hit[2], hit[3], hit[4], hit[5]]
        return (hit[2], hit[3], hit[4], hit[5], hit[6])

    def send(self, q):
        self.target = list(q)
        self.api.move_j(*q)

    def show(self, ev, q):
        hud = self.hud
        if hud is None:
            return
        hud.event(ev)
        hud.set_stage('ACT')
        hud.tick(q)

    def emit(self, ev):
        print('APEV ' + repr(ev))

class _TkStreamIO(_TkIO):
    # 流式模式（主控固件流式接口，板上 dummy_stream）：读关节 = 一次 stream_state（带主控时间戳），
    # 下发 = 一次 stream_exchange（目标 + 速度前馈），拍照时刻的关节按主控时间戳插值。
    # 主控 200 Hz 外推、限速限加速度、软限位；stream_timeout_ms 内收不到指令就自己减速停下并锁存
    def __init__(self, color, speed, p):
        _TkIO.__init__(self, color, speed, p)
        self.ss = __import__('dummy_stream').StreamSession(
            self.api, p['stream_timeout_ms'], p['stream_max_vel'], p['stream_max_acc'], history=p['stream_history'])
        self.q_send, self.v_send, self.t_send, self.t_x = None, None, None, None
        self.sends, self.idles, self.rejects, self.fallbacks, self.keepalives = 0, 0, 0, 0, 0

    def begin(self):
        st = self.ss.begin()
        self.target = list(st.joints)
        self.q_send, self.v_send, self.t_send = list(st.joints), [0.0] * 6, self.time.ticks_us()
        self.t_x = self.t_send
        return st

    def end(self):
        # 按 stream_max_acc 减速停下、回到点位模式；返回最后状态说明（出错返回错误文本，不抛）
        for _ in range(3):
            try:
                st = self.ss.end()
                return None if st is None else st.describe()
            except KeyboardInterrupt:
                # 10-24 实机：暂停中按停止、退出流式时又收到一次 Ctrl-C，异常抛回电脑端成了“板端异常”；重试退出。
                # 被打断时 stream_end 可能没发出去（StreamSession.end 在 finally 里已清掉 active）：标回再发一次，
                # 主控对重复的结束请求没有副作用（RUNNING → STOPPING，已在 STOPPING / IDLE 不变）
                self.ss.active = True
                continue
            except Exception as error:
                return repr(error)
        return 'end interrupted'

    def joints(self):
        q = list(self.ss.poll().joints)
        self.qh = (self.qh + [(self.now(), q)])[-4:]
        return q

    def fault(self):
        st = self.ss.last_state
        if st is None or not st.halted:
            return None
        return ('watchdog', 'motor stale', 'tracking')[st.fault - 1] if 1 <= st.fault <= 3 else 'fault %d' % st.fault

    def q_at(self, t):
        # t：与 t_frame 同一时间轴（ms）；按主控时间戳插值，历史外（刚开始）退回读数时间插值
        if self.t_frame_us is not None:
            raw = self.time.ticks_add(self.t_frame_us, -int((self.t_frame - t) * 1000))
            q = self.ss.joints_at_local(raw)
            if q is not None:
                return list(q)
        return _TkIO.q_at(self, t)

    def lead_limit(self):
        # 主控拒收离它内部参考超过 5° 的目标；参考离实测 tracking_error_deg（本帧 poll 读到的各关节最大值）。
        # 目标离实测不超过 4.5° − 偏差就不会被拒（留 0.5° 给读状态到下发之间参考的移动）。
        # 10-24 实机：按固定 4° 限幅，参考与实测差 1～2° 时 868 次下发被拒 45 次
        st = self.ss.last_state
        err = st.tracking_error_deg if st is not None else 0.0
        return max(.5, min(self.p['max_lead_deg'], 4.5 - err))

    def send(self, q):
        # 速度前馈 = 这次目标相对上次已下发目标的平均速度（× stream_ff）；被主控拒收返回 False
        now = self.time.ticks_us()
        dt = self.time.ticks_diff(now, self.t_send) / 1e6
        v = [0.0] * 6
        if dt > .005:
            lim = self.p['stream_max_vel']
            for i in range(6):
                v[i] = max(-lim, min(lim, self.p['stream_ff'] * (q[i] - self.q_send[i]) / dt))
        if self.p.get('free_j6', True) and self.ss.last_state is not None:
            q = list(q)
            q[5] = self.ss.last_state.joints[5]
            v[5] = 0.0
        st = self.ss.exchange(q, v)
        self.sends += 1
        if st.rejected:
            # 被拒的指令不算喂看门狗（固件只在采纳时重置计时）。10-24 实机：结尾连续 3 帧被拒 → 300 ms 后
            # 看门狗停机。立刻补一包保持：J1～J3 取刚读回的实测（离参考 = 跟踪偏差，远小于 5°），腕部不变
            self.rejects += 1
            hold = [st.joints[i] if i in self.p['joints'] else self.q_send[i] for i in range(6)]
            self.ss.exchange(hold)
            self.fallbacks += 1
            self.target, self.q_send, self.v_send, self.t_send = hold, list(hold), [0.0] * 6, self.time.ticks_us()
            self.t_x = self.t_send
            return False
        self.target, self.q_send, self.v_send, self.t_send = list(q), list(q), v, now
        self.t_x = self.time.ticks_us()
        return True

    def idle(self, q):
        # 没有新目标：发一包保持（速度 0）。目标取主控外推到的位置（≤ 50 ms），避免往回拉
        dt = min(.05, self.time.ticks_diff(self.time.ticks_us(), self.t_send) / 1e6)
        hold = [self.q_send[i] + self.v_send[i] * dt for i in range(6)]
        if self.p.get('free_j6', True) and self.ss.last_state is not None:
            hold[5] = self.ss.last_state.joints[5]
        self.ss.exchange(hold)
        self.idles += 1
        self.t_x = self.time.ticks_us()
        if any(v != 0.0 for v in self.v_send):
            self.q_send, self.v_send, self.t_send = hold, [0.0] * 6, self.time.ticks_us()

    def keepalive(self):
        # 慢帧中途调用：离上次被采纳的交换超过 stream_keepalive_ms 就先补一包保持，不等到帧末
        if self.time.ticks_diff(self.time.ticks_us(), self.t_x) > self.p['stream_keepalive_ms'] * 1000:
            self.idle(None)
            self.keepalives += 1

    def info(self, end_state):
        ss = self.ss
        return {'exchanges': ss.exchanges, 'sends': self.sends, 'idles': self.idles, 'rejects': self.rejects,
                'fallbacks': self.fallbacks, 'keepalives': self.keepalives, 'max_rtt_us': ss.max_rtt_us, 'min_rtt_us': ss.clock.min_rtt_us,
                'end': end_state}

def _tk_held(color, n):
    # 抬升后看夹爪里的方块（10-24 抓取后提速）：用跟踪结束时保持着的相机连拍 n 帧检测，返回每帧框
    # [x, y, w, h]（看不到为 None）；相机已释放（界面出错时跟踪会关相机）返回 None，电脑端退回原位复查
    from media.sensor import CAM_CHN_ID_2
    sess = _HUD
    if sess is None or sess.get('s') is None:
        return None
    s = sess['s']
    out = []
    for i in range(n):
        img = s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        hit = _vs_blob(img, color, (0, 8, 400, 232))
        img = None
        out.append(None if hit is None else [hit[2], hit[3], hit[4], hit[5]])
    return out

def _tk_lcdcheck(color, seconds):
    # 只读自检（10-23：用户反映跟踪时屏幕没亮、两次都没检测到方块）：按跟踪同一路径开相机与伺服界面，
    # 持续 seconds 秒每帧检测，返回界面是否可用 / 报错、是否借用普通视觉、检出数，并留一张画面在 _tk_jpeg
    global _tk_jpeg
    from media.sensor import CAM_CHN_ID_2
    io = _ApIO(color, 10.0)
    info = {'lent': io.lent, 'hud': io.hud is not None, 'frames': 0, 'hits': 0, 'last': None, 'jpeg': 0}
    try:
        if io.hud is not None:
            io.hud.note('Display Check', 'Tracking display self-test - %d s' % seconds, 'accent')
        t0 = io.now()
        while io.now() - t0 < seconds * 1000:
            img = io.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
            hit = _vs_blob(img, color, (0, 8, 400, 232))
            info['frames'] += 1
            if hit is not None:
                info['hits'] += 1
                info['last'] = [hit[2], hit[3], hit[4], hit[5], hit[6]]
            if info['frames'] == 10:
                _tk_jpeg = bytes(memoryview(img.compress(quality=85)))
                info['jpeg'] = len(_tk_jpeg)
            img = None
            if io.hud is not None:
                io.hud.tick()
        info['hud_ok'] = None if io.hud is None else io.hud.ok
        info['hud_error'] = None if io.hud is None else io.hud.error
        info['lcd_on'] = globals().get('_vs_lcd_on')
        return info
    finally:
        io.close()

def _tk_watch(io, p, color, ms, why, rows=None, stats=None):
    # 实时画面 + 准星 + 检测框，持续 ms；rows 不为 None 时记下每帧 (t, x, y, w, h, 像素)；
    # stats：按阶段记帧数、检出数、最后一个框（拍不成时电脑端据此判断是没放进去还是被挡住）
    from media.sensor import CAM_CHN_ID_2
    hud = io.hud
    t0 = io.now()
    st = None
    if stats is not None:
        st = stats.setdefault(why, {'frames': 0, 'hits': 0, 'last': None})
    while io.now() - t0 < ms:
        img = io.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        t = io.now() - t0
        hit = _vs_blob(img, color, (0, 8, 400, 232))
        img = None
        if st is not None:
            st['frames'] += 1
            if hit is not None:
                st['hits'] += 1
                st['last'] = [hit[2], hit[3], hit[4], hit[5], hit[6]]
        if hit is not None and rows is not None:
            rows.append((t, hit[2], hit[3], hit[4], hit[5], hit[6]))
        if hud is not None:
            f = p['feature'][0]
            box = None if hit is None else [hit[2], hit[3], hit[4], hit[5]]
            hud.event({'t': io.now(), 'k': 0, 's': 'CAPTURE', 'q': None, 'box': box, 'est': None, 'off': None,
                       'e': None if hit is None else [hit[2] + hit[4] / 2.0 - f[0], hit[3] - f[1]],
                       'why': ('grip' if why == 'settle' else why) if hit is not None or why != 'capture' else 'search',
                       'v': int((ms - t) / 1000.0 + .999), 'age': 0})
            hud.tick()

def _tk_capture(color, p, place_s, close_us, open_us, hold_ms):
    # 拍跟踪参考：不动臂。用户看着 LCD（实时画面 + 准星）把方块放进张开的两指之间（place_s 秒倒数）→
    # 夹爪闭合夹住（用户松手）→ 方块静止，记 hold_ms 的每一帧 → 倒数 3 s 后张开放下（用户在下面接住）
    io = _ApIO(color, 10.0)
    rows, grips, stats = [], [], {}
    try:
        if io.hud is not None:
            io.hud.control(p, color)
        _tk_watch(io, p, color, place_s * 1000, 'capture', None, stats)
        io.c.arm_motion('I_UNDERSTAND_MOTION', 30)
        try:
            grips.append(__import__('local_gripper').set_pulse_us(close_us))
            _tk_watch(io, p, color, 1000, 'settle', None, stats)   # 夹紧、晃动停下（界面同 grip）
            _tk_watch(io, p, color, hold_ms, 'grip', rows, stats)
            _tk_watch(io, p, color, 3000, 'release', None, stats)
            grips.append(__import__('local_gripper').set_pulse_us(open_us))
        finally:
            io.c.disarm()
        _tk_watch(io, p, color, 500, 'release')                    # 等夹爪张开
        return {'rows': rows, 'grips': grips, 'stats': stats, 'q': list(io.api.joint_angles(True, 10))}
    finally:
        io.close()

def _tk_unpack(b):
    # 电脑端压缩下发的参数（浮点 7 位有效数字 + zlib + base64）。10-24 实测原样下发 24 KB 参数要 2.7 s，
    # 是观察位到进入跟踪前约 4 s 等待的大头（板端建相机界面只要 0.3 s）。
    # 解码用固件内置的 ubinascii：SD 卡上的 binascii.py 是纯 Python，11-05 实测 40 KB 要 1271 ms、内置的 1 ms
    import deflate, io
    try:
        import ubinascii as ba
    except ImportError:
        import binascii as ba
    return eval(deflate.DeflateIO(io.BytesIO(ba.a2b_base64(b)), deflate.ZLIB).read().decode())

def _tk_run(p, color, speed):
    import time
    stream = p.get('io') == 'stream'
    marks = [time.ticks_ms()]
    io = (_TkStreamIO if stream else _TkIO)(color, speed, p)
    marks.append(time.ticks_ms())
    hud = getattr(io, 'hud', None)
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    res, began = None, False
    try:
        if stream:
            io.begin()
            began = True
        else:
            io.api.set_joint_speed(speed)
            io.target = list(io.api.joint_angles(True, 10))
        marks.append(time.ticks_ms())
        if hud is not None:
            hud.control(p, color)
        marks.append(time.ticks_ms())
        # 进入循环前各步耗时 ms：开相机与界面、申请授权并开始流式、界面控制面板
        init_ms = [time.ticks_diff(marks[i + 1], marks[i]) for i in range(len(marks) - 1)]
        try:
            res = _tk_servo(p, io)
            res['init_ms'] = init_ms
        except KeyboardInterrupt:
            # 电脑端 Ctrl-C：点位模式停在当前已下发的目标（最多领先实测 max_lead_deg）；流式模式按加速度上限减速停下
            end = io.end() if began else None
            began = False
            q = list(io.api.joint_angles(True, 10))
            res = {'status': 'stopped', 'why': 'stopped', 'q_end': [round(v, 3) for v in q]}
            if stream:
                res['stream'] = io.info(end)
        if hud is not None:
            hud.finish(res)
        return res
    except Exception as error:
        if hud is not None:
            hud.finish({'status': 'error'})
        res = {'status': 'error', 'error': repr(error), 'partial': res}
        return res
    finally:
        if began:
            # 正常结束、出错都先退出流式（减速停下、回点位模式），再撤销授权
            end = io.end()
            if isinstance(res, dict):
                res['stream'] = io.info(end)
        io.c.disarm()
        io.hold()               # 界面与相机保持：电脑端回起点时继续显示，结束时释放
        io.drain()
'''

# 板端原因代码 → 中文（v 为附带数值）。与 servo_hud._HPHASE / _HACT / _hdetail 一一对应
REASONS = {
    "search": "等待方块进入画面", "miss": "本帧没检测到方块，沿用最后位置",
    "edge": "方块框被画面边界截断，本帧不用", "edge_follow": "方块到画面边缘，按可见部分跟过去",
    "size": "框宽突变（{v} 倍），可能被手遮挡，本帧不用",
    "follow": "跟踪中（方块速度 {v} mm/s）", "fast": "方块移动很快（{v} mm/s），尽力跟随",
    "retract": "方块在动或丢失，夹爪退回远留距（{v} mm）", "closing": "方块静止，逼近中（留距 {v} mm）",
    "final": "已到最终留距，对准中（误差 {v} px）", "centered": "夹爪中心已收敛到方块（误差 {v} px）",
    "hold": "保持对准", "limit": "下一步越过安全限制（{v}），原地保持",
    "lost": "连续 {v} ms 未检测到方块", "done": "跟踪结束（{v} s）", "stopped": "电脑端中止",
    "halted": "主控流式保护停机（{v}），臂已减速停下",
    "paused": "上位机暂停：原地保持（继续后恢复跟踪）",
    # 拍跟踪参考（_tk_capture）
    "capture": "拍参考：把方块放进两指之间、对准准星（{v} s 后夹住）", "grip": "夹爪夹住方块，记录参考帧",
    "release": "{v} s 后夹爪张开，请在下面接住方块",
}
LIMIT_LABELS = {"window": "关节窗口", "joint": "关节限位", "height": "离桌高度", "area": "纸面范围",
                "link": "肘部 / 腕心离桌余量", "base": "靠近底座立柱",
                "clearance": "包络离纸余量", "singular": "雅可比奇异", "rejected": "主控拒收（离参考超过 5°）"}
STATE_LABELS = {"SEARCH": "搜索", "FOLLOW": "跟踪", "CLOSE": "逼近", "CENTER": "已对准", "RETRACT": "退回",
                "HOLD": "保持", "PAUSE": "暂停"}


def describe_event(event):
    why = event.get("why")
    value = event.get("v")
    if why == "limit":
        value = LIMIT_LABELS.get(value, value)
    text = REASONS.get(why, str(why)).replace("{v}", "%s" % value)
    return "%s · %s" % (STATE_LABELS.get(event.get("s"), event.get("s")), text)


# ---------------------------------------------------------------- 电脑端：参数
def wrist_camera(j5_deg, model=None, mount_delta=None):
    """相机在 J6 前腕部坐标系里的位姿（4×4），与 calibration_bias_fit.camera_transform 同一模型（随 J5 线性变化）。"""
    from tools.servo.calibration_bias_fit import camera_transform

    model = model or ap._model()
    q = np.array([0.0, 0.0, 90.0, 0.0, float(j5_deg), 0.0])
    wrist = np.asarray(forward_kinematics(q)["T_base_wrist_before_j6"], float)
    return np.linalg.inv(wrist) @ camera_transform(q, model, mount_delta)


def intrinsics(model=None):
    k = np.asarray((model or ap._model())["camera_matrix"], float)
    return [float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2])]


def back_project(K, box, cube_mm=CUBE_MM):
    """参考框 (x, y, w, h[, 像素]) → 相机系三维点：与板端 _tk_point 在参考帧上的结果相同（深度 = fx·边长/框宽）。"""
    z = K[0] * cube_mm / box[2]
    return np.array([z * (box[0] + box[2] / 2.0 - K[2]) / K[0], z * (box[1] + box[3] / 2.0 - K[3]) / K[1], z])


def features(K, point, cube_mm=CUBE_MM):
    point = np.asarray(point, float)
    return np.array([K[2] + K[0] * point[0] / point[2], K[3] + K[1] * point[1] / point[2], K[0] * cube_mm / point[2]])


def _display_path(path):
    """仓库内的文件记相对路径，其他（测试临时目录）记原样。"""
    path = Path(path).resolve()
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


def reference_path(color):
    return ROOT / "calibration_data" / "results" / ("track_servo_reference_%s.json" % color.upper())


def load_reference_box(color=None, path=ap.REFERENCE_PATH):
    """参考框 (x, y, w, h, 像素数或 None)、来源与拍摄时的 J5（度；文件里没记就是 None）。

    优先用跟踪专用参考（--capture-reference 拍的，同色、带像素数 → 深度用面积）；没有就退回 10-18 斜向接近的
    参考帧 closed_box（红块、夹住摆正时实拍，没有像素数 → 深度用框宽，方块转动时深度偏差大）。
    J5 要交给 track_params：放开 J5 后相机安装随 J5 变，参考关系须按拍参考帧时的 J5 换算，不能用起点 J5。"""
    if color is not None and reference_path(color).exists():
        data = json.loads(reference_path(color).read_text(encoding="utf-8"))
        box = [float(v) for v in data["box"]] + [float(data["pixels"])]
        source = _display_path(reference_path(color))
        joints = data.get("joints")
    else:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        x0, y0, x1, y1 = (float(v) for v in data["closed_box"])
        box = [x0, y0, x1 - x0, y1 - y0, None]
        source = "approach_servo_reference.json closed_box"
        joints = data.get("grasp_joints")
    x, y, w, h = box[:4]
    if not (0 <= x and x + w <= IMAGE_W and 0 <= y and y + h <= IMAGE_H and w > 10 and h > 10):
        raise ValueError("参考框无效：%s" % box)
    from canmv.retreat_safety import JOINT_MAX, JOINT_MIN

    j5 = None
    if isinstance(joints, (list, tuple)) and len(joints) >= 5:
        j5 = float(joints[4])
        if not (np.isfinite(j5) and JOINT_MIN[4] <= j5 <= JOINT_MAX[4]):
            raise ValueError("参考帧 J5 无效：%s" % joints[4])
    return box, source, j5


def load_reference_joints(color=None, path=ap.REFERENCE_PATH):
    """拍参考帧时的 6 个关节角（跟踪参考 joints，或斜向接近参考 grasp_joints）。平面深度要用它算参考目标。"""
    if color is not None and reference_path(color).exists():
        joints = json.loads(reference_path(color).read_text(encoding="utf-8")).get("joints")
    else:
        joints = json.loads(Path(path).read_text(encoding="utf-8")).get("grasp_joints")
    if not isinstance(joints, (list, tuple)) or len(joints) != 6:
        raise ValueError("参考帧没有记录 6 个关节角，不能用平面深度")
    return [float(v) for v in joints]


def track_params(start_q, reference_box, *, board=None, profile=None, model=None, reference_j5=None,
                 reference_joints=None, **overrides):
    """板端跟踪参数。start_q：起点关节（不参与控制的关节全程保持）；reference_box：方块在两指正中时的色块框
    (x, y, w, h[, 像素数])，有像素数时深度用面积；reference_j5：拍参考帧时的 J5（默认 = 起点 J5）。
    工作区按 overrides["workspace"] 取 WORKSPACES 预设。"""
    from canmv.retreat_safety import JOINT_MAX, JOINT_MIN

    unknown = set(overrides) - set(TRACK_DEFAULTS)
    if unknown:
        raise TypeError("未知的跟踪参数 %s" % sorted(unknown))
    model = model or ap._model()
    board = load_board_transform() if board is None else np.asarray(board, float)
    start_q = [float(v) for v in start_q]
    workspace = overrides.get("workspace", TRACK_DEFAULTS["workspace"])
    if workspace not in WORKSPACES:
        raise ValueError("工作区须为 %s" % sorted(WORKSPACES))
    p = dict(TRACK_DEFAULTS, **WORKSPACES[workspace])
    p.update(overrides)
    joints = sorted(set(int(j) for j in p["joints"]))
    if not {0, 1, 2} <= set(joints) or not set(joints) <= {0, 1, 2, 3, 4}:
        raise ValueError("控制关节须含 J1～J3、只能再加 J4 / J5（J6 只转夹爪）：%s" % p["joints"])
    if len(p["window_deg"]) != 6 or len(p["joint_weight"]) != 6:
        raise ValueError("window_deg / joint_weight 须为 6 个值")
    p["joints"] = joints
    K = intrinsics(model)
    T5c = wrist_camera(start_q[4], model)
    r5c, t5c = T5c[:3, :3], T5c[:3, 3]
    # 相机安装表：J5 参与控制时覆盖 起点 ± 窗口（再裁到固件限位），否则只有起点一项
    if 4 in joints:
        lo = max(JOINT_MIN[4], start_q[4] - p["window_deg"][4])
        hi = min(JOINT_MAX[4], start_q[4] + p["window_deg"][4])
        n = int(math.ceil((hi - lo) / MOUNT_STEP_DEG))
        j5s = [lo + i * MOUNT_STEP_DEG for i in range(n + 1)]
    else:
        j5s = [start_q[4]]
    mounts = [wrist_camera(j, model) for j in j5s]
    # 参考关系固定在腕部坐标系：参考帧里方块中心 pg_ref（相机系）→ 腕部系 X5，再按各 J5 的相机安装换回相机系。
    # 10-23 版直接拿参考帧的相机系坐标当目标，参考帧 J5 与起点 J5 不同时差 斜率 ×ΔJ5（每 10° 约 1 mm）
    pg_ref = back_project(K, reference_box)
    plane = None
    if p["plane_mm"] is not None:
        # 平面深度：纸面法向（底座系）与平面常数；参考目标 = 拍参考帧时的视线与同一平面的交点（须有参考帧的全部关节）
        from tools.servo.calibration_bias_fit import camera_transform

        if reference_joints is None or len(reference_joints) != 6:
            raise ValueError("平面深度需要拍参考帧时的 6 个关节角")
        n = -np.asarray(board, float)[:3, 2]                      # 纸面系 z 朝下（方块中心 z = −12.5）→ 向上的法向
        point = (np.asarray(board, float) @ np.array([0.0, 0.0, -float(p["plane_mm"]), 1.0]))[:3]
        plane = [n.tolist(), float(n @ point)]
        Tc = camera_transform([float(v) for v in reference_joints], model)
        dv = Tc[:3, :3] @ pg_ref
        t = (plane[1] - n @ Tc[:3, 3]) / float(n @ dv)
        if not .2 < t < 5.0:
            raise ValueError("参考帧视线与平面求交异常（t=%.2f）" % t)
        pg_ref = pg_ref * t
        if reference_j5 is None:
            reference_j5 = float(reference_joints[4])
    Tref = wrist_camera(start_q[4] if reference_j5 is None else float(reference_j5), model)
    X5 = Tref[:3, :3] @ pg_ref + Tref[:3, 3]
    mount = {"j0": j5s[0], "step": MOUNT_STEP_DEG, "r": [T[:3, :3].tolist() for T in mounts],
             "t": [T[:3, 3].tolist() for T in mounts],
             "pg": [(T[:3, :3].T @ (X5 - T[:3, 3])).tolist() for T in mounts],
             "a": [(T[:3, :3].T @ np.array([0.0, 0.0, 1.0])).tolist() for T in mounts]}
    # 桌面：纸面盒内用纸面平面；盒外取“纸面平面外推”与“过纸面盒最高角点的水平面”中更高的（保守）
    corners = [board @ np.array([x, y, 0.0, 1.0]) for x in PAPER_BOX_MM[0::2] for y in PAPER_BOX_MM[1::2]]
    table_z = max(float(c[2]) for c in corners)
    a = r5c.T @ np.array([0.0, 0.0, 1.0])              # 工具 z（接近方向）在相机系
    grip_c = r5c.T @ (np.asarray(TOOL) - t5c)           # 夹爪中心在相机系（J6 前腕部坐标系里是 (0, 0, 125)）
    lat = np.cross(a, [0.0, 1.0, 0.0])                  # 横向：与接近方向、相机 y 都垂直（界面“横向向右”）
    lat = lat / np.linalg.norm(lat) * (1 if lat[0] >= 0 else -1)
    pg = r5c.T @ (X5 - t5c)                             # 起点 J5 下的目标（参考 J5 = 起点时就是 pg_ref）
    aspect = float(reference_box[3]) / float(reference_box[2])
    ref_pixels = float(reference_box[4]) if len(reference_box) > 4 and reference_box[4] else None
    far, final = float(p["standoff_far_mm"]), float(p["standoff_final_mm"])
    if not 0 <= final <= far <= 150:
        raise ValueError("留距须 0 ≤ final ≤ far ≤ 150 mm")
    n = int(math.ceil((far - final) / LEVEL_STEP_MM))
    levels = [round(far - (far - final) * i / max(1, n), 2) for i in range(n + 1)]
    feats, boxes = [], []
    for d in levels:
        u, v, w = (float(x) for x in features(K, pg + d * a))
        h = w * aspect
        # 界面准星与 approach_servo 同口径：目标框上沿中点
        feats.append([round(u, 2), round(v - h / 2, 2)])
        boxes.append([round(u - w / 2, 1), round(v - h / 2, 1), round(u + w / 2, 1), round(v + h / 2, 1)])
    p.update(
        q0=start_q, K=K, cube_mm=CUBE_MM, tool_mm=TOOL[2], roi_top=DETECTION_ROI[1], img_h=IMAGE_H,
        aspect=aspect, ref_pixels=ref_pixels, z_ref=float(pg_ref[2]),
        r5c=r5c.tolist(), t5c=t5c.tolist(), mount=mount, a=a.tolist(), lat=lat.tolist(), pg=pg.tolist(), plane=plane,
        grip_c=grip_c.tolist(), board=np.asarray(board, float).tolist(), profile=profile,
        table_box_mm=list(PAPER_BOX_MM), table_z_mm=table_z,
        levels=levels, feature=feats, roi=[list(DETECTION_ROI)] * len(levels),
        # 只给 LCD 伺服界面画图用（同一套 servo_hud）：右下“路径”= 各档留距，修正量圆 = 跟踪误差
        hud_path=[[d, round(float(features(K, pg + d * a)[2]), 1)] for d in levels], hud_box=boxes,
        hud_path_fmt=["standoff %.0f mm", "w %.0f px"], hud_corr_title="TRACK ERROR",
        hud_corr_fmt="error %.1f / %.0f mm", max_mm=30.0, dwell_ms=0)
    return p


def check_params(p):
    """跟踪前的离线检查：各档目标特征在画面内、起点安全；返回问题列表（空 = 通过）。"""
    problems = []
    for d, box in zip(p["levels"], p["hud_box"]):
        x0, y0, x1, y1 = box
        if y0 < p["roi_top"] + 4 or x0 < 4 or x1 > IMAGE_W - 4:
            problems.append("留距 %.0f mm 时方块目标框 %s 贴画面边缘" % (d, box))
    if p.get("profile") is None:
        problems.append("缺少碰撞包络")
        return problems
    ns = board_namespace()
    reason = ns["_tk_check"](p, list(p["q0"]), list(p["q0"]))
    if reason is not None:
        problems.append("起点本身不满足跟踪安全限制：%s" % LIMIT_LABELS.get(reason, reason))
    return problems


def return_route(p, after, start, ns=None, step_deg=1.0):
    """跟踪结束后回起点的关节路线（航点列表，最后一个是起点）；都不安全返回 None。

    自由工作区里臂可能停在离起点很远处（J1 ±90°）：先试直线回起点；不行再试“J1 不动先收回其他关节、再转 J1”
    与“先转 J1、再收回其他关节”。每段按 step_deg 采样，逐点过板端同一套跟踪安全检查（含包络离桌余量、底座立柱）。"""
    ns = ns or board_namespace()
    # 实测停点可能比已下发目标多走一点（流式外推、领先上限）：窗口放宽 5°、离桌高度 / 连杆余量放宽 10 mm，
    # 包络离桌余量（check_pose）与底座立柱照原样
    p = dict(p, window_deg=[w + 5.0 for w in p["window_deg"]], min_height_mm=p["min_height_mm"] - 10.0,
             link_clear_mm=p["link_clear_mm"] - 10.0)
    after, start = [float(v) for v in after], [float(v) for v in start]
    mid_a = [after[0]] + start[1:]
    mid_b = [start[0]] + after[1:]
    for route in ([start], [mid_a, start], [mid_b, start]):
        prev, ok = after, True
        for goal in route:
            n = max(1, int(math.ceil(max(abs(g - s) for g, s in zip(goal, prev)) / step_deg)))
            last = prev
            for i in range(1, n + 1):
                q = [s + (g - s) * i / n for g, s in zip(goal, prev)]
                if ns["_tk_check"](p, q, last) is not None:
                    ok = False
                    break
                last = q
            if not ok:
                break
            prev = goal
        if ok:
            return route
    return None


def board_namespace():
    """在电脑端执行板端跟踪代码（仿真与测试用；_ApIO 等板端类只定义不实例化）。"""
    from tools.servo.feasibility import COMMON
    from tools.servo.servo_hud import HUD

    ns = {}
    exec(COMMON + ap.ALIGN + HUD + ap.BOARD_IO + TRACK, ns)
    return ns


# ---------------------------------------------------------------- 电脑端：仿真
class TrackSim:
    """板端 IO 的电脑端替身：虚拟时钟 + 关节动力学 + “真实相机”投影空中方块。

    cube(t_ms) → (底座系方块中心 mm, 方块绕底座 z 的偏航 °) 或 None（被拿走 / 遮挡）；
    mount_delta：真实相机与模型的安装差（板端用模型，仿真看到的是真实相机），真实相机带畸变、板端不去畸变；
    关节：指令 dead_ms 后生效，一阶滞后 tau_ms，最大关节速度 speed_deg_s（各轴同比缩放）；图像比关节滞后 img_lag_ms。
    时间：取帧对齐 30 FPS 帧边界 + 检测 blob_ms（ROI 未命中再全图一次）+ 读关节 joint_ms + 下发 send_ms +
    界面（动画层每 80 ms 约 5 ms、文字层每 0.5 s 约 12 ms）+ 每次 emit 约 emit_ms。"""

    def __init__(self, q0, cube, *, model=None, mount_delta=None, noise=.5, area_noise=.05, seed=0, speed_deg_s=15.0,
                 dead_ms=80, tau_ms=90, img_lag_ms=45, blob_ms=10, joint_ms=17, send_ms=12, emit_ms=12,
                 hud_fx_ms=5, hud_info_ms=12, hud_info_every=500, frame_ms=1000 / 30.0, host_cmds=()):
        self.model = model or ap._model()
        self.mount = mount_delta
        self.cube = cube
        self.rng = np.random.default_rng(seed)
        self.noise, self.area_noise, self.speed = noise, area_noise, speed_deg_s
        self.dead, self.tau, self.lag = dead_ms, tau_ms, img_lag_ms
        self.blob_ms, self.joint_ms, self.send_ms, self.emit_ms = blob_ms, joint_ms, send_ms, emit_ms
        self.hud_fx, self.hud_info, self.hud_every, self.frame_ms = hud_fx_ms, hud_info_ms, hud_info_every, frame_ms
        self.clock = 0.0
        self.q = np.asarray(q0, float).copy()
        self.cmds = [(-1e9, self.q.copy())]
        self.trace = [(0.0, self.q.copy())]
        self.sent, self.events, self.shown = [], [], []
        self.qh, self.t_frame, self.roi = [], 0, None
        self.target = list(q0)
        self.fx_last, self.info_last = -1e9, -1e9
        self.last_box = None
        self.host_cmds = sorted(host_cmds)    # 上位机指令 [(时刻 ms, 'P' / 'R')]，到点由 cmd() 交给板端循环

    # 关节动力学：积分到 t
    def _advance(self, t):
        step = 5.0
        while self.clock < t:
            dt = min(step, t - self.clock)
            now = self.clock + dt
            goal = [q for tc, q in self.cmds if tc + self.dead <= now][-1]
            v = (goal - self.q) / (self.tau / 1000.0)
            m = np.max(np.abs(v))
            if m > self.speed:
                v = v * self.speed / m
            self.q = self.q + v * dt / 1000.0
            self.clock = now
        self.trace.append((self.clock, self.q.copy()))

    def q_true_at(self, t):
        ts = [r[0] for r in self.trace]
        i = int(np.searchsorted(ts, t))
        if i <= 0:
            return self.trace[0][1]
        if i >= len(ts):
            return self.trace[-1][1]
        a, b = self.trace[i - 1], self.trace[i]
        f = (t - a[0]) / max(1e-9, b[0] - a[0])
        return a[1] + f * (b[1] - a[1])

    def now(self):
        return int(self.clock)

    def joints(self):
        self._advance(self.clock + self.joint_ms)
        q = [float(v) for v in self.q]
        self.qh = (self.qh + [(self.now(), q)])[-4:]
        return q

    def q_at(self, t):
        h = self.qh
        if not h:
            return list(self.target)
        if t <= h[0][0] or len(h) == 1:
            return list(h[0][1])
        for i in range(1, len(h)):
            if t <= h[i][0]:
                a, b = h[i - 1], h[i]
                f = (t - a[0]) / max(1, b[0] - a[0])
                return [a[1][j] + f * (b[1][j] - a[1][j]) for j in range(6)]
        return list(h[-1][1])

    def box_at(self, t):
        """真实相机在 t 时刻看到的方块框 (x, y, w, h)；看不到返回 None。"""
        from tools.servo.calibration_bias_fit import camera_transform

        state = self.cube(t)
        if state is None:
            return None
        center, yaw = np.asarray(state[0], float), float(state[1])
        a = math.radians(yaw)
        rot = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        corners = np.array([[sx, sy, sz] for sx in (-12.5, 12.5) for sy in (-12.5, 12.5) for sz in (-12.5, 12.5)])
        pts = corners @ rot.T + center
        cam = np.linalg.inv(camera_transform(self.q_true_at(t), self.model, self.mount))
        pc = (cam @ np.c_[pts, np.ones(8)].T).T[:, :3]
        if np.any(pc[:, 2] < 20):
            return None
        uv = pc[:, :2] / pc[:, 2, None]
        r2 = np.sum(uv * uv, axis=1)
        k1, k2 = self.model["dist_coeffs"][:2]
        uv = uv * (1 + k1 * r2 + k2 * r2 ** 2)[:, None]
        k = np.asarray(self.model["camera_matrix"], float)
        px = uv * [k[0, 0], k[1, 1]] + [k[0, 2], k[1, 2]]
        # 色块 = 方块轮廓（8 个角点的凸包）在检测区内的部分；像素数 = 面积（实拍时暗侧面可能被阈值去掉，这里不模拟）
        poly = _clip_polygon(_convex_hull(px), 0.0, float(DETECTION_ROI[1]), 400.0, 240.0)
        if len(poly) < 3:
            return None
        poly = np.asarray(poly)
        x0, y0 = poly.min(axis=0) + self.rng.normal(0, self.noise, 2)
        x1, y1 = poly.max(axis=0) + self.rng.normal(0, self.noise, 2)
        x0, x1 = max(0.0, x0), min(400.0, x1)
        y0, y1 = max(float(DETECTION_ROI[1]), y0), min(240.0, y1)
        if x1 - x0 < 6 or y1 - y0 < 6:
            return None
        # 色块像素数：10-23 实机夹住静止方块时帧间 ±9%（框宽只抖 1 px），按 5% 正态噪声模拟
        area = _polygon_area(poly) * (1 + self.rng.normal(0, self.area_noise))
        return [x0, y0, x1 - x0, y1 - y0, area]

    def sense(self):
        nxt = math.ceil((self.clock + 1e-6) / self.frame_ms) * self.frame_ms
        self._advance(nxt)
        self.t_frame = self.now()
        box = self.box_at(self.clock - self.lag)
        self._advance(self.clock + self.blob_ms * (1 if box is not None and self.roi is not None else 2))
        self.roi = box
        self.last_box = None if box is None else [int(round(v)) for v in box[:4]]
        # 与板端 find_blobs 一样返回整数（像素坐标取整：上沿 / 左沿向下取整）
        return None if box is None else (int(box[0]), int(box[1]), int(round(box[2])), int(round(box[3])),
                                          int(round(box[4])))

    def cmd(self):
        if self.host_cmds and self.host_cmds[0][0] <= self.clock:
            return self.host_cmds.pop(0)[1]
        return None

    def send(self, q):
        self._advance(self.clock + self.send_ms)
        self.target = list(q)
        self.cmds.append((self.clock, np.asarray(q, float)))
        self.sent.append((self.now(), list(q), [float(v) for v in self.q]))

    def show(self, ev, q):
        self.shown.append(ev)
        if self.clock - self.info_last >= self.hud_every:
            self.info_last = self.clock
            self._advance(self.clock + self.hud_info)
        elif self.clock - self.fx_last >= 80:
            self.fx_last = self.clock
            self._advance(self.clock + self.hud_fx)

    def emit(self, ev):
        self.events.append(dict(ev))
        self._advance(self.clock + self.emit_ms)


def _convex_hull(points):
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) < 3:
        return pts

    def half(seq):
        out = []
        for pt in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (pt[1] - out[-2][1]) -
                                     (out[-1][1] - out[-2][1]) * (pt[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(pt)
        return out
    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def _clip_polygon(poly, x0, y0, x1, y1):
    """Sutherland–Hodgman：凸多边形裁到矩形。"""
    def clip(points, inside, cross):
        out = []
        for i, cur in enumerate(points):
            prev = points[i - 1]
            if inside(cur):
                if not inside(prev):
                    out.append(cross(prev, cur))
                out.append(cur)
            elif inside(prev):
                out.append(cross(prev, cur))
        return out

    def at_x(x):
        return lambda a, b: (x, a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]))

    def at_y(y):
        return lambda a, b: (a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]), y)
    for inside, cross in ((lambda p: p[0] >= x0, at_x(x0)), (lambda p: p[0] <= x1, at_x(x1)),
                          (lambda p: p[1] >= y0, at_y(y0)), (lambda p: p[1] <= y1, at_y(y1))):
        poly = clip(poly, inside, cross) if poly else poly
    return poly


def _polygon_area(poly):
    x, y = np.asarray(poly, float).T
    return .5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def grip_center(q):
    pose = forward_kinematics(q)
    return np.asarray(pose["position_mm"]) + np.asarray(pose["rotation_matrix"]) @ np.asarray(TOOL)


def reference_offset(model=None, board=None, reference_path=ap.REFERENCE_PATH):
    """参考帧拍摄时方块中心相对夹爪中心（J6 前腕部坐标系，mm）：收敛后两者应保持这一关系。"""
    data = json.loads(Path(reference_path).read_text(encoding="utf-8"))
    capture = data.get("board_at_capture")
    if board is None and isinstance(capture, str):
        # 参考帧是 10-05 摆放下拍的：用那次的纸面位姿（tests/fixtures/<摆放名>/board_in_base_vision_active.json）
        board = load_board_transform(ROOT / "tests" / "fixtures" / capture / "board_in_base_vision_active.json")
    board = np.asarray(load_board_transform() if board is None else board, float)
    top = np.asarray(data["cube_board_mm"], float)
    center = (board @ np.r_[top[0], top[1], top[2] + 12.5, 1.0])[:3]      # 纸面 z 向下：顶面 −25 → 中心 −12.5
    q = np.asarray(data["grasp_joints"], float)
    r5 = np.asarray(forward_kinematics(q)["T_base_wrist_before_j6"], float)[:3, :3]
    return r5.T @ (center - grip_center(q))


def sim_reference_box(q_ref, offset5, *, model=None, mount_delta=None, yaw=0.0):
    """仿真用参考帧：真实相机下方块按参考关系放在夹爪前时看到的框（实机对应夹住方块实拍的 closed_box）。"""
    r5 = np.asarray(forward_kinematics(q_ref)["T_base_wrist_before_j6"], float)[:3, :3]
    center = grip_center(q_ref) + r5 @ offset5
    sim = TrackSim(q_ref, lambda t: (center, yaw), model=model, mount_delta=mount_delta, noise=0.0, area_noise=0.0)
    return sim.box_at(0.0)


def simulate(q0, cube, *, mount_delta=None, reference_box=None, profile=None, board=None, sim_kw=None, **params):
    """跑一遍板端跟踪代码（真实标定模型 + 仿真相机与关节）；返回 (结果, 仿真 IO, 参数)。"""
    model = ap._model()
    offset5 = reference_offset(model)
    if reference_box is None:
        reference_box = sim_reference_box(q0, offset5, model=model, mount_delta=mount_delta)
    if profile is None:
        profile = sim_profile()
    p = track_params(q0, reference_box, board=board, profile=profile, model=model, **params)
    io = TrackSim(q0, cube, model=model, mount_delta=mount_delta, **dict(sim_kw or {}))
    res = board_namespace()["_tk_servo"](p, io)
    res["offset5_mm"] = offset5.tolist()
    return res, io, p


def sim_profile():
    """仿真 / 测试用碰撞包络：与实机放行同一份（证据门放行后的副本），不含占位方块。"""
    from tools.grasp import auto_grasp as ag

    profile = json.loads(ag.OVERRIDE_PROFILE_PATH.read_text(encoding="utf-8"))
    profile.update(measured=True, measurement_source="offline_simulation_only")
    return ag._without_placeholder_cube(profile)


def grasp_error_mm(q, cube_center, offset5):
    """方块中心相对“夹爪中心 + 参考关系”的偏差（mm，底座系）：0 = 与夹住时相同的相对位置。"""
    r5 = np.asarray(forward_kinematics(q)["T_base_wrist_before_j6"], float)[:3, :3]
    return np.asarray(cube_center, float) - (grip_center(q) + r5 @ np.asarray(offset5, float))


# ---------------------------------------------------------------- 电脑端：与板端通信
def board_source():
    import hashlib

    from tools.servo.feasibility import COMMON
    from tools.servo.servo_hud import HUD

    from tools.servo.stream_approach import APS
    from tools.servo.tele_stream import TELE

    # APS：斜向接近的流式执行（_aps_run），复用这里的流式 IO；TELE：主动臂实时跟随，复用安全检查。共用一份粘贴的代码
    source = ap.compact_source(COMMON + ap.ALIGN + HUD + ap.BOARD_IO + TRACK + APS + TELE)
    return source, hashlib.sha1(source.encode("utf-8")).hexdigest()[:12]


def paste_source(repl, source, tag, plain_fallback=True):
    """把板端代码粘到板上执行。先试压缩（zlib + base64，约为原文的四成，板上 deflate 解压后 exec）：
    10-24 跟踪 + 流式接近约 90 KB，原样粘贴要 11～12 s（实机：观察位到跟踪开始的长等待）；板上没有 deflate 或解压出错
    就原样粘贴。不写 SD 卡。返回 "packed" / "plain"。"""
    import base64
    import zlib

    # 按 bytes 字面量发（SD 卡上的 binascii.py 只收 bytes，10-24 传 str 报错）。解码优先用固件内置的 ubinascii：
    # 11-05 实测 40 KB 内置 1 ms、binascii.py 1271 ms（10-24 记的“解码 1.1 s”就是它）。换了代码参数缓存一并清空
    packed = base64.b64encode(zlib.compress(source.encode("utf-8"), 9))
    tail = "_TK_PC = {}\n_TK_SRC_TAG = %r\n" % tag
    try:
        repl.exec("import deflate as _dfl, io as _dio\n"
                  "try:\n    import ubinascii as _dba\nexcept ImportError:\n    import binascii as _dba\n"
                  "exec(_dfl.DeflateIO(_dio.BytesIO(_dba.a2b_base64(%r)), _dfl.ZLIB).read().decode())\n" % packed
                  + tail)
        return "packed"
    except RuntimeError:
        if not plain_fallback:
            raise
        repl.exec(source + tail)
        return "plain"


# 板上按摘要缓存的参数组数：模式 A 跟踪、斜向接近、模式 B、主动臂跟随各一组，来回切换不再重发
PARAM_SLOTS = 6
# 进出 raw REPL 的等待（fast_upload.RawRepl 默认 0.2 s）：每次板端调用进出各一回，到位后开始跟踪、
# 跟踪结束到闭合夹爪都要等它。11-06 实机（不动臂）板端调用与普通 RPC 交替：视觉停着 30 轮、视觉开着先借相机
# 15 轮，0.05 s 都没有读错，每次调用 0.47 → 0.18～0.25 s。视觉开着又不借相机时 0.2 s 和 0.05 s 都偶尔传错
# （SyntaxError，板子忙时 raw-paste 丢字节，原来就有）：所以板端调用先借相机，预热只在视觉停着时做
BOARD_SETTLE_S = 0.05


def _probe(repl, tag, key):
    """一次往返查板上代码版本和参数缓存：(代码是当前版本, 这组参数已缓存)。"""
    out = repl.exec("print('V=' + repr(globals().get('_TK_SRC_TAG')) + ' K=' + repr(%r in globals().get('_TK_PC', {})))"
                    % key)
    return ("V=%r" % tag) in out, "K=True" in out


def _store_params(repl, key, packed, plain):
    store = ("_TK_PC = globals().get('_TK_PC') or {}\n"
             "if len(_TK_PC) >= %d:\n    _TK_PC.clear()\n"
             "_TK_PC[%r] = %%s\n" % (PARAM_SLOTS, key))
    try:
        repl.exec(store % packed)
    except RuntimeError:
        repl.exec(store % repr(plain))


def prewarm(port):
    """空闲时把板端代码先粘到板上（工作台连上 K230、普通视觉停着时调用，不动臂、不碰视觉和相机）。
    K230 重启后第一次伺服 / 跟随要先粘约 45 KB 压缩代码（11-06 实测 4.55 s），挪到空闲时做。
    压缩粘贴失败不退回原样粘贴（100 KB、约 9 s 占着串口），抛出，用到时 _board_call 照常处理。
    返回 "cached" / "packed"。"""
    from tools.nn.fast_upload import RawRepl

    source, tag = board_source()
    repl = RawRepl(port)
    repl.settle_s = BOARD_SETTLE_S
    repl.enter()
    try:
        current, _ = _probe(repl, tag, None)
        return "cached" if current else paste_source(repl, source, tag, plain_fallback=False)
    finally:
        repl.exit()


def _board_call(port, call, timeout_s, on_event=None, params=None):
    """同 approach_servo._board_call（先暂停普通视觉再粘贴、APEV 事件边读边解析），另加 Ctrl-C：给板子发 \\x03。"""
    from tools.nn.fast_upload import RawRepl

    source, tag = board_source()
    repl = RawRepl(port)
    repl.settle_s = BOARD_SETTLE_S
    repl.enter()
    try:
        for attempt in range(3):
            try:
                repl.exec(ap.PAUSE_VISION)
                break
            except RuntimeError:
                if attempt == 2:
                    raise
        current, cached = _probe(repl, tag, params[0] if params is not None else None)
        if not current:
            paste_source(repl, source, tag)
            cached = False
        if params is not None and not cached:
            # 大参数按摘要缓存在板上（call_packed）：同一组参数第二次起不再经串口下发
            _store_params(repl, *params)

        def result(timeout):
            try:
                return ap._stream_result(repl, max(timeout, timeout_s), on_event)
            except KeyboardInterrupt:
                print("\n已中止：通知板端停止跟踪（停在当前位置）……")
                port.write(b"\x03")
                # 板端在减速停下、退出流式：期间重复的停止只提示，不再发 \x03（10-24 实机停止按了两次，
                # 第二次打断了退出流式）
                for _ in range(10):
                    try:
                        return ap._stream_result(repl, 30, on_event)
                    except KeyboardInterrupt:
                        print("正在停止，等臂停稳（重复的停止已忽略）")
                return ap._stream_result(repl, 30, on_event)

        repl._result = result
        out = repl.exec("print('AP=' + repr(%s))" % call)
    finally:
        repl.exit()
    match = re.search(r"^AP=(.*)", out, re.S | re.M)
    if not match:
        raise RuntimeError("板端没有返回结果：%r" % out[-400:])
    return ast.literal_eval(match.group(1).strip())


# 参考帧像素数允许的帧间波动：10-23 实机夹住静止方块时框宽只抖 1 px，色块像素数却在 ±9% 内跳（取中位数）
PIXEL_SPREAD_MAX = .15


def _window_stats(a):
    box = np.median(a[:, :4], axis=0)
    pixels = float(np.median(a[:, 4]))
    return box, pixels, float(np.max(np.abs(a[:, :4] - box))), float(np.max(np.abs(a[:, 4] - pixels)) / pixels)


def _inside(box):
    x, y, w, h = box
    return not (x <= 1 or x + w >= IMAGE_W - 1 or y <= DETECTION_ROI[1] + 1 or y + h >= IMAGE_H - 2)


def fetch_board_jpeg(port, path, var="_tk_jpeg"):
    """把板端全局变量里的 JPEG 读回电脑（只读）；没有返回 None。"""
    from tools.nn.fast_upload import RawRepl
    from tools.servo.snap_frame import _call, fetch_bytes

    repl = RawRepl(port)
    repl.enter()
    try:
        size = int(_call(repl, "len(globals().get(%r) or b'')" % var, "SZ"))
        if not size:
            return None
        data = fetch_bytes(repl, var, size)
    finally:
        repl.exit()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_bytes(data)
    return path


def summarize_capture(rows, n):
    """板端拍到的帧（t, x, y, w, h, 像素；也接受不带 t 的旧格式）→ (参考 dict, 问题列表)。

    取最后一段连续 n 帧满足：框稳定（≤ 3 px）、像素数稳定（≤ 8%）、四边（含下沿）都在画面里；
    找不到就按最后 n 帧报告问题。"""
    if len(rows) < max(5, n // 2):
        return None, ["只检测到 %d 帧（需要 ≥ %d）：方块不在画面里或颜色阈值不对" % (len(rows), max(5, n // 2))]
    a = np.asarray(rows, float)
    if a.shape[1] == 6:
        a = a[:, 1:]
    m = min(n, len(a))
    chosen = None
    for end in range(len(a), m - 1, -1):
        box, pixels, spread, pix_spread = _window_stats(a[end - m:end])
        if spread <= 3 and pix_spread <= PIXEL_SPREAD_MAX and _inside(box):
            chosen = (box, pixels, spread, pix_spread)
            break
    problems = []
    if chosen is None:
        box, pixels, spread, pix_spread = _window_stats(a[-m:])
        if spread > 3 or pix_spread > PIXEL_SPREAD_MAX:
            problems.append("方块没拿稳：最后 %d 帧框最大偏差 %.1f px、像素数 %.0f%%（要求 ≤ 3 px、≤ %.0f%%）" %
                            (m, spread, 100 * pix_spread, 100 * PIXEL_SPREAD_MAX))
        if not _inside(box):
            problems.append("方块框 %s 碰到画面边缘：参考帧要整块在画面里" % np.round(box, 1).tolist())
        if not problems:
            problems.append("没有连续 %d 帧同时满足稳定与不出画面" % m)
    else:
        box, pixels, spread, pix_spread = chosen
    ref = {"box": [round(float(v), 2) for v in box], "pixels": round(pixels, 1), "frames": m,
           "box_spread_px": round(spread, 2), "pixel_spread": round(pix_spread, 4)}
    return ref, problems


def import_capture_reference(record_path, color=None):
    """capture_reference.py 的记录（臂下去夹住纸上的方块、闭合帧）→ 跟踪参考（框 + 像素数）。

    10-23 实机：手持 / 手放方块拍参考都不合理（悬空拿不稳、放纸上臂又够不着），改用这条现成流程。"""
    record = json.loads(Path(record_path).read_text(encoding="utf-8"))
    if record.get("status") != "completed":
        raise GraspPreflightError("参考帧记录未完成：%s" % record.get("status"))
    color = (color or record["color"]).upper()
    if record["color"].upper() != color:
        raise GraspPreflightError("参考帧是 %s 方块，不是 %s" % (record["color"], color))
    rows = [(h[2], h[3], h[4], h[5], h[6]) for h in record["closed"]["hits"] if h is not None]
    ref, problems = summarize_capture(rows, min(len(rows), 10))
    if problems:
        raise GraspPreflightError("参考帧不可用：" + "；".join(problems))
    ref.update(color=color, joints=record.get("at_grasp_joints"), time=record["time"],
               source=_display_path(record_path), cube_board_mm=record.get("cube_board_mm"),
               note="track_servo 参考：capture_reference 夹住纸上方块时的闭合帧框与像素数（深度用面积）")
    path = reference_path(color)
    path.write_text(json.dumps(ref, ensure_ascii=False, indent=1), encoding="utf-8")
    return ref, path


def capture_hud_params(start_q, model=None):
    """拍参考时 LCD 用的界面参数：准星 = 模型预测“方块中心在夹爪中心”时的框上沿中点（只作摆放提示，参考以实拍为准）。"""
    model = model or ap._model()
    K = intrinsics(model)
    T5c = wrist_camera(start_q[4], model)
    grip_c = T5c[:3, :3].T @ (np.asarray(TOOL) - T5c[:3, 3])
    u, v, w = (float(x) for x in features(K, grip_c))
    h = w * 100.0 / 87.0                    # 10-18 参考帧夹住方块时的框高宽比
    return {"feature": [[round(u, 1), round(v - h / 2, 1)]], "roi": [list(DETECTION_ROI)], "tol_px": 3.0,
            "max_mm": 30.0, "dwell_ms": 0, "lost_timeout_ms": 2500, "hud_path": [[0.0, round(w)]],
            "hud_path_fmt": ["standoff %.0f mm", "w %.0f px"], "hud_corr_title": "TRACK ERROR",
            "hud_corr_fmt": "error %.1f / %.0f mm", "hud_box": [[round(u - w / 2), round(v - h / 2),
                                                                 round(u + w / 2), round(v + h / 2)]]}


def capture_reference(port, color, start_q, place_s=10, n=15, hold_ms=2000):
    """拍跟踪参考：夹爪夹住方块拍，不用人悬空拿稳；不动臂，只发夹爪闭合 / 张开两条指令。

    LCD 倒数 place_s 秒（实时画面 + 准星）：用户把方块放进张开的两指之间、对准准星，手托方块底部、
    手指别伸进两指夹口；到 0 夹爪闭合（用户松手）→ 记 hold_ms 内每帧 → LCD 倒数 3 s 后张开（用户在下面接住）。
    取最后一段连续 n 帧稳定、整块在画面里的中位数，写跟踪参考。"""
    from cli.gripper_settings import GRASP_PULSE_US

    from tools.servo.capture_reference import OPEN_PULSE_US

    print("看着 LCD：%d s 内把 %s 方块放进张开的两指之间、对准准星（手托底部，手指别伸进夹口）；"
          "倒数到 0 夹爪会夹住，之后松手；再过约 3 s 夹爪张开，请在下面接住方块" % (place_s, color), flush=True)
    p = capture_hud_params(start_q)
    out = _board_call(port, "_tk_capture(%r, %r, %d, %d, %d, %d)" % (color, p, place_s, GRASP_PULSE_US,
                                                                     OPEN_PULSE_US, hold_ms), timeout_s=place_s + 60)
    grips = out.get("grips", [])
    stats = out.get("stats", {})
    names = {"capture": "放方块", "settle": "夹紧", "grip": "记录", "release": "张开前"}
    print("各阶段检出：" + "；".join("%s %d/%d 帧%s" % (
        names.get(k, k), v["hits"], v["frames"], "" if v["last"] is None else "，最后框 %s" % v["last"])
        for k, v in stats.items()), flush=True)
    ref, problems = summarize_capture(out["rows"], n)
    if len(grips) != 2 or grips[-1].get("last_cli_pulse_us") != OPEN_PULSE_US:
        problems.append("夹爪没有确认张开回 %d μs（%s）" % (OPEN_PULSE_US, grips))
    else:
        print("夹爪：闭合 %d μs → 张开 %d μs，均已确认" % (GRASP_PULSE_US, OPEN_PULSE_US), flush=True)
    if problems:
        raise GraspPreflightError("参考帧未保存：" + "；".join(problems))
    ref.update(color=color, joints=[round(float(v), 3) for v in out["q"]], time=time.strftime("%Y-%m-%d %H:%M:%S"),
               close_pulse_us=GRASP_PULSE_US, frames_seen=len(out["rows"]),
               note="track_servo 参考：夹爪夹住方块时的色块框与像素数（深度用面积）")
    path = reference_path(color)
    path.write_text(json.dumps(ref, ensure_ascii=False, indent=1), encoding="utf-8")
    return ref, path


def render_sim_preview(out_dir, *, every=12):
    """仿真一段“静止 → 晃动 → 静止”的手持方块，按事件回放 LCD 伺服界面（servo_hud.render_preview），写 PNG。"""
    from tools.grasp import auto_grasp as ag
    from tools.servo import servo_hud

    q0 = list(ag.BOARD_OBSERVATION_POSES[0])
    cube = demo_motion(q0)
    res, io, p = simulate(q0, cube, duration_s=18.0, emit_every=1)
    frames, _ = servo_hud.render_preview(p, io.events, out_dir, color="BLUE", every=every)
    return frames, res, io, p


def demo_motion(q0, model=None):
    """演示轨迹：方块停在夹爪前方约 70 mm（0～6 s，逼近收敛），左右晃 ±35 mm、0.3 Hz（6～10 s，退回远留距跟随），
    再停下（重新逼近）。"""
    r5 = np.asarray(forward_kinematics(q0)["T_base_wrist_before_j6"], float)[:3, :3]
    start = grip_center(q0) + r5 @ (reference_offset(model) + [0.0, 0.0, 70.0]) + np.array([0.0, 15.0, 0.0])

    def cube(t):
        s = t / 1000.0
        dy = 35.0 * math.sin(2 * math.pi * .3 * (s - 6.0)) if 6.0 <= s < 10.0 else 0.0
        return start + np.array([0.0, dy, 0.0]), 0.0
    return cube


# ---------------------------------------------------------------- 实机
# ---------------------------------------------------------------- 一轮跟踪（命令行与上位机两种模式共用）
def session_params(runner, current, color, *, board, profile, io=TRACK_DEFAULTS["io"], speed=20.0,
                   accel=TRACK_DEFAULTS["stream_max_acc"], img_lag=None, joints=None, workspace=TRACK_DEFAULTS["workspace"],
                   j1_window=None, emit=print, record=None, width_depth=False, check_protocol=True, **overrides):
    """按当前姿态与参考帧生成板端参数并做跟踪前检查（不动臂）；返回 (p, 参考帧信息, 问题列表)。
    record 不为 None 时先把参考帧信息写进去（后面出错也能在记录里看到用的是哪一帧）。
    io = stream 时核对主控协议档案（须流式固件）。overrides 直接覆盖 TRACK_DEFAULTS（留距、稳定时间、死区等）。"""
    from tools.grasp.auto_grasp import GraspPreflightError

    ref_box, ref_source, ref_j5 = load_reference_box(color)
    ref_joints = None
    if overrides.get("plane_mm") is not None:
        ref_joints = load_reference_joints(color)
    if width_depth:
        # 只用框宽算深度（不用色块像素数）：模式 A 收到留距 0 时方块平放、正对，框宽稳定；像素数受暗侧面阈值、
        # 张开 / 闭合手指遮挡影响（参考帧是闭合夹住时拍的），10-24 仿真用面积会停在离纸约 54 mm 处
        ref_box = list(ref_box[:4]) + [None]
    reference = {"box": ref_box, "source": ref_source, "j5_deg": ref_j5, "width_depth": bool(width_depth),
                 "joints": ref_joints}
    if record is not None:
        record["reference"] = reference
    if ref_j5 is None:
        emit("提示：参考帧没有记录拍摄时的关节角，参考关系按起点 J5 换算")
    if ref_box[4] is None and not width_depth:
        emit("提示：没有 %s 的跟踪参考，深度按框宽估计（方块转动时偏差大）；建议先 --capture-reference" % color)
    io_overrides = {"io": io}
    if io == "stream":
        # check_protocol=False：调用方已查过（模式 A 在展开前查一次，参数在展开途中后台算好）
        profile_name = (runner.value("__import__('dummy_controller').get_controller().protocol.profile")
                        if check_protocol else "stream")
        if profile_name != "stream":
            raise GraspPreflightError("主控固件没有流式接口（协议档案 %s）：刷流式固件或用 --io movej" % profile_name)
        io_overrides.update(stream_max_vel=speed, stream_max_acc=accel, max_lead_deg=STREAM_MAX_LEAD_DEG,
                            img_lag_ms=STREAM_IMG_LAG_MS)
    else:
        # 点位模式没有流式参数：模式覆盖里的流式项（如模式 A 的 stream_ff）不下发
        overrides = {k: v for k, v in overrides.items() if not k.startswith("stream_")}
    if img_lag is not None:
        io_overrides["img_lag_ms"] = img_lag
    io_overrides.update(workspace=workspace)
    if joints is not None:
        io_overrides["joints"] = list(joints)
    if j1_window is not None:
        window = list(dict(TRACK_DEFAULTS, **WORKSPACES[workspace])["window_deg"])
        window[0] = j1_window
        io_overrides["window_deg"] = window
    io_overrides.update(overrides)
    p = track_params(list(current), ref_box, board=board, profile=profile, reference_j5=ref_j5,
                     reference_joints=ref_joints, **io_overrides)
    p["arm_s"] = int(p["duration_s"] + p["search_timeout_ms"] / 1000.0 + 30)    # 时长从锁定算，前面最多搜索这么久
    return p, reference, check_params(p)


def _compact(value, digits=7):
    """下发用：浮点收到 digits 位有效数字（相机安装表 7 位足够，误差远小于 0.01 mm），其余原样。"""
    if isinstance(value, bool) or value is None or isinstance(value, (int, str)):
        return value
    if isinstance(value, float):
        return float("%.*g" % (digits, value))
    if isinstance(value, dict):
        return {k: _compact(v, digits) for k, v in value.items()}
    if isinstance(value, tuple):
        return tuple(_compact(v, digits) for v in value)
    if isinstance(value, list):
        return [_compact(v, digits) for v in value]
    if hasattr(value, "tolist"):
        return _compact(value.tolist(), digits)
    return value


def pack_args(value):
    """板端调用里的大参数 → “_tk_unpack(b'...')” 表达式：约为原文的四分之一（24 KB → 约 6 KB）。
    按 bytes 字面量发（ubinascii 和 SD 卡上的 binascii.py 都收 bytes）。"""
    import base64
    import zlib

    return "_tk_unpack(%r)" % base64.b64encode(zlib.compress(repr(_compact(value)).encode("utf-8"), 9))


def call_packed(port, name, p, *args, timeout_s, on_event=None):
    """_board_call(name(p, *args))：p 按内容摘要缓存在板上（_TK_PC，最多 PARAM_SLOTS 组），摘要相同就不再下发；
    不同时压缩下发，板上解压失败（没有 deflate 等）就原样下发。模式 A 每次都从主观察位起、参数相同，第二次起约 0 s；
    11-05 起多组并存：跟踪、斜向接近、主动臂跟随来回切换也不再重发（以前只缓存一组，换一种就重发约 8 KB）。"""
    import hashlib

    text = repr(_compact(p))
    key = hashlib.sha1(text.encode("utf-8")).hexdigest()[:16]
    tail = "".join(", %r" % (a,) for a in args)
    return _board_call(port, "%s(_TK_PC[%r]%s)" % (name, key, tail), timeout_s=timeout_s, on_event=on_event,
                       params=(key, pack_args(p), p))


def run_board_tracking(port, p, color, speed, *, on_event=None, emit=print):
    """板端跟踪一轮（会动臂，夹爪不动）；主控保护停机 / 板端异常抛 GraspPreflightError（停在原地），其余返回结果。"""
    from tools.grasp.auto_grasp import GraspPreflightError

    result = call_packed(port, "_tk_run", p, color, speed, timeout_s=p["arm_s"] + 30, on_event=on_event)
    emit("跟踪结束：%s；%s Hz，首次收敛 %s ms，最大领先 %s°，安全限制 %s 次" %
         (result.get("status"), result.get("hz"), result.get("centered_ms"), result.get("max_lead_deg"),
          result.get("limits")))
    if result.get("stream"):
        st = result["stream"]
        emit("流式：交换 %s 次（下发 %s、保持 %s 其中慢帧补发 %s、被拒 %s），往返最短 %s µs / 最长 %s µs，结束 %s" %
             (st.get("exchanges"), st.get("sends"), st.get("idles"), st.get("keepalives"), st.get("rejects"),
              st.get("min_rtt_us"), st.get("max_rtt_us"), st.get("end")))
    if result.get("slow_ms"):
        emit("各环节最长耗时 ms：%s" % result["slow_ms"])
    if result.get("status") == "halted":
        raise GraspPreflightError("主控流式看门狗 / 保护停机（%s），臂已减速停下；先查原因再回起点" %
                                  result.get("why_value"))
    if result.get("status") == "error":
        raise GraspPreflightError("板端跟踪异常（%s），停在原地等待人工处理" % result.get("error"))
    return result


def return_to_start(runner, port, p, start, profile, board):
    """跟踪结束后回起点：路线逐点过跟踪安全检查（必要时分两段），每段再过抓取同一套扫掠检查。返回 (结束关节, 路线)。"""
    from tools.grasp import auto_grasp as ag
    from tools.servo.servo_hud import phase_expression

    after = np.asarray(ag._stable_joints(port), float)
    start = np.asarray(start, float)
    if np.max(np.abs(after - start)) < .3:
        return after.tolist(), []
    runner.value(phase_expression("Return to Start", "Tracking finished - returning to start pose", "amber", after))
    from tools.servo.servo_modes import _plan_safe_lift_j2

    lifted = _plan_safe_lift_j2(after, profile, board)
    if lifted is not None:
        delta = float(np.max(np.abs(lifted - after))) + 1.0
        runner.arm()
        try:
            runner.move(lifted, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回起点（先安全抬离桌面）",
                        max_joint_delta_deg=max(delta, 20.0), max_j2_delta_deg=delta, max_j3_delta_deg=delta)
        finally:
            runner.lock()
        after = np.asarray(ag._stable_joints(port), float)
    if abs(after[5] - start[5]) > .5:
        # 先只转 J6 回起点角（只转夹爪；照样过扫掠检查）：跟踪安全检查不给 J6 窗口，
        # 10-24 实机 J6 被甩到 −14° 停下时整条回起点路线都被拒
        wrist = after.copy()
        wrist[5] = start[5]
        ag._validate_swept_path(after, wrist, profile, board, "回起点（先转回 J6）")
        runner.arm()
        try:
            runner.move(wrist, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回起点（先转回 J6）",
                        max_joint_delta_deg=abs(after[5] - start[5]) + 1.0)
        finally:
            runner.lock()
        after = np.asarray(ag._stable_joints(port), float)
    route = return_route(p, after.tolist(), start.tolist())
    if route is None:
        raise ag.GraspPreflightError("回起点路线（直线 / 分两段）都没通过安全检查，臂停在原地：请用控制台手动处理")
    prev = after
    for goal in route:
        ag._validate_swept_path(prev, goal, profile, board, "回起点")
        prev = np.asarray(goal, float)
    runner.arm()
    try:
        prev = after
        for k, goal in enumerate(route):
            delta = float(np.max(np.abs(np.asarray(goal) - prev))) + 1.0
            runner.move(goal, ag.OBSERVATION_MOTION_SPEED_DEG_S, "回起点" if k == len(route) - 1 else "回起点（第一段）",
                        max_joint_delta_deg=delta, max_j2_delta_deg=delta, max_j3_delta_deg=delta)
            prev = np.asarray(goal, float)
    finally:
        runner.lock()
    return after.tolist(), route


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--color", default="BLUE", help="红块可能被肤色误检，手持跟踪建议蓝 / 绿")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--execute", default="", help="会动臂：须填 I_UNDERSTAND_MOTION")
    parser.add_argument("--plan-only", action="store_true", help="只检查参数与起点，不动臂")
    parser.add_argument("--simulate", action="store_true", help="只在电脑上仿真并输出 LCD 界面预览，不连板子")
    parser.add_argument("--capture-reference", action="store_true",
                        help="拍跟踪参考：方块放进两指之间、夹爪夹住拍，再张开（不动臂，开合夹爪须 --execute）")
    parser.add_argument("--lcd-check", type=int, default=None, metavar="SECONDS",
                        help="只读自检：按跟踪同一路径开相机与 LCD 界面若干秒并检测方块，取回一张画面")
    parser.add_argument("--countdown", type=int, default=None,
                        help="拍参考时放方块的倒数秒数（LCD 显示，默认 10）")
    parser.add_argument("--speed", type=float, default=20.0, help="关节速度上限 °/s（≤ 30）")
    parser.add_argument("--io", choices=("stream", "movej"), default=TRACK_DEFAULTS["io"],
                        help="下发方式：stream = 主控流式接口（须流式固件）；movej = 点位 move_j")
    parser.add_argument("--accel", type=float, default=TRACK_DEFAULTS["stream_max_acc"],
                        help="流式模式关节加速度上限 °/s²（≤ 300）")
    parser.add_argument("--img-lag", type=float, default=None,
                        help="图像比关节滞后 ms（流式模式按主控时间戳；stream_bench camlag 实测后填）")
    parser.add_argument("--duration", type=float, default=60.0, help="跟踪时长 s（≤ 300）")
    parser.add_argument("--standoff-far", type=float, default=TRACK_DEFAULTS["standoff_far_mm"])
    parser.add_argument("--standoff-final", type=float, default=TRACK_DEFAULTS["standoff_final_mm"],
                        help="方块静止后最终留距 mm（0 = 夹爪中心与方块重合）")
    parser.add_argument("--min-height", type=float, default=TRACK_DEFAULTS["min_height_mm"])
    parser.add_argument("--joints", default="1235",
                        help="参与控制的关节编号（1 起）：1235 = J1～J3 + J5（默认）、123 = 锁腕（10-23 版）、12345 再加 J4")
    parser.add_argument("--workspace", choices=sorted(WORKSPACES), default=TRACK_DEFAULTS["workspace"],
                        help="free = 不限纸面（默认）；paper = 夹爪中心限在纸面盒、J1～J3 离起点 ±45°（10-23 版）")
    parser.add_argument("--j1-window", type=float, default=None,
                        help="需要时收紧 J1：离起点最多转多少度（free 默认不限，只受固件 ±170° 限位；0～340）")
    parser.add_argument("--stop-on-center", action="store_true", help="第一次收敛就结束（默认继续跟踪到时长结束）")
    args = parser.parse_args(argv)
    if args.simulate:
        out = OUT / ("preview_%s" % time.strftime("%Y%m%d_%H%M%S"))
        frames, res, io, _ = render_sim_preview(out)
        print("仿真：%s，%s Hz，首次收敛 %s ms；界面预览 %d 张 → %s" %
              (res["status"], res["hz"], res["centered_ms"], len(frames), out))
        return 0
    if not args.plan_only and args.lcd_check is None and args.execute != "I_UNDERSTAND_MOTION":
        parser.error("会动臂或开合夹爪：须 --execute I_UNDERSTAND_MOTION（或用 --plan-only / --simulate）")
    if (not 0 < args.speed <= 30 or not 0 < args.duration <= 300 or not 0 <= args.standoff_final <= args.standoff_far
            or not 40 <= args.min_height <= 200):
        parser.error("速度 ≤ 30°/s、时长 ≤ 300 s、0 ≤ 最终留距 ≤ 远留距、离纸高度 40～200 mm")
    if not 0 < args.accel <= 300 or (args.img_lag is not None and not 0 <= args.img_lag <= 200):
        parser.error("加速度 ≤ 300°/s²、图像滞后 0～200 ms")
    if not re.fullmatch(r"[1-5]+", args.joints) or args.j1_window is not None and not 0 < args.j1_window <= 340:
        parser.error("--joints 只能是 1～5 的数字（如 1235）、--j1-window 0～340°")
    joint_set = sorted(set(int(c) - 1 for c in args.joints))

    from tools.grasp import auto_grasp as ag

    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy

    from tools.servo.servo_hud import RELEASE_EXPRESSION, phase_expression

    color = args.color.upper()
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "color": color, "status": "started",
              "mode": "operator_override_unverified", "gripper_commands": 0, "args": vars(args), "events": []}
    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    runner = ag.GraspRunner(port, emit=print)
    board = load_board_transform()
    start = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
    try:
        enter_friendly_repl(port)
        if args.lcd_check is not None:
            prepare_hot_deploy(port, stop_vision=True)
            print("屏幕自检 %d s：请看 LCD 是否亮起、有没有实时画面与 Display Check 字样（不动臂、不动夹爪）" %
                  args.lcd_check, flush=True)
            info = _board_call(port, "_tk_lcdcheck(%r, %d)" % (color, args.lcd_check), timeout_s=args.lcd_check + 60)
            record.update(status="lcd_checked", lcd_check=info)
            print("自检：%s" % info)
            jpeg = fetch_board_jpeg(port, OUT / ("lcdcheck_%s.jpg" % time.strftime("%Y%m%d_%H%M%S")))
            print("画面：%s" % jpeg)
            return 0
        if args.capture_reference:
            if args.execute != "I_UNDERSTAND_MOTION":
                raise GraspPreflightError("拍参考会开合夹爪：须 --execute I_UNDERSTAND_MOTION")
            prepare_hot_deploy(port, stop_vision=True)
            grip = runner.value("__import__('local_gripper').status()")
            if grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active"):
                raise GraspPreflightError("夹爪未确认张开（%s），请先张开" % grip)
            here = np.asarray(ag._stable_joints(port), float)
            ref, path = capture_reference(port, color, here.tolist(), place_s=args.countdown or 10)
            record["gripper_commands"] = 2
            record.update(status="reference_captured", reference=ref)
            print("参考已保存 %s：框 %s，像素 %.0f（%d 帧，偏差 %.1f px）" %
                  (path, ref["box"], ref["pixels"], ref["frames"], ref["box_spread_px"]))
            return 0
        if runner.value("__import__('dummy_controller').get_controller().state") != "READY":
            raise GraspPreflightError("Dummy 未就绪")
        prepare_hot_deploy(port, stop_vision=True)
        current = np.asarray(ag._stable_joints(port), float)
        if np.max(np.abs(current - start)) > START_TOLERANCE_DEG:
            raise GraspPreflightError("起点须在主观察位 %s 附近（当前 %s）" %
                                      (start.tolist(), np.round(current, 2).tolist()))
        grip = runner.value("__import__('local_gripper').status()")
        record["gripper_status"] = grip
        if not args.plan_only and (grip.get("last_cli_pulse_us") != 2000 or not grip.get("pwm_active")):
            raise GraspPreflightError("夹爪未确认张开（%s）；本脚本不发夹爪指令，请先张开" % grip)
        p, _, problems = session_params(
            runner, current.tolist(), color, board=board, profile=profile, record=record, io=args.io, speed=args.speed,
            accel=args.accel, img_lag=args.img_lag, joints=joint_set, workspace=args.workspace,
            j1_window=args.j1_window, standoff_far_mm=args.standoff_far, standoff_final_mm=args.standoff_final,
            min_height_mm=args.min_height, duration_s=args.duration, stop_on_center=args.stop_on_center)
        record.update(params={k: v for k, v in p.items() if k != "profile"}, problems=problems)
        if problems:
            raise GraspPreflightError("跟踪前检查未通过，未动臂：" + "；".join(problems))
        print("检查通过：控制 %s，工作区 %s，远留距 %.0f mm → 最终 %.0f mm，关节窗口 ±%s°，夹爪中心离桌 ≥ %.0f mm，"
              "速度 ≤ %.0f°/s" % ("、".join("J%d" % (j + 1) for j in p["joints"]), p["workspace"], p["standoff_far_mm"],
                                p["standoff_final_mm"], p["window_deg"], p["min_height_mm"], args.speed))
        if p["workspace"] == "free":
            reach = ("只受固件限位 ±170°" if p["window_deg"][0] >= 340.0 else
                     "可离起点 ±%.0f°" % p["window_deg"][0])
            print("自由工作区：不限纸面、不设关节转角窗口（J1 %s，其余关节也只受固件限位）。"
                  "请确认臂周围整圈桌面没有杂物、线缆够长不会被扯到或缠绕" % reach)
        if args.plan_only:
            record["status"] = "planned"
            return 0
        print("开始跟踪 %.0f s：把 %s 方块拿到相机前；Ctrl-C 随时停止（停在原地后回起点）" % (args.duration, color))
        last = {}

        def on_event(ev):
            record["events"].append(ev)
            text = describe_event(ev)
            if text != last.get("text"):
                last["text"] = text
                print("  [%5.1f s] %s" % (ev.get("t", 0) / 1000.0, text))

        record["result"] = run_board_tracking(port, p, color, args.speed, on_event=on_event)
        record["after_joints"], record["return_route"] = return_to_start(runner, port, p, start, profile, board)
        record["status"] = "completed"
    except BaseException as error:
        record.update(status="aborted", error="%s: %s" % (type(error).__name__, error))
        print("停止：%s%s" % (error, "" if args.capture_reference else "（跟踪不发夹爪指令）"))
        try:
            runner.lock()
        except Exception:
            pass
        raise
    finally:
        try:
            runner.value(RELEASE_EXPRESSION)
        except Exception:
            pass
        port.close()
        record["motion_commands_sent"] = runner.motion_count
        OUT.mkdir(parents=True, exist_ok=True)
        path = OUT / ("track_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print("记录：", path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
