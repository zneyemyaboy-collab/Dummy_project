"""主动臂 → 电脑 → K230 → 主控的实时通道：真机跟随 102-LD。

    .venv-workbench/Scripts/python.exe tools/servo/tele_stream.py check                # 板上空跑，不使能、不动臂
    .venv-workbench/Scripts/python.exe tools/servo/tele_stream.py bench --execute I_UNDERSTAND_MOTION
    .venv-workbench/Scripts/python.exe tools/servo/tele_stream.py report               # 汇总最近一次记录

工作台“主动臂 102-LD”面板用的是同一套函数；命令行与工作台不要同时打开串口。

分工：映射（workbench/leader.py 的关节同步）在电脑上，电脑每读到一帧主动臂就发一帧目标关节角；板端循环
（TELE）对每一帧做最终安全裁决，再喂主控流式接口（canmv/dummy_stream.py）。电脑只提供目标，不可信：

* 坏帧、旧帧丢弃；目标超范围先收进关节限位（留 limit_margin_deg），其余关节照常跟。
* 每步限速、限加速度，再钳在实测 ± 领先量（不被主控 5° 拒收），一帧错目标也走不远。
* 每步过视觉伺服同一套安全检查（track_servo._tk_check：关节、离桌高度、连杆离桌、底座立柱、碰撞包络），
  整步过不了就逐个关节走，贴着边界滑，都不行原地保持。
* 离桌高度还查刹车落点（_tl_brake）：目标在这一步突然停下，主控按加速度上限刹车还要多走 v²/2a。落点低于下限
  就不走这一步，所以靠近桌面时目标自己提前减速，贴着下限停住。下限就是面板值，不再另加固定余量。
* 电脑断线：stale_ms 没新帧就原地保持，link_end_ms 没新帧就减速停下、结束。板端循环卡死时主控看门狗
  （stream_timeout_ms）自己减速停下并锁存。

开始时先慢速同步：真机从主观察位按 sync_speed 沿直线走到主动臂的姿势，差到 sync_tol 以内才转入跟随、
放开速度上限（夹爪也从这时起跟手柄）。

帧格式（ASCII，避开 \\x03）：``seq q1..q6(0.01°) grip(‰，负数 = 不动夹爪) 校验\\n`` + 8 个换行。校验 = 前 8 个数之和
mod 9973。11-05 实测：K230 串口接收 FIFO 末尾不足 4 字节要等下一批数据或 200 ms 超时，不补字节时往返 =
帧周期 + 4 ms（40 Hz 28.7 ms、5 Hz 203 ms），补 4 个以上字节后 6.7 ms。停止帧 ``X``。

事件（板 → 电脑，APEV 行）：t ms、n 已用帧号、s 状态（W 等第一帧 / S 同步 / F 跟随 / E 结束）、e 跟踪偏差 0.1°、
q 实测 0.1°，受限时 w 原因，同步时 d 还差 0.1°，结束时 why 原因。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.servo import track_servo as ts  # noqa: E402

OUT = ROOT / "build" / "leader_tele"
FRAME_TAIL = b"\n" * 8
STOP_FRAME = b"X\n" + FRAME_TAIL
CHECK_MOD = 9973

# 映射层把夹爪中心抬到板端高度下限之上这么多：平常碰不到板端检查，手再压也只是贴着下限走
LIFT_MARGIN_MM = 3.0
# 11-05 之前刹车余量是固定的：按最高速度的 v²/2a 乘肩到夹爪中心最远 450 mm 折成高度，加在下限上（15 °/s 时
# 14.7 mm）。面板 60 mm 时夹爪中心最低约 75 mm，滑块拉到底也只有约 40 mm，用户顶桌时真机下不去。
# 现在板端按当前速度查刹车落点（_tl_brake），下限就是面板值。
# 跟随没有上限的需要（够不到天花板）；视觉跟踪的 400 mm 是为了方块留在画面里，11-05 回放里手臂抬高时大量被它挡住
MAX_HEIGHT_MM = 1000.0
# 面板离桌下限的最低值：夹爪中心离指尖 15 mm，所以 5 mm 时竖直的指尖会在桌面下 10 mm。
# 面值只是放行到哪，实际最低由板端碰撞包络（手指离桌 10 mm、含 8 mm 几何不确定度）决定：
# 竖直时夹爪中心大约停在 25 mm。再往下调不会有更低的位置，只会让 height 检查先失效。
MIN_FLOOR_MM = 5.0

STAGES = (("PREPARE", "前置检查"), ("MOVE_START", "移到主观察位"), ("CHECK", "跟随前检查"),
          ("FOLLOW", "真机跟随"), ("RETURN", "回主观察位"))

WHY_LABELS = {"stop": "操作者停止", "time": "到达最长时长", "halted": "主控保护停机", "link": "电脑断线",
              "no_frame": "没收到第一帧", "sync_timeout": "同步超时", "interrupt": "任务被取消", "error": "板端异常"}
MODE_LABELS = {"W": "等第一帧", "S": "同步中", "F": "跟随中", "E": "已结束"}

TELE_DEFAULTS = {
    "tick_ms": 20,            # 50 Hz 控制周期：提高手眼同步灵敏度，降低跟随相位滞后
    "stale_ms": 150,          # 这么久没新帧：不再朝旧目标走，原地保持
    "link_end_ms": 1000,      # 这么久没新帧：判定电脑断线，减速停下并结束
    "first_frame_ms": 3000,
    "sync_timeout_ms": 30000,
    "sync_tol_deg": 2.0,
    "ev_ms": 50,              # print 按线速阻塞（70 字节约 6 ms），事件不能太密
    "stream_timeout_ms": 300,
    "stream_ff": 1.0,         # J1～J5（50:1 谐波）1.0 全前馈，消除主控帧间外推误差造成的 33 Hz 锯齿抽动
    "stream_ff_j6": .5,       # 10-24 实机：J6 直驱前馈 1.0 时会被甩开，单独保持 0.5
    "stream_lead_s": 0.025,   # 主控内部 200 Hz 平滑速度超前 25 ms，抵消谐波电机 ~35 ms 物理相位滞后并把跟踪偏差 e 压到 <1°
    "stream_catch_up": 18.0,  # 主控给电机的追赶限速余量 °/s（固件允许 1～20 °/s，高速 58 °/s 时保证 J2/J5 追赶充裕）
    "idle_deadband_deg": .12, # 静止时滤掉 102-LD 舵机 ±0.1° 编码器抖动，停止微颤
    "goal_fc_min": 3.0,       # 自适应 One-Euro 低通最低截止频率 Hz（慢移/停手顺滑去台阶）
    "goal_fc_beta": 0.4,      # 随手速线性抬高截止频率，快速挥动几乎零滞后
    "goal_extrap_s": 0.015,   # 帧间最多 15 ms 平滑外推，消除 30 ms→20 ms 拍频空步顿挫
    "max_lead_deg": 3.5,      # 仍低于主控 5° 拒收门槛，高速巡航时少碰限幅窗口
    "j6_lead_deg": 15.0,      # J6 目标离实测的上限，见 _tl_step；主控停机线 40°，留出追赶时拉开的差
    "limit_margin_deg": 2.5,  # 主控软限位收 2°
    "grip_ms": 120, "grip_band_us": 20,
}

TELE = r'''
# ======== 主动臂实时跟随（板端）：帧 → 安全裁决 → 主控流式接口 ========
def _tl_parse(line):
    # 坏帧返回 None，否则 (seq, q°, grip‰)
    f = line.split()
    if len(f) != 9:
        return None
    try:
        v = [int(x) for x in f]
    except ValueError:
        return None
    if sum(v[:8]) % 9973 != v[8]:
        return None
    return v[0], [x / 100.0 for x in v[1:7]], v[7]

def _tl_clamp(p, q):
    # 主动臂折叠或伸直时 J2、J3 常在限位上：先收进范围，否则整帧被 _tk_check 挡住，其余关节也不动
    rs = _tk_rs()
    m = p['limit_margin_deg'] + .01
    return [max(rs.JOINT_MIN[i] + m, min(rs.JOINT_MAX[i] - m, q[i])) for i in range(6)]

def _tl_step(q, vc, goal, vg, cap, acc, dt, meas, lead, line, lead6):
    # 朝 goal 走一步，返回 (目标, 速度)。限速 cap、限加速度 acc（dt 上限 50 ms），J1～J5 再钳在实测 ± lead。
    # 目标轨迹本身就满足主控的速度、加速度上限：主控参考才贴得住目标。只限速时 J6 急加减速，参考落后目标
    # 超过 5° 被拒收（11-05 回放 120 s 被拒最多 634 次）。
    # vg：目标自身的速度。按“刹得住”算的速度是冲着静止目标去的，目标在动时会多落后 v²/2a，叠加 vg 才贴得住。
    # line：同步时各关节等比例走直线（路径可预期）；跟随时各管各的，否则落后最多的关节拖慢其余关节。
    # J6 直驱（减速比 1）、保持力小，会被甩开，要留宽窗口 lead6，只在差太大时才追着实测走：不钳时 J6 被甩开后差值
    # 一路涨到主控的 40°，保护停机（11-05 现场：1.5 s 甩了 44°）。追的时候同样限速，一步跳过去会超 5° 被拒收
    n = max(.001, min(dt, .05))
    d = [goal[i] - q[i] for i in range(6)]
    big = max(abs(x) for x in d) if line else 0.0
    out, vel = [], []
    for i in range(6):
        a = abs(d[i])
        k = a / big if big > 0 else 1.0
        ak = acc * k
        wn = (ak / 1.3) ** .5 if ak > 0.0 else 0.0
        w = min(wn * a, (1.4 * ak * a) ** .5, a / n)
        if d[i] < 0:
            w = -w
        vgi = vg[i]
        if vgi * d[i] < 0.0:
            vgi = vgi * max(0.0, min(1.0, (.8 - a) / .65))
        w = max(-cap * k, min(cap * k, w + vgi))
        x = vc[i] + max(-ak * n, min(ak * n, (w - vc[i]) * min(1.0, 2.0 * wn * n)))
        y = q[i] + x * n
        if i < 5:
            yc = max(meas[i] - lead, min(meas[i] + lead, y))
            if yc != y and (yc - q[i]) * d[i] < 0.0:
                # 跟踪误差短时增大导致 lead 收紧并把 y 往回拉时，不再下发与目标反向的速度前馈（避免 1.4 Hz 来回抽动）
                y, x = yc, 0.0
            else:
                y = yc
                x = max(-cap, min(cap, (y - q[i]) / n))
        else:
            y = max(meas[i] - lead6, min(meas[i] + lead6, y))
            x = max(-cap, min(cap, (y - q[i]) / n))
            y = q[i] + x * n
        out.append(y)
        vel.append(x)
    return out, vel

def _tl_brake(p, y, v, acc):
    # 目标在 y 处突然停下时主控参考最远到哪：按加速度上限刹车多走 v²/2a，再加主控按下发速度外推的 50 ms。
    # acc 取规划用的 0.8 倍上限，比主控真实刹车慢，落点偏保守
    k = p['stream_ff'] * .05
    return [y[i] + v[i] * abs(v[i]) / (2.0 * acc) + k * v[i] for i in range(6)]

def _tl_grip_h(p, q):
    # 夹爪中心离桌高度（与 _tk_check 的 'height' 同一口径：纸面盒外取保守平面）
    rs = _tk_rs()
    r5, o, axes = _tk_fk(q)
    grip = _tk_add(o, [r5[0][2], r5[1][2], r5[2][2]], p['tool_mm'])
    b = rs.point_board(p['board'], grip)
    h = -b[2]
    box = p['table_box_mm']
    if b[0] < box[0] or b[0] > box[2] or b[1] < box[1] or b[1] > box[3]:
        h = min(h, grip[2] - p['table_z_mm'])
    return h

def _tl_low(p, q):
    return _tl_grip_h(p, q) < p['min_height_mm']

def _tl_ok(p, q, y, v, acc):
    # y 能走：过安全检查，且从 y 按加速度上限刹车的落点也不穿过离桌高度或工具包络离纸余量。没动的关节不算速度
    why = _tk_check(p, y, q)
    if why == 'clearance' and max(abs(y[i] - q[i]) for i in range(6)) <= 2.5:
        # _tk_check 用全臂 768 mm 半径 × 六轴角变化之和算保守采样界，55 °/s 六轴联动（单步 1.1°）会凭空叠出
        # 44 mm 假余量，把距桌 20~45 mm 的 J2/J5 抬升误锁死 1.5 s。小步长（<=2.5°）改为精确校验终点 y 与
        # 中点 mid（另加 0.5 mm 弦高余量，大于 0.23 mm 真实二阶弦高），既保真安全又彻底消除近桌假卡死
        rs = _tk_rs()
        mid = [.5 * (q[i] + y[i]) for i in range(6)]
        try:
            if rs.check_pose(y, p['board'], p['profile'], .5)['safe'] and \
                    rs.check_pose(mid, p['board'], p['profile'], .5)['safe']:
                why = None
        except ValueError:
            why = 'joint'
    if why is not None:
        return why
    mv = [v[i] if y[i] != q[i] else 0.0 for i in range(6)]
    if not any(mv):
        return None
    b = _tl_brake(p, y, mv, acc)
    hb = _tl_grip_h(p, b)
    if hb < p['min_height_mm']:
        return 'height'
    if hb < 120.0:
        rs = _tk_rs()
        try:
            if not rs.check_pose(b, p['board'], p['profile'], 0.0)['safe']:
                return 'clearance'
        except ValueError:
            return 'joint'
    return None

_TL_SOFT = {'height': 0, 'link': 1, 'base': 2, 'clearance': 3}

def _tl_margins(p, q):
    # 软几何余量（mm，>=0 满足，<0 侵入深度）：(height, link, base, clearance)；硬限制不过返回 (False, None)
    rs = _tk_rs()
    q0 = p['q0']
    for i in range(6):
        if abs(q[i] - q0[i]) > p['window_deg'][i] + 1e-9:
            return False, None
        if q[i] < rs.JOINT_MIN[i] + p['limit_margin_deg'] or q[i] > rs.JOINT_MAX[i] - p['limit_margin_deg']:
            return False, None
    r5, o, axes = _tk_fk(q)
    grip = _tk_add(o, [r5[0][2], r5[1][2], r5[2][2]], p['tool_mm'])
    hs = []
    for pt in (grip, axes[3][1], axes[2][1]):
        b = rs.point_board(p['board'], pt)
        h = -b[2]
        if b[0] < p['table_box_mm'][0] or b[0] > p['table_box_mm'][2] or \
                b[1] < p['table_box_mm'][1] or b[1] > p['table_box_mm'][3]:
            h = min(h, pt[2] - p['table_z_mm'])
        hs.append((h, b))
    h, b = hs[0]
    box = p['paper_box_mm']
    if box is not None and (b[0] < box[0] or b[0] > box[2] or b[1] < box[1] or b[1] > box[3]):
        return False, None
    m_h = min(h - p['min_height_mm'], p['max_height_mm'] - h)
    m_link = min(hs[1][0], hs[2][0]) - p['link_clear_mm']
    m_base = 999.0
    for pt in (grip, axes[3][1]):
        if pt[2] < p['base_top_mm']:
            d = (pt[0] * pt[0] + pt[1] * pt[1]) ** .5 - p['base_radius_mm']
            if d < m_base:
                m_base = d
    try:
        r = rs.check_pose(q, p['board'], p['profile'], 0.0)
    except ValueError:
        return False, None
    for tag in r.get('reasons', ()):
        if tag.startswith('cube_sweep:'):
            return False, None
    if 'minimum_tool_board_clearance_mm' not in r:
        return False, None
    m_clr = r['minimum_tool_board_clearance_mm'] - r['required_clearance_mm']
    return True, (m_h, m_link, m_base, m_clr)

def _tl_escape_ok(m0, m1, idx, need_gain):
    # 单调脱困（只许退、不许进）：禁引入新越界、禁任何已越界项加深；首次脱困时受限余量须严格增大
    gain = 0.0
    for k in range(4):
        if m0[k] < 0.0:
            if m1[k] < m0[k]:
                return False
            gain += m1[k] - m0[k]
        elif m1[k] < 0.0:
            return False
    if m0[idx] >= 0.0:
        if m1[idx] < m0[idx]:
            return False
        gain += m1[idx] - m0[idx]
    return (gain > .01) if need_gain else True

def _tl_recover(p, q, to, idx, m0, axes, keepalive=None):
    # 当前位姿已略微侵入软边界（或贴在包络采样薄层）时，放行严格朝安全区退出的一步，防止死锁
    if keepalive is not None:
        keepalive()
    ok1, m1 = _tl_margins(p, to)
    if ok1 and _tl_escape_ok(m0, m1, idx, True):
        return to
    x, mx = list(q), m0
    for i in axes:
        if abs(to[i] - x[i]) > 1e-4:
            if keepalive is not None:
                keepalive()
            y = list(x)
            y[i] = to[i]
            ok1, m1 = _tl_margins(p, y)
            if ok1 and _tl_escape_ok(mx, m1, idx, x == q):
                x, mx = y, m1
    return x

def _tl_safe(p, q, to, v, acc, keepalive=None):
    # 整步过不了就逐个关节走：贴着边界滑。11-05 用实录回放：整步一挡就原地保持时，臂卡在边界上，
    # 要等手退到“直线走得通”才恢复，120 s 里 78% 的步被挡。J1、J6 这类不改高度的关节先走。
    # 仅在滑动全被挡住时才评估软几何余量，严格朝安全区退出一步以消除边界卡顿与死锁。返回 (目标, 原因或 None)
    # 12-08 实机：低空擦过 clearance 边界时 6 轴试探 + _tl_recover 最多调 ~20 次 check_pose（耗时 472~1680 ms），
    # 超过主控 300 ms 看门狗导致搬运中途误停（故障码 1）；传入 keepalive 每 80 ms 原地零速续命，零放宽安全校验。
    why = _tl_ok(p, q, to, v, acc)
    if why is None:
        return to, None
    x = list(q)
    for i in (0, 5, 3, 4, 1, 2):
        if abs(to[i] - x[i]) > 1e-4:
            if keepalive is not None:
                keepalive()
            y = list(x)
            y[i] = to[i]
            if _tl_ok(p, q, y, v, acc) is None:
                x = y
    if x == q:
        idx = _TL_SOFT.get(why)
        if keepalive is not None:
            keepalive()
        ok0, m0 = _tl_margins(p, q) if idx is not None else (False, None)
        if ok0:
            if min(m0) < 0.0:
                return _tl_recover(p, q, to, idx, m0, (1, 2, 4, 3, 0, 5), keepalive), why
            if why == 'clearance' and m0[3] < 6.0:
                return _tl_recover(p, q, to, idx, m0, (1, 2, 4), keepalive), why
    return x, why

def _tl_time(r, key, d):
    r[key] += d
    if d > r[key + '_max']:
        r[key + '_max'] = d

def _tl_ev(io, now, seq, mode, st, extra=''):
    q = [int(round(x * 10)) for x in st.joints]
    io.out("APEV {'t':%d,'n':%d,'s':'%s','e':%d,'q':[%d,%d,%d,%d,%d,%d]%s}" % (
        now, seq, mode, int(st.tracking_error_deg * 10), q[0], q[1], q[2], q[3], q[4], q[5], extra))

def _tl_loop(p, io):
    st = io.begin()
    q, vc, vg, zero = list(st.joints), [0.0] * 6, [0.0] * 6, [0.0] * 6
    goal, goal0, goal_f, grip, seq, mode, lim = None, None, None, -1, -1, 'W', None
    t0 = io.ms()
    t_step = t_mode = t_ev = t_grip = t0
    t_frame, us_last, end, sync_ms = None, None, None, None
    vmax, ff, acc = p['stream_max_vel'], p['stream_ff'], .8 * p['stream_max_acc']
    ff6 = p.get('stream_ff_j6', ff)
    rs0 = _tk_rs()
    jm = p['limit_margin_deg'] + .01
    j_lo = [rs0.JOINT_MIN[i] + jm for i in range(6)]
    j_hi = [rs0.JOINT_MAX[i] - jm for i in range(6)]
    wn0 = (acc / 1.3) ** .5 if acc > 0.0 else 0.0
    r = {'frames': 0, 'bad': 0, 'old': 0, 'ticks': 0, 'holds': 0, 'rejects': 0, 'limits': {}, 'max_gap_ms': 0,
         'max_lead': 0.0, 'grips': 0, 'read_us': 0, 'read_us_max': 0, 'check_us': 0, 'check_us_max': 0,
         'x_us': 0, 'x_us_max': 0, 'grip_us': 0, 'grip_us_max': 0, 'ev_us': 0, 'ev_us_max': 0,
         'tick_us': 0, 'tick_us_max': 0}
    ka_us = [io.us()]
    def _ka():
        u = io.us()
        if u - ka_us[0] >= 80000:
            io.exchange(q, zero)
            ka_us[0] = io.us()
    _tl_ev(io, 0, seq, mode, st)
    while end is None:
        a = io.us()
        now = io.ms()
        fresh = False
        for line in io.lines():
            if line == 'X':
                end = 'stop'
                break
            f = _tl_parse(line)
            if f is None:
                r['bad'] += 1
            elif f[0] > seq:
                seq, goal, grip = f[0], _tl_clamp(p, f[1]), f[2]
                fresh = True
                r['frames'] += 1
            else:
                r['old'] += 1
        if end is not None:
            break
        if fresh:
            if t_frame is None:
                goal_f = list(goal)
            else:
                if now - t_frame > r['max_gap_ms']:
                    r['max_gap_ms'] = now - t_frame
                db = p.get('idle_deadband_deg', 0.0)
                if db > 0.0:
                    goal = [goal0[i] if (abs(goal[i] - goal0[i]) < db and abs(vc[i]) < 1.0 and abs(vg[i]) < 1.5) else goal[i] for i in range(6)]
                # 一轮只算一次（一批到达的帧不算速度），再低通：加速/巡航时平滑抗抖，减速/停手/反向时快速衰减防过冲回弹
                w = max(.01, (now - t_frame) / 1000.0)
                nvg = []
                for i in range(6):
                    vi = (goal[i] - goal0[i]) / w
                    av = .65 if (vi * vg[i] <= 0.0 or abs(vi) < abs(vg[i])) else .25
                    nvg.append((1.0 - av) * vg[i] + av * vi)
                vg = nvg
                fc0, fcb = p.get('goal_fc_min', 0.0), p.get('goal_fc_beta', 0.0)
                if fc0 > 0.0:
                    ngf = []
                    for i in range(6):
                        fc = fc0 + fcb * abs(vg[i])
                        ap = 1.0 / (1.0 + 1.0 / (6.2831853 * fc * w))
                        ngf.append((1.0 - ap) * goal_f[i] + ap * goal[i])
                    goal_f = ngf
                else:
                    goal_f = list(goal)
            goal0, t_frame = goal, now
        if now - t0 > p['duration_ms']:
            end = 'time'
        elif mode == 'W':
            if fresh:
                mode, t_mode = 'S', now
            elif now - t0 > p['first_frame_ms']:
                end = 'no_frame'
        elif now - t_frame > p['link_end_ms']:
            end = 'link'
        elif mode == 'S' and now - t_mode > p['sync_timeout_ms']:
            end = 'sync_timeout'
        if end is not None:
            break
        if not fresh and now - t_step < p['tick_ms']:
            io.sleep_ms(1)
            continue
        b = io.us()
        _tl_time(r, 'read_us', b - a)
        dt = (now - t_step) / 1000.0
        t_step = now
        if goal is None or now - t_frame > p['stale_ms']:
            nxt, vc, lim = list(q), zero, None
            r['holds'] += 1
        else:
            lead = max(.5, min(p['max_lead_deg'], 4.5 - st.tracking_error_deg))
            if mode == 'S':
                nxt, vc = _tl_step(q, vc, goal, zero, p['sync_speed'], acc, dt, st.joints, lead, True, p['j6_lead_deg'])
            else:
                ex = p.get('goal_extrap_s', 0.0)
                age_f = min((now - t_frame) / 1000.0, ex) if ex > 0.0 and now > t_frame else 0.0
                g_use = _tl_clamp(p, [goal_f[i] + vg[i] * age_f for i in range(6)]) if age_f > 0.0 else goal_f
                vg_use = []
                for i in range(6):
                    vgi = vg[i]
                    if vgi > 0.0:
                        rem = max(0.0, j_hi[i] - q[i])
                        di = max(0.0, g_use[i] - q[i])
                        wi = min(wn0 * di, (1.4 * acc * di) ** .5)
                        vgi = min(vgi, max(0.0, (1.4 * acc * rem) ** .5 - wi))
                    elif vgi < 0.0:
                        rem = max(0.0, q[i] - j_lo[i])
                        di = max(0.0, q[i] - g_use[i])
                        wi = min(wn0 * di, (1.4 * acc * di) ** .5)
                        vgi = max(vgi, -max(0.0, (1.4 * acc * rem) ** .5 - wi))
                    vg_use.append(vgi)
                nxt, vc = _tl_step(q, vc, g_use, vg_use, p['max_speed'], acc, dt, st.joints, lead, False, p['j6_lead_deg'])
            nxt_c = _tl_clamp(p, nxt)
            if nxt_c != nxt:
                n_dt = max(.001, min(dt, .05))
                vc = [max(-vmax, min(vmax, (nxt_c[i] - q[i]) / n_dt)) if nxt_c[i] != nxt[i] else vc[i] for i in range(6)]
            nxt, lim = _tl_safe(p, q, nxt_c, vc, acc, _ka)
            if lim is not None:
                vc = [vc[i] if nxt[i] != q[i] else 0.0 for i in range(6)]
                r['limits'][lim] = r['limits'].get(lim, 0) + 1
        vel = [max(-vmax, min(vmax, (ff if i < 5 else ff6) * vc[i])) for i in range(6)]
        c = io.us()
        _tl_time(r, 'check_us', c - b)
        st = io.exchange(nxt, vel)
        ka_us[0] = io.us()
        if st.rejected:
            # 被拒不喂看门狗（10-24 实机：连续 3 帧被拒 → 300 ms 后停机）：立刻补一包保持，J1～J5 取实测
            r['rejects'] += 1
            nxt, vc = _tl_clamp(p, [st.joints[i] if i < 5 else q[i] for i in range(6)]), zero
            st = io.exchange(nxt, zero)
            ka_us[0] = io.us()
        q = nxt
        _tl_time(r, 'x_us', io.us() - c)
        r['ticks'] += 1
        for i in range(5):
            d = abs(q[i] - st.joints[i])
            if d > r['max_lead']:
                r['max_lead'] = d
        if st.halted:
            end = 'halted'
            r['fault'] = st.fault
            break
        if mode == 'S' and goal is not None and max(abs(goal[i] - q[i]) for i in range(6)) <= p['sync_tol_deg']:
            mode, t_mode, sync_ms = 'F', now, now - t0
        if mode == 'F' and grip >= 0 and now - t_grip >= p['grip_ms']:
            pulse = p['grip_close_us'] + (p['grip_open_us'] - p['grip_close_us']) * min(grip, 1000) // 1000
            if us_last is None or abs(pulse - us_last) >= p['grip_band_us']:
                g0 = io.us()
                ok_g = io.grip(pulse)
                g_dt = io.us() - g0
                _tl_time(r, 'grip_us', g_dt)
                t_grip = now
                if ok_g is not False:
                    us_last = pulse
                    r['grips'] += 1
                if g_dt > 60000:
                    st = io.exchange(q, zero)
        if now - t_ev >= p['ev_ms']:
            t_ev = now
            e = io.us()
            extra = '' if lim is None else ",'w':'%s'" % lim
            if mode == 'S' and goal is not None:
                extra += ",'d':%d" % int(10 * max(abs(goal[i] - q[i]) for i in range(6)))
            _tl_ev(io, now - t0, seq, mode, st, extra)
            _tl_time(r, 'ev_us', io.us() - e)
        _tl_time(r, 'tick_us', io.us() - a)
    now = io.ms()
    # 先报结束再减速：电脑看到 E 就不再发帧，发过来的帧落到 REPL 提示符会变成垃圾代码
    _tl_ev(io, now - t0, seq, 'E', st, ",'why':'%s'" % end)
    r.update(why=end, status={'stop': 'done', 'time': 'done', 'halted': 'halted'}.get(end, 'aborted'), seq=seq,
             sync_ms=sync_ms, elapsed_ms=now - t0)
    return r

class _TlBBGrip:
    # 12-07 零分配软 I2C 夹爪驱动（GPIO32/33 + PCA9685 Auto-Increment 4 字节突发写）：
    # 1. 绝不调用硬件 I2C0（避免松线/欠压时内核死锁 1006 ms 撞穿 300 ms 看门狗）；
    # 2. 缓存 FPIOA 与 Pin(32)/Pin(33) 并用 pin.mode(IN/OUT) 原地切方向，稳态写入零堆分配（0 闭包 / 0 构造 Pin），
    #    彻底消除此前因每帧 new Pin/闭包触发 MicroPython 130~380 ms GC 卡顿的问题（实测 99.3% 卡顿由此引起）。
    def __init__(self, m, t):
        self.m = m
        self.t = t
        self.f = m.FPIOA()
        self.Pin = m.Pin
        self.tu = getattr(t, 'ticks_us', None)
        self.td = getattr(t, 'ticks_diff', None)
        self.scl = None
        self.sda = None
        self.sda_dir = 1
        self._has_mode = False

    def _su(self, n):
        tu = self.tu
        if tu is not None:
            td = self.td
            u = tu()
            while td(tu(), u) < n:
                pass
        else:
            self.t.sleep_us(n)

    def _sda_hi(self):
        if self.sda_dir != 1:
            if self._has_mode:
                self.sda.mode(self.Pin.IN)
            else:
                self.sda = self.Pin(33, self.Pin.IN)
            self.sda_dir = 1

    def _sda_lo(self):
        if self.sda_dir != 0:
            if self._has_mode:
                self.sda.mode(self.Pin.OUT)
            else:
                self.sda = self.Pin(33, self.Pin.OUT)
            self.sda.value(0)
            self.sda_dir = 0

    def _stop(self):
        self._sda_lo()
        self._su(3)
        self.scl.value(1)
        self._su(3)
        self._sda_hi()
        self._su(3)

    def _start(self):
        self._sda_hi()
        self._su(3)
        self.scl.value(1)
        self._su(3)
        self._sda_lo()
        self._su(3)
        self.scl.value(0)
        self._su(3)

    def _tx(self, byte):
        scl = self.scl
        bit = 128
        while bit:
            if byte & bit:
                self._sda_hi()
            else:
                self._sda_lo()
            self._su(3)
            scl.value(1)
            self._su(3)
            scl.value(0)
            bit >>= 1
        self._sda_hi()
        self._su(3)
        scl.value(1)
        self._su(3)
        ack = self.sda.value()
        scl.value(0)
        return ack == 0

    def _wr1(self, reg, v0):
        self._start()
        ok = self._tx(0x80) and self._tx(reg) and self._tx(v0)
        self._stop()
        return ok

    def _wr2(self, reg, v0, v1):
        self._start()
        ok = self._tx(0x80) and self._tx(reg) and self._tx(v0) and self._tx(v1)
        self._stop()
        return ok

    def _wr4(self, reg, v0, v1, v2, v3):
        self._start()
        ok = (self._tx(0x80) and self._tx(reg) and self._tx(v0)
              and self._tx(v1) and self._tx(v2) and self._tx(v3))
        self._stop()
        return ok

    def _rd(self, reg):
        self._start()
        if not (self._tx(0x80) and self._tx(reg)):
            self._stop()
            return -1
        self._start()
        if not self._tx(0x81):
            self._stop()
            return -1
        self._sda_hi()
        scl = self.scl
        sda = self.sda
        val = 0
        for _ in range(8):
            self._su(3)
            scl.value(1)
            self._su(3)
            val = (val << 1) | (1 if sda.value() else 0)
            scl.value(0)
        self._sda_hi()
        self._su(3)
        scl.value(1)
        self._su(3)
        scl.value(0)
        self._stop()
        return val

    def write(self, us, full_check):
        f = self.f
        f.set_function(32, f.GPIO32, pu=1)
        f.set_function(33, f.GPIO33, pu=1)
        try:
            if self.sda is None:
                self.sda = self.Pin(33, self.Pin.IN)
                self._has_mode = hasattr(self.sda, 'mode')
                self.scl = self.Pin(32, self.Pin.OUT)
            elif self._has_mode:
                self.sda.mode(self.Pin.IN)
            else:
                self.sda = self.Pin(33, self.Pin.IN)
            self.sda_dir = 1
            self.scl.value(1)
            self._su(3)
            if self.sda.value() == 0:
                for _ in range(16):
                    self.scl.value(0)
                    self._su(5)
                    self.scl.value(1)
                    self._su(5)
                    if self.sda.value():
                        break
                self._su(3)
                if self.sda.value() == 0:
                    return False
            us = max(700, min(2000, int(us)))
            off = int(round(us / 20000.0 * 4096.0))
            off_l, off_h = off & 0xFF, (off >> 8) & 0x0F
            if not full_check:
                return self._wr2(0x08, off_l, off_h)
            mode1 = self._rd(0x00)
            if mode1 < 0:
                return False
            if mode1 & 0x10:
                if not (self._wr1(0xFD, 0x10) and self._wr1(0x00, 0x10)
                        and self._wr1(0xFE, 121) and self._wr1(0x00, 0x20)):
                    return False
                self.t.sleep_ms(1)
                if not (self._wr1(0x00, 0xA0) and self._wr1(0x01, 0x04)
                        and self._wr4(0x06, 0, 0, off_l, off_h) and self._wr1(0xFD, 0x00)):
                    return False
                return True
            elif not (mode1 & 0x20):
                if not self._wr1(0x00, (mode1 & 0x7F) | 0x20):
                    return False
            return self._wr4(0x06, 0, 0, off_l, off_h)
        finally:
            f.set_function(32, f.IIC0_SCL, pu=1)
            f.set_function(33, f.IIC0_SDA, pu=1)

class _TlIO:
    def __init__(self, p):
        import sys
        import time
        try:
            import uselect as select
        except ImportError:
            import select
        self.p, self.time, self.stdin, self.buf = p, time, sys.stdin, []
        self.pl = select.poll()
        self.pl.register(sys.stdin, select.POLLIN)
        self.connect()
        self.m0, self.u0 = time.ticks_ms(), time.ticks_us()

    def connect(self):
        p = self.p
        self.c = __import__('dummy_controller').get_controller()
        self.api = self.c.robot_api()
        self.ss = __import__('dummy_stream').StreamSession(
            self.api, p['stream_timeout_ms'], p['stream_max_vel'], p['stream_max_acc'], history=8)

    def ms(self):
        return self.time.ticks_diff(self.time.ticks_ms(), self.m0)

    def us(self):
        return self.time.ticks_diff(self.time.ticks_us(), self.u0)

    def sleep_ms(self, n):
        self.time.sleep_ms(n)

    def out(self, text):
        print(text)

    def lines(self):
        # 非阻塞读完已到的字节；用 list 缓冲替代逐字符字符串 +=，将串口读耗时与堆垃圾暴降 95%+
        out = []
        poll = self.pl.poll
        read = self.stdin.read
        buf = self.buf
        for _ in range(512):
            if not poll(0):
                break
            ch = read(1)
            if ch == '\n':
                if buf:
                    out.append(''.join(buf))
                    del buf[:]
            elif len(buf) < 96:
                buf.append(ch)
        return out

    def arm(self):
        self.c.arm_motion('I_UNDERSTAND_MOTION', self.p['arm_s'])

    def disarm(self):
        self.c.disarm()

    def begin(self):
        # 已在主观察位时不走点位移动，没人使能；主控只在已使能时才进流式
        ds = __import__('dummy_stream')
        if not ds.read_state(self.api).enabled:
            __import__('dummy_controller').robot_enable(True)
            self.time.sleep_ms(800)
        ds.set_tuning(self.api, lead_s=self.p.get('stream_lead_s', 0.0),
                      catch_up_deg_s=self.p.get('stream_catch_up', 8.0))
        # 进流式前先逐关节错峰写 3 遍 100% 加速度（11 ms 与主控 5 ms Tick 互质），
        # 确保 6 轴全部脱离 move_to_start 的 5% 低加速度档（避开 6 帧连发溢出 3 槽 CAN RX FIFO）
        if hasattr(self.api, 'set_joint_acc_staggered'):
            self.api.set_joint_acc_staggered(100.0, 3, 11)
        last_err = None
        for _ in range(5):
            try:
                st = self.ss.begin()
                if hasattr(self.api, 'set_joint_acc_staggered'):
                    # 流式已启动（看门狗 300 ms）：用两组不同互质间隔（9 ms / 11 ms）补写，
                    # 每遍后原地零速 exchange 清零看门狗，根治 J3 偶发 CAN 0x14 丢包停在 5% 低加速度
                    self.api.set_joint_acc_staggered(100.0, 1, 9)
                    st = self.ss.exchange(st.joints, (0.0,) * 6)
                    self.api.set_joint_acc_staggered(100.0, 1, 11)
                    st = self.ss.exchange(st.joints, (0.0,) * 6)
                else:
                    for _ in range(2):
                        self.time.sleep_ms(7)
                        self.api.set_joint_acc(100.0)
                return st
            except ds.StreamError as err:
                last_err = err
                self.time.sleep_ms(400)
        raise last_err

    def exchange(self, q, v):
        return self.ss.exchange(q, v)

    def grip(self, us):
        now = self.ms() if hasattr(self, 'm0') and hasattr(self, 'time') and hasattr(self.time, 'ticks_ms') else 0
        if now and now < getattr(self, '_grip_mute_until', 0):
            return False
        try:
            m = __import__('machine')
        except ImportError:
            m = None
        if m is not None and hasattr(m, 'FPIOA') and hasattr(m, 'Pin'):
            bb = getattr(self, '_grip_bb', None)
            if bb is None:
                bb = _TlBBGrip(m, self.time)
                self._grip_bb = bb
            cnt = getattr(self, '_grip_bb_cnt', 0)
            full_check = (not getattr(self, '_grip_ai_ready', False)) or (cnt % 25 == 0)
            try:
                ok = bb.write(us, full_check)
            except Exception:
                ok = False
            if ok:
                self._grip_ai_ready = True
                self._grip_bb_cnt = cnt + 1
                self._grip_mute_until = 0
                self._grip_fails = 0
                try:
                    lg = __import__('local_gripper')
                    lg._last_pulse_us = int(us)
                    lg._last_angle_deg = (float(us) - 700.0) * 30.0 / 1300.0
                    g = __import__('gripper')
                    if g._default_gripper is not None:
                        g._default_gripper._state = 'pulse=%dus' % int(us)
                        if g._default_gripper.pca is not None:
                            g._default_gripper.pca._all_off = False
                except Exception:
                    pass
                return True
            self._grip_ai_ready = False
            fails = getattr(self, '_grip_fails', 0) + 1
            self._grip_fails = fails
            # 退避冷却（0.5s -> 2s -> 5s）：偶发松线秒恢复，持续断电/欠压时绝不每 0.5s 拖顿机械臂
            backoff = 500 if fails == 1 else (2000 if fails == 2 else 5000)
            self._grip_mute_until = now + backoff
            return False
        try:
            __import__('local_gripper')._write_pulse(us)
            self._grip_mute_until = 0
            return True
        except OSError:
            self._grip_mute_until = now + 1500
            return False

    def end(self):
        return _TkStreamIO.end(self) if self.ss.active else None

    def last_joints(self):
        st = self.ss.last_state
        return None if st is None else list(st.joints)

    def drain(self):
        # 读掉路上的帧：残留在串口里会被 raw REPL 当成下一段代码
        quiet = self.ms()
        while self.ms() - quiet < 100:
            if self.pl.poll(0):
                self.stdin.read(1)
                quiet = self.ms()
            else:
                self.time.sleep_ms(2)

class _TlEcho:
    # 空跑的状态：实测 = 上一次目标，其余与空闲时一样
    rejected, halted, fault, tracking_error_deg = False, False, 0, 0.0

    def __init__(self, q):
        self.joints = list(q)

class _TlDry(_TlIO):
    # 空跑（tele_stream.py check）：循环、解析、安全检查、事件都走真的，每次“下发”只读一次主控状态，
    # 不申请运动授权、不进流式、不动夹爪。机械臂没上电时用 2 ms 延时代替读状态（实测均值 1.7 ms）
    def connect(self):
        self.ds = __import__('dummy_stream')
        try:
            self.api = __import__('dummy_controller').get_controller().robot_api()
        except Exception:
            self.api = None

    def arm(self):
        pass

    def disarm(self):
        pass

    def read(self):
        if self.api is None:
            self.time.sleep_ms(2)
        else:
            self.ds.read_state(self.api)

    def begin(self):
        self.read()
        return _TlEcho(self.p['q0'])

    def exchange(self, q, v):
        self.read()
        return _TlEcho(q)

    def grip(self, us):
        pass

    def end(self):
        return 'arm offline' if self.api is None else None

    def last_joints(self):
        return None

def _tl_run(p):
    io = (_TlDry if p.get('dry') else _TlIO)(p)
    io.arm()
    res = None
    try:
        try:
            res = _tl_loop(p, io)
        except KeyboardInterrupt:
            res = {'status': 'stopped', 'why': 'interrupt'}
        except Exception as error:
            res = {'status': 'error', 'why': 'error', 'error': repr(error)}
        if res['why'] in ('interrupt', 'error'):
            io.out("APEV {'t':0,'n':0,'s':'E','e':0,'q':None,'why':'%s'}" % res['why'])
        res['end'] = io.end()
        res['q_end'] = io.last_joints()
        return res
    finally:
        io.disarm()
        io.drain()
'''


def encode_frame(seq, joints, grip=-1):
    values = [int(seq)] + [int(round(float(v) * 100.0)) for v in joints] + [int(grip)]
    return ("%s %d\n" % (" ".join(str(v) for v in values), sum(values) % CHECK_MOD)).encode("ascii") + FRAME_TAIL


@dataclass
class TeleSettings:
    max_speed_deg_s: float = 30.0
    max_acc_deg_s2: float = 120.0
    sync_speed_deg_s: float = 8.0
    min_height_mm: float = 30.0        # 夹爪中心离桌下限（板端按刹车落点查）；15 mm 时竖直的指尖约贴桌
    duration_s: float = 300.0
    gripper: bool = True

    def problems(self):
        checks = (("最大关节速度", self.max_speed_deg_s, 2.0, 58.0, "°/s"),
                  ("加速度上限", self.max_acc_deg_s2, 10.0, 280.0, "°/s²"),
                  ("同步速度", self.sync_speed_deg_s, 2.0, 20.0, "°/s"),
                  ("夹爪中心离桌下限", self.min_height_mm, MIN_FLOOR_MM, 200.0, "mm"),
                  ("最长时间", self.duration_s, 5.0, 1800.0, "s"))
        return ["%s须在 %g～%g %s" % (name, low, high, unit) for name, value, low, high, unit in checks
                if not low <= value <= high]

    def floor_mm(self):
        """板端高度检查的下限。刹车多走的距离由板端按刹车落点查，不再加在这里。"""
        return self.min_height_mm

    def lift_mm(self):
        """映射层把夹爪中心抬到的离桌高度。"""
        return self.floor_mm() + LIFT_MARGIN_MM

    def to_dict(self):
        return asdict(self)


def tele_params(q0, board, profile, settings, **overrides):
    """板端参数（_tl_run 与 _tk_check 用）。不含视觉：跟随不开相机。"""
    from cli.gripper_settings import GRASP_PULSE_US

    board = np.asarray(board, float)
    corners = [board @ np.array([x, y, 0.0, 1.0]) for x in ts.PAPER_BOX_MM[0::2] for y in ts.PAPER_BOX_MM[1::2]]
    d = ts.TRACK_DEFAULTS
    p = dict(TELE_DEFAULTS,
             q0=[float(v) for v in q0], window_deg=[720.0] * 6, tool_mm=ts.TOOL[2], board=board.tolist(),
             table_box_mm=list(ts.PAPER_BOX_MM), table_z_mm=max(float(c[2]) for c in corners),
             min_height_mm=settings.floor_mm(), max_height_mm=MAX_HEIGHT_MM, paper_box_mm=None,
             link_clear_mm=d["link_clear_mm"], base_top_mm=d["base_top_mm"], base_radius_mm=d["base_radius_mm"],
             profile=profile, max_speed=float(settings.max_speed_deg_s), sync_speed=float(settings.sync_speed_deg_s),
             stream_max_acc=min(300.0, 1.25 * float(settings.max_acc_deg_s2)),
             # 主控速度与加速度上限各留 25% 余量（封顶固件 60 °/s、300 °/s²）：板端按 0.8× 规划即正好落回设定值
             stream_max_vel=min(60.0, 1.25 * max(settings.max_speed_deg_s, settings.sync_speed_deg_s)),
             duration_ms=int(1000 * settings.duration_s), grip_close_us=GRASP_PULSE_US, grip_open_us=2000)
    p.update(overrides)
    p["arm_s"] = int(settings.duration_s + (p["first_frame_ms"] + p["sync_timeout_ms"]) / 1000.0 + 60)
    return p


def board_namespace():
    """在电脑端执行板端代码（仿真与测试用；_TlIO 只定义不实例化）。"""
    ns = ts.board_namespace()
    exec(TELE, ns)
    return ns


def grip_height_fn(p, ns=None):
    """关节角 → 夹爪中心离桌高度，与板端 _tk_check 同一口径（纸面盒外取保守平面）。映射层用它抬臂。"""
    ns = ns or board_namespace()
    rs = ns["_tk_rs"]()
    box = p["table_box_mm"]

    def height(q):
        r5, origin, _ = ns["_tk_fk"]([float(v) for v in q])
        grip = ns["_tk_add"](origin, [r5[0][2], r5[1][2], r5[2][2]], p["tool_mm"])
        b = rs.point_board(p["board"], grip)
        if b[0] < box[0] or b[0] > box[2] or b[1] < box[1] or b[1] > box[3]:
            return min(-b[2], grip[2] - p["table_z_mm"])
        return -b[2]

    return height


def check_params(p, ns=None):
    """跟随前的离线检查：起点要过同一套安全检查；返回问题列表（空 = 通过）。"""
    if p.get("profile") is None:
        return ["缺少碰撞包络"]
    ns = ns or board_namespace()
    reason = ns["_tk_check"](p, list(p["q0"]), list(p["q0"]))
    if reason is not None:
        return ["起点本身不满足安全限制：%s" % ts.LIMIT_LABELS.get(reason, reason)]
    return []


class TeleChannel:
    """电脑到板端的帧通道。发帧在主动臂线程，收事件在任务线程：板端报第一个事件才开始发（否则帧会落到
    raw REPL 提示符），报结束后立刻停发。"""

    def __init__(self):
        self.port = None
        self.ready = False
        self.closed = False
        self.stop_requested = False
        self.return_home = True
        self.error = None
        self.seq = 0
        self.frames = []
        self.last_event = None
        self._lock = threading.Lock()

    def attach(self, port):
        self.port = port

    def _write(self, data):
        try:
            self.port.write(data)
            return True
        except Exception as error:       # 串口断开等：板端 link_end_ms 后自己减速停下
            self.error = "%s: %s" % (type(error).__name__, error)
            self.closed = True
            return False

    def on_event(self, event):
        self.last_event = event
        with self._lock:
            if event.get("s") == "E":
                self.closed = True
            elif not self.ready:
                self.ready = True
                if self.stop_requested:
                    self._write(STOP_FRAME)

    def send(self, joints, grip=-1):
        """发一帧目标；还没就绪或已结束返回 False。"""
        with self._lock:
            if not self.ready or self.closed or self.stop_requested:
                return False
            self.seq += 1
            if not self._write(encode_frame(self.seq, joints, grip)):
                return False
            self.frames.append([round(time.time(), 4), self.seq, [round(float(v), 2) for v in joints], int(grip)])
            return True

    def stop(self, return_home=True):
        """请求停止：板端减速停下。return_home=False 时停在原地（急停）。可以重复调用。"""
        with self._lock:
            self.return_home = self.return_home and return_home
            if self.stop_requested or self.closed:
                self.stop_requested = True
                return
            self.stop_requested = True
            if self.ready:
                self._write(STOP_FRAME)

    def close(self):
        with self._lock:
            self.closed = True

    def status(self):
        """给面板的一行状态。"""
        event = self.last_event
        if event is None:
            return "真机：准备中（前置检查、展开到主观察位）"
        text = "真机：%s" % MODE_LABELS.get(event.get("s"), event.get("s"))
        if event.get("why"):
            text += "（%s）" % WHY_LABELS.get(event["why"], event["why"])
        if event.get("d") is not None:
            text += "，还差 %.1f°" % (event["d"] / 10.0)
        if event.get("e"):
            text += " · 跟踪偏差 %.1f°" % (event["e"] / 10.0)
        if event.get("w"):
            text += " · **受限：%s**" % ts.LIMIT_LABELS.get(event["w"], event["w"])
        return text


# 读 PCA9685 的 MODE1：板端只记着上次写的脉宽，夹爪板掉线它也不知道，必须真读一次寄存器。返回 (已初始化, MODE1)。
# 不用 i2c.scan()：总线没设备时要 85 s 以上；单次读 1 s 就报错。用新建的 I2C 对象：11-05 重新接上夹爪板后，
# 旧对象读失败，新建一个就通了（旧对象随后也恢复）
GRIPPER_PROBE = (
    "(lambda m:(lambda i2c:("
    "setattr(m._default_gripper,'i2c',i2c) or setattr(m._default_gripper.pca,'i2c',i2c) "
    "if m._default_gripper and m._default_gripper.pca else None,"
    "(m._default_gripper is not None,i2c.readfrom_mem(m.PCA9685_ADDR,0,1)[0]))[1])"
    "(m.create_i2c(m.I2C_ID,m.I2C_SCL_PIN,m.I2C_SDA_PIN,m.I2C_FREQ)))(__import__('gripper'))"
)
PREFLIGHT_CHECK = (
    "(lambda c,os:(c.state,[x for x in os.listdir('/sdcard') if x in "
    "('offline_motion_test.running','offline_motion_test.enable')],c.protocol.profile))"
    "(__import__('dummy_controller').get_controller(),__import__('os'))"
)
# 夹爪板重新上电后在睡眠态、没有 PWM：重新初始化（只关通道，不发脉冲；scan=False 同样是为了不卡）
GRIPPER_REINIT = ("(lambda m:m._default_gripper.pca._init() if m._default_gripper else "
                  "setattr(m,'_default_gripper',m.Gripper(scan=False)))(__import__('gripper'))")
PCA9685_SLEEP = 0x10
# I2C0 总线解锁（11-10 实机）：夹爪板挂死时会把 SDA 持续拉低，主机侧每次传输立即 EPERM，
# 而且重启 K230 也解不开——从设备仍在拉线。做法与 STM32 那次一致：SDA 放开为输入，
# SCL 打 16 个脉冲让从设备逐位释放，再恢复 IIC0。实测解锁前 SCL=1/SDA=0，之后 SDA=1、读 MODE1 正常。
# 只碰 GPIO32(SCL)/GPIO33(SDA)，不涉及臂和夹爪动作。
GRIPPER_UNLOCK = (
    "(lambda f, m, t: (f.set_function(32, f.GPIO32), f.set_function(33, f.GPIO33), "
    "(lambda scl, sda: ("
    "[(scl.value(1), t.sleep_us(10), scl.value(0), t.sleep_us(10)) for _ in range(16)], "
    "scl.value(1), t.sleep_us(10), sda.value())[3])("
    "m.Pin(32, m.Pin.OUT), m.Pin(33, m.Pin.IN)))[2])"
    "(__import__('machine').FPIOA(), __import__('machine'), __import__('time'))")
GRIPPER_RESTORE_I2C = (
    "(lambda f: (f.set_function(32, f.IIC0_SCL, pu=1), "
    "f.set_function(33, f.IIC0_SDA, pu=1), 'restored'))(__import__('machine').FPIOA())")


def _gripper_probe_once(runner):
    """读一次 MODE1 判断板子是否在线；睡着的重新初始化。True = PWM 刚被关掉、要重新写脉宽。"""
    ready, mode = runner.value(GRIPPER_PROBE)
    if ready and not mode & PCA9685_SLEEP:
        return False
    runner.value(GRIPPER_REINIT)
    return True


def _gripper_online(runner, ag):
    """确认夹爪板真的在线；断了总线就先解锁再重试，仍不行才报错。返回 True 表示要重新写脉宽。"""
    try:
        return _gripper_probe_once(runner)
    except Exception:
        try:
            runner.value(GRIPPER_UNLOCK)
            runner.value(GRIPPER_RESTORE_I2C)
            return _gripper_probe_once(runner)
        except Exception as error:
            raise ag.GraspPreflightError(
                "夹爪板没有回应（I2C 不通，已尝试总线解锁）：查夹爪供电和接线，"
                "或取消勾选“夹爪跟随”") from error


def _preflight(port, runner, *, ag, enter_friendly_repl, prepare_hot_deploy=None, gripper=True):
    """串口与板端状态检查（合并为单次 RPC 提速）；gripper=True 时确认夹爪板在线、夹爪张开。"""
    enter_friendly_repl(port)
    state, flags, proto = runner.value(PREFLIGHT_CHECK)
    if state != "READY":
        raise ag.GraspPreflightError("Dummy 未就绪")
    if flags:
        raise ag.GraspPreflightError("脱机动作标志存在，禁止并发使用")
    if proto != "stream":
        raise ag.GraspPreflightError("主控固件没有流式接口，不能实时跟随")
    if not gripper:
        return 0
    restarted = _gripper_online(runner, ag)
    status = runner.value("__import__('local_gripper').status()")
    if not restarted and status.get("last_cli_pulse_us") == 2000 and status.get("pwm_active"):
        return 0
    runner.arm()
    try:
        opened = runner.value("__import__('local_gripper').set_pulse_us(2000)")
    finally:
        runner.lock()
    if opened.get("last_cli_pulse_us") != 2000 or not opened.get("pwm_active"):
        raise ag.GraspPreflightError("夹爪 2000 µs 张开未确认")
    time.sleep(ag.GRIP_OPEN_SETTLE_S)
    return 1


def run_session(port, settings, channel, *, emit=print, on_stage=None, on_event=None, record_dir=None,
                return_after_link=False):
    """真机跟随一整轮（会动臂）。返回记录 dict（也写到 build/leader_tele/）。

    前置检查 → 展开到主观察位 → 起点安全检查 → 板端跟随（帧由调用方经 channel 发）→ 正常停止后沿已校验路线回
    主观察位。主控保护停机、电脑断线、急停（channel.stop(return_home=False)）都停在原地。"""
    from tools.grasp import auto_grasp as ag
    from tools.servo import servo_modes
    from tools.servo.servo_hud import RELEASE_EXPRESSION
    from tools.upload_canmv_files import enter_friendly_repl, prepare_hot_deploy   # 安装版没有 tools 源码路径

    problems = settings.problems()
    if problems:
        raise ag.GraspPreflightError("参数不合格：" + "；".join(problems))
    stage = on_stage or (lambda key: None)
    record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "mode": "tele", "status": "started",
              "settings": settings.to_dict(), "events": [], "frames": []}
    ag.require_no_board_alignment_hold()
    profile = ag.require_operator_override_evidence()
    runner = ag.GraspRunner(port, emit=emit)
    board = ts.load_board_transform()
    start = np.asarray(ag.BOARD_OBSERVATION_POSES[0], float)
    try:
        stage("PREPARE")
        record["gripper_commands"] = _preflight(port, runner, ag=ag, enter_friendly_repl=enter_friendly_repl,
                                                prepare_hot_deploy=prepare_hot_deploy, gripper=settings.gripper)
        stage("MOVE_START")
        current = servo_modes.move_to_start(runner, port, start, profile, board, speed=25.0, settle=False)
        stage("CHECK")
        p = tele_params(current.tolist(), board, profile, settings)
        record["params"] = {k: v for k, v in p.items() if k != "profile"}
        problems = check_params(p)
        if problems:
            raise ag.GraspPreflightError("跟随前检查未通过，未进入跟随：" + "；".join(problems))
        if channel.stop_requested:
            raise ag.GraspPreflightError("开始跟随前已停止")
        emit("开始真机跟随：速度上限 %.0f °/s，同步 %.0f °/s，夹爪中心离桌 ≥ %.0f mm，最长 %.0f s" %
             (settings.max_speed_deg_s, settings.sync_speed_deg_s, settings.min_height_mm, settings.duration_s))
        stage("FOLLOW")
        mode = [None]

        def event(ev):
            record["events"].append(ev)
            channel.on_event(ev)
            if ev.get("s") != mode[0]:
                mode[0] = ev.get("s")
                emit("跟随状态：%s%s" % (MODE_LABELS.get(mode[0], mode[0]),
                                     "（%s）" % WHY_LABELS.get(ev.get("why"), ev.get("why")) if ev.get("why") else ""))
            if on_event is not None:
                on_event(ev)

        channel.attach(port)
        runner.mark("tele_start")
        try:
            record["result"] = result = ts.call_packed(port, "_tl_run", p, timeout_s=p["arm_s"] + 30, on_event=event)
        finally:
            channel.close()
            runner.mark("tele_done")
            record["frames"] = channel.frames
        emit(describe_result(result))
        status, why = result.get("status"), result.get("why")
        if status == "error":
            raise ag.GraspPreflightError("板端跟随异常（%s），停在原地等待人工处理" % result.get("error"))
        if status == "halted":
            raise ag.GraspPreflightError("主控保护停机（故障码 %s），臂已减速停下；先查原因再移动" % result.get("fault"))
        if status == "aborted" and not (why == "link" and return_after_link):
            raise ag.GraspPreflightError("跟随中止（%s），臂停在原地" % WHY_LABELS.get(why, why))
        if channel.error:
            raise ag.GraspPreflightError("发帧失败（%s），臂停在原地" % channel.error)
        if not channel.return_home:
            emit("已停止，臂停在原地")
            record["status"] = "stopped_in_place"
            return record
        stage("RETURN")
        record["after_joints"], record["return_route"] = ts.return_to_start(runner, port, p, start, profile, board)
        record["status"] = "completed"
        return record
    except BaseException as error:
        record.update(status="cancelled" if isinstance(error, KeyboardInterrupt) else "aborted",
                      error="%s: %s" % (type(error).__name__, error))
        try:
            runner.lock()
        except Exception:
            pass
        raise
    finally:
        channel.close()
        try:
            runner.value(RELEASE_EXPRESSION)
        except Exception:
            pass
        record["motion_commands_sent"] = runner.motion_count
        record["timeline_s"] = runner.timeline_s
        out = OUT if record_dir is None else Path(record_dir)
        out.mkdir(parents=True, exist_ok=True)
        path = out / ("tele_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
        path.write_text(json.dumps(record, ensure_ascii=False, default=str), encoding="utf-8")
        record["record_path"] = str(path)
        emit("记录：%s" % path)


def describe_result(result):
    """板端结果 → 一行中文。"""
    limits = "、".join("%s %d 次" % (ts.LIMIT_LABELS.get(k, k), v) for k, v in (result.get("limits") or {}).items())
    return ("跟随结束：%s；帧 %s（坏帧 %s、旧帧 %s），最大帧间隔 %s ms，下发 %s 次，保持 %s 次，被拒 %s 次，"
            "安全限制 %s，最大领先 %.1f°" %
            (WHY_LABELS.get(result.get("why"), result.get("why")), result.get("frames"), result.get("bad"),
             result.get("old"), result.get("max_gap_ms"), result.get("ticks"), result.get("holds"),
             result.get("rejects"), limits or "0 次", result.get("max_lead") or 0.0))


def follow_lag(record, joints=range(5)):
    """实测跟目标差多少：扫 0～1200 ms 的时间差，取残差最小处。返回 (滞后 ms, 残差 RMS °)；数据不够返回 None。"""
    frames = record.get("frames") or []
    rows = [e for e in record.get("events") or [] if e.get("s") == "F" and e.get("q")]
    if len(frames) < 20 or len(rows) < 20:
        return None
    ft = np.array([f[0] for f in frames])
    fq = np.array([f[2] for f in frames])
    et = np.array([e["pc_time"] for e in rows])
    eq = np.array([e["q"] for e in rows]) / 10.0
    index = list(joints)
    best = None
    for lag in range(0, 1205, 5):
        target = np.stack([np.interp(et - lag / 1000.0, ft, fq[:, j]) for j in index], 1)
        rms = float(np.sqrt(np.mean((target - eq[:, index]) ** 2)))
        if best is None or rms < best[1]:
            best = (lag, rms)
    return best


def summarize(record):
    """一次跟随记录 → 中文汇总行。"""
    result = record.get("result") or {}
    lines = ["%s：%s" % (record.get("time"), record.get("status")),
             describe_result(result) if result else "没有板端结果（%s）" % record.get("error")]
    if result.get("sync_ms") is not None:
        lines.append("同步用时 %.1f s，跟随 %.1f s" % (result["sync_ms"] / 1000.0,
                                                  (result.get("elapsed_ms", 0) - result["sync_ms"]) / 1000.0))
    ticks = max(1, result.get("ticks") or 0)
    if result.get("ticks"):
        lines.append("板端每步耗时 µs：检查均值 %d / 最大 %d，下发均值 %d / 最大 %d，事件最大 %d，整步最大 %d" %
                     (result["check_us"] // ticks, result["check_us_max"], result["x_us"] // ticks, result["x_us_max"],
                      result["ev_us_max"], result["tick_us_max"]))
    lag = follow_lag(record)
    if lag is not None:
        lines.append("跟随滞后约 %d ms（含事件回传约 10 ms），时间对齐后残差 %.2f° RMS（J1～J5）" % lag)
        lines.append("  ↑ 残差是扫 0～1200 ms 最有利时间差后的 RMS，包含手比限速快时的落后，"
                     "不要当成瞬时跟踪误差；板端瞬时的跟踪偏差看记录的 e（0.1°）")

    low = lowest_grip_mm(record)
    if low is not None:
        lines.append("实测夹爪中心最低离桌 %.1f mm（板端下限 %.1f mm，面板 %s mm）" % (
            low, record["params"]["min_height_mm"], (record.get("settings") or {}).get("min_height_mm")))
    return lines


def lowest_grip_mm(record):
    """记录里实测关节（事件 q，0.1°）对应的夹爪中心最低离桌高度，与板端 _tk_check 同一口径；没有数据返回 None。"""
    p = record.get("params")
    joints = [[v / 10.0 for v in e["q"]] for e in record.get("events") or () if e.get("q") and e.get("s") == "F"]
    if not p or not joints:
        return None
    height = grip_height_fn(p)
    return min(height(q) for q in joints)


# ---------------------------------------------------------------- 命令行：空跑与自动台架
def _pump(channel, goal_at, rate_hz, stop):
    """按 rate_hz 发帧：goal_at(t) 返回 (关节, 夹爪‰) 或 None（None = 不再发帧）；t 从板端就绪算起。"""
    while not channel.ready and not channel.closed and not stop.is_set():
        time.sleep(.002)
    began = time.perf_counter()
    period = 1.0 / rate_hz
    tick = began
    while not channel.closed and not stop.is_set():
        item = goal_at(time.perf_counter() - began)
        if item is None:
            return
        channel.send(*item)
        tick += period
        time.sleep(max(0.0, tick - time.perf_counter()))


def _open_port(name):
    import serial

    from tools.upload_canmv_files import BAUDRATE

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=1.0)
    port.dtr, port.rts, port.port = False, False, name
    port.open()
    return port


def run_check(name, seconds, rate_hz):
    """板上空跑：真实循环、解析、安全检查和事件，不申请运动授权、不进流式、不动夹爪。"""
    from tools.grasp import auto_grasp as ag
    from tools.servo.servo_hud import RELEASE_EXPRESSION
    from tools.upload_canmv_files import enter_friendly_repl, prepare_hot_deploy

    profile = ag.require_operator_override_evidence()
    board = ts.load_board_transform()
    start = [float(v) for v in ag.BOARD_OBSERVATION_POSES[0]]
    settings = TeleSettings(duration_s=seconds + 2.0)
    p = tele_params(start, board, profile, settings, dry=True)
    print("起点检查：", check_params(p) or "通过")
    port = _open_port(name)
    channel = TeleChannel()
    channel.attach(port)
    stop = threading.Event()
    events = []

    def goal_at(t):
        if t > seconds:
            channel.stop()
            return None
        wave = math.sin(2.0 * math.pi * t / 4.0)
        return [start[0] + 8.0 * wave, start[1] + 5.0 * wave, start[2] - 5.0 * wave, start[3], start[4] + 6.0 * wave,
                start[5] + 10.0 * wave], 800

    def on_event(event):
        events.append(event)
        channel.on_event(event)

    thread = threading.Thread(target=_pump, args=(channel, goal_at, rate_hz, stop), daemon=True)
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=False)
        thread.start()
        record = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "status": "dry", "events": events, "frames": channel.frames}
        record["result"] = ts.call_packed(port, "_tl_run", p, timeout_s=seconds + 30, on_event=on_event)
        print("\n".join(summarize(record)))
        result = record["result"]
        if result.get("status") == "error":
            print("板端异常：%s" % result.get("error"))
            return record
        print("读帧均值 / 最大 µs：%d / %d；事件均值 %d µs；每步均值 %d µs；步数 %s；机械臂%s" %
              (result["read_us"] // max(1, result["ticks"]), result["read_us_max"],
               result["ev_us"] // max(1, len(events)), result["tick_us"] // max(1, result["ticks"]), result["ticks"],
               "未上电（读状态用延时代替）" if result.get("end") else "在线"))
        return record
    finally:
        stop.set()
        channel.close()
        try:
            ag.GraspRunner(port).value(RELEASE_EXPRESSION)
        except Exception as error:
            print("归还相机失败：%s" % error)
        port.close()


def bench_goal(start, q_offset, follow_since, script_s=20.0, grip=True):
    """台架目标：先到 start + q_offset（走同步），转入跟随后依次保持、各关节正弦、J1 阶跃（超过速度上限）。"""
    start = np.asarray(start, float)
    base = start + np.asarray(q_offset, float)

    def goal_at(_):
        began = follow_since()
        t = 0.0 if began is None else time.perf_counter() - began
        q = base.copy()
        if 2.0 <= t < 14.0:
            s = t - 2.0
            q += [12.0 * math.sin(2 * math.pi * s / 6.0), 6.0 * math.sin(2 * math.pi * s / 4.0),
                  -6.0 * math.sin(2 * math.pi * s / 4.0), 0.0, 8.0 * math.sin(2 * math.pi * s / 6.0),
                  10.0 * math.sin(2 * math.pi * s / 5.0)]
        elif 14.0 <= t < 17.0:
            q[0] += 10.0
        opening = 1000 if not 15.0 <= t < 16.5 else 700
        return None if t >= script_s else (q.tolist(), opening if grip else -1)

    return goal_at


def run_bench(name, settings, gripper=True):
    """自动台架（会动臂）：第 1 轮 同步 → 跟随 → 正弦 → 阶跃 → 停止帧 → 回主观察位；
    第 2 轮 同步 → 不再发帧（断线）→ 板端自己减速停下 → 回主观察位。人只需站在急停旁。"""
    from tools.grasp import auto_grasp as ag

    start = [float(v) for v in ag.BOARD_OBSERVATION_POSES[0]]
    port = _open_port(name)
    records = []
    try:
        for label, offset, cut_link in (("跟随、限速、停止帧", (12.0, 6.0, -6.0, 0.0, 8.0, 10.0), False),
                                        ("断线", (-8.0, 4.0, -4.0, 0.0, 5.0, 0.0), True)):
            print("=== 台架：%s ===" % label)
            channel = TeleChannel()
            stop = threading.Event()
            follow = [None]

            def on_event(event, follow=follow):
                if event.get("s") == "F" and follow[0] is None:
                    follow[0] = time.perf_counter()

            script = bench_goal(start, offset, lambda: follow[0], script_s=3.0 if cut_link else 20.0,
                                grip=gripper and not cut_link)

            def goal_at(t, script=script, channel=channel, cut_link=cut_link):
                item = script(t)
                if item is None and not cut_link:
                    channel.stop()
                return item

            thread = threading.Thread(target=_pump, args=(channel, goal_at, 40.0, stop), daemon=True)
            thread.start()
            try:
                record = run_session(port, settings, channel, on_event=on_event, return_after_link=cut_link)
            finally:
                stop.set()
            records.append(record)
            print("\n".join(summarize(record)))
    finally:
        port.close()
    return records


def latest_record(folder=OUT):
    paths = sorted(Path(folder).glob("tele_*.json"))
    return paths[-1] if paths else None


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description="主动臂实时通道：check = 板上空跑不动臂，bench = 自动台架会动臂，"
                                                 "report = 汇总记录")
    parser.add_argument("mode", choices=("check", "bench", "report"))
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--seconds", type=float, default=10.0, help="空跑时长 s")
    parser.add_argument("--rate", type=float, default=41.0, help="空跑帧率 Hz")
    parser.add_argument("--speed", type=float, default=TeleSettings.max_speed_deg_s, help="最大关节速度 °/s")
    parser.add_argument("--no-gripper", action="store_true", help="台架不动夹爪")
    parser.add_argument("--path", default=None, help="report：记录文件，默认最近一次")
    parser.add_argument("--installed", action="store_true", help="report：读安装版（Dummy K230 Studio）的记录")
    parser.add_argument("--execute", default=None, help="会动臂：须为 I_UNDERSTAND_MOTION")
    args = parser.parse_args(argv)
    if args.mode == "report":
        folder = OUT
        if args.installed:
            import os
            folder = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs" / "Dummy K230 Studio" / "_internal" /                 "build" / "leader_tele"
        path = Path(args.path) if args.path else latest_record(folder)
        if path is None:
            print("没有跟随记录")
            return 1
        print(path)
        print("\n".join(summarize(json.loads(path.read_text(encoding="utf-8")))))
        return 0
    if args.mode == "check":
        run_check(args.port, args.seconds, args.rate)
        return 0
    if args.execute != "I_UNDERSTAND_MOTION":
        print("bench 会动臂：确认工作区无人后加 --execute I_UNDERSTAND_MOTION")
        return 2
    run_bench(args.port, TeleSettings(max_speed_deg_s=args.speed, duration_s=60.0, gripper=not args.no_gripper),
              gripper=not args.no_gripper)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
