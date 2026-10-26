"""斜向接近的流式执行（10-24）：规划与全部安全检查同 approach_servo，执行改成连续推进 + 每帧视觉修正。

approach_servo._ap_servo 是流式固件之前写的：每一步“move_j → 等关节到位 → 停 dwell → 取一帧 → 修正 / 前进一个点”，
一帧约 0.7 s（10-24 实机 16 个点 19.2 s）。这里板端每帧（约 30 Hz）：

* 取帧 → 检测（同 _ApIO.detect 口径：框左右沿中点、上沿）；拍照时刻的实测关节按主控时间戳插值（图像滞后 img_lag_ms）。
* 拍照时刻的姿态在路径上的位置：在最近的已下发指令（路径参数 s、修正 off、关节）连成的折线上找离实测关节最近的点，
  得到 (si, offi)。误差 est = offi + J⁻¹(实测特征 − 目标特征(si))：方块相对规划位置的位移（含参考帧过渡），
  与路径参数无关，所以不怕臂在途中。
* 控制：off ← off + min(1, gain_rate·dt)·(est − off)（在已下发修正上算，不重复叠加在途指令）；本帧对准
  （|est − offi| ≤ approach_gate_mm）才让 s 以 path_pts_s 连续前进；目标关节离实测不超过主控的领先上限。
* 状态与判据同 _ap_servo（APPROACH / TRACK、移动两次确认、修正超限 replan、丢失、末点收敛、不稳定），帧数换成时间。
* 末点：s 到末点、臂停稳（实测离目标 ≤ settle_deg）、像素误差 ≤ tol_px 持续 settle_ms = 收敛；
  之后退出流式（减速停下、回点位模式），再按原来的 _ap_roll 原地转正手指。
* 电脑端 Ctrl-C：板端停在原地返回 stopped（auto_grasp 按取消处理，不再自动移动）。

修正量范围、路径扫掠与目标方块检查都沿用规划时的检查（approach_servo.check_plan：路径点之间、修正满幅 8 方向）；
连续推进时的中间姿态在相邻两个已检查姿态之间（同一修正），与原来逐点移动走的是同一段关节直线。
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _path in (ROOT, ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from tools.servo import approach_servo as ap  # noqa: E402

# 流式执行的参数（板端读 p.get，缺省同下）。时间单位 ms，速度按路径点（相邻点 5 mm）
# 10-24 第一次实机（grasp_9b254ecb…）：方块静止，但前两次各 5 次误判“方块在动”后退回。原因是速度前馈（stream_ff 1.0）
# 让主控按上一段速度外推、臂冲过最新目标，而拍照姿态只在已下发指令折线上找、表示不了冲过头 → 姿态估计落后、
# 误差被当成方块移动；图像滞后实测约 60 ms（用记录拟合，31 ms 是跟踪自开相机时的值）。改：不加前馈、允许外推、
# 滞后 60 ms、整体放慢（用户要求“再慢一点、再稳一点”），移动确认 300 ms。
STREAM_DEFAULTS = {
    "path_pts_s": 2.5,          # 对准时沿路径前进的速度：2.5 点/s ≈ 12.5 mm/s
    "gain_rate": 2.5,           # 修正量每秒收敛的比例（时间常数 0.4 s；图像 + 关节滞后约 0.1 s）
    "settle_ms": 300,           # 末点误差 ≤ tol_px 且臂停稳持续这么久 = 收敛
    "settle_deg": .2,           # 臂停稳：J1～J5 实测离目标
    "final_ms": 8000,           # 到末点后最多等这么久收敛
    "confirm_ms": 300,          # 移动 / 修正超限要持续这么久才确认（原来是连续 2 帧，约 1.5 s）
    "track_rate_mm_s": 6.0,     # TRACK 横向跟随速度（原来每帧 2 mm、约 0.75 s 一帧 ≈ 2.7 mm/s）
    "backoff_pts_s": 3.0,       # TRACK 原路后退速度
    "edge_nudge_mm_s": 3.0,     # 上沿截断时沿接近方向前补的速度
    "hist_n": 60,               # 位移估计历史帧数（速度窗口仍按 speed_window_ms）
    "stable_frames_s": 12,      # TRACK 判静止的帧数（原来 4 帧）
    "img_lag_ms": 60,           # 图像比主控时间戳滞后（10-24 借用普通视觉相机时由实机记录拟合 60 ms）
    "wide_ratio": 1.12,         # 框宽比最近 20 帧的低位值（按规划宽度归一）宽出这么多就当作框进了别的东西、这帧不用
    "stream_timeout_ms": 300, "stream_max_acc": 20.0, "stream_ff": 0.0, "stream_history": 256,
    "stream_keepalive_ms": 120, "max_lead_deg": 4.0, "joints": [0, 1, 2, 3, 4, 5], "joint_wait_ms": 5,
    "free_j6": False,           # 路径里的 J6 对齐角要照下发（跟踪才让 J6 跟随实测）
}

APS = r'''
def _aps_at(seq, s):
    n = len(seq)
    if s <= 0:
        return seq[0]
    if s >= n - 1:
        return seq[n - 1]
    i = int(s)
    f = s - i
    a, b = seq[i], seq[i + 1]
    if isinstance(a[0], list):
        return [[a[j][m] + f * (b[j][m] - a[j][m]) for m in range(len(a[j]))] for j in range(len(a))]
    return [a[j] + f * (b[j] - a[j]) for j in range(len(a))]

def _aps_q(p, s, off):
    q, jq = _aps_at(p['q'], s), _aps_at(p['jq'], s)
    return [q[i] + jq[i][0] * off[0] + jq[i][1] * off[1] for i in range(6)]

def _aps_locate(hist, q):
    # 已下发指令 (s, off, 关节) 连成的折线上离实测关节 q（J1～J5）最近的点 → (s, off, 残差°)。
    # 最后一段允许沿运动方向外推到 2 倍：臂冲过最新目标时姿态估计不被卡在折线端点（10-24 实机误判移动的原因）
    best = None
    for i in range(len(hist)):
        a = hist[i]
        b = hist[i + 1] if i + 1 < len(hist) else a
        d = [b[2][j] - a[2][j] for j in range(5)]
        dd = sum(v * v for v in d)
        f = 0.0
        if dd > 1e-9:
            f = max(0.0, min(2.0 if i == len(hist) - 2 else 1.0, sum((q[j] - a[2][j]) * d[j] for j in range(5)) / dd))
        r = max(abs(q[j] - a[2][j] - f * d[j]) for j in range(5))
        if best is None or r < best[0]:
            best = (r, a[0] + f * (b[0] - a[0]), [a[1][0] + f * (b[1][0] - a[1][0]), a[1][1] + f * (b[1][1] - a[1][1])])
    return best[1], best[2], best[0]

def _aps_servo(p, io):
    g = p.get
    n = len(p['q'])
    last = n - 1 - g('stop_before_end', 0)
    slide_from = min(g('slide_from', last), last)
    model = g('feature_model', p['feature'])
    sizes = g('box_w', None)
    move_mm, stable_n = g('move_mm', 4.0), g('stable_frames_s', 12)
    hud = getattr(io, 'hud', None)
    ka = io.keepalive if hasattr(io, 'keepalive') else None
    off = [0.0, 0.0]
    s, state = 0.0, 'APPROACH'
    q_cmd = _aps_q(p, s, off)
    sent = [(0.0, [0.0, 0.0], q_cmd)]
    log, hist, wr = [], [], []
    anchor, tracks = None, 0
    lost_since, seen_t, moving_since, retreat_to, stable_since = None, None, None, None, None
    out_since, over_since, good_since, final_since = None, None, None, None
    edge_pts, err, status, saturated = 0.0, None, None, False
    box, d, est, e, why, val = None, None, None, None, 'start', None
    t0 = io.now()
    now, last_t, iters, last_why, hz = 0, None, 0, None, None
    while status is None:
        iters += 1
        now = io.now() - t0
        dt = 0.0 if last_t is None else (now - last_t) / 1000.0
        if last_t is not None and now > last_t:
            hz = 1000.0 / (now - last_t) if hz is None else .8 * hz + 200.0 / (now - last_t)
        last_t = now
        fault = io.fault() if hasattr(io, 'fault') else None
        if fault is not None:
            status, why, val = 'halted', 'halted', fault
            break
        si = sent[-1][0]
        hit = io.sense_ap(_ap_roi(p['roi'][min(last, int(round(si)))], box))
        if ka is not None:
            ka()
        qm = io.joints()
        qi = io.q_at(io.t_frame - g('img_lag_ms', 31))
        si, offi, resid = _aps_locate(sent, qi)
        why, val, e = None, None, None
        seen = getattr(io, 'last_box', None) if hit is not None else None
        clipped_top = False
        if hit is not None and seen is not None and (seen[1] <= 0 or seen[0] <= 0 or seen[0] + seen[2] >= 400):
            clipped_top = seen[1] <= 0 and seen[0] > 0 and seen[0] + seen[2] < 400
            hit, why, val = None, 'edge', None
        if hit is not None and sizes is not None and seen is not None:
            ratio = seen[2] / max(1.0, _aps_at([[w] for w in sizes], si)[0])
            if ratio < g('min_w_ratio', .5) or ratio > g('max_w_ratio', 2.0):
                hit, why, val = None, 'size', round(ratio, 2)
            elif len(wr) >= 6 and ratio > g('wide_ratio', 1.12) * sorted(wr)[len(wr) // 4]:
                # 框突然变宽（方块旁边的东西 / 暗侧面被一起框进来，左沿不动、右沿跳）：这一帧不用。
                # 10-24 实机末点框宽在 97 / 120 px 间来回跳，框中心跳 6 px，修正量随之左右摆、8 s 收不下来
                hit, why, val = None, 'size', round(ratio / sorted(wr)[len(wr) // 4], 2)
            else:
                wr.append(ratio)
                if len(wr) > 20:
                    wr.pop(0)
        advance = False
        if hit is None and clipped_top and state == 'APPROACH' and s < slide_from:
            # 上沿出画面 = 方块比预测更远：沿接近方向往前补（受 max_mm 限幅），截断期间最多前进 edge_advance 个点
            lost_since = None
            off[0] = min(p['max_mm'], off[0] + g('edge_nudge_mm_s', 3.0) * dt)
            if edge_pts < g('edge_advance', 3):
                advance = True
                why, val = 'edge_adv', int(s)
            else:
                why, val = 'edge_nudge', round(off[0], 1)
        elif hit is None:
            good_since, out_since = None, None
            if lost_since is None:
                lost_since = now
            if now - lost_since > g('lost_timeout_ms', 2500):
                status, why, val = 'lost', 'lost', now - lost_since
            elif why is None:
                why = 'miss'
        else:
            lost_since, seen_t, box, edge_pts = None, now, seen, 0.0
            tf, tm, inv = _aps_at(p['feature'], si), _aps_at(model, si), _aps_at(p['jfeat_inv'], si)
            e = [hit[0] - tf[0], hit[1] - tf[1]]
            r = _ap_mul(inv, e)
            rm = _ap_mul(inv, [hit[0] - tm[0], hit[1] - tm[1]])
            est = [offi[0] + r[0], offi[1] + r[1]]
            d = [offi[0] + rm[0], offi[1] + rm[1]]
            hist.append((now, d))
            if len(hist) > g('hist_n', 60):
                hist.pop(0)
            win = [h for h in hist if now - h[0] <= g('speed_window_ms', 1500)]
            speed = 0.0
            if len(win) >= 2 and win[-1][0] > win[0][0]:
                speed = _ap_dist(win[-1][1], win[0][1]) * 1000.0 / (win[-1][0] - win[0][0])
            if anchor is None:
                anchor = [d[0], d[1]]
            dev = _ap_dist(d, anchor)
            need = (est[0] ** 2 + est[1] ** 2) ** .5
            if need > p['max_mm']:
                saturated = True
                if over_since is None:
                    over_since = now
                if now - over_since >= g('confirm_ms', 100):
                    status, why, val = 'replan', 'replan', round(need, 1)
                else:
                    why, val = 'jump', round(need, 1)
            elif state == 'APPROACH':
                over_since = None
                moving = dev > move_mm or speed > g('move_speed_mm_s', 3.0)
                if moving and out_since is None:
                    out_since = now
                elif not moving:
                    out_since = None
                if moving and now - out_since >= g('confirm_ms', 100):
                    state, moving_since, good_since, retreat_to, stable_since = 'TRACK', now, None, None, None
                    why, val = 'moving', round(max(dev, speed), 1)
                    tracks += 1
                    if tracks > g('max_tracks', 4):
                        status, why, val = 'unstable', 'restless', tracks
                elif moving:
                    good_since = None
                    why, val = 'suspect', round(max(dev, speed), 1)
                else:
                    a = min(1.0, 3.0 * dt)
                    anchor = [anchor[0] + a * (d[0] - anchor[0]), anchor[1] + a * (d[1] - anchor[1])]
                    off = [off[0] + min(1.0, p['gain_rate'] * dt) * (est[0] - off[0]),
                           off[1] + min(1.0, p['gain_rate'] * dt) * (est[1] - off[1])]
                    if s >= last:
                        if final_since is None:
                            final_since = now
                        err = (e[0] ** 2 + e[1] ** 2) ** .5
                        still = max(abs(qi[i] - q_cmd[i]) for i in range(5)) <= g('settle_deg', .2) and \
                            max(abs(qm[i] - q_cmd[i]) for i in range(5)) <= g('settle_deg', .2)
                        if err <= p['tol_px'] and still:
                            if good_since is None:
                                good_since = now
                        else:
                            good_since = None
                        if good_since is not None and now - good_since >= g('settle_ms', 300):
                            status, why, val = 'converged', 'converged', round(err, 2)
                        elif now - final_since > g('final_ms', 8000):
                            status, why, val = 'not_converged', 'not_converged', round(err, 2)
                        else:
                            why, val = 'final', round(err, 2)
                    else:
                        aligned = (r[0] ** 2 + r[1] ** 2) ** .5 <= g('approach_gate_mm', 2.5)
                        why = 'adv' if aligned else 'align'
                        advance = aligned
            else:
                over_since, out_since = None, None
                window = hist[-stable_n:]
                spread = None
                if len(window) >= stable_n:
                    mx = _ap_med([w[1][0] for w in window])
                    my = _ap_med([w[1][1] for w in window])
                    spread = max([_ap_dist(w[1], [mx, my]) for w in window])
                if spread is None or spread > g('stable_mm', 1.2):
                    stable_since = None
                elif stable_since is None:
                    stable_since = max(window[0][0], moving_since)
                if stable_since is not None and now - stable_since >= g('stable_ms', 1200):
                    state, anchor, good_since, final_since, retreat_to = 'APPROACH', [mx, my], None, None, None
                    stable_since = None
                    why, val = 'stable', round(spread, 2)
                elif now - moving_since > g('wait_timeout_ms', 15000):
                    status, why, val = 'unstable', 'unstable', now - moving_since
                else:
                    step = g('track_rate_mm_s', 6.0) * dt
                    if speed > g('track_speed_mm_s', 20.0):
                        why, val = 'fast', round(speed, 1)
                    else:
                        why = 'track'
                        off[1] += max(-step, min(step, est[1] - off[1]))
                        if est[0] < off[0]:
                            off[0] += max(-step, est[0] - off[0])
                    if (off[0] - est[0] > g('gap_tol_mm', 2.0) or s >= slide_from) and retreat_to is None:
                        retreat_to = max(0.0, s - g('backoff_steps', 3))
                    if retreat_to is not None and s > retreat_to:
                        s = max(retreat_to, s - g('backoff_pts_s', 3.0) * dt)
                        why, val = 'backoff', int(s)
        if status is None and (now > g('budget_ms', 600000) or iters >= g('max_iters_s', 20000)):
            status, why, val = 'timeout', 'timeout', now
        norm = (off[0] ** 2 + off[1] ** 2) ** .5
        if norm > p['max_mm']:
            off = [off[0] * p['max_mm'] / norm, off[1] * p['max_mm'] / norm]
            saturated = True
        if status is None:
            lim = io.lead_limit() if hasattr(io, 'lead_limit') else p['max_lead_deg']
            if advance:
                s_new = min(float(last), s + p['path_pts_s'] * dt)
                if max(abs(_aps_q(p, s_new, off)[i] - qm[i]) for i in range(6)) <= lim:
                    if why in ('edge_adv',):
                        edge_pts += s_new - s
                    s = s_new
            q_new = _aps_q(p, s, off)
            if max(abs(q_new[i] - qm[i]) for i in range(6)) > lim:
                # 修正 / 后退一帧走太多：朝目标走到领先上限为止（下一帧接着走），不让主控拒收
                k = lim / max(abs(q_new[i] - qm[i]) for i in range(6))
                q_new = [qm[i] + k * (q_new[i] - qm[i]) for i in range(6)]
            if max(abs(q_new[i] - q_cmd[i]) for i in range(6)) > .005:
                if io.send(q_new) is False:
                    why, val = 'limit', 'rejected'
                    q_new = list(io.target)
                q_cmd = q_new
                sent.append((s, [off[0], off[1]], q_cmd))
                if len(sent) > 40:
                    sent.pop(0)
            elif hasattr(io, 'idle'):
                io.idle(q_cmd)
        ev = {'t': now, 'k': min(n - 1, int(round(s))), 's': state, 'q': [round(v, 2) for v in qm],
              'box': box if hit is not None else None, 'e': _ap_r2(e), 'd': _ap_r2(d), 'est': _ap_r2(est),
              'off': _ap_r2(off), 'why': why, 'v': val, 'age': None if seen_t is None else now - seen_t,
              'sp': round(s, 2), 'fb': None if hz is None else '%.0f Hz' % hz}
        if hud is not None:
            hud.tick(qm)
        if (iters - 1) % g('emit_every', 3) == 0 or why != last_why or status is not None:
            io.emit(ev)
        last_why = why
        log.append((round(s, 2), None if e is None else round(e[0], 2), None if e is None else round(e[1], 2),
                    round(off[0], 3), round(off[1], 3), state, why))
        if len(log) > 400:
            log.pop(0)
    k = min(n - 1, int(round(s)))
    if status == 'converged':
        k = n - 1 - g('stop_before_end', 0)
    return {'status': status, 'offset_mm': off, 'saturated': saturated, 'log': log, 'last_step': k,
            'path_s': round(s, 3), 'final_err_px': err, 'why': why, 'why_value': val, 'target_offset_mm': _ap_r2(d),
            'state': state, 'elapsed_ms': now, 'last_seen_ms': seen_t, 't0_ms': t0, 'iters': iters,
            'hz': None if hz is None else round(hz, 1)}

class _ApsIO(_TkStreamIO):
    # 流式 IO（同跟踪：读关节 = stream_state、下发 = stream_exchange、看门狗保活）+ 斜向接近同口径的检测
    def sense_ap(self, roi):
        from media.sensor import CAM_CHN_ID_2
        if self.hud is not None:
            self.hud.set_stage('SENSE')
        img = self.s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        self.t_frame = self.now()
        self.t_frame_us = self.time.ticks_us()
        hit = _vs_blob(img, self.color, tuple(roi))
        img = None
        if hit is None:
            self.last_box = None
            return None
        self.last_box = list(hit[2:6])
        return (hit[2] + hit[4] / 2, hit[3])

def _aps_run(p, color, speed):
    io = _ApsIO(color, speed, p)
    hud = getattr(io, 'hud', None)
    io.c.arm_motion('I_UNDERSTAND_MOTION', p['arm_s'])
    res, began = None, False
    try:
        io.begin()
        began = True
        if hud is not None:
            hud.control(p, color)
        try:
            res = _aps_servo(p, io)
        except KeyboardInterrupt:
            q = list(io.api.joint_angles(True, 10))
            res = {'status': 'stopped', 'why': 'stopped', 'last_step': None, 'q_end': [round(v, 3) for v in q]}
        end = io.end()
        began = False
        res['stream'] = io.info(end)
        res['last_box'] = getattr(io, 'last_box', None)
        if res.get('status') == 'converged' and p.get('final_roll_j6') is not None:
            # 收敛后点位模式原地转正手指（与分段版同一个 _ap_roll：只动 J6，到位后再看一帧确认）
            io.api.set_joint_speed(speed)
            _ap_roll(p, io, res, p['final_roll_j6'])
            res['last_box'] = getattr(io, 'last_box', None)
        if hud is not None:
            hud.finish(res)
        res['retreated'] = False
        res['since_final_ms'] = io.now() - (res['t0_ms'] + res['elapsed_ms']) if 't0_ms' in res else None
        return res
    except Exception as error:
        if hud is not None:
            hud.finish({'status': 'error'})
        return {'status': 'error', 'error': repr(error), 'partial': res}
    finally:
        if began:
            io.end()
        io.c.disarm()
        io.hold()
        io.drain()
'''


def stream_params(params, speed, accel=STREAM_DEFAULTS["stream_max_acc"], **overrides):
    """分段版板端参数 → 流式版：加流式与连续推进参数（规划、路径点、特征、修正范围都不变）。"""
    unknown = set(overrides) - set(STREAM_DEFAULTS)
    if unknown:
        raise TypeError("未知的流式参数 %s" % sorted(unknown))
    out = dict(params, **STREAM_DEFAULTS)
    out.update(overrides)
    out.update(stream_max_vel=float(speed), stream_max_acc=float(accel))
    n = len(params["q"])
    # 板端时长上限：每点按最慢的推进 + 末点等待 + 富余
    out["arm_s"] = int(n / out["path_pts_s"] * 3 + out["final_ms"] / 1000.0 + 60)
    return out


def board_namespace():
    from tools.servo import track_servo as ts

    ns = ts.board_namespace()
    exec(APS, ns)
    return ns


class ApStreamSim:
    """流式斜向接近的电脑端替身：关节动力学与时间同 track_servo.TrackSim（指令 dead_ms 后生效、一阶滞后、限速，
    30 FPS 帧边界取帧、图像滞后 img_lag_ms），检测同 approach_servo.SimIO（真实方块 = 估计 + true_offset + motion(t)，
    真实相机可带安装误差，特征加噪声，框被画面截断）。"""

    def __init__(self, q0, cube_xy, yaw_deg, true_offset, *, mount_delta=None, noise=.3, seed=0, motion=None,
                 lose_window=(), **track_kw):
        from tools.servo import track_servo as ts

        self.sim = ts.TrackSim(q0, lambda t: None, seed=seed, **track_kw)
        self.base_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
        self.yaw, self.mount, self.noise = yaw_deg, mount_delta, noise
        self.rng = np.random.default_rng(seed + 1)
        self.motion, self.lose_window = motion, list(lose_window)
        self.events, self.last_box, self.t_frame, self.hud = [], None, 0, None

    def true_at(self, t_ms):
        extra = np.zeros(2) if self.motion is None else np.asarray(self.motion(t_ms), float)
        return self.base_xy + extra

    @property
    def target(self):
        return self.sim.target

    @property
    def sent(self):
        return self.sim.sent

    def now(self):
        return self.sim.now()

    def joints(self):
        return self.sim.joints()

    def q_at(self, t):
        return self.sim.q_at(t)

    def send(self, q):
        self.sim.send(q)

    def idle(self, q):
        self.sim._advance(self.sim.clock + self.sim.send_ms)

    def sense_ap(self, roi):
        sim = self.sim
        nxt = math.ceil((sim.clock + 1e-6) / sim.frame_ms) * sim.frame_ms
        sim._advance(nxt)
        self.t_frame = sim.now()
        t = sim.clock
        q = sim.q_true_at(t - sim.lag)
        sim._advance(sim.clock + sim.blob_ms)
        self.last_box = None
        if any(a <= t < b for a, b in self.lose_window):
            return None
        box = ap._box(self.true_at(t), self.yaw, q, mount_delta=self.mount)
        if not np.isfinite(box).all():
            return None
        box = np.clip(box, [0, 0, 0, 0], [400, 240, 400, 240])
        if box[2] - box[0] < 2 or box[3] - box[1] < 2:
            return None
        f = ap.feature(box) + self.rng.normal(0, self.noise, 2)
        if roi is not None and not (roi[0] <= f[0] <= roi[0] + roi[2] and roi[1] <= f[1] <= roi[1] + roi[3]):
            return None
        self.last_box = [int(box[0]), int(box[1]), int(box[2] - box[0]), int(box[3] - box[1])]
        return (float(f[0]), float(f[1]))

    def emit(self, ev):
        self.events.append(dict(ev))
        self.sim._advance(self.sim.clock + self.sim.emit_ms)


def simulate(cube_xy, yaw_deg, seed, true_offset, *, mount_delta=None, steps=None, speed=8.0, motion=None,
             lose_window=(), noise=.3, sim_seed=0, img_lag_ms=45, **overrides):
    """流式斜向接近仿真（与 approach_servo.simulate 同一套规划与参考帧）；返回 (结果, steps, 参数, sim)。"""
    steps = ap.plan_path(cube_xy, yaw_deg, seed) if steps is None else steps
    true_xy = np.asarray(cube_xy, float) + np.asarray(true_offset, float)
    board = ap.load_board_transform()
    target = (board @ [true_xy[0], true_xy[1], -ap.GRASP_TCP_HEIGHT_MM, 1])[:3]
    q_true = ap.solve_position_ik(target, steps[-1]["q"], ap.TOOL)["joints_deg"]
    ref = ap.feature(ap._box(true_xy, yaw_deg, q_true, mount_delta=mount_delta))
    servo_kw = {k: overrides.pop(k) for k in list(overrides) if k in ap.SERVO_DEFAULTS or k in ap.PARAM_KEYS}
    params = stream_params(ap.servo_params(steps, reference_feature=ref, **servo_kw), speed, **overrides)
    sim = ApStreamSim(steps[0]["q"], cube_xy, yaw_deg, true_offset, mount_delta=mount_delta, noise=noise,
                      seed=sim_seed, motion=motion, lose_window=lose_window, speed_deg_s=speed, img_lag_ms=img_lag_ms)
    result = board_namespace()["_aps_servo"](params, sim)
    final = sim.target
    result["final_tcp_error_mm"] = ap.tcp_error_mm(final, sim.true_at(sim.now()))
    result["events"] = sim.events
    return result, steps, params, sim
