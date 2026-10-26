"""视觉伺服 LCD 界面（10-21）。

LCD 由板端驱动。伺服闭环时相机 chn0 由硬件直送 LCD 视频层，本模块在 OSD 上叠画伺服界面：
OSD3 画动画几何（角标、扫描线、锁定、准星、偏差向量，约 12 Hz），OSD2 画文字与数据（有新事件才重画）。
板端代码 ``HUD`` 与 approach_servo 的 ALIGN / BOARD_IO 一起经 raw-paste 进内存执行。

与普通视觉无缝衔接：普通视觉在运行时，伺服不停视觉、不关屏幕，而是让 vision_main 的识别循环在帧边界暂停、
借用同一个相机（vision_main.lend_camera），结束后归还（return_camera），识别循环从下一帧继续。
板上的 vision_main 不支持借用时退回旧流程（电脑端先停视觉，伺服自己开相机）。

数据来源（全部是板端真实值，没有的显示 N/A）：伺服参数 p（目标特征、ROI、模型框、路径、容差、限幅）、
每次迭代的事件 ev（与电脑端 APEV 同一份）、等关节到位期间实测的关节。界面阶段由原因码映射（_HPHASE），
闭环之后的 GRASPING / LIFTING 等由电脑端抓取流程推送（_hud_phase）。

字体：Times New Roman 正体（SD 卡 /sdcard/res/hud/times.ttf，ASCII 子集，部署时从本机 Windows 字体生成，
不随仓库分发）；粗体由正体错位叠画（板上 FreeType 换字体文件会清空字形缓存，见 _Hud._t）。
板上没有字体文件或 FreeType 不可用时退回内置点阵字体。

性能：只在“等关节到位 / dwell”空档里重画；取帧、检测、下发不等界面。任何绘制异常只把界面关掉（ok=False）。

电脑端：``render_preview`` 用 PIL 模拟板端绘图接口，按真实记录的事件回放出预览图。
"""

from __future__ import annotations

import os
from pathlib import Path

HUD = r'''
# ======== 视觉伺服 LCD 界面（只读伺服数据，不参与控制）========
try:               # 保持中的会话 {'s': 相机或 None, 'hud': _Hud, 'lent': 是否借自普通视觉}；_hud_release() 释放。
    _HUD           # 重新粘贴代码（如 _ap_back）不能把保持中的会话清掉，否则相机再也释放不了
except NameError:
    _HUD = None

_HFONT = '/sdcard/res/hud/times.ttf'
# Times New Roman 字宽（ASCII 32～126，千分之一字号），只用于对齐；字形在板上由 FreeType 渲染
_HW = (250, 333, 408, 500, 500, 833, 778, 180, 333, 333, 500, 564, 250, 333, 250, 278, 500, 500, 500, 500, 500,
       500, 500, 500, 500, 500, 278, 278, 564, 564, 564, 444, 921, 722, 667, 667, 722, 611, 556, 722, 722, 333,
       389, 722, 611, 889, 722, 722, 556, 722, 667, 556, 611, 722, 722, 944, 722, 722, 611, 333, 278, 333, 469,
       500, 333, 444, 500, 444, 500, 444, 333, 500, 500, 278, 278, 500, 278, 778, 500, 500, 500, 500, 333, 389,
       278, 500, 500, 722, 500, 500, 444, 480, 200, 480, 541)

_HC = {'accent': (72, 226, 255), 'mint': (112, 255, 202), 'amber': (255, 190, 84), 'coral': (255, 112, 112),
       'text': (238, 246, 250), 'muted': (146, 172, 186), 'line': (74, 132, 152), 'shade': (4, 12, 18),
       'ink': (6, 16, 22)}
_HALIAS = {'cyan': 'accent', 'teal': 'mint', 'red': 'coral'}

# 板端原因码 → (界面阶段, 颜色)；与 approach_servo.REASONS 一一对应
_HPHASE = {
    'start': ('Control Active', 'accent'), 'miss': ('Searching Target', 'amber'),
    'edge': ('Target at Frame Edge', 'amber'), 'size': ('Detection Rejected', 'amber'),
    'edge_adv': ('Approaching Target', 'accent'), 'adv': ('Approaching Target', 'accent'),
    'edge_nudge': ('Reacquiring Target', 'amber'),
    'roll': ('Gripper Aligned', 'mint'), 'roll_lost': ('Target Lost', 'coral'),
    'roll_moved': ('Alignment Failed', 'coral'),
    'align': ('Servo Correction', 'accent'), 'final': ('Final Alignment', 'accent'),
    'converged': ('Target Aligned', 'mint'), 'not_converged': ('Alignment Failed', 'coral'),
    'suspect': ('Motion Suspected', 'amber'), 'moving': ('Target Moving', 'amber'),
    'track': ('Visual Tracking', 'amber'), 'fast': ('Target Too Fast', 'amber'),
    'backoff': ('Backing Off', 'amber'), 'stable': ('Target Stable', 'mint'),
    'jump': ('Large Offset', 'amber'), 'replan': ('Out of Range', 'coral'),
    'lost': ('Target Lost', 'coral'), 'unstable': ('Target Unstable', 'coral'),
    'restless': ('Target Unstable', 'coral'), 'timeout': ('Servo Timeout', 'coral'),
    'retreat': ('Recovery', 'amber'),
    # 视觉伺服跟踪（track_servo）
    'search': ('Searching Target', 'amber'), 'edge_follow': ('Target at Frame Edge', 'amber'),
    'follow': ('Visual Tracking', 'accent'), 'retract': ('Backing Off', 'amber'),
    'closing': ('Closing In', 'accent'), 'centered': ('Target Centered', 'mint'), 'hold': ('Target Centered', 'mint'),
    'limit': ('Workspace Limit', 'amber'), 'done': ('Tracking Done', 'mint'), 'stopped': ('Tracking Stopped', 'amber'),
    'halted': ('Controller Halted', 'coral'), 'paused': ('Tracking Paused', 'amber'),
    'capture': ('Place the Cube', 'accent'), 'grip': ('Reference Capture', 'mint'), 'release': ('Releasing Cube', 'amber'),
}
# 每个原因码在“决策”一栏里的动作
_HACT = {'miss': 'rescan', 'edge': 'rescan', 'size': 'rescan', 'edge_adv': 'advance', 'adv': 'advance',
         'edge_nudge': 'nudge', 'roll': 'roll', 'roll_lost': 'stop', 'roll_moved': 'stop',
         'align': 'correct', 'final': 'correct', 'converged': 'done', 'not_converged': 'stop',
         'suspect': 'hold', 'moving': 'track', 'track': 'track', 'fast': 'hold', 'backoff': 'back off',
         'stable': 'resume', 'jump': 'hold', 'replan': 'stop', 'lost': 'stop', 'unstable': 'stop',
         'restless': 'stop', 'timeout': 'stop', 'retreat': 'retreat', 'start': 'start',
         'search': 'rescan', 'edge_follow': 'track', 'follow': 'track', 'retract': 'back off', 'closing': 'advance',
         'centered': 'done', 'hold': 'hold', 'limit': 'hold', 'done': 'done', 'stopped': 'stop', 'halted': 'stop',
         'paused': 'hold',
         'capture': 'place', 'grip': 'record', 'release': 'release'}
_HSTAGES = ('SENSE', 'ANALYZE', 'DECIDE', 'ACT', 'FEEDBACK')


def _hmods():
    import image, time
    from media.display import Display
    return image, time, Display


def _hdetail(why, v, ev, p):
    """底部说明：原因 + 真实数值。"""
    if why == 'miss':
        return 'No detection in search region - rescanning'
    if why == 'edge':
        return 'Box clipped by frame edge - frame skipped'
    if why == 'size':
        return 'Box width %s x plan - frame skipped' % v
    if why == 'roll':
        return 'Fingers rolled to %s deg to match the cube faces - still aligned' % v
    if why == 'roll_lost':
        return 'Target not visible after rolling the fingers'
    if why == 'roll_moved':
        return 'Target off by %s px after rolling the fingers' % v
    if why == 'edge_nudge':
        return 'Target top beyond frame - nudging forward, correction %s mm' % v
    if why in ('adv', 'edge_adv'):
        return 'Error within gate - advancing to step %d' % (ev.get('k', 0))
    if why == 'align':
        return 'Error above gate - correcting in place'
    if why == 'final':
        return 'At grasp pose - error %s px, tolerance %s px' % (v, p.get('tol_px') if p else 'N/A')
    if why == 'converged':
        return 'Converged at grasp pose - error %s px' % v
    if why == 'not_converged':
        return 'Not converged - error %s px' % v
    if why == 'suspect':
        return 'Target shift %s - holding, confirming next frame' % v
    if why == 'moving':
        return 'Target moved %s - approach paused, following laterally' % v
    if why == 'track':
        return 'Following laterally, no approach while target moves'
    if why == 'fast':
        return 'Target moving %s mm/s - too fast, holding' % v
    if why == 'backoff':
        return 'Keeping clearance - backing off to step %s' % v
    if why == 'stable':
        return 'Target still (spread %s mm) - re-aligning' % v
    if why == 'jump':
        return 'Needs %s mm, beyond limit - confirming' % v
    if why == 'replan':
        return 'Needs %s mm, beyond limit - retreat and relocate' % v
    if why == 'lost':
        return 'No reliable detection for %s ms' % v
    if why in ('unstable', 'restless'):
        return 'Target keeps moving - retreat and relocate'
    if why == 'timeout':
        return 'Servo time budget exceeded (%s ms)' % v
    if why == 'retreat':
        return 'Retracing servo path - step %s' % v
    if why == 'search':
        return 'Waiting for the target to enter the view'
    if why == 'edge_follow':
        return 'Target at frame edge - following the visible part'
    if why == 'follow':
        return 'Tracking target - speed %s mm/s' % v
    if why == 'retract':
        return 'Target moving or lost - backing off to %s mm' % v
    if why == 'closing':
        return 'Target still - closing in, standoff %s mm' % v
    if why == 'centered':
        return 'Gripper centered on target - error %s px' % v
    if why == 'hold':
        return 'Holding on target'
    if why == 'limit':
        return 'Next step outside safety limits (%s) - holding' % v
    if why == 'done':
        return 'Tracking finished after %s s' % v
    if why == 'stopped':
        return 'Stopped from host - arm holds position'
    if why == 'paused':
        return 'Paused from host - arm holds position, resume to continue'
    if why == 'halted':
        return 'Controller stopped the stream (%s) - arm holds position' % v
    if why == 'capture':
        return 'Place the cube between the fingers on the crosshair - gripping in %s s' % v
    if why == 'grip':
        return 'Gripper holding the cube - recording reference'
    if why == 'release':
        return 'Opening in %s s - catch the cube below' % v
    return ''


class _Hud:
    def __init__(self, lent=False):
        image, self.T, self.D = _hmods()
        self.lent = lent
        self.fx = image.Image(800, 480, image.ARGB8888)
        try:
            self.info = image.Image(800, 480, image.ARGB8888)
            self.split = True
        except Exception:
            self.info, self.split = self.fx, False      # 内存不够两层时合成一层
        self.ok, self.error = True, None
        try:
            self.fx.draw_rectangle(0, 0, 4, 4, color=(1, 2, 3, 120), fill=True)
            self.alpha = True
        except Exception:
            self.alpha = False
        self.font = None
        try:
            import os
            os.stat(_HFONT)
            self.info.draw_string_advanced(0, 0, 14, 'A', color=(1, 2, 3), font=_HFONT)
            self.font = _HFONT
        except Exception:
            self.font = None
        self.reset()

    def reset(self):
        """新一段闭环：清状态，图层复用（不重新分配）。"""
        self.fx.clear()
        if self.split:
            self.info.clear()
        self.t0 = self.T.ticks_ms()
        self.p, self.ev, self.color, self.n = None, None, None, 0
        self.phase, self.pc, self.detail = 'Visual Servo', 'accent', 'Display online'
        self.boot, self.boot_shown = .1, 0.0       # 角标展开：boot = 真实初始化进度，boot_shown 平滑追随
        self.stage = None
        self.errs, self.trail, self.ev_t = [], [], []
        self.box, self.box_t, self.lost_t = None, None, None
        self.lock_t, self.flash = None, None
        self.q, self.moving, self.held, self.result = None, False, None, None
        self.fx_last, self.info_last, self.fx_cost, self.info_cost, self.cost = -1000, -1000, 0, 0, 0
        self.dirty, self.qdirty, self.card_lines = True, False, None
        self.tq = None

    # ---------------- 公共接口：全部吞掉异常 ----------------
    def _safe(self, fn, *a):
        if not self.ok:
            return
        try:
            fn(*a)
        except Exception as e:
            self.ok, self.error = False, repr(e)
            try:
                self.fx.clear()
                self.D.show_image(self.fx, x=0, y=0, layer=self.D.LAYER_OSD3)
                if self.split:
                    self.info.clear()
                    self.D.show_image(self.info, x=0, y=0, layer=self.D.LAYER_OSD2)
            except Exception:
                pass

    def now(self):
        return self.T.ticks_diff(self.T.ticks_ms(), self.t0)

    def _col(self, name):
        return _HC.get(_HALIAS.get(name, name), _HC['accent'])

    def _redraw(self):
        self.dirty = True
        self.tick(force=True)

    def boot_step(self, progress, detail, phase=None):
        def run():
            self.boot, self.detail = progress, detail
            if phase:
                self.phase = phase
        self._safe(run)
        self._redraw()

    def control(self, p, color):
        def run():
            self.p, self.color, self.boot = p, color, 1.0
            self.phase, self.pc, self.detail = 'Control Active', 'accent', 'Motion authorized - closed loop running'
            self.flash = ('Servo Control Engaged', self.now() + 1400, 'accent')
        self._safe(run)
        self._redraw()

    def set_stage(self, stage):
        self.stage = stage
        self.moving = stage == 'ACT'

    def event(self, ev):
        self._safe(self._event, ev)

    def finish(self, res):
        def run():
            self.result, st = res, res.get('status')
            if st == 'converged':
                self.phase, self.pc = 'Target Aligned', 'mint'
                self.detail = 'Converged %s px - handing over to grasp' % res.get('final_err_px')
            elif st == 'error':
                self.phase, self.pc = 'Servo Fault', 'coral'
                self.detail = 'Board loop error - arm holds position'
            else:
                ph = _HPHASE.get(st) or _HPHASE.get(res.get('why')) or (str(st), 'coral')
                self.phase, self.pc = ph
            self.moving = False
        self._safe(run)
        self._redraw()

    def push(self, name, detail, color, q):
        """电脑端推送闭环之后的阶段（GRASPING / LIFTING ...）。"""
        def run():
            self.held, self.phase, self.detail, self.pc = name, name, detail, _HALIAS.get(color, color)
            self.flash, self.boot, self.stage = None, 1.0, None
            if q is not None:
                self.q = q
        self._safe(run)
        self._redraw()

    def note(self, name, detail, color):
        """板端自己的阶段说明（如原路退回）：不进入保持状态，事件照常更新。"""
        def run():
            self.phase, self.detail, self.pc = name, detail, _HALIAS.get(color, color)
            self.flash, self.boot, self.result = None, 1.0, None
        self._safe(run)
        self._redraw()

    def tick(self, q=None, force=False):
        if q is not None and q != self.q:
            self.q, self.qdirty = q, True
        if not self.ok:
            return
        t = self.now()
        since = t - self.info_last
        # 文字层只在 dwell（FEEDBACK，本来就是固定等待）空档里重画；臂在动（ACT，要读关节判断到位）时只画动画层，
        # 超过 hud_info_ms 没更新才补一次（如原路退回时没有 dwell）。一屏约 10 ms（10-24 起只用一个字体文件，
        # 之前正体粗体混排约 180 ms）
        news = self.dirty or self.qdirty or self.lost_t is not None or since >= 1000
        # 跟踪（track_servo）一直在下发、没有 dwell 空档：按参数 hud_info_ms 的间隔补画
        every = self.p.get('hud_info_ms', 1500) if self.p is not None else 1500
        info = force or (news and since >= 200 and (self.stage != 'ACT' or since >= every))
        if info:
            self._safe(self._draw_info)
        if force or t - self.fx_last >= max(80, 2 * self.fx_cost):
            self._safe(self._draw_fx)

    def collapse(self):
        """交还普通视觉前：清掉信息层，角标向外散开几帧后清屏（不黑屏，视频层一直在）。"""
        def run():
            if self.split:
                self.info.clear()
                self.D.show_image(self.info, x=0, y=0, layer=self.D.LAYER_OSD2)
            for i in range(4):
                self.fx.clear()
                self._frame(self.fx, self.now(), 1.0 + .03 * (i + 1), 1.0 - .22 * (i + 1))
                self.D.show_image(self.fx, x=0, y=0, layer=self.D.LAYER_OSD3)
                self.T.sleep_ms(35)
            self.fx.clear()
            self.D.show_image(self.fx, x=0, y=0, layer=self.D.LAYER_OSD3)
        self._safe(run)

    # ---------------- 状态 ----------------
    def _event(self, ev):
        import math
        self.ev, self.n, self.dirty = ev, self.n + 1, True
        t = self.now()
        why = ev.get('why')
        if why in _HPHASE and self.held is None:
            self.phase, self.pc = _HPHASE[why]
        self.detail = _hdetail(why, ev.get('v'), ev, self.p)
        if ev.get('q'):
            self.q = ev['q']
        self.ev_t = (self.ev_t + [ev.get('t', t)])[-2:]
        box = ev.get('box')
        if box is not None:
            if self.box is None or self.lost_t is not None:
                self.lock_t = t
                self.flash = ('Target Locked', t + 1100, 'mint')
            self.box, self.box_t, self.lost_t = list(box), t, None
            self.trail = (self.trail + [(box[0] + box[2] / 2.0, float(box[1]))])[-16:]
        elif why in ('miss', 'edge', 'size', 'lost') and self.lost_t is None:
            self.lost_t = t
        e = ev.get('e')
        if e is not None:
            self.errs = (self.errs + [math.sqrt(e[0] * e[0] + e[1] * e[1])])[-40:]

    # ---------------- 文字 ----------------
    def _tw(self, s, size, bold=False):
        if self.font is None:
            return len(s) * 8 * self._scale(size)
        total = 0
        for ch in s:
            c = ord(ch)
            total += _HW[c - 32] if 32 <= c < 127 else 500
        return total * size // 1000 + self._strokes(size, bold) - 1

    @staticmethod
    def _scale(size):
        return 1 if size <= 17 else (2 if size <= 27 else 3)

    @staticmethod
    def _norm(size, bold):
        if bold:
            return 15 if size < 22 else 30
        return 14 if size < 16 else 17

    @staticmethod
    def _strokes(size, bold):
        """粗体 = 正体错位叠画几遍（15 号 2 遍、30 号 3 遍，与 Times 粗体笔画粗细相近）。"""
        return (3 if size >= 22 else 2) if bold else 1

    def _t(self, im, x, y, s, color, size=15, bold=False, align='l'):
        # 板上 FreeType 只缓存最后用过的那个字体文件的字形，换一次字体文件整屏字形都要重新光栅化
        # （10-24 实测：正体粗体混排每屏约 170 ms，只用正体约 1 ms）：粗体用正体错位叠画，全程只用一个字体文件
        size = self._norm(size, bold)
        n = self._strokes(size, bold) if self.font is not None else 1
        if align != 'l':
            w = self._tw(s, size, bold)
            x = x - w // 2 if align == 'c' else x - w
        if self.font is None:
            im.draw_string(int(x), int(y), s, color=color, scale=self._scale(size))
            return
        for dx in range(n):
            if self.tq is not None:
                self.tq.append((size, int(x) + dx, int(y), s, color))
            else:
                im.draw_string_advanced(int(x) + dx, int(y), size, s, color=color, font=self.font)

    def _flush(self, im):
        """排队的文字按字号分组画。"""
        q, self.tq = self.tq, None
        if not q:
            return
        q.sort(key=lambda v: v[0])
        for size, x, y, s, color in q:
            im.draw_string_advanced(x, y, size, s, color=color, font=self.font)

    def _a(self, color, alpha):
        # 板上 4 元组颜色按 (A, R, G, B) 存（10-24 实测：图层内存字节序 A R G B，元组原样写入，不与底下像素混合）
        return (alpha, color[0], color[1], color[2]) if self.alpha else color

    # ---------------- 几何 ----------------
    def _glow_line(self, im, x0, y0, x1, y1, color, th=2):
        if self.alpha:
            im.draw_line(int(x0), int(y0), int(x1), int(y1), color=self._a(color, 70), thickness=th + 3)
        im.draw_line(int(x0), int(y0), int(x1), int(y1), color=color, thickness=th)

    def _dash(self, im, x0, y0, x1, y1, color, on=9, off=7, phase=0, th=1):
        import math
        dx, dy = x1 - x0, y1 - y0
        n = math.sqrt(dx * dx + dy * dy)
        if n < 1:
            return
        step = on + off
        i = -(phase % step)
        while i < n:
            a, b = max(0.0, i), min(n, i + on)
            if b > a:
                im.draw_line(int(x0 + dx * a / n), int(y0 + dy * a / n), int(x0 + dx * b / n),
                             int(y0 + dy * b / n), color=color, thickness=th)
            i += step

    def _dbox(self, im, x, y, w, h, color, phase=0):
        self._dash(im, x, y, x + w, y, color, 10, 8, phase)
        self._dash(im, x + w, y, x + w, y + h, color, 10, 8, phase)
        self._dash(im, x + w, y + h, x, y + h, color, 10, 8, phase)
        self._dash(im, x, y + h, x, y, color, 10, 8, phase)

    def _brackets(self, im, x, y, w, h, color, L, th=2, glow=True):
        for cx, cy, sx, sy in ((x, y, 1, 1), (x + w, y, -1, 1), (x, y + h, 1, -1), (x + w, y + h, -1, -1)):
            if glow:
                self._glow_line(im, cx, cy, cx + sx * L, cy, color, th)
                self._glow_line(im, cx, cy, cx, cy + sy * L, color, th)
            else:
                im.draw_line(int(cx), int(cy), int(cx + sx * L), int(cy), color=color, thickness=th)
                im.draw_line(int(cx), int(cy), int(cx), int(cy + sy * L), color=color, thickness=th)

    def _frame(self, im, t, scale=None, fade=1.0):
        import math
        col = self._col(self.pc)
        b = self.boot_shown if scale is None else scale
        hw, hh = 386 * b, 226 * b
        x0, y0 = 400 - hw, 240 - hh
        settled = scale is None and b >= .999 and self.held is None and self.result is None
        L = int((46 + (4 * math.sin(t / 650.0) if settled else 0)) * min(1.0, b + .2))
        if fade < 1.0 and self.alpha:
            col = self._a(col, max(0, int(255 * fade)))
        self._brackets(im, x0, y0, 2 * hw, 2 * hh, col, L, 2, fade >= 1.0)
        if b >= .999 and self.alpha and fade >= 1.0:
            # 细边框只在四个角标之间若隐若现
            c = self._a(_HC['line'], 90)
            im.draw_line(int(x0 + L + 12), int(y0), int(x0 + 2 * hw - L - 12), int(y0), color=c, thickness=1)
            im.draw_line(int(x0 + L + 12), int(y0 + 2 * hh), int(x0 + 2 * hw - L - 12), int(y0 + 2 * hh), color=c,
                         thickness=1)

    def _draw_fx(self):
        a = self.T.ticks_us()
        im = self.fx
        im.clear()
        t = self.now()
        d = self.boot - self.boot_shown
        self.boot_shown = self.boot if abs(d) < .02 else self.boot_shown + d * .4
        if self.card_lines is not None:
            self._frame(im, t, 1.0)
        else:
            self._frame(im, t)
            if self.boot_shown < .999 and self.p is None:
                # 初始化 / 交接：整屏一道扫描线（随真实进度推进）
                y = int(14 + 452 * ((t % 900) / 900.0))
                self._glow_line(im, 40, y, 760, y, _HC['accent'], 1)
            if self.p is not None:
                self._fx_target(im, t)
                self._fx_stage(im, t)
        if not self.split:
            self.tq = []
            self._info_into(im, t)
            self._flush(im)
        self.D.show_image(im, x=0, y=0, layer=self.D.LAYER_OSD3)
        self.fx_cost = self.T.ticks_diff(self.T.ticks_us(), a) // 1000
        self.cost = max(self.fx_cost, self.info_cost)
        self.fx_last = t

    def _ref(self):
        p, ev = self.p, self.ev
        k = min(ev.get('k', 0) if ev else 0, len(p['feature']) - 1)
        fx, fy = p['feature'][k]
        return k, int(fx * 2), int(fy * 2)

    def _arcs(self, im, cx, cy, r, a0, n, span, color, th=1):
        """n 段等分的圆弧（每段 span 弧度，从 a0 起），每段用 3 条短线近似。"""
        import math
        step = 2 * math.pi / n
        for i in range(n):
            a = a0 + i * step
            px, py = None, None
            for j in range(4):
                b = a + span * j / 3.0
                x, y = int(cx + r * math.cos(b)), int(cy + r * math.sin(b))
                if px is not None:
                    im.draw_line(px, py, x, y, color=color, thickness=th)
                px, py = x, y

    def _corners(self, im, x, y, w, h, color, L=10):
        for cx, cy, sx, sy in ((x, y, 1, 1), (x + w, y, -1, 1), (x, y + h, 1, -1), (x + w, y + h, -1, -1)):
            im.draw_line(int(cx), int(cy), int(cx + sx * L), int(cy), color=color, thickness=2)
            im.draw_line(int(cx), int(cy), int(cx), int(cy + sy * L), color=color, thickness=2)

    def _tag_w(self, chip, label=None, sub=None):
        wc = self._tw(chip, 14) + 10
        wl = self._tw(label, 15, True) + 8 if label else 0
        return wc, wl, wc + 6 + wl + (self._tw(sub, 14) if sub else 0)

    def _tag(self, im, x, y, chip, chip_col, label=None, sub=None):
        """目标标签：实色小牌（深色字）+ 粗体名称 + 灰色附注 + 下划线；左上角在 (x, y)，自动留在屏内。"""
        wc, wl, W = self._tag_w(chip, label, sub)
        x = int(max(6, min(794 - W, x)))
        y = int(max(4, min(476 - 20, y)))
        self._shade(im, x, y, W, 18, 140)
        im.draw_rectangle(x, y, wc, 18, color=self._a(chip_col, 225), fill=True)
        self._t(im, x + 5, y + 1, chip, _HC['ink'], 14)
        if label:
            self._t(im, x + wc + 6, y, label, _HC['text'], 15, True)
        if sub:
            self._t(im, x + wc + 6 + wl, y + 1, sub, _HC['muted'], 14)
        im.draw_line(x, y + 19, x + W - 1, y + 19, color=self._a(chip_col, 170), thickness=1)
        return x, y, W

    def _tag_pos(self, x, y, w, h, W, avoid=()):
        """标签位置：框下（左 / 右对齐）→ 框上（让开上沿中点的特征点）→ 框左 / 框右，取第一个整块落在两侧面板之间、
        又不压 avoid 里任何矩形（期望准星）的；都不行退回框下。"""
        ax, yb, ys = x + w / 2, y + h + 8, min(max(y, 84), 368)
        cands = [(x, yb), (x + w - W, yb)]
        for r in avoid:                       # 框下、紧贴要让开的矩形左右两侧
            cands += [(r[0] - 4 - W, yb), (r[0] + r[2] + 4, yb)]
        cands += [(min(x, ax - 30 - W), y - 26), (max(x + w - W, ax + 30), y - 26), (x - W - 12, ys), (x + w + 12, ys)]
        for tx, ty in cands:
            if tx < 6 or tx + W > 588 or ty < 84 or ty + 20 > 388:
                continue
            if any(tx < r[0] + r[2] and r[0] < tx + W and ty < r[1] + r[3] and r[1] < ty + 20 for r in avoid):
                continue
            return tx, ty
        return cands[0]

    def _view(self, x, y, w, h):
        """裁到两侧面板之间的画面区（跟踪的搜索区是整幅画面，扫描线不能横穿面板文字）。"""
        x0, y0 = max(x, 20), max(y, 82)
        x1, y1 = min(x + w, 588), min(y + h, 388)
        return x0, y0, max(0, x1 - x0), max(0, y1 - y0)

    def _fx_target(self, im, t):
        import math
        p = self.p
        k, X, Y = self._ref()
        accent, mint, amber, coral = _HC['accent'], _HC['mint'], _HC['amber'], _HC['coral']
        searching = self.box is None or self.lost_t is not None
        if searching:
            # 搜索区（与板端检测同一 ROI）+ 实线角标 + 扫描线与两道余晖
            r = _ap_roi(p['roi'][k], self.box)
            rx, ry, rw, rh = self._view(r[0] * 2, r[1] * 2, r[2] * 2, r[3] * 2)
            c = amber if self.ev is not None else accent
            self._dbox(im, rx, ry, rw, rh, self._a(c, 100), t // 40)
            self._corners(im, rx, ry, rw, rh, c, 12)
            f = (t % 1200) / 1200.0
            for i, al in ((0, 255), (1, 110), (2, 50)):
                y = int(ry + rh * ((f - .025 * i) % 1.0))
                im.draw_line(rx + 2, y, rx + rw - 2, y, color=self._a(c, al), thickness=2 if i == 0 else 1)
            if self.box is None:
                self._tag(im, rx + 4, ry + 6, 'SCAN' + '.' * (1 + (t // 300) % 3), c)
        # 期望位置准星（参考帧 / 规划目标特征 = 方块顶面上沿中点）：十字 + 逆时针转的四段外环
        aligned = self.result is not None and self.result.get('status') == 'converged'
        rc = mint if aligned else accent
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            self._glow_line(im, X + dx * 9, Y + dy * 9, X + dx * 22, Y + dy * 22, rc, 2)
        im.draw_circle(X, Y, 5, color=rc, thickness=1)
        self._arcs(im, X, Y, 15, -t / 900.0, 4, .55, self._a(rc, 200), 1)
        if aligned:
            f = (t % 1000) / 1000.0
            im.draw_circle(X, Y, int(8 + 26 * f), color=self._a(mint, int(200 * (1 - f))), thickness=2)
        # 跟踪轨迹（实测特征点），越旧越淡
        pts = self.trail
        m = len(pts)
        for i in range(1, m):
            al = int(40 + 180 * i / max(1, m - 1))
            im.draw_line(int(pts[i - 1][0] * 2), int(pts[i - 1][1] * 2), int(pts[i][0] * 2), int(pts[i][1] * 2),
                         color=self._a(accent, al), thickness=1)
        if self.box is None:
            return
        x, y, w, h = [v * 2 for v in self.box]
        ax, ay = int(x + w / 2), int(y)
        if self.lost_t is not None:
            # 历史位置：最后一次可靠检测（虚线框 + 丢失计时条），不是当前检测
            age = (t - self.box_t) / 1000.0
            lim = p.get('lost_timeout_ms', 2500) / 1000.0
            c = coral if age > lim * .6 else amber
            self._dbox(im, int(x), int(y), int(w), int(h), c, t // 60)
            frac = min(1.0, age / lim)
            by = int(min(y + h + 30, 380))
            im.draw_line(int(x), by, int(x + w), by, color=self._a(_HC['line'], 160), thickness=3)
            im.draw_line(int(x), by, int(x + w * frac), by, color=c, thickness=3)
            sub = 'last seen %.1f s ago' % age
            tx, ty = self._tag_pos(x, y, w, h, self._tag_w('LOST', None, sub)[2], ((X - 26, Y - 26, 52, 52),))
            self._tag(im, tx, ty, 'LOST', c, None, sub)
            return
        hold = self.ev is not None and self.ev.get('why') in ('suspect', 'moving', 'track', 'fast', 'jump')
        c = mint if aligned else (amber if hold else accent)
        L = max(12, int(min(w, h) * .24))
        cx, cy = x + w / 2, y + h / 2
        lt = t - self.lock_t if self.lock_t is not None else 99999
        acq = lt < 600
        if acq:
            # 锁定过程（0.6 s）：角标由 1.6 倍缓出收拢、框内一道扫描线自上而下、中心一圈扩散
            f = lt / 600.0
            e = 1 - (1 - f) ** 3
            g = .6 * (1 - e)
            im.draw_circle(int(cx), int(cy), int(12 + 50 * f), color=self._a(mint, int(220 * (1 - f))), thickness=2)
            sy = int(y + h * e)
            im.draw_line(int(x), sy, int(x + w), sy, color=self._a(mint, 230), thickness=2)
            im.draw_line(int(x), sy - 4, int(x + w), sy - 4, color=self._a(mint, 70), thickness=1)
            x, y, w, h = x - w * g / 2, y - h * g / 2, w * (1 + g), h * (1 + g)
            c = mint
        self._brackets(im, x, y, w, h, c, L, 2)
        # 四边中点向内的小刻度
        for x0, y0, x1, y1 in ((cx, y, cx, y + 7), (cx, y + h, cx, y + h - 7), (x, cy, x + 7, cy),
                               (x + w, cy, x + w - 7, cy)):
            im.draw_line(int(x0), int(y0), int(x1), int(y1), color=self._a(c, 200), thickness=1)
        # 实测特征点：菱形 + 顺时针转的两段内环（与期望准星的外环重合 = 对准）
        for x0, y0, x1, y1 in ((ax - 5, ay, ax, ay - 5), (ax, ay - 5, ax + 5, ay), (ax + 5, ay, ax, ay + 5),
                               (ax, ay + 5, ax - 5, ay)):
            im.draw_line(x0, y0, x1, y1, color=c, thickness=2)
        self._arcs(im, ax, ay, 10, t / (150.0 if acq else 450.0), 2, 1.2, self._a(c, 230), 1)
        # 偏差向量：实测 → 期望，流动虚线 + 箭头 + 中点读数
        e = self.errs[-1] if self.errs else None
        if e is not None and (abs(ax - X) > 3 or abs(ay - Y) > 3):
            vc = mint if e <= p.get('tol_px', 1.5) else amber
            self._dash(im, ax, ay, X, Y, vc, 6, 5, -(t // 30), 2)
            ang = math.atan2(Y - ay, X - ax)
            for da in (2.55, -2.55):
                im.draw_line(X, Y, int(X + 11 * math.cos(ang + da)), int(Y + 11 * math.sin(ang + da)), color=vc,
                             thickness=2)
            if (X - ax) ** 2 + (Y - ay) ** 2 > 80 * 80:
                s = '%.1f px' % e
                mx = (ax + X) / 2 - 18 * math.sin(ang) - self._tw(s, 14) / 2
                my = (ay + Y) / 2 + 18 * math.cos(ang) - 8
                self._t(im, max(4, min(790 - self._tw(s, 14), mx)), max(4, min(456, my)), s, vc, 14)
        # 目标标签（跟动画层同步刷新，不会落后于框）
        chip = 'ALIGNED' if aligned else ('ACQUIRE' if acq else ('HOLD' if hold else 'LOCK'))
        label, sub = (self.color or 'target').upper(), 'w %d px' % self.box[2]
        tx, ty = self._tag_pos(x, y, w, h, self._tag_w(chip, label, sub)[2], ((X - 26, Y - 26, 52, 52),))
        self._tag(im, tx, ty, chip, c, label, sub)

    def _fx_stage(self, im, t):
        # 底部流程：当前正在发生的一格亮一条下划线（执行 = 等臂到位，反馈 = 等画面稳定）
        i = {'SENSE': 0, 'ACT': 3, 'FEEDBACK': 4}.get(self.stage)
        if i is None or self.held is not None or self.result is not None:
            return
        import math
        x = 34 + 112 * i
        al = int(150 + 100 * math.sin(t / 120.0))
        im.draw_line(x, 460, x + 84, 460, color=self._a(_HC['mint'], max(60, al)), thickness=3)

    # ---------------- 信息层 ----------------
    def _draw_info(self):
        if not self.split:
            self.dirty = self.qdirty = False
            return
        a = self.T.ticks_us()
        t = self.now()
        self.info.clear()
        self.tq = []
        self._info_into(self.info, t)
        self._flush(self.info)
        self.D.show_image(self.info, x=0, y=0, layer=self.D.LAYER_OSD2)
        self.info_cost = self.T.ticks_diff(self.T.ticks_us(), a) // 1000
        self.cost = max(self.fx_cost, self.info_cost)
        self.info_last, self.dirty, self.qdirty = t, False, False

    def _shade(self, im, x, y, w, h, alpha=120):
        if self.alpha:
            im.draw_rectangle(int(x), int(y), int(w), int(h), color=self._a(_HC['shade'], alpha), fill=True)

    def _panel(self, im, x, y, w, h, alpha=120, col=None):
        """半透明底 + 顶边细线 + 左端一小段亮色。"""
        self._shade(im, x, y, w, h, alpha)
        im.draw_line(x, y, x + w - 1, y, color=self._a(_HC['line'], 150), thickness=1)
        im.draw_line(x, y, x + 28, y, color=col or _HC['accent'], thickness=2)

    def _info_into(self, im, t):
        if self.card_lines is not None:
            self._card(im)
            return
        col = self._col(self.pc)
        text, muted = _HC['text'], _HC['muted']
        # 左上：标题 + 阶段（大号粗体）
        self._shade(im, 22, 18, 360, 58, 100)
        im.draw_line(22, 18, 22, 76, color=col, thickness=3)
        self._t(im, 34, 22, 'VISUAL SERVO', muted, 15)
        phase, pc = self.phase, col
        if self.flash and t < self.flash[1]:
            phase, pc = self.flash[0], self._col(self.flash[2])
        self._t(im, 34, 40, phase, pc, 30, True)
        # 右上：时间与进度
        self._shade(im, 594, 18, 186, 50, 100)
        self._t(im, 774, 22, 'T+ %.1f s' % (t / 1000.0), text, 18, False, 'r')
        if self.p is not None:
            k, n = self._ref()[0], len(self.p['feature'])
            self._t(im, 774, 46, 'step %d / %d    iteration %d' % (k, n - 1, self.n), muted, 15, False, 'r')
        elif self.boot < 1.0:
            self._t(im, 400, 300, self.detail, text, 22, False, 'c')
            return
        if self.p is not None:
            # 目标标签画在动画层（_fx_target），跟框同步
            self._info_column(im, t)
            self._info_bottom(im, t)

    def _info_column(self, im, t):
        p, ev = self.p, self.ev
        text, muted, line = _HC['text'], _HC['muted'], _HC['line']
        x0, x1 = 606, 774
        self._panel(im, 594, 92, 188, 300)
        im.draw_line(594, 92, 594, 392, color=self._a(_HC['accent'], 160), thickness=1)
        tol = p.get('tol_px', 1.5)
        hit = ev is not None and ev.get('box') is not None
        e = self.errs[-1] if (self.errs and hit) else None
        self._t(im, x0, 100, 'IMAGE ERROR', muted, 14)
        if e is None:
            self._t(im, x0, 116, 'N/A', muted, 30, True)
        else:
            ec = _HC['mint'] if e <= tol else (_HC['amber'] if e <= 4 * tol else _HC['accent'])
            s = '%.1f' % e
            self._t(im, x0, 116, s, ec, 32, True)
            self._t(im, x0 + self._tw(s, 32, True) + 6, 132, 'px', muted, 16)
        self._t(im, x1, 104, 'tol %.1f px' % tol, muted, 14, False, 'r')
        # 误差趋势：每次迭代一个点，含容差线
        gx, gy, gw, gh = x0, 156, x1 - x0, 34
        im.draw_line(gx, gy + gh, gx + gw, gy + gh, color=self._a(line, 160), thickness=1)
        errs = self.errs
        if len(errs) >= 2:
            top = max(8.0, max(errs))
            ty = int(gy + gh - gh * tol / top)
            self._dash(im, gx, ty, gx + gw, ty, self._a(_HC['mint'], 180), 3, 4)
            prev = None
            m = len(errs)
            for i in range(m):
                px = int(gx + gw * i / max(1, m - 1))
                py = int(gy + gh - gh * min(errs[i], top) / top)
                if prev is not None:
                    im.draw_line(prev[0], prev[1], px, py, color=_HC['accent'], thickness=1)
                prev = (px, py)
            dlt = errs[-1] - errs[-2]
            self._t(im, x0, 196, 'trend %+.1f px / iter' % dlt, _HC['mint'] if dlt <= 0 else _HC['amber'], 14)
        else:
            self._t(im, x0, 196, 'trend N/A', muted, 14)
        # 修正量：圆 = 限幅；实心 = 当前修正，空心 = 对准还需要的修正（接近向上、横向向右）
        mm = float(p.get('max_mm', 10.0))
        self._t(im, x0, 222, p.get('hud_corr_title', 'CORRECTION'), muted, 14)
        cx, cy, R = x0 + 30, 268, 28
        im.draw_circle(cx, cy, R, color=self._a(line, 200), thickness=1)
        im.draw_circle(cx, cy, R // 2, color=self._a(line, 110), thickness=1)
        im.draw_line(cx - R - 4, cy, cx + R + 4, cy, color=self._a(line, 140), thickness=1)
        im.draw_line(cx, cy - R - 4, cx, cy + R + 4, color=self._a(line, 140), thickness=1)
        off = ev.get('off') if ev else None
        est = ev.get('est') if ev else None
        def dial(v):
            # 修正量 → 表盘上的点；超出限幅圆的截在圆外 4 px（不扎进下面的 JOINTS）
            dx, dy = R * v[1] / mm, -R * v[0] / mm
            n = (dx * dx + dy * dy) ** .5
            s = min(1.0, (R + 4) / n) if n > 0 else 1.0
            return int(cx + dx * s), int(cy + dy * s), s < 1.0
        if est:
            ex, ey, _ = dial(est)
            im.draw_circle(ex, ey, 4, color=text, thickness=1)
        tx = x0 + 66
        if off:
            use = (off[0] * off[0] + off[1] * off[1]) ** .5
            oc = _HC['coral'] if use > mm * .9 else (_HC['amber'] if use > mm * .7 else _HC['mint'])
            ox, oy, clip = dial(off)
            im.draw_line(cx, cy, ox, oy, color=oc, thickness=2)
            im.draw_circle(ox, oy, 3, color=oc, thickness=2, fill=clip)
            self._t(im, tx, 244, 'approach %.1f' % off[0], text, 14)
            self._t(im, tx, 262, 'lateral   %.1f' % off[1], text, 14)
            self._t(im, tx, 280, p.get('hud_corr_fmt', 'used %.1f / %.0f mm') % (use, mm), oc, 14)
        else:
            self._t(im, tx, 262, 'N/A', muted, 14)
        # 关节（实测；闭环之后是闭环最后一次实测）
        self._t(im, x0, 306, 'JOINTS, LOOP END' if self.held else 'JOINTS', muted, 14)
        q = self.q
        for i in range(5):
            cxp = x0 + (0 if i < 3 else 92)
            cyp = 324 + 16 * (i % 3)
            self._t(im, cxp, cyp, 'J%d' % (i + 1), muted, 14)
            self._t(im, cxp + 76, cyp, ('%.2f' % q[i]) if q else 'N/A', text, 14, False, 'r')
        age = ev.get('age') if ev else None
        cyc = (self.ev_t[-1] - self.ev_t[-2]) / 1000.0 if len(self.ev_t) == 2 else None
        self._t(im, x0, 374, 'image %s    cycle %s' % ('%.2f s' % (age / 1000.0) if age is not None else 'N/A',
                                                     '%.2f s' % cyc if cyc is not None else 'N/A'),
                _HC['amber'] if age is not None and age >= 1000 else muted, 13)

    def _info_bottom(self, im, t):
        p, ev = self.p, self.ev
        text, muted = _HC['text'], _HC['muted']
        col = self._col(self.pc)
        self._panel(im, 22, 392, 756, 70, 110, col)
        im.draw_line(28, 399, 28, 415, color=col, thickness=3)
        self._t(im, 38, 397, self.detail, text, 17)
        why = ev.get('why') if ev else None
        hit = ev is not None and ev.get('box') is not None
        e = self.errs[-1] if (hit and self.errs) else None
        subs = ['waiting', 'N/A', 'N/A', '', '']
        tone = [muted] * 5
        if ev is not None:
            subs[0] = 'box ok' if hit else {'edge': 'clipped', 'size': 'rejected'}.get(why, 'no box')
            tone[0] = _HC['accent'] if hit else _HC['amber']
            subs[1] = '%.1f px' % e if e is not None else 'no data'
            tone[1] = _HC['accent'] if e is not None else _HC['amber']
            subs[2] = _HACT.get(why, str(why))
            tone[2] = _HC['amber'] if subs[2] in ('hold', 'stop', 'rescan') else _HC['accent']
            subs[3] = ('moving to step %d' if self.moving else 'at step %d') % ev.get('k', 0)
            tone[3] = _HC['amber'] if self.moving else _HC['accent']
            subs[4] = ev.get('fb') or 'settle %d ms' % p.get('dwell_ms', 0)     # 跟踪：实际循环频率
            tone[4] = _HC['accent']
        if self.held is not None:
            subs, tone = ['', '', '', '', ''], [muted] * 5
        for i in range(5):
            x = 34 + 112 * i
            self._t(im, x, 422, _HSTAGES[i], tone[i], 15, True)
            self._t(im, x, 439, subs[i], text if tone[i] is not muted else muted, 14)
            if i < 4:
                im.draw_line(x + 94, 431, x + 104, 431, color=self._a(_HC['line'], 160), thickness=1)
        # 右下：路径进度（每个点一个刻度）、后撤 / 高度、臂状态
        path = p.get('hud_path')
        n = len(p['feature'])
        k = self._ref()[0]
        bx0, bx1, by = 606, 774, 450
        im.draw_line(bx0, by, bx1, by, color=self._a(_HC['line'], 180), thickness=1)
        for i in range(n):
            px = int(bx0 + (bx1 - bx0) * i / max(1, n - 1))
            im.draw_line(px, by - (3 if i % 5 else 5), px, by, color=self._a(_HC['line'], 200), thickness=1)
        px = int(bx0 + (bx1 - bx0) * k / max(1, n - 1))
        im.draw_line(bx0, by, px, by, color=col, thickness=3)
        im.draw_circle(px, by, 4, color=col, thickness=2)
        if path:
            fmt = p.get('hud_path_fmt') or ('back %.0f mm', 'height %.0f mm')
            self._t(im, bx0, 424, fmt[0] % path[k][0], text, 14)
            self._t(im, bx1, 424, fmt[1] % path[k][1], text, 14, False, 'r')

    def _card(self, im):
        title, lines, color = self.card_lines
        col = self._col(color)
        self._shade(im, 170, 96, 460, 288, 170)
        im.draw_line(170, 96, 170, 384, color=col, thickness=3)
        self._t(im, 196, 112, 'VISUAL SERVO  -  TASK SUMMARY', _HC['muted'], 15)
        self._t(im, 196, 132, title, col, 34, True)
        y = 188
        for line in lines[:10]:
            parts = line.split('  ', 1)
            self._t(im, 196, y, parts[0].strip(), _HC['muted'], 16)
            if len(parts) > 1:
                self._t(im, 330, y, parts[1].strip(), _HC['text'], 17)
            y += 21


def _hud_vm():
    """支持借用相机的 vision_main（已在运行的普通视觉导入过）；没有返回 None。"""
    try:
        import sys
        vm = sys.modules.get('vision_main')
        return vm if vm is not None and hasattr(vm, 'lend_camera') else None
    except Exception:
        return None


def _hud_return(hud):
    """归还借来的相机：角标散开、清掉伺服图层，普通视觉从下一帧接着画（视频层不中断）。"""
    try:
        if hud is not None and hud.ok:
            hud.collapse()
    except Exception:
        pass
    try:
        vm = _hud_vm()
        if vm is not None:
            vm.return_camera()
    except Exception:
        pass


def _hud_patch():
    # 保持期间：任何入口调用 vision_service.start() / stop() 前先释放伺服界面（借来的相机先归还）
    try:
        vs = __import__('vision_service')
        if getattr(vs, '_hud_orig', None) is None:
            orig_start, orig_stop = vs.start, vs.stop

            def start(*a, **k):
                _hud_release()
                return orig_start(*a, **k)

            def stop(*a, **k):
                _hud_release()
                return orig_stop(*a, **k)
            vs._hud_orig = (orig_start, orig_stop)
            vs.start, vs.stop = start, stop
    except Exception:
        pass


def _hud_release():
    global _HUD
    sess, _HUD = _HUD, None
    try:
        vs = __import__('vision_service')
        orig = getattr(vs, '_hud_orig', None)
        if orig is not None:
            vs.start, vs.stop = orig
            vs._hud_orig = None
    except Exception:
        pass
    if sess is None:
        # 没有会话但相机还借着（发代码前暂停了普通视觉、之后伺服没走到开相机就出错）：归还
        try:
            vm = _hud_vm()
            if vm is not None and vm.camera_lent():
                vm.return_camera()
                return True
        except Exception:
            pass
        return False
    try:
        if sess.get('lent'):
            _hud_return(sess.get('hud'))
        elif sess.get('s') is not None:
            _vs_close(sess['s'])
        else:
            from media.display import Display
            from media.media import MediaManager
            try:
                Display.deinit()
            except Exception:
                pass
            try:
                MediaManager.deinit()
            except Exception:
                pass
            __import__('gc').collect()
    except Exception:
        pass
    return True


def _hud_open():
    """伺服开相机，返回 (sensor, hud 或 None, 是否借自普通视觉)。
    普通视觉在运行：借用它的相机与屏幕（不停视觉、不黑屏）；否则自己开相机 + LCD。"""
    global _HUD
    from media.sensor import CAM_CHN_ID_2
    sess = _HUD
    if sess is not None and sess.get('s') is not None:
        _HUD = None
        hud = sess.get('hud')
        if hud is not None and hud.ok:
            hud._safe(hud.reset)
        return sess['s'], (hud if hud is not None and hud.ok else None), bool(sess.get('lent'))
    _hud_release()
    vm = _hud_vm()
    s = vm.lend_camera() if vm is not None else None
    if s is not None:
        hud = None
        try:
            hud = _Hud(True)
            hud.boot_step(.45, 'Camera handoff from vision', 'Visual Servo')
        except Exception:
            hud = None
        for i in range(3):
            s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)        # 交接后先取几帧，确认相机可用
            if hud is not None:
                hud.boot_step(.45 + .18 * (i + 1), 'Camera handoff from vision', None)
        return s, hud, True
    try:
        # 板上 vision_main 不支持借用但视觉在跑（电脑端没停）：先停，再自己开相机
        import sys
        vs = sys.modules.get('vision_service')
        if vs is not None and vs.get_service().status(log=False)['state'] in ('RUNNING', 'STARTING'):
            vs.stop()
    except Exception:
        pass
    s = _vs_sensor(True, 0)
    hud = None
    try:
        hud = _Hud(False)
        hud.boot_step(.3, 'Sensor sync 0 / 20', 'Visual Servo')
    except Exception:
        hud = None
    for i in range(20):
        s.snapshot(chn=CAM_CHN_ID_2, timeout=1500)
        if hud is not None and i % 4 == 3:
            hud.boot_step(.3 + .6 * (i + 1) / 20.0, 'Sensor sync %d / 20' % (i + 1), None)
    return s, hud, False


def _hud_hold(s, hud, lent=False):
    global _HUD
    _HUD = {'s': s, 'hud': hud, 'lent': lent}
    _hud_patch()


def _hud_phase(name, detail='', color='accent', q=None):
    """电脑端推送闭环之后的阶段（GRASPING / LIFTING / RECOVERY ...）；没有保持中的界面返回 False。"""
    sess = _HUD
    if sess is None or sess.get('hud') is None or not sess['hud'].ok:
        return False
    sess['hud'].push(str(name), str(detail), color, q)
    return sess['hud'].ok


def _hud_final(title, lines, color='accent'):
    """任务结束后的结果卡：只开显示不开相机；下次开视觉/相机前自动释放。"""
    global _HUD
    _hud_release()
    from media.display import Display
    from media.media import MediaManager
    try:
        Display.init(Display.ST7701, width=800, height=480, to_ide=True, osd_num=4)
        MediaManager.init()
        hud = _Hud(False)
        hud.card_lines = (str(title), [str(v) for v in lines], color)
        hud.tick(force=True)
        _HUD = {'s': None, 'hud': hud, 'lent': False}
        _hud_patch()
        return hud.ok
    except Exception as e:
        _HUD = {'s': None, 'hud': None, 'lent': False}
        _hud_release()
        return repr(e)
'''

# 闭环之后由电脑端推送的阶段（auto_grasp 抓取流程调用）
GRASPING, LIFTING, RETURN_HOVER, RECOVERY = "Grasping", "Lifting", "Return to Hover", "Recovery"

FONT_REMOTE = (("times.ttf", "/sdcard/res/hud/times.ttf"),)     # 粗体由正体叠画，不用 timesbd.ttf


def ascii_text(text, limit=60):
    """板端字体子集只有 ASCII：非 ASCII 字符换成 ?。"""
    return "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in str(text))[:limit]


def phase_expression(name, detail="", color="accent", q=None):
    """电脑端推送阶段用的 REPL 表达式（会话不存在时返回 False，不报错）。"""
    return "(lambda f: f(%r, %r, %r, %r) if f else False)(globals().get('_hud_phase'))" % (
        ascii_text(name, 28), ascii_text(detail, 70), color, None if q is None else [round(float(v), 2) for v in q])


RELEASE_EXPRESSION = "(lambda f: f() if f else False)(globals().get('_hud_release'))"
LEND_SUPPORTED_EXPRESSION = "hasattr(__import__('vision_main'), 'lend_camera')"


def result_card(record, outcome, failed_stage, color, servo_attempts, elapsed_s):
    """任务结果卡（标题, 行, 颜色），内容全部取自本次抓取记录与伺服结果。"""
    status = record.get("status")
    if outcome == "completed" and status == "completed":
        title, tone = "Task Completed", "mint"
    elif outcome == "cancelled":
        title, tone = "Task Cancelled", "amber"
    elif status == "stopped_unverified":
        title, tone = "Task Stopped", "amber"
    else:
        title, tone = "Task Aborted", "coral"
    last = servo_attempts[-1] if servo_attempts else {}
    err, off = last.get("final_err_px"), last.get("offset_mm")
    lines = ["Target  %s" % color,
             "Grasp  %s" % str(record.get("grasp_verdict") or "N/A").replace("_", " "),
             "Place  %s" % str(record.get("place_verdict") or "N/A").replace("_", " "),
             "Servo  %s%s" % (str(last.get("status") or "N/A").replace("_", " "),
                              "" if err is None else ", %.1f px" % err),
             "Correction  %s" % ("N/A" if not off else "%.1f / %.1f mm" % (off[0], off[1])),
             "Attempts  %d" % len(servo_attempts),
             "Duration  %.1f s" % elapsed_s]
    if failed_stage:
        lines.append("Stopped at  %s" % failed_stage)
    return title, lines, tone


def final_expression(title, lines, color):
    return "(lambda f: f(%r, %r, %r) if f else False)(globals().get('_hud_final'))" % (
        ascii_text(title, 28), [ascii_text(v) for v in lines], color)


# ---------------------------------------------------------------- 字体（部署用）
def windows_font(name):
    return Path(os.environ.get("WINDIR", r"C:\Windows")) / "Fonts" / name


def build_font_subsets(out_dir):
    """从本机 Windows 字体生成 ASCII 子集（不随仓库/安装包分发字体文件）。返回 [(本地路径, 板上路径)]。"""
    from fontTools import subset
    from fontTools.ttLib import TTFont

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    files = []
    for name, remote in FONT_REMOTE:
        font = TTFont(str(windows_font(name)))
        options = subset.Options()
        options.hinting, options.desubroutinize, options.layout_features = False, True, []
        options.name_IDs, options.notdef_outline = ["*"], True
        subsetter = subset.Subsetter(options)
        subsetter.populate(unicodes=range(32, 127))
        subsetter.subset(font)
        path = out / name
        font.save(str(path))
        files.append((path, remote))
    return files


def upload_fonts(port, out_dir):
    """把 Times New Roman 子集写到 SD 卡（会写板子：调用方负责确认）。"""
    from tools.nn.fast_upload import upload

    return [dict(upload(port, local, remote), remote=remote) for local, remote in build_font_subsets(out_dir)]


def main(argv=None):
    """部署伺服界面字体：python -m tools.servo.servo_hud --upload-fonts --execute I_UNDERSTAND_SD_WRITE"""
    import argparse

    parser = argparse.ArgumentParser(description="伺服 LCD 界面字体（Times New Roman ASCII 子集）部署")
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--upload-fonts", action="store_true")
    parser.add_argument("--execute", default=None, help="写 SD 卡须给 I_UNDERSTAND_SD_WRITE")
    parser.add_argument("--out", default=str(Path(__file__).resolve().parents[2] / "build" / "hud_fonts"))
    args = parser.parse_args(argv)
    if not args.upload_fonts:
        for local, remote in build_font_subsets(args.out):
            print("已生成 %s（%d 字节）→ 部署到 %s" % (local, local.stat().st_size, remote))
        return 0
    if args.execute != "I_UNDERSTAND_SD_WRITE":
        parser.error("会写 SD 卡：须 --execute I_UNDERSTAND_SD_WRITE")
    import serial

    from tools.upload_canmv_files import BAUDRATE, enter_friendly_repl

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.2, write_timeout=60)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        enter_friendly_repl(port)
        for row in upload_fonts(port, args.out):
            print("%s：%d 字节，SHA-256 %s" % (row["remote"], row["bytes"], row["sha256"]))
    finally:
        port.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


# ---------------------------------------------------------------- 电脑端预览（PIL 模拟板端绘图接口）
class _PreviewClock:
    def __init__(self):
        self.ms = 0

    def ticks_ms(self):
        return int(self.ms)

    def ticks_us(self):
        return int(self.ms * 1000)

    @staticmethod
    def ticks_diff(a, b):
        return a - b

    @staticmethod
    def ticks_add(a, b):
        return a + b

    def sleep_ms(self, ms):
        self.ms += ms


class _PreviewImage:
    """板端 image.Image 的子集（ARGB8888）：clear / draw_rectangle / draw_line / draw_circle / draw_string(_advanced)。
    与板上一致：4 元组颜色是 (A, R, G, B)；直接覆盖像素、不与底下混合；文字不抗锯齿。"""

    ARGB8888 = "ARGB8888"
    _fonts = {}

    def __init__(self, w, h, _fmt=None):
        self.w, self.h = w, h
        self.clear()

    def clear(self):
        from PIL import Image, ImageDraw

        self.im = Image.new("RGBA", (self.w, self.h), (0, 0, 0, 0))
        self.d = ImageDraw.Draw(self.im)
        self.d.fontmode = "1"
        self.calls = []

    @staticmethod
    def _c(color):
        return (color[1], color[2], color[3], color[0]) if len(color) == 4 else tuple(color) + (255,)

    def draw_rectangle(self, x, y, w, h, color=(255, 255, 255), thickness=1, fill=False):
        self.calls.append(("rect", x, y, w, h, tuple(color)))
        box = [x, y, x + w - 1, y + h - 1]
        if fill:
            self.d.rectangle(box, fill=self._c(color))
        else:
            self.d.rectangle(box, outline=self._c(color), width=thickness)

    def draw_line(self, x0, y0, x1, y1, color=(255, 255, 255), thickness=1):
        self.calls.append(("line", x0, y0, x1, y1, tuple(color)))
        self.d.line([x0, y0, x1, y1], fill=self._c(color), width=thickness)

    def draw_circle(self, x, y, r, color=(255, 255, 255), thickness=1, fill=False):
        self.calls.append(("circle", x, y, r, tuple(color)))
        box = [x - r, y - r, x + r, y + r]
        if fill:
            self.d.ellipse(box, fill=self._c(color))
        else:
            self.d.ellipse(box, outline=self._c(color), width=thickness)

    def draw_string(self, x, y, text, color=(255, 255, 255), scale=1, **_kw):
        from PIL import ImageFont

        self.calls.append(("text", x, y, str(text), tuple(color)))
        self.d.text((x, y), str(text), fill=self._c(color), font=ImageFont.load_default())

    def draw_string_advanced(self, x, y, size, text, color=(255, 255, 255), font=None):
        from PIL import ImageFont

        self.calls.append(("text", x, y, str(text), tuple(color)))
        key = (font, size)
        if key not in self._fonts:
            self._fonts[key] = ImageFont.truetype(str(windows_font(Path(font).name)), size)
        self.d.text((x, y), str(text), fill=self._c(color), font=self._fonts[key])


class _PreviewDisplay:
    LAYER_OSD2, LAYER_OSD3 = 2, 3

    def __init__(self):
        self.layers = {}

    def show_image(self, img, x=0, y=0, layer=None):
        self.layers[layer] = img

    @property
    def shown(self):
        """测试用：两层合在一起的绘制记录（信息层在下）。"""
        merged = _PreviewImage(1, 1)
        merged.calls = [c for key in sorted(self.layers) for c in self.layers[key].calls]
        return merged


def preview_namespace(fonts=True):
    """在电脑端执行板端 HUD 代码：注入模拟的 image / time / Display，返回 (命名空间, 时钟, 显示)。"""
    from tools.servo.approach_servo import ALIGN

    clock, display = _PreviewClock(), _PreviewDisplay()

    class _ImageModule:
        Image = _PreviewImage
        ARGB8888 = _PreviewImage.ARGB8888

    ns = {}
    exec(ALIGN + HUD, ns)          # ALIGN 提供 _ap_roi（界面画的搜索区与板端检测同一 ROI）
    ns["_hmods"] = lambda: (_ImageModule, clock, display)
    if fonts and windows_font("times.ttf").exists():
        ns["_HFONT"] = str(windows_font("times.ttf"))
    else:
        ns["_HFONT"] = str(Path(__file__).with_name("no_such_font.ttf"))
    return ns, clock, display


def compose(display, background=None, box=None):
    """预览合成：背景（真实相机图或深灰）+ 检测框示意 + 信息层 + 动画层。"""
    from PIL import Image, ImageDraw

    base = (Image.open(background).convert("RGBA").resize((800, 480)) if background else
            Image.new("RGBA", (800, 480), (38, 42, 46, 255)))
    if box is not None:
        ImageDraw.Draw(base).rectangle([box[0] * 2, box[1] * 2, (box[0] + box[2]) * 2, (box[1] + box[3]) * 2],
                                       fill=(30, 70, 170, 255))
    for layer in sorted(display.layers):
        base.alpha_composite(display.layers[layer].im)
    return base.convert("RGB")


def render_preview(params, events, out_dir, *, color="BLUE", background=None, every=1):
    """按真实记录的事件回放伺服界面，逐事件写 PNG。"""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ns, clock, display = preview_namespace()
    hud = ns["_Hud"](True)
    frames = []

    def snap(name, box=None):
        path = out / name
        compose(display, background, box).save(path)
        frames.append(path)

    for progress in (.45, .63, .81):
        clock.ms += 90
        hud.boot_step(progress, "Camera handoff from vision", "Visual Servo")
        hud.tick(force=True)
    snap("00_handoff.png")
    hud.control(dict(params), color)
    snap("01_control.png")
    last_box = None
    for i, ev in enumerate(events):
        clock.ms = max(clock.ms + 1, ev.get("t", clock.ms))
        hud.event(ev)
        if ev.get("box") is not None:
            last_box = ev["box"]
        hud.set_stage("ACT")
        # 两次事件之间补 5 次动画帧，间隔不超过事件间隔（跟踪约 70 ms 一个事件，界面时钟不能跑到事件前面）
        gap = events[i + 1].get("t", clock.ms + 660) - clock.ms if i + 1 < len(events) else 660
        for _ in range(5):
            clock.ms += max(1, min(110, gap // 6))
            hud.tick(ev.get("q"))
        hud.tick(ev.get("q"), force=True)
        if i % every == 0 or i == len(events) - 1:
            snap("%02d_%s_%s.png" % (i + 2, ev.get("s"), ev.get("why")), ev.get("box") or last_box)
    return frames, hud
