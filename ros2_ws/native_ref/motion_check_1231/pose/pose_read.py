"""失能状态下的 REF 六轴位置核查。默认不连接，显式读取只使用原生 USB 只读会话。"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
WS = HERE.parents[2]
sys.path[:0] = [str(WS / 'src/dummy_driver'), str(WS / 'idle_300')]
from dummy_driver.checks import REST, six, in_range, STALE_MS
from dummy_driver.ref_native import SERIAL, usb_device
import idle_guard

# 与 2026-12-31 已核验的 ref_switch.check_target 一致。这里仅报告，不下发、不授权。
WINDOWS = ((-.1, .1), (-78.2, -74.95), (179.95, 183.1), (-.15, .15), (-.15, .15), (-.5, .5))
TOL = (.1, 3.2, 3.1, .15, .15, .5)
HZ = 10
DURATION = 120
HISTORY = 10


def need(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def confirm_sources():
    manifest = json.loads((HERE.parent / 'rearm/validation.json').read_bytes())['files']
    for name in ('ref_switch.py', 'ref_native.py'):
        p = WS / 'src/dummy_driver/dummy_driver' / name
        need(sha256(p.read_bytes()).hexdigest() == manifest[p.relative_to(WS.parent).as_posix()],
             '保护逻辑或通信程序已更新，请复核显示范围。')
    need(REST == (0., -75., 180., 0., 0., 0.) and STALE_MS == 25, '参考位或时效已变化。')


def positions(q):
    result = []
    for i, (value, target, (lo, hi), tol) in enumerate(zip(six(q),REST,WINDOWS,TOL)):
        offset = value - target
        inside = lo <= value <= hi and abs(offset) <= tol
        result.append(dict(axis=f'J{i+1}', angle=value, resting=target, low=lo, high=hi,
                           offset=round(offset, 6), inside=inside,
                           excess=round(max(0., lo-value, value-hi, abs(offset)-tol), 6)))
    return result


def check_guard():
    path = idle_guard.DEFAULT_PATHS
    busy, reason = idle_guard.detect_robot_activity()[:2]
    need(not busy, '检测到其他程序正在使用机械臂。' + reason)
    need(not path.paused_flag.exists() and not path.stop_signal.exists(), '守护处于暂停或退出状态。')


@contextmanager
def reader():
    confirm_sources()
    check_guard()
    with idle_guard.file_lock(idle_guard.DEFAULT_PATHS.switch_lock, blocking=False):
        check_guard()
        with usb_device() as ref:
            need(ref.verified and not ref.writable and ref.transition is None and not ref.standby,
                 '仅接受已经核验的只读会话。')
            check_guard()
            need(ref.power() == 1, '仅在 REF 休眠、失能状态下读数。')
            need(ref.counters() == (0, 0), '主控存在看门狗或钳位记录。')
            yield ref


def observation(ref, previous):
    state = ref.snapshot()
    rtt = ref.rtt_ms
    need(not (state.flags & 1), '检测到已使能，停止读取。')
    state.validate(previous)
    ref.fresh(state)
    need(math.isfinite(rtt) and 0 <= rtt and state.age_ms + rtt < 25, '时效检查未通过。')
    six(state.q)
    return state, dict(**asdict(state), rtt_ms=round(rtt, 5),
                       received_ns=time.perf_counter_ns(),
                       when=datetime.now().astimezone().isoformat(timespec='milliseconds'))


def collect(stop, count, show, open_session=reader, guard=check_guard):
    need(1 <= count <= DURATION*HZ, '超出最大只读时长。')
    last = None
    with open_session() as ref:
        for i in range(count):
            if stop.is_set():
                return
            start = time.perf_counter()
            if i % HZ == 0:
                guard()
                need(ref.counters() == (0,0), '保护计数变化，停止读取。')
            need(ref.power() == 1, '休眠状态发生变化，停止读取。')
            last, row = observation(ref,last)
            if stop.is_set():
                return
            show(row)
            if i+1 < count and stop.wait(max(0., 1/HZ - (time.perf_counter()-start))):
                return
        need(ref.power() == 1 and ref.counters() == (0,0), '结束状态发生变化。')


def summarize(rows):
    need(len(rows) >= 2, '样本不足。')
    last = positions(rows[-1]['q'])
    for i,a in enumerate(last):
        vs = [r['q'][i] for r in rows]
        a.update(minimum=min(vs), maximum=max(vs), span=round(max(vs)-min(vs),6),
                 outside_samples=sum(not positions(r['q'])[i]['inside'] for r in rows))
    return dict(samples=len(rows), start=rows[0]['when'], end=rows[-1]['when'],
                seconds=round((rows[-1]['received_ns']-rows[0]['received_ns'])/1e9,3),
                ref_serial=f'{SERIAL:012X}', disabled=all(not (r['flags'] & 1) for r in rows),
                max_age_plus_rtt_ms=round(max(r['age_ms']+r['rtt_ms'] for r in rows),4),
                within_trajectory_limits=in_range(rows[-1]['q']),axes=last,
                outside=[a['axis'] for a in last if not a['inside']], observation_only=True)


def capture():
    rows=[]
    collect(threading.Event(),100,rows.append)
    summary=summarize(rows)
    path=HERE/('measurement_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    with path.open('x',encoding='utf8') as f:
        json.dump(dict(summary=summary,rows=rows),f,ensure_ascii=False,indent=1)
    print(path.name)
    print(json.dumps(summary,ensure_ascii=False))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--capture',action='store_true',help='在休眠且失能时读取 100 帧并保存本次记录。')
    modes.add_argument('--live',action='store_true',help='打开只读窗口，两分钟内自动关闭。')
    options=parser.parse_args()
    if options.capture:
        capture()
    elif options.live:
        from display_pose import monitor
        monitor(collect)
    else:
        parser.print_help()
