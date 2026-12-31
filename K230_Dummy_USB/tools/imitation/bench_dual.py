"""在两块 K230 的真实收帧路径上测量发送时间戳到本机完整 JPEG 的时差。

用法见 python -m tools.imitation.bench_dual --help。需要空闲串口。
使用工作台相同的本地配置、会话验证与运动锁检查。仅保存时序和字节数。
"""
from __future__ import annotations

import argparse
from contextlib import ExitStack
from datetime import datetime
from io import BytesIO
import json
from pathlib import Path
import re
import time
import uuid

from PIL import Image
import serial
from serial.tools import list_ports

from tools.imitation.cameras import CamTopClient, CamWristWifiClient
from tools.imitation.config import CAM_TOP_OTG_VID_PID, ROOT, detect_hardware_ports
from workbench import wrist_stream


def pc_ms():
    return time.perf_counter_ns() / 1_000_000


def sync(port, owner):
    """在 Raw REPL 尚未执行到收到完整返回之间，夹住一次板端取时。"""
    samples = []
    with wrist_stream._borrowed(port, owner) as repl:
        for _ in range(16):
            wrist_stream._write(port, b"import time\nprint('DUALCLK',time.ticks_ms())\n")
            port.flush()
            time.sleep(.008)
            start = pc_ms()
            wrist_stream._write(port, b"\x04")
            repl._read_until(b'OK', 2)
            reply = repl._result(2)
            end = pc_ms()
            match = re.search(r'DUALCLK\s+(\d+)', reply)
            if match:
                samples.append((start, int(match[1]), end))
            time.sleep(.004)
    if not samples:
        raise RuntimeError("校时失败，未收到时钟标记")
    print(port.port, "clock min RTT (ms)", round(min(t1-t0 for t0, _, t1 in samples), 3), flush=True)
    return samples


class TimedTop(CamTopClient):
    def _open_repl(self):
        port = super()._open_repl()
        try:
            self.before = sync(port, uuid.uuid4().hex)
        except Exception:
            port.close()
            raise
        return port

    def finish(self):
        self.stop()
        # 仅恢复俯视解释器。K230 的 ticks_ms 是系统时钟，后续还会验证连续性。
        with super()._open_repl() as port:
            return sync(port, uuid.uuid4().hex)


def open_wrist(name):
    port = serial.Serial(port=None, baudrate=115200, timeout=.06, write_timeout=1)
    port.dtr = port.rts = False
    port.port = name
    port.open()
    return port


def capture(clients, raw, seconds):
    last = {}
    start = pc_ms()
    stop = start + seconds*1000
    for record in raw.values():
        record['luma'] = []
        record['sample_start_ms'] = start
    while pc_ms() < stop:
        for name, client in clients.items():
            f = client.latest()
            if f is None or f.seq == last.get(name) or f.received_ns/1e6 < start:
                continue
            last[name] = f.seq
            try:
                if not f.jpeg.endswith(b'\xff\xd9'):
                    raise ValueError('incomplete JPEG')
                with Image.open(BytesIO(f.jpeg), formats=['JPEG']) as image:
                    if image.size != (640, 480):
                        raise ValueError('wrong camera size')
                    image.draft('L', (80, 60))
                    gray = image.convert('L')
                    raw[name]['luma'].append(round(sum(gray.tobytes())/(gray.width*gray.height), 2))
            except (ValueError, OSError):
                raw[name]['invalid_jpeg'] += 1
                continue
            raw[name]['frames'].append((f.board_ms, f.received_ns/1e6, f.seq, len(f.jpeg)))
        time.sleep(.001)
    for name, client in clients.items():
        raw[name]['sample_end_ms'] = stop
        raw[name]['reconnects'] = client.reconnects
        print(name, "frames", len(raw[name]['frames']), "reconnects", client.reconnects, flush=True)


def run(args, raw):
    ports = list(list_ports.comports())
    found = detect_hardware_ports(ports)
    clients = {}
    with ExitStack() as resources:
        if args.only != 'top':
            if not found.cam_wrist_repl:
                raise RuntimeError("未识别到腕部控制口")
            owner = uuid.uuid4().hex
            port = resources.enter_context(open_wrist(found.cam_wrist_repl))
            time.sleep(.15)
            with wrist_stream._borrowed(port, owner) as repl:
                status = wrist_stream._call(repl, wrist_stream._CHECK, f"_wb_check(b'{owner}')")
                if status != 'FREE':
                    raise RuntimeError("腕部相机未空闲")
            raw['wrist'] = dict(before=sync(port, owner), frames=[], invalid_jpeg=0,
                                skip=wrist_stream.PREVIEW_WRIST_SKIP)
            host, tcp = wrist_stream.start(port, owner)
            streaming = resources.enter_context(ExitStack())
            streaming.callback(wrist_stream.stop, port, owner)
            wrist = CamWristWifiClient(host, tcp, session_token=owner, log=lambda _: None)
            streaming.callback(wrist.stop)
            wrist.start(wait_ready_s=10)
            clients['wrist'] = wrist
        if args.only != 'wrist':
            if sum((p.vid, p.pid) == CAM_TOP_OTG_VID_PID for p in ports) != 1:
                raise RuntimeError("需要唯一一台俯视 USB OTG 相机")
            top = TimedTop(found.cam_top_otg, found.cam_top_ctrl, skip=args.top_skip,
                           preview_only=True, legacy_jpeg=not args.no_mpp)
            resources.callback(top.stop)
            top.start(wait_ready_s=22)
            raw['top'] = dict(before=top.before, frames=[], invalid_jpeg=0, encoder=top.encoder)
            clients['top'] = top
        time.sleep(1.)
        print("measuring", list(clients), args.seconds, "seconds", flush=True)
        capture(clients, raw, args.seconds)
        if 'wrist' in clients:
            streaming.close()
            raw['wrist']['after'] = sync(port, owner)
        if 'top' in clients:
            raw['top']['after'] = top.finish()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--only', choices=('top', 'wrist', 'both'), default='both')
    parser.add_argument('--seconds', type=int, default=30, choices=range(5, 121), metavar='5..120')
    parser.add_argument('--top-skip', type=int, default=1, choices=(1, 2, 3))
    parser.add_argument('--no-mpp', action='store_true', help="用旧固件原来的软件 JPEG 路径做对照")
    args = parser.parse_args()
    path = ROOT / 'build' / 'dual_timing' / (datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + args.only + '.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    raw = {}
    result = dict(args=vars(args), raw=raw, stats={})
    try:
        run(args, raw)
        from tools.imitation.stream_timing import summarize
        for name, samples in raw.items():
            summary = summarize(samples['before'], samples['after'], samples['frames'])
            lum = samples['luma']
            summary.update(valid_fps=len(lum)/args.seconds, invalid_jpeg=samples['invalid_jpeg'],
                           reconnects=samples['reconnects'], black_frames=sum(x < 5 for x in lum),
                           luma_range=[min(lum), max(lum)] if lum else None,
                           max_luma_step=max((abs(a-b) for a,b in zip(lum,lum[1:])), default=None))
            result['stats'][name] = summary
            print(name, json.dumps(summary, ensure_ascii=False))
    finally:
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
        print(path, flush=True)


if __name__ == '__main__':
    main()
