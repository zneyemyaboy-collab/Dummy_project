#!/usr/bin/env python3
"""现场对比视觉检测后端（LAB 全画面 vs NPU 找框 + 框内 LAB），只读，不动臂、不碰夹爪。

    .venv-workbench/Scripts/python.exe tools/nn/compare_backends.py --label g1_four_apart

须先用 upload_canmv_files.py --vision-only 把含 npu_detector 的视觉模块热更新上板、并把模型放到
config.NPU_KMODEL_PATH（--install-model 可在板上从已有文件复制并核对 SHA-256）。
SD 卡不宜写入时（如 10-17 发现文件系统损坏）用 --ram-modules 把本地视觉模块直接载入板端内存
（不写任何文件，复位即失效），并用 --model-path 在内存里指向板上已有的模型。
每个后端：只在板端内存里改 config.DETECTOR_BACKEND（不写文件）→ vision_service.start() →
等预热后每 --interval 秒采一次状态与检测 → stop()；最后内存里改回 "LAB"。
结果写 build/nn/backend_compare/<label>.json，并打印每种颜色的“稳定跟踪占比 / 中心抖动 / 帧率”。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for path in (ROOT, ROOT / "tools"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

OUT = ROOT / "build" / "nn" / "backend_compare"
VISION_ROOT = ROOT.parent / "K230" / "_Color_Blocks"
# 按依赖顺序：color_detect 导入时就要 vision_pipeline；npu_detector 在 NPU 初始化时才导入。
RAM_MODULES = ("vision_pipeline", "npu_detector", "color_detect")

RAM_LOADER = """import sys
class _RamModule:
 pass
_ns = {'__name__': %r}
exec(%r, _ns)
_m = _RamModule()
for _k in _ns:
 setattr(_m, _k, _ns[_k])
sys.modules[%r] = _m
del _ns, _m, _k
print('RAM_OK')
"""

SAMPLER = '''def _cmp_sample():
 import vision_service,color_detect
 rt=vision_service.get_service().status(log=False)
 d=rt.get('diagnostics') or {}
 objs=[(o.get('color'),o.get('track_id'),o.get('stable_state'),o.get('fresh'),o.get('center_x'),o.get('center_y'),o.get('w'),o.get('h'),round(o.get('confidence') or 0,2)) for o in color_detect.get_detections()]
 print('CHECK=',{'state':rt.get('state'),'fps':rt.get('fps'),'frames':rt.get('frames'),'err':rt.get('last_error'),'t':d.get('timings'),'backend':d.get('detector_backend'),'npu_boxes':d.get('npu_boxes'),'relaxed':d.get('npu_relaxed'),'fallback':d.get('npu_lab_fallback'),'npu_error':d.get('npu_error'),'raw':d.get('raw_candidates'),'rej':d.get('rejections'),'objs':objs})
print('CHECK=',True)
'''


def install_model(port, source, target, local):
    from verify_vision_pipeline import remote

    digest = hashlib.sha256(Path(local).read_bytes()).hexdigest()
    sha = ("(lambda f:(__import__('ubinascii').hexlify(__import__('hashlib').sha256(f.read()).digest())"
           ".decode(),f.close())[0])(open(%r,'rb'))")
    names = remote(port, "import os; print('CHECK=',os.listdir('/sdcard/nn_models'))")
    if target.rsplit("/", 1)[1] in names and remote(port, "print('CHECK=',%s)" % (sha % target), timeout=60) == digest:
        return {"installed": False, "sha256": digest}
    if remote(port, "print('CHECK=',%s)" % (sha % source), timeout=60) != digest:
        raise RuntimeError("板上 %s 与本地 %s 不一致" % (source, local))
    remote(port, "exec(%r)" % (
        "f=open(%r,'rb')\ng=open(%r,'wb')\nwhile True:\n b=f.read(65536)\n if not b:\n  break\n g.write(b)\n"
        "f.close()\ng.close()\nprint('CHECK=',True)\n" % (source, target)), timeout=120)
    if remote(port, "print('CHECK=',%s)" % (sha % target), timeout=60) != digest:
        raise RuntimeError("复制后 %s 校验失败" % target)
    return {"installed": True, "sha256": digest}


def load_ram_modules(port):
    """用 raw-paste 把本地视觉模块执行进板端内存并登记到 sys.modules；不写 SD 卡。"""
    from tools.nn.fast_upload import RawRepl
    from upload_canmv_files import enter_friendly_repl

    timeout, write_timeout = port.timeout, port.write_timeout
    port.timeout, port.write_timeout = 0.2, 60
    repl = RawRepl(port)
    repl.enter()
    loaded = {}
    try:
        repl.exec("import sys\nfor _n in ('vision_main', 'color_detect', 'npu_detector', 'vision_pipeline'):\n"
                  " sys.modules.pop(_n, None)\n")
        for name in RAM_MODULES:
            source = (VISION_ROOT / (name + ".py")).read_text(encoding="utf-8")
            out = repl.exec(RAM_LOADER % (name, source, name))
            if "RAM_OK" not in out:
                raise RuntimeError("%s 载入失败：%r" % (name, out[-300:]))
            loaded[name] = hashlib.sha256(source.encode("utf-8")).hexdigest()[:16]
    finally:
        repl.exit()
        port.timeout, port.write_timeout = timeout, write_timeout
        enter_friendly_repl(port)
    return loaded


def run_backend(port, backend, seconds, interval, warmup):
    from verify_vision_pipeline import remote

    remote(port, "import config; config.DETECTOR_BACKEND=%r; print('CHECK=',repr(config.DETECTOR_BACKEND))" % backend)
    started = remote(port, "import vision_service; print('CHECK=',vision_service.start())", timeout=90)
    samples = []
    try:
        if not started:
            raise RuntimeError("vision_service.start() 返回 False")
        time.sleep(warmup)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            samples.append(remote(port, "_cmp_sample()", timeout=10))
            time.sleep(interval)
    finally:
        stopped = remote(port, "import vision_service; print('CHECK=',vision_service.stop(8000))", timeout=30)
    return {"backend": backend, "stopped": stopped, "samples": samples}


def summarize(run):
    samples = [s for s in run["samples"] if s.get("state") == "RUNNING"]
    colors = {}
    for sample in samples:
        for color, track, state, fresh, cx, cy, *_ in sample["objs"]:
            if fresh and state == "TRACK":
                colors.setdefault(color, {"hits": 0, "cx": [], "cy": [], "tracks": set()})
                entry = colors[color]
                entry["hits"] += 1
                entry["tracks"].add(track)
                if cx is not None:
                    entry["cx"].append(cx)
                    entry["cy"].append(cy)
    per_color = {}
    for color, entry in sorted(colors.items()):
        jitter = (round(max(statistics.pstdev(entry["cx"]), statistics.pstdev(entry["cy"])), 2)
                  if len(entry["cx"]) > 1 else None)
        per_color[color] = {"track_ratio": round(entry["hits"] / max(1, len(samples)), 2),
                            "track_ids": sorted(entry["tracks"]), "center_jitter_px": jitter}
    timings = [s["t"] for s in samples if s.get("t")]
    mean = lambda key: (round(statistics.mean(t[key] for t in timings if key in t), 1)
                        if any(key in t for t in timings) else None)
    last = samples[-1] if samples else {}
    return {"backend": run["backend"], "actual_backend": last.get("backend"), "samples": len(samples),
            "fps": round(statistics.mean(s["fps"] for s in samples), 1) if samples else None,
            "total_ms": mean("total_ms"), "npu_ms": mean("npu_ms"), "feature_ms": mean("feature_ms"),
            "npu_error": last.get("npu_error"), "per_color": per_color,
            "npu_relaxed_frames": sum(1 for s in samples if s.get("relaxed")),
            "npu_fallback_frames": sum(1 for s in samples if s.get("fallback"))}


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--label", required=True)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--warmup", type=float, default=4.0)
    parser.add_argument("--backends", default="LAB,NPU")
    parser.add_argument("--ram-modules", action="store_true", help="把本地视觉模块载入板端内存（不写 SD 卡）")
    parser.add_argument("--model-path", help="只在板端内存里改 config.NPU_KMODEL_PATH")
    parser.add_argument("--install-model", nargs=3, metavar=("BOARD_SOURCE", "BOARD_TARGET", "LOCAL"),
                        help="在板上把已有模型复制成 config.NPU_KMODEL_PATH，并与本地文件核对 SHA-256")
    args = parser.parse_args(argv)

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl, prepare_hot_deploy
    from verify_vision_pipeline import remote

    report = {"label": args.label, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "runs": []}
    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        enter_friendly_repl(port)
        prepare_hot_deploy(port, stop_vision=True)
        if args.install_model:
            report["model"] = install_model(port, *args.install_model)
            print("MODEL", report["model"], flush=True)
        if args.ram_modules:
            report["ram_modules"] = load_ram_modules(port)
            print("RAM", report["ram_modules"], flush=True)
        if args.model_path:
            report["model_path"] = remote(port, "import config; config.NPU_KMODEL_PATH=%r; "
                                                "print('CHECK=',repr(config.NPU_KMODEL_PATH))" % args.model_path)
        remote(port, "exec(%r)" % SAMPLER)
        for backend in args.backends.split(","):
            run = run_backend(port, backend, args.seconds, args.interval, args.warmup)
            run["summary"] = summarize(run)
            report["runs"].append(run)
            print(json.dumps(run["summary"], ensure_ascii=False), flush=True)
    finally:
        try:
            remote(port, "import config; config.DETECTOR_BACKEND='LAB'; "
                         "globals().pop('_cmp_sample',None); print('CHECK=',repr(config.DETECTOR_BACKEND))")
        except Exception as error:
            print("恢复 LAB 失败：%r" % (error,))
        port.close()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / (args.label + ".json")).write_text(json.dumps(report, ensure_ascii=False, indent=1),
                                              encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
