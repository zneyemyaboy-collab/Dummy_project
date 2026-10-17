#!/usr/bin/env python3
"""K230 板上 SD 卡（/sdcard）只读体检：逐个文件完整读一遍，报告读不出或长度不符的文件。

    .venv-workbench/Scripts/python.exe tools/check_sd_card.py [--port COM11] [--hash] [--manifest 清单.json]

10-17 发现 /sdcard 的 FAT 首扇区被写坏（74 个文件读到 32 KB 处 EIO），平时完全没有征兆，
直到热更新读旧文件才暴露。建议每次大批量写卡（上传模型、热更新、采集数据集）前后各跑一次。
--hash 同时在板上算每个文件的 SHA-256；配合 --manifest（build/sd_backup/manifest.json 格式）
可与备份逐个比对。只读：不写文件、不停视觉、不发任何运动/夹爪命令。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

SCAN = r'''
def _sd_scan(root, want_hash):
 import os
 if want_hash:
  import hashlib, ubinascii
 bad = []
 hashes = {}
 total = [0, 0]
 def walk(d):
  for n in os.listdir(d):
   p = d + '/' + n
   st = os.stat(p)
   if st[0] & 0x4000:
    walk(p)
    continue
   total[0] += 1
   size = st[6]
   got = 0
   h = hashlib.sha256() if want_hash else None
   try:
    f = open(p, 'rb')
    while True:
     b = f.read(4096)
     if not b:
      break
     got += len(b)
     if h:
      h.update(b)
    f.close()
   except OSError as e:
    bad.append((p, size, got, repr(e)))
    continue
   total[1] += got
   if got != size:
    bad.append((p, size, got, 'short'))
   elif h:
    hashes[p] = ubinascii.hexlify(h.digest()).decode()
 walk(root)
 st = os.statvfs(root)
 return {'files': total[0], 'bytes': total[1], 'bad': bad, 'hashes': hashes,
         'free_bytes': st[0] * st[3], 'total_bytes': st[0] * st[2]}
'''


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--root", default="/sdcard")
    parser.add_argument("--hash", action="store_true", help="同时在板上算 SHA-256（更慢）")
    parser.add_argument("--manifest", type=Path, help="与备份清单逐个比对（需 --hash）")
    parser.add_argument("--out", type=Path, help="把完整结果写成 JSON")
    args = parser.parse_args(argv)

    import serial
    from upload_canmv_files import BAUDRATE, enter_friendly_repl
    from verify_vision_pipeline import remote

    port = serial.Serial(port=None, baudrate=BAUDRATE, timeout=.1, write_timeout=2)
    port.dtr, port.rts, port.port = False, False, args.port
    port.open()
    try:
        enter_friendly_repl(port)
        remote(port, "exec(%r); print('CHECK=',True)" % SCAN)
        result = remote(port, "print('CHECK=',_sd_scan(%r,%r)); del _sd_scan" % (args.root, args.hash),
                        timeout=900)
    finally:
        port.close()
    summary = {"files": result["files"], "bytes": result["bytes"], "unreadable": len(result["bad"]),
               "free_mb": round(result["free_bytes"] / 2 ** 20, 1),
               "total_mb": round(result["total_bytes"] / 2 ** 20, 1), "bad_examples": result["bad"][:10]}
    if args.manifest:
        if not args.hash:
            parser.error("--manifest 需要 --hash")
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
        want = {args.root + "/" + m["path"]: m["sha256"] for m in manifest["files"] if not m.get("dir")}
        got = result["hashes"]
        summary["manifest_missing"] = sorted(p for p in want if p not in got)[:20]
        summary["manifest_mismatch"] = sorted(p for p in want if p in got and got[p] != want[p])[:20]
        summary["not_in_manifest"] = sorted(p for p in got if p not in want)[:20]
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 1 if result["bad"] else 0


if __name__ == "__main__":
    sys.exit(main())
